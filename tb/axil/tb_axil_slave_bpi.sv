`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_axil_slave_bpi.sv : self-checking testbench for axil_slave_bpi
//
// Files:  axil_slave_bpi.sv  bpi_regfile_stub.sv  tb_axil_slave_bpi.sv
// Top:    tb_axil_slave_bpi
//
// Phases
//   1. directed   reset values, read-back, byte strobes (incl. WSTRB=0), read-only
//                 write, unmapped/misaligned addresses, AW/W skew (all 6x6 combos),
//                 READY back-pressure, simultaneous read+write, back-to-back
//   2. random     independent write and read masters running concurrently, random
//                 delays / READY back-pressure / strobes / addresses (4 profiles)
//   3. reset      reset applied in every FSM state (write and read, stalled and
//                 free-running responses), each followed by a recovery check
//   4. random     again after the resets
//
// Checking
//   * scoreboard: AXI requests -> expected native accesses (addr/data/strobe) ->
//     reference model (independent address decode) -> expected B/R responses
//   * protocol monitor (every cycle): VALID/payload stability, response only after
//     request, no EXOKAY, no X on outputs, outputs low during reset, response
//     latency bound, DUT-specific rules (single outstanding, no AWREADY+ARREADY)
//   * back-door compare of the register file against the model at the end
//   * coverage counters: a hole is reported as a failure
//
// Options (plusargs):  +SEED=<n>  +NUM_RANDOM=<n>  +NUM_RANDOM_POST=<n>
//
// Style note: stimulus is driven and sampled on the falling edge only, the
// monitor samples 1 ns after it. The DUT only changes on the rising edge, so
// there are no race conditions between testbench and DUT in any simulator.
// -----------------------------------------------------------------------------
module tb_axil_slave_bpi;

    // ------------------------------------------------------------- config
    parameter int unsigned NUM_RANDOM      = 1500;       // per direction
    parameter int unsigned NUM_RANDOM_POST = 300;        // per direction, after resets
    parameter int unsigned SEED            = 1;
    parameter int unsigned TIMEOUT_NS      = 50_000_000; // global watchdog

    localparam int DATA_W = 64;
    localparam int ADDR_W = 32;
    localparam int STRB_W = DATA_W / 8;
    localparam int MAX_LAT = 8;      // max cycles from request handshake to response VALID

    localparam logic [1:0] OKAY = 2'b00, EXOKAY = 2'b01, SLVERR = 2'b10;

    localparam logic [ADDR_W-1:0] REG0 = 'h00, REG1 = 'h08, REG2 = 'h10, IDREG = 'h18;
    localparam logic [63:0]       ID_VALUE = 64'hC0DE_CAFE_0000_0018;

    // ------------------------------------------------------------- clock / signals
    logic clk  = 1'b0;
    logic rstn = 1'b0;
    always #5 clk = ~clk;

    // master side (driven by this testbench)
    logic                awvalid = 1'b0, wvalid = 1'b0, bready = 1'b0, arvalid = 1'b0, rready = 1'b0;
    logic [ADDR_W-1:0]   awaddr = '0, araddr = '0;
    logic [DATA_W-1:0]   wdata  = '0;
    logic [STRB_W-1:0]   wstrb  = '0;
    // slave side (driven by the DUT)
    logic                awready, wready, bvalid, arready, rvalid;
    logic [1:0]          bresp, rresp;
    logic [DATA_W-1:0]   rdata;
    // native side
    logic [ADDR_W-1:0]   reg_addr;
    logic [DATA_W-1:0]   reg_wdata, reg_rdata;
    logic [STRB_W-1:0]   reg_wstrb;
    logic                reg_we, reg_re, reg_err;

    axil_slave_bpi #(.DATA_W(DATA_W), .ADDR_W(ADDR_W)) dut (
        .ACLK(clk), .ARESETn(rstn),
        .AWVALID(awvalid), .AWREADY(awready), .AWADDR(awaddr), .AWPROT(3'b000),
        .WVALID(wvalid),   .WREADY(wready),   .WDATA(wdata),   .WSTRB(wstrb),
        .BVALID(bvalid),   .BREADY(bready),   .BRESP(bresp),
        .ARVALID(arvalid), .ARREADY(arready), .ARADDR(araddr), .ARPROT(3'b000),
        .RVALID(rvalid),   .RREADY(rready),   .RDATA(rdata),   .RRESP(rresp),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_we(reg_we), .reg_re(reg_re), .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    bpi_regfile_stub #(.ADDR_W(ADDR_W)) u_regfile (
        .clk(clk), .ARESETn(rstn),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_we(reg_we), .reg_re(reg_re), .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    // ------------------------------------------------------------- bookkeeping
    int unsigned errs = 0;
    int unsigned epoch = 0;          // incremented by every reset: aborts running masters
    logic        rst_seen = 1'b0;
    logic        rstn_s   = 1'b0;    // reset as sampled by the last rising edge
    always @(posedge clk) rstn_s <= rstn;

    task automatic chk(input bit cond, input string msg);
        begin
            if (!cond) begin
                errs++;
                if (errs <= 20) $display("[%0t] FAIL: %s", $time, msg);
            end
        end
    endtask

    // ------------------------------------------------------------- random numbers
    // xorshift32: same sequence in every simulator for a given SEED
    logic [31:0] rng;

    function automatic logic [31:0] rnd32();
        begin
            rng = rng ^ (rng << 13);
            rng = rng ^ (rng >> 17);
            rng = rng ^ (rng << 5);
            rnd32 = rng;
        end
    endfunction

    function automatic int unsigned rnd_range(input int unsigned lo, input int unsigned hi);
        logic [31:0] r;
        begin
            r = rnd32();
            rnd_range = lo + (r % (hi - lo + 1));
        end
    endfunction

    function automatic bit pct(input int unsigned p);   // true with probability p %
        logic [31:0] r;
        begin
            r = rnd32();
            pct = ((r % 100) < p);
        end
    endfunction

    // stimulus profile (shared by the random masters)
    int unsigned p_ready, p_delay, max_delay, p_gap, max_gap;

    task automatic set_profile(input int unsigned k);
        begin
            case (k)
                0:       begin p_ready = 100; p_delay =  0; max_delay = 0; p_gap =  0; max_gap = 0; end
                1:       begin p_ready =  70; p_delay = 40; max_delay = 4; p_gap = 30; max_gap = 3; end
                2:       begin p_ready =  25; p_delay = 70; max_delay = 8; p_gap = 50; max_gap = 6; end
                default: begin p_ready =  50; p_delay = 20; max_delay = 2; p_gap = 10; max_gap = 2; end
            endcase
        end
    endtask

    function automatic int unsigned rand_delay();
        begin
            rand_delay = pct(p_delay) ? rnd_range(0, max_delay) : 0;
        end
    endfunction

    function automatic logic [ADDR_W-1:0] rand_addr();
        logic [31:0] r;
        int unsigned k;
        begin
            r = rnd32();
            k = r % 100;
            if (k < 55)       rand_addr = ADDR_W'(((r >> 8) % 3) * 8);                 // RW regs
            else if (k < 70)  rand_addr = IDREG;                                       // RO reg
            else if (k < 85)  rand_addr = ADDR_W'((r & 32'hFFFF_FFF8) | 32'h20);       // unmapped, aligned
            else              rand_addr = ADDR_W'(((r >> 8) % 4) * 8 + 1 + (r % 7));   // misaligned
        end
    endfunction

    function automatic logic [STRB_W-1:0] rand_strb();
        logic [31:0] r;
        int unsigned k;
        begin
            r = rnd32();
            k = r % 100;
            if (k < 50)       rand_strb = '1;
            else if (k < 60)  rand_strb = '0;
            else if (k < 80)  rand_strb = STRB_W'(1) << ((r >> 8) % STRB_W);
            else              rand_strb = STRB_W'(r >> 8);
        end
    endfunction

    // ------------------------------------------------------------- reference model
    logic [63:0] mdl [0:2];

    function automatic bit m_mapped(input logic [ADDR_W-1:0] a);
        begin
            m_mapped = (a[ADDR_W-1:5] == '0) && (a[2:0] == 3'b000);
        end
    endfunction

    function automatic logic [63:0] merge(input logic [63:0] old_v, input logic [63:0] new_v,
                                          input logic [7:0] s);
        logic [63:0] r;
        begin
            r = old_v;
            for (int b = 0; b < 8; b++)
                if (s[b]) r[8*b +: 8] = new_v[8*b +: 8];
            merge = r;
        end
    endfunction

    // ------------------------------------------------------------- AXI master tasks
    // One process per transaction (no nested fork). Everything is driven and sampled at
    // the falling edge; a READY/VALID handshake seen at a falling edge completes at the
    // next rising edge. 'aborted' is set when a reset (epoch change) hit the transaction.
    task automatic axi_write(input  logic [ADDR_W-1:0] a, input logic [DATA_W-1:0] d,
                             input  logic [STRB_W-1:0] s,
                             input  int unsigned aw_dly, input int unsigned w_dly,
                             input  int unsigned p_rdy,
                             output logic [1:0] resp, output bit aborted);
        int unsigned ep, aw_wait, w_wait;
        bit aw_sent, aw_done, w_sent, w_done, got_b, b_done, dead;
        begin
            ep = epoch;  aw_wait = aw_dly;  w_wait = w_dly;
            aw_sent = 1'b0;  aw_done = 1'b0;  w_sent = 1'b0;  w_done = 1'b0;
            got_b = 1'b0;  b_done = 1'b0;  dead = 1'b0;  resp = 2'bxx;
            while (!(aw_done && w_done && b_done) && !dead) begin
                if (epoch != ep) begin
                    dead = 1'b1;
                end else begin
                    // AW channel
                    if (aw_sent)       begin awvalid = 1'b0; aw_sent = 1'b0; aw_done = 1'b1; end
                    else if (!aw_done) begin
                        if (aw_wait > 0) aw_wait--;
                        else begin awvalid = 1'b1; awaddr = a; if (awready) aw_sent = 1'b1; end
                    end
                    // W channel
                    if (w_sent)        begin wvalid = 1'b0; w_sent = 1'b0; w_done = 1'b1; end
                    else if (!w_done)  begin
                        if (w_wait > 0) w_wait--;
                        else begin wvalid = 1'b1; wdata = d; wstrb = s; if (wready) w_sent = 1'b1; end
                    end
                    // B channel
                    if (got_b)         begin bready = 1'b0; b_done = 1'b1; end
                    else begin
                        bready = pct(p_rdy);
                        if (bvalid && bready) begin got_b = 1'b1; resp = bresp; end
                    end
                    if (!(aw_done && w_done && b_done)) @(negedge clk);   // finished: return now
                end
            end
            if (dead) begin awvalid = 1'b0; wvalid = 1'b0; bready = 1'b0; end
            aborted = dead;
        end
    endtask

    task automatic axi_read(input  logic [ADDR_W-1:0] a,
                            input  int unsigned ar_dly, input int unsigned p_rdy,
                            output logic [DATA_W-1:0] d, output logic [1:0] resp,
                            output bit aborted);
        int unsigned ep, ar_wait;
        bit ar_sent, ar_done, got_r, r_done, dead;
        begin
            ep = epoch;  ar_wait = ar_dly;
            ar_sent = 1'b0;  ar_done = 1'b0;  got_r = 1'b0;  r_done = 1'b0;  dead = 1'b0;
            resp = 2'bxx;  d = 'x;
            while (!(ar_done && r_done) && !dead) begin
                if (epoch != ep) begin
                    dead = 1'b1;
                end else begin
                    // AR channel
                    if (ar_sent)       begin arvalid = 1'b0; ar_sent = 1'b0; ar_done = 1'b1; end
                    else if (!ar_done) begin
                        if (ar_wait > 0) ar_wait--;
                        else begin arvalid = 1'b1; araddr = a; if (arready) ar_sent = 1'b1; end
                    end
                    // R channel
                    if (got_r)         begin rready = 1'b0; r_done = 1'b1; end
                    else begin
                        rready = pct(p_rdy);
                        if (rvalid && rready) begin got_r = 1'b1; resp = rresp; d = rdata; end
                    end
                    if (!(ar_done && r_done)) @(negedge clk);             // finished: return now
                end
            end
            if (dead) begin arvalid = 1'b0; rready = 1'b0; end
            aborted = dead;
        end
    endtask

    // ------------------------------------------------------------- monitor + scoreboard
    // queues: expected things still to be observed
    logic [ADDR_W+DATA_W+STRB_W-1:0] wq  [$];   // AXI write request  -> native write
    logic [ADDR_W-1:0]               rq  [$];   // AXI read request   -> native read
    logic [1:0]                      bq  [$];   // expected BRESP
    logic [1+DATA_W:0]               rsq [$];   // expected {RRESP, RDATA}

    int unsigned aw_cnt = 0, w_cnt = 0, b_cnt = 0, ar_cnt = 0, r_cnt = 0;   // handshake counts
    int unsigned wlat = 0, rlat = 0;

    // coverage counters
    int unsigned cov_wr = 0, cov_rd = 0, cov_werr = 0, cov_rerr = 0, cov_aw_first = 0, cov_w_first = 0,
                 cov_collision = 0, cov_bstall = 0, cov_rstall = 0, cov_wstrb0 = 0, cov_misal = 0,
                 cov_ro_write = 0, cov_reset_busy = 0, cov_b2b_wr = 0, cov_b2b_rd = 0;

    // previous-cycle values for stability checks
    logic              p_ok = 1'b0;                      // previous sample was outside reset
    logic              p_awv, p_awr, p_wv, p_wr, p_arv, p_arr, p_bv, p_br, p_rv, p_rr, p_b_hs, p_r_hs;
    logic [ADDR_W-1:0] p_awa, p_ara;
    logic [DATA_W-1:0] p_wd, p_rd;
    logic [STRB_W-1:0] p_ws;
    logic [1:0]        p_bresp, p_rresp;

    always @(negedge clk) begin : monitor
        logic aw_hs, w_hs, ar_hs, b_hs, r_hs, busy, ok;
        logic [ADDR_W+DATA_W+STRB_W-1:0] we_req;
        logic [ADDR_W-1:0]               re_addr, we_addr;
        logic [DATA_W-1:0]               we_data;
        logic [STRB_W-1:0]               we_strb;
        logic [1+DATA_W:0]               rexp;
        logic [1:0]                      bexp;
        #1;

        // (a) while in reset: control outputs must be low after the first reset edge
        if (rst_seen && rstn_s === 1'b0) begin
            chk(awready === 1'b0 && wready === 1'b0 && arready === 1'b0,
                "READY outputs not low during reset");
            chk(bvalid === 1'b0 && rvalid === 1'b0, "BVALID/RVALID not low during reset");
            chk(reg_we === 1'b0 && reg_re === 1'b0, "reg_we/reg_re not low during reset");
        end

        if (!rstn) begin
            // reset: everything restarts from zero (DUT, regfile and model)
            rst_seen = 1'b1;
            busy = (aw_cnt != b_cnt) || (ar_cnt != r_cnt) || (wq.size() != 0) || (rq.size() != 0);
            if (p_ok && busy) cov_reset_busy++;
            wq.delete();  rq.delete();  bq.delete();  rsq.delete();
            aw_cnt = 0;  w_cnt = 0;  b_cnt = 0;  ar_cnt = 0;  r_cnt = 0;  wlat = 0;  rlat = 0;
            mdl[0] = '0;  mdl[1] = '0;  mdl[2] = '0;
            p_ok = 1'b0;
            p_awv = 1'b0; p_awr = 1'b0; p_wv = 1'b0; p_wr = 1'b0; p_arv = 1'b0; p_arr = 1'b0;
            p_bv = 1'b0; p_br = 1'b0; p_rv = 1'b0; p_rr = 1'b0; p_b_hs = 1'b0; p_r_hs = 1'b0;
        end else begin
            aw_hs = awvalid && awready;  w_hs = wvalid && wready;  ar_hs = arvalid && arready;
            b_hs  = bvalid  && bready;   r_hs = rvalid && rready;

            // (b) no X on outputs
            chk(!$isunknown({awready, wready, arready, bvalid, rvalid, reg_we, reg_re}),
                "X/Z on a control output");
            if (bvalid) chk(!$isunknown(bresp), "X/Z on BRESP while BVALID");
            if (rvalid) chk(!$isunknown({rdata, rresp}), "X/Z on RDATA/RRESP while RVALID");

            // (c) VALID held and payload stable until the handshake
            if (p_ok) begin
                if (p_awv && !p_awr) chk(awvalid && awaddr == p_awa, "TB/AXI: AW changed before handshake");
                if (p_wv  && !p_wr)  chk(wvalid && wdata == p_wd && wstrb == p_ws, "TB/AXI: W changed before handshake");
                if (p_arv && !p_arr) chk(arvalid && araddr == p_ara, "TB/AXI: AR changed before handshake");
                if (p_bv  && !p_br)  chk(bvalid && bresp == p_bresp, "DUT: B dropped/changed before BREADY");
                if (p_rv  && !p_rr)  chk(rvalid && rdata == p_rd && rresp == p_rresp, "DUT: R dropped/changed before RREADY");
            end

            // (d) responses
            if (bvalid) chk(bresp != EXOKAY, "BRESP is EXOKAY (not allowed in AXI4-Lite)");
            if (rvalid) chk(rresp != EXOKAY, "RRESP is EXOKAY (not allowed in AXI4-Lite)");
            // response only after the request handshake of an EARLIER cycle (no combinatorial path)
            if (bvalid) chk(aw_cnt > b_cnt && w_cnt > b_cnt, "BVALID without completed AW and W handshakes");
            if (rvalid) chk(ar_cnt > r_cnt, "RVALID without completed AR handshake");

            // (e) DUT-specific rules of this BPI
            chk(!(awready && arready), "AWREADY and ARREADY high together");
            chk(!(bvalid && rvalid),   "BVALID and RVALID high together (more than one outstanding)");
            chk(!(reg_we && reg_re),   "reg_we and reg_re high together");
            chk(aw_hs == w_hs,         "AW and W handshakes not in the same cycle");

            // (f) response latency bound
            if (aw_cnt > b_cnt && !bvalid) wlat++; else wlat = 0;
            if (ar_cnt > r_cnt && !rvalid) rlat++; else rlat = 0;
            chk(wlat <= MAX_LAT, "write response latency exceeded");
            chk(rlat <= MAX_LAT, "read response latency exceeded");

            // (g) scoreboard
            if (aw_hs && w_hs) wq.push_back({awaddr, wdata, wstrb});
            if (ar_hs)         rq.push_back(araddr);

            if (reg_we) begin
                if (wq.size() == 0) chk(1'b0, "native write with no matching AXI write request");
                else begin
                    we_req  = wq.pop_front();
                    we_addr = we_req[ADDR_W+DATA_W+STRB_W-1 -: ADDR_W];
                    we_data = we_req[DATA_W+STRB_W-1 -: DATA_W];
                    we_strb = we_req[STRB_W-1:0];
                    chk(reg_addr == we_addr && reg_wdata == we_data && reg_wstrb == we_strb,
                        "native write (addr/data/strb) differs from the AXI request");
                    ok = m_mapped(we_addr) && (we_addr[4:3] != 2'd3);
                    bexp = ok ? OKAY : SLVERR;
                    if (ok) mdl[we_addr[4:3]] = merge(mdl[we_addr[4:3]], we_data, we_strb);
                    bq.push_back(bexp);
                end
            end

            if (reg_re) begin
                if (rq.size() == 0) chk(1'b0, "native read with no matching AXI read request");
                else begin
                    re_addr = rq.pop_front();
                    chk(reg_addr == re_addr, "native read address differs from the AXI request");
                    if (!m_mapped(re_addr))          rexp = {SLVERR, 64'd0};
                    else case (re_addr[4:3])
                        2'd0:    rexp = {OKAY, mdl[0]};
                        2'd1:    rexp = {OKAY, mdl[1]};
                        2'd2:    rexp = {OKAY, mdl[2]};
                        default: rexp = {OKAY, ID_VALUE};
                    endcase
                    rsq.push_back(rexp);
                end
            end

            if (b_hs) begin
                if (bq.size() == 0) chk(1'b0, "B handshake with no expected response");
                else begin
                    bexp = bq.pop_front();
                    chk(bresp == bexp, $sformatf("BRESP %0d, expected %0d", bresp, bexp));
                    if (bresp == SLVERR) cov_werr++;
                end
            end

            if (r_hs) begin
                if (rsq.size() == 0) chk(1'b0, "R handshake with no expected response");
                else begin
                    rexp = rsq.pop_front();
                    chk(rresp == rexp[DATA_W+1 -: 2], $sformatf("RRESP %0d, expected %0d", rresp, rexp[DATA_W+1 -: 2]));
                    if (rexp[DATA_W+1 -: 2] == OKAY)
                        chk(rdata == rexp[DATA_W-1:0],
                            $sformatf("RDATA 0x%0h, expected 0x%0h", rdata, rexp[DATA_W-1:0]));
                    if (rresp == SLVERR) cov_rerr++;
                end
            end

            // (h) coverage
            if (aw_hs && w_hs) begin
                cov_wr++;
                if (wstrb == '0) cov_wstrb0++;
                if (!m_mapped(awaddr) && awaddr[ADDR_W-1:5] == '0) cov_misal++;
                if (m_mapped(awaddr) && awaddr[4:3] == 2'd3) cov_ro_write++;
            end
            if (ar_hs) begin
                cov_rd++;
                if (!m_mapped(araddr) && araddr[ADDR_W-1:5] == '0) cov_misal++;
            end
            if (awvalid && wvalid && p_b_hs) cov_b2b_wr++;   // next request presented right after B handshake
            if (arvalid && p_r_hs)           cov_b2b_rd++;   // next request presented right after R handshake
            if (awvalid && !wvalid) cov_aw_first++;
            if (wvalid && !awvalid) cov_w_first++;
            if (arvalid && awvalid && wvalid) cov_collision++;
            if (bvalid && !bready) cov_bstall++;
            if (rvalid && !rready) cov_rstall++;

            // handshake counters (updated after the checks, so they only reflect earlier cycles)
            if (aw_hs) aw_cnt++;
            if (w_hs)  w_cnt++;
            if (b_hs)  b_cnt++;
            if (ar_hs) ar_cnt++;
            if (r_hs)  r_cnt++;

            // remember this cycle
            p_ok = 1'b1;
            p_awv = awvalid; p_awr = awready; p_awa = awaddr;
            p_wv = wvalid;   p_wr = wready;   p_wd = wdata;  p_ws = wstrb;
            p_arv = arvalid; p_arr = arready; p_ara = araddr;
            p_bv = bvalid;   p_br = bready;   p_bresp = bresp;
            p_rv = rvalid;   p_rr = rready;   p_rd = rdata;  p_rresp = rresp;
            p_b_hs = b_hs;   p_r_hs = r_hs;
        end
    end

    // ------------------------------------------------------------- directed-test helpers
    task automatic dwrite_ex(input logic [ADDR_W-1:0] a, input logic [DATA_W-1:0] d,
                             input logic [STRB_W-1:0] s, input logic [1:0] exp_resp,
                             input int unsigned aw_dly, input int unsigned w_dly,
                             input int unsigned p_rdy);
        logic [1:0] r;
        bit         ab;
        begin
            axi_write(a, d, s, aw_dly, w_dly, p_rdy, r, ab);
            chk(!ab, "directed write aborted");
            chk(r === exp_resp, $sformatf("write 0x%0h: BRESP %0d, expected %0d", a, r, exp_resp));
        end
    endtask

    task automatic dwrite(input logic [ADDR_W-1:0] a, input logic [DATA_W-1:0] d,
                          input logic [STRB_W-1:0] s, input logic [1:0] exp_resp);
        begin
            dwrite_ex(a, d, s, exp_resp, 0, 0, 100);
        end
    endtask

    task automatic dread_ex(input logic [ADDR_W-1:0] a, input logic [DATA_W-1:0] exp_data,
                            input logic [1:0] exp_resp, input int unsigned ar_dly,
                            input int unsigned p_rdy);
        logic [1:0]        r;
        logic [DATA_W-1:0] d;
        bit                ab;
        begin
            axi_read(a, ar_dly, p_rdy, d, r, ab);
            chk(!ab, "directed read aborted");
            chk(r === exp_resp, $sformatf("read 0x%0h: RRESP %0d, expected %0d", a, r, exp_resp));
            if (exp_resp == OKAY)
                chk(d === exp_data, $sformatf("read 0x%0h: data 0x%0h, expected 0x%0h", a, d, exp_data));
        end
    endtask

    task automatic dread(input logic [ADDR_W-1:0] a, input logic [DATA_W-1:0] exp_data,
                         input logic [1:0] exp_resp);
        begin
            dread_ex(a, exp_data, exp_resp, 0, 100);
        end
    endtask

    task automatic idle(input int unsigned n);
        begin
            repeat (n) @(negedge clk);
        end
    endtask

    // ------------------------------------------------------------- phase 1: directed
    task automatic directed_tests();
        logic [DATA_W-1:0] expv, pat;
        logic [ADDR_W-1:0] bad_a [0:11];
        int unsigned i, j;
        begin
            $display("[%0t] phase 1: directed tests", $time);

            // reset values
            dread(REG0, 64'd0, OKAY);  dread(REG1, 64'd0, OKAY);  dread(REG2, 64'd0, OKAY);
            dread(IDREG, ID_VALUE, OKAY);

            // write / read-back of each RW register
            dwrite(REG0, 64'h0123_4567_89AB_CDEF, 8'hFF, OKAY);
            dwrite(REG1, 64'hFEDC_BA98_7654_3210, 8'hFF, OKAY);
            dwrite(REG2, 64'hA5A5_5A5A_F0F0_0F0F, 8'hFF, OKAY);
            dread(REG0, 64'h0123_4567_89AB_CDEF, OKAY);
            dread(REG1, 64'hFEDC_BA98_7654_3210, OKAY);
            dread(REG2, 64'hA5A5_5A5A_F0F0_0F0F, OKAY);

            // byte strobes, one byte at a time, then WSTRB = 0
            dwrite(REG2, 64'd0, 8'hFF, OKAY);
            expv = 64'd0;
            for (i = 0; i < 8; i++) begin
                pat  = 64'h1122_3344_5566_7788 + (64'(i) * 64'h0101_0101_0101_0101);
                dwrite(REG2, pat, STRB_W'(1) << i, OKAY);
                expv = merge(expv, pat, STRB_W'(1) << i);
                dread(REG2, expv, OKAY);
            end
            dwrite(REG2, ~64'd0, 8'h00, OKAY);          // WSTRB = 0: no change
            dread(REG2, expv, OKAY);
            dwrite(REG2, 64'hFFFF_FFFF_0000_0000, 8'hF0, OKAY);
            expv = merge(expv, 64'hFFFF_FFFF_0000_0000, 8'hF0);
            dread(REG2, expv, OKAY);

            // read-only register
            dwrite(IDREG, 64'd1, 8'hFF, SLVERR);
            dread(IDREG, ID_VALUE, OKAY);

            // unmapped and misaligned addresses (read and write), registers unaffected
            bad_a[0] = 'h20;  bad_a[1] = 'h28;  bad_a[2] = 'h1000;  bad_a[3] = 'hFFFF_FFF8;
            bad_a[4] = 'h8000_0000;  bad_a[5] = 'h04;  bad_a[6] = 'h0C;  bad_a[7] = 'h01;
            bad_a[8] = 'h1C;  bad_a[9] = 'h07;  bad_a[10] = 'h11;  bad_a[11] = 'h19;
            for (i = 0; i < 12; i++) begin
                dwrite(bad_a[i], 64'hDEAD_BEEF_DEAD_BEEF, 8'hFF, SLVERR);
                dread(bad_a[i], 64'd0, SLVERR);
            end
            dread(REG0, 64'h0123_4567_89AB_CDEF, OKAY);
            dread(REG1, 64'hFEDC_BA98_7654_3210, OKAY);
            dread(REG2, expv, OKAY);

            // AW / W skew: every combination of 0..5 cycles
            for (i = 0; i <= 5; i++)
                for (j = 0; j <= 5; j++) begin
                    pat = {32'hA000_0000 + i, 32'hB000_0000 + j};
                    dwrite_ex(REG0, pat, 8'hFF, OKAY, i, j, 100);
                    dread(REG0, pat, OKAY);
                end

            // READY back-pressure on B and R
            for (i = 0; i < 4; i++) begin
                pat = 64'hC0FF_EE00_0000_0000 + i;
                dwrite_ex(REG1, pat, 8'hFF, OKAY, 0, 0, (i == 0) ? 100 : (i == 1) ? 50 : (i == 2) ? 25 : 10);
                dread_ex(REG1, pat, OKAY, 0, (i == 0) ? 100 : (i == 1) ? 50 : (i == 2) ? 25 : 10);
            end

            // simultaneous read and write presented in the same cycle (different registers)
            fork
                dwrite(REG1, 64'h1111_2222_3333_4444, 8'hFF, OKAY);
                dread(REG2, expv, OKAY);
            join
            dread(REG1, 64'h1111_2222_3333_4444, OKAY);
            // same, with the read delayed by one cycle and the write delayed by one cycle
            fork
                dwrite_ex(REG1, 64'h5555_6666_7777_8888, 8'hFF, OKAY, 1, 1, 100);
                dread_ex(REG2, expv, OKAY, 0, 100);
            join
            fork
                dwrite_ex(REG1, 64'h9999_AAAA_BBBB_CCCC, 8'hFF, OKAY, 0, 0, 100);
                dread_ex(REG2, expv, OKAY, 1, 100);
            join
            dread(REG1, 64'h9999_AAAA_BBBB_CCCC, OKAY);

            // back-to-back writes, then back-to-back reads (no idle cycles)
            for (i = 0; i < 16; i++) dwrite(REG0, 64'(i) * 64'h0001_0001_0001_0001, 8'hFF, OKAY);
            for (i = 0; i < 16; i++) dread(REG0, 64'd15 * 64'h0001_0001_0001_0001, OKAY);

            idle(5);
        end
    endtask

    // ------------------------------------------------------------- phase 2/4: random traffic
    task automatic write_thread(input int unsigned n);
        int unsigned i;
        logic [1:0]  r;
        bit          ab;
        logic [ADDR_W-1:0] a;
        logic [DATA_W-1:0] d;
        logic [STRB_W-1:0] s;
        begin
            for (i = 0; i < n; i++) begin
                if (i % 100 == 0) set_profile(rnd_range(0, 3));
                a = rand_addr();
                d = {rnd32(), rnd32()};
                s = rand_strb();
                axi_write(a, d, s, rand_delay(), rand_delay(), p_ready, r, ab);
                chk(!ab, "random write aborted");
                if (pct(p_gap)) idle(rnd_range(1, max_gap));
            end
        end
    endtask

    task automatic read_thread(input int unsigned n);
        int unsigned i;
        logic [1:0]  r;
        bit          ab;
        logic [DATA_W-1:0] d;
        begin
            for (i = 0; i < n; i++) begin
                axi_read(rand_addr(), rand_delay(), p_ready, d, r, ab);
                chk(!ab, "random read aborted");
                if (pct(p_gap)) idle(rnd_range(1, max_gap));
            end
        end
    endtask

    task automatic random_phase(input int unsigned n);
        begin
            $display("[%0t] random phase: %0d writes and %0d reads, concurrent", $time, n, n);
            fork
                write_thread(n);
                read_thread(n);
            join
            idle(10);
        end
    endtask

    // ------------------------------------------------------------- phase 3: resets
    // Start one transaction, assert reset 'n_before' cycles later, hold it 4 cycles.
    // p_rdy = 0 : the response is never accepted, so the DUT sits in its REPLY state
    // p_rdy = 100 : free-running, so the reset can land in IDLE/ACCEPT/EXEC/REPLY
    task automatic reset_test(input bit is_write, input int unsigned n_before, input int unsigned p_rdy);
        logic [1:0]        r;
        logic [DATA_W-1:0] d;
        bit                ab;
        begin
            fork
                begin
                    if (is_write) axi_write(REG1, 64'hDEAD_BEEF_0BAD_F00D, 8'hFF, 0, 0, p_rdy, r, ab);
                    else          axi_read(REG0, 0, p_rdy, d, r, ab);
                end
                begin
                    repeat (n_before) @(negedge clk);
                    epoch++;                 // tells the masters to let go of every signal
                    rstn = 1'b0;
                    repeat (4) @(negedge clk);
                    rstn = 1'b1;
                end
            join
            idle(2);
            // recovery: registers are back to reset values, the DUT accepts new transactions
            dread(REG0, 64'd0, OKAY);
            dread(REG1, 64'd0, OKAY);
            dread(IDREG, ID_VALUE, OKAY);
            dwrite(REG2, 64'h0123_4567_89AB_CDEF, 8'hFF, OKAY);
            dread(REG2, 64'h0123_4567_89AB_CDEF, OKAY);
            dwrite(REG2, 64'd0, 8'hFF, OKAY);
        end
    endtask

    task automatic reset_phase();
        int unsigned n;
        begin
            $display("[%0t] phase 3: reset in every state", $time);
            for (n = 0; n <= 9; n++) begin
                reset_test(1'b1, n, 0);
                reset_test(1'b1, n, 100);
                reset_test(1'b0, n, 0);
                reset_test(1'b0, n, 100);
            end
        end
    endtask

    // ------------------------------------------------------------- end-of-test checks
    task automatic cov_check(input string name, input int unsigned v);
        begin
            $display("    coverage %-22s %0d", name, v);
            chk(v != 0, {"COVERAGE HOLE: ", name});
        end
    endtask

    task automatic final_checks();
        int unsigned i;
        begin
            idle(10);
            chk(wq.size() == 0 && rq.size() == 0 && bq.size() == 0 && rsq.size() == 0,
                "scoreboard queues not empty at the end");
            chk(aw_cnt == b_cnt && ar_cnt == r_cnt, "unanswered requests at the end");
            for (i = 0; i < 3; i++)
                chk(u_regfile.regs[i] === mdl[i],
                    $sformatf("register %0d: 0x%0h, model 0x%0h", i, u_regfile.regs[i], mdl[i]));
            cov_check("writes",               cov_wr);
            cov_check("reads",                cov_rd);
            cov_check("write SLVERR",         cov_werr);
            cov_check("read SLVERR",          cov_rerr);
            cov_check("AW before W",          cov_aw_first);
            cov_check("W before AW",          cov_w_first);
            cov_check("AR with AW+W valid",   cov_collision);
            cov_check("BVALID stalled",       cov_bstall);
            cov_check("RVALID stalled",       cov_rstall);
            cov_check("WSTRB == 0 write",     cov_wstrb0);
            cov_check("misaligned access",    cov_misal);
            cov_check("write to RO register", cov_ro_write);
            cov_check("reset while busy",     cov_reset_busy);
            cov_check("request right after B",  cov_b2b_wr);
            cov_check("request right after R",  cov_b2b_rd);
        end
    endtask

    // ------------------------------------------------------------- main
    int unsigned n_rand, n_post, seed_v;

    initial begin : main
        seed_v = SEED;  n_rand = NUM_RANDOM;  n_post = NUM_RANDOM_POST;
        void'($value$plusargs("SEED=%d",            seed_v));
        void'($value$plusargs("NUM_RANDOM=%d",      n_rand));
        void'($value$plusargs("NUM_RANDOM_POST=%d", n_post));
        rng = 32'h9E37_79B9 ^ (seed_v * 32'h0101_0101);
        if (rng == 32'd0) rng = 32'd1;
        set_profile(0);
        $display("tb_axil_slave_bpi: SEED=%0d NUM_RANDOM=%0d NUM_RANDOM_POST=%0d", seed_v, n_rand, n_post);

        // initial reset (5 cycles)
        rstn = 1'b0;
        repeat (5) @(negedge clk);
        rstn = 1'b1;
        repeat (2) @(negedge clk);

        directed_tests();
        random_phase(n_rand);
        reset_phase();
        random_phase(n_post);
        final_checks();

        if (errs == 0) $display("TEST PASSED  (%0d writes, %0d reads)", cov_wr, cov_rd);
        else           $display("TEST FAILED  (%0d errors)", errs);
        $finish;
    end

    initial begin : watchdog
        #(TIMEOUT_NS);
        $display("TEST FAILED  (watchdog timeout after %0d ns)", TIMEOUT_NS);
        $finish;
    end

endmodule
