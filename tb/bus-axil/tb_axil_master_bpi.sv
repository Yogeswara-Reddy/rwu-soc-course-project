`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_axil_master_bpi.sv : self-checking testbench for axil_master_bpi
//
//   requester (tasks below) --native--> axil_master_bpi --AXI4-Lite--> slave model
//
// Timing style (race-free in every simulator):
//   * the testbench DRIVES 1 ns after the rising clock edge, like a flip-flop
//     with a clk-to-q delay, so waveforms look like the figures in the AXI spec
//   * the testbench SAMPLES on the falling edge. By then every signal is stable
//     and holds exactly the value the NEXT rising edge will see, so
//     "VALID && READY at the falling edge" = a handshake at the next rising edge
//
// The slave model is deliberately awkward:
//   * READY of AW / W / AR is random per cycle (also high BEFORE VALID), so AW and
//     W are accepted in either order, together or apart
//   * BVALID / RVALID come after a random delay, held until BREADY / RREADY
//   * idle payload buses (RDATA, RRESP, BRESP) carry random garbage
//   * addr bit 7 -> SLVERR, addr bit 8 -> DECERR (bit 8 wins), else OKAY
//   * after every command the requester drives garbage on cmd_* (not valid), so
//     a BPI that uses the live cmd_* instead of its latched copy fails.
//
// What is checked
//   per cycle : VALID held with stable payload until READY, AxPROT, no read and
//               write at the same time, <= 1 outstanding, VALID low in reset,
//               no X on control outputs, rsp_valid is a 1-cycle pulse only while
//               a command is open, cmd_ready low while busy
//   per txn   : slave saw exactly the issued addr/wdata/wstrb, rsp_err matches
//               the slave's response, read data matches a reference memory
//   plus      : minimum latency, reset in each FSM state, coverage bins (a hole
//               is a failure)
//
// Run: +SEED=<n> +NUM=<random txns> (defaults 1 and 2000); +VCD writes tb.vcd
//   $ verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style \
//       tb_axil_master_bpi.sv axil_master_bpi.sv --top-module tb_axil_master_bpi
//   Vivado: add both files, set the top to tb_axil_master_bpi, then "run all".
// -----------------------------------------------------------------------------
module tb_axil_master_bpi;

    localparam int DW = 64;
    localparam int AW = 32;
    localparam logic [2:0] PROT = 3'b101;          // non-default, to see it pass through

    logic clk  = 1'b0;
    logic rstn = 1'b0;
    initial forever #5 clk = ~clk;                 // 10 ns period

    // ---- native side (driven by the requester tasks)
    logic            cmd_valid = 1'b0;
    logic            cmd_we    = 1'b0;
    logic [AW-1:0]   cmd_addr  = '0;
    logic [DW-1:0]   cmd_wdata = '0;
    logic [DW/8-1:0] cmd_wstrb = '0;
    logic            cmd_ready, rsp_valid, rsp_err;
    logic [DW-1:0]   rsp_rdata;

    // ---- AXI4-Lite
    logic            AWVALID, WVALID, ARVALID, BREADY, RREADY;
    logic            AWREADY = 1'b0, WREADY = 1'b0, ARREADY = 1'b0;
    logic            BVALID  = 1'b0, RVALID = 1'b0;
    logic [AW-1:0]   AWADDR, ARADDR;
    logic [2:0]      AWPROT, ARPROT;
    logic [DW-1:0]   WDATA;
    logic [DW/8-1:0] WSTRB;
    logic [1:0]      BRESP = '0, RRESP = '0;
    logic [DW-1:0]   RDATA = '0;

    axil_master_bpi #(.DATA_W(DW), .ADDR_W(AW), .PROT(PROT)) dut (
        .ACLK(clk), .ARESETn(rstn),
        .cmd_valid, .cmd_ready, .cmd_we, .cmd_addr, .cmd_wdata, .cmd_wstrb,
        .rsp_valid, .rsp_rdata, .rsp_err,
        .AWVALID, .AWREADY, .AWADDR, .AWPROT,
        .WVALID,  .WREADY,  .WDATA,  .WSTRB,
        .BVALID,  .BREADY,  .BRESP,
        .ARVALID, .ARREADY, .ARADDR, .ARPROT,
        .RVALID,  .RREADY,  .RDATA,  .RRESP
    );

    // ---------------------------------------------------------------------
    // utilities: random numbers, check counters
    // ---------------------------------------------------------------------
    int unsigned rng = 32'h2545F491;
    function automatic int unsigned rnd();         // xorshift32
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return rng;
    endfunction
    function automatic bit chance(input int pct);  // true with probability pct %
        return (rnd() % 100) < pct;
    endfunction
    function automatic logic       rbit();  logic [31:0] r; r = rnd(); return r[0];   endfunction
    function automatic logic [1:0] r2();    logic [31:0] r; r = rnd(); return r[1:0]; endfunction
    function automatic logic [7:0] rbyte(); logic [31:0] r; r = rnd(); return r[7:0]; endfunction

    int checks = 0;
    int errors = 0;
    task automatic check_true(input logic cond, input string what);
        checks++;
        if (cond !== 1'b1) begin
            errors++;
            if (errors <= 25) $display("FAIL @%0d ns: %s", $time, what);
        end
    endtask
    task automatic check_eq(input logic [DW-1:0] got, input logic [DW-1:0] exp, input string what);
        checks++;
        if (got !== exp) begin
            errors++;
            if (errors <= 25) $display("FAIL @%0d ns: %s: got %h, expected %h", $time, what, got, exp);
        end
    endtask
    task automatic fatal(input string what);
        $display("FAIL @%0d ns: %s", $time, what);
        $display("FAIL: aborted after %0d checks, %0d errors", checks, errors + 1);
        $finish;
    endtask

    // ---------------------------------------------------------------------
    // AXI4-Lite slave model (posedge, nonblocking outputs)
    // ---------------------------------------------------------------------
    int p_aw = 100, p_w = 100, p_ar = 100, p_b = 100, p_r = 100;   // % per cycle
    task automatic set_mode(input int aw, input int w, input int ar, input int b, input int r);
        p_aw = aw; p_w = w; p_ar = ar; p_b = b; p_r = r;
    endtask

    logic [DW-1:0]   bfm_mem [0:15];               // index = addr[6:3]
    logic            aw_got = 0, w_got = 0, ar_got = 0, b_sched = 0, r_sched = 0;
    logic [AW-1:0]   seen_aw_addr, seen_ar_addr;
    logic [DW-1:0]   seen_w_data;
    logic [DW/8-1:0] seen_w_strb;
    logic [1:0]      b_resp_q, r_resp_q, junk2;
    logic [DW-1:0]   r_data_q;
    logic            bv_n, rv_n;
    logic            n_awready, n_wready, n_arready;
    logic [1:0]      n_bresp, n_rresp;
    logic [DW-1:0]   n_rdata;

    function automatic logic [1:0] resp_of(input logic [AW-1:0] a);
        return a[8] ? 2'b11 : (a[7] ? 2'b10 : 2'b00);
    endfunction

    // falling edge: look at what the coming rising edge will see, decide the next outputs
    always @(negedge clk) begin
        if (!rstn) begin
            n_awready = 0;  n_wready = 0;  n_arready = 0;  bv_n = 0;  rv_n = 0;
            n_bresp = '0;   n_rresp = '0;  n_rdata = '0;
            aw_got = 0;  w_got = 0;  ar_got = 0;  b_sched = 0;  r_sched = 0;
        end else begin
            // 1) handshakes happening at the coming edge
            if (AWVALID && AWREADY) begin aw_got = 1; seen_aw_addr = AWADDR; end
            if (WVALID  && WREADY ) begin w_got  = 1; seen_w_data = WDATA; seen_w_strb = WSTRB; end
            if (ARVALID && ARREADY) begin ar_got = 1; seen_ar_addr = ARADDR; end
            // 2) both write channels accepted -> perform the write, schedule B
            if (aw_got && w_got && !b_sched) begin
                b_resp_q = resp_of(seen_aw_addr);
                if (b_resp_q == 2'b00)
                    for (int b = 0; b < DW/8; b++)
                        if (seen_w_strb[b]) bfm_mem[seen_aw_addr[6:3]][8*b +: 8] = seen_w_data[8*b +: 8];
                b_sched = 1;  aw_got = 0;  w_got = 0;
            end
            if (ar_got && !r_sched) begin
                r_resp_q = resp_of(seen_ar_addr);
                r_data_q = (r_resp_q == 2'b00) ? bfm_mem[seen_ar_addr[6:3]] : {rnd(), rnd()};
                r_sched = 1;  ar_got = 0;
            end
            // 3) responses: hold until accepted, otherwise start one after a random delay
            bv_n = BVALID && !BREADY;
            if (!BVALID && b_sched && chance(p_b)) begin bv_n = 1; b_sched = 0; end
            rv_n = RVALID && !RREADY;
            if (!RVALID && r_sched && chance(p_r)) begin rv_n = 1; r_sched = 0; end
            n_bresp = bv_n ? b_resp_q : r2();                // garbage while not valid
            n_rresp = rv_n ? r_resp_q : r2();
            n_rdata = rv_n ? r_data_q : {rnd(), rnd()};
            // 4) READY: random, may be high before VALID; closed while a txn is in progress
            n_awready = !aw_got && !b_sched && !bv_n && chance(p_aw);
            n_wready  = !w_got  && !b_sched && !bv_n && chance(p_w);
            n_arready = !ar_got && !r_sched && !rv_n && chance(p_ar);
        end
    end

    // 1 ns after the rising edge the new outputs appear
    always @(posedge clk) begin
        #1;
        AWREADY = n_awready;  WREADY = n_wready;  ARREADY = n_arready;
        BVALID  = bv_n;       BRESP  = n_bresp;
        RVALID  = rv_n;       RRESP  = n_rresp;   RDATA = n_rdata;
    end

    // ---------------------------------------------------------------------
    // monitor: protocol rules, sampled at every falling edge (= values the next rising edge sees)
    // ---------------------------------------------------------------------
    logic            prev_rstn = 1'b0;
    int              rst_run = 0;
    logic            p_awv = 0, p_awr = 0, p_wv = 0, p_wr = 0, p_arv = 0, p_arr = 0;
    logic [AW-1:0]   p_awaddr, p_araddr;
    logic [DW-1:0]   p_wdata;
    logic [DW/8-1:0] p_wstrb;
    int              aw_cnt = 0, w_cnt = 0, ar_cnt = 0, b_cnt = 0, r_cnt = 0;
    logic            aw_seen = 0, w_seen = 0, cmd_open = 0, p_rsp_valid = 0;
    int              bwait = 0, rwait = 0;
    logic            aw_hs, w_hs, ar_hs, b_hs, r_hs;
    logic [6:0]      ctrl_vec;                 // (vector: $isunknown on a concatenation is buggy in Icarus 12)
    // coverage bins
    int c_aw_first, c_w_first, c_same, c_b_late, c_r_late, c_b2b, c_cmd_wait;
    int c_err_slv_w, c_err_slv_r, c_err_dec_w, c_err_dec_r;
    int c_rst [8];                             // [0..3] write, [4..7] read: reset in IDLE/REQ/RESP/DONE

    always @(negedge clk) begin
        aw_hs = AWVALID && AWREADY;   w_hs = WVALID && WREADY;   ar_hs = ARVALID && ARREADY;
        b_hs  = BVALID  && BREADY;    r_hs = RVALID && RREADY;

        ctrl_vec = {AWVALID, WVALID, ARVALID, BREADY, RREADY, cmd_ready, rsp_valid};
        if (rst_run >= 1)
            check_true(!$isunknown(ctrl_vec), "X/Z on a control output after reset");
        if (prev_rstn) begin
            if (p_awv && !p_awr) check_true(AWVALID && AWADDR == p_awaddr,
                                            "AW dropped or changed before AWREADY");
            if (p_wv  && !p_wr ) check_true(WVALID && WDATA == p_wdata && WSTRB == p_wstrb,
                                            "W dropped or changed before WREADY");
            if (p_arv && !p_arr) check_true(ARVALID && ARADDR == p_araddr,
                                            "AR dropped or changed before ARREADY");
        end
        if (rst_run >= 1 && !rstn)
            check_true(!AWVALID && !WVALID && !ARVALID, "VALID high while in reset");
        if (rst_run >= 1) begin
            check_true(AWPROT === PROT && ARPROT === PROT, "AxPROT not driven with PROT");
            check_true(!(ARVALID && (AWVALID || WVALID)), "read and write requests at the same time");
        end

        if (!rstn) begin
            aw_cnt = 0; w_cnt = 0; ar_cnt = 0; b_cnt = 0; r_cnt = 0;
            aw_seen = 0; w_seen = 0; cmd_open = 0; bwait = 0; rwait = 0;
        end else begin
            // one outstanding transaction
            if (aw_hs) check_true(aw_cnt == b_cnt && ar_cnt == r_cnt, "second request issued before the response (AW)");
            if (w_hs ) check_true(w_cnt  == b_cnt && ar_cnt == r_cnt, "second request issued before the response (W)");
            if (ar_hs) check_true(ar_cnt == r_cnt && aw_cnt == b_cnt && w_cnt == b_cnt,
                                  "second request issued before the response (AR)");
            // coverage: order of AW / W acceptance
            if (aw_hs && w_hs)             c_same++;
            else if (aw_hs && !w_seen)     c_aw_first++;
            else if (w_hs  && !aw_seen)    c_w_first++;
            if (aw_hs) aw_seen = 1;
            if (w_hs)  w_seen  = 1;
            if (BREADY && !BVALID) bwait++;
            if (RREADY && !RVALID) rwait++;
            if (b_hs) begin if (bwait >= 2) c_b_late++; bwait = 0; aw_seen = 0; w_seen = 0; end
            if (r_hs) begin if (rwait >= 2) c_r_late++; rwait = 0; end
            aw_cnt += aw_hs;  w_cnt += w_hs;  ar_cnt += ar_hs;  b_cnt += b_hs;  r_cnt += r_hs;

            // native side
            if (cmd_ready) check_true(!cmd_open, "cmd_ready high while a transaction is open");
            if (rsp_valid) begin
                check_true(cmd_open,     "rsp_valid without an open command");
                check_true(!p_rsp_valid, "rsp_valid longer than one cycle");
                cmd_open = 0;
            end
            if (cmd_valid && !cmd_ready) c_cmd_wait++;
            if (cmd_valid && cmd_ready) begin
                cmd_open = 1;
                if (p_rsp_valid) c_b2b++;
            end
        end

        if (!rstn) rst_run++; else rst_run = 0;
        prev_rstn = rstn;
        p_awv = AWVALID;  p_awr = AWREADY;  p_awaddr = AWADDR;
        p_wv  = WVALID;   p_wr  = WREADY;   p_wdata = WDATA;  p_wstrb = WSTRB;
        p_arv = ARVALID;  p_arr = ARREADY;  p_araddr = ARADDR;
        p_rsp_valid = rsp_valid;
    end

    // ---------------------------------------------------------------------
    // requester: issue a command, wait for the response, check everything
    // ---------------------------------------------------------------------
    logic [DW-1:0] ref_mem [0:15];
    time           t_cmd_hs, t_rsp;
    int            lat;                              // clock edges, command accepted -> rsp_valid

    // The requester always runs 1 ns after a rising edge ("tick"), and samples at falling edges.
    task automatic tick();
        @(posedge clk);
        #1;
    endtask

    task automatic issue(input logic we, input logic [AW-1:0] a, input logic [DW-1:0] d,
                         input logic [DW/8-1:0] s);
        cmd_valid = 1'b1;  cmd_we = we;  cmd_addr = a;  cmd_wdata = d;  cmd_wstrb = s;
    endtask

    // wait for the command handshake, then drive garbage on the (now invalid) cmd_* bus
    task automatic finish_send();
        int n = 0;
        do begin
            @(negedge clk);                          // cmd_ready as the coming edge will see it
            n = n + 1;
            if (n > 2000) fatal("timeout waiting for cmd_ready");
        end while (!cmd_ready);
        t_cmd_hs = $time + 5;                        // time of that rising edge
        tick();                                      // just after the handshake edge
        cmd_valid = 1'b0;
        cmd_we    = rbit();
        cmd_addr  = rnd();
        cmd_wdata = {rnd(), rnd()};
        cmd_wstrb = rbyte();
    endtask

    // wait for the response of a command and check it against the model
    task automatic wait_check(input logic we, input logic [AW-1:0] a, input logic [DW-1:0] d,
                              input logic [DW/8-1:0] s);
        int n = 0;
        logic [1:0] exp_resp;
        logic [3:0] idx;
        do begin
            @(negedge clk);                          // rsp_valid as the coming edge will see it
            n = n + 1;
            if (n > 2000) fatal("timeout waiting for rsp_valid");
        end while (!rsp_valid);
        t_rsp    = $time + 5;
        lat      = int'((t_rsp - t_cmd_hs) / 10);
        exp_resp = resp_of(a);
        idx      = a[6:3];
        check_true(rsp_err === exp_resp[1], we ? "write: rsp_err does not match BRESP"
                                               : "read: rsp_err does not match RRESP");
        if (we) begin
            check_eq(AW'(seen_aw_addr), AW'(a), "slave saw a different AWADDR");
            check_eq(seen_w_data,       d,      "slave saw different WDATA");
            check_eq(DW'(seen_w_strb),  DW'(s), "slave saw different WSTRB");
            if (exp_resp == 2'b10) c_err_slv_w++;
            if (exp_resp == 2'b11) c_err_dec_w++;
            if (exp_resp == 2'b00)
                for (int b = 0; b < DW/8; b++)
                    if (s[b]) ref_mem[idx][8*b +: 8] = d[8*b +: 8];
        end else begin
            check_eq(AW'(seen_ar_addr), AW'(a), "slave saw a different ARADDR");
            if (exp_resp == 2'b10) c_err_slv_r++;
            if (exp_resp == 2'b11) c_err_dec_r++;
            if (exp_resp == 2'b00) check_eq(rsp_rdata, ref_mem[idx], "read data mismatch");
        end
        tick();                                      // the response is consumed at that edge
    endtask

    task automatic txn(input logic we, input logic [AW-1:0] a, input logic [DW-1:0] d,
                       input logic [DW/8-1:0] s);
        issue(we, a, d, s);
        finish_send();
        wait_check(we, a, d, s);
    endtask

    // B is presented while A is still in flight: the BPI must hold it off
    task automatic txn_pair(input logic we_a, input logic [AW-1:0] a_a, input logic [DW-1:0] d_a,
                            input logic [DW/8-1:0] s_a,
                            input logic we_b, input logic [AW-1:0] a_b, input logic [DW-1:0] d_b,
                            input logic [DW/8-1:0] s_b);
        issue(we_a, a_a, d_a, s_a);
        finish_send();
        issue(we_b, a_b, d_b, s_b);                  // cmd_valid high again, cmd_ready is low now
        wait_check(we_a, a_a, d_a, s_a);
        finish_send();
        wait_check(we_b, a_b, d_b, s_b);
    endtask

    // ---------------------------------------------------------------------
    // tests
    // ---------------------------------------------------------------------
    task automatic t_reset_values();
        check_true(cmd_ready === 1'b1,   "after reset: cmd_ready should be high");
        check_true(rsp_valid === 1'b0,   "after reset: rsp_valid should be low");
        check_true(!AWVALID && !WVALID && !ARVALID && !BREADY && !RREADY, "after reset: AXI outputs should be low");
    endtask

    task automatic t_basic();
        set_mode(100, 100, 100, 100, 100);
        txn(1, 32'h00, 64'h0123_4567_89ab_cdef, 8'hff);
        check_true(lat == 3, "fast slave: write latency should be 3 clock edges");
        txn(0, 32'h00, '0, '0);
        check_true(lat == 3, "fast slave: read latency should be 3 clock edges");
        $display("      latency (command accepted -> rsp_valid) with an always-ready slave: %0d clock edges", lat);
        txn(1, 32'h08, 64'hfedc_ba98_7654_3210, 8'hff);
        txn(0, 32'h08, '0, '0);
        txn(0, 32'h00, '0, '0);
    endtask

    task automatic t_strobes();
        txn(1, 32'h10, 64'h1122_3344_5566_7788, 8'hff);
        txn(1, 32'h10, 64'haabb_ccdd_eeff_9900, 8'b0000_0101);
        txn(0, 32'h10, '0, '0);
        txn(1, 32'h10, 64'hdead_beef_dead_beef, 8'b1000_0001);
        txn(0, 32'h10, '0, '0);
        txn(1, 32'h10, 64'h0, 8'h00);                // no byte enabled: memory unchanged
        txn(0, 32'h10, '0, '0);
    endtask

    task automatic t_errors();
        txn(1, 32'h80,  64'h1111_1111_1111_1111, 8'hff);    // SLVERR
        txn(0, 32'h80,  '0, '0);
        txn(1, 32'h100, 64'h2222_2222_2222_2222, 8'hff);    // DECERR
        txn(0, 32'h100, '0, '0);
        txn(1, 32'h188, 64'h3333_3333_3333_3333, 8'hff);    // both bits: DECERR
        txn(0, 32'h188, '0, '0);
        txn(0, 32'h10, '0, '0);                             // untouched
        txn(0, 32'h08, '0, '0);
    endtask

    task automatic t_modes();
        for (int rep = 0; rep < 3; rep++) begin
            for (int m = 0; m < 6; m++) begin
                case (m)
                    0: set_mode(100,  20, 100, 100, 100);   // AW first
                    1: set_mode( 20, 100, 100, 100, 100);   // W first
                    2: set_mode( 20,  20,  20,  20,  20);   // everything slow
                    3: set_mode(100, 100, 100,  10, 100);   // slow B
                    4: set_mode(100, 100, 100, 100,  10);   // slow R
                    default: set_mode(100, 100, 100, 100, 100);
                endcase
                txn(1, 32'(8 * m), {rnd(), rnd()}, 8'hff);
                txn(0, 32'(8 * m), '0, '0);
            end
        end
        set_mode(100, 100, 100, 100, 100);
    endtask

    task automatic t_eager();
        set_mode(100, 100, 100, 100, 100);
        txn_pair(1, 32'h20, 64'h0a0a_0a0a_0a0a_0a0a, 8'hff,  0, 32'h20, '0, '0);
        txn_pair(0, 32'h20, '0, '0,                          1, 32'h28, 64'h0b0b_0b0b_0b0b_0b0b, 8'hff);
        txn(0, 32'h28, '0, '0);
        set_mode(20, 20, 20, 20, 20);
        txn_pair(1, 32'h30, 64'h0c0c_0c0c_0c0c_0c0c, 8'hff,  0, 32'h30, '0, '0);
    endtask

    task automatic t_random(input int n);
        logic            we;
        logic [AW-1:0]   a;
        logic [DW-1:0]   d;
        logic [DW/8-1:0] s;
        for (int i = 0; i < n; i++) begin
            if (chance(25)) set_mode(100, 100, 100, 100, 100);
            else            set_mode(10 + rnd() % 91, 10 + rnd() % 91, 10 + rnd() % 91,
                                     10 + rnd() % 91, 10 + rnd() % 91);
            we = rbit();
            a  = 32'(8 * (rnd() % 16));
            if (chance(20)) a |= 32'(rnd() % 8);                   // low address bits pass through unchanged
            if (chance(10)) a |= chance(50) ? 32'h80 : 32'h100;    // error responses
            d  = {rnd(), rnd()};
            s  = chance(30) ? 8'hff : rbyte();
            if (chance(25)) repeat (rnd() % 4) tick();     // idle gaps
            if (chance(12)) txn_pair(we, a, d, s, rbit(), 32'(8 * (rnd() % 16)), {rnd(), rnd()}, rbyte());
            else            txn(we, a, d, s);
        end
        set_mode(100, 100, 100, 100, 100);
    endtask

    // reset asserted while the FSM is in the given state (0 IDLE, 1 REQ, 2 RESP, 3 DONE)
    // while a write (wr = 1) or a read (wr = 0) is in flight
    task automatic reset_in(input int target, input logic wr);
        logic [AW-1:0]   a = 32'h78;                    // index 15
        logic [DW-1:0]   d = 64'ha5a5_5a5a_1234_5678;
        logic [1:0]      ns;
        logic            hs, hit;
        int              n = 0;
        case (target)
            1:       set_mode(  0,   0,   0, 100, 100);  // slave never accepts: stay in REQ
            2:       set_mode(100, 100, 100,   0,   0);  // slave never responds: stay in RESP
            default: set_mode(100, 100, 100, 100, 100);
        endcase
        if (target != 0) issue(wr, a, d, 8'hff);
        do begin
            @(negedge clk);                           // what the coming edge will do
            ns  = dut.next;                           // state the FSM enters at that edge
            hs  = cmd_valid && cmd_ready;
            hit = (2'(ns) == 2'(target == 1 ? 1 : target == 2 ? 3 : target == 3 ? 2 : 0));
            tick();                                   // just after that edge
            if (hs) cmd_valid = 1'b0;
            n = n + 1;
            if (n > 200 && !hit) fatal("reset_in: FSM never reached the target state");
        end while (!hit);
        c_rst[target + (wr ? 0 : 4)]++;
        rstn      = 1'b0;                             // the FSM is now in the target state
        cmd_valid = 1'b0;
        repeat (2) tick();
        rstn      = 1'b1;
        repeat (3) tick();
        t_reset_values();
        set_mode(100, 100, 100, 100, 100);
        // the write reached the slave only if it got past REQ
        if (target >= 2 && wr) ref_mem[15] = d;
        txn(0, a, '0, '0);
        txn(1, 32'h78, 64'h0123_0123_4567_4567, 8'hff);     // and the BPI still works
        txn(0, 32'h78, '0, '0);
    endtask

    task automatic cover_check(input int count, input string name);
        checks++;
        if (count == 0) begin
            errors++;
            $display("FAIL: coverage hole: %s", name);
        end
    endtask

    // ---------------------------------------------------------------------
    // main
    // ---------------------------------------------------------------------
    int seed = 1, num = 2000;
    initial begin
        if ($test$plusargs("VCD")) begin $dumpfile("tb.vcd"); $dumpvars(0, tb_axil_master_bpi); end
        if ($value$plusargs("SEED=%d", seed)) ;
        if ($value$plusargs("NUM=%d",  num))  ;
        rng ^= 32'(seed) * 32'h9E3779B1;
        if (rng == 0) rng = 1;
        for (int i = 0; i < 16; i++) begin bfm_mem[i] = '0; ref_mem[i] = '0; end
        c_aw_first = 0; c_w_first = 0; c_same = 0; c_b_late = 0; c_r_late = 0; c_b2b = 0; c_cmd_wait = 0;
        c_err_slv_w = 0; c_err_slv_r = 0; c_err_dec_w = 0; c_err_dec_r = 0;
        for (int i = 0; i < 8; i++) c_rst[i] = 0;
        $display("axil_master_bpi testbench, SEED=%0d NUM=%0d", seed, num);

        repeat (3) tick();
        rstn = 1'b1;
        repeat (3) tick();

        $display("phase 1: reset values and directed tests");
        t_reset_values();
        t_basic();
        t_strobes();
        t_errors();
        $display("phase 2: slave delay modes and early next command");
        t_modes();
        t_eager();
        $display("phase 3: random traffic");
        t_random(num);
        $display("phase 4: reset in every FSM state");
        for (int t = 0; t < 4; t++) begin
            reset_in(t, 1'b1);                       // write in flight
            reset_in(t, 1'b0);                       // read in flight
        end
        $display("phase 5: random traffic again");
        t_random(num / 4);
        repeat (5) tick();

        // coverage: every bin must have been hit
        $display("coverage: AW first %0d, W first %0d, same edge %0d, late B %0d, late R %0d, back-to-back cmd %0d, cmd held while busy %0d",
                 c_aw_first, c_w_first, c_same, c_b_late, c_r_late, c_b2b, c_cmd_wait);
        $display("          SLVERR wr/rd %0d/%0d, DECERR wr/rd %0d/%0d", c_err_slv_w, c_err_slv_r, c_err_dec_w, c_err_dec_r);
        $display("          reset in IDLE/REQ/RESP/DONE: write %0d/%0d/%0d/%0d, read %0d/%0d/%0d/%0d",
                 c_rst[0], c_rst[1], c_rst[2], c_rst[3], c_rst[4], c_rst[5], c_rst[6], c_rst[7]);
        cover_check(c_aw_first, "AW accepted before W");
        cover_check(c_w_first,  "W accepted before AW");
        cover_check(c_same,     "AW and W accepted on the same edge");
        cover_check(c_b_late,   "BREADY waiting >= 2 cycles for BVALID");
        cover_check(c_r_late,   "RREADY waiting >= 2 cycles for RVALID");
        cover_check(c_b2b,      "command accepted right after a response");
        cover_check(c_cmd_wait, "cmd_valid held while cmd_ready low");
        cover_check(c_err_slv_w, "SLVERR on write");
        cover_check(c_err_slv_r, "SLVERR on read");
        cover_check(c_err_dec_w, "DECERR on write");
        cover_check(c_err_dec_r, "DECERR on read");
        for (int i = 0; i < 8; i++) cover_check(c_rst[i], "reset in each FSM state, for a write and for a read");

        if (errors == 0) $display("PASS: all %0d checks passed", checks);
        else             $display("FAIL: %0d of %0d checks failed", errors, checks);
        $finish;
    end

    // global watchdog
    initial begin
        #200_000_000;
        fatal("global timeout");
    end

endmodule
