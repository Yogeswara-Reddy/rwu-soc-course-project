`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_axil_xbar.sv : self-checking stress testbench for axil_xbar (2 masters x 3 slaves)
//
//   AXI master model 0 --\                          /-- AXI slave model 0 (4 KiB @ 0x4000_0000)
//                         > axil_xbar (+axil_skid) <--- AXI slave model 1 (4 KiB @ 0x4000_1000)
//   AXI master model 1 --/                          \-- AXI slave model 2 (4 KiB @ 0x4000_2000)
//
// The models are deliberately awkward, so the crossbar is exercised well beyond
// what the (well-behaved) BPIs will ever do:
//   masters: AW and W of a write are issued independently (W may come first),
//            up to 2 writes in flight, BREADY / RREADY random and often low
//   slaves : READY of AW / W / AR random per cycle (also high BEFORE VALID),
//            B / R after random delays, garbage on idle payload buses,
//            offset bit 7 -> SLVERR, offset bit 8 -> DECERR (from the slave itself)
//
// Same timing style as the other benches: the models drive 1 ns after the rising
// edge and everything is sampled on the falling edge (= what the next rising edge
// will see).
//
// Traffic: master m only touches registers whose index bit 0 equals m
// (offset bit 3), so the two masters never write the same register and the
// reference memory is exact although they run concurrently and hit the same
// slaves. The ADDRESS MAP, ROUTING, ARBITRATION, DECERR and RESET behaviour are
// what is under test.
//
// Checks
//   * every response code and every read value (reference memory per slave)
//   * a slave only ever sees addresses of its own window; PROT passes through
//   * at most one write and one read in flight per slave; one AW and one W per write
//   * VALID held with stable payload until READY on every xbar output channel
//   * no response before the request is complete; reset empties everything
//   * no combinatorial input-to-output path (REG_PORTS=1): outputs sampled just after
//     the clock edge and again at the falling edge must be identical
//   * round robin: two masters hammering one slave get alternating grants
//   * bounded latency; coverage bins (a hole is a failure)
//
// Run: +SEED=<n> +BATCHES=<per master> (defaults 1 and 400); +VCD writes tb.vcd
//   $ verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style tb_axil_xbar.sv \
//       axil_xbar.sv axil_skid.sv --top-module tb_axil_xbar
//   REG_PORTS=0 variant (no skid buffers): add -DREG_PORTS=0 (the no-comb-path check is then skipped)
// -----------------------------------------------------------------------------
`ifndef REG_PORTS
`define REG_PORTS 1
`endif

// =============================================================================
// randomized AXI4-Lite slave model
// =============================================================================
module axil_slave_model #(
    parameter int unsigned SEED = 1
) (
    input  logic        clk,
    input  logic        rstn,
    input  int          p_aw, p_w, p_ar, p_b, p_r,      // % per cycle
    input  logic        AWVALID,
    output logic        AWREADY,
    input  logic [31:0] AWADDR,
    input  logic        WVALID,
    output logic        WREADY,
    input  logic [63:0] WDATA,
    input  logic [7:0]  WSTRB,
    output logic        BVALID,
    input  logic        BREADY,
    output logic [1:0]  BRESP,
    input  logic        ARVALID,
    output logic        ARREADY,
    input  logic [31:0] ARADDR,
    output logic        RVALID,
    input  logic        RREADY,
    output logic [63:0] RDATA,
    output logic [1:0]  RRESP
);
    int unsigned rng = SEED * 32'h9E3779B1 + 1;
    function automatic int unsigned rnd();
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        return rng;
    endfunction
    function automatic bit chance(input int pct);
        return (rnd() % 100) < pct;
    endfunction
    function automatic logic [1:0] resp_of(input logic [31:0] a);
        return a[8] ? 2'b11 : (a[7] ? 2'b10 : 2'b00);
    endfunction

    logic [63:0] mem [0:15];
    logic        aw_got = 0, w_got = 0, ar_got = 0, b_sched = 0, r_sched = 0;
    logic [31:0] aw_a, ar_a;
    logic [63:0] w_d, r_d;
    logic [7:0]  w_s;
    logic [1:0]  b_r, r_r;
    logic        n_awr = 0, n_wr = 0, n_arr = 0, bv_n = 0, rv_n = 0;
    logic [1:0]  n_bresp = 0, n_rresp = 0;
    logic [63:0] n_rdata = 0;
    logic [31:0] junk;

    initial begin
        for (int i = 0; i < 16; i++) mem[i] = '0;
        AWREADY = 0; WREADY = 0; ARREADY = 0; BVALID = 0; RVALID = 0; BRESP = 0; RRESP = 0; RDATA = 0;
    end

    // falling edge: see what the coming rising edge sees, decide the next outputs
    always @(negedge clk) begin
        if (!rstn) begin
            n_awr = 0; n_wr = 0; n_arr = 0; bv_n = 0; rv_n = 0; n_bresp = 0; n_rresp = 0; n_rdata = 0;
            aw_got = 0; w_got = 0; ar_got = 0; b_sched = 0; r_sched = 0;
            for (int i = 0; i < 16; i++) mem[i] = '0;          // peripherals are reset with the system
        end else begin
            if (AWVALID && AWREADY) begin aw_got = 1; aw_a = AWADDR; end
            if (WVALID  && WREADY ) begin w_got  = 1; w_d = WDATA; w_s = WSTRB; end
            if (ARVALID && ARREADY) begin ar_got = 1; ar_a = ARADDR; end
            if (aw_got && w_got && !b_sched) begin
                b_r = resp_of(aw_a);
                if (b_r == 2'b00)
                    for (int b = 0; b < 8; b++)
                        if (w_s[b]) mem[aw_a[6:3]][8*b +: 8] = w_d[8*b +: 8];
                b_sched = 1; aw_got = 0; w_got = 0;
            end
            if (ar_got && !r_sched) begin
                r_r = resp_of(ar_a);
                r_d = (r_r == 2'b00) ? mem[ar_a[6:3]] : {rnd(), rnd()};
                r_sched = 1; ar_got = 0;
            end
            bv_n = BVALID && !BREADY;
            if (!BVALID && b_sched && chance(p_b)) begin bv_n = 1; b_sched = 0; end
            rv_n = RVALID && !RREADY;
            if (!RVALID && r_sched && chance(p_r)) begin rv_n = 1; r_sched = 0; end
            junk    = rnd();
            n_bresp = bv_n ? b_r : junk[1:0];
            n_rresp = rv_n ? r_r : junk[3:2];
            n_rdata = rv_n ? r_d : {rnd(), rnd()};
            n_awr = !aw_got && !b_sched && !bv_n && chance(p_aw);
            n_wr  = !w_got  && !b_sched && !bv_n && chance(p_w);
            n_arr = !ar_got && !r_sched && !rv_n && chance(p_ar);
        end
    end

    always @(posedge clk) begin
        #1;
        AWREADY = n_awr;  WREADY = n_wr;  ARREADY = n_arr;
        BVALID  = bv_n;   BRESP  = n_bresp;
        RVALID  = rv_n;   RRESP  = n_rresp;  RDATA = n_rdata;
    end
endmodule


// =============================================================================
// testbench
// =============================================================================
module tb_axil_xbar;

    localparam int NM = 2;
    localparam int NS = 3;
    localparam int QD = 32;                         // queue depth per master
    localparam bit REGP = `REG_PORTS;

    logic clk  = 1'b0;
    logic rstn = 1'b0;
    initial forever #5 clk = ~clk;

    // ---- crossbar ports (flat vectors)
    logic [NM-1:0]     s_AWVALID = '0, s_WVALID = '0, s_BREADY = '0, s_ARVALID = '0, s_RREADY = '0;
    logic [NM*32-1:0]  s_AWADDR = '0, s_ARADDR = '0;
    logic [NM*3-1:0]   s_AWPROT = '0, s_ARPROT = '0;
    logic [NM*64-1:0]  s_WDATA = '0;
    logic [NM*8-1:0]   s_WSTRB = '0;
    wire  [NM-1:0]     s_AWREADY, s_WREADY, s_BVALID, s_ARREADY, s_RVALID;
    wire  [NM*2-1:0]   s_BRESP, s_RRESP;
    wire  [NM*64-1:0]  s_RDATA;

    wire  [NS-1:0]     m_AWVALID, m_WVALID, m_BREADY, m_ARVALID, m_RREADY;
    wire  [NS*32-1:0]  m_AWADDR, m_ARADDR;
    wire  [NS*3-1:0]   m_AWPROT, m_ARPROT;
    wire  [NS*64-1:0]  m_WDATA;
    wire  [NS*8-1:0]   m_WSTRB;
    wire  [NS-1:0]     m_AWREADY, m_WREADY, m_BVALID, m_ARREADY, m_RVALID;
    wire  [NS*2-1:0]   m_BRESP, m_RRESP;
    wire  [NS*64-1:0]  m_RDATA;

    axil_xbar #(.N_M(NM), .N_S(NS), .ADDR_W(32), .DATA_W(64), .REGISTER_PORTS(REGP)) dut (
        .ACLK(clk), .ARESETn(rstn),
        .s_AWVALID, .s_AWREADY, .s_AWADDR, .s_AWPROT, .s_WVALID, .s_WREADY, .s_WDATA, .s_WSTRB,
        .s_BVALID, .s_BREADY, .s_BRESP,
        .s_ARVALID, .s_ARREADY, .s_ARADDR, .s_ARPROT, .s_RVALID, .s_RREADY, .s_RDATA, .s_RRESP,
        .m_AWVALID, .m_AWREADY, .m_AWADDR, .m_AWPROT, .m_WVALID, .m_WREADY, .m_WDATA, .m_WSTRB,
        .m_BVALID, .m_BREADY, .m_BRESP,
        .m_ARVALID, .m_ARREADY, .m_ARADDR, .m_ARPROT, .m_RVALID, .m_RREADY, .m_RDATA, .m_RRESP
    );

    // ---- slave models, knobs per slave
    int sl_paw [0:NS-1], sl_pw [0:NS-1], sl_par [0:NS-1], sl_pb [0:NS-1], sl_pr [0:NS-1];
    for (genvar s = 0; s < NS; s++) begin : g_sl
        axil_slave_model #(.SEED(s + 1)) u_sl (
            .clk, .rstn,
            .p_aw(sl_paw[s]), .p_w(sl_pw[s]), .p_ar(sl_par[s]), .p_b(sl_pb[s]), .p_r(sl_pr[s]),
            .AWVALID(m_AWVALID[s]), .AWREADY(m_AWREADY[s]), .AWADDR(m_AWADDR[32*s +: 32]),
            .WVALID(m_WVALID[s]),   .WREADY(m_WREADY[s]),   .WDATA(m_WDATA[64*s +: 64]), .WSTRB(m_WSTRB[8*s +: 8]),
            .BVALID(m_BVALID[s]),   .BREADY(m_BREADY[s]),   .BRESP(m_BRESP[2*s +: 2]),
            .ARVALID(m_ARVALID[s]), .ARREADY(m_ARREADY[s]), .ARADDR(m_ARADDR[32*s +: 32]),
            .RVALID(m_RVALID[s]),   .RREADY(m_RREADY[s]),   .RDATA(m_RDATA[64*s +: 64]), .RRESP(m_RRESP[2*s +: 2]));
    end

    // ---------------------------------------------------------------------
    // utilities
    // ---------------------------------------------------------------------
    int unsigned rng = 32'h2545F491;
    function automatic int unsigned rnd();
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        return rng;
    endfunction
    function automatic bit chance(input int pct);
        return (rnd() % 100) < pct;
    endfunction
    function automatic logic       rbit();  logic [31:0] r; r = rnd(); return r[0];   endfunction
    function automatic logic [7:0] rbyte(); logic [31:0] r; r = rnd(); return r[7:0]; endfunction

    int checks = 0, errors = 0;
    task automatic check_true(input logic cond, input string what);
        checks++;
        if (cond !== 1'b1) begin
            errors++;
            if (errors <= 30) $display("FAIL @%0d ns: %s", $time, what);
        end
    endtask
    task automatic check_eq(input logic [63:0] got, input logic [63:0] exp, input string what);
        checks++;
        if (got !== exp) begin
            errors++;
            if (errors <= 30) $display("FAIL @%0d ns: %s: got %h, expected %h", $time, what, got, exp);
        end
    endtask
    task automatic fatal(input string what);
        $display("FAIL @%0d ns: %s", $time, what);
        $display("FAIL: aborted after %0d checks, %0d errors", checks, errors + 1);
        $finish;
    endtask

    // address map of the model: slave s = 4 KiB at 0x4000_0000 + s * 0x1000
    function automatic int slave_of(input logic [31:0] a);
        slave_of = -1;
        for (int s = NS - 1; s >= 0; s--)
            if (a[31:12] == 20'h40000 + 20'(s)) slave_of = s;
    endfunction
    function automatic logic [1:0] exp_resp(input logic [31:0] a);
        if (slave_of(a) < 0) return 2'b11;                 // nobody decodes it: crossbar answers DECERR
        return a[8] ? 2'b11 : (a[7] ? 2'b10 : 2'b00);     // else what the slave model returns
    endfunction
    function automatic logic [2:0] prot_of(input int m);
        return (m == 0) ? 3'b101 : 3'b010;
    endfunction

    // ---------------------------------------------------------------------
    // master models: per master queues of writes and reads, independent channels
    // ---------------------------------------------------------------------
    logic [31:0] w_addr [0:NM-1][0:QD-1];
    logic [63:0] w_data [0:NM-1][0:QD-1];
    logic [7:0]  w_strb [0:NM-1][0:QD-1];
    int          w_t0   [0:NM-1][0:QD-1];
    logic [31:0] r_addr [0:NM-1][0:QD-1];
    int          r_t0   [0:NM-1][0:QD-1];
    int wr_n [0:NM-1], aw_i [0:NM-1], w_i [0:NM-1], b_i [0:NM-1];
    int rd_n [0:NM-1], ar_i [0:NM-1], r_i [0:NM-1];
    int p_awm [0:NM-1], p_wm [0:NM-1], p_bm [0:NM-1], p_arm [0:NM-1], p_rm [0:NM-1];   // issue / ready probabilities
    logic [63:0] ref_mem [0:NS-1][0:15];
    int cyc = 0;

    // handshakes at the coming edge (sampled at the falling edge), used by the drivers one ns after it
    logic [NM-1:0] aw_hs_q, w_hs_q, b_hs_q, ar_hs_q, r_hs_q;
    logic [1:0]    b_resp_q [0:NM-1];
    logic [1:0]    r_resp_q [0:NM-1];
    logic [63:0]   r_data_q [0:NM-1];

    logic rstn_seen = 1'b0;                              // reset value the DUT sampled at the last edge
    int max_lat = 0;
    int c_win [0:NM-1];

    // expected effect of a completed write / check of a completed read
    task automatic write_done(input int m, input int i, input logic [1:0] resp);
        int s, lat;
        s = slave_of(w_addr[m][i]);
        check_eq(64'(resp), 64'(exp_resp(w_addr[m][i])), "write response code");
        if (exp_resp(w_addr[m][i]) == 2'b00)
            for (int b = 0; b < 8; b++)
                if (w_strb[m][i][b]) ref_mem[s][w_addr[m][i][6:3]][8*b +: 8] = w_data[m][i][8*b +: 8];
        lat = cyc - w_t0[m][i];
        if (lat > max_lat) max_lat = lat;
        check_true(lat < 800, "write took too long (starvation?)");
    endtask
    task automatic read_done(input int m, input int i, input logic [1:0] resp, input logic [63:0] data);
        int s, lat;
        s = slave_of(r_addr[m][i]);
        check_eq(64'(resp), 64'(exp_resp(r_addr[m][i])), "read response code");
        if (s < 0)                          check_eq(data, 64'h0, "unmapped read must return 0");
        else if (exp_resp(r_addr[m][i]) == 2'b00)
                                            check_eq(data, ref_mem[s][r_addr[m][i][6:3]], "read data");
        lat = cyc - r_t0[m][i];
        if (lat > max_lat) max_lat = lat;
        check_true(lat < 800, "read took too long (starvation?)");
    endtask

    always @(posedge clk) begin
        #1;
        for (int m = 0; m < NM; m++) begin
            if (!rstn_seen) begin
                s_AWVALID[m] = 0; s_WVALID[m] = 0; s_BREADY[m] = 0; s_ARVALID[m] = 0; s_RREADY[m] = 0;
                wr_n[m] = 0; aw_i[m] = 0; w_i[m] = 0; b_i[m] = 0; rd_n[m] = 0; ar_i[m] = 0; r_i[m] = 0;
            end else begin
                // --- what the previous edge completed
                if (aw_hs_q[m]) begin s_AWVALID[m] = 0; aw_i[m]++; end
                if (w_hs_q[m])  begin s_WVALID[m]  = 0; w_i[m]++;  end
                if (b_hs_q[m])  begin write_done(m, b_i[m], b_resp_q[m]); b_i[m]++; end
                if (ar_hs_q[m]) begin s_ARVALID[m] = 0; ar_i[m]++; end
                if (r_hs_q[m])  begin read_done(m, r_i[m], r_resp_q[m], r_data_q[m]); r_i[m]++; end
                // --- AW and W: independent channels, any order
                if (!s_AWVALID[m] && aw_i[m] < wr_n[m] && chance(p_awm[m])) begin
                    s_AWVALID[m] = 1; s_AWADDR[32*m +: 32] = w_addr[m][aw_i[m]]; s_AWPROT[3*m +: 3] = prot_of(m);
                    w_t0[m][aw_i[m]] = cyc;
                end
                if (!s_WVALID[m] && w_i[m] < wr_n[m] && chance(p_wm[m])) begin
                    s_WVALID[m] = 1; s_WDATA[64*m +: 64] = w_data[m][w_i[m]]; s_WSTRB[8*m +: 8] = w_strb[m][w_i[m]];
                end
                s_BREADY[m] = chance(p_bm[m]);
                if (!s_ARVALID[m] && ar_i[m] < rd_n[m] && chance(p_arm[m])) begin
                    s_ARVALID[m] = 1; s_ARADDR[32*m +: 32] = r_addr[m][ar_i[m]]; s_ARPROT[3*m +: 3] = prot_of(m);
                    r_t0[m][ar_i[m]] = cyc;
                end
                s_RREADY[m] = chance(p_rm[m]);
            end
        end
    end

    // keep the idle payload buses noisy: the xbar must ignore them while VALID is low
    // (values are re-driven together with VALID above, so garbage is only seen while VALID is low)
    always @(negedge clk)
        for (int m = 0; m < NM; m++) begin
            if (!s_AWVALID[m]) begin s_AWADDR[32*m +: 32] = {rnd()}; s_AWPROT[3*m +: 3] = rbyte(); end
            if (!s_WVALID[m])  begin s_WDATA[64*m +: 64] = {rnd(), rnd()}; s_WSTRB[8*m +: 8] = rbyte(); end
            if (!s_ARVALID[m]) begin s_ARADDR[32*m +: 32] = {rnd()}; s_ARPROT[3*m +: 3] = rbyte(); end
        end

    // ---------------------------------------------------------------------
    // traffic generator (runs at the falling edge, so it never collides with the drivers)
    // ---------------------------------------------------------------------
    int batches_left [0:NM-1];
    int idle_wait    [0:NM-1];
    logic [31:0] last_wr [0:NM-1][0:QD-1];
    int          last_wr_n [0:NM-1];

    function automatic logic drained(input int m);
        return aw_i[m] == wr_n[m] && w_i[m] == wr_n[m] && b_i[m] == wr_n[m] && ar_i[m] == rd_n[m] && r_i[m] == rd_n[m];
    endfunction

    // a random address for master m: parity bit 3 = m; mostly valid, some unmapped, some slave errors
    function automatic logic [31:0] rand_addr(input int m);
        logic [31:0] a;
        int s, k;
        s = rnd() % NS;
        k = 2 * (rnd() % 8) + m;                                   // register index, bit 0 = m
        a = 32'h4000_0000 + 32'(s) * 32'h1000 + 32'(k) * 8;
        if (chance(8))  a |= chance(50) ? 32'h80 : 32'h100;       // the slave answers SLVERR / DECERR
        if (chance(8)) begin                                       // nobody decodes it
            case (rnd() % 4)
                0: a = 32'(m) * 8;
                1: a = 32'h4000_3000 + 32'(m) * 8;
                2: a = 32'h3FFF_F000 + 32'(m) * 8;
                default: a = 32'h8000_0000 + 32'(m) * 8;
            endcase
        end
        return a;
    endfunction

    task automatic randomize_knobs(input int m);
        p_awm[m] = chance(30) ? 100 : 10 + rnd() % 91;
        p_wm[m]  = chance(30) ? 100 : 10 + rnd() % 91;
        p_arm[m] = chance(30) ? 100 : 10 + rnd() % 91;
        p_bm[m]  = chance(30) ? 100 : 5 + rnd() % 96;
        p_rm[m]  = chance(30) ? 100 : 5 + rnd() % 96;
    endtask
    task automatic randomize_slave(input int s);
        sl_paw[s] = chance(30) ? 100 : 10 + rnd() % 91;
        sl_pw[s]  = chance(30) ? 100 : 10 + rnd() % 91;
        sl_par[s] = chance(30) ? 100 : 10 + rnd() % 91;
        sl_pb[s]  = chance(30) ? 100 : 10 + rnd() % 91;
        sl_pr[s]  = chance(30) ? 100 : 10 + rnd() % 91;
    endtask

    task automatic enq_write(input int m, input logic [31:0] a, input logic [63:0] d, input logic [7:0] s);
        w_addr[m][wr_n[m]] = a;  w_data[m][wr_n[m]] = d;  w_strb[m][wr_n[m]] = s;
        wr_n[m]++;
    endtask
    task automatic enq_read(input int m, input logic [31:0] a);
        r_addr[m][rd_n[m]] = a;
        rd_n[m]++;
    endtask

    task automatic gen_step(input int m);
        int n;
        if (idle_wait[m] > 0) idle_wait[m]--;
        else if (batches_left[m] > 0 && rstn && drained(m)) begin
            wr_n[m] = 0; aw_i[m] = 0; w_i[m] = 0; b_i[m] = 0; rd_n[m] = 0; ar_i[m] = 0; r_i[m] = 0;
            randomize_knobs(m);
            if (chance(25)) randomize_slave(rnd() % NS);
            n = 1 + rnd() % 6;
            if (chance(50)) begin                                  // write batch (up to 2 in flight come from the queue)
                last_wr_n[m] = n;
                for (int i = 0; i < n; i++) begin
                    last_wr[m][i] = rand_addr(m);
                    enq_write(m, last_wr[m][i], {rnd(), rnd()}, chance(30) ? 8'hff : rbyte());
                end
            end else begin                                         // read batch, half of them re-read what was written
                for (int i = 0; i < n; i++)
                    enq_read(m, (chance(50) && last_wr_n[m] > 0) ? last_wr[m][rnd() % last_wr_n[m]] : rand_addr(m));
            end
            batches_left[m]--;
            idle_wait[m] = chance(40) ? rnd() % 6 : 0;
        end
    endtask

    always @(negedge clk) begin
        gen_step(0);
        gen_step(1);
    end

    // ---------------------------------------------------------------------
    // monitors (falling edge)
    // ---------------------------------------------------------------------
    logic prev_rstn = 1'b0;
    int   rst_run = 0;
    // previous-cycle values of the crossbar's output channels (stability rule)
    logic [NS-1:0]    p_awv = '0, p_awr = '0, p_wv = '0, p_wr = '0, p_arv = '0, p_arr = '0;
    logic [NS*32-1:0] p_awa = '0, p_ara = '0;
    logic [NS*3-1:0]  p_awp = '0, p_arp = '0;
    logic [NS*64-1:0] p_wd = '0;
    logic [NS*8-1:0]  p_ws = '0;
    logic [NM-1:0]    p_bv = '0, p_br = '0, p_rv = '0, p_rr = '0;
    logic [NM*2-1:0]  p_bresp = '0, p_rresp = '0;
    logic [NM*64-1:0] p_rdata = '0;
    // per-slave in-flight tracking at the m_ ports
    int   m_wr_out [0:NS-1], m_rd_out [0:NS-1];
    logic m_aw_seen [0:NS-1], m_w_seen [0:NS-1];
    // per-master tracking at the s_ ports
    int   s_aw_n [0:NM-1], s_w_n [0:NM-1], s_b_n [0:NM-1], s_ar_n [0:NM-1], s_r_n [0:NM-1];
    int   s_bwait [0:NM-1], s_rwait [0:NM-1], s_awwait [0:NM-1];
    logic s_aw_seen [0:NM-1], s_w_seen [0:NM-1];
    // snapshot for the "no combinatorial path" check
    localparam int SNAPW = NM*(1+1+1+1+2+1+64+2) + NS*(1+32+3+1+64+8+1+1+32+3+1);
    logic [SNAPW-1:0] snap_a, snap_b;
    // fairness log
    int own_log [0:255];
    int own_n = 0;
    int own_rlog [0:255];
    int own_rn = 0;
    logic log_on = 0;
    // coverage
    int c_contend_w, c_contend_r, c_xdec_w, c_xdec_r, c_sl_slv_w, c_sl_slv_r, c_sl_dec_w, c_sl_dec_r;
    int c_w_first, c_aw_first, c_b_stall, c_r_stall, c_aw_stall, c_rw_same, c_two_out;
    int c_rst_wr [0:2], c_rst_rd [0:2];

    function automatic logic [SNAPW-1:0] snapshot();
        return {s_AWREADY, s_WREADY, s_ARREADY, s_BVALID, s_BRESP, s_RVALID, s_RDATA, s_RRESP,
                m_AWVALID, m_AWADDR, m_AWPROT, m_WVALID, m_WDATA, m_WSTRB, m_BREADY,
                m_ARVALID, m_ARADDR, m_ARPROT, m_RREADY};
    endfunction

    always @(posedge clk) begin
        #0.5;                                                   // after the edge, before the models drive at +1 ns
        snap_a = snapshot();
    end

    logic [NS-1:0]  m_aw_hs, m_w_hs, m_b_hs, m_ar_hs, m_r_hs;
    logic [NM-1:0]  s_aw_hs, s_w_hs, s_b_hs, s_ar_hs, s_r_hs;
    logic [1:0]     st_tmp;
    logic [5*NM+5*NS-1:0] ctrl_vec;

    always @(negedge clk) begin
        cyc++;
        rstn_seen = rstn;
        snap_b = snapshot();
        m_aw_hs = m_AWVALID & m_AWREADY;  m_w_hs = m_WVALID & m_WREADY;  m_b_hs = m_BVALID & m_BREADY;
        m_ar_hs = m_ARVALID & m_ARREADY;  m_r_hs = m_RVALID & m_RREADY;
        s_aw_hs = s_AWVALID & s_AWREADY;  s_w_hs = s_WVALID & s_WREADY;  s_b_hs = s_BVALID & s_BREADY;
        s_ar_hs = s_ARVALID & s_ARREADY;  s_r_hs = s_RVALID & s_RREADY;
        aw_hs_q = s_aw_hs;  w_hs_q = s_w_hs;  b_hs_q = s_b_hs;  ar_hs_q = s_ar_hs;  r_hs_q = s_r_hs;
        for (int m = 0; m < NM; m++) begin
            b_resp_q[m] = s_BRESP[2*m +: 2];  r_resp_q[m] = s_RRESP[2*m +: 2];  r_data_q[m] = s_RDATA[64*m +: 64];
        end

        // ---- X check on control outputs once the first reset edge has passed
        ctrl_vec = {s_AWREADY, s_WREADY, s_ARREADY, s_BVALID, s_RVALID,
                    m_AWVALID, m_WVALID, m_ARVALID, m_BREADY, m_RREADY};     // (vector: Icarus 12 bug with $isunknown on {..})
        if (rst_run >= 1 || rstn)
            check_true(!$isunknown(ctrl_vec), "X/Z on a control output");

        // ---- no combinatorial path (REG ports only)
        if (REGP && rstn && prev_rstn)
            check_true(snap_a === snap_b, "an output changed after the inputs changed (combinatorial path)");

        // ---- reset: everything that could start something stays low
        if (rst_run >= 1 && !rstn)
            check_true(!(|m_AWVALID) && !(|m_WVALID) && !(|m_ARVALID) && !(|s_BVALID) && !(|s_RVALID),
                       "VALID output high while in reset");

        if (!rstn) begin
            if (prev_rstn) begin                                // reset starts: record which FSM states it hit
                for (int m = 0; m < NM; m++) begin
                    st_tmp = dut.u_wr.st[2*m +: 2];
                    c_rst_wr[(st_tmp == 2'b00) ? 0 : (st_tmp == 2'b01) ? 1 : 2]++;
                    st_tmp = dut.u_rd.st[2*m +: 2];
                    c_rst_rd[(st_tmp == 2'b00) ? 0 : (st_tmp == 2'b01) ? 1 : 2]++;
                end
            end
            for (int s = 0; s < NS; s++) begin m_wr_out[s] = 0; m_rd_out[s] = 0; m_aw_seen[s] = 0; m_w_seen[s] = 0; end
            for (int m = 0; m < NM; m++) begin
                s_aw_n[m] = 0; s_w_n[m] = 0; s_b_n[m] = 0; s_ar_n[m] = 0; s_r_n[m] = 0;
                s_bwait[m] = 0; s_rwait[m] = 0; s_awwait[m] = 0; s_aw_seen[m] = 0; s_w_seen[m] = 0;
            end
            for (int s = 0; s < NS; s++)
                for (int i = 0; i < 16; i++) ref_mem[s][i] = '0;   // peripherals reset with the system
        end else begin
            // ---- slave side (m_ ports): stability of what the crossbar drives
            if (prev_rstn)
                for (int s = 0; s < NS; s++) begin
                    if (p_awv[s] && !p_awr[s]) check_true(m_AWVALID[s] && m_AWADDR[32*s +: 32] == p_awa[32*s +: 32] &&
                                                          m_AWPROT[3*s +: 3] == p_awp[3*s +: 3], "m_AW changed or dropped before AWREADY");
                    if (p_wv[s]  && !p_wr[s])  check_true(m_WVALID[s] && m_WDATA[64*s +: 64] == p_wd[64*s +: 64] &&
                                                          m_WSTRB[8*s +: 8] == p_ws[8*s +: 8], "m_W changed or dropped before WREADY");
                    if (p_arv[s] && !p_arr[s]) check_true(m_ARVALID[s] && m_ARADDR[32*s +: 32] == p_ara[32*s +: 32] &&
                                                          m_ARPROT[3*s +: 3] == p_arp[3*s +: 3], "m_AR changed or dropped before ARREADY");
                end
            for (int s = 0; s < NS; s++) begin
                // routing: a slave only sees its own window; PROT follows the owner (parity of bit 3)
                if (m_AWVALID[s]) begin
                    check_true(slave_of(m_AWADDR[32*s +: 32]) == s, "write routed to the wrong slave");
                    check_true(m_AWPROT[3*s +: 3] == prot_of(int'(m_AWADDR[32*s + 3])), "AWPROT not passed through");
                end
                if (m_ARVALID[s]) begin
                    check_true(slave_of(m_ARADDR[32*s +: 32]) == s, "read routed to the wrong slave");
                    check_true(m_ARPROT[3*s +: 3] == prot_of(int'(m_ARADDR[32*s + 3])), "ARPROT not passed through");
                end
                // one write / one read in flight per slave; one AW and one W per write
                if (m_aw_hs[s]) begin
                    check_true(m_wr_out[s] == 0 && !m_aw_seen[s], "second write started on a busy slave (AW)");
                    m_aw_seen[s] = 1;  m_wr_out[s] = 1;
                    if (log_on && s == 0 && own_n < 256) begin own_log[own_n] = int'(m_AWADDR[3]); own_n++; end
                end
                if (m_w_hs[s]) begin
                    check_true(!m_w_seen[s], "two W beats for one write at a slave");
                    m_w_seen[s] = 1;
                end
                if (m_b_hs[s]) begin
                    check_true(m_aw_seen[s] && m_w_seen[s], "B before AW and W at a slave");
                    m_aw_seen[s] = 0; m_w_seen[s] = 0; m_wr_out[s] = 0;
                end
                if (m_ar_hs[s]) begin
                    if (log_on && s == 0 && own_rn < 256) begin own_rlog[own_rn] = int'(m_ARADDR[3]); own_rn++; end
                    check_true(m_rd_out[s] == 0, "second read started on a busy slave");
                    m_rd_out[s] = 1;
                end
                if (m_r_hs[s]) begin
                    check_true(m_rd_out[s] == 1, "R without AR at a slave");
                    m_rd_out[s] = 0;
                end
                if (m_wr_out[s] != 0 && m_rd_out[s] != 0) c_rw_same++;
            end
            // ---- master side (s_ ports)
            if (prev_rstn)
                for (int m = 0; m < NM; m++) begin
                    if (p_bv[m] && !p_br[m]) check_true(s_BVALID[m] && s_BRESP[2*m +: 2] == p_bresp[2*m +: 2],
                                                        "s_B changed or dropped before BREADY");
                    if (p_rv[m] && !p_rr[m]) check_true(s_RVALID[m] && s_RRESP[2*m +: 2] == p_rresp[2*m +: 2] &&
                                                        s_RDATA[64*m +: 64] == p_rdata[64*m +: 64],
                                                        "s_R changed or dropped before RREADY");
                end
            for (int m = 0; m < NM; m++) begin
                if (s_BVALID[m]) check_true(s_aw_n[m] > s_b_n[m] && s_w_n[m] > s_b_n[m], "B before AW and W were accepted");
                if (s_RVALID[m]) check_true(s_ar_n[m] > s_r_n[m], "R before AR was accepted");
                // coverage
                if (s_aw_hs[m] && !s_w_seen[m] && !s_w_hs[m]) c_aw_first++;
                if (s_w_hs[m]  && !s_aw_seen[m] && !s_aw_hs[m]) c_w_first++;
                if (s_aw_hs[m]) s_aw_seen[m] = 1;
                if (s_w_hs[m])  s_w_seen[m]  = 1;
                if (s_b_hs[m])  begin s_aw_seen[m] = 0; s_w_seen[m] = 0; end
                if (s_BVALID[m] && !s_BREADY[m]) s_bwait[m]++;
                if (s_b_hs[m]) begin if (s_bwait[m] >= 3) c_b_stall++; s_bwait[m] = 0; end
                if (s_RVALID[m] && !s_RREADY[m]) s_rwait[m]++;
                if (s_r_hs[m]) begin if (s_rwait[m] >= 3) c_r_stall++; s_rwait[m] = 0; end
                if (s_AWVALID[m] && !s_AWREADY[m]) s_awwait[m]++;
                if (s_aw_hs[m]) begin if (s_awwait[m] >= 1) c_aw_stall++; s_awwait[m] = 0; end
                if (s_aw_hs[m] && (s_aw_n[m] - s_b_n[m]) >= 1) c_two_out++;
                // response-code coverage on delivery
                if (s_b_hs[m]) begin
                    if (s_BRESP[2*m +: 2] == 2'b10) c_sl_slv_w++;
                    if (s_BRESP[2*m +: 2] == 2'b11) begin
                        if (slave_of(w_addr[m][b_i[m]]) < 0) c_xdec_w++; else c_sl_dec_w++;
                    end
                end
                if (s_r_hs[m]) begin
                    if (s_RRESP[2*m +: 2] == 2'b10) c_sl_slv_r++;
                    if (s_RRESP[2*m +: 2] == 2'b11) begin
                        if (slave_of(r_addr[m][r_i[m]]) < 0) c_xdec_r++; else c_sl_dec_r++;
                    end
                end
                s_aw_n[m] += s_aw_hs[m];  s_w_n[m] += s_w_hs[m];  s_b_n[m] += s_b_hs[m];
                s_ar_n[m] += s_ar_hs[m];  s_r_n[m] += s_r_hs[m];
            end
            // contention: both masters want the same slave in the same cycle
            if (s_AWVALID[0] && s_AWVALID[1] && slave_of(s_AWADDR[31:0]) >= 0 && slave_of(s_AWADDR[31:0]) == slave_of(s_AWADDR[63:32])) c_contend_w++;
            if (s_ARVALID[0] && s_ARVALID[1] && slave_of(s_ARADDR[31:0]) >= 0 && slave_of(s_ARADDR[31:0]) == slave_of(s_ARADDR[63:32])) c_contend_r++;
        end

        if (!rstn) rst_run++; else rst_run = 0;
        prev_rstn = rstn;
        p_awv = m_AWVALID; p_awr = m_AWREADY; p_awa = m_AWADDR; p_awp = m_AWPROT;
        p_wv  = m_WVALID;  p_wr  = m_WREADY;  p_wd  = m_WDATA;  p_ws  = m_WSTRB;
        p_arv = m_ARVALID; p_arr = m_ARREADY; p_ara = m_ARADDR; p_arp = m_ARPROT;
        p_bv = s_BVALID; p_br = s_BREADY; p_bresp = s_BRESP;
        p_rv = s_RVALID; p_rr = s_RREADY; p_rresp = s_RRESP; p_rdata = s_RDATA;
    end

    // ---------------------------------------------------------------------
    // main
    // ---------------------------------------------------------------------
    task automatic tick();
        @(posedge clk);
        #1;
    endtask

    // wait (at falling edges) until both masters have nothing left to do
    task automatic drain_all();
        int n = 0;
        do begin
            @(negedge clk);
            n = n + 1;
            if (n > 200000) fatal("timeout: traffic did not drain (deadlock?)");
        end while (!(batches_left[0] == 0 && batches_left[1] == 0 && drained(0) && drained(1)));
        @(negedge clk);
    endtask

    task automatic fast_mode();
        for (int m = 0; m < NM; m++) begin p_awm[m] = 100; p_wm[m] = 100; p_arm[m] = 100; p_bm[m] = 100; p_rm[m] = 100; end
        for (int s = 0; s < NS; s++) begin sl_paw[s] = 100; sl_pw[s] = 100; sl_par[s] = 100; sl_pb[s] = 100; sl_pr[s] = 100; end
    endtask

    // directed helpers: queue at the falling edge, wait for completion
    task automatic dwrite(input int m, input logic [31:0] a, input logic [63:0] d, input logic [7:0] s);
        @(negedge clk);
        if (drained(m)) begin wr_n[m] = 0; aw_i[m] = 0; w_i[m] = 0; b_i[m] = 0; rd_n[m] = 0; ar_i[m] = 0; r_i[m] = 0; end
        enq_write(m, a, d, s);
    endtask
    task automatic dread(input int m, input logic [31:0] a);
        @(negedge clk);
        if (drained(m)) begin wr_n[m] = 0; aw_i[m] = 0; w_i[m] = 0; b_i[m] = 0; rd_n[m] = 0; ar_i[m] = 0; r_i[m] = 0; end
        enq_read(m, a);
    endtask

    int seed = 1, batches = 400;
    initial begin
        if ($test$plusargs("VCD")) begin $dumpfile("tb.vcd"); $dumpvars(0, tb_axil_xbar); end
        if ($value$plusargs("SEED=%d", seed)) ;
        if ($value$plusargs("BATCHES=%d", batches)) ;
        rng ^= 32'(seed) * 32'h9E3779B1;
        if (rng == 0) rng = 1;
        for (int m = 0; m < NM; m++) begin
            wr_n[m] = 0; aw_i[m] = 0; w_i[m] = 0; b_i[m] = 0; rd_n[m] = 0; ar_i[m] = 0; r_i[m] = 0;
            batches_left[m] = 0; idle_wait[m] = 0; last_wr_n[m] = 0; c_win[m] = 0;
            aw_hs_q[m] = 0; w_hs_q[m] = 0; b_hs_q[m] = 0; ar_hs_q[m] = 0; r_hs_q[m] = 0;
        end
        for (int s = 0; s < NS; s++) begin
            m_wr_out[s] = 0; m_rd_out[s] = 0; m_aw_seen[s] = 0; m_w_seen[s] = 0;
            for (int i = 0; i < 16; i++) ref_mem[s][i] = '0;
        end
        for (int m = 0; m < NM; m++) begin
            s_aw_n[m] = 0; s_w_n[m] = 0; s_b_n[m] = 0; s_ar_n[m] = 0; s_r_n[m] = 0;
            s_bwait[m] = 0; s_rwait[m] = 0; s_awwait[m] = 0; s_aw_seen[m] = 0; s_w_seen[m] = 0;
        end
        c_contend_w = 0; c_contend_r = 0; c_xdec_w = 0; c_xdec_r = 0; c_sl_slv_w = 0; c_sl_slv_r = 0;
        c_sl_dec_w = 0; c_sl_dec_r = 0; c_w_first = 0; c_aw_first = 0; c_b_stall = 0; c_r_stall = 0;
        c_aw_stall = 0; c_rw_same = 0; c_two_out = 0;
        for (int i = 0; i < 3; i++) begin c_rst_wr[i] = 0; c_rst_rd[i] = 0; end
        fast_mode();
        $display("axil_xbar testbench (%0dx%0d, REGISTER_PORTS=%0d), SEED=%0d BATCHES=%0d", NM, NS, REGP, seed, batches);

        repeat (4) tick();
        rstn = 1'b1;
        repeat (4) tick();

        // ------------------------------------------------------------ phase 1: directed
        $display("phase 1: directed");
        // every master to every slave, write and read back (always-ready models)
        for (int m = 0; m < NM; m++)
            for (int s = 0; s < NS; s++) begin
                dwrite(m, 32'h4000_0000 + 32'(s) * 32'h1000 + 32'(m) * 8, 64'hA000_0000_0000_0000 + 64'(m * 16 + s), 8'hff);
                drain_all();
                dread (m, 32'h4000_0000 + 32'(s) * 32'h1000 + 32'(m) * 8);
                drain_all();
            end
        // unmapped: DECERR from the crossbar, below / above / far away
        for (int m = 0; m < NM; m++) begin
            dwrite(m, 32'h0000_0000 + 32'(m) * 8, 64'h1, 8'hff);      drain_all();
            dread (m, 32'h0000_0000 + 32'(m) * 8);                    drain_all();
            dwrite(m, 32'h4000_3000 + 32'(m) * 8, 64'h2, 8'hff);      drain_all();
            dread (m, 32'h4000_3000 + 32'(m) * 8);                    drain_all();
            dwrite(m, 32'h3FFF_FFF8, 64'h3, 8'hff);  drain_all();
            dread (m, 32'hFFFF_F000 + 32'(m) * 8);                    drain_all();
        end
        // slave-side errors pass through
        for (int m = 0; m < NM; m++) begin
            dwrite(m, 32'h4000_1080 + 32'(m) * 8, 64'h4, 8'hff);      drain_all();   // SLVERR
            dread (m, 32'h4000_1080 + 32'(m) * 8);                    drain_all();
            dwrite(m, 32'h4000_2100 + 32'(m) * 8, 64'h5, 8'hff);      drain_all();   // DECERR from the slave
            dread (m, 32'h4000_2100 + 32'(m) * 8);                    drain_all();
        end
        // byte strobes through the crossbar
        dwrite(0, 32'h4000_0010, 64'h1122_3344_5566_7788, 8'hff);     drain_all();
        dwrite(0, 32'h4000_0010, 64'hAABB_CCDD_EEFF_9900, 8'b0000_0101);  drain_all();
        dread (0, 32'h4000_0010);                                     drain_all();
        // both masters at once to the same slave, different slaves, read while write
        for (int rep = 0; rep < 20; rep++) begin
            for (int m = 0; m < NM; m++) begin
                dwrite(m, 32'h4000_1000 + 32'(m) * 8 + 32'(16 * (rep % 4)), {rnd(), rnd()}, 8'hff);
            end
            drain_all();
            for (int m = 0; m < NM; m++) dread(m, 32'h4000_1000 + 32'(m) * 8 + 32'(16 * (rep % 4)));
            drain_all();
        end
        for (int m = 0; m < NM; m++) dwrite(m, 32'h4000_0020 + 32'(m) * 8, 64'hF00D + 64'(m), 8'hff);
        drain_all();
        for (int m = 0; m < NM; m++) dread(m, 32'h4000_0020 + 32'(m) * 8);
        drain_all();
        // (a read and a write in flight at the same slave happen all the time in the random phase)
        // AW before W, and W before AW, slow B and R
        p_awm[0] = 100; p_wm[0] = 8;   dwrite(0, 32'h4000_0030, 64'h6, 8'hff); drain_all();
        p_awm[0] = 8;   p_wm[0] = 100; dwrite(0, 32'h4000_0038 + 32'h8, 64'h7, 8'hff); drain_all();
        fast_mode();
        p_bm[1] = 5; p_rm[1] = 5;
        dwrite(1, 32'h4000_2008, 64'h8, 8'hff); drain_all();
        dread (1, 32'h4000_2008);               drain_all();
        fast_mode();

        // ------------------------------------------------------------ phase 2: fairness
        $display("phase 2: round robin under full load");
        // both masters hammer slave 0 (fast everything): the grants must alternate
        log_on = 1;  own_n = 0;
        for (int i = 0; i < 24; i++) begin
            dwrite(0, 32'h4000_0040 + 32'(16 * (i % 4)),     {rnd(), rnd()}, 8'hff);
            dwrite(1, 32'h4000_0040 + 32'(16 * (i % 4)) + 8, {rnd(), rnd()}, 8'hff);
        end
        drain_all();
        log_on = 0;
        log_on = 1;  own_rn = 0;
        for (int i = 0; i < 24; i++) begin
            dread(0, 32'h4000_0040 + 32'(16 * (i % 4)));
            dread(1, 32'h4000_0040 + 32'(16 * (i % 4)) + 8);
        end
        drain_all();
        log_on = 0;
        begin
            int viol = 0;
            for (int i = 0; i + 1 < own_rn && i < 40; i++) if (own_rlog[i] == own_rlog[i + 1]) viol++;
            $display("      %0d read grants logged, %0d consecutive grants to the same master", own_rn, viol);
            check_true(own_rn >= 40, "not enough read grants logged");
            check_true(viol == 0, "round robin (read): a master was granted twice in a row while the other was waiting");
        end
        begin
            int viol = 0;
            for (int i = 0; i + 1 < own_n && i < 40; i++) if (own_log[i] == own_log[i + 1]) viol++;
            $display("      %0d write grants logged, %0d consecutive grants to the same master", own_n, viol);
            check_true(own_n >= 40, "not enough grants logged");
            check_true(viol == 0, "round robin: a master was granted twice in a row while the other was waiting");
        end

        // ------------------------------------------------------------ phase 3: random concurrent traffic
        $display("phase 3: random traffic, both masters concurrent");
        for (int s = 0; s < NS; s++) randomize_slave(s);
        batches_left[0] = batches;  batches_left[1] = batches;
        drain_all();

        // ------------------------------------------------------------ phase 4: resets in the middle of traffic
        $display("phase 4: resets during traffic");
        for (int k = 0; k < 160; k++) begin
            batches_left[0] = 20;  batches_left[1] = 20;
            repeat (3 + rnd() % 60) tick();
            rstn = 1'b0;
            repeat (1 + rnd() % 3) tick();
            rstn = 1'b1;
            batches_left[0] = 0;  batches_left[1] = 0;
            repeat (3) tick();
            check_true(!(|s_BVALID) && !(|s_RVALID) && !(|m_AWVALID) && !(|m_ARVALID) && !(|m_WVALID),
                       "outputs not idle after reset");
            repeat (rnd() % 4) tick();
            drain_all();
        end
        batches_left[0] = batches / 2;  batches_left[1] = batches / 2;
        for (int s = 0; s < NS; s++) randomize_slave(s);
        drain_all();
        repeat (6) tick();

        // ------------------------------------------------------------ summary
        $display("coverage: contention wr/rd %0d/%0d, AW-first %0d, W-first %0d, AW stalled %0d, B stalled %0d, R stalled %0d, 2nd write behind 1st %0d, rd+wr same slave %0d",
                 c_contend_w, c_contend_r, c_aw_first, c_w_first, c_aw_stall, c_b_stall, c_r_stall, c_two_out, c_rw_same);
        $display("          DECERR from xbar wr/rd %0d/%0d, SLVERR from slave wr/rd %0d/%0d, DECERR from slave wr/rd %0d/%0d",
                 c_xdec_w, c_xdec_r, c_sl_slv_w, c_sl_slv_r, c_sl_dec_w, c_sl_dec_r);
        $display("          reset hit write FSM IDLE/XFER/RESP %0d/%0d/%0d, read FSM %0d/%0d/%0d; longest transaction %0d cycles",
                 c_rst_wr[0], c_rst_wr[1], c_rst_wr[2], c_rst_rd[0], c_rst_rd[1], c_rst_rd[2], max_lat);
        check_true(c_contend_w > 0,  "coverage hole: write contention");
        check_true(c_contend_r > 0,  "coverage hole: read contention");
        check_true(c_aw_first > 0,   "coverage hole: AW accepted before W");
        check_true(c_w_first > 0,    "coverage hole: W accepted before AW");
        check_true(c_aw_stall > 0,   "coverage hole: AWREADY low while AWVALID");
        check_true(c_b_stall > 0,    "coverage hole: BREADY stalled");
        check_true(c_r_stall > 0,    "coverage hole: RREADY stalled");
        if (REGP) check_true(c_two_out > 0, "coverage hole: second write accepted behind the first");   // REG=0: one write per port by design
        check_true(c_rw_same > 0,    "coverage hole: read and write in flight at the same slave");
        check_true(c_xdec_w > 0 && c_xdec_r > 0,       "coverage hole: DECERR from the crossbar");
        check_true(c_sl_slv_w > 0 && c_sl_slv_r > 0,   "coverage hole: SLVERR from a slave");
        check_true(c_sl_dec_w > 0 && c_sl_dec_r > 0,   "coverage hole: DECERR from a slave");
        for (int i = 0; i < 3; i++) begin
            check_true(c_rst_wr[i] > 0, "coverage hole: reset in a write FSM state");
            check_true(c_rst_rd[i] > 0, "coverage hole: reset in a read FSM state");
        end

        if (errors == 0) $display("PASS: all %0d checks passed", checks);
        else             $display("FAIL: %0d of %0d checks failed", errors, checks);
        $finish;
    end

    initial begin
        #2_000_000_000;
        fatal("global timeout");
    end

endmodule
