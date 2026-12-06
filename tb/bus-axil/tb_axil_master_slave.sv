`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_axil_master_slave.sv : integration test
//
//   requester --native--> axil_master_bpi --AXI4-Lite--> axil_slave_bpi
//                                                         --native--> bpi_regfile_stub
//
// Shows that the two BPIs work with each other, not just with a testbench model.
// Same timing style as tb_axil_master_bpi.sv: the requester drives 1 ns after a
// rising edge and samples on the falling edge.
//
// Checks: every access against a reference model of the register file
// (REG0..REG2 read/write with byte strobes, ID read-only, unmapped and
// misaligned addresses -> error), a compact AXI monitor (VALID held with stable
// payload until READY on all five channels), a reset in the middle of a
// transaction, and the end-to-end latency (printed for information).
//
// Run: +SEED=<n> +NUM=<random accesses> (defaults 1 and 1500); +VCD writes tb.vcd
//   $ verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style \
//       tb_axil_master_slave.sv axil_master_bpi.sv axil_slave_bpi.sv \
//       bpi_regfile_stub.sv --top-module tb_axil_master_slave
// -----------------------------------------------------------------------------
module tb_axil_master_slave;

    localparam int DW = 64;
    localparam int AW = 32;
    localparam logic [DW-1:0] ID_VALUE = 64'hC0DE_CAFE_0000_0018;

    logic clk  = 1'b0;
    logic rstn = 1'b0;
    initial forever #5 clk = ~clk;

    // native side of the master BPI
    logic            cmd_valid = 1'b0, cmd_we = 1'b0;
    logic [AW-1:0]   cmd_addr  = '0;
    logic [DW-1:0]   cmd_wdata = '0;
    logic [DW/8-1:0] cmd_wstrb = '0;
    logic            cmd_ready, rsp_valid, rsp_err;
    logic [DW-1:0]   rsp_rdata;

    // AXI4-Lite between the two BPIs
    logic            AWVALID, AWREADY, WVALID, WREADY, BVALID, BREADY;
    logic            ARVALID, ARREADY, RVALID, RREADY;
    logic [AW-1:0]   AWADDR, ARADDR;
    logic [2:0]      AWPROT, ARPROT;
    logic [DW-1:0]   WDATA, RDATA;
    logic [DW/8-1:0] WSTRB;
    logic [1:0]      BRESP, RRESP;

    // native side of the slave BPI
    logic [AW-1:0]   reg_addr;
    logic [DW-1:0]   reg_wdata, reg_rdata;
    logic [DW/8-1:0] reg_wstrb;
    logic            reg_we, reg_re, reg_err;

    axil_master_bpi #(.DATA_W(DW), .ADDR_W(AW)) master (
        .ACLK(clk), .ARESETn(rstn),
        .cmd_valid, .cmd_ready, .cmd_we, .cmd_addr, .cmd_wdata, .cmd_wstrb,
        .rsp_valid, .rsp_rdata, .rsp_err,
        .AWVALID, .AWREADY, .AWADDR, .AWPROT,
        .WVALID,  .WREADY,  .WDATA,  .WSTRB,
        .BVALID,  .BREADY,  .BRESP,
        .ARVALID, .ARREADY, .ARADDR, .ARPROT,
        .RVALID,  .RREADY,  .RDATA,  .RRESP
    );

    axil_slave_bpi #(.DATA_W(DW), .ADDR_W(AW)) slave (
        .ACLK(clk), .ARESETn(rstn),
        .AWVALID, .AWREADY, .AWADDR, .AWPROT,
        .WVALID,  .WREADY,  .WDATA,  .WSTRB,
        .BVALID,  .BREADY,  .BRESP,
        .ARVALID, .ARREADY, .ARADDR, .ARPROT,
        .RVALID,  .RREADY,  .RDATA,  .RRESP,
        .reg_addr, .reg_wdata, .reg_wstrb, .reg_we, .reg_re, .reg_rdata, .reg_err
    );

    bpi_regfile_stub #(.ADDR_W(AW)) regs (
        .clk(clk), .ARESETn(rstn),
        .reg_addr, .reg_wdata, .reg_wstrb, .reg_we, .reg_re, .reg_rdata, .reg_err
    );

    // ---------------------------------------------------------------------
    // utilities
    // ---------------------------------------------------------------------
    int unsigned rng = 32'h2545F491;
    function automatic int unsigned rnd();
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return rng;
    endfunction
    function automatic bit chance(input int pct);
        return (rnd() % 100) < pct;
    endfunction
    function automatic logic       rbit();  logic [31:0] r; r = rnd(); return r[0];   endfunction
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
    // AXI monitor: VALID held with stable payload until READY (all 5 channels)
    // ---------------------------------------------------------------------
    logic            prev_rstn = 1'b0;
    logic            p_awv, p_awr, p_wv, p_wr, p_bv, p_br, p_arv, p_arr, p_rv, p_rr;
    logic [AW-1:0]   p_awa, p_ara;
    logic [DW-1:0]   p_wd, p_rd;
    logic [DW/8-1:0] p_ws;
    logic [1:0]      p_bresp, p_rresp;
    always @(negedge clk) begin
        if (prev_rstn) begin
            if (p_awv && !p_awr) check_true(AWVALID && AWADDR == p_awa, "AW changed/dropped before AWREADY");
            if (p_wv  && !p_wr ) check_true(WVALID  && WDATA == p_wd && WSTRB == p_ws, "W changed/dropped before WREADY");
            if (p_bv  && !p_br ) check_true(BVALID  && BRESP == p_bresp, "B changed/dropped before BREADY");
            if (p_arv && !p_arr) check_true(ARVALID && ARADDR == p_ara, "AR changed/dropped before ARREADY");
            if (p_rv  && !p_rr ) check_true(RVALID  && RDATA == p_rd && RRESP == p_rresp, "R changed/dropped before RREADY");
        end
        prev_rstn = rstn;
        p_awv = AWVALID; p_awr = AWREADY; p_awa = AWADDR;
        p_wv  = WVALID;  p_wr  = WREADY;  p_wd  = WDATA;  p_ws = WSTRB;
        p_bv  = BVALID;  p_br  = BREADY;  p_bresp = BRESP;
        p_arv = ARVALID; p_arr = ARREADY; p_ara = ARADDR;
        p_rv  = RVALID;  p_rr  = RREADY;  p_rd  = RDATA;  p_rresp = RRESP;
    end

    // ---------------------------------------------------------------------
    // requester + reference model of the register file
    // ---------------------------------------------------------------------
    logic [DW-1:0] ref_reg [0:2];
    time           t_cmd_hs, t_rsp;
    int            lat;
    int            n_err_w, n_err_r, n_ok_w, n_ok_r;

    task automatic tick();
        @(posedge clk);
        #1;
    endtask

    task automatic access(input logic we, input logic [AW-1:0] a, input logic [DW-1:0] d,
                          input logic [DW/8-1:0] s);
        int n = 0;
        logic mapped;
        logic [1:0] idx;
        logic exp_err;
        logic [DW-1:0] exp_rdata;
        // issue and wait for the command handshake
        cmd_valid = 1'b1;  cmd_we = we;  cmd_addr = a;  cmd_wdata = d;  cmd_wstrb = s;
        do begin
            @(negedge clk);
            n = n + 1;
            if (n > 2000) fatal("timeout waiting for cmd_ready");
        end while (!cmd_ready);
        t_cmd_hs = $time + 5;
        tick();
        cmd_valid = 1'b0;
        cmd_we = rbit();  cmd_addr = rnd();  cmd_wdata = {rnd(), rnd()};  cmd_wstrb = rbyte();
        // wait for the response
        n = 0;
        do begin
            @(negedge clk);
            n = n + 1;
            if (n > 2000) fatal("timeout waiting for rsp_valid");
        end while (!rsp_valid);
        t_rsp = $time + 5;
        lat   = int'((t_rsp - t_cmd_hs) / 10);
        // reference model: same address decoding as the stub
        mapped    = (a[AW-1:5] == '0) && (a[2:0] == 3'b000);
        idx       = a[4:3];
        exp_err   = !mapped || (we && idx == 2'd3);
        if (idx == 2'd3) exp_rdata = ID_VALUE;
        else             exp_rdata = ref_reg[idx];
        check_true(rsp_err === exp_err, we ? "write: wrong error flag" : "read: wrong error flag");
        if (we) begin
            if (exp_err) n_err_w++; else n_ok_w++;
            if (!exp_err)
                for (int b = 0; b < DW/8; b++)
                    if (s[b]) ref_reg[idx][8*b +: 8] = d[8*b +: 8];
        end else begin
            if (exp_err) n_err_r++; else n_ok_r++;
            if (!exp_err) check_eq(rsp_rdata, exp_rdata, "read data mismatch");
        end
        tick();
    endtask

    task automatic check_idle();
        check_true(cmd_ready === 1'b1, "cmd_ready should be high when idle");
        check_true(rsp_valid === 1'b0, "rsp_valid should be low when idle");
        check_true(!AWVALID && !WVALID && !ARVALID, "no request VALID when idle");
    endtask

    int seed = 1, num = 1500;
    logic [AW-1:0]   a;
    logic [DW-1:0]   d;
    logic [DW/8-1:0] s;
    initial begin
        if ($test$plusargs("VCD")) begin $dumpfile("tb.vcd"); $dumpvars(0, tb_axil_master_slave); end
        if ($value$plusargs("SEED=%d", seed)) ;
        if ($value$plusargs("NUM=%d",  num))  ;
        rng ^= 32'(seed) * 32'h9E3779B1;
        if (rng == 0) rng = 1;
        for (int i = 0; i < 3; i++) ref_reg[i] = '0;
        n_err_w = 0; n_err_r = 0; n_ok_w = 0; n_ok_r = 0;
        $display("master BPI + slave BPI + register file, SEED=%0d NUM=%0d", seed, num);

        repeat (3) tick();
        rstn = 1'b1;
        repeat (4) tick();
        check_idle();

        $display("phase 1: directed");
        access(0, 32'h00, '0, '0);                                   // reset value
        access(1, 32'h00, 64'h0123_4567_89ab_cdef, 8'hff);
        access(0, 32'h00, '0, '0);
        check_true(lat > 0, "latency measured");
        $display("      end-to-end latency (command accepted -> rsp_valid), read: %0d clock edges", lat);
        access(1, 32'h08, 64'hfedc_ba98_7654_3210, 8'hff);
        access(1, 32'h10, 64'h1122_3344_5566_7788, 8'hff);
        $display("      end-to-end latency (command accepted -> rsp_valid), write: %0d clock edges", lat);
        access(1, 32'h10, 64'haabb_ccdd_eeff_9900, 8'b0000_0101);    // byte strobes
        access(0, 32'h10, '0, '0);
        access(0, 32'h18, '0, '0);                                   // ID register
        access(1, 32'h18, 64'h1, 8'hff);                             // write to read-only -> error
        access(0, 32'h18, '0, '0);                                   // still the ID value
        access(0, 32'h20, '0, '0);                                   // unmapped
        access(1, 32'h20, 64'h1, 8'hff);
        access(0, 32'h100, '0, '0);
        access(1, 32'h100, 64'h1, 8'hff);
        access(0, 32'h04, '0, '0);                                   // misaligned
        access(1, 32'h04, 64'h1, 8'hff);
        access(0, 32'h00, '0, '0);                                   // registers untouched by the errors
        access(0, 32'h08, '0, '0);
        access(0, 32'h10, '0, '0);

        $display("phase 2: random accesses");
        for (int i = 0; i < num; i++) begin
            a = 32'(8 * (rnd() % 4));
            if (chance(8))  a = 32'(8 * (rnd() % 16));               // some unmapped (>= 0x20)
            if (chance(5))  a |= 32'(1 + rnd() % 7);                 // some misaligned
            if (chance(3))  a |= 32'h1000_0000;                      // some far away
            d = {rnd(), rnd()};
            s = chance(35) ? 8'hff : rbyte();
            if (chance(25)) repeat (rnd() % 4) tick();               // idle gaps
            access(rbit(), a, d, s);
        end

        $display("phase 3: reset in the middle of an access");
        for (int k = 0; k < 6; k++) begin
            cmd_valid = 1'b1;  cmd_we = k[0];  cmd_addr = 32'h08;
            cmd_wdata = 64'hdead_beef_dead_beef;  cmd_wstrb = 8'hff;
            repeat (k) tick();                                       // reset after k cycles: different FSM states
            rstn = 1'b0;  cmd_valid = 1'b0;
            repeat (2) tick();
            rstn = 1'b1;
            for (int i = 0; i < 3; i++) ref_reg[i] = '0;             // the stub clears its registers in reset
            repeat (3) tick();
            check_idle();
            access(0, 32'h08, '0, '0);                               // reads 0 again
            access(1, 32'h08, 64'h0f0f_0f0f_0f0f_0f0f, 8'hff);
            access(0, 32'h08, '0, '0);
        end
        repeat (5) tick();

        $display("accesses: %0d ok writes, %0d ok reads, %0d error writes, %0d error reads",
                 n_ok_w, n_ok_r, n_err_w, n_err_r);
        check_true(n_ok_w > 0 && n_ok_r > 0 && n_err_w > 0 && n_err_r > 0, "all access kinds were exercised");

        if (errors == 0) $display("PASS: all %0d checks passed", checks);
        else             $display("FAIL: %0d of %0d checks failed", errors, checks);
        $finish;
    end

    initial begin
        #100_000_000;
        fatal("global timeout");
    end

endmodule
