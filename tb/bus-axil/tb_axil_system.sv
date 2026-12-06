`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_axil_system.sv : system test with the real blocks
//
//   requester 0 -> axil_master_bpi --\                         /-> axil_slave_bpi -> regfile stub (0x4000_0000)
//                                     > axil_xbar (REG ports) <--> axil_slave_bpi -> regfile stub (0x4000_1000)
//   requester 1 -> axil_master_bpi --/                         \-> axil_slave_bpi -> regfile stub (0x4000_2000)
//
// Each requester runs random reads/writes on its own registers (REG0..REG2 with
// stub regs are addressed by offset
// 0x00/0x08/0x10 (ID at 0x18); requester m only WRITES register m (REG0/REG1)
// and reads any register, checking own-register data exactly and the ID register
// exactly). Unmapped addresses must give an error response (DECERR from the xbar),
// stub errors (misaligned, write to ID) must give an error.
//
// Run: +SEED=<n> +NUM=<accesses per requester> (defaults 1 and 800)
//   $ verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style tb_axil_system.sv \
//       axil_master_bpi.sv axil_slave_bpi.sv bpi_regfile_stub.sv axil_xbar.sv axil_skid.sv \
//       --top-module tb_axil_system
// -----------------------------------------------------------------------------
module tb_axil_system;
    localparam int NM = 2, NS = 3;
    localparam logic [63:0] ID_VALUE = 64'hC0DE_CAFE_0000_0018;

    logic clk = 1'b0, rstn = 1'b0;
    initial forever #5 clk = ~clk;

    // requesters
    logic [NM-1:0]    cmd_valid = '0, cmd_we = '0;
    logic [NM*32-1:0] cmd_addr = '0;
    logic [NM*64-1:0] cmd_wdata = '0;
    logic [NM*8-1:0]  cmd_wstrb = '0;
    wire  [NM-1:0]    cmd_ready, rsp_valid, rsp_err;
    wire  [NM*64-1:0] rsp_rdata;

    // master BPI <-> xbar
    wire [NM-1:0] AWVALID, AWREADY, WVALID, WREADY, BVALID, BREADY, ARVALID, ARREADY, RVALID, RREADY;
    wire [NM*32-1:0] AWADDR, ARADDR;  wire [NM*3-1:0] AWPROT, ARPROT;
    wire [NM*64-1:0] WDATA, RDATA;    wire [NM*8-1:0] WSTRB;  wire [NM*2-1:0] BRESP, RRESP;
    // xbar <-> slave BPI
    wire [NS-1:0] mAWVALID, mAWREADY, mWVALID, mWREADY, mBVALID, mBREADY, mARVALID, mARREADY, mRVALID, mRREADY;
    wire [NS*32-1:0] mAWADDR, mARADDR;  wire [NS*3-1:0] mAWPROT, mARPROT;
    wire [NS*64-1:0] mWDATA, mRDATA;    wire [NS*8-1:0] mWSTRB;  wire [NS*2-1:0] mBRESP, mRRESP;

    for (genvar m = 0; m < NM; m++) begin : g_m
        axil_master_bpi #(.DATA_W(64), .ADDR_W(32), .PROT(m == 0 ? 3'b101 : 3'b010)) u (
            .ACLK(clk), .ARESETn(rstn),
            .cmd_valid(cmd_valid[m]), .cmd_ready(cmd_ready[m]), .cmd_we(cmd_we[m]), .cmd_addr(cmd_addr[32*m +: 32]),
            .cmd_wdata(cmd_wdata[64*m +: 64]), .cmd_wstrb(cmd_wstrb[8*m +: 8]),
            .rsp_valid(rsp_valid[m]), .rsp_rdata(rsp_rdata[64*m +: 64]), .rsp_err(rsp_err[m]),
            .AWVALID(AWVALID[m]), .AWREADY(AWREADY[m]), .AWADDR(AWADDR[32*m +: 32]), .AWPROT(AWPROT[3*m +: 3]),
            .WVALID(WVALID[m]), .WREADY(WREADY[m]), .WDATA(WDATA[64*m +: 64]), .WSTRB(WSTRB[8*m +: 8]),
            .BVALID(BVALID[m]), .BREADY(BREADY[m]), .BRESP(BRESP[2*m +: 2]),
            .ARVALID(ARVALID[m]), .ARREADY(ARREADY[m]), .ARADDR(ARADDR[32*m +: 32]), .ARPROT(ARPROT[3*m +: 3]),
            .RVALID(RVALID[m]), .RREADY(RREADY[m]), .RDATA(RDATA[64*m +: 64]), .RRESP(RRESP[2*m +: 2]));
    end

    axil_xbar #(.N_M(NM), .N_S(NS), .ADDR_W(32), .DATA_W(64), .REGISTER_PORTS(1'b1)) xbar (
        .ACLK(clk), .ARESETn(rstn),
        .s_AWVALID(AWVALID), .s_AWREADY(AWREADY), .s_AWADDR(AWADDR), .s_AWPROT(AWPROT),
        .s_WVALID(WVALID), .s_WREADY(WREADY), .s_WDATA(WDATA), .s_WSTRB(WSTRB),
        .s_BVALID(BVALID), .s_BREADY(BREADY), .s_BRESP(BRESP),
        .s_ARVALID(ARVALID), .s_ARREADY(ARREADY), .s_ARADDR(ARADDR), .s_ARPROT(ARPROT),
        .s_RVALID(RVALID), .s_RREADY(RREADY), .s_RDATA(RDATA), .s_RRESP(RRESP),
        .m_AWVALID(mAWVALID), .m_AWREADY(mAWREADY), .m_AWADDR(mAWADDR), .m_AWPROT(mAWPROT),
        .m_WVALID(mWVALID), .m_WREADY(mWREADY), .m_WDATA(mWDATA), .m_WSTRB(mWSTRB),
        .m_BVALID(mBVALID), .m_BREADY(mBREADY), .m_BRESP(mBRESP),
        .m_ARVALID(mARVALID), .m_ARREADY(mARREADY), .m_ARADDR(mARADDR), .m_ARPROT(mARPROT),
        .m_RVALID(mRVALID), .m_RREADY(mRREADY), .m_RDATA(mRDATA), .m_RRESP(mRRESP));

    for (genvar s = 0; s < NS; s++) begin : g_s
        logic [31:0] ra;  logic [63:0] rw, rr;  logic [7:0] rs;  logic rwe, rre, rerr;
        axil_slave_bpi #(.DATA_W(64), .ADDR_W(32)) u (
            .ACLK(clk), .ARESETn(rstn),
            .AWVALID(mAWVALID[s]), .AWREADY(mAWREADY[s]), .AWADDR(mAWADDR[32*s +: 32]), .AWPROT(mAWPROT[3*s +: 3]),
            .WVALID(mWVALID[s]), .WREADY(mWREADY[s]), .WDATA(mWDATA[64*s +: 64]), .WSTRB(mWSTRB[8*s +: 8]),
            .BVALID(mBVALID[s]), .BREADY(mBREADY[s]), .BRESP(mBRESP[2*s +: 2]),
            .ARVALID(mARVALID[s]), .ARREADY(mARREADY[s]), .ARADDR(mARADDR[32*s +: 32]), .ARPROT(mARPROT[3*s +: 3]),
            .RVALID(mRVALID[s]), .RREADY(mRREADY[s]), .RDATA(mRDATA[64*s +: 64]), .RRESP(mRRESP[2*s +: 2]),
            .reg_addr(ra), .reg_wdata(rw), .reg_wstrb(rs), .reg_we(rwe), .reg_re(rre), .reg_rdata(rr), .reg_err(rerr));
        // the stub decodes only the offset inside its window
        bpi_regfile_stub #(.ADDR_W(32)) r (.clk(clk), .ARESETn(rstn),
            .reg_addr(ra & 32'h0000_0FFF), .reg_wdata(rw), .reg_wstrb(rs), .reg_we(rwe), .reg_re(rre),
            .reg_rdata(rr), .reg_err(rerr));
    end

    // ---------------------------------------------------------------- utils
    int unsigned rng = 32'h1234567;
    function automatic int unsigned rnd();
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng;
    endfunction
    int checks = 0, errors = 0;
    task automatic check_true(input logic c, input string w);
        checks++;
        if (c !== 1'b1) begin errors++; if (errors <= 30) $display("FAIL @%0d ns: %s", $time, w); end
    endtask
    task automatic check_eq(input logic [63:0] g, input logic [63:0] e, input string w);
        checks++;
        if (g !== e) begin errors++; if (errors <= 30) $display("FAIL @%0d ns: %s: got %h expected %h", $time, w, g, e); end
    endtask

    // reference: [slave][reg 0..1]; requester m owns reg m (REG0/REG1), so no write overlap
    logic [63:0] ref_r [0:NS-1][0:1];
    // statistics
    int n_ok = 0, n_err_dec = 0, n_err_stub = 0, n_contend = 0;

    // ------------------------------------------------------------ requester (one process per master)
    // negedge: sample what the coming edge sees; posedge+1ns: drive
    int nacc = 800, seed = 1;
    int done_cnt = 0;
    logic [NM-1:0] fin = '0;

    task automatic requester(input int m);
        logic [31:0] a;  logic we;  logic [63:0] d;  logic [7:0] st;
        int s, r, kind, tmo;
        logic [63:0] got; logic gerr;
        for (int i = 0; i < nacc; i++) begin
            s = rnd() % NS;  r = rnd() % 4;  we = rnd() % 2;
            kind = rnd() % 10;                      // 0: unmapped, 1: misaligned, 2: write to ID reg, else normal
            d = {rnd(), rnd()};  st = (rnd() % 3 == 0) ? 8'hff : rnd();
            a = 32'h4000_0000 + 32'(s) * 32'h1000 + 32'(r) * 8;
            if (kind == 0) begin a = (rnd() % 2) ? 32'h4000_3000 + 32'(m) * 8 : 32'(rnd()) & 32'h3FFF_FFF8; s = -1; end
            else if (kind == 1) begin a = a + 32'd4; end
            else if (kind == 2) begin a = 32'h4000_0000 + 32'(s) * 32'h1000 + 32'h18; we = 1; end
            else if (we) begin r = m; a = 32'h4000_0000 + 32'(s) * 32'h1000 + 32'(m) * 8; end   // writes only to own register
            // issue
            @(posedge clk); #1;
            cmd_valid[m] = 1; cmd_we[m] = we; cmd_addr[32*m +: 32] = a; cmd_wdata[64*m +: 64] = d; cmd_wstrb[8*m +: 8] = st;
            do begin @(negedge clk); end while (!(cmd_ready[m] === 1'b1));
            @(posedge clk); #1;
            cmd_valid[m] = 0;
            tmo = 0;
            do begin @(negedge clk); tmo++; end while (rsp_valid[m] !== 1'b1 && tmo < 2000);
            check_true(tmo < 2000, "response timeout");
            got = rsp_rdata[64*m +: 64];  gerr = rsp_err[m];
            // check
            if (kind == 0) begin
                check_true(gerr, "unmapped access must give an error");  n_err_dec++;
                if (!we) check_eq(got, 64'h0, "unmapped read data");
            end else if (kind == 1 || kind == 2) begin
                check_true(gerr, "misaligned / read-only write must give an error");  n_err_stub++;
            end else begin
                check_true(!gerr, "normal access must not give an error");  n_ok++;
                if (we) begin
                    for (int b = 0; b < 8; b++) if (st[b]) ref_r[s][m][8*b +: 8] = d[8*b +: 8];
                end else if (r == 3) check_eq(got, ID_VALUE, "register 3 reads the ID");
                else if (r == m) check_eq(got, ref_r[s][m], "own register read");
                // register of the other requester: value unknown here, only that it is not an error
            end
            if (rnd() % 3 == 0) repeat (rnd() % 4) @(posedge clk);
        end
        fin[m] = 1;
    endtask

    initial begin
        if ($test$plusargs("VCD")) begin $dumpfile("tb.vcd"); $dumpvars(0, tb_axil_system); end
        if ($value$plusargs("SEED=%d", seed)) ;
        if ($value$plusargs("NUM=%d", nacc)) ;
        rng ^= 32'(seed) * 32'h9E3779B1;  if (rng == 0) rng = 1;
        for (int s = 0; s < NS; s++) for (int i = 0; i < 2; i++) ref_r[s][i] = '0;
        $display("axil system testbench (2 master BPIs -> xbar -> 3 slave BPIs), SEED=%0d NUM=%0d", seed, nacc);
        repeat (4) @(posedge clk);
        #1 rstn = 1;
        repeat (3) @(posedge clk);
        fork requester(0); requester(1); join
        repeat (10) @(posedge clk);
        $display("accesses: %0d normal, %0d unmapped (DECERR), %0d stub errors", n_ok, n_err_dec, n_err_stub);
        check_true(n_ok > nacc && n_err_dec > 10 && n_err_stub > 10, "coverage: access mix too thin");
        if (errors == 0) $display("PASS: all %0d checks passed", checks);
        else             $display("FAIL: %0d of %0d checks failed", errors, checks);
        $finish;
    end

    // protocol monitor on the master side of the crossbar: VALID stable until READY
    logic [NM-1:0] pv_aw = '0, pr_aw = '0, pv_w = '0, pr_w = '0, pv_ar = '0, pr_ar = '0;
    logic [NM*32-1:0] pa_aw = '0, pa_ar = '0;
    always @(negedge clk) if (rstn) begin
        for (int m = 0; m < NM; m++) begin
            if (pv_aw[m] && !pr_aw[m]) check_true(AWVALID[m] && AWADDR[32*m +: 32] == pa_aw[32*m +: 32], "AW unstable");
            if (pv_ar[m] && !pr_ar[m]) check_true(ARVALID[m] && ARADDR[32*m +: 32] == pa_ar[32*m +: 32], "AR unstable");
            if (pv_w[m]  && !pr_w[m])  check_true(WVALID[m], "W dropped");
        end
        if (AWVALID[0] && AWVALID[1] && AWADDR[31:12] == AWADDR[63:44]) n_contend++;
        pv_aw = AWVALID; pr_aw = AWREADY; pa_aw = AWADDR;
        pv_ar = ARVALID; pr_ar = ARREADY; pa_ar = ARADDR;
        pv_w = WVALID;   pr_w = WREADY;
    end
    initial begin #500_000_000; $display("FAIL: global timeout"); $finish; end
endmodule
