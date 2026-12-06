`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_axil_slave_bpi_simple.sv : barebones directed testbench for axil_slave_bpi (SystemVerilog)
//
// Files:  axil_slave_bpi.sv  bpi_regfile_stub.sv  tb_axil_slave_bpi_simple.sv
// Top:    tb_axil_slave_bpi_simple      (in Vivado: type "run all" in the Tcl console)
//
// Register map of the stub (see bpi_regfile_stub.sv):
//   0x00, 0x08, 0x10  read/write       0x18  read-only (ID)       others -> SLVERR
//
// How it works: two tasks, axi_write() and axi_read(), do one AXI4-Lite transaction
// each. Signals are driven and sampled on the FALLING clock edge, the DUT changes on
// the rising edge, so the testbench and the DUT never race. A handshake seen at a
// falling edge (VALID and READY both high) completes at the next rising edge.
// Every check prints one line; the last line says PASS or FAIL.
// -----------------------------------------------------------------------------
module tb_axil_slave_bpi_simple;

    // ---------------------------------------------------------------- clock, reset
    logic clk  = 1'b0;
    logic rstn = 1'b0;
    initial forever #5 clk = ~clk;                // 100 MHz

    // ---------------------------------------------------------------- AXI4-Lite bus
    logic        awvalid = 0, wvalid = 0, bready = 0, arvalid = 0, rready = 0;
    logic [31:0] awaddr  = 0, araddr = 0;
    logic [63:0] wdata   = 0;
    logic [7:0]  wstrb   = 0;
    logic        awready, wready, bvalid, arready, rvalid;
    logic [1:0]  bresp, rresp;
    logic [63:0] rdata;

    // native register interface between the BPI and the stub
    logic [31:0] reg_addr;
    logic [63:0] reg_wdata, reg_rdata;
    logic [7:0]  reg_wstrb;
    logic        reg_we, reg_re, reg_err;

    axil_slave_bpi dut (
        .ACLK(clk), .ARESETn(rstn),
        .AWVALID(awvalid), .AWREADY(awready), .AWADDR(awaddr), .AWPROT(3'b000),
        .WVALID(wvalid),   .WREADY(wready),   .WDATA(wdata),   .WSTRB(wstrb),
        .BVALID(bvalid),   .BREADY(bready),   .BRESP(bresp),
        .ARVALID(arvalid), .ARREADY(arready), .ARADDR(araddr), .ARPROT(3'b000),
        .RVALID(rvalid),   .RREADY(rready),   .RDATA(rdata),   .RRESP(rresp),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_we(reg_we), .reg_re(reg_re), .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    bpi_regfile_stub u_regfile (
        .clk(clk), .ARESETn(rstn),
        .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_wstrb(reg_wstrb),
        .reg_we(reg_we), .reg_re(reg_re), .reg_rdata(reg_rdata), .reg_err(reg_err)
    );

    // ---------------------------------------------------------------- constants
    localparam logic [1:0]  OKAY   = 2'b00, SLVERR = 2'b10;
    localparam logic [31:0] REG0 = 32'h00, REG1 = 32'h08, REG2 = 32'h10, IDREG = 32'h18;
    localparam logic [63:0] ID_VALUE = 64'hC0DE_CAFE_0000_0018;

    int errors = 0;
    int checks = 0;

    // ---------------------------------------------------------------- bus tasks
    // Write: AW and W are presented together unless one is made to lead.
    //   lead_aw / lead_w : cycles by which AW (or W) is presented before the other
    //   b_delay          : cycles BREADY is held low before it is raised
    task automatic axi_write(input  logic [31:0] addr, input logic [63:0] data, input logic [7:0] strb,
                            input  int lead_aw, input int lead_w, input int b_delay,
                            output logic [1:0] resp);
        begin
            // present AW and W (one of them first if requested)
            if (lead_aw > 0) begin awvalid = 1; awaddr = addr; repeat (lead_aw) @(negedge clk); end
            if (lead_w  > 0) begin wvalid = 1; wdata = data; wstrb = strb; repeat (lead_w) @(negedge clk); end
            awvalid = 1; awaddr = addr;
            wvalid  = 1; wdata  = data; wstrb = strb;
            @(negedge clk);
            while (!(awready && wready)) @(negedge clk);   // handshake at the next rising edge
            @(negedge clk);                                // ...it has happened, drop VALIDs
            awvalid = 0; wvalid = 0;
            // response
            repeat (b_delay) @(negedge clk);
            bready = 1;
            while (!bvalid) @(negedge clk);
            resp = bresp;
            @(negedge clk);                                // B handshake done
            bready = 0;
        end
    endtask

    // Read: r_delay = cycles RREADY is held low after the address handshake
    task automatic axi_read(input  logic [31:0] addr, input int r_delay,
                           output logic [63:0] data, output logic [1:0] resp);
        begin
            arvalid = 1; araddr = addr;
            @(negedge clk);
            while (!arready) @(negedge clk);               // handshake at the next rising edge
            @(negedge clk);
            arvalid = 0;
            repeat (r_delay) @(negedge clk);
            rready = 1;
            while (!rvalid) @(negedge clk);
            data = rdata;
            resp = rresp;
            @(negedge clk);                                // R handshake done
            rready = 0;
        end
    endtask

    // ---------------------------------------------------------------- checking tasks
    logic [1:0]  r_resp;
    logic [63:0] r_data;

    task automatic check_write(input logic [31:0] addr, input logic [63:0] data, input logic [7:0] strb,
                              input int lead_aw, input int lead_w, input int b_delay,
                              input logic [1:0] exp_resp);
        begin
            axi_write(addr, data, strb, lead_aw, lead_w, b_delay, r_resp);
            checks = checks + 1;
            if (r_resp !== exp_resp) begin
                errors = errors + 1;
                $display("FAIL  write 0x%02h data 0x%h strb 0x%h : BRESP %0d, expected %0d",
                         addr, data, strb, r_resp, exp_resp);
            end else
                $display("ok    write 0x%02h data 0x%h strb 0x%h : BRESP %0d", addr, data, strb, r_resp);
        end
    endtask

    // exp_data is only compared when exp_resp is OKAY
    task automatic check_read(input logic [31:0] addr, input int r_delay,
                             input logic [63:0] exp_data, input logic [1:0] exp_resp);
        begin
            axi_read(addr, r_delay, r_data, r_resp);
            checks = checks + 1;
            if (r_resp !== exp_resp || (exp_resp == OKAY && r_data !== exp_data)) begin
                errors = errors + 1;
                $display("FAIL  read  0x%02h : RRESP %0d data 0x%h, expected RRESP %0d data 0x%h",
                         addr, r_resp, r_data, exp_resp, exp_data);
            end else
                $display("ok    read  0x%02h : RRESP %0d data 0x%h", addr, r_resp, r_data);
        end
    endtask

    task automatic check_true(input logic cond, input string what);
        begin
            checks = checks + 1;
            if (!cond) begin errors = errors + 1; $display("FAIL  %0s", what); end
            else                                    $display("ok    %0s", what);
        end
    endtask

    // ---------------------------------------------------------------- test sequence
    initial begin
        // reset for 5 clock cycles
        rstn = 0;
        repeat (5) @(negedge clk);
        rstn = 1;
        repeat (2) @(negedge clk);

        $display("--- 1. reset values");
        check_read(REG0,  0, 64'h0, OKAY);
        check_read(REG1,  0, 64'h0, OKAY);
        check_read(REG2,  0, 64'h0, OKAY);
        check_read(IDREG, 0, ID_VALUE, OKAY);

        $display("--- 2. write and read back");
        check_write(REG0, 64'h0123_4567_89AB_CDEF, 8'hFF, 0, 0, 0, OKAY);
        check_write(REG1, 64'hFEDC_BA98_7654_3210, 8'hFF, 0, 0, 0, OKAY);
        check_write(REG2, 64'hA5A5_5A5A_F0F0_0F0F, 8'hFF, 0, 0, 0, OKAY);
        check_read(REG0, 0, 64'h0123_4567_89AB_CDEF, OKAY);
        check_read(REG1, 0, 64'hFEDC_BA98_7654_3210, OKAY);
        check_read(REG2, 0, 64'hA5A5_5A5A_F0F0_0F0F, OKAY);

        $display("--- 3. byte strobes");
        check_write(REG2, 64'h0, 8'hFF, 0, 0, 0, OKAY);                       // clear
        check_write(REG2, 64'hFFFF_FFFF_FFFF_FFFF, 8'h0F, 0, 0, 0, OKAY);     // low half only
        check_read (REG2, 0, 64'h0000_0000_FFFF_FFFF, OKAY);
        check_write(REG2, 64'h1234_5678_9ABC_DEF0, 8'hF0, 0, 0, 0, OKAY);     // high half only
        check_read (REG2, 0, 64'h1234_5678_FFFF_FFFF, OKAY);
        check_write(REG2, 64'h0, 8'h00, 0, 0, 0, OKAY);                       // no strobes: no change
        check_read (REG2, 0, 64'h1234_5678_FFFF_FFFF, OKAY);

        $display("--- 4. read-only register");
        check_write(IDREG, 64'h1, 8'hFF, 0, 0, 0, SLVERR);
        check_read (IDREG, 0, ID_VALUE, OKAY);                                // unchanged

        $display("--- 5. unmapped and misaligned addresses");
        check_write(32'h20, 64'hDEAD_BEEF, 8'hFF, 0, 0, 0, SLVERR);
        check_read (32'h20, 0, 64'h0, SLVERR);
        check_write(32'h04, 64'hDEAD_BEEF, 8'hFF, 0, 0, 0, SLVERR);           // not 8-byte aligned
        check_read (32'h04, 0, 64'h0, SLVERR);
        check_read (REG1, 0, 64'hFEDC_BA98_7654_3210, OKAY);                  // nothing was corrupted

        $display("--- 6. slow master: BREADY / RREADY held low");
        check_write(REG1, 64'h1111_2222_3333_4444, 8'hFF, 0, 0, 5, OKAY);
        check_read (REG1, 5, 64'h1111_2222_3333_4444, OKAY);

        $display("--- 7. AW and W arriving at different times");
        check_write(REG0, 64'hAAAA_0001, 8'hFF, 3, 0, 0, OKAY);               // AW 3 cycles before W
        check_read (REG0, 0, 64'hAAAA_0001, OKAY);
        check_write(REG0, 64'hBBBB_0002, 8'hFF, 0, 3, 0, OKAY);               // W 3 cycles before AW
        check_read (REG0, 0, 64'hBBBB_0002, OKAY);

        $display("--- 8. reset while a response is waiting");
        // start a write but never accept the response (BREADY stays 0)
        awvalid = 1; awaddr = REG1; wvalid = 1; wdata = 64'hDEAD_DEAD_DEAD_DEAD; wstrb = 8'hFF;
        @(negedge clk);
        while (!(awready && wready)) @(negedge clk);
        @(negedge clk);
        awvalid = 0; wvalid = 0;
        while (!bvalid) @(negedge clk);                                       // BVALID is up and stuck
        repeat (2) @(negedge clk);
        check_true(bvalid, "BVALID still waiting for BREADY");
        rstn = 0;                                                             // reset hits
        repeat (3) @(negedge clk);
        check_true(!bvalid && !rvalid && !awready && !wready && !arready, "all DUT outputs low in reset");
        rstn = 1;
        repeat (2) @(negedge clk);
        check_read(REG1, 0, 64'h0, OKAY);                                     // reset cleared the register
        check_write(REG1, 64'h5555, 8'hFF, 0, 0, 0, OKAY);                    // and the DUT works again
        check_read (REG1, 0, 64'h5555, OKAY);

        $display("----------------------------------------------");
        if (errors == 0) $display("PASS: all %0d checks passed", checks);
        else             $display("FAIL: %0d of %0d checks failed", errors, checks);
        $finish;
    end

    // stop a hung test instead of simulating forever
    initial begin
        #200000;
        $display("FAIL: timeout (the DUT or a task is stuck)");
        $finish;
    end

endmodule
