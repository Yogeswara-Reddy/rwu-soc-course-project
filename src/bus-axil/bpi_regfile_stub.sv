`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// bpi_regfile_stub.sv : simulation stand-in for a peripheral behind axil_slave_bpi
//
// Implements the native register interface contract of the BPI:
//   reg_rdata / reg_err are combinatorial from reg_addr, reg_we/reg_re and the
//   registers below (never from an AXI input), valid in the cycle reg_we/reg_re
//   is high.
//
// Register map (64-bit registers, byte offsets):
//   0x00 REG0  RW, byte strobes honoured     \
//   0x08 REG1  RW, byte strobes honoured      > reset value 0
//   0x10 REG2  RW, byte strobes honoured     /
//   0x18 ID    RO, constant ID_VALUE; a WRITE to it returns reg_err (no side effect)
//   anything else, or a non-8-byte-aligned address -> reg_err (read and write)
//
// Reset: synchronous, active low. All registers are cleared by ARESETn and, for
// a clean time-0 state in simulators, also by an initial block.
// -----------------------------------------------------------------------------
module bpi_regfile_stub #(
    parameter int ADDR_W = 32
) (
    input  logic              clk,
    input  logic              ARESETn,

    input  logic [ADDR_W-1:0] reg_addr,
    input  logic [63:0]       reg_wdata,
    input  logic [7:0]        reg_wstrb,
    input  logic              reg_we,
    input  logic              reg_re,
    output logic [63:0]       reg_rdata,
    output logic              reg_err
);

    localparam logic [63:0] ID_VALUE = 64'hC0DE_CAFE_0000_0018;

    logic [63:0] regs [0:2];

    logic        mapped;     // inside the 4-register window and 8-byte aligned
    logic [1:0]  idx;

    assign mapped = (reg_addr[ADDR_W-1:5] == '0) && (reg_addr[2:0] == 3'b000);
    assign idx    = reg_addr[4:3];

    // read data and error: combinatorial
    always_comb begin
        reg_rdata = '0;
        reg_err   = 1'b0;
        if (!mapped) begin
            reg_err = 1'b1;
        end else begin
            case (idx)
                2'd0:    reg_rdata = regs[0];
                2'd1:    reg_rdata = regs[1];
                2'd2:    reg_rdata = regs[2];
                default: begin
                    reg_rdata = ID_VALUE;
                    if (reg_we) reg_err = 1'b1;   // write to read-only register
                end
            endcase
        end
    end

    // writes: byte strobes honoured
    always_ff @(posedge clk) begin
        if (!ARESETn) begin
            for (int i = 0; i < 3; i++) regs[i] <= '0;
        end else if (reg_we && mapped && (idx != 2'd3)) begin
            for (int b = 0; b < 8; b++)
                if (reg_wstrb[b]) regs[idx][8*b +: 8] <= reg_wdata[8*b +: 8];
        end
    end

    // known state at time 0 (before the first reset edge)
    initial begin
        for (int i = 0; i < 3; i++) regs[i] = '0;
    end

endmodule
