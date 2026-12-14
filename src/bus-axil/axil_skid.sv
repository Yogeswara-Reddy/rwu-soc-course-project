`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// axil_skid.sv : valid/ready skid buffer (full-throughput register slice)
//
// Sits in one AXI channel. Both the "ready" going back to the source and the
// "valid + data" going to the destination come straight from flip-flops, so
// there is NO combinatorial path from any input to any output (AXI spec A3.1.1:
// "On master and slave interfaces, there must be no combinatorial paths between
// input and output signals"), and it still moves one beat per clock.
//
//            in_valid/in_data --> [ out reg ] --> out_valid/out_data
//            in_ready <--------   [ skid reg]  <-- out_ready
//
// How it works
//   * Normally every beat goes through the output register: latency 1 cycle.
//   * in_ready is high as long as the skid register is empty.
//   * When the destination stalls (out_valid && !out_ready) while a new beat is
//     accepted, that beat "skids" into the skid register and in_ready drops.
//     As soon as the destination takes the output beat, the skid beat moves into
//     the output register and in_ready returns.
//   * Always-ready destination: 1 beat per cycle, skid register never used.
//
// Parameter REG = 0 turns the module into plain wires (combinatorial pass-
// through: smaller and faster to build, but then it is the user's job to keep
// the system free of input-to-output paths).
//
// Reset: synchronous, active low.
// -----------------------------------------------------------------------------
module axil_skid #(
    parameter int W   = 8,      // payload width
    parameter bit REG = 1'b1    // 1 = registered (skid buffer), 0 = wires
) (
    input  logic         clk,
    input  logic         rstn,

    input  logic         in_valid,
    output logic         in_ready,
    input  logic [W-1:0] in_data,

    output logic         out_valid,
    input  logic         out_ready,
    output logic [W-1:0] out_data
);

    if (REG) begin : g_skid
        logic         skid_valid;
        logic [W-1:0] skid_data;

        assign in_ready = !skid_valid;               // flop output, never depends on an input

        always_ff @(posedge clk) begin
            if (!rstn) begin
                out_valid  <= 1'b0;
                out_data   <= '0;
                skid_valid <= 1'b0;
                skid_data  <= '0;
            end else if (skid_valid) begin
                // output register is full and the input is blocked
                if (out_ready) begin
                    out_data   <= skid_data;         // out_valid stays 1
                    skid_valid <= 1'b0;
                end
            end else if (!out_valid || out_ready) begin
                // output register is free (or being freed): the input goes straight through
                out_valid <= in_valid;
                if (in_valid) out_data <= in_data;
            end else if (in_valid) begin
                // output stalled, new beat arrives: park it in the skid register
                skid_valid <= 1'b1;
                skid_data  <= in_data;
            end
        end
    end else begin : g_wires
        assign in_ready  = out_ready;
        assign out_valid = in_valid;
        assign out_data  = in_data;
        wire unused = &{1'b0, clk, rstn};
    end

endmodule
