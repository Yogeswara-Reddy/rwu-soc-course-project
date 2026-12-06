`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// axil_slave_bpi.sv : AXI4-Lite slave BPI (bus protocol interface)
//
// Wraps a simple register-style peripheral (e.g. GPIO) behind AXI4-Lite.
//
//  * One outstanding transaction at a time (reads and writes share one FSM).
//  * No skid buffers: every AXI output is registered, so there is no
//    combinatorial path from an AXI input to an AXI output.
//  * FSM follows the Cummings/Chambers "4-always-block" style:
//      (1) state register   (2) next-state logic (always_comb)
//      (3) next-output logic (always_comb)   (4) output register
//    plus one small datapath block that latches addresses/data/responses.
//  * Synchronous, active-low reset (ARESETn).
//
// Native register interface (BPI -> peripheral), single clock:
//   reg_addr, reg_wdata, reg_wstrb  stable for the whole EXEC cycle
//   reg_we / reg_re                 exactly one cycle high per access
//   reg_rdata, reg_err              PERIPHERAL -> BPI. Must be a combinatorial
//                                   function of reg_addr, reg_we, reg_re (and registered
//                                   peripheral state ONLY), valid in the same
//                                   cycle as reg_we/reg_re. reg_err = 1 gives
//                                   SLVERR (unmapped / read-only / bad access).
//   Peripherals that need wait states are out of scope for this first version.
//
// Transaction flow (Moore-style, outputs registered and aligned with state):
//   IDLE   : wait for (AWVALID && WVALID) or ARVALID. Writes win if both.
//   ACCEPT : READY(s) high for exactly one cycle. Address/data latched at the
//            end of this cycle (the VALID/READY handshake edge).
//   EXEC   : reg_we or reg_re high. reg_rdata/reg_err captured at cycle end.
//   REPLY  : BVALID or RVALID high until BREADY / RREADY, then back to IDLE.
// -----------------------------------------------------------------------------
module axil_slave_bpi #(
    parameter int DATA_W = 64,
    parameter int ADDR_W = 32
) (
    input  logic                 ACLK,
    input  logic                 ARESETn,

    // ---- AXI4-Lite slave: write address channel
    input  logic                 AWVALID,
    output logic                 AWREADY,
    input  logic [ADDR_W-1:0]    AWADDR,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [2:0]           AWPROT,   // not used by this BPI
    /* verilator lint_on UNUSEDSIGNAL */

    // ---- write data channel
    input  logic                 WVALID,
    output logic                 WREADY,
    input  logic [DATA_W-1:0]    WDATA,
    input  logic [DATA_W/8-1:0]  WSTRB,

    // ---- write response channel
    output logic                 BVALID,
    input  logic                 BREADY,
    output logic [1:0]           BRESP,

    // ---- read address channel
    input  logic                 ARVALID,
    output logic                 ARREADY,
    input  logic [ADDR_W-1:0]    ARADDR,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [2:0]           ARPROT,   // not used by this BPI
    /* verilator lint_on UNUSEDSIGNAL */

    // ---- read data channel
    output logic                 RVALID,
    input  logic                 RREADY,
    output logic [DATA_W-1:0]    RDATA,
    output logic [1:0]           RRESP,

    // ---- native register interface (to the peripheral)
    output logic [ADDR_W-1:0]    reg_addr,
    output logic [DATA_W-1:0]    reg_wdata,
    output logic [DATA_W/8-1:0]  reg_wstrb,
    output logic                 reg_we,
    output logic                 reg_re,
    input  logic [DATA_W-1:0]    reg_rdata,
    input  logic                 reg_err
);

    localparam logic [1:0] RESP_OKAY   = 2'b00;
    localparam logic [1:0] RESP_SLVERR = 2'b10;

    typedef enum logic [1:0] {
        IDLE   = 2'b00,
        ACCEPT = 2'b01,
        EXEC   = 2'b11,
        REPLY  = 2'b10,
        XXX    = 'x
    } state_e;

    state_e state, next;

    logic is_write;                      // direction of the transaction in flight
    logic wr_sel;                        // write chosen in IDLE (AW and W both valid)
    logic n_awready, n_wready, n_arready, n_bvalid, n_rvalid, n_we, n_re;

    assign wr_sel = AWVALID && WVALID;

    // ---- (1) state register ------------------------------------------------
    always_ff @(posedge ACLK)
        if (!ARESETn) state <= IDLE;
        else          state <= next;

    // ---- (2) next-state logic ----------------------------------------------
    always_comb begin
        next = XXX;
        case (state)
            IDLE   : if (wr_sel || ARVALID)                      next = ACCEPT;
                     else                                        next = IDLE;   //@ loopback
            ACCEPT :                                             next = EXEC;
            EXEC   :                                             next = REPLY;
            REPLY  : if (is_write ? BREADY : RREADY)             next = IDLE;
                     else                                        next = REPLY;  //@ loopback
            default:                                             next = XXX;
        endcase
    end

    // ---- (3) next-output logic (values the control outputs take NEXT cycle) --
    always_comb begin
        n_awready = '0;
        n_wready  = '0;
        n_arready = '0;
        n_we      = '0;
        n_re      = '0;
        n_bvalid  = '0;
        n_rvalid  = '0;
        case (state)
            IDLE   : if (wr_sel) begin
                         n_awready = '1;   // ACCEPT (write)
                         n_wready  = '1;
                     end else if (ARVALID)
                         n_arready = '1;   // ACCEPT (read)
            ACCEPT : if (is_write) n_we = '1;     // EXEC
                     else          n_re = '1;
            EXEC   : if (is_write) n_bvalid = '1; // REPLY
                     else          n_rvalid = '1;
            REPLY  : if (is_write) n_bvalid = !BREADY; // hold until accepted
                     else          n_rvalid = !RREADY;
            default: begin
                n_awready = 'x;  n_wready = 'x;  n_arready = 'x;
                n_we      = 'x;  n_re     = 'x;
                n_bvalid  = 'x;  n_rvalid = 'x;
            end
        endcase
    end

    // ---- (4) output register -----------------------------------------------
    always_ff @(posedge ACLK)
        if (!ARESETn) begin
            AWREADY <= '0;  WREADY <= '0;  ARREADY <= '0;
            reg_we  <= '0;  reg_re <= '0;
            BVALID  <= '0;  RVALID <= '0;
        end else begin
            AWREADY <= n_awready;  WREADY <= n_wready;  ARREADY <= n_arready;
            reg_we  <= n_we;       reg_re <= n_re;
            BVALID  <= n_bvalid;   RVALID <= n_rvalid;
        end

    // ---- datapath: direction, address/data latch, response capture ----------
    // Each register only changes in a state where its channel is not valid, so
    // payloads are stable whenever VALID is high.
    always_ff @(posedge ACLK)
        if (!ARESETn) begin
            is_write  <= '0;
            reg_addr  <= '0;
            reg_wdata <= '0;
            reg_wstrb <= '0;
            BRESP     <= RESP_OKAY;
            RRESP     <= RESP_OKAY;
            RDATA     <= '0;
        end else begin
            case (state)
                IDLE   : is_write <= wr_sel;
                ACCEPT : begin                       // handshake edge
                    reg_addr <= is_write ? AWADDR : ARADDR;
                    if (is_write) begin
                        reg_wdata <= WDATA;
                        reg_wstrb <= WSTRB;
                    end
                end
                EXEC   : begin                       // peripheral answers this cycle
                    if (is_write) BRESP <= reg_err ? RESP_SLVERR : RESP_OKAY;
                    else begin
                        RRESP <= reg_err ? RESP_SLVERR : RESP_OKAY;
                        RDATA <= reg_rdata;
                    end
                end
                default: ;
            endcase
        end

endmodule
