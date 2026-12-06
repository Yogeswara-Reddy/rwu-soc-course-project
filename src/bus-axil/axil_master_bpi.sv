`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// axil_master_bpi.sv : AXI4-Lite master BPI (bus protocol interface)
//
// Turns a simple native command/response interface (e.g. from the MEM stage of
// the CPU for D-side accesses, or the IF stage for I-side fetches) into
// AXI4-Lite transactions.
//
//  * One outstanding transaction at a time (reads and writes share one FSM).
//  * No skid buffers: every AXI output is registered, so there is no
//    combinatorial path from an AXI input to an AXI output.
//  * FSM follows the Cummings/Chambers "4-always-block" style:
//      (1) state register   (2) next-state logic (always_comb)
//      (3) next-output logic (always_comb)   (4) output register
//    plus one small datapath block that latches the command and the response.
//  * Synchronous, active-low reset (ARESETn). While ARESETn is low every VALID
//    output is driven low (after the first reset clock edge), as the spec asks.
//
// Native interface (requester -> BPI), single clock:
//   cmd_valid/cmd_ready  A command is accepted on the clock edge where both are
//                        high (same rule as AXI). cmd_ready is a registered
//                        output, high only in IDLE. Hold cmd_valid and the
//                        cmd_* payload stable until cmd_ready was seen high.
//   cmd_we               1 = write, 0 = read
//   cmd_addr/wdata/wstrb payload; wdata/wstrb are ignored for reads
//   rsp_valid            exactly ONE cycle high when the transaction is done.
//                        The requester must be waiting for it (no rsp_ready:
//                        the CPU is stalled until the response arrives).
//   rsp_rdata            read data (writes: don't care)
//   rsp_err              1 = SLVERR or DECERR was returned (BRESP/RRESP[1])
//
// Transaction flow (Moore-style, outputs registered and aligned with state):
//   IDLE : cmd_ready high. On the command handshake the command is latched.
//   REQ  : AWVALID+WVALID (write) or ARVALID (read) are high. Each one drops
//          at its OWN handshake edge, so the AW and W channels are independent
//          (the slave may accept them in any order and with any delay).
//          Leave REQ when every address/data channel has been accepted.
//   RESP : BREADY or RREADY high until BVALID / RVALID is seen. The response
//          is captured on that handshake edge.
//   DONE : rsp_valid high for one cycle, then back to IDLE.
//
// AXI4-Lite notes: burst length is always 1, accesses are full width (the
// requester chooses WSTRB), no IDs. EXOKAY (resp = 01) cannot occur in
// AXI4-Lite and is treated as OKAY.
// -----------------------------------------------------------------------------
module axil_master_bpi #(
    parameter int          DATA_W = 64,
    parameter int          ADDR_W = 32,
    parameter logic [2:0]  PROT   = 3'b000   // drive AxPROT: [0] priv, [1] non-secure, [2] instruction
) (
    input  logic                 ACLK,
    input  logic                 ARESETn,

    // ---- native command / response interface
    input  logic                 cmd_valid,
    output logic                 cmd_ready,
    input  logic                 cmd_we,
    input  logic [ADDR_W-1:0]    cmd_addr,
    input  logic [DATA_W-1:0]    cmd_wdata,
    input  logic [DATA_W/8-1:0]  cmd_wstrb,
    output logic                 rsp_valid,
    output logic [DATA_W-1:0]    rsp_rdata,
    output logic                 rsp_err,

    // ---- AXI4-Lite master: write address channel
    output logic                 AWVALID,
    input  logic                 AWREADY,
    output logic [ADDR_W-1:0]    AWADDR,
    output logic [2:0]           AWPROT,

    // ---- write data channel
    output logic                 WVALID,
    input  logic                 WREADY,
    output logic [DATA_W-1:0]    WDATA,
    output logic [DATA_W/8-1:0]  WSTRB,

    // ---- write response channel
    input  logic                 BVALID,
    output logic                 BREADY,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [1:0]           BRESP,    // only bit 1 (error) is used
    /* verilator lint_on UNUSEDSIGNAL */

    // ---- read address channel
    output logic                 ARVALID,
    input  logic                 ARREADY,
    output logic [ADDR_W-1:0]    ARADDR,
    output logic [2:0]           ARPROT,

    // ---- read data channel
    input  logic                 RVALID,
    output logic                 RREADY,
    input  logic [DATA_W-1:0]    RDATA,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [1:0]           RRESP     // only bit 1 (error) is used
    /* verilator lint_on UNUSEDSIGNAL */
);

    typedef enum logic [1:0] {
        IDLE = 2'b00,
        REQ  = 2'b01,
        RESP = 2'b11,
        DONE = 2'b10,
        XXX  = 'x
    } state_e;

    state_e state, next;

    logic is_write;                       // direction of the transaction in flight
    logic [ADDR_W-1:0]   addr_q;          // latched command, stable until DONE
    logic [DATA_W-1:0]   wdata_q;
    logic [DATA_W/8-1:0] wstrb_q;

    // handshakes seen at the coming clock edge
    logic cmd_hs, resp_hs;
    // channels still unaccepted AFTER the coming edge
    logic aw_pend, w_pend, ar_pend;

    logic n_cmd_ready, n_rsp_valid;
    logic n_awvalid, n_wvalid, n_arvalid, n_bready, n_rready;

    assign cmd_hs  = cmd_valid && cmd_ready;
    assign resp_hs = is_write ? (BVALID && BREADY) : (RVALID && RREADY);

    assign aw_pend = AWVALID && !AWREADY;
    assign w_pend  = WVALID  && !WREADY;
    assign ar_pend = ARVALID && !ARREADY;

    // payload: the address bus is shared, only the matching VALID is ever high
    assign AWADDR = addr_q;
    assign ARADDR = addr_q;
    assign WDATA  = wdata_q;
    assign WSTRB  = wstrb_q;
    assign AWPROT = PROT;
    assign ARPROT = PROT;

    // ---- (1) state register ------------------------------------------------
    always_ff @(posedge ACLK)
        if (!ARESETn) state <= IDLE;
        else          state <= next;

    // ---- (2) next-state logic ----------------------------------------------
    always_comb begin
        next = XXX;
        case (state)
            IDLE : if (cmd_hs)                                  next = REQ;
                   else                                         next = IDLE;  //@ loopback
            REQ  : if (aw_pend || w_pend || ar_pend)            next = REQ;   //@ loopback
                   else                                         next = RESP;
            RESP : if (resp_hs)                                 next = DONE;
                   else                                         next = RESP;  //@ loopback
            DONE :                                              next = IDLE;
            default:                                            next = XXX;
        endcase
    end

    // ---- (3) next-output logic (values the control outputs take NEXT cycle) --
    always_comb begin
        n_cmd_ready = '0;
        n_rsp_valid = '0;
        n_awvalid   = '0;
        n_wvalid    = '0;
        n_arvalid   = '0;
        n_bready    = '0;
        n_rready    = '0;
        case (state)
            IDLE : if (cmd_hs) begin                  // -> REQ
                       n_awvalid = cmd_we;
                       n_wvalid  = cmd_we;
                       n_arvalid = !cmd_we;
                   end else
                       n_cmd_ready = '1;              // stay ready until accepted
            REQ  : begin
                       n_awvalid = aw_pend;           // each channel drops at its own handshake
                       n_wvalid  = w_pend;
                       n_arvalid = ar_pend;
                       if (!(aw_pend || w_pend || ar_pend)) begin   // -> RESP
                           n_bready = is_write;
                           n_rready = !is_write;
                       end
                   end
            RESP : begin
                       n_bready    = is_write  && !resp_hs;
                       n_rready    = !is_write && !resp_hs;
                       n_rsp_valid = resp_hs;         // -> DONE
                   end
            DONE : n_cmd_ready = '1;                  // -> IDLE
            default: begin
                n_cmd_ready = 'x;  n_rsp_valid = 'x;
                n_awvalid   = 'x;  n_wvalid    = 'x;  n_arvalid = 'x;
                n_bready    = 'x;  n_rready    = 'x;
            end
        endcase
    end

    // ---- (4) output register -----------------------------------------------
    always_ff @(posedge ACLK)
        if (!ARESETn) begin
            cmd_ready <= '0;  rsp_valid <= '0;
            AWVALID   <= '0;  WVALID    <= '0;  ARVALID <= '0;
            BREADY    <= '0;  RREADY    <= '0;
        end else begin
            cmd_ready <= n_cmd_ready;  rsp_valid <= n_rsp_valid;
            AWVALID   <= n_awvalid;    WVALID    <= n_wvalid;   ARVALID <= n_arvalid;
            BREADY    <= n_bready;     RREADY    <= n_rready;
        end

    // ---- datapath: command latch, response capture ---------------------------
    // The command registers only change on the command handshake, so the AXI
    // payload is stable for as long as any VALID is high.
    always_ff @(posedge ACLK)
        if (!ARESETn) begin
            is_write  <= '0;
            addr_q    <= '0;
            wdata_q   <= '0;
            wstrb_q   <= '0;
            rsp_rdata <= '0;
            rsp_err   <= '0;
        end else begin
            if (state == IDLE && cmd_hs) begin
                is_write <= cmd_we;
                addr_q   <= cmd_addr;
                if (cmd_we) begin
                    wdata_q <= cmd_wdata;
                    wstrb_q <= cmd_wstrb;
                end
            end
            if (state == RESP && resp_hs) begin       // response handshake edge
                if (is_write) rsp_err <= BRESP[1];
                else begin
                    rsp_err   <= RRESP[1];
                    rsp_rdata <= RDATA;
                end
            end
        end

endmodule
