`timescale 1ns/1ps
/* verilator lint_off DECLFILENAME */
/* verilator lint_off WIDTH */          // index arithmetic is written without casts on purpose (Yosys 0.33 has no size casts)
// -----------------------------------------------------------------------------
// axil_xbar.sv : AXI4-Lite crossbar, N_M masters x N_S slaves
//
//   masters (e.g. I-side / D-side master BPIs, QSPI loader)     slaves (slave BPIs)
//        |            |                                           |        |
//   s_* port 0   s_* port 1  ... N_M     [ axil_xbar ]     m_* port 0  m_* port 1 ... N_S
//
// Naming follows AXI: the crossbar has SLAVE ports (prefix s_, they connect to
// your master BPIs) and MASTER ports (prefix m_, they connect to your slave BPIs).
//
// Features
//   * address decode per request: (addr & SLAVE_MASK[i]) == (SLAVE_BASE[i] & SLAVE_MASK[i]).
//     Overlapping windows: the lowest slave index wins.
//   * an address no slave claims is answered by the crossbar with DECERR
//     (internal default slave, the AXI-recommended behaviour). AW and W are
//     consumed, BRESP/RRESP = DECERR, RDATA = 0.
//   * independent write path and read path (AXI has no ordering between them),
//     so a read and a write can be in flight to the same slave at the same time.
//   * per slave, per direction: round-robin arbitration between the masters;
//     the slave stays locked to the winner until its response has been returned.
//   * each master port gets at most ONE write and ONE read in flight: a second
//     AW/AR is held off (AWREADY/ARREADY low) until the first response is back.
//     So every AXI-Lite master works, however many it would like to issue, and
//     responses are trivially in order. (Throughput is not the goal of this block.)
//   * AW and W of one write are forwarded independently (either may come first).
//   * AWPROT/ARPROT are passed through.
//
// Spec compliance (AXI A3.1.1 / A3.2.1): no combinatorial path from an input to
// an output. With REGISTER_PORTS = 1 (default) every channel that enters the
// crossbar passes through an axil_skid buffer (requests AW/W/AR on the s_ side,
// responses B/R on the m_ side), so every output is driven from flip-flops.
// REGISTER_PORTS = 0 removes the skid buffers: 1 clock less latency per hop and
// fewer flip-flops, but then s_ to m_ paths are combinatorial.
//
// Control structure per master port and direction (Cummings-style FSM, state
// register + next-state logic in separate blocks, one-hot "who is connected"
// outputs decoded from the registered state):
//
//      IDLE --(request waiting and slave free / granted)--> XFER
//      XFER --(address (and data) channel(s) accepted)----> RESP
//      RESP --(B / R handshake with the master)-----------> IDLE
//
// Latency (command arriving at the s_ port to appearing at the m_ port): 2
// clocks (skid + the clock the FSM needs to enter XFER); a response needs 1
// clock through the m_ side skid. All of these drop by the skid buffers when
// REGISTER_PORTS = 0.
//
// Port convention: every port is a FLAT vector (portable across Vivado, Verilator,
// Icarus and Yosys). Port i of a multi-port bus occupies bits [i*W +: W], where W
// is the width of one port's signal (1 for VALID/READY, ADDR_W for addresses,
// 3 for PROT, 2 for RESP, DATA_W for data, DATA_W/8 for strobes). Example with
// ADDR_W = 32: master 1's AWADDR is s_AWADDR[63:32]. Slave 0 sits in the LSBs of
// SLAVE_BASE / SLAVE_MASK.
//
// Default map (illustrative; the real map is the top-level team's): three 4 KiB
// windows at 0x4000_0000, 0x4000_1000, 0x4000_2000. Parameters that are
// arrays are sized by N_S / ADDR_W: override them together when you change those.
// Reset: synchronous, active low.
// -----------------------------------------------------------------------------

// =============================================================================
// write path: AW, W, B
// =============================================================================
module axil_xbar_wr #(
    parameter int N_M    = 2,
    parameter int N_S    = 3,
    parameter int ADDR_W = 32,
    parameter int DATA_W = 64,
    parameter logic [N_S*ADDR_W-1:0] SLAVE_BASE = {32'h4000_2000, 32'h4000_1000, 32'h4000_0000},
    parameter logic [N_S*ADDR_W-1:0] SLAVE_MASK = {32'hFFFF_F000, 32'hFFFF_F000, 32'hFFFF_F000},
    parameter bit REGISTER_PORTS = 1'b1
) (
    input  logic                         ACLK,
    input  logic                         ARESETn,

    // ---- slave ports (to the masters)
    input  logic [N_M-1:0]               s_AWVALID,
    output logic [N_M-1:0]               s_AWREADY,
    input  logic [N_M*ADDR_W-1:0]   s_AWADDR,
    input  logic [N_M*3-1:0]          s_AWPROT,
    input  logic [N_M-1:0]               s_WVALID,
    output logic [N_M-1:0]               s_WREADY,
    input  logic [N_M*DATA_W-1:0]   s_WDATA,
    input  logic [N_M*(DATA_W/8)-1:0] s_WSTRB,
    output logic [N_M-1:0]               s_BVALID,
    input  logic [N_M-1:0]               s_BREADY,
    output logic [N_M*2-1:0]          s_BRESP,

    // ---- master ports (to the slaves)
    output logic [N_S-1:0]               m_AWVALID,
    input  logic [N_S-1:0]               m_AWREADY,
    output logic [N_S*ADDR_W-1:0]   m_AWADDR,
    output logic [N_S*3-1:0]          m_AWPROT,
    output logic [N_S-1:0]               m_WVALID,
    input  logic [N_S-1:0]               m_WREADY,
    output logic [N_S*DATA_W-1:0]   m_WDATA,
    output logic [N_S*(DATA_W/8)-1:0] m_WSTRB,
    input  logic [N_S-1:0]               m_BVALID,
    output logic [N_S-1:0]               m_BREADY,
    input  logic [N_S*2-1:0]          m_BRESP
);

    localparam int SW = $clog2(N_S + 1);              // slave index width; value N_S = "no slave"
    localparam int MW = (N_M > 1) ? $clog2(N_M) : 1;
    localparam logic [SW-1:0] ERRSEL = N_S;
    localparam logic [1:0] IDLE = 2'b00, XFER = 2'b01, RESP = 2'b11;
    localparam logic [1:0] DECERR = 2'b11;

    function automatic logic [SW-1:0] decode(input logic [ADDR_W-1:0] a);
        decode = ERRSEL;
        for (int s = N_S - 1; s >= 0; s--)            // downwards, so the lowest index wins
            if ((a & SLAVE_MASK[s*ADDR_W +: ADDR_W]) == (SLAVE_BASE[s*ADDR_W +: ADDR_W] & SLAVE_MASK[s*ADDR_W +: ADDR_W]))
                decode = s;
    endfunction

    // ------------------------------------------------------------------
    // port registers (skid buffers): requests in on the s_ side, responses in on the m_ side
    // ------------------------------------------------------------------
    logic [N_M-1:0]               x_awvalid, x_awready, x_wvalid, x_wready;
    logic [N_M*ADDR_W-1:0]        x_awaddr;
    logic [N_M*3-1:0]             x_awprot;
    logic [N_M*DATA_W-1:0]        x_wdata;
    logic [N_M*(DATA_W/8)-1:0]    x_wstrb;
    logic [N_S-1:0]               y_bvalid, y_bready;
    logic [N_S*2-1:0]             y_bresp;

    for (genvar m = 0; m < N_M; m++) begin : g_s
        axil_skid #(.W(ADDR_W + 3), .REG(REGISTER_PORTS)) u_aw (
            .clk(ACLK), .rstn(ARESETn),
            .in_valid(s_AWVALID[m]),  .in_ready(s_AWREADY[m]),
            .in_data({s_AWPROT[3*m +: 3], s_AWADDR[ADDR_W*m +: ADDR_W]}),
            .out_valid(x_awvalid[m]), .out_ready(x_awready[m]),
            .out_data({x_awprot[3*m +: 3], x_awaddr[ADDR_W*m +: ADDR_W]}));
        axil_skid #(.W(DATA_W + DATA_W/8), .REG(REGISTER_PORTS)) u_w (
            .clk(ACLK), .rstn(ARESETn),
            .in_valid(s_WVALID[m]),   .in_ready(s_WREADY[m]),
            .in_data({s_WSTRB[(DATA_W/8)*m +: DATA_W/8], s_WDATA[DATA_W*m +: DATA_W]}),
            .out_valid(x_wvalid[m]),  .out_ready(x_wready[m]),
            .out_data({x_wstrb[(DATA_W/8)*m +: DATA_W/8], x_wdata[DATA_W*m +: DATA_W]}));
    end
    for (genvar s = 0; s < N_S; s++) begin : g_m
        axil_skid #(.W(2), .REG(REGISTER_PORTS)) u_b (
            .clk(ACLK), .rstn(ARESETn),
            .in_valid(m_BVALID[s]),   .in_ready(m_BREADY[s]),  .in_data(m_BRESP[2*s +: 2]),
            .out_valid(y_bvalid[s]),  .out_ready(y_bready[s]), .out_data(y_bresp[2*s +: 2]));
    end

    // ------------------------------------------------------------------
    // state
    // ------------------------------------------------------------------
    logic [N_M*2-1:0]           st, nx;               // per-master FSM
    logic [N_M*SW-1:0]          sel;                  // route chosen for the write in flight
    logic [N_M-1:0]             aw_done, w_done;      // channel already accepted by the target
    logic [N_S-1:0]             busy;                 // slave locked by a master
    logic [N_S*MW-1:0]          rr;                   // last master granted (round robin)

    // ------------------------------------------------------------------
    // arbitration (combinatorial): who gets which free slave this clock
    // ------------------------------------------------------------------
    logic [N_M*SW-1:0]          dec;
    logic [N_M-1:0]             want, gnt;
    logic [N_S-1:0]             win_v;
    logic [N_S*MW-1:0]          win_m;

    integer mm;                                        // (module scope: Yosys cannot declare inside always_comb)
    always_comb begin
        for (int m = 0; m < N_M; m++) begin
            dec[SW*m +: SW] = decode(x_awaddr[ADDR_W*m +: ADDR_W]);
            want[m]         = (st[2*m +: 2] == IDLE) && x_awvalid[m];
        end
        for (int s = 0; s < N_S; s++) begin
            win_v[s] = 1'b0;
            win_m[MW*s +: MW] = '0;
            for (int k = 1; k <= N_M; k++) begin       // first requester after the last winner
                mm = (rr[MW*s +: MW] + k) % N_M;
                if (!win_v[s] && !busy[s] && want[mm] && dec[SW*mm +: SW] == s) begin
                    win_v[s] = 1'b1;
                    win_m[MW*s +: MW] = mm;
                end
            end
        end
        for (int m = 0; m < N_M; m++) begin
            gnt[m] = want[m] && (dec[SW*m +: SW] == ERRSEL);   // unmapped: internal DECERR responder
            for (int s = 0; s < N_S; s++)
                if (win_v[s] && win_m[MW*s +: MW] == m) gnt[m] = 1'b1;
        end
    end

    // ------------------------------------------------------------------
    // datapath: who is connected to whom (decoded from registered state)
    // ------------------------------------------------------------------
    logic [N_M-1:0]   aw_en, w_en, hs_aw, hs_w, x_bvalid, hs_b;
    logic [N_M*2-1:0] x_bresp;
    logic [N_S-1:0]   rel;                             // slave released this clock

    logic [1:0]    st_m;
    logic [SW-1:0] sel_m;
    logic          err_m;
    always_comb begin
        m_AWVALID = '0;  m_AWADDR = '0;  m_AWPROT = '0;
        m_WVALID  = '0;  m_WDATA  = '0;  m_WSTRB  = '0;
        y_bready  = '0;  rel = '0;
        for (int m = 0; m < N_M; m++) begin
            st_m  = st[2*m +: 2];
            sel_m = sel[SW*m +: SW];
            err_m = (sel_m == ERRSEL);
            aw_en[m]        = (st_m == XFER) && !aw_done[m];
            w_en[m]         = (st_m == XFER) && !w_done[m];
            x_awready[m]    = aw_en[m] && err_m;       // the error responder is always ready
            x_wready[m]     = w_en[m]  && err_m;
            x_bvalid[m]     = 1'b0;
            x_bresp[2*m +: 2] = 2'b00;
            if (st_m == RESP && err_m) begin
                x_bvalid[m]       = 1'b1;
                x_bresp[2*m +: 2] = DECERR;
            end
            for (int s = 0; s < N_S; s++) begin
                if (sel_m == s) begin
                    if (aw_en[m]) begin
                        m_AWVALID[s]                  = x_awvalid[m];
                        m_AWADDR[ADDR_W*s +: ADDR_W]  = x_awaddr[ADDR_W*m +: ADDR_W];
                        m_AWPROT[3*s +: 3]            = x_awprot[3*m +: 3];
                        x_awready[m]                  = m_AWREADY[s];
                    end
                    if (w_en[m]) begin
                        m_WVALID[s]                           = x_wvalid[m];
                        m_WDATA[DATA_W*s +: DATA_W]           = x_wdata[DATA_W*m +: DATA_W];
                        m_WSTRB[(DATA_W/8)*s +: DATA_W/8]     = x_wstrb[(DATA_W/8)*m +: DATA_W/8];
                        x_wready[m]                           = m_WREADY[s];
                    end
                    if (st_m == RESP) begin
                        x_bvalid[m]       = y_bvalid[s];
                        x_bresp[2*m +: 2] = y_bresp[2*s +: 2];
                        y_bready[s]       = s_BREADY[m];
                    end
                end
            end
            hs_aw[m] = x_awvalid[m] && x_awready[m];
            hs_w[m]  = x_wvalid[m]  && x_wready[m];
            hs_b[m]  = x_bvalid[m]  && s_BREADY[m];
            if (st_m == RESP && hs_b[m] && !err_m)
                for (int s = 0; s < N_S; s++)
                    if (sel_m == s) rel[s] = 1'b1;
        end
    end

    assign s_BVALID = x_bvalid;
    assign s_BRESP  = x_bresp;

    // ------------------------------------------------------------------
    // (1) state register   (2) next-state logic   (3) bookkeeping registers
    // ------------------------------------------------------------------
    always_ff @(posedge ACLK) begin
        if (!ARESETn) st <= '0;                        // IDLE = 2'b00 for every master
        else          st <= nx;
    end

    always_comb begin
        for (int m = 0; m < N_M; m++) begin
            nx[2*m +: 2] = 'x;
            case (st[2*m +: 2])
                IDLE:    nx[2*m +: 2] = gnt[m] ? XFER : IDLE;
                XFER:    nx[2*m +: 2] = ((aw_done[m] || hs_aw[m]) && (w_done[m] || hs_w[m])) ? RESP : XFER;
                RESP:    nx[2*m +: 2] = hs_b[m] ? IDLE : RESP;
                default: nx[2*m +: 2] = 'x;
            endcase
        end
    end

    always_ff @(posedge ACLK) begin
        if (!ARESETn) begin
            sel     <= '0;
            aw_done <= '0;
            w_done  <= '0;
            busy    <= '0;
            rr      <= '0;
        end else begin
            for (int m = 0; m < N_M; m++) begin
                if (st[2*m +: 2] == IDLE) begin
                    aw_done[m] <= 1'b0;
                    w_done[m]  <= 1'b0;
                    if (gnt[m]) sel[SW*m +: SW] <= dec[SW*m +: SW];
                end else if (st[2*m +: 2] == XFER) begin
                    if (hs_aw[m]) aw_done[m] <= 1'b1;
                    if (hs_w[m])  w_done[m]  <= 1'b1;
                end
            end
            for (int s = 0; s < N_S; s++) begin
                if (win_v[s]) begin
                    busy[s] <= 1'b1;
                    rr[MW*s +: MW] <= win_m[MW*s +: MW];
                end
                if (rel[s]) busy[s] <= 1'b0;
            end
        end
    end

endmodule


// =============================================================================
// read path: AR, R
// =============================================================================
module axil_xbar_rd #(
    parameter int N_M    = 2,
    parameter int N_S    = 3,
    parameter int ADDR_W = 32,
    parameter int DATA_W = 64,
    parameter logic [N_S*ADDR_W-1:0] SLAVE_BASE = {32'h4000_2000, 32'h4000_1000, 32'h4000_0000},
    parameter logic [N_S*ADDR_W-1:0] SLAVE_MASK = {32'hFFFF_F000, 32'hFFFF_F000, 32'hFFFF_F000},
    parameter bit REGISTER_PORTS = 1'b1
) (
    input  logic                         ACLK,
    input  logic                         ARESETn,

    // ---- slave ports (to the masters)
    input  logic [N_M-1:0]               s_ARVALID,
    output logic [N_M-1:0]               s_ARREADY,
    input  logic [N_M*ADDR_W-1:0]   s_ARADDR,
    input  logic [N_M*3-1:0]          s_ARPROT,
    output logic [N_M-1:0]               s_RVALID,
    input  logic [N_M-1:0]               s_RREADY,
    output logic [N_M*DATA_W-1:0]   s_RDATA,
    output logic [N_M*2-1:0]          s_RRESP,

    // ---- master ports (to the slaves)
    output logic [N_S-1:0]               m_ARVALID,
    input  logic [N_S-1:0]               m_ARREADY,
    output logic [N_S*ADDR_W-1:0]   m_ARADDR,
    output logic [N_S*3-1:0]          m_ARPROT,
    input  logic [N_S-1:0]               m_RVALID,
    output logic [N_S-1:0]               m_RREADY,
    input  logic [N_S*DATA_W-1:0]   m_RDATA,
    input  logic [N_S*2-1:0]          m_RRESP
);

    localparam int SW = $clog2(N_S + 1);
    localparam int MW = (N_M > 1) ? $clog2(N_M) : 1;
    localparam logic [SW-1:0] ERRSEL = N_S;
    localparam logic [1:0] IDLE = 2'b00, XFER = 2'b01, RESP = 2'b11;
    localparam logic [1:0] DECERR = 2'b11;

    function automatic logic [SW-1:0] decode(input logic [ADDR_W-1:0] a);
        decode = ERRSEL;
        for (int s = N_S - 1; s >= 0; s--)
            if ((a & SLAVE_MASK[s*ADDR_W +: ADDR_W]) == (SLAVE_BASE[s*ADDR_W +: ADDR_W] & SLAVE_MASK[s*ADDR_W +: ADDR_W]))
                decode = s;
    endfunction

    // port registers
    logic [N_M-1:0]               x_arvalid, x_arready;
    logic [N_M*ADDR_W-1:0]        x_araddr;
    logic [N_M*3-1:0]             x_arprot;
    logic [N_S-1:0]               y_rvalid, y_rready;
    logic [N_S*DATA_W-1:0]        y_rdata;
    logic [N_S*2-1:0]             y_rresp;

    for (genvar m = 0; m < N_M; m++) begin : g_s
        axil_skid #(.W(ADDR_W + 3), .REG(REGISTER_PORTS)) u_ar (
            .clk(ACLK), .rstn(ARESETn),
            .in_valid(s_ARVALID[m]),  .in_ready(s_ARREADY[m]),
            .in_data({s_ARPROT[3*m +: 3], s_ARADDR[ADDR_W*m +: ADDR_W]}),
            .out_valid(x_arvalid[m]), .out_ready(x_arready[m]),
            .out_data({x_arprot[3*m +: 3], x_araddr[ADDR_W*m +: ADDR_W]}));
    end
    for (genvar s = 0; s < N_S; s++) begin : g_m
        axil_skid #(.W(DATA_W + 2), .REG(REGISTER_PORTS)) u_r (
            .clk(ACLK), .rstn(ARESETn),
            .in_valid(m_RVALID[s]),   .in_ready(m_RREADY[s]),
            .in_data({m_RRESP[2*s +: 2], m_RDATA[DATA_W*s +: DATA_W]}),
            .out_valid(y_rvalid[s]),  .out_ready(y_rready[s]),
            .out_data({y_rresp[2*s +: 2], y_rdata[DATA_W*s +: DATA_W]}));
    end

    // state
    logic [N_M*2-1:0]           st, nx;
    logic [N_M*SW-1:0]          sel;
    logic [N_S-1:0]             busy;
    logic [N_S*MW-1:0]          rr;

    // arbitration
    logic [N_M*SW-1:0]          dec;
    logic [N_M-1:0]             want, gnt;
    logic [N_S-1:0]             win_v;
    logic [N_S*MW-1:0]          win_m;

    integer mm;                                        // (module scope: Yosys cannot declare inside always_comb)
    always_comb begin
        for (int m = 0; m < N_M; m++) begin
            dec[SW*m +: SW] = decode(x_araddr[ADDR_W*m +: ADDR_W]);
            want[m]         = (st[2*m +: 2] == IDLE) && x_arvalid[m];
        end
        for (int s = 0; s < N_S; s++) begin
            win_v[s] = 1'b0;
            win_m[MW*s +: MW] = '0;
            for (int k = 1; k <= N_M; k++) begin
                mm = (rr[MW*s +: MW] + k) % N_M;
                if (!win_v[s] && !busy[s] && want[mm] && dec[SW*mm +: SW] == s) begin
                    win_v[s] = 1'b1;
                    win_m[MW*s +: MW] = mm;
                end
            end
        end
        for (int m = 0; m < N_M; m++) begin
            gnt[m] = want[m] && (dec[SW*m +: SW] == ERRSEL);
            for (int s = 0; s < N_S; s++)
                if (win_v[s] && win_m[MW*s +: MW] == m) gnt[m] = 1'b1;
        end
    end

    // datapath
    logic [N_M-1:0]        ar_en, hs_ar, x_rvalid, hs_r;
    logic [N_M*DATA_W-1:0] x_rdata;
    logic [N_M*2-1:0]      x_rresp;
    logic [N_S-1:0]        rel;

    logic [1:0]    st_m;
    logic [SW-1:0] sel_m;
    logic          err_m;
    always_comb begin
        m_ARVALID = '0;  m_ARADDR = '0;  m_ARPROT = '0;
        y_rready  = '0;  rel = '0;
        for (int m = 0; m < N_M; m++) begin
            st_m  = st[2*m +: 2];
            sel_m = sel[SW*m +: SW];
            err_m = (sel_m == ERRSEL);
            ar_en[m]        = (st_m == XFER);
            x_arready[m]    = ar_en[m] && err_m;
            x_rvalid[m]     = 1'b0;
            x_rdata[DATA_W*m +: DATA_W] = '0;
            x_rresp[2*m +: 2]           = 2'b00;
            if (st_m == RESP && err_m) begin
                x_rvalid[m]       = 1'b1;
                x_rresp[2*m +: 2] = DECERR;
            end
            for (int s = 0; s < N_S; s++) begin
                if (sel_m == s) begin
                    if (ar_en[m]) begin
                        m_ARVALID[s]                 = x_arvalid[m];
                        m_ARADDR[ADDR_W*s +: ADDR_W] = x_araddr[ADDR_W*m +: ADDR_W];
                        m_ARPROT[3*s +: 3]           = x_arprot[3*m +: 3];
                        x_arready[m]                 = m_ARREADY[s];
                    end
                    if (st_m == RESP) begin
                        x_rvalid[m]                 = y_rvalid[s];
                        x_rdata[DATA_W*m +: DATA_W] = y_rdata[DATA_W*s +: DATA_W];
                        x_rresp[2*m +: 2]           = y_rresp[2*s +: 2];
                        y_rready[s]                 = s_RREADY[m];
                    end
                end
            end
            hs_ar[m] = x_arvalid[m] && x_arready[m];
            hs_r[m]  = x_rvalid[m]  && s_RREADY[m];
            if (st_m == RESP && hs_r[m] && !err_m)
                for (int s = 0; s < N_S; s++)
                    if (sel_m == s) rel[s] = 1'b1;
        end
    end

    assign s_RVALID = x_rvalid;
    assign s_RDATA  = x_rdata;
    assign s_RRESP  = x_rresp;

    // (1) state register  (2) next-state logic
    always_ff @(posedge ACLK) begin
        if (!ARESETn) st <= '0;
        else          st <= nx;
    end

    always_comb begin
        for (int m = 0; m < N_M; m++) begin
            nx[2*m +: 2] = 'x;
            case (st[2*m +: 2])
                IDLE:    nx[2*m +: 2] = gnt[m] ? XFER : IDLE;
                XFER:    nx[2*m +: 2] = hs_ar[m] ? RESP : XFER;
                RESP:    nx[2*m +: 2] = hs_r[m] ? IDLE : RESP;
                default: nx[2*m +: 2] = 'x;
            endcase
        end
    end

    always_ff @(posedge ACLK) begin
        if (!ARESETn) begin
            sel  <= '0;
            busy <= '0;
            rr   <= '0;
        end else begin
            for (int m = 0; m < N_M; m++)
                if (st[2*m +: 2] == IDLE && gnt[m]) sel[SW*m +: SW] <= dec[SW*m +: SW];
            for (int s = 0; s < N_S; s++) begin
                if (win_v[s]) begin
                    busy[s] <= 1'b1;
                    rr[MW*s +: MW] <= win_m[MW*s +: MW];
                end
                if (rel[s]) busy[s] <= 1'b0;
            end
        end
    end

endmodule


// =============================================================================
// top: write path + read path
// =============================================================================
module axil_xbar #(
    parameter int N_M    = 2,
    parameter int N_S    = 3,
    parameter int ADDR_W = 32,
    parameter int DATA_W = 64,
    parameter logic [N_S*ADDR_W-1:0] SLAVE_BASE = {32'h4000_2000, 32'h4000_1000, 32'h4000_0000},
    parameter logic [N_S*ADDR_W-1:0] SLAVE_MASK = {32'hFFFF_F000, 32'hFFFF_F000, 32'hFFFF_F000},
    parameter bit REGISTER_PORTS = 1'b1
) (
    input  logic                         ACLK,
    input  logic                         ARESETn,

    // ================= slave ports: connect the master BPIs here =================
    input  logic [N_M-1:0]               s_AWVALID,
    output logic [N_M-1:0]               s_AWREADY,
    input  logic [N_M*ADDR_W-1:0]   s_AWADDR,
    input  logic [N_M*3-1:0]          s_AWPROT,
    input  logic [N_M-1:0]               s_WVALID,
    output logic [N_M-1:0]               s_WREADY,
    input  logic [N_M*DATA_W-1:0]   s_WDATA,
    input  logic [N_M*(DATA_W/8)-1:0] s_WSTRB,
    output logic [N_M-1:0]               s_BVALID,
    input  logic [N_M-1:0]               s_BREADY,
    output logic [N_M*2-1:0]          s_BRESP,
    input  logic [N_M-1:0]               s_ARVALID,
    output logic [N_M-1:0]               s_ARREADY,
    input  logic [N_M*ADDR_W-1:0]   s_ARADDR,
    input  logic [N_M*3-1:0]          s_ARPROT,
    output logic [N_M-1:0]               s_RVALID,
    input  logic [N_M-1:0]               s_RREADY,
    output logic [N_M*DATA_W-1:0]   s_RDATA,
    output logic [N_M*2-1:0]          s_RRESP,

    // ================= master ports: connect the slave BPIs here =================
    output logic [N_S-1:0]               m_AWVALID,
    input  logic [N_S-1:0]               m_AWREADY,
    output logic [N_S*ADDR_W-1:0]   m_AWADDR,
    output logic [N_S*3-1:0]          m_AWPROT,
    output logic [N_S-1:0]               m_WVALID,
    input  logic [N_S-1:0]               m_WREADY,
    output logic [N_S*DATA_W-1:0]   m_WDATA,
    output logic [N_S*(DATA_W/8)-1:0] m_WSTRB,
    input  logic [N_S-1:0]               m_BVALID,
    output logic [N_S-1:0]               m_BREADY,
    input  logic [N_S*2-1:0]          m_BRESP,
    output logic [N_S-1:0]               m_ARVALID,
    input  logic [N_S-1:0]               m_ARREADY,
    output logic [N_S*ADDR_W-1:0]   m_ARADDR,
    output logic [N_S*3-1:0]          m_ARPROT,
    input  logic [N_S-1:0]               m_RVALID,
    output logic [N_S-1:0]               m_RREADY,
    input  logic [N_S*DATA_W-1:0]   m_RDATA,
    input  logic [N_S*2-1:0]          m_RRESP
);

    axil_xbar_wr #(.N_M(N_M), .N_S(N_S), .ADDR_W(ADDR_W), .DATA_W(DATA_W),
                   .SLAVE_BASE(SLAVE_BASE), .SLAVE_MASK(SLAVE_MASK), .REGISTER_PORTS(REGISTER_PORTS)) u_wr (
        .ACLK, .ARESETn,
        .s_AWVALID, .s_AWREADY, .s_AWADDR, .s_AWPROT,
        .s_WVALID,  .s_WREADY,  .s_WDATA,  .s_WSTRB,
        .s_BVALID,  .s_BREADY,  .s_BRESP,
        .m_AWVALID, .m_AWREADY, .m_AWADDR, .m_AWPROT,
        .m_WVALID,  .m_WREADY,  .m_WDATA,  .m_WSTRB,
        .m_BVALID,  .m_BREADY,  .m_BRESP
    );

    axil_xbar_rd #(.N_M(N_M), .N_S(N_S), .ADDR_W(ADDR_W), .DATA_W(DATA_W),
                   .SLAVE_BASE(SLAVE_BASE), .SLAVE_MASK(SLAVE_MASK), .REGISTER_PORTS(REGISTER_PORTS)) u_rd (
        .ACLK, .ARESETn,
        .s_ARVALID, .s_ARREADY, .s_ARADDR, .s_ARPROT,
        .s_RVALID,  .s_RREADY,  .s_RDATA,  .s_RRESP,
        .m_ARVALID, .m_ARREADY, .m_ARADDR, .m_ARPROT,
        .m_RVALID,  .m_RREADY,  .m_RDATA,  .m_RRESP
    );

endmodule
