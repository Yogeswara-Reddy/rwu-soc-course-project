`timescale 1ns/1ps

import rv64i_pack::*;
import dmem_pack::*;

//------------------------------------------------------------------------------
// Testbench : tb_dmem   (self-checking)
// DUT       : dmem_e
// Method    : every access is also applied to a byte-array reference model
//             (ref_s). Each load is compared with the model.
// Tests     : T1 fill the whole memory with sd            (all rows)
//             T2 ld of all rows                           (read back)
//             T3 sb/lb/lbu at all 8 byte offsets          (+ sign ext.)
//             T4 sh/lh/lhu at all 4 half-word offsets
//             T5 sw/lw/lwu at both word offsets
//             T6 store does not change neighbour bytes
//             T7 misaligned stores are ignored
//             T8 wrEn_i = 0 / opcode not store -> no write
//             T9 5000 random aligned loads and stores
//             T10 read and write of the same row in one cycle: read-first
//             T11 latency: new address before the clock edge must NOT change
//                 data_o; with rdEn_i = 0 data_o must hold
// Timing    : synchronous read -> every load result is checked ONE clock
//             after the address was applied. Loads are issued back-to-back
//             (one per clock), so the pipelined read is tested as well.
//------------------------------------------------------------------------------
module tb_dmem;

  localparam int clk_half_c = 5;                    // 100 MHz
  localparam int mem_bytes_c = dmemdepth * nr_bytes; // 8192 bytes
  localparam int nr_random_c = 5000;

  logic                       clk_s = 1'b0;
  logic                       rst_s;
  logic [dmem_addr_width-1:0] addr_s;
  logic                       wrEn_s, rdEn_s;
  logic [opcode_width-1:0]    opcode_s;
  logic [func3_width-1:0]     func3_s;
  logic [reg_width-1:0]       dataIn_s, dataOut_s;

  logic [byte_width-1:0] ref_s [mem_bytes_c];       // reference model
  int errors_s = 0;
  int checks_s = 0;

  always #clk_half_c clk_s = ~clk_s;

  dmem_e DUT (.clk_i(clk_s), .rst_i(rst_s), .addr_i(addr_s), .wrEn_i(wrEn_s),
               .rdEn_i(rdEn_s), .opcode_i(opcode_s), .func3_i(func3_s),
               .data_i(dataIn_s), .data_o(dataOut_s));

  //--------------------------------------------
  // helpers
  //--------------------------------------------
  function automatic int size_of(input logic [func3_width-1:0] f3);
    case (f3[1:0])
      2'b00 : return 1;
      2'b01 : return 2;
      2'b10 : return 4;
      default : return 8;
    endcase
  endfunction

  // expected load result from the reference model
  function automatic logic [reg_width-1:0] model_load(
      input int a, input logic [func3_width-1:0] f3);
    logic [reg_width-1:0] v;
    int n;
    n = size_of(f3);
    v = '0;
    for (int k = 0; k < n; k++) v[k*byte_width +: byte_width] = ref_s[a+k];
    if (!f3[2] && n < nr_bytes && v[n*byte_width-1])   // signed load
      for (int k = n*byte_width; k < reg_width; k++) v[k] = 1'b1;
    return v;
  endfunction

  task automatic do_store(input int a, input logic [func3_width-1:0] f3,
                          input logic [reg_width-1:0] d);
    int n;
    n = size_of(f3);
    @(negedge clk_s);
    addr_s = a; func3_s = f3; dataIn_s = d;
    opcode_s = opc_store_c; wrEn_s = 1'b1; rdEn_s = 1'b0;
    @(posedge clk_s);                                   // write edge
    #1 wrEn_s = 1'b0;
    if (a % n == 0)                                    // aligned -> model
      for (int k = 0; k < n; k++)
        ref_s[a+k] = d[k*byte_width +: byte_width];
  endtask

  task automatic do_load(input int a, input logic [func3_width-1:0] f3,
                         input string what);
    logic [reg_width-1:0] exp_v;
    @(negedge clk_s);
    addr_s = a; func3_s = f3; opcode_s = opc_load_c;
    wrEn_s = 1'b0; rdEn_s = 1'b1;
    exp_v = model_load(a, f3);                          // expected now
    @(posedge clk_s);                                   // read edge
    #1;                                                 // 1 clock latency
    checks_s++;
    if (dataOut_s !== exp_v) begin
      errors_s++;
      if (errors_s < 20)
        $display("  FAIL %-12s addr=%4h f3=%b got=%h exp=%h",
                 what, a, f3, dataOut_s, exp_v);
    end
  endtask

  task automatic report(input string name, input int err_before);
    if (errors_s == err_before) $display("  ok   %s", name);
    else $display("  FAIL %s (%0d errors)", name, errors_s - err_before);
  endtask

  //--------------------------------------------
  // test sequence
  //--------------------------------------------
  initial
  begin
    int e;
    logic [reg_width-1:0] r;
    logic [func3_width-1:0] f3;
    int a, n;

    rst_s = 1'b1;                                       // async reset
    #(3*clk_half_c) rst_s = 1'b0;
    $dumpfile("tb_dmem.vcd");
    $dumpvars(0, tb_dmem);
    {wrEn_s, rdEn_s} = '0; addr_s = '0; opcode_s = '0;
    func3_s = '0; dataIn_s = '0;

    $display("\n=== D-Mem testbench ===");

    e = errors_s;                                       // T1 + T2
    for (int i = 0; i < dmemdepth; i++)
      do_store(i*nr_bytes, f3_d_c, {$urandom, $urandom});
    for (int i = 0; i < dmemdepth; i++)
      do_load(i*nr_bytes, f3_d_c, "ld");
    report("T1/T2 sd + ld of all 1024 rows", e);

    e = errors_s;                                       // T3
    for (int o = 0; o < nr_bytes; o++) begin
      do_store(64 + o, f3_b_c, 64'h0000_0000_0000_0080 + o);  // negative
      do_load (64 + o, f3_b_c,  "lb");
      do_load (64 + o, f3_bu_c, "lbu");
    end
    report("T3 sb / lb / lbu at all 8 offsets", e);

    e = errors_s;                                       // T4
    for (int o = 0; o < nr_bytes; o += 2) begin
      do_store(128 + o, f3_h_c, 64'h0000_0000_0000_8001 + o);
      do_load (128 + o, f3_h_c,  "lh");
      do_load (128 + o, f3_hu_c, "lhu");
    end
    report("T4 sh / lh / lhu at all 4 offsets", e);

    e = errors_s;                                       // T5
    for (int o = 0; o < nr_bytes; o += 4) begin
      do_store(192 + o, f3_w_c, 64'h0000_0000_8765_4321 + o);
      do_load (192 + o, f3_w_c,  "lw");
      do_load (192 + o, f3_wu_c, "lwu");
    end
    report("T5 sw / lw / lwu at both offsets", e);

    e = errors_s;                                       // T6
    do_store(256, f3_d_c, 64'h1111_2222_3333_4444);
    do_store(259, f3_b_c, 64'h0000_0000_0000_00AA);
    do_load (256, f3_d_c, "neighbour");
    report("T6 sb keeps the other 7 bytes", e);

    e = errors_s;                                       // T7
    do_store(320, f3_d_c, 64'hCAFE_BABE_DEAD_BEEF);
    do_store(321, f3_h_c, 64'hFFFF);                   // misaligned sh
    do_store(322, f3_w_c, 64'hFFFF_FFFF);              // misaligned sw
    do_store(324, f3_d_c, '1);                         // misaligned sd
    do_load (320, f3_d_c, "misaligned");
    report("T7 misaligned stores are ignored", e);

    e = errors_s;                                       // T8
    @(negedge clk_s);
    addr_s = 384; func3_s = f3_d_c; dataIn_s = '1;
    opcode_s = opc_store_c; wrEn_s = 1'b0; rdEn_s = 1'b0; // no write en.
    @(negedge clk_s);
    opcode_s = opc_load_c; wrEn_s = 1'b1;              // not a store
    @(negedge clk_s);
    wrEn_s = 1'b0;
    do_load(384, f3_d_c, "no-write");
    report("T8 no write without wrEn / store opcode", e);

    e = errors_s;                                       // T9
    for (int i = 0; i < nr_random_c; i++) begin
      f3 = $urandom_range(0, 6);
      n  = size_of(f3);
      a  = ($urandom_range(0, mem_bytes_c - 1) / n) * n;   // aligned
      if (f3 <= f3_d_c && $urandom_range(0, 1))
        do_store(a, f3, {$urandom, $urandom});
      else
        do_load(a, f3, "random");
    end
    report($sformatf("T9 %0d random loads/stores", nr_random_c), e);

    e = errors_s;                                       // T10
    do_store(448, f3_d_c, 64'h0123_4567_89AB_CDEF);    // old value
    @(negedge clk_s);
    addr_s = 448; func3_s = f3_d_c; dataIn_s = 64'hFFFF_0000_FFFF_0000;
    opcode_s = opc_store_c; wrEn_s = 1'b1; rdEn_s = 1'b1; // write + read
    @(posedge clk_s); #1;
    wrEn_s = 1'b0; rdEn_s = 1'b0;
    checks_s++;
    if (dataOut_s !== 64'h0123_4567_89AB_CDEF) begin   // old value
      errors_s++;
      $display("  FAIL read-first: got=%h", dataOut_s);
    end
    for (int k = 0; k < nr_bytes; k++)                  // model: new value
      ref_s[448+k] = dataIn_s[k*byte_width +: byte_width];
    do_load(448, f3_d_c, "after write");
    report("T10 read during write returns old data", e);

    e = errors_s;                                       // T11
    do_store(512, f3_d_c, 64'h1111_1111_1111_81F0);    // row A
    do_store(520, f3_d_c, 64'h2222_2222_2222_7FE0);    // row B
    do_load (513, f3_b_c, "latency A");                 // lb  -> 0x..FF81
    r = dataOut_s;
    @(negedge clk_s);
    addr_s = 522; func3_s = f3_bu_c; opcode_s = opc_load_c; rdEn_s = 1'b1;
    #1;                                                 // before the edge
    checks_s++;
    if (dataOut_s !== r) begin
      errors_s++; $display("  FAIL latency: data_o changed before edge");
    end
    @(posedge clk_s); #1;                               // after the edge
    checks_s++;
    if (dataOut_s !== model_load(522, f3_bu_c)) begin
      errors_s++; $display("  FAIL latency: wrong data after edge");
    end
    r = dataOut_s;
    @(negedge clk_s);
    rdEn_s = 1'b0; addr_s = 512; func3_s = f3_d_c;      // no read
    @(posedge clk_s); #1;
    checks_s++;
    if (dataOut_s !== r) begin
      errors_s++; $display("  FAIL hold: data_o changed with rdEn_i = 0");
    end
    report("T11 read latency = 1 clock, hold with rdEn = 0", e);

    $display("--------------------------------------------");
    if (errors_s == 0)
      $display("  ALL TESTS PASSED  (%0d load checks)", checks_s);
    else
      $display("  %0d ERRORS in %0d load checks", errors_s, checks_s);
    $display("--------------------------------------------\n");
    $finish;
  end

endmodule : tb_dmem
