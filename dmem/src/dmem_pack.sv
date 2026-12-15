`timescale 1ns/1ps

//------------------------------------------------------------------------------
// Package : dmem_pack
// Block   : D-Mem (data memory) of the RWU-RV64I
// Purpose : All constants used by the D-Mem. The design guide does not allow
//           numbers (except 0) inside the code, so they are collected here.
//           Basic widths (reg_width, dmem_addr_width, dmemdepth, ...) come
//           from the common project package rv64i_pack.
//------------------------------------------------------------------------------
package dmem_pack;
  import rv64i_pack::*;

  // byte organisation of one memory row (one double word)
  localparam int byte_width = 8;                       // bits per byte
  localparam int half_width = 16;                      // bits per half word
  localparam int word_width = 32;                      // bits per word
  localparam int nr_bytes   = reg_width / byte_width;  // bytes per row = 8
  localparam int offs_width = $clog2(nr_bytes);        // byte offset = 3 bit

  // RV64I opcodes handled by the D-Mem
  localparam logic [opcode_width-1:0] opc_load_c  = 7'b0000011;
  localparam logic [opcode_width-1:0] opc_store_c = 7'b0100011;

  // RV64I func3 codes of loads and stores
  localparam logic [func3_width-1:0] f3_b_c  = 3'b000; // lb  / sb
  localparam logic [func3_width-1:0] f3_h_c  = 3'b001; // lh  / sh
  localparam logic [func3_width-1:0] f3_w_c  = 3'b010; // lw  / sw
  localparam logic [func3_width-1:0] f3_d_c  = 3'b011; // ld  / sd
  localparam logic [func3_width-1:0] f3_bu_c = 3'b100; // lbu
  localparam logic [func3_width-1:0] f3_hu_c = 3'b101; // lhu
  localparam logic [func3_width-1:0] f3_wu_c = 3'b110; // lwu

  // byte-enable masks for an access at byte offset 0
  localparam logic [nr_bytes-1:0] mask_b_c = 8'b0000_0001;
  localparam logic [nr_bytes-1:0] mask_h_c = 8'b0000_0011;
  localparam logic [nr_bytes-1:0] mask_w_c = 8'b0000_1111;
  localparam logic [nr_bytes-1:0] mask_d_c = 8'b1111_1111;

  // alignment check: (offset AND algn) must be 0
  localparam logic [offs_width-1:0] algn_b_c = 3'b000;
  localparam logic [offs_width-1:0] algn_h_c = 3'b001;
  localparam logic [offs_width-1:0] algn_w_c = 3'b011;
  localparam logic [offs_width-1:0] algn_d_c = 3'b111;

endpackage : dmem_pack
