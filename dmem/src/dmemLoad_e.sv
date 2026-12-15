`timescale 1ns/1ps

import rv64i_pack::*;
import dmem_pack::*;

//------------------------------------------------------------------------------
// Module  : dmemLoad_e  (load path)
// Purpose : Takes the 64-bit row read from the RAM and returns what the
//           load instruction wants:
//             lb / lh / lw  : selected part, sign-extended to 64 bit
//             lbu/ lhu/ lwu : selected part, zero-extended to 64 bit
//             ld            : the complete double word
//           If no load is active, the raw row is passed through.
//
//           Because the RAM reads synchronously, the row arrives one clock
//           after the address. The byte offset, func3 and the load flag are
//           therefore stored in registers at the same clock edge as the RAM
//           read, so that they belong to the row at dataRd_i.
//------------------------------------------------------------------------------
module dmemLoad_e (input  logic                       clk_i,
                     input  logic                       rst_i,
                     input  logic [dmem_addr_width-1:0] addr_i,
                     input  logic                       rdEn_i,
                     input  logic [opcode_width-1:0]    opcode_i,
                     input  logic [func3_width-1:0]     func3_i,
                     input  logic [reg_width-1:0]       dataRd_i,
                     output logic [reg_width-1:0]       data_o
                    );

  logic [offs_width-1:0]  offs_s;   // byte offset, registered
  logic [func3_width-1:0] func3_s;  // func3, registered
  logic                   load_s;   // load active, registered
  logic [reg_width-1:0]   shift_s;  // addressed byte moved to bit 0
  logic [byte_width-1:0]  b_s;      // addressed byte
  logic [half_width-1:0]  h_s;      // addressed half word
  logic [word_width-1:0]  w_s;      // addressed word
  logic                   bSgn_s;   // sign bit of the byte
  logic                   hSgn_s;   // sign bit of the half word
  logic                   wSgn_s;   // sign bit of the word

  //--------------------------------------------
  // control registers: aligned with the RAM read
  // (asynchronous reset, as required by the design guide)
  //--------------------------------------------
  always_ff @(posedge clk_i, posedge rst_i)
  begin
    if (rst_i)
    begin
      offs_s  <= '0;
      func3_s <= '0;
      load_s  <= 1'b0;
    end
    else if (rdEn_i)
    begin
      offs_s  <= addr_i[offs_width-1:0];
      func3_s <= func3_i;
      load_s  <= (opcode_i == opc_load_c);
    end
  end

  //--------------------------------------------
  // select and extend (combinational)
  //--------------------------------------------
  assign shift_s = dataRd_i >> (offs_s * byte_width);
  assign b_s     = shift_s[byte_width-1:0];
  assign h_s     = shift_s[half_width-1:0];
  assign w_s     = shift_s[word_width-1:0];
  assign bSgn_s  = b_s[byte_width-1];
  assign hSgn_s  = h_s[half_width-1];
  assign wSgn_s  = w_s[word_width-1];

  always_comb
  begin
    if (load_s)
      case (func3_s)
        f3_b_c  : data_o = {{(reg_width-byte_width){bSgn_s}}, b_s};
        f3_h_c  : data_o = {{(reg_width-half_width){hSgn_s}}, h_s};
        f3_w_c  : data_o = {{(reg_width-word_width){wSgn_s}}, w_s};
        f3_bu_c : data_o = {{(reg_width-byte_width){1'b0}}, b_s};
        f3_hu_c : data_o = {{(reg_width-half_width){1'b0}}, h_s};
        f3_wu_c : data_o = {{(reg_width-word_width){1'b0}}, w_s};
        default : data_o = dataRd_i;                     // ld
      endcase
    else
      data_o = dataRd_i;
  end

endmodule : dmemLoad_e
