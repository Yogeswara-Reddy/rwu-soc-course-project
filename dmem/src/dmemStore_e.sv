`timescale 1ns/1ps

import rv64i_pack::*;
import dmem_pack::*;

//------------------------------------------------------------------------------
// Module  : dmemStore_e  (store path, combinational)
// Purpose : Prepares a store (sb, sh, sw, sd) for the memory core:
//           - shifts the register data to the addressed byte lane
//           - generates one byte enable per byte lane
//           A misaligned store (e.g. sw at offset 2) is NOT executed
//           (all byte enables = 0) and is flagged with misal_o.
//------------------------------------------------------------------------------
module dmemStore_e (input  logic [dmem_addr_width-1:0] addr_i,
                      input  logic                       wrEn_i,
                      input  logic [opcode_width-1:0]    opcode_i,
                      input  logic [func3_width-1:0]     func3_i,
                      input  logic [reg_width-1:0]       dataFromRegFile_i,
                      output logic [nr_bytes-1:0]        byteEn_o,
                      output logic [reg_width-1:0]       dataToMem_o,
                      output logic                       misal_o
                     );

  logic [offs_width-1:0] offs_s;   // byte offset inside the double word
  logic [nr_bytes-1:0]   mask_s;   // byte enables for offset 0
  logic [offs_width-1:0] algn_s;   // alignment mask of the access size
  logic                  store_s;  // a store is requested
  logic                  misal_s;  // access is misaligned

  assign offs_s  = addr_i[offs_width-1:0];
  assign store_s = wrEn_i & (opcode_i == opc_store_c);

  // size of the access: byte, half, word, double
  always_comb
  begin
    case (func3_i)
      f3_b_c  : begin mask_s = mask_b_c; algn_s = algn_b_c; end
      f3_h_c  : begin mask_s = mask_h_c; algn_s = algn_h_c; end
      f3_w_c  : begin mask_s = mask_w_c; algn_s = algn_w_c; end
      default : begin mask_s = mask_d_c; algn_s = algn_d_c; end
    endcase
  end

  assign misal_s = ((offs_s & algn_s) != '0);
  assign misal_o = store_s & misal_s;

  // move the data to its byte lane: offset * 8 bit
  assign dataToMem_o = dataFromRegFile_i << (offs_s * byte_width);

  // byte enables: only for an aligned store
  assign byteEn_o = (store_s & ~misal_s) ? (mask_s << offs_s) : '0;

endmodule : dmemStore_e
