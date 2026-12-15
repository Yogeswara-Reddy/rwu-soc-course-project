`timescale 1ns/1ps

import rv64i_pack::*;
import dmem_pack::*;

//------------------------------------------------------------------------------
// Module  : dmem_e  (D-Mem top, structural only)
// Project : RWU-RV64I, SoC WS 2026/27
// Author  : Pankaj Ukirde
// Purpose : Data memory of the RV64I. Connected in the top level (memory
//           part) behind the Wishbone slave BPI.
//           Synchronous write AND synchronous read: load data is valid
//           ONE CLOCK after the address (read latency = 1 cycle).
//           Compared with the starter top level, rst_i is new (reset of the
//           load-path control registers): connect .rst_i(rst_i).
//
//   addr_i --+--> dmemStore_e --(byteEn, data)--> dmemRam_e --+
//            |                                                 |
//            +--> dmemLoad_e <---------(64-bit row)------------+
//                       |
//                       +--> data_o
//------------------------------------------------------------------------------
module dmem_e (input  logic                       clk_i,
                input  logic                       rst_i,    // async, high
                input  logic [dmem_addr_width-1:0] addr_i,   // byte address
                input  logic                       wrEn_i,   // from BPI
                input  logic                       rdEn_i,   // from master
                input  logic [opcode_width-1:0]    opcode_i, // instr[6:0]
                input  logic [func3_width-1:0]     func3_i,  // instr[14:12]
                input  logic [reg_width-1:0]       data_i,   // store data
                output logic [reg_width-1:0]       data_o    // load data
               );

  logic [nr_bytes-1:0]  byteEn_s;  // byte enables front -> core
  logic [reg_width-1:0] dataWr_s;  // aligned store data front -> core
  logic [reg_width-1:0] dataRd_s;  // row read core -> back
  logic                 misal_s;   // misaligned store (not executed)

  // store path: arrange sb, sh, sw, sd
  dmemStore_e dMemStore (.addr_i(addr_i),
                           .wrEn_i(wrEn_i),
                           .opcode_i(opcode_i),
                           .func3_i(func3_i),
                           .dataFromRegFile_i(data_i),
                           .byteEn_o(byteEn_s),
                           .dataToMem_o(dataWr_s),
                           .misal_o(misal_s)
                          );

  // memory array
  dmemRam_e dMemCore (.clk_i(clk_i),
                         .addr_i(addr_i[dmem_addr_width-1:offs_width]),
                         .rdEn_i(rdEn_i),
                         .data_i(dataWr_s),
                         .byteEn_i(byteEn_s),
                         .data_o(dataRd_s)
                        );

  // load path: arrange lb, lh, lw, ld, lbu, lhu, lwu
  dmemLoad_e dMemLoad (.clk_i(clk_i),
                         .rst_i(rst_i),
                         .addr_i(addr_i),
                         .rdEn_i(rdEn_i),
                         .opcode_i(opcode_i),
                         .func3_i(func3_i),
                         .dataRd_i(dataRd_s),
                         .data_o(data_o)
                        );

endmodule : dmem_e
