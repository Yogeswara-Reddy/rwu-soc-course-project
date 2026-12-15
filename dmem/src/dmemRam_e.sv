`timescale 1ns/1ps

import rv64i_pack::*;
import dmem_pack::*;

//------------------------------------------------------------------------------
// Module  : dmemRam_e  (the RAM)
// Purpose : dmemdepth rows of reg_width bit (default 1024 x 64 bit = 8 KiB).
//           SYNCHRONOUS WRITE and SYNCHRONOUS READ (block RAM style):
//           - write: at the rising edge, byte-wise with byteEn_i
//           - read : at the rising edge, if rdEn_i = 1; the row appears at
//                    data_o ONE CLOCK AFTER the address (read latency 1)
//           - read and write of the same row in one cycle: data_o returns
//             the OLD content (read-first)
//           Vivado maps this description to block RAM (UG901). The RAM and
//           its output register have no reset (like an SRAM).
//------------------------------------------------------------------------------
module dmemRam_e (input  logic                                clk_i,
                     input  logic [dmem_addr_width-1:offs_width] addr_i,
                     input  logic                                rdEn_i,
                     input  logic [reg_width-1:0]                data_i,
                     input  logic [nr_bytes-1:0]                 byteEn_i,
                     output logic [reg_width-1:0]                data_o
                    );

  (* ram_style = "block" *)
  logic [reg_width-1:0] ram_s [dmemdepth-1:0];  // the memory array

  //--------------------------------------------
  // synchronous write: one enable per byte lane
  //--------------------------------------------
  genvar i;
  generate
    for (i = 0; i < nr_bytes; i++) begin : g_byte_wr
      always_ff @(posedge clk_i)
      begin
        if (byteEn_i[i])
          ram_s[addr_i][i*byte_width +: byte_width]
            <= data_i[i*byte_width +: byte_width];
      end
    end
  endgenerate

  //--------------------------------------------
  // synchronous read (read-first)
  //--------------------------------------------
  always_ff @(posedge clk_i)
  begin
    if (rdEn_i)
      data_o <= ram_s[addr_i];
  end

endmodule : dmemRam_e
