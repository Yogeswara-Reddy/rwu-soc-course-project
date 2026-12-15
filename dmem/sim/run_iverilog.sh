#!/bin/bash
# D-Mem simulation with Icarus Verilog (free, for home)
#   sudo apt install iverilog gtkwave
#   ./run_iverilog.sh        -> must print "ALL TESTS PASSED"
#   gtkwave tb_dmem.vcd      -> waveforms
set -e
cd "$(dirname "$0")"
iverilog -g2012 -o tb_dmem.out \
  ../src/rv64i_pack.sv ../src/dmem_pack.sv \
  ../src/dmemStore_e.sv ../src/dmemRam_e.sv ../src/dmemLoad_e.sv \
  ../src/dmem_e.sv ../tb/tb_dmem.sv
vvp -n tb_dmem.out
