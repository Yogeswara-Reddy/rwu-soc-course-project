#!/bin/bash
# D-Mem simulation with the Vivado simulator (xsim) - same tool as the
# professor's "make doit" flow. In the lab (H214) first run:
#   source /tools/Xilinx/Vivado/2024.2/settings64.sh
# then:  ./run_xsim.sh          (add  -gui  for the waveform window)
set -e
cd "$(dirname "$0")"
xvlog -sv ../src/rv64i_pack.sv ../src/dmem_pack.sv \
          ../src/dmemStore_e.sv ../src/dmemRam_e.sv ../src/dmemLoad_e.sv \
          ../src/dmem_e.sv ../tb/tb_dmem.sv
xelab -debug typical tb_dmem -s tb_dmem_sim
if [ "$1" == "-gui" ]; then
  xsim tb_dmem_sim -gui
else
  xsim tb_dmem_sim -R
fi
