# Out-of-context synthesis of the D-Mem with Vivado (for PF04 sign-off)
#   source /tools/Xilinx/Vivado/2024.2/settings64.sh
#   cd syn ;  vivado -mode batch -source synth_dmem.tcl
#
# PART: ask which board the course uses (Moodle shows Zybo + ZedBoard).
#   Zybo Z7-10 : xc7z010clg400-1     Zybo Z7-20 : xc7z020clg400-1
#   ZedBoard   : xc7z020clg484-1
set part xc7z020clg400-1

read_verilog -sv ../src/rv64i_pack.sv ../src/dmem_pack.sv
read_verilog -sv ../src/dmemStore_e.sv ../src/dmemRam_e.sv
read_verilog -sv ../src/dmemLoad_e.sv ../src/dmem_e.sv

synth_design -top dmem_e -part $part -mode out_of_context

# 100 MHz target just to get a timing number
create_clock -name clk -period 10.000 [get_ports clk_i]

report_utilization    -file dmem_utilization.txt
report_timing_summary -file dmem_timing.txt
puts "Done: see dmem_utilization.txt and dmem_timing.txt"
