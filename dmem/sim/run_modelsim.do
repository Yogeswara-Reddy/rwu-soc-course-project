# D-Mem simulation with ModelSim/Questa (lab H214)
#   cd sim ;  vsim -do run_modelsim.do
vlib work
vlog -sv ../src/rv64i_pack.sv ../src/dmem_pack.sv
vlog -sv ../src/dmemStore_e.sv ../src/dmemRam_e.sv ../src/dmemLoad_e.sv
vlog -sv ../src/dmem_e.sv ../tb/tb_dmem.sv
vsim -voptargs=+acc work.tb_dmem
add wave -divider "D-Mem ports"
add wave -radix hex /tb_dmem/DUT/clk_i /tb_dmem/DUT/addr_i
add wave -radix bin /tb_dmem/DUT/wrEn_i /tb_dmem/DUT/rdEn_i
add wave -radix bin /tb_dmem/DUT/opcode_i /tb_dmem/DUT/func3_i
add wave -radix hex /tb_dmem/DUT/data_i /tb_dmem/DUT/data_o
add wave -divider "internal"
add wave -radix bin /tb_dmem/DUT/byteEn_s /tb_dmem/DUT/misal_s
add wave -radix hex /tb_dmem/DUT/dataWr_s /tb_dmem/DUT/dataRd_s
run -all
wave zoom full
