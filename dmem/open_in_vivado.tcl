#------------------------------------------------------------------------------
# open_in_vivado.tcl  --  creates the Vivado project of the D-Mem and starts
#                         the simulation.
# Use in Vivado:  Tools -> Run Tcl Script... -> select this file
# (run it only once; afterwards open vivado/dmem_vivado.xpr)
#------------------------------------------------------------------------------
set root     [file dirname [file normalize [info script]]]
set proj_dir $root/vivado
set zynq     xc7z020clg400-1

# Zynq-7000 if installed, otherwise Vivado's default part (ok for simulation)
if {[llength [get_parts -quiet $zynq]] > 0} {
  create_project dmem_vivado $proj_dir -part $zynq -force
} else {
  create_project dmem_vivado $proj_dir -force
  puts "NOTE: Zynq-7000 not installed yet -> default part used"
}

# design files and testbench
add_files -norecurse [glob $root/src/*.sv]
set_property top dmem_e [get_filesets sources_1]
add_files -fileset sim_1 -norecurse $root/tb/tb_dmem.sv
set_property top tb_dmem [get_filesets sim_1]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

# simulation: show all D-Mem signals and run to the end
launch_simulation
add_wave /tb_dmem/DUT/*
restart
run all
