# Vivado batch build:  vivado -mode batch -source fpga/build.tcl
# Run from the project folder. Writes build/fpga_top.bit and two reports.
file mkdir build
read_verilog {rtl/sync_2ff.v rtl/point_ctrl.v rtl/route_ctrl.v rtl/interlocking_top.v rtl/vote_2oo3.v rtl/interlocking_2oo3.v fpga/fpga_top.v}
read_xdc fpga/basys3.xdc
synth_design -top fpga_top -part xc7a35tcpg236-1
opt_design
place_design
route_design
report_timing_summary -file build/timing.rpt
report_utilization -hierarchical -file build/utilization.rpt
write_bitstream -force build/fpga_top.bit
