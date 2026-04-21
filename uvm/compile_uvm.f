// Compile from: project_b/sa-gemm-accelerator/uvm
// Requires UVM (Questa/ModelSim: built-in; VCS: -ntb_opts uvm-1.2)
// Adjust +incdir+ and UVM path for your simulator.
//
// Example Questa (from this directory):
//   vlog -sv +incdir+$UVM_HOME/src $UVM_HOME/src/uvm_pkg.sv -f compile_uvm.f
//   vsim -c -sv_lib uvm_dpi work.tb_top_uvm +UVM_TESTNAME=accel_smoke_test -do "run -all; quit"
//

+incdir+../hdl

../hdl/pe.v
../hdl/sram_banked.v
../hdl/data_formatter.v
../hdl/sa_enhanced.v
../hdl/sram_c.v
../hdl/loader.v
../hdl/writer.v
../hdl/accelerator.v

accel_uvm_if.sv
accelerator_uvm_pkg.sv
tb_top_uvm.sv
