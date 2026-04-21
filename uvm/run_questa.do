# Run from uvm/ with Questa/ModelSim. Set UVM_HOME if needed.
#
#   vsim -do run_questa.do
#
if {![info exists ::env(UVM_HOME)]} {
  puts "Set UVM_HOME to your UVM installation (e.g. .../verilog_src/uvm-1.2)"
  exit -code 1
}

vlib work
vmap work work

vlog -sv +incdir+$env(UVM_HOME)/src $env(UVM_HOME)/src/uvm_pkg.sv -f compile_uvm.f

vsim -c -sv_lib uvm_dpi work.tb_top_uvm +UVM_TESTNAME=accel_smoke_test \
  +UVM_VERBOSITY=UVM_LOW -do "run -all; quit -f"
