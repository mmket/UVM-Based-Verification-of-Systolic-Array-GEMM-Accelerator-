//=========================================================================
// UVM top for accelerator (MATRIX_SIZE=16, TILE_SIZE=16 => single-tile fast run)
//=========================================================================
`timescale 1ns / 1ps

module tb_top_uvm;
  import uvm_pkg::*;
  import accelerator_uvm_pkg::*;

  localparam int unsigned P_MS = 16;
  localparam int unsigned P_TILE = 16;

  logic clk;
  logic rst_n;

  initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;
  end

  accel_uvm_if #(
      .P_MATRIX_SIZE(P_MS),
      .P_TILE_SIZE(P_TILE)
  ) dut_if (.clk(clk));

  assign dut_if.rst_n = rst_n;

  accelerator #(
      .MATRIX_SIZE(P_MS),
      .TILE_SIZE(P_TILE),
      .MAIN_MEM_ADDR_WIDTH(32),
      .MAIN_MEM_DATA_WIDTH_BITS(64),
      .SRAM_C_WRITE_WIDTH(256)
  ) dut (
      .clk(clk),
      .rst_n(rst_n),
      .comp_enb(dut_if.comp_enb),
      .busyb(dut_if.busyb),
      .done(dut_if.done),
      .imem_addr(dut_if.imem_addr),
      .imem_read_enb(dut_if.imem_read_enb),
      .imem_data_in(dut_if.imem_data_in),
      .imem_req_ready(dut_if.imem_req_ready),
      .imem_resp_valid(dut_if.imem_resp_valid),
      .omem_addr(dut_if.omem_addr),
      .omem_wdata(dut_if.omem_wdata),
      .omem_write_enb(dut_if.omem_write_enb),
      .omem_req_ready(dut_if.omem_req_ready)
  );

  initial begin
    rst_n = 1'b0;
    dut_if.comp_enb = 1'b0;
    repeat (8) @(posedge clk);
    rst_n = 1'b1;
  end

  initial begin
    uvm_config_db#(accel_vif_t)::set(null, "uvm_test_top", "vif", dut_if);
    run_test();
  end

endmodule
