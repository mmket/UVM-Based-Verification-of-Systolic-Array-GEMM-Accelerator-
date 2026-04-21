//=========================================================================
// Virtual-interface wrapper + main-memory BFM for accelerator UVM TB.
// Read latency and write behavior match tb/tb_accelerator.v.
//=========================================================================
`ifndef ACCEL_UVM_IF_SV
`define ACCEL_UVM_IF_SV

`timescale 1ns / 1ps

interface accel_uvm_if #(
    parameter int unsigned P_MATRIX_SIZE              = 16,
    parameter int unsigned P_TILE_SIZE              = 16,
    parameter int unsigned P_MAIN_MEM_ADDR_WIDTH    = 32,
    parameter int unsigned P_MAIN_MEM_DATA_WIDTH_BITS = 64,
    parameter logic [31:0] P_BASE_ADDR_A            = 32'h10000000,
    parameter logic [31:0] P_BASE_ADDR_B            = 32'h20000000,
    parameter logic [31:0] P_BASE_ADDR_C            = 32'h30000000
) (
    input logic clk
);
  localparam int unsigned BYTES_PER_WORD = P_MAIN_MEM_DATA_WIDTH_BITS / 8;
  localparam int unsigned A_B_MATRIX_SIZE_BYTES = P_MATRIX_SIZE * P_MATRIX_SIZE;
  localparam int unsigned C_MATRIX_SIZE_BYTES   = P_MATRIX_SIZE * P_MATRIX_SIZE * 4;
  localparam int unsigned A_B_MATRIX_SIZE_WORDS = A_B_MATRIX_SIZE_BYTES / BYTES_PER_WORD;
  localparam int unsigned C_MATRIX_SIZE_WORDS   = C_MATRIX_SIZE_BYTES / BYTES_PER_WORD;
  localparam int unsigned MEM_A_START_IDX       = 0;
  localparam int unsigned MEM_B_START_IDX       = A_B_MATRIX_SIZE_WORDS;
  localparam int unsigned MEM_C_START_IDX       = A_B_MATRIX_SIZE_WORDS * 2;
  localparam int unsigned MEM_TOTAL_WORDS       = MEM_C_START_IDX + C_MATRIX_SIZE_WORDS;

  // DUT-facing
  logic rst_n;
  logic comp_enb;
  logic busyb;
  logic done;

  logic [P_MAIN_MEM_ADDR_WIDTH-1:0] imem_addr;
  logic imem_read_enb;
  logic [P_MAIN_MEM_DATA_WIDTH_BITS-1:0] imem_data_in;
  logic imem_req_ready;
  logic imem_resp_valid;

  logic [P_MAIN_MEM_ADDR_WIDTH-1:0] omem_addr;
  logic [P_MAIN_MEM_DATA_WIDTH_BITS-1:0] omem_wdata;
  logic omem_write_enb;
  logic omem_req_ready;

  // Storage (same layout as tb_accelerator.v)
  logic [P_MAIN_MEM_DATA_WIDTH_BITS-1:0] mem_storage[0:MEM_TOTAL_WORDS-1];

  assign imem_req_ready = 1'b1;
  assign omem_req_ready = 1'b1;

  // --- IMEM read pipeline (1-cycle data after accepted req) ---
  logic [P_MAIN_MEM_ADDR_WIDTH-1:0] imem_addr_s1;
  logic imem_req_accepted_s1;
  integer read_idx;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      imem_req_accepted_s1 <= 1'b0;
      imem_addr_s1 <= '0;
    end else begin
      if (imem_read_enb && imem_req_ready) begin
        imem_addr_s1 <= imem_addr;
        imem_req_accepted_s1 <= 1'b1;
      end else begin
        imem_req_accepted_s1 <= 1'b0;
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      imem_resp_valid <= 1'b0;
      imem_data_in <= '0;
    end else begin
      if (imem_req_accepted_s1) begin
        imem_resp_valid <= 1'b1;
        if (imem_addr_s1 >= P_BASE_ADDR_A && imem_addr_s1 < P_BASE_ADDR_B) begin
          read_idx = (imem_addr_s1 - P_BASE_ADDR_A) / BYTES_PER_WORD;
          imem_data_in <= mem_storage[MEM_A_START_IDX + read_idx];
        end else if (imem_addr_s1 >= P_BASE_ADDR_B && imem_addr_s1 < P_BASE_ADDR_C) begin
          read_idx = (imem_addr_s1 - P_BASE_ADDR_B) / BYTES_PER_WORD;
          imem_data_in <= mem_storage[MEM_B_START_IDX + read_idx];
        end else begin
          imem_data_in <= {P_MAIN_MEM_DATA_WIDTH_BITS{1'bx}};
        end
      end else begin
        imem_resp_valid <= 1'b0;
        imem_data_in <= '0;
      end
    end
  end

  // --- OMEM writes ---
  always_ff @(posedge clk or negedge rst_n) begin
    if (rst_n && omem_write_enb && omem_req_ready) begin
      integer write_idx;
      if (omem_addr >= P_BASE_ADDR_C && omem_addr < (P_BASE_ADDR_C + C_MATRIX_SIZE_BYTES)) begin
        write_idx = (omem_addr - P_BASE_ADDR_C) / BYTES_PER_WORD;
        mem_storage[MEM_C_START_IDX + write_idx] <= omem_wdata;
      end
    end
  end

  // --- TB helpers (blocking init before releasing reset) ---
  task automatic clear_mem_c();
    for (int i = 0; i < C_MATRIX_SIZE_WORDS; i++) mem_storage[MEM_C_START_IDX + i] = '0;
  endtask

  task automatic fill_ab_random(input int seed);
    int unsigned s;
    logic [7:0] b8;
    s = unsigned'(seed);
    for (int bi = 0; bi < A_B_MATRIX_SIZE_BYTES; bi++) begin
      int wi = bi / BYTES_PER_WORD;
      int bb = bi % BYTES_PER_WORD;
      s = s * 1103515245 + 12345;
      b8 = s[7:0];
      mem_storage[MEM_A_START_IDX + wi][8*bb +: 8] = b8;
      s = s * 1103515245 + 12345;
      b8 = s[7:0];
      mem_storage[MEM_B_START_IDX + wi][8*bb +: 8] = b8;
    end
  endtask

  task automatic fill_ab_increment();
    for (int bi = 0; bi < A_B_MATRIX_SIZE_BYTES; bi++) begin
      int wi = bi / BYTES_PER_WORD;
      int bb = bi % BYTES_PER_WORD;
      mem_storage[MEM_A_START_IDX + wi][8*bb +: 8] = bi[7:0];
      mem_storage[MEM_B_START_IDX + wi][8*bb +: 8] = (bi + 1)[7:0];
    end
  endtask

  function automatic logic [7:0] get_byte_a(input int row, input int col);
    int bi;
    int wi;
    int bb;
    bi = row * P_MATRIX_SIZE + col;
    wi = bi / BYTES_PER_WORD;
    bb = bi % BYTES_PER_WORD;
    return mem_storage[MEM_A_START_IDX + wi][8*bb +: 8];
  endfunction

  function automatic logic [7:0] get_byte_b(input int row, input int col);
    int bi;
    int wi;
    int bb;
    bi = row * P_MATRIX_SIZE + col;
    wi = bi / BYTES_PER_WORD;
    bb = bi % BYTES_PER_WORD;
    return mem_storage[MEM_B_START_IDX + wi][8*bb +: 8];
  endfunction

  function automatic int unsigned sint8_to_int(input logic [7:0] b);
    return signed'({{24{b[7]}}, b});
  endfunction

endinterface

`endif
