//=========================================================================
// UVM environment for accelerator (hdl/accelerator.v)
//=========================================================================
`ifndef ACCELERATOR_UVM_PKG_SV
`define ACCELERATOR_UVM_PKG_SV

package accelerator_uvm_pkg;
  import uvm_pkg::*;

  // Must match accel_uvm_if #(16, ...) in tb_top_uvm.sv
  typedef virtual accel_uvm_if #(
      .P_MATRIX_SIZE(16),
      .P_TILE_SIZE(16),
      .P_MAIN_MEM_ADDR_WIDTH(32),
      .P_MAIN_MEM_DATA_WIDTH_BITS(64),
      .P_BASE_ADDR_A(32'h10000000),
      .P_BASE_ADDR_B(32'h20000000),
      .P_BASE_ADDR_C(32'h30000000)
  ) accel_vif_t;

  localparam int unsigned ACCEL_P_MATRIX = 16;
  localparam int unsigned BYTES_PER_WORD = 8;
  localparam int unsigned A_B_WORDS = (ACCEL_P_MATRIX * ACCEL_P_MATRIX) / BYTES_PER_WORD;
  localparam int unsigned C_WORDS = (ACCEL_P_MATRIX * ACCEL_P_MATRIX * 4) / BYTES_PER_WORD;
  localparam int unsigned MEM_C_START = 2 * A_B_WORDS;

  typedef enum int {
    SCN_RANDOM = 0,
    SCN_INCREMENT = 1,
    SCN_STRESS_IDLE = 2,
    SCN_ALT_PATTERN = 3
  } accel_scenario_e;

  //----------------------------------------------------------------------------
  class accel_env_cfg extends uvm_object;
    `uvm_object_utils(accel_env_cfg)

    int unsigned timeout_cycles;
    string       pattern;  // "RANDOM" or "INCREMENT"
    int          rand_seed;
    int unsigned num_runs;
    int unsigned pre_idle_min;
    int unsigned pre_idle_max;
    int          rand_seed_min;
    int          rand_seed_max;

    function new(string name = "accel_env_cfg");
      super.new(name);
      timeout_cycles = 500_000;
      pattern = "RANDOM";
      rand_seed = 7;
      num_runs = 1;
      pre_idle_min = 1;
      pre_idle_max = 10;
      rand_seed_min = 1;
      rand_seed_max = 1024;
    endfunction
  endclass

  //----------------------------------------------------------------------------
  class accel_seq_item extends uvm_sequence_item;
    `uvm_object_utils(accel_seq_item)

    rand int unsigned pre_idle_cycles;
    rand int          seed_value;
    rand bit          use_increment;
    rand bit          apply_stimulus;
    rand accel_scenario_e scenario_id;

    constraint c_pre_default { pre_idle_cycles inside {[1 : 10]}; }
    constraint c_seed_default { seed_value inside {[1 : 1024]}; }
    constraint c_stim_default { apply_stimulus == 1'b1; }

    function new(string name = "accel_seq_item");
      super.new(name);
    endfunction

    function string convert2string();
      return $sformatf(
          "scn=%0d pre_idle=%0d seed=%0d use_increment=%0d",
          scenario_id, pre_idle_cycles, seed_value, use_increment
      );
    endfunction
  endclass

  //----------------------------------------------------------------------------
  class accel_driver extends uvm_driver #(accel_seq_item);
    `uvm_component_utils(accel_driver)

    accel_vif_t vif;
    uvm_analysis_port #(accel_seq_item) sent_ap;

    function new(string name, uvm_component parent);
      super.new(name, parent);
      sent_ap = new("sent_ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(accel_vif_t)::get(this, "", "vif", vif)) begin
        `uvm_fatal("NOVIF", "virtual interface not set for accel_driver")
      end
    endfunction

    task run_phase(uvm_phase phase);
      accel_seq_item tr;
      accel_seq_item tr_copy;
      forever begin
        seq_item_port.get_next_item(tr);
        @(posedge vif.clk);
        wait (vif.rst_n === 1'b1);
        if (tr.apply_stimulus) begin
          vif.clear_mem_c();
          if (tr.use_increment) vif.fill_ab_increment();
          else vif.fill_ab_random(tr.seed_value);
        end
        vif.comp_enb <= 1'b0;
        repeat (tr.pre_idle_cycles) @(posedge vif.clk);
        vif.comp_enb <= 1'b1;
        @(posedge vif.clk);
        vif.comp_enb <= 1'b0;
        if (!$cast(tr_copy, tr.clone())) begin
          `uvm_fatal("DRV", "failed to clone accel_seq_item")
        end
        sent_ap.write(tr_copy);
        seq_item_port.item_done();
      end
    endtask
  endclass

  //----------------------------------------------------------------------------
  class accel_monitor extends uvm_monitor;
    `uvm_component_utils(accel_monitor)

    accel_vif_t vif;
    uvm_analysis_port #(accel_seq_item) ap;

    function new(string name, uvm_component parent);
      super.new(name, parent);
      ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(accel_vif_t)::get(this, "", "vif", vif)) begin
        `uvm_fatal("NOVIF", "virtual interface not set for accel_monitor")
      end
    endfunction

    task run_phase(uvm_phase phase);
      logic prev_done = 1'b0;
      accel_seq_item tr;
      forever @(posedge vif.clk) begin
        if (vif.rst_n && vif.done && !prev_done) begin
          tr = accel_seq_item::type_id::create("tr");
          ap.write(tr);
        end
        prev_done = vif.done;
      end
    endtask
  endclass

  //----------------------------------------------------------------------------
  class accel_sequencer extends uvm_sequencer #(accel_seq_item);
    `uvm_component_utils(accel_sequencer)
    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction
  endclass

  //----------------------------------------------------------------------------
  class accel_agent extends uvm_agent;
    `uvm_component_utils(accel_agent)

    accel_sequencer sqr;
    accel_driver    drv;
    accel_monitor   mon;

    uvm_analysis_port #(accel_seq_item) ap;
    uvm_analysis_port #(accel_seq_item) sent_ap;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      sqr = accel_sequencer::type_id::create("sqr", this);
      drv = accel_driver::type_id::create("drv", this);
      mon = accel_monitor::type_id::create("mon", this);
      ap  = new("ap", this);
      sent_ap = new("sent_ap", this);
    endfunction

    function void connect_phase(uvm_phase phase);
      super.connect_phase(phase);
      drv.seq_item_port.connect(sqr.seq_item_export);
      mon.ap.connect(ap);
      drv.sent_ap.connect(sent_ap);
    endfunction
  endclass

  //----------------------------------------------------------------------------
  // COVERAGE_MAPPER: maps generated scenarios -> functional coverage.
  class accel_coverage_mapper extends uvm_subscriber #(accel_seq_item);
    `uvm_component_utils(accel_coverage_mapper)

    int unsigned cv_pre_idle;
    int          cv_seed;
    bit          cv_use_increment;
    accel_scenario_e cv_scn;

    covergroup cg_scenario_map;
      option.per_instance = 1;
      cp_scn: coverpoint cv_scn {
        bins random      = {SCN_RANDOM};
        bins increment   = {SCN_INCREMENT};
        bins stress_idle = {SCN_STRESS_IDLE};
        bins alt_pattern = {SCN_ALT_PATTERN};
      }
      cp_pre_idle: coverpoint cv_pre_idle {
        bins short = {[1:3]};
        bins mid   = {[4:8]};
        bins long  = {[9:32]};
      }
      cp_pattern: coverpoint cv_use_increment {
        bins random_pat = {0};
        bins inc_pat    = {1};
      }
      cp_seed_band: coverpoint cv_seed {
        bins low  = {[1:64]};
        bins high = {[65:1024]};
      }
      x_scn_pat_idle: cross cp_scn, cp_pattern, cp_pre_idle;
    endgroup

    function new(string name, uvm_component parent);
      super.new(name, parent);
      cg_scenario_map = new();
    endfunction

    function void write(accel_seq_item t);
      cv_pre_idle = t.pre_idle_cycles;
      cv_seed = t.seed_value;
      cv_use_increment = t.use_increment;
      cv_scn = t.scenario_id;
      cg_scenario_map.sample();
    endfunction
  endclass

  //----------------------------------------------------------------------------
  class accel_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(accel_scoreboard)

    accel_vif_t      vif;
    accel_env_cfg    cfg;
    int signed       c_ref[];

    uvm_analysis_imp #(accel_seq_item, accel_scoreboard) imp;

    function new(string name, uvm_component parent);
      super.new(name, parent);
      imp = new("imp", this);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(accel_vif_t)::get(this, "", "vif", vif)) begin
        `uvm_fatal("NOVIF", "virtual interface not set for accel_scoreboard")
      end
      if (!uvm_config_db#(accel_env_cfg)::get(this, "", "cfg", cfg)) begin
        cfg = accel_env_cfg::type_id::create("cfg");
      end
      c_ref = new[ACCEL_P_MATRIX * ACCEL_P_MATRIX];
    endfunction

    function void write(input accel_seq_item t);
      check_result();
    endfunction

    function automatic int sint8_to_int(input logic [7:0] b);
      return signed'({{24{b[7]}}, b});
    endfunction

    function void compute_golden();
      longint signed acc;
      int          a_e, b_e;
      for (int i = 0; i < ACCEL_P_MATRIX; i++) begin
        for (int j = 0; j < ACCEL_P_MATRIX; j++) begin
          acc = 0;
          for (int k = 0; k < ACCEL_P_MATRIX; k++) begin
            a_e = sint8_to_int(vif.get_byte_a(i, k));
            b_e = sint8_to_int(vif.get_byte_b(k, j));
            acc += a_e * b_e;
          end
          c_ref[i * ACCEL_P_MATRIX + j] = int'(acc);
        end
      end
    endfunction

    function automatic int read_c_from_mem(input int elem_idx);
      int wi;
      int slot;
      logic [63:0] w;
      logic [31:0] raw;
      wi   = (elem_idx * 4) / BYTES_PER_WORD;
      slot = elem_idx % 2;
      w    = vif.mem_storage[MEM_C_START + wi];
      raw  = (slot == 0) ? w[31:0] : w[63:32];
      return signed'(raw);
    endfunction

    function void check_result();
      int mism = 0;
      compute_golden();
      for (int e = 0; e < ACCEL_P_MATRIX * ACCEL_P_MATRIX; e++) begin
        int hw = read_c_from_mem(e);
        if (hw !== c_ref[e]) begin
          `uvm_error("MISMATCH",
                     $sformatf("C[%0d] exp=%0d got=%0d", e, c_ref[e], hw))
          mism++;
        end
      end
      if (mism == 0) begin
        `uvm_info("SB", "C matrix matches golden GEMM (all elements)", UVM_LOW)
      end
    endfunction
  endclass

  //----------------------------------------------------------------------------
  class accel_env extends uvm_env;
    `uvm_component_utils(accel_env)

    accel_agent       agent;
    accel_scoreboard  sb;
    accel_coverage_mapper cov_map;
    accel_env_cfg     cfg;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(accel_env_cfg)::get(this, "", "cfg", cfg)) begin
        cfg = accel_env_cfg::type_id::create("cfg");
      end
      agent = accel_agent::type_id::create("agent", this);
      sb    = accel_scoreboard::type_id::create("sb", this);
      cov_map = accel_coverage_mapper::type_id::create("cov_map", this);
    endfunction

    function void connect_phase(uvm_phase phase);
      super.connect_phase(phase);
      agent.ap.connect(sb.imp);
      agent.sent_ap.connect(cov_map.analysis_export);
    endfunction
  endclass

  //----------------------------------------------------------------------------
  class accel_base_test extends uvm_test;
    `uvm_component_utils(accel_base_test)

    accel_env     env;
    accel_env_cfg cfg;
    accel_vif_t   vif;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(accel_vif_t)::get(this, "", "vif", vif)) begin
        if (!uvm_config_db#(accel_vif_t)::get(null, "uvm_test_top", "vif", vif)) begin
          `uvm_fatal("NOVIF", "Set vif via uvm_config_db before run_test()")
        end
      end
      if (!uvm_config_db#(accel_env_cfg)::get(this, "", "cfg", cfg)) begin
        cfg = accel_env_cfg::type_id::create("cfg");
      end
      uvm_config_db#(accel_env_cfg)::set(this, "env.*", "cfg", cfg);
      uvm_config_db#(accel_vif_t)::set(this, "env.agent.*", "vif", vif);
      uvm_config_db#(accel_vif_t)::set(this, "env.sb", "vif", vif);
      env = accel_env::type_id::create("env", this);
    endfunction

    task reset_wait();
      repeat (5) @(posedge vif.clk);
      wait (vif.rst_n === 1'b1);
      @(posedge vif.clk);
    endtask

    virtual function void init_stimulus();
      vif.clear_mem_c();
      case (cfg.pattern)
        "INCREMENT": vif.fill_ab_increment();
        default: vif.fill_ab_random(cfg.rand_seed);
      endcase
    endfunction
  endclass

  //----------------------------------------------------------------------------
  class accel_smoke_seq extends uvm_sequence #(accel_seq_item);
    `uvm_object_utils(accel_smoke_seq)

    accel_vif_t vif;
    accel_env_cfg cfg;
    int unsigned timeout_cycles;

    function new(string name = "accel_smoke_seq");
      super.new(name);
    endfunction

    virtual task body();
      accel_seq_item req;
      int cyc;
      if (!uvm_config_db#(accel_vif_t)::get(get_sequencer(), "", "vif", vif)) begin
        if (!uvm_config_db#(accel_vif_t)::get(null, "*", "vif", vif)) begin
          `uvm_fatal(get_type_name(), "no vif for accel_smoke_seq (set on sequencer or *)")
        end
      end
      if (!uvm_config_db#(accel_env_cfg)::get(null, "uvm_test_top", "cfg", cfg)) begin
        cfg = accel_env_cfg::type_id::create("cfg");
      end

      if (!uvm_config_db#(int unsigned)::get(get_sequencer(), "", "timeout_cycles", timeout_cycles)) begin
        if (!uvm_config_db#(int unsigned)::get(null, "*", "timeout_cycles", timeout_cycles)) begin
          timeout_cycles = 500_000;
        end
      end
      if (timeout_cycles == 0) timeout_cycles = 500_000;

      req = accel_seq_item::type_id::create("req");
      start_item(req);
      assert (req.randomize() with {
        pre_idle_cycles inside {[cfg.pre_idle_min : cfg.pre_idle_max]};
        seed_value inside {[cfg.rand_seed_min : cfg.rand_seed_max]};
        scenario_id == SCN_RANDOM;
      });
      req.use_increment = (cfg.pattern == "INCREMENT");
      finish_item(req);

      cyc = 0;
      fork
        begin
          while (!vif.done && vif.rst_n) begin
            @(posedge vif.clk);
            cyc++;
            if (cyc > timeout_cycles) begin
              `uvm_error("TIMEOUT", $sformatf("done not seen in %0d cycles", timeout_cycles))
              break;
            end
          end
        end
      join
    endtask
  endclass

  //----------------------------------------------------------------------------
  // SCENARIO_GENERATOR: drives multiple constrained scenarios automatically.
  class accel_scenario_generator_seq extends uvm_sequence #(accel_seq_item);
    `uvm_object_utils(accel_scenario_generator_seq)

    accel_vif_t vif;
    accel_env_cfg cfg;
    int unsigned timeout_cycles;

    function new(string name = "accel_scenario_generator_seq");
      super.new(name);
    endfunction

    task wait_done_or_timeout(string tag);
      int cyc = 0;
      while (!vif.done && vif.rst_n) begin
        @(posedge vif.clk);
        cyc++;
        if (cyc > timeout_cycles) begin
          `uvm_error("TIMEOUT", $sformatf("%s: done not seen in %0d cycles", tag, timeout_cycles))
          break;
        end
      end
      @(posedge vif.clk);
    endtask

    virtual task body();
      accel_seq_item req;
      int run_n;
      if (!uvm_config_db#(accel_vif_t)::get(get_sequencer(), "", "vif", vif)) begin
        if (!uvm_config_db#(accel_vif_t)::get(null, "*", "vif", vif)) begin
          `uvm_fatal(get_type_name(), "no vif for accel_scenario_generator_seq")
        end
      end
      if (!uvm_config_db#(accel_env_cfg)::get(null, "uvm_test_top", "cfg", cfg)) begin
        cfg = accel_env_cfg::type_id::create("cfg");
      end
      if (!uvm_config_db#(int unsigned)::get(get_sequencer(), "", "timeout_cycles", timeout_cycles))
        timeout_cycles = cfg.timeout_cycles;
      if (timeout_cycles == 0) timeout_cycles = 500_000;

      for (run_n = 0; run_n < cfg.num_runs; run_n++) begin
        req = accel_seq_item::type_id::create($sformatf("req_%0d", run_n));
        start_item(req);
        case (run_n % 4)
          0: assert (req.randomize() with {
               scenario_id == SCN_RANDOM;
               use_increment == 0;
               pre_idle_cycles inside {[cfg.pre_idle_min : cfg.pre_idle_max]};
               seed_value inside {[cfg.rand_seed_min : cfg.rand_seed_max]};
             });
          1: assert (req.randomize() with {
               scenario_id == SCN_INCREMENT;
               use_increment == 1;
               pre_idle_cycles inside {[cfg.pre_idle_min : cfg.pre_idle_max]};
               seed_value == cfg.rand_seed;
             });
          2: assert (req.randomize() with {
               scenario_id == SCN_STRESS_IDLE;
               use_increment == 0;
               pre_idle_cycles inside {[cfg.pre_idle_max : (cfg.pre_idle_max + 16)]};
               seed_value inside {[cfg.rand_seed_min : cfg.rand_seed_max]};
             });
          default: assert (req.randomize() with {
               scenario_id == SCN_ALT_PATTERN;
               pre_idle_cycles inside {[cfg.pre_idle_min : cfg.pre_idle_max]};
               seed_value inside {[cfg.rand_seed_min : cfg.rand_seed_max]};
             });
        endcase
        if (req.scenario_id == SCN_ALT_PATTERN) req.use_increment = run_n[0];
        finish_item(req);
        wait_done_or_timeout($sformatf("scenario_%0d", run_n));
      end
    endtask
  endclass

  //----------------------------------------------------------------------------
  class accel_smoke_test extends accel_base_test;
    `uvm_component_utils(accel_smoke_test)

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    task run_phase(uvm_phase phase);
      accel_smoke_seq seq;
      phase.raise_objection(this);
      init_stimulus();
      reset_wait();
      uvm_config_db#(accel_vif_t)::set(this, "env.agent.sqr", "vif", vif);
      uvm_config_db#(int unsigned)::set(this, "env.agent.sqr", "timeout_cycles", cfg.timeout_cycles);
      seq = accel_smoke_seq::type_id::create("seq");
      seq.start(env.agent.sqr);
      phase.drop_objection(this);
    endtask
  endclass

  class accel_increment_test extends accel_base_test;
    `uvm_component_utils(accel_increment_test)

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      cfg.pattern = "INCREMENT";
    endfunction

    task run_phase(uvm_phase phase);
      accel_smoke_seq seq;
      phase.raise_objection(this);
      init_stimulus();
      reset_wait();
      uvm_config_db#(accel_vif_t)::set(this, "env.agent.sqr", "vif", vif);
      uvm_config_db#(int unsigned)::set(this, "env.agent.sqr", "timeout_cycles", cfg.timeout_cycles);
      seq = accel_smoke_seq::type_id::create("seq");
      seq.start(env.agent.sqr);
      phase.drop_objection(this);
    endtask
  endclass

  class accel_scenario_test extends accel_base_test;
    `uvm_component_utils(accel_scenario_test)

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      // CONSTRAINT_WRITING knobs
      cfg.num_runs = 8;
      cfg.pre_idle_min = 1;
      cfg.pre_idle_max = 12;
      cfg.rand_seed_min = 11;
      cfg.rand_seed_max = 4096;
      cfg.timeout_cycles = 600_000;
    endfunction

    task run_phase(uvm_phase phase);
      accel_scenario_generator_seq seq;
      phase.raise_objection(this);
      reset_wait();
      uvm_config_db#(accel_vif_t)::set(this, "env.agent.sqr", "vif", vif);
      uvm_config_db#(accel_env_cfg)::set(this, "uvm_test_top", "cfg", cfg);
      uvm_config_db#(int unsigned)::set(this, "env.agent.sqr", "timeout_cycles", cfg.timeout_cycles);
      seq = accel_scenario_generator_seq::type_id::create("seq");
      seq.start(env.agent.sqr);
      phase.drop_objection(this);
    endtask
  endclass

endpackage

`endif
