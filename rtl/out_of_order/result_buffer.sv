// Reorder Buffer: Speculative result file and circular allocation/release owner.
// Allocation/status and the two-write result file have separate write roles.
// Shen & Lipasti §7.5.1.1; US5721855 Fig. 16: source reads and execution
// writeback address the speculative result file independently of retirement.
module result_buffer
    import z86_pkg::*;
#(
    parameter int LANES            = 1,
    parameter int READ_PORTS       = 24,
    parameter int SOURCE_LANES     = 1,
    parameter bit WB_LANE1_33BIT   = 1'b0,
    parameter bit COMMIT_BRAM      = 1'b0,
    parameter logic [READ_PORTS-1:0] PORT_ACTIVE_MASK = '1,
    parameter logic [DISPATCH_PORTS-1:0] DISPATCH_MACRO_MASK = '1
) (
    input  logic clk,
    input  logic reset_n,
    input  logic clear,
    input  logic restart_identity,

    // Stage 21: accepted allocation installs retirement control, not results.
    input  logic             reserve_valid,
    input  logic [4:0]       reserve_count,
    input  uop_tag_t         reserve_tag,
    input  logic [LANES-1:0] install_valid,
    input  uop_tag_t         install_tag[LANES],
    input  uop_tag_t         install_macro[LANES],
    input  retire_t          install_metadata[LANES],

    input  logic       release_valid,
    input  logic [4:0] release_count,
    output logic [5:0] head,
    output logic [5:0] tail,
    output logic [5:0] tag_bias,
    output logic [5:0] used,

    // 22H: PSrcs registered by RS at 21L select speculative/committed data and
    // validity (US5452426 Fig. 5 muxes 90/92).
    input  source_names_t           source_request[SOURCE_LANES],
    output source_values_t source_response[SOURCE_LANES],
    output logic [5:0]     rrf_a_address[SOURCE_LANES],
    output logic [5:0]     rrf_b_address[SOURCE_LANES],
    input  logic [63:0]    rrf_a[SOURCE_LANES],
    input  logic [63:0]    rrf_b[SOURCE_LANES],
    input  fp_hi22_t       rrf_a_fp[SOURCE_LANES],
    input  fp_hi22_t       rrf_b_fp[SOURCE_LANES],
    input  logic [31:0]    rrf_flags,
    input  local_flags_t   rrf_local_flags[SOURCE_LANES],
    input  count_packet_t  rrf_count_packet[SOURCE_LANES],

    // Execution/recovery membership queries and retirement metadata.
    input  uop_tag_t   query_tag[READ_PORTS],
    output rob_owner_t query[READ_PORTS],
    input  uop_tag_t   dispatch_macro_tag[DISPATCH_PORTS],
    output uop_tag_t   dispatch_macro_out[DISPATCH_PORTS],

    output logic [15:0] retirement_done,
    output logic [15:0] retirement_has_fault,
    output logic [7:0]  retirement_fault[16],
    input  logic [3:0]  retirement_fault0_offset = 4'd0,
    output logic [7:0]  retirement_fault0,
    output logic [7:0]  retirement_fault1,
    output logic [7:0]  retirement_fault2,
    output uop_tag_t    oldest_macro_tag,
    output uop_tag_t    oldest_tag,
    input  logic [5:0]  retirement_base,
    input  uop_tag_t    retirement_tag,
    output logic        retirement_stream_valid,
    output logic        retirement_eom,
    output logic [2:0]  retirement_stream_valid_vec,
    output logic [2:0]  retirement_stream_eom_vec,
    output logic [2:0]  retirement_stream_exclusive_vec,
    output logic [2:0]  retirement_stream_fl3_vec,

    input  uop_tag_t   commit_tag0,
    output rob_entry_t commit_entry0,
    input  uop_tag_t   commit_tag1,
    output rob_entry_t commit_entry1,
    input  uop_tag_t   commit_tag2,
    output rob_entry_t commit_entry2,
    input  logic       commit_use_slots,
    input  logic       commit_bram_en,
    input  logic [5:0] commit_slot0_in,
    input  logic [5:0] commit_slot1_in,
    input  logic [5:0] commit_slot2_in,

    input  logic [WB_LANES-1:0] wb_valid,
    input  writeback_t          wb_payload[WB_LANES],
    output logic [WB_LANES-1:0] wb_accepted,

    // Dedicated status-only ROB completion ports for STA (P3) and STD (P4),
    // US5721855 Fig. 17b: mark done/fault without writing result_bank0..2.
    input  logic       sta_wb_valid = 1'b0,
    input  uop_tag_t   sta_wb_tag = '0,
    input  logic [7:0] sta_wb_fault = '0,
    output logic       sta_wb_accepted,
    input  logic       std_wb_valid = 1'b0,
    input  uop_tag_t   std_wb_tag = '0,
    input  logic [15:0] std_wb_fp_flags = 16'd0,
    input  logic       std_wb_suppressed = 1'b0,
    output logic       std_wb_accepted,

    input  uop_tag_t                  memory_macro_tag,
    input  uop_tag_t                  memory_req_tag,
    output logic                      memory_macro_fault,
    output logic                      memory_nonspec,
    input  uop_tag_t                  sta_macro_tag,
    input  uop_tag_t                  sta_req_tag,
    output logic                      sta_macro_fault,
    output logic                      sta_nonspec,
    output logic                      exec_idle,
    output logic                      any_fault_out,
    output uop_tag_t                  oldest_fault_tag_out,
    output logic                      oldest_fault_valid_next,
    output uop_tag_t                  oldest_fault_tag_next,
    output logic [COMPLETE_LANES-1:0] older_pending_load,
    output logic [COMPLETE_LANES-1:0] older_pending_divide
);
    typedef struct packed {
        logic valid, done;
        uop_tag_t tag;
        uop_tag_t macrotag;
        retire_t u;
        logic [7:0] fault;
    } control_t;
    typedef struct packed {
        logic valid, done, has_fault, suppressed;
    } row_status_t;
    typedef struct packed {
        retire_t u;
    } row_meta_t;
    typedef struct packed {
        logic [63:0] data;
        fp_hi22_t fp_hi;
        logic [31:0] flags;
        flag_mask_t flag_mask;
        local_flags_t local_flags;
        count_packet_t count_packet;
        logic device, irq_shadow, suppressed;
    } result_t;
    // Role-partitioned speculative result banks (US5721855 Fig. 16):
    // - `data_result_t` (72b) serves `source_reads.{a,b}` (6) + `commit` (3) = 9 read ports;
    // - `fp_hi22_t` (22b) sideband written only by Port-0 (bank0) and Port-2 (bank2);
    // - `fast_flags_result_t` (25b) serves `source_reads.flags` (3) = 3 read ports;
    // - `commit_flags_result_t` (52b) serves `commit` (3) = 3 read ports (-38% total LUTRAM).
    typedef struct packed {
        logic [63:0] data;
        count_packet_t count_packet;
        logic device;
    } data_result_t;
    typedef struct packed {
        logic [32:0] data;
    } data_result33_t;
    typedef struct packed {
        logic [6:0] exec_flags;
        flag_mask_t flag_mask;
        local_flags_t local_flags;
    } fast_flags_result_t;
    typedef struct packed {
        logic [23:0] flags;
        flag_mask_t flag_mask;
        local_flags_t local_flags;
        logic irq_shadow, suppressed;
    } commit_flags_result_t;
    typedef struct packed {
        logic [6:0] exec_flags;
        flag_mask_t flag_mask;
        local_flags_t local_flags;
        logic suppressed;
    } commit_flags_lane1_t;
    typedef struct packed {
        logic       flags_b15;
        logic [6:0] flags_lo7;
        local_flags_t local_flags;
        logic       suppressed;
    } commit_flags_lane2_t;
    // US5627985 Fig. 4 LDST: installed at rename, consumed only at retirement.
    // Keep frequently read kind/mask and preflight EOM in control registers;
    // immutable target fields need only the three stage-92 read ports.
    typedef struct packed {
        uop_tag_t tag;
        logic [5:0] dest;
        extraction_t lane;
        logic [4:0] op;
        logic [15:0] uip;
        fp_retire_t fp;
    } retirement_target_t;
    row_status_t status_q[NR], status_d[NR];
    (* shreg_extract = "no" *) row_meta_t meta_q[NR];
`ifndef SYNTHESIS
    uop_tag_t meta_macro_q[NR];
    uop_tag_t sim_tag_q[NR];
    logic [7:0] sim_fault_q[NR];
`endif
    row_meta_t inst_meta_in[LANES];
    logic [NR-1:0] row_install_we;
    control_t control_q[NR], control_d[NR];
    logic [5:0] install_cursor, install_cursor_d;
    logic [5:0] inst_slot[LANES];
    logic [5:0] sta_slot_idx, std_slot_idx;
    localparam int INSTALL_WRITER_BITS = LANES > 1 ? $clog2(LANES) : 1;
    logic [INSTALL_WRITER_BITS-1:0] row_install_lane[NR];
    logic [INSTALL_WRITER_BITS-1:0] retirement_writer[NR];
    retirement_target_t retirement_targets[3][LANES];
    (* max_fanout = 32 *) logic [5:0] tag_bias_q;
    (* max_fanout = 24 *) logic [5:0] head_rep_q;
    (* max_fanout = 32 *) uop_tag_t oldest_macro_tag_q;
    uop_tag_t oldest_macro_tag_d;
    logic [5:0] head_next_noclear_c;
    uop_tag_t   oldest_macro_bank[LANES];
    assign tag_bias = tag_bias_q;
    assign head_next_noclear_c = release_valid ? rob_add_wrap(head, 6'(release_count)) : head;
    for (genvar lane = 0; lane < LANES; lane++) begin : precompute_inst_slot
        assign inst_slot[lane] = rob_add_wrap(install_cursor, 6'(lane));
        always_comb begin : pack_inst_meta
            retire_t u_meta;
            u_meta = install_metadata[lane];
            u_meta.dest = 6'd0;
            u_meta.lane = '0;
            if (!COMMIT_BRAM) u_meta.op = 0;
            u_meta.uip = 0;
            u_meta.fp = '0;
            inst_meta_in[lane] = '{u: u_meta};
        end
    end
    for (genvar row = 0; row < NR; row++) begin : combine_control
        assign control_q[row] = '{
            valid: status_q[row].valid,
            done: status_q[row].done,
`ifndef SYNTHESIS
            tag: sim_tag_q[row],
            fault: sim_fault_q[row],
            macrotag: meta_macro_q[row],
`else
            tag: 16'd0,
            fault: 8'd0,
            macrotag: 16'd0,
`endif
            u: meta_q[row].u
        };
    end
    assign sta_slot_idx = rob_slot(sta_wb_tag, tag_bias_q);
    assign std_slot_idx = rob_slot(std_wb_tag, tag_bias_q);
    (* max_fanout = 32 *) logic [5:0] retirement_index[3];
    assign retirement_index[0] = commit_use_slots ? commit_slot0_in : rob_slot(commit_tag0, tag_bias_q);
    assign retirement_index[1] = commit_use_slots ? commit_slot1_in : rob_slot(commit_tag1, tag_bias_q);
    assign retirement_index[2] = commit_use_slots ? commit_slot2_in : rob_slot(commit_tag2, tag_bias_q);
    logic [5:0] dispatch_macro_slot[DISPATCH_PORTS];
    uop_tag_t   commit_macro_bank[3][LANES];
    uop_tag_t   dispatch_macro_bank[DISPATCH_PORTS][LANES];
    for (genvar dp = 0; dp < DISPATCH_PORTS; dp++) begin : dispatch_macro_slots
        if (!DISPATCH_MACRO_MASK[dp] || (SINGLE_ALU && dp == PORT_P1) || (SHARED_AGU && dp == PORT_P3)) begin : unused_dp
            assign dispatch_macro_slot[dp] = 6'd0;
            assign dispatch_macro_out[dp]  = 16'd0;
        end else begin : active_dp
            assign dispatch_macro_slot[dp] = rob_slot(dispatch_macro_tag[dp], tag_bias_q);
            assign dispatch_macro_out[dp] = status_q[dispatch_macro_slot[dp][ROB_IDX_BITS-1:0]].valid ?
                dispatch_macro_bank[dp][retirement_writer[dispatch_macro_slot[dp][ROB_IDX_BITS-1:0]]] : 16'd0;
        end
    end
    // Simulation-only constant-row views do not add physical RAM read ports.
`ifndef SYNTHESIS
    // synthesis translate_off
    retirement_target_t monitor_targets[LANES][NR];
    // synthesis translate_on
`endif
    for (genvar lane = 0; lane < LANES; lane++) begin : retirement_banks
        (* ram_style = "distributed" *) logic [15:0] macro_words[NR];
        // 21L: macro tag LUTRAM for dispatch_macro_reads and oldest_macro_bank.
        always_ff @(posedge clk) begin
            if (reset_n && install_valid[lane]) begin
                macro_words[inst_slot[lane][ROB_IDX_BITS-1:0]] <= install_macro[lane];
            end
        end
        for (genvar dp = 0; dp < DISPATCH_PORTS; dp++) begin : dispatch_macro_reads
            if (!DISPATCH_MACRO_MASK[dp] || (SINGLE_ALU && dp == PORT_P1) || (SHARED_AGU && dp == PORT_P3)) begin : unused_dp_rd
                assign dispatch_macro_bank[dp][lane] = 16'd0;
            end else begin : active_dp_rd
                assign dispatch_macro_bank[dp][lane] = macro_words[dispatch_macro_slot[dp][ROB_IDX_BITS-1:0]];
            end
        end
        assign oldest_macro_bank[lane] = macro_words[head_next_noclear_c[ROB_IDX_BITS-1:0]];

        if (!COMMIT_BRAM) begin : dist_tgt_bank
            (* ram_style = "distributed" *) logic [$bits(retirement_target_t)-1:0] words[NR];
            // 21L: one immutable metadata write port per accepted install lane.
            always_ff @(posedge clk) begin
                if (reset_n && install_valid[lane]) begin
                    words[inst_slot[lane][ROB_IDX_BITS-1:0]] <= retirement_target_t'{
                        install_tag[lane],
                        install_metadata[lane].dest, install_metadata[lane].lane,
                        install_metadata[lane].op, install_metadata[lane].uip,
                        install_metadata[lane].fp};
                end
            end
            for (genvar port_index = 0; port_index < 3; port_index++) begin : reads
                if (port_index < RETIRE_LANES) begin : active_rd
                    assign retirement_targets[port_index][lane] =
                        retirement_target_t'(words[retirement_index[port_index][ROB_IDX_BITS-1:0]]);
                    assign commit_macro_bank[port_index][lane] = macro_words[retirement_index[port_index][ROB_IDX_BITS-1:0]];
                end else begin : unused_rd
                    assign retirement_targets[port_index][lane] = '0;
                    assign commit_macro_bank[port_index][lane]  = 16'd0;
                end
            end
`ifndef SYNTHESIS
            // synthesis translate_off
            for (genvar row = 0; row < NR; row++) begin : monitor
                assign monitor_targets[lane][row] = retirement_target_t'(words[row]);
            end
            // synthesis translate_on
`endif
        end else begin : bram_tgt_stub
            for (genvar port_index = 0; port_index < 3; port_index++) begin : reads
                assign retirement_targets[port_index][lane] = '0;
                assign commit_macro_bank[port_index][lane]  = 16'd0;
            end
`ifndef SYNTHESIS
            // synthesis translate_off
            logic [$bits(retirement_target_t)-1:0] sim_words[NR];
            always_ff @(posedge clk) begin
                if (reset_n && install_valid[lane]) begin
                    sim_words[inst_slot[lane][ROB_IDX_BITS-1:0]] <= retirement_target_t'{
                        install_tag[lane],
                        install_metadata[lane].dest, install_metadata[lane].lane,
                        install_metadata[lane].op, install_metadata[lane].uip,
                        install_metadata[lane].fp};
                end
            end
            for (genvar row = 0; row < NR; row++) begin : monitor
                assign monitor_targets[lane][row] = retirement_target_t'(sim_words[row]);
            end
            // synthesis translate_on
`endif
        end
    end
    localparam int WRITER_BITS = $clog2(WB_LANES);
    // Each WB lane has one physical write port. Reads choose the latest bank
    // for this row; accepted simultaneous writes must address distinct rows.
    localparam int DATA_RESULT_BITS        = $bits(data_result_t);
    localparam int DATA_BANK1_BITS         = WB_LANE1_33BIT ? $bits(data_result33_t) : $bits(data_result_t);
    localparam int FP_HI_BITS              = $bits(fp_hi22_t);
    localparam int FP_HI_BANK1_BITS        = WB_LANE1_33BIT ? 1 : $bits(fp_hi22_t);
    localparam int FAST_FLAGS_BITS         = $bits(fast_flags_result_t);
    localparam int COMMIT_FLAGS_BITS       = $bits(commit_flags_result_t);
    localparam int COMMIT_FLAGS_BANK1_BITS = WB_LANE1_33BIT ? $bits(commit_flags_lane1_t) : $bits(commit_flags_result_t);
    localparam int COMMIT_FLAGS_BANK2_BITS = $bits(commit_flags_lane2_t);
    (* ram_style = "distributed" *) logic [DATA_RESULT_BITS-1:0]        data_bank0[NR], data_bank2[NR];
    (* ram_style = "distributed" *) logic [DATA_BANK1_BITS-1:0]         data_bank1[NR];
    (* ram_style = "distributed" *) logic [FP_HI_BITS-1:0]              fp_hi_bank0[NR], fp_hi_bank2[NR];
    (* ram_style = "distributed" *) logic [FP_HI_BANK1_BITS-1:0]        fp_hi_bank1[NR];
    (* ram_style = "distributed" *) logic [FAST_FLAGS_BITS-1:0]         fast_flags_bank0[NR], fast_flags_bank1[NR], fast_flags_bank2[NR];
    (* ram_style = "distributed" *) logic [COMMIT_FLAGS_BITS-1:0]       commit_flags_bank0[NR];
    (* ram_style = "distributed" *) logic [COMMIT_FLAGS_BANK1_BITS-1:0] commit_flags_bank1[NR];
    (* ram_style = "distributed" *) logic [COMMIT_FLAGS_BANK2_BITS-1:0] commit_flags_bank2[NR];
    (* ram_style = "distributed" *) logic [7:0] fault_bank0[NR], fault_bank1[NR], fault_bank2[NR], fault_bank3[NR];
    logic [WRITER_BITS-1:0] result_writer[NR];
    logic [1:0] fault_writer[NR];
    logic sta_wb_we;
    assign sta_wb_we = reset_n && sta_wb_accepted;
    result_t write_result[WB_LANES];
    data_result_t write_data_result[WB_LANES];
    fast_flags_result_t write_fast_flags[WB_LANES];
    commit_flags_result_t write_commit_flags[WB_LANES];
    (* max_fanout = 32 *) logic [5:0] wb_slot_idx[WB_LANES];
    (* max_fanout = 32 *) logic [WB_LANES-1:0] wb_we;
    for (genvar lane = 0; lane < WB_LANES; lane++) begin : wb_fanout_ctrl
        assign wb_slot_idx[lane] = rob_slot(wb_payload[lane].tag, tag_bias_q);
        assign wb_we[lane] = reset_n && wb_accepted[lane];
        assign write_data_result[lane] = '{
            data: write_result[lane].data,
            count_packet: write_result[lane].count_packet,
            device: write_result[lane].device
        };
        assign write_fast_flags[lane] = '{
            exec_flags: pack_execution_flags(write_result[lane].flags),
            flag_mask: write_result[lane].flag_mask,
            local_flags: write_result[lane].local_flags
        };
        assign write_commit_flags[lane] = '{
            flags: write_result[lane].flags[23:0],
            flag_mask: write_result[lane].flag_mask,
            local_flags: write_result[lane].local_flags,
            irq_shadow: write_result[lane].irq_shadow,
            suppressed: write_result[lane].suppressed
        };
    end

    function automatic uop_tag_t row_tag(input control_t control);
        return control.tag;
    endfunction
    function automatic rob_entry_t read_entry(input control_t control, input result_t result,
                                               input retirement_target_t target, input logic [7:0] fault_code,
                                               input uop_tag_t macro_code);
        rob_entry_t entry;
        entry = '0;
        entry.valid = control.valid;
        entry.done = control.done;
        entry.tag = control.valid ? target.tag : 16'd0;
        entry.macrotag = control.valid ? macro_code : 16'd0;
        entry.u = control.u;
        if (control.valid) begin
            entry.u.dest = target.dest;
            entry.u.lane = target.lane;
            entry.u.op = COMMIT_BRAM ? control.u.op : target.op;
            entry.u.uip = target.uip;
            entry.u.fp = target.fp;
        end
        entry.fault = fault_code;
        // STA (P3) and STD (P4) complete via status-only ROB ports without
        // writing result_bank0..2; STD carries FP exception/C1/suppress sideband.
        if (control.u.kind == U_STD) begin
            entry.flags      = result.flags;
            entry.suppressed = result.suppressed;
        end else if (control.u.kind != U_STA &&
                     !is_zero_exec_uop(control.u.kind, entry.u.op)) begin
            entry.data = result.data;
            entry.fp_hi = result.fp_hi;
            entry.flags = result.flags;
            entry.flag_mask = result.flag_mask;
            entry.local_flags = result.local_flags;
            entry.count_packet = result.count_packet;
            entry.device = result.device;
            entry.irq_shadow = result.irq_shadow;
            entry.suppressed = result.suppressed;
        end
        return entry;
    endfunction

    // US5627985 Fig. 4 / chapter 7 §7.5.1.1: allocation invalidates
    // results and installs retirement metadata; only accepted EU WB writes
    // result data. Uninitialized/stale payload is unreadable until done.
    // Shared control state: dynamic 3-bit status_q (valid/done/has_fault) stays resettable;
    // install-once meta_q (macrotag/retire_t) is resetless and CE-gated by 21L install.
    for (genvar row = 0; row < NR; row++) begin : storage
        always_ff @(posedge clk) begin
            if (!reset_n) status_q[row] <= '0;
            else status_q[row] <= status_d[row];
        end
        // 21L: install-once row identity/metadata and bank-writer selector.
        always_ff @(posedge clk) begin
            if (reset_n && row_install_we[row]) begin
                meta_q[row] <= inst_meta_in[row_install_lane[row]];
                retirement_writer[row] <= row_install_lane[row];
`ifndef SYNTHESIS
                meta_macro_q[row] <= install_macro[row_install_lane[row]];
`endif
            end
        end
`ifndef SYNTHESIS
        always_ff @(posedge clk) begin
            if (!reset_n) begin
                sim_tag_q[row] <= 16'd0;
                sim_fault_q[row] <= 8'd0;
            end else begin
                if (row_install_we[row]) sim_tag_q[row] <= install_tag[row_install_lane[row]];
                sim_fault_q[row] <= control_d[row].fault;
            end
        end
`endif
    end
    // 83: each bank has one synchronous write; no reset/allocation data writes.
    // Separate flat arrays avoid synthesizing a multidimensional array as one
    // multiple-write memory. This implementation serves the three full WB buses
    // plus the status-only STA fault bank.
    always_ff @(posedge clk) if (wb_we[0]) begin
        data_bank0[wb_slot_idx[0][ROB_IDX_BITS-1:0]] <= write_data_result[0];
        fp_hi_bank0[wb_slot_idx[0][ROB_IDX_BITS-1:0]] <= write_result[0].fp_hi;
        fast_flags_bank0[wb_slot_idx[0][ROB_IDX_BITS-1:0]] <= write_fast_flags[0];
`ifdef SYNTHESIS
        if (!COMMIT_BRAM)
`endif
        commit_flags_bank0[wb_slot_idx[0][ROB_IDX_BITS-1:0]] <= write_commit_flags[0];
        fault_bank0[wb_slot_idx[0][ROB_IDX_BITS-1:0]] <= wb_payload[0].fault;
`ifndef SYNTHESIS
        assert (write_result[0].flags[31:24] == 8'd0)
            else $fatal(1, "ROB WB lane 0 produced non-zero flags[31:24]=0x%02x", write_result[0].flags[31:24]);
`endif
    end
    // 83: the second physical bank has its own write address and enable.
    // When WB_LANE1_33BIT is set (dedicated Port-1 lane), data[63:33], fp_hi,
    // count_packet, device, irq_shadow, and non-exec EFLAGS bits are always 0.
    always_ff @(posedge clk) if (wb_we[1]) begin
        if (WB_LANE1_33BIT) begin
            data_bank1[wb_slot_idx[1][ROB_IDX_BITS-1:0]] <= DATA_BANK1_BITS'(data_result33_t'{
                data: write_result[1].data[32:0]
            });
`ifdef SYNTHESIS
            if (!COMMIT_BRAM)
`endif
            commit_flags_bank1[wb_slot_idx[1][ROB_IDX_BITS-1:0]] <= COMMIT_FLAGS_BANK1_BITS'(commit_flags_lane1_t'{
                exec_flags: write_fast_flags[1].exec_flags,
                flag_mask: write_result[1].flag_mask,
                local_flags: write_result[1].local_flags,
                suppressed: write_result[1].suppressed
            });
        end else begin
            data_bank1[wb_slot_idx[1][ROB_IDX_BITS-1:0]] <= DATA_BANK1_BITS'(write_data_result[1]);
            fp_hi_bank1[wb_slot_idx[1][ROB_IDX_BITS-1:0]] <= FP_HI_BANK1_BITS'(write_result[1].fp_hi);
`ifdef SYNTHESIS
            if (!COMMIT_BRAM)
`endif
            commit_flags_bank1[wb_slot_idx[1][ROB_IDX_BITS-1:0]] <= COMMIT_FLAGS_BANK1_BITS'(write_commit_flags[1]);
        end
        fast_flags_bank1[wb_slot_idx[1][ROB_IDX_BITS-1:0]] <= write_fast_flags[1];
        fault_bank1[wb_slot_idx[1][ROB_IDX_BITS-1:0]] <= wb_payload[1].fault;
`ifndef SYNTHESIS
        if (WB_LANE1_33BIT) begin
            assert (write_result[1].data[63:33] == 31'd0 && write_result[1].fp_hi == '0 &&
                    write_result[1].count_packet == '0 && !write_result[1].device &&
                    !write_result[1].irq_shadow &&
                    (write_result[1].flags & ~32'h0000_0ad5) == 32'd0)
                else $fatal(1, "ROB WB lane 1 violated WB_LANE1_33BIT invariant");
        end
`endif
    end
    // 83: the third physical bank has its own write address and enable (when WB_LANES == 3).
    // Lane 2 serves only Port-2 LOAD/IO/MEMORY completions (`flags` uses only `{15, 6:0}`).
    if (WB_LANES == 3) begin : wb_bank2_gen
        always_ff @(posedge clk) if (wb_we[2]) begin
            data_bank2[wb_slot_idx[2][ROB_IDX_BITS-1:0]] <= write_data_result[2];
            fp_hi_bank2[wb_slot_idx[2][ROB_IDX_BITS-1:0]] <= write_result[2].fp_hi;
            fast_flags_bank2[wb_slot_idx[2][ROB_IDX_BITS-1:0]] <= write_fast_flags[2];
`ifdef SYNTHESIS
            if (!COMMIT_BRAM)
`endif
            commit_flags_bank2[wb_slot_idx[2][ROB_IDX_BITS-1:0]] <= commit_flags_lane2_t'{
                flags_b15:   write_result[2].flags[15],
                flags_lo7:   write_result[2].flags[6:0],
                local_flags: write_result[2].local_flags,
                suppressed:  write_result[2].suppressed
            };
            fault_bank2[wb_slot_idx[2][ROB_IDX_BITS-1:0]] <= wb_payload[2].fault;
`ifndef SYNTHESIS
            assert ((write_result[2].flags & ~32'h0000_807f) == 32'd0 &&
                    write_result[2].flag_mask == 6'd0 && !write_result[2].irq_shadow)
                else $fatal(1, "ROB WB lane 2 violated narrow commit_flags_lane2_t invariant");
`endif
        end
    end
    // 83: dedicated STA fault bank and STD FP-status sideband (status-only completion ports).
    (* ram_style = "distributed" *) logic [16:0] std_fp_bank [0:NR-1];
    always_ff @(posedge clk) begin : std_sta_sideband_write
        if (sta_wb_we) fault_bank3[sta_slot_idx[ROB_IDX_BITS-1:0]] <= sta_wb_fault;
        if (std_wb_accepted) std_fp_bank[std_slot_idx[ROB_IDX_BITS-1:0]] <= {std_wb_suppressed, std_wb_fp_flags};
    end
    initial assert (WB_LANES == 2 || WB_LANES == 3) else $fatal(1, "ROB result banks require two or three WB lanes");
    // 83: selector and bank data change on the same edge. Invalid/uncompleted
    // control rows cannot expose the uninitialized selector or stale payload.
    for (genvar row = 0; row < NR; row++) begin : latest_writer
        always_ff @(posedge clk) begin
            if (wb_we[0] && wb_slot_idx[0] == 6'(row)) result_writer[row] <= WRITER_BITS'(0);
            if (wb_we[1] && wb_slot_idx[1] == 6'(row)) result_writer[row] <= WRITER_BITS'(1);
            if (WB_LANES == 3 && wb_we[(WB_LANES > 2) ? 2 : 0] && wb_slot_idx[(WB_LANES > 2) ? 2 : 0] == 6'(row))
                result_writer[row] <= WRITER_BITS'(2);
            if (wb_we[0] && wb_slot_idx[0] == 6'(row)) fault_writer[row] <= 2'd0;
            if (wb_we[1] && wb_slot_idx[1] == 6'(row)) fault_writer[row] <= 2'd1;
            if (WB_LANES == 3 && wb_we[(WB_LANES > 2) ? 2 : 0] && wb_slot_idx[(WB_LANES > 2) ? 2 : 0] == 6'(row))
                fault_writer[row] <= 2'd2;
            if (sta_wb_we && sta_slot_idx == 6'(row))  fault_writer[row] <= 2'd3;
        end
    end

    // 22H/92: asynchronous read preserves the source and retirement stage cuts.
    // Role-specific readers avoid instantiating unused flag/data LUTRAM ports.
    function automatic logic [7:0] read_fault_code(input logic [ROB_IDX_BITS-1:0] row_index);
        if (!status_q[row_index].valid || !status_q[row_index].has_fault) return 8'd0;
        case (fault_writer[row_index])
            2'd1:    return fault_bank1[row_index];
            2'd2:    return (WB_LANES == 3) ? fault_bank2[row_index] : fault_bank0[row_index];
            2'd3:    return fault_bank3[row_index];
            default: return fault_bank0[row_index];
        endcase
    endfunction
    function automatic data_result_t read_data_result(input logic [ROB_IDX_BITS-1:0] row_index);
        if (WB_LANES == 3 && result_writer[row_index] == WRITER_BITS'(2))
            return data_result_t'(data_bank2[row_index]);
        else if (result_writer[row_index] == WRITER_BITS'(1)) begin
            if (WB_LANE1_33BIT) begin
                data_result33_t d33;
                d33 = data_result33_t'(data_bank1[row_index]);
                return '{data: {31'd0, d33.data}, count_packet: '0, device: 1'b0};
            end else begin
                return data_result_t'(data_bank1[row_index]);
            end
        end else
            return data_result_t'(data_bank0[row_index]);
    endfunction
    function automatic fast_flags_result_t read_fast_flags_result(input logic [ROB_IDX_BITS-1:0] row_index);
        if (WB_LANES == 3 && result_writer[row_index] == WRITER_BITS'(2))
            return fast_flags_result_t'(fast_flags_bank2[row_index]);
        else if (result_writer[row_index] == WRITER_BITS'(1))
            return fast_flags_result_t'(fast_flags_bank1[row_index]);
        else
            return fast_flags_result_t'(fast_flags_bank0[row_index]);
    endfunction
    function automatic commit_flags_result_t read_commit_flags_result(input logic [ROB_IDX_BITS-1:0] row_index);
        if (WB_LANES == 3 && result_writer[row_index] == WRITER_BITS'(2)) begin
            commit_flags_lane2_t cf2;
            cf2 = commit_flags_lane2_t'(commit_flags_bank2[row_index]);
            return '{
                flags:       {8'd0, cf2.flags_b15, 8'd0, cf2.flags_lo7},
                flag_mask:   6'd0,
                local_flags: cf2.local_flags,
                irq_shadow:  1'b0,
                suppressed:  cf2.suppressed
            };
        end else if (result_writer[row_index] == WRITER_BITS'(1)) begin
            if (WB_LANE1_33BIT) begin
                commit_flags_lane1_t cf1;
                logic [31:0] cf1_unp;
                cf1 = commit_flags_lane1_t'(commit_flags_bank1[row_index]);
                cf1_unp = unpack_execution_flags(cf1.exec_flags);
                return '{
                    flags: cf1_unp[23:0],
                    flag_mask: cf1.flag_mask,
                    local_flags: cf1.local_flags,
                    irq_shadow: 1'b0,
                    suppressed: cf1.suppressed
                };
            end else begin
                return commit_flags_result_t'(commit_flags_bank1[row_index]);
            end
        end else
            return commit_flags_result_t'(commit_flags_bank0[row_index]);
    endfunction
    function automatic fp_hi22_t read_fp_hi_result(input logic [ROB_IDX_BITS-1:0] row_index);
        if (WB_LANES == 3 && result_writer[row_index] == WRITER_BITS'(2))
            return fp_hi22_t'(fp_hi_bank2[row_index]);
        else if (result_writer[row_index] == WRITER_BITS'(1))
            return WB_LANE1_33BIT ? fp_hi22_t'('0) : fp_hi22_t'(fp_hi_bank1[row_index]);
        else
            return fp_hi22_t'(fp_hi_bank0[row_index]);
    endfunction
    function automatic result_t read_result(input logic [ROB_IDX_BITS-1:0] row_index);
        data_result_t d;
        commit_flags_result_t cf;
        logic is_std;
        logic [16:0] std_fp;
        d = read_data_result(row_index);
        cf = read_commit_flags_result(row_index);
        is_std = (control_q[row_index].u.kind == U_STD);
        std_fp = std_fp_bank[row_index];
        return '{
            data: d.data, fp_hi: read_fp_hi_result(row_index),
            flags: is_std ? {16'd0, std_fp[15:0]} : {8'd0, cf.flags},
            flag_mask: is_std ? 6'd0 : cf.flag_mask,
            local_flags: cf.local_flags, count_packet: d.count_packet,
            device: d.device, irq_shadow: cf.irq_shadow,
            suppressed: is_std ? std_fp[16] : cf.suppressed
        };
    endfunction
    // 83: dedicated status-only ROB completion checks for STA (P3) and STD (P4).
    always_comb begin
        sta_wb_accepted = sta_wb_valid && owns(sta_wb_tag);
        std_wb_accepted = std_wb_valid && owns(std_wb_tag);
    end
    for (genvar lane = 0; lane < WB_LANES; lane++) begin : completion
        assign write_result[lane] = '{
            data: wb_payload[lane].data,
            fp_hi: wb_payload[lane].fp_hi,
            flags: wb_payload[lane].flags,
            flag_mask: (wb_payload[lane].fault == 0 &&
                        uop_mask_is_eflags(control_q[wb_slot_idx[lane][ROB_IDX_BITS-1:0]].u.kind)) ?
                wb_payload[lane].flag_mask & control_q[wb_slot_idx[lane][ROB_IDX_BITS-1:0]].u.mask : 6'd0,
            local_flags: (wb_payload[lane].fault == 0 || wb_payload[lane].fault == FAULT_FP_ASSIST) ?
                wb_payload[lane].local_flags : '0,
            count_packet: wb_payload[lane].fault == 0 ? wb_payload[lane].count_packet : '0,
            device: wb_payload[lane].device, irq_shadow: wb_payload[lane].irq_shadow,
            suppressed: wb_payload[lane].fault == 0 && wb_payload[lane].suppressed
        };
        // 83: a held WB candidate must observe ownership changes even when
        // its tag stays constant. Include the interval state in sensitivity.
        always_comb wb_accepted[lane] = wb_valid[lane] && owns(wb_payload[lane].tag);
    end
    // Full row views are for independent simulation monitors only. Hardware
    // reads the result memory by variable address, never all 32 words at once.
`ifndef SYNTHESIS
    // synthesis translate_off
    rob_entry_t entries_q[NR], entries_d[NR];
    result_t results_q[NR];
    for (genvar row = 0; row < NR; row++) begin : monitor_views
        // Simulation view: always_comb includes the function's memory inputs;
        // a constant-argument continuous call can stay stale in XSim.
        always_comb results_q[row] = read_result(ROB_IDX_BITS'(row));
        assign entries_q[row] = read_entry(control_q[row], results_q[row],
            monitor_targets[retirement_writer[row]][row], control_q[row].fault, control_q[row].macrotag);
        // Simulation view: preserve same-edge WB/install priorities independently
        // of the hardware's indexed retirement reads.
        always_comb begin
            result_t result;
            retirement_target_t target;
            result = results_q[row];
            target = monitor_targets[retirement_writer[row]][row];
            for (int lane = 0; lane < WB_LANES; lane++)
                if (wb_accepted[lane] && row == slot(wb_payload[lane].tag))
                    result = write_result[lane];
            for (int lane = 0; lane < LANES; lane++)
                if (install_valid[lane] && rob_add_wrap(install_cursor, 6'(lane)) == 6'(row))
                    target = '{install_tag[lane], install_metadata[lane].dest, install_metadata[lane].lane,
                        install_metadata[lane].op, install_metadata[lane].uip, install_metadata[lane].fp};
            entries_d[row] = read_entry(control_d[row], result, target, control_d[row].fault, control_d[row].macrotag);
        end
    end
    // synthesis translate_on
`endif
    logic [5:0] head_d, tail_d, bias_d;
    uop_tag_t head_identity, head_identity_d, installed_end_identity;
    (* max_fanout = 32 *) logic has_installed_q;
    (* max_fanout = 32 *) uop_tag_t oldest_tag_q;
    logic [5:0] used_d;
    logic [5:0] uninstalled, uninstalled_d;
    function automatic int slot(input uop_tag_t tag);
        return int'(rob_slot(tag, tag_bias));
    endfunction
    function automatic logic owns(input uop_tag_t tag);
        // Installed rows form a contiguous prefix of ordered reservations.
        // Tags cannot wrap in an epoch; compare every generation bit.
        return has_installed_q && tag >= head_identity && tag < installed_end_identity;
    endfunction
    for (genvar port_index = 0; port_index < READ_PORTS; port_index++) begin : reads
        if (!PORT_ACTIVE_MASK[port_index]) begin : inactive_read_port
            assign query[port_index] = '0;
        end else begin : active_read_port
        logic [ROB_IDX_BITS-1:0] row_index;
        logic live;
        assign row_index = ROB_IDX_BITS'(rob_slot(query_tag[port_index], tag_bias));
        // 22/32/83: a held query must observe install/release/clear changes.
        always_comb live = owns(query_tag[port_index]);
        // 32/83: general ownership queries never read the result banks.
        // Keep the physical data-port count explicit before RAM inference;
        // pruning unused full-result outputs later is too late for Vivado.
        always_comb begin
            query[port_index] = '{
                valid: live,
                done: control_q[row_index].done,
`ifdef SYNTHESIS
                macrotag: 16'd0,
`else
                macrotag: control_q[row_index].macrotag,
`endif
                kind: control_q[row_index].u.kind,
                mask: control_q[row_index].u.mask
            };
        end
        end
    end
    // 22H: indexed speculative data/flag reads. Keep full identity and fault qualification
    // local to each role's narrow LUTRAM bank; there is no combinational WB input.
    function automatic rob_source_t read_data_source(input uop_tag_t tag);
        logic [ROB_IDX_BITS-1:0] row_index;
        data_result_t result;
        row_index = ROB_IDX_BITS'(rob_slot(tag, tag_bias_q));
        result = read_data_result(row_index);
        return '{
            valid: owns(tag),
            done: status_q[row_index].done,
            tag: tag,
            data: result.data,
            fp_hi: read_fp_hi_result(row_index),
            flags: 32'd0,
            flag_mask: '0,
            local_flags: '0,
            count_packet: result.count_packet,
            fault: {7'd0, status_q[row_index].has_fault},
            device: result.device
        };
    endfunction

    function automatic operand_t register_operand(input read_source_t name,
        input logic [63:0] committed, input fp_hi22_t committed_fp, input rob_source_t producer);
        operand_t value;
        value = '0;
        if (name.imm) begin
            value.ready = 1; // RS supplies zero or the parallel AIMM value.
        end else if (name.name.rrf) begin
            value.ready = 1;
            value.data = committed;
            value.fp_hi = committed_fp;
        end else begin
            value.tag = name.name.address;
            if (producer.valid && producer.tag == name.name.address && producer.done && producer.fault == 0) begin
                value.ready = 1;
                value.data = producer.data;
                value.fp_hi = producer.fp_hi;
                value.device = producer.device;
            end
        end
        return value;
    endfunction

    for (genvar lane = 0; lane < SOURCE_LANES; lane++) begin : source_reads
        rob_source_t a, b;
        logic [ROB_IDX_BITS-1:0] flags_row_index;
        fast_flags_result_t flags_res;
        logic flags_live_done;
        assign rrf_a_address[lane] = source_request[lane].a.name.address[5:0];
        assign rrf_b_address[lane] = source_request[lane].b.name.address[5:0];
        // 22H: select ROB/RRF data, flags and count packets with their validity.
        always_comb begin
            // US5452426 Fig. 5: read the two files in parallel, then select
            // value/validity. RRF/immediate selection discards the ROB result;
            // it need not first select a dummy ROB address. The live-tag,
            // completion and fault checks still qualify every ROB consumer.
            a = read_data_source(source_request[lane].a.name.address);
            b = read_data_source(source_request[lane].b.name.address);
            flags_row_index = ROB_IDX_BITS'(rob_slot(source_request[lane].flags_tag, tag_bias_q));
            flags_res = read_fast_flags_result(flags_row_index);
            flags_live_done = owns(source_request[lane].flags_tag) &&
                status_q[flags_row_index].done && !status_q[flags_row_index].has_fault;
            source_response[lane] = '0;
            source_response[lane].a = register_operand(source_request[lane].a, rrf_a[lane], rrf_a_fp[lane], a);
            source_response[lane].b = register_operand(source_request[lane].b, rrf_b[lane], rrf_b_fp[lane], b);
            if (!source_request[lane].a.imm && source_response[lane].a.ready)
                source_response[lane].count_packet = source_request[lane].a.name.rrf ?
                    rrf_count_packet[lane] : a.count_packet;
            if (!source_request[lane].flags_in_rob) begin
                source_response[lane].f.ready = 1;
                source_response[lane].f.data = source_request[lane].flags_local ?
                    (source_request[lane].a.imm ? 7'd0 : {1'b0, rrf_local_flags[lane].value}) :
                    pack_execution_flags(rrf_flags);
                source_response[lane].f.flags_valid = source_request[lane].flags_local ?
                    (source_request[lane].a.imm ? 6'h3b : rrf_local_flags[lane].valid) : 6'h3f;
            end else begin
                source_response[lane].f.tag = source_request[lane].flags_tag;
                if (flags_live_done) begin
                    source_response[lane].f.ready = 1;
                    source_response[lane].f.data = source_request[lane].flags_local ?
                        {1'b0, flags_res.local_flags.value} : flags_res.exec_flags;
                    source_response[lane].f.flags_valid = source_request[lane].flags_local ?
                        flags_res.local_flags.valid : flags_res.flag_mask;
                end
            end
        end
    end
    // The bounded macro preflight needs sixteen consecutive status records,
    // not sixteen independent result-file read ports. Rotate the status ring
    // through shared fixed-wiring mux layers; lookahead never releases rows.
    // The P6 retirement status/data distinction is in US5721855 Fig. 16;
    // this wider status window is specific to our whole-macro commit policy.
    // 91: scan 2-bit {done, has_fault} status from the retirement pointer across a 16-uop window.
    // The full 8-bit fault codes live in distributed LUTRAM (`fault_bank0..3`) and are read only
    // for the 3 retirement preflight slots (`fault0_offset`, `+1`, `+2`) and 3 stage-92 commit slots.
    logic [NR-1:0][1:0] retirement_status[0:$clog2(NR)];
    for (genvar row = 0; row < NR; row++) begin : retirement_status_rows
        assign retirement_status[0][row] = {
            status_q[row].valid && status_q[row].done,
            status_q[row].valid && status_q[row].has_fault
        };
    end
    for (genvar stage = 0; stage < $clog2(NR); stage++) begin : retirement_rotation
        for (genvar row = 0; row < NR; row++) begin : rows
            assign retirement_status[stage+1][row] = retirement_base[stage] ?
                retirement_status[stage][(row+(1<<stage))%NR] : retirement_status[stage][row];
        end
    end
    for (genvar lane = 0; lane < 16; lane++) begin : retirement_reads
        assign retirement_done[lane] = retirement_status[$clog2(NR)][lane][1];
        assign retirement_has_fault[lane] = retirement_status[$clog2(NR)][lane][0];
`ifdef SYNTHESIS
        assign retirement_fault[lane] = 8'd0;
`else
        assign retirement_fault[lane] = sim_fault_q[ROB_IDX_BITS'(rob_add_wrap(retirement_base, 6'(lane)))];
`endif
    end
    // 91: indexed 8-bit fault code reads from fault_bank0..3 for active preflight macros.
    always_comb begin : retirement_fault_reads
        retirement_fault0 = read_fault_code(ROB_IDX_BITS'(rob_add_wrap(retirement_base, {2'd0, retirement_fault0_offset})));
        retirement_fault1 = (RETIRE_LANES >= 2) ? read_fault_code(ROB_IDX_BITS'(rob_add_wrap(retirement_base, 6'd1))) : 8'd0;
        retirement_fault2 = (RETIRE_LANES >= 3) ? read_fault_code(ROB_IDX_BITS'(rob_add_wrap(retirement_base, 6'd2))) : 8'd0;
    end
    assign oldest_macro_tag = oldest_macro_tag_q;
    // 91/93: ordered installation makes the installed interval authoritative.
    // Pre-registered oldest_tag_q removes `used != uninstalled` from Stage-93 event paths.
    assign oldest_tag = oldest_tag_q;
    for (genvar s_lane = 0; s_lane < 3; s_lane++) begin : stream_lookahead
        if (s_lane < RETIRE_LANES) begin : active_slane
            logic [ROB_IDX_BITS-1:0] s_row;
            assign s_row = ROB_IDX_BITS'(rob_add_wrap(retirement_base, 6'(s_lane)));
            assign retirement_stream_valid_vec[s_lane] =
                owns(retirement_tag + uop_tag_t'(s_lane)) && status_q[s_row].valid;
            assign retirement_stream_eom_vec[s_lane] = control_q[s_row].u.eom;
            assign retirement_stream_exclusive_vec[s_lane] =
                control_q[s_row].u.kind inside {U_BR, U_MICROBRANCH, U_SEG, U_SYSTEM, U_STOP, U_FLAGS} ||
                control_q[s_row].u.eom;
            assign retirement_stream_fl3_vec[s_lane] = control_q[s_row].u.flow_fl3;
        end else begin : unused_slane
            assign retirement_stream_valid_vec[s_lane]     = 1'b0;
            assign retirement_stream_eom_vec[s_lane]       = 1'b0;
            assign retirement_stream_exclusive_vec[s_lane] = 1'b0;
            assign retirement_stream_fl3_vec[s_lane]       = 1'b0;
        end
    end
    assign retirement_stream_valid = retirement_stream_valid_vec[0];
    assign retirement_eom = retirement_stream_eom_vec[0];
    // 92: commit_entry0..2 reads from distributed LUTRAM banks (COMMIT_BRAM=0) or
    // synchronous SDP BRAM commit mirrors (COMMIT_BRAM=1, A3: drops 3 read ports off
    // data_bank0..2/fp_hi_bank0..2/macro_words and moves commit_flags+target out of LUTRAM).
    generate
        if (!COMMIT_BRAM) begin : gen_commit_lutram
            logic unused_cm_bram_en;
            assign unused_cm_bram_en = commit_bram_en;
            always_comb begin : read_commit_entries
                commit_entry0 = read_entry(control_q[retirement_index[0][ROB_IDX_BITS-1:0]], read_result(retirement_index[0][ROB_IDX_BITS-1:0]),
                    retirement_targets[0][retirement_writer[retirement_index[0][ROB_IDX_BITS-1:0]]], read_fault_code(retirement_index[0][ROB_IDX_BITS-1:0]),
                    commit_macro_bank[0][retirement_writer[retirement_index[0][ROB_IDX_BITS-1:0]]]);
                commit_entry1 = (RETIRE_LANES >= 2) ? read_entry(control_q[retirement_index[1][ROB_IDX_BITS-1:0]], read_result(retirement_index[1][ROB_IDX_BITS-1:0]),
                    retirement_targets[1][retirement_writer[retirement_index[1][ROB_IDX_BITS-1:0]]], read_fault_code(retirement_index[1][ROB_IDX_BITS-1:0]),
                    commit_macro_bank[1][retirement_writer[retirement_index[1][ROB_IDX_BITS-1:0]]]) : '0;
                commit_entry2 = (RETIRE_LANES >= 3) ? read_entry(control_q[retirement_index[2][ROB_IDX_BITS-1:0]], read_result(retirement_index[2][ROB_IDX_BITS-1:0]),
                    retirement_targets[2][retirement_writer[retirement_index[2][ROB_IDX_BITS-1:0]]], read_fault_code(retirement_index[2][ROB_IDX_BITS-1:0]),
                    commit_macro_bank[2][retirement_writer[retirement_index[2][ROB_IDX_BITS-1:0]]]) : '0;
            end
        end else begin : gen_commit_bram
            localparam int CM_WB0_W = DATA_RESULT_BITS + FP_HI_BITS + COMMIT_FLAGS_BITS;
            localparam int CM_WB1_W = WB_LANE1_33BIT ? (DATA_BANK1_BITS + COMMIT_FLAGS_BANK1_BITS)
                                                     : (DATA_RESULT_BITS + FP_HI_BITS + COMMIT_FLAGS_BITS);
            localparam int CM_WB2_W = DATA_RESULT_BITS + FP_HI_BITS + COMMIT_FLAGS_BANK2_BITS;
            localparam int CM_TGT_W = $bits(retirement_target_t) + 16;

            wire [CM_WB0_W-1:0] cm_wb0_din = {write_data_result[0], write_result[0].fp_hi, write_commit_flags[0]};
            wire [CM_WB1_W-1:0] cm_wb1_din = WB_LANE1_33BIT ?
                CM_WB1_W'({data_result33_t'{data: write_result[1].data[32:0]},
                           commit_flags_lane1_t'{
                               exec_flags:  write_fast_flags[1].exec_flags,
                               flag_mask:   write_result[1].flag_mask,
                               local_flags: write_result[1].local_flags,
                               suppressed:  write_result[1].suppressed
                           }}) :
                CM_WB1_W'({write_data_result[1], write_result[1].fp_hi, write_commit_flags[1]});
            wire [CM_WB2_W-1:0] cm_wb2_din = (WB_LANES == 3) ?
                {write_data_result[(WB_LANES > 2) ? 2 : 0],
                 write_result[(WB_LANES > 2) ? 2 : 0].fp_hi,
                 commit_flags_lane2_t'{
                     flags_b15:   write_result[(WB_LANES > 2) ? 2 : 0].flags[15],
                     flags_lo7:   write_result[(WB_LANES > 2) ? 2 : 0].flags[6:0],
                     local_flags: write_result[(WB_LANES > 2) ? 2 : 0].local_flags,
                     suppressed:  write_result[(WB_LANES > 2) ? 2 : 0].suppressed
                 }} : '0;
            logic [CM_TGT_W-1:0] cm_tgt_din[LANES];
            for (genvar lane = 0; lane < LANES; lane++) begin : pack_cm_tgt_din
                assign cm_tgt_din[lane] = {
                    install_macro[lane],
                    retirement_target_t'{
                        install_tag[lane],
                        install_metadata[lane].dest, install_metadata[lane].lane,
                        install_metadata[lane].op, install_metadata[lane].uip,
                        install_metadata[lane].fp
                    }
                };
            end

            rob_entry_t cm_bram_entry[3];
            for (genvar p = 0; p < 3; p++) begin : cm_port
                if (p < RETIRE_LANES) begin : active_cm_port
                    logic [CM_WB0_W-1:0] wb0_dout;
                    logic [CM_WB1_W-1:0] wb1_dout;
                    logic [CM_WB2_W-1:0] wb2_dout;
                    logic [CM_TGT_W-1:0] tgt_dout[LANES];
                    logic [ROB_IDX_BITS-1:0] raddr_p;
                    assign raddr_p = retirement_index[p][ROB_IDX_BITS-1:0];

                    sdp_ram #(.WIDTH(CM_WB0_W), .ADDR_BITS(ROB_IDX_BITS), .STYLE("block")) u_cm_wb0 (
                        .clk, .write_enable(wb_we[0]), .write_address(wb_slot_idx[0][ROB_IDX_BITS-1:0]),
                        .write_data(cm_wb0_din), .read_enable(commit_bram_en), .read_address(raddr_p), .read_data(wb0_dout));
                    sdp_ram #(.WIDTH(CM_WB1_W), .ADDR_BITS(ROB_IDX_BITS), .STYLE("block")) u_cm_wb1 (
                        .clk, .write_enable(wb_we[1]), .write_address(wb_slot_idx[1][ROB_IDX_BITS-1:0]),
                        .write_data(cm_wb1_din), .read_enable(commit_bram_en), .read_address(raddr_p), .read_data(wb1_dout));
                    if (WB_LANES == 3) begin : cm_wb2_en
                        sdp_ram #(.WIDTH(CM_WB2_W), .ADDR_BITS(ROB_IDX_BITS), .STYLE("block")) u_cm_wb2 (
                            .clk, .write_enable(wb_we[2]), .write_address(wb_slot_idx[2][ROB_IDX_BITS-1:0]),
                            .write_data(cm_wb2_din), .read_enable(commit_bram_en), .read_address(raddr_p), .read_data(wb2_dout));
                    end else begin : cm_wb2_off
                        assign wb2_dout = '0;
                    end
                    for (genvar lane = 0; lane < LANES; lane++) begin : cm_tgt_lane
                        sdp_ram #(.WIDTH(CM_TGT_W), .ADDR_BITS(ROB_IDX_BITS), .STYLE("block")) u_cm_tgt (
                            .clk, .write_enable(reset_n && install_valid[lane]),
                            .write_address(inst_slot[lane][ROB_IDX_BITS-1:0]),
                            .write_data(cm_tgt_din[lane]), .read_enable(commit_bram_en),
                            .read_address(raddr_p), .read_data(tgt_dout[lane]));
                    end

                    // 92: register small per-port sideband alongside synchronous BRAM reads.
                    // Pre-register `cm_is_std_q` / `cm_has_result_q` (`!is_zero_exec_uop`) so
                    // Stage-93 commit payloads do not traverse a 5-level `is_zero_exec_uop` cone.
                    logic                       cm_valid_q, cm_done_q, cm_is_std_q, cm_has_result_q;
                    retire_t                    cm_meta_u_q;
                    logic [WRITER_BITS-1:0]     cm_rwriter_q;
                    logic [INSTALL_WRITER_BITS-1:0] cm_twriter_q;
                    logic [7:0]                 cm_fault_q;
                    logic [16:0]                cm_stdfp_q;
                    always_ff @(posedge clk) begin : cm_port_sideband
                        if (!reset_n) begin
                            cm_valid_q      <= 1'b0;
                            cm_done_q       <= 1'b0;
                            cm_is_std_q     <= 1'b0;
                            cm_has_result_q <= 1'b0;
                            cm_meta_u_q     <= '0;
                            cm_rwriter_q    <= '0;
                            cm_twriter_q    <= '0;
                            cm_fault_q      <= 8'd0;
                            cm_stdfp_q      <= 17'd0;
                        end else if (commit_bram_en) begin
                            cm_valid_q      <= status_q[raddr_p].valid;
                            cm_done_q       <= status_q[raddr_p].done;
                            cm_is_std_q     <= (meta_q[raddr_p].u.kind == U_STD);
                            cm_has_result_q <= (meta_q[raddr_p].u.kind != U_STD) &&
                                               (meta_q[raddr_p].u.kind != U_STA) &&
                                               !is_zero_exec_uop(meta_q[raddr_p].u.kind, meta_q[raddr_p].u.op);
                            cm_meta_u_q     <= meta_q[raddr_p].u;
                            cm_rwriter_q    <= result_writer[raddr_p];
                            cm_twriter_q    <= retirement_writer[raddr_p];
                            cm_fault_q      <= read_fault_code(raddr_p);
                            cm_stdfp_q      <= std_fp_bank[raddr_p];
                        end
                    end

                    // 92: unpack each WB BRAM word statically (avoids width/latch warnings).
                    data_result_t         wb0_d_s, wb1_d_s, wb2_d_s;
                    fp_hi22_t             wb0_fp_s, wb1_fp_s, wb2_fp_s;
                    commit_flags_result_t wb0_cf_s, wb1_cf_s, wb2_cf_s;
                    assign {wb0_d_s, wb0_fp_s, wb0_cf_s} = wb0_dout;
                    if (WB_LANE1_33BIT) begin : gen_unpack_wb1_33
                        data_result33_t      wb1_d33;
                        commit_flags_lane1_t wb1_cf1;
                        logic [31:0]         wb1_cf1_unp;
                        assign {wb1_d33, wb1_cf1} = wb1_dout;
                        assign wb1_cf1_unp = unpack_execution_flags(wb1_cf1.exec_flags);
                        assign wb1_d_s     = '{data: {31'd0, wb1_d33.data}, count_packet: '0, device: 1'b0};
                        assign wb1_fp_s    = fp_hi22_t'('0);
                        assign wb1_cf_s    = '{
                            flags:       wb1_cf1_unp[23:0],
                            flag_mask:   wb1_cf1.flag_mask,
                            local_flags: wb1_cf1.local_flags,
                            irq_shadow:  1'b0,
                            suppressed:  wb1_cf1.suppressed
                        };
                    end else begin : gen_unpack_wb1_full
                        assign {wb1_d_s, wb1_fp_s, wb1_cf_s} = wb1_dout;
                    end
                    if (WB_LANES == 3) begin : gen_unpack_wb2
                        commit_flags_lane2_t wb2_cf2;
                        assign {wb2_d_s, wb2_fp_s, wb2_cf2} = wb2_dout;
                        assign wb2_cf_s = '{
                            flags:       {8'd0, wb2_cf2.flags_b15, 8'd0, wb2_cf2.flags_lo7},
                            flag_mask:   6'd0,
                            local_flags: wb2_cf2.local_flags,
                            irq_shadow:  1'b0,
                            suppressed:  wb2_cf2.suppressed
                        };
                    end else begin : gen_unpack_wb2_off
                        assign wb2_d_s  = '0;
                        assign wb2_fp_s = '0;
                        assign wb2_cf_s = '0;
                    end

                    // 92: select unpacked BRAM bank into commit_entry[p] using registered
                    // `cm_is_std_q` / `cm_has_result_q` (avoids 5-level `is_zero_exec_uop` after FF).
                    always_comb begin : unpack_cm_bram
                        data_result_t         d_s;
                        fp_hi22_t             fp_s;
                        commit_flags_result_t cf_s;
                        retirement_target_t   t_s;
                        uop_tag_t             m_s;
                        logic [CM_TGT_W-1:0]  tw;
                        rob_entry_t           e_s;
                        tw  = tgt_dout[cm_twriter_q];
                        m_s = tw[CM_TGT_W-1 -: 16];
                        t_s = retirement_target_t'(tw[$bits(retirement_target_t)-1:0]);
                        if (WB_LANES == 3 && cm_rwriter_q == WRITER_BITS'(2)) begin
                            d_s  = wb2_d_s;
                            fp_s = wb2_fp_s;
                            cf_s = wb2_cf_s;
                        end else if (cm_rwriter_q == WRITER_BITS'(1)) begin
                            d_s  = wb1_d_s;
                            fp_s = wb1_fp_s;
                            cf_s = wb1_cf_s;
                        end else begin
                            d_s  = wb0_d_s;
                            fp_s = wb0_fp_s;
                            cf_s = wb0_cf_s;
                        end
                        e_s          = '0;
                        e_s.valid    = cm_valid_q;
                        e_s.done     = cm_done_q;
                        e_s.tag      = cm_valid_q ? t_s.tag : 16'd0;
                        e_s.macrotag = cm_valid_q ? m_s : 16'd0;
                        e_s.u        = cm_meta_u_q;
                        if (cm_valid_q) begin
                            e_s.u.dest = t_s.dest;
                            e_s.u.lane = t_s.lane;
                            e_s.u.op   = cm_meta_u_q.op;
                            e_s.u.uip  = t_s.uip;
                            e_s.u.fp   = t_s.fp;
                        end
                        e_s.fault = cm_fault_q;
                        if (cm_is_std_q) begin
                            e_s.flags      = {16'd0, cm_stdfp_q[15:0]};
                            e_s.suppressed = cm_stdfp_q[16];
                        end else if (cm_has_result_q) begin
                            e_s.data         = d_s.data;
                            e_s.fp_hi        = fp_s;
                            e_s.flags        = {8'd0, cf_s.flags};
                            e_s.flag_mask    = cf_s.flag_mask;
                            e_s.local_flags  = cf_s.local_flags;
                            e_s.count_packet = d_s.count_packet;
                            e_s.device       = d_s.device;
                            e_s.irq_shadow   = cf_s.irq_shadow;
                            e_s.suppressed   = cf_s.suppressed;
                        end
                        cm_bram_entry[p] = e_s;
                    end
                end else begin : unused_cm_port
                    assign cm_bram_entry[p] = '0;
                end
            end
            assign commit_entry0 = cm_bram_entry[0];
            assign commit_entry1 = cm_bram_entry[1];
            assign commit_entry2 = cm_bram_entry[2];
        end
    endgenerate
    // Shared circular-interval prefix mask for `head` (40 constant 6-bit compares = 40 LUT6s),
    // reused by release invalidation and memory/STA older-row observations without 80x rob_sub_wrap.
    logic [NR-1:0] ge_head_vec;
    for (genvar row = 0; row < NR; row++) begin : head_ge_mask
        assign ge_head_vec[row] = (6'(row) >= head);
    end
    logic     oldest_fault_valid_q, oldest_fault_valid_d;
    uop_tag_t oldest_fault_tag_q,   oldest_fault_tag_d;
    // 83/93: track minimum faulting uop tag in ROB so ANY_OLDER_FAULT checks
    // collapse from a 40-row circular interval scan to a single 16-bit compare.
    always_comb begin : calc_oldest_fault_d
        oldest_fault_valid_d = oldest_fault_valid_q;
        oldest_fault_tag_d   = oldest_fault_tag_q;
        for (int lane = 0; lane < WB_LANES; lane++) begin
            if (wb_accepted[lane] && wb_payload[lane].fault != 8'd0) begin
                if (!oldest_fault_valid_d || wb_payload[lane].tag < oldest_fault_tag_d) begin
                    oldest_fault_valid_d = 1'b1;
                    oldest_fault_tag_d   = wb_payload[lane].tag;
                end
            end
        end
        if (sta_wb_accepted && sta_wb_fault != 8'd0) begin
            if (!oldest_fault_valid_d || sta_wb_tag < oldest_fault_tag_d) begin
                oldest_fault_valid_d = 1'b1;
                oldest_fault_tag_d   = sta_wb_tag;
            end
        end
        if (clear || restart_identity) begin
            oldest_fault_valid_d = 1'b0;
            oldest_fault_tag_d   = 16'd0;
        end
    end
    assign oldest_fault_valid_next = oldest_fault_valid_d;
    assign oldest_fault_tag_next   = oldest_fault_tag_d;
    assign oldest_fault_tag_out    = oldest_fault_tag_q;
    // 83/93: register oldest faulting ROB tag.
    always_ff @(posedge clk) begin : oldest_fault_reg
        if (!reset_n) begin
            oldest_fault_valid_q <= 1'b0;
            oldest_fault_tag_q   <= 16'd0;
        end else begin
            oldest_fault_valid_q <= oldest_fault_valid_d;
            oldest_fault_tag_q   <= oldest_fault_tag_d;
        end
    end

    // Execution/recovery observations of resident state; independent of 21/22.
    // Compare 6-bit ROB-ring circular interval masks and reduce per-row vectors with
    // balanced OR trees (2 LUT levels instead of a 10-level linear daisy chain).
    always_comb begin : observations
        logic [NR-1:0] mem_older_vec, sta_older_vec, any_inc_vec;
        logic mem_older_block, sta_older_block, any_incomplete;
        logic mem_older_all, mem_older_none, sta_older_all, sta_older_none;
        logic [5:0] mem_req_off, sta_req_off, mem_end, sta_end;
        logic mem_wrap, sta_wrap;
        uop_tag_t mem_diff, sta_diff;
        mem_older_vec = '0;
        sta_older_vec = '0;
        any_inc_vec   = '0;
        older_pending_load = 0;
        older_pending_divide = 0;
        mem_diff       = memory_req_tag - head_identity;
        sta_diff       = sta_req_tag - head_identity;
        mem_older_all  = has_installed_q && (memory_req_tag >= installed_end_identity);
        mem_older_none = !has_installed_q || (memory_req_tag <= head_identity);
        mem_req_off    = mem_diff[5:0];
        mem_end        = rob_add_wrap(head, mem_req_off);
        mem_wrap       = ({1'b0, head} + {1'b0, mem_req_off}) >= 7'(NR);
        sta_older_all  = has_installed_q && (sta_req_tag >= installed_end_identity);
        sta_older_none = !has_installed_q || (sta_req_tag <= head_identity);
        sta_req_off    = sta_diff[5:0];
        sta_end        = rob_add_wrap(head, sta_req_off);
        sta_wrap       = ({1'b0, head} + {1'b0, sta_req_off}) >= 7'(NR);
        for (int row = 0; row < NR; row++) begin
            logic mem_in_iv, sta_in_iv, older_than_mem, older_than_sta, row_blocks;
            mem_in_iv      = mem_wrap ? (ge_head_vec[row] || 6'(row) < mem_end) :
                                        (ge_head_vec[row] && 6'(row) < mem_end);
            sta_in_iv      = sta_wrap ? (ge_head_vec[row] || 6'(row) < sta_end) :
                                        (ge_head_vec[row] && 6'(row) < sta_end);
            older_than_mem = mem_older_all || (!mem_older_none && mem_in_iv);
            older_than_sta = sta_older_all || (!sta_older_none && sta_in_iv);
            any_inc_vec[row]   = status_q[row].valid && !status_q[row].done &&
                (control_q[row].u.kind != U_STD);
            row_blocks         = status_q[row].valid &&
                (status_q[row].has_fault || (!status_q[row].done && control_q[row].u.kind != U_STD));
            mem_older_vec[row] = older_than_mem && row_blocks;
            sta_older_vec[row] = older_than_sta && row_blocks;
`ifndef SYNTHESIS
            for (int lane = 0; lane < WB_LANES; lane++) begin
                if (control_q[row].valid && row_tag(control_q[row]) < wb_payload[lane].tag && !control_q[row].done) begin
                    if (control_q[row].u.kind == U_LD) older_pending_load[lane] = 1;
                    if (control_q[row].u.kind == U_DIV) older_pending_divide[lane] = 1;
                end
            end
            if (control_q[row].valid && row_tag(control_q[row]) < sta_wb_tag && !control_q[row].done) begin
                if (control_q[row].u.kind == U_LD) older_pending_load[WB_LANES] = 1;
                if (control_q[row].u.kind == U_DIV) older_pending_divide[WB_LANES] = 1;
            end
            if (control_q[row].valid && row_tag(control_q[row]) < std_wb_tag && !control_q[row].done) begin
                if (control_q[row].u.kind == U_LD) older_pending_load[WB_LANES + 1] = 1;
                if (control_q[row].u.kind == U_DIV) older_pending_divide[WB_LANES + 1] = 1;
            end
`endif
        end
        // Any older faulting uop guarantees retirement traps and flushes younger macros.
        memory_macro_fault = oldest_fault_valid_q && (oldest_fault_tag_q < memory_req_tag);
        sta_macro_fault    = SHARED_AGU ? memory_macro_fault :
                             (oldest_fault_valid_q && (oldest_fault_tag_q < sta_req_tag));
        any_incomplete     = |any_inc_vec;
        mem_older_block    = |mem_older_vec;
        sta_older_block    = |sta_older_vec;
        memory_nonspec = has_installed_q && (memory_macro_tag == oldest_macro_tag) && !mem_older_block;
        sta_nonspec    = SHARED_AGU ? memory_nonspec :
                         (has_installed_q && (sta_macro_tag == oldest_macro_tag) && !sta_older_block);
        // Once a resident uop faults under replay_serialize, younger dependent
        // uops in the same macro intentionally stay unready in RS (producer
        // fault != 0); release exec_idle so the remaining uops can close the
        // macro in macro_table and let stage 93 retire the fault.
        exec_idle      = (uninstalled == 6'd0) && (!any_incomplete || oldest_fault_valid_q);
        any_fault_out  = oldest_fault_valid_q;
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !clear) begin
        logic ref_any, ref_mem, ref_sta;
        ref_any = 1'b0;
        ref_mem = 1'b0;
        ref_sta = 1'b0;
        for (int r = 0; r < NR; r++) begin
            if (status_q[r].valid && status_q[r].has_fault) begin
                ref_any = 1'b1;
                if (control_q[r].tag < memory_req_tag) ref_mem = 1'b1;
                if (control_q[r].tag < sta_req_tag)    ref_sta = 1'b1;
            end
        end
        assert (oldest_fault_valid_q == ref_any &&
                memory_macro_fault == ref_mem &&
                sta_macro_fault == ref_sta)
            else $fatal(1, "oldest_fault_tag_q (%b/%h) diverged from ROB rows (any=%b mem=%b/%b sta=%b/%b)",
                        oldest_fault_valid_q, oldest_fault_tag_q, ref_any,
                        memory_macro_fault, ref_mem, sta_macro_fault, ref_sta);
    end
`endif
    // Shared control next state: WB, STA/STD completion, release, 21L installation, then clear.
    always_comb begin : transactions
        logic [5:0] rel_end;
        logic rel_wrap;
        control_d = control_q;
        status_d = status_q;
        row_install_we = '0;
        row_install_lane = '{default: '0};
        head_d = head;
        tail_d = tail;
        used_d = used;
        bias_d = tag_bias;
        install_cursor_d = install_cursor;
        uninstalled_d = uninstalled;
        rel_end  = rob_add_wrap(head, 6'(release_count));
        rel_wrap = ({1'b0, head} + {2'd0, release_count}) >= 7'(NR);
        // Credit reservation moves cursors only. The accepted rename installs one
        // record, so metadata is not selected through sixteen allocation lanes.
        for (int row = 0; row < NR; row++) begin
            logic rel_in_range;
            rel_in_range = rel_wrap ? (ge_head_vec[row] || 6'(row) < rel_end) :
                                      (ge_head_vec[row] && 6'(row) < rel_end);
            for (int lane = 0; lane < WB_LANES; lane++) begin
                if (wb_accepted[lane] && 6'(row) == wb_slot_idx[lane]) begin
                    status_d[row].done = 1;
                    status_d[row].has_fault = (wb_payload[lane].fault != 8'd0);
                    status_d[row].suppressed = write_result[lane].suppressed;
                    control_d[row].fault = wb_payload[lane].fault;
                end
            end
            if (sta_wb_accepted && 6'(row) == sta_slot_idx) begin
                status_d[row].done = 1;
                status_d[row].has_fault = (sta_wb_fault != 8'd0);
                status_d[row].suppressed = 1'b0;
                control_d[row].fault = sta_wb_fault;
            end
            if (std_wb_accepted && 6'(row) == std_slot_idx) begin
                status_d[row].done = 1;
                status_d[row].has_fault = 1'b0;
                status_d[row].suppressed = std_wb_suppressed;
                control_d[row].fault = 8'd0;
            end
            if (release_valid && rel_in_range) status_d[row].valid = 0;
            for (int lane = 0; lane < LANES; lane++) begin
                if (install_valid[lane] && 6'(row) == inst_slot[lane]) begin
                    status_d[row].valid = 1;
                    status_d[row].done = is_zero_exec_uop(install_metadata[lane].kind,
                                                          install_metadata[lane].op);
                    status_d[row].has_fault = 1'b0;
                    status_d[row].suppressed = 1'b0;
                    control_d[row].fault = 8'd0;
                    row_install_we[row] = 1'b1;
                    row_install_lane[row] = INSTALL_WRITER_BITS'(lane);
                    control_d[row].tag = install_tag[lane];
                    control_d[row].macrotag = install_macro[lane];
                    control_d[row].u = inst_meta_in[lane].u;
                end
            end
            if (clear) status_d[row].valid = 0;
            control_d[row].valid = status_d[row].valid;
            control_d[row].done  = status_d[row].done;
        end
        if (release_valid) begin
            head_d = rob_add_wrap(head, 6'(release_count));
            used_d = used - 6'(release_count);
        end
        if (reserve_valid) begin
            tail_d = rob_add_wrap(tail, 6'(reserve_count));
            used_d = used_d + 6'(reserve_count);
            uninstalled_d = uninstalled_d + 6'(reserve_count);
        end
        if (|install_valid) begin
            install_cursor_d = rob_add_wrap(install_cursor, 6'($countones(install_valid)));
            uninstalled_d = uninstalled_d - 6'($countones(install_valid));
        end
        if (restart_identity) bias_d = rob_sub_wrap(tail, 6'd1);
        if (clear) begin
            head_d = tail_d;
            used_d = 0;
            install_cursor_d = tail_d;
            uninstalled_d = 0;
        end
    end
    // 91/93: full retirement identity advances with the physical head. Tags
    // are consecutive within a reservation epoch; an empty reservation seeds
    // the next run, including after clear or identity restart. Compute
    // `has_installed_next` directly from `|install_valid` and registered
    // `used`/`uninstalled` so late `reserve_count -> used_d -> uninstalled_d`
    // never drives `oldest_tag_q/R`.
    logic has_installed_next;
    always_comb begin : calc_head_identity_d
        if (clear || restart_identity) begin
            head_identity_d    = 16'd0;
            has_installed_next = 1'b0;
        end else begin
            if (reserve_valid && (used == 0 || (release_valid && used == 6'(release_count))))
                head_identity_d = reserve_tag;
            else if (release_valid) head_identity_d = head_identity + uop_tag_t'(release_count);
            else head_identity_d = head_identity;

            if (|install_valid)
                has_installed_next = 1'b1;
            else if (release_valid && ((used - uninstalled) <= 6'(release_count)))
                has_installed_next = 1'b0;
            else
                has_installed_next = has_installed_q;
        end
    end
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            head_identity   <= 16'd0;
            has_installed_q <= 1'b0;
            oldest_tag_q    <= 16'd0;
        end else begin
            head_identity   <= head_identity_d;
            has_installed_q <= has_installed_next;
            oldest_tag_q    <= has_installed_next ? head_identity_d : 16'd0;
        end
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n) begin
        assert (has_installed_next == (used_d != uninstalled_d))
            else $fatal(1, "has_installed_next=%b diverged from (used_d=%0d != uninstalled_d=%0d)",
                        has_installed_next, used_d, uninstalled_d);
    end
`endif

    // 21L: installation advances the exclusive end of the live identity
    // interval. Reserved but uninstalled rows remain outside it. This is an
    // authored optimization of z86's full-tag scheme; retain the independent
    // per-row generations required for age/retirement and proof monitors.
    always_ff @(posedge clk) begin
        if (!reset_n || clear || restart_identity) installed_end_identity <= 0;
        else begin
            for (int lane = 0; lane < LANES; lane++) begin
                if (install_valid[lane]) installed_end_identity <= install_tag[lane] + uop_tag_t'(1);
            end
        end
    end

`ifndef SYNTHESIS
    // 21/91/93 proof: compare interval membership with independently stored
    // row validity/generation, including the reserved but uninstalled tail.
    always_ff @(posedge clk) begin
        if (reset_n) begin
            assert ((oldest_tag != 0) == (used != 0 && control_q[head[ROB_IDX_BITS-1:0]].valid))
                else $fatal(1, "ROB installed interval disagrees with head validity");
        end
        if (reset_n && used != uninstalled) begin
            assert (installed_end_identity - head_identity == uop_tag_t'(used) - uop_tag_t'(uninstalled))
                else $fatal(1, "ROB live identity interval has a hole");
            for (int offset = 0; offset < NR; offset++) begin
                uop_tag_t tag;
                logic [ROB_IDX_BITS-1:0] tag_idx;
                tag = head_identity + uop_tag_t'(offset);
                tag_idx = ROB_IDX_BITS'(rob_slot(tag, tag_bias));
                assert (owns(tag) == (control_q[tag_idx].valid &&
                        control_q[tag_idx].tag == tag))
                    else $fatal(1, "ROB range and row ownership disagree");
            end
            for (int row = 0; row < NR; row++) begin
                if (control_q[row].valid) begin
                    logic [5:0] r_off, m_off, s_off;
                    logic m_old, s_old;
                    uop_tag_t m_diff_s, s_diff_s;
                    m_diff_s = memory_req_tag - head_identity;
                    s_diff_s = sta_req_tag - head_identity;
                    r_off = rob_sub_wrap(6'(row), head);
                    m_off = m_diff_s[5:0];
                    s_off = s_diff_s[5:0];
                    m_old = (memory_req_tag >= installed_end_identity) ||
                            (!(memory_req_tag <= head_identity) && r_off < m_off);
                    s_old = (sta_req_tag >= installed_end_identity) ||
                            (!(sta_req_tag <= head_identity) && r_off < s_off);
                    assert (m_old == (row_tag(control_q[row]) < memory_req_tag) &&
                            s_old == (row_tag(control_q[row]) < sta_req_tag))
                        else $fatal(1, "ROB 6-bit offset age check diverged from 16-bit tag compare");
                end
            end
        end
    end
`endif

    // 21 reservation/install and 91/93 ordered release/restart ownership.
    // 21L/93: precompute next oldest_macro_tag from `head_next_noclear` and same-cycle
    // installs, keeping `reserve_valid -> tail_d -> head_d` (and Stage-20 allocation)
    // completely off `oldest_macro_tag_q` while `clear` forces zero directly.
    always_comb begin : calc_oldest_macro_tag_d
        logic head_next_valid;
        uop_tag_t head_next_macro;
        head_next_valid = (used != (release_valid ? 6'(release_count) : 6'd0)) &&
            status_q[head_next_noclear_c[ROB_IDX_BITS-1:0]].valid;
        head_next_macro = oldest_macro_bank[retirement_writer[head_next_noclear_c[ROB_IDX_BITS-1:0]]];
        for (int lane = 0; lane < LANES; lane++) begin
            if (install_valid[lane] && inst_slot[lane] == head_next_noclear_c) begin
                head_next_valid = 1'b1;
                head_next_macro = install_macro[lane];
            end
        end
        oldest_macro_tag_d = (!clear && head_next_valid) ? head_next_macro : 16'd0;
    end

    // Shared control pointers and occupancy: 21 reserve/install, 93 release, recovery clear.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            head <= 0;
            head_rep_q <= 0;
            oldest_macro_tag_q <= 16'd0;
            tail <= 0;
            used <= 0;
            tag_bias_q <= 6'(NR - 1);
            install_cursor <= 0;
            uninstalled <= 0;
        end else begin
`ifndef SYNTHESIS
            if (used != 0 && control_q[head[ROB_IDX_BITS-1:0]].valid)
                assert (head_identity == row_tag(control_q[head[ROB_IDX_BITS-1:0]]))
                    else $fatal(1, "ROB retirement identity diverged from live head");
            assert (oldest_macro_tag_q == ((used != 0 && control_q[head[ROB_IDX_BITS-1:0]].valid) ? control_q[head[ROB_IDX_BITS-1:0]].macrotag : 16'd0))
                else $fatal(1, "Pre-registered oldest_macro_tag_q diverged from control_q[head]");
`endif
            head <= head_d;
            head_rep_q <= head_d;
            oldest_macro_tag_q <= oldest_macro_tag_d;
            tail <= tail_d;
            used <= used_d;
            tag_bias_q <= bias_d;
            install_cursor <= install_cursor_d;
            uninstalled <= uninstalled_d;
`ifndef SYNTHESIS
            assert (int'(used_d) <= NR)
            else $fatal(1, "ROB occupancy");
            if (reserve_valid && !clear) begin
                assert (reserve_count != 0 && reserve_count <= 16 && slot(reserve_tag) == int'(tail))
                else $fatal(1, "ROB allocation identity/count");
            end
            if (release_valid && !clear)
                assert (release_count != 0 && release_count <= 16 && 6'(release_count) <= used)
                else $fatal(1, "ROB release count");
            if (restart_identity)
                assert (used == 0)
                else $fatal(1, "ROB identity restart while occupied");
            if (!clear) begin
                assert (((install_valid + 1'b1) & install_valid) == '0 &&
                        $countones(install_valid) <= int'(uninstalled) + (reserve_valid ? int'(reserve_count) : 0))
                    else $fatal(1, "ROB install lacks an ordered reservation prefix");
                for (int lane = 0; lane < LANES; lane++) begin
                    if (install_valid[lane]) begin
                        assert (slot(install_tag[lane]) == int'(rob_add_wrap(install_cursor, 6'(lane))))
                            else $fatal(1, "ROB install identity is not consecutive");
                        assert (!control_q[ROB_IDX_BITS'(rob_slot(install_tag[lane], tag_bias))].valid ||
                                (release_valid && rob_sub_wrap(rob_slot(install_tag[lane], tag_bias), head) < 6'(release_count)))
                            else $fatal(1, "ROB install overwrites live owner");
                    end
                end
            end
            assert (uninstalled_d <= used_d)
            else $fatal(1, "ROB uninstalled credits exceed occupancy");
            for (int lane = 0; lane < WB_LANES; lane++) begin
                for (int older = 0; older < lane; older++)
                    assert (!(wb_accepted[lane] && wb_accepted[older]) ||
                            wb_payload[lane].tag != wb_payload[older].tag)
                        else $fatal(1, "Two completion lanes write the same ROB owner");
                assert (!(wb_accepted[lane] && sta_wb_accepted) ||
                        wb_payload[lane].tag != sta_wb_tag)
                    else $fatal(1, "WB lane and STA write the same ROB owner");
                assert (!(wb_accepted[lane] && std_wb_accepted) ||
                        wb_payload[lane].tag != std_wb_tag)
                    else $fatal(1, "WB lane and STD write the same ROB owner");
            end
            assert (!(sta_wb_accepted && std_wb_accepted) || sta_wb_tag != std_wb_tag)
                else $fatal(1, "STA and STD write the same ROB owner");
`endif
        end
    end
endmodule
