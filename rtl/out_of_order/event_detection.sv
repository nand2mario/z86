// ROB event detection: US5721855 Fig. 16 block 1640, stage 93.
// A retiring µop with a recorded fault, a software-event marker, a
// mispredicted branch inside the retiring macro, or a serial far control
// transfer produces the RO nuke/clear that discards younger work, and a
// fault/software event is signalled to the MS through event_control (Shen &
// Lipasti §7.5.1.1; US5586278 Figs. 3A–4B). recovery (the JEU cutoff) and
// event_control (MS/INTA sequencing) are sibling owners in rob.sv.
//
// Signal map: "Retire event" → queued_fault (registered scanner head) and
// software_marker; "RO Clear/RO Nuke" → clear; "Event signalling" →
// fault_request/software_request/requested_vector to event_control; redirect →
// the RO clear that also restarts fetch at ip_calculation's next_ip.
// Registers (halted, faulted, fault_vector, debug trap, TF and REP flag
// snapshot) follow retire_commit's edge qualifiers in the original order.
module event_detection
    import z86_pkg::*;
#(
    parameter int NR           = z86_pkg::NR,
    parameter int RENAME_LANES = z86_pkg::RENAME_LANES
) (
    input  logic                clk,
    input  logic                reset_n,
    input  logic                init_valid,
    input  logic                diagnostic_events,
    input  logic                single_step,
    input  logic [31:0]         architectural_flags,
    input  logic                next_tf,

    // Event control state for this edge.
    input  logic                event_running,
    input  logic                event_software,
    input  logic                event_hold,
    input  logic                event_flush,
    input  logic                taking_debug,

    // Retirement head and fault capture (retirement control 1620).
    input  logic [4:0]          commit_left,
    input  logic                queued_valid,
    input  macro_descriptor_t   queued_macro,
    input  uop_tag_t            queued_tag,
    input  logic [4:0]          queued_count,
    input  logic [7:0]          queued_fault,
    input  logic                fault_ready,
    input  macro_descriptor_t   oldest,
    input  uop_tag_t            oldest_tag,
    input  uop_tag_t            oldest_macro_tag,
    input  macro_descriptor_t   context_macro,
    input  retirement_payload_t payload0,
    input  retirement_payload_t payload1,
    input  retirement_payload_t payload2,
    input  logic                accept1,
    input  logic                accept2,
    input  logic                same_macro1,
    input  logic                same_macro2,
    input  logic                software_marker,
    input  logic                stop_retired,
    input  logic                checkpoint,
    input  logic                checkpoint_continue_in,
    input  logic                eom,
    input  logic                finish_ready,
    input  logic                pair_ok,
    input  logic                pair_macro,
    input  logic                triple_ok = 1'b0,
    input  logic                triple_macro = 1'b0,
    input  logic                branch_in_macro,
    input  logic                micro_br_in_macro = 1'b0,
    input  logic                younger_has_recovery,
    input  logic                branch_in_younger,
    input  logic                younger2_has_recovery = 1'b0,
    input  logic                branch_in_younger2 = 1'b0,
    input  logic                publish,
    input  logic                retire_accept,
    input  logic                retire_publish,
    input  logic                context_start,

    // Debug-shadow, BTF, execute-BP, watchpoint, and STA-fault tracking.
    input  logic                debug_shadow,
    input  logic                debug_shadow_requested,
    input  logic                debug_shadow_result,
    input  logic                debugctl_btf,
    input  logic                altdr6_bt_armed,
    input  logic                event_entry_btf,
    input  logic                rep_in_progress,
    input  logic                sig_e7_retired,
    input  logic                post_commit_active,
    input  logic                post_e7_edge,
    input  logic                task_commit_edge,
    input  logic [31:0]         dr0,
    input  logic [31:0]         dr1,
    input  logic [31:0]         dr2,
    input  logic [31:0]         dr3,
    input  logic [31:0]         dr7,
    input  logic [31:0]         cs_base,
    input  logic [31:0]         init_ip,
    input  logic [31:0]         committed_ip,
    input  logic [31:0]         retirement_redirect_pc,
    input  logic [31:0]         fault_checkpoint_ip,
    input  logic                rob_restart,
    input  logic [5:0]          rob_tail,
    input  logic [5:0]          rob_bias,
    input  logic [RENAME_LANES-1:0] rs_insert_valid,
    input  logic                recovery_active,
    input  uop_tag_t            recovery_cutoff,
    input  logic                memory_wp_we,
    input  uop_tag_t            memory_wp_tag,
    input  logic [3:0]          memory_wp_hits,
    input  logic                sta_wp_we,
    input  uop_tag_t            sta_wp_tag,
    input  logic [3:0]          sta_wp_hits,
    input  logic                sta_err_we,
    input  uop_tag_t            sta_err_tag,
    input  logic [15:0]         sta_err_code,
    input  logic [31:0]         sta_err_cr2,
    input  logic [5:0]          retire_wp_slot0,
    input  logic [5:0]          retire_wp_slot1,
    input  logic [5:0]          retire_wp_slot2,
    input  logic [3:0]          queued_fault_offset,
    input  rob_entry_t          fault_commit_entry,

    // Decisions for this edge.
    output logic                retirement_enabled,
    output logic                inst_bp_fault,
    output logic                fault_event,
    output logic                fault_request,
    output logic                assist_request,
    output logic                replay_request,
    output logic                software_request,
    output logic [7:0]          requested_vector,
    output logic [4:0]          software_length,
    output logic [4:0]          assist_length,
    output logic                clear,
    output logic                micro_clear,
    output logic                redirect,
    output logic                segment_discard,
    output logic                restore_repeat_flags,
    output logic [31:0]         repeat_flags,
    output logic                publish_prefix,

    // Event state.
    output logic                halted,
    output logic                faulted,
    output logic [7:0]          fault_vector,
    output logic                debug_trap,
    output logic [15:0]         debug_trap_conditions,
    output logic [15:0]         captured_fault_error,
    output logic                hw_db_we,
    output logic [15:0]         hw_db_conditions,
    output logic                hw_cr2_we,
    output logic [31:0]         hw_cr2_data,
    output logic                tf_active,
    output logic                fe_sync_pending
);
    localparam int ROB_IDX_BITS = $clog2(NR);

    logic fault_ready_local, inst_bp_ready;
    logic instruction_tf, instruction_btf, instruction_tf_loaded;
    logic repeat_flags_saved, repeat_comparing, macro_flags_loaded;
    logic [31:0] repeat_flags_q, macro_flags_q;
    logic fe_sync_now, fe_sync_seen_q;
    logic branch_taken_seen_q, branch_taken_now;
    logic [3:0] macro_wp_hits_q, delayed_wp_hits_q, step_wp_hits;

    logic [31:0] dr_arr[4];
    logic [3:0]  enabled_wp_mask, fetch_inst_bp_hits_q;
    logic [3:0]  next_bp_enabled, next_bp_hits_c;
    logic [3:0]  wp_hits_q[NR];
    logic        sta_fault_valid_q;
    uop_tag_t    sta_fault_tag_q;
    logic [15:0] sta_fault_error_q, active_fault_error, captured_fault_error_q;
    logic [31:0] sta_fault_cr2_q, active_fault_cr2;
    logic [3:0]  retire_wp_hits0, retire_wp_hits1, retire_wp_hits2;

    assign dr_arr[0] = dr0;
    assign dr_arr[1] = dr1;
    assign dr_arr[2] = dr2;
    assign dr_arr[3] = dr3;
    assign enabled_wp_mask = {|dr7[7:6], |dr7[5:4], |dr7[3:2], |dr7[1:0]};

    // 93: mux next committed IP first, compute one shared `(cs_base + next_ip_c)`
    // linear address, and compare against `dr_arr[0..3]` (replaces 4x32b subtractors
    // + 16x32b comparators while keeping `fetch_inst_bp_hits_q` registered at 0 CARRY8).
    always_comb begin : precompute_next_inst_bp
        logic [31:0] next_ip_c, next_lin_c;
        if (init_valid)
            next_ip_c = init_ip;
        else if (retire_publish)
            next_ip_c = retirement_redirect_pc;
        else if (fault_event && (post_commit_active || post_e7_edge || task_commit_edge))
            next_ip_c = fault_checkpoint_ip;
        else
            next_ip_c = committed_ip;
        next_lin_c = cs_base + next_ip_c;
        for (int idx = 0; idx < 4; idx++) begin
            next_bp_enabled[idx] = (dr7[2*idx +: 2] != 2'b00) && (dr7[16 + 4*idx +: 4] == 4'b0000);
            next_bp_hits_c[idx]  = next_bp_enabled[idx] && (next_lin_c == dr_arr[idx]);
        end
    end
    always_ff @(posedge clk) begin : latch_inst_bp_hits
        if (!reset_n)
            fetch_inst_bp_hits_q <= 4'd0;
        else
            fetch_inst_bp_hits_q <= next_bp_hits_c;
    end
`ifndef SYNTHESIS
    // Simulation check: registered `fetch_inst_bp_hits_q` agrees with combinational `cs_base + committed_ip == DRx`.
    always_ff @(posedge clk) if (reset_n && !init_valid && inst_bp_fault) begin
        for (int idx = 0; idx < 4; idx++) begin
            logic ref_hit;
            ref_hit = (dr7[2*idx +: 2] != 2'b00) && (dr7[16 + 4*idx +: 4] == 4'b0000) &&
                ((cs_base + committed_ip) == dr_arr[idx]);
            assert (fetch_inst_bp_hits_q[idx] == ref_hit)
                else $fatal(1, "Registered CS-relative instruction breakpoint diverged from linear CS:EIP");
        end
    end
`endif

    // 41 -> 42: 1-cycle pipeline registers on AGU/MOB watchpoint & STA-fault sidebands
    // (consumed only at Stage-93 retirement, >= 3 cycles after Stage 41; severs
    // `agu/address_generation -> rob/wp_hits_q` families).
    logic                      mem_wp_we_q, sta_wp_we_q, sta_err_we_q;
    (* extract_reset = "no" *) uop_tag_t    mem_wp_tag_q, sta_wp_tag_q, sta_err_tag_q;
    (* extract_reset = "no" *) logic [3:0]  mem_wp_hits_q, sta_wp_hits_q;
    (* extract_reset = "no" *) logic [15:0] sta_err_code_q;
    (* extract_reset = "no" *) logic [31:0] sta_err_cr2_q;

    // 21 install, 42 AGU watchpoint/STA-fault capture, 93 clear: per-ROB-slot watchpoint hits and oldest STA fault info.
    always_ff @(posedge clk) begin : track_wp_and_sta_fault
        if (!reset_n || init_valid || clear || rob_restart) begin
            wp_hits_q         <= '{default: '0};
            sta_fault_valid_q <= 1'b0;
            sta_fault_tag_q   <= '0;
            sta_fault_error_q <= 16'd0;
            sta_fault_cr2_q   <= 32'd0;
            mem_wp_we_q       <= 1'b0;
            sta_wp_we_q       <= 1'b0;
            sta_err_we_q      <= 1'b0;
        end else begin
            logic sta_fault_live, mem_wp_live, sta_wp_live, sta_err_live;
            sta_fault_live = sta_fault_valid_q && (!recovery_active || sta_fault_tag_q <= recovery_cutoff);
            mem_wp_live    = mem_wp_we_q  && (!recovery_active || mem_wp_tag_q  <= recovery_cutoff);
            sta_wp_live    = sta_wp_we_q  && (!recovery_active || sta_wp_tag_q  <= recovery_cutoff);
            sta_err_live   = sta_err_we_q && (!recovery_active || sta_err_tag_q <= recovery_cutoff);

            mem_wp_we_q  <= memory_wp_we && (memory_wp_hits != 4'd0);
            sta_wp_we_q  <= sta_wp_we    && (sta_wp_hits    != 4'd0);
            sta_err_we_q <= sta_err_we;
            if (memory_wp_we) begin
                mem_wp_tag_q  <= memory_wp_tag;
                mem_wp_hits_q <= memory_wp_hits;
            end
            if (sta_wp_we) begin
                sta_wp_tag_q  <= sta_wp_tag;
                sta_wp_hits_q <= sta_wp_hits;
            end
            if (sta_err_we) begin
                sta_err_tag_q  <= sta_err_tag;
                sta_err_code_q <= sta_err_code;
                sta_err_cr2_q  <= sta_err_cr2;
            end

            for (int lane = 0; lane < RENAME_LANES; lane++) begin
                if (rs_insert_valid[lane]) begin
                    wp_hits_q[ROB_IDX_BITS'(rob_add_wrap(rob_tail, 6'(lane)))] <= 4'd0;
                end
            end
            if (mem_wp_live) begin
                wp_hits_q[ROB_IDX_BITS'(rob_slot(mem_wp_tag_q, rob_bias))] <=
                    wp_hits_q[ROB_IDX_BITS'(rob_slot(mem_wp_tag_q, rob_bias))] | mem_wp_hits_q;
            end
            if (sta_wp_live) begin
                wp_hits_q[ROB_IDX_BITS'(rob_slot(sta_wp_tag_q, rob_bias))] <=
                    wp_hits_q[ROB_IDX_BITS'(rob_slot(sta_wp_tag_q, rob_bias))] | sta_wp_hits_q;
            end
            if (sta_err_live && (!sta_fault_live || sta_err_tag_q < sta_fault_tag_q)) begin
                sta_fault_valid_q <= 1'b1;
                sta_fault_tag_q   <= sta_err_tag_q;
                sta_fault_error_q <= sta_err_code_q;
                sta_fault_cr2_q   <= sta_err_cr2_q;
            end else if (sta_fault_valid_q && !sta_fault_live) begin
                sta_fault_valid_q <= 1'b0;
            end
        end
    end

    assign retire_wp_hits0 = wp_hits_q[retire_wp_slot0[ROB_IDX_BITS-1:0]];
    assign retire_wp_hits1 = wp_hits_q[retire_wp_slot1[ROB_IDX_BITS-1:0]];
    assign retire_wp_hits2 = wp_hits_q[retire_wp_slot2[ROB_IDX_BITS-1:0]];

    // 93: select 16-bit architectural error code and 32-bit CR2 for faulting ROB entry.
    always_comb begin : select_fault_error
        uop_tag_t fault_tag;
        fault_tag = queued_tag + uop_tag_t'(queued_fault_offset);
        active_fault_error = 16'd0;
        active_fault_cr2   = 32'd0;
        if (inst_bp_fault) begin
            active_fault_error = 16'd0;
        end else if (sta_fault_valid_q && sta_fault_tag_q == fault_tag &&
                     fault_commit_entry.u.kind == U_STA) begin
            active_fault_error = sta_fault_error_q;
            active_fault_cr2   = sta_fault_cr2_q;
        end else if ((fault_commit_entry.u.kind inside {U_SEG, U_LD, U_EA}) ||
                     (fault_commit_entry.u.kind == U_CHECK_ADDR && fault_commit_entry.u.op != 5'd1) ||
                     (fault_commit_entry.u.kind == U_SYSTEM && fault_commit_entry.u.op == SYSTEM_SIGEVENT) ||
                     (fault_commit_entry.u.kind == U_BAD && fault_commit_entry.u.op[4])) begin
            active_fault_error = fault_commit_entry.data[15:0];
            active_fault_cr2   = fault_commit_entry.data[63:32];
        end
    end
    // 93: latch fault error code on fault_event; #DF escalation forces error code 0.
    always_ff @(posedge clk) begin : latch_fault_error
        if (!reset_n || init_valid)
            captured_fault_error_q <= 16'd0;
        else if (fault_event)
            captured_fault_error_q <= active_fault_error;
    end
`ifndef SYNTHESIS
    // Simulation check: a faulting U_STA must always have its matching error/CR2 retained in sta_fault_*_q.
    always_ff @(posedge clk) if (reset_n && !init_valid && fault_event && !inst_bp_fault &&
                                 fault_commit_entry.u.kind == U_STA) begin
        uop_tag_t expected_sta_tag;
        expected_sta_tag = queued_tag + uop_tag_t'(queued_fault_offset);
        assert (sta_fault_valid_q && sta_fault_tag_q == expected_sta_tag)
            else $fatal(1, "ROB U_STA fault missing matching sta_fault tag (valid=%0d latched=%0d expected=%0d fault=%0d)",
                        sta_fault_valid_q, sta_fault_tag_q, expected_sta_tag, queued_fault);
    end
`endif
    assign captured_fault_error = captured_fault_error_q;
    assign hw_db_we             = (inst_bp_fault && fault_request) || taking_debug;
    assign hw_db_conditions     = inst_bp_fault ? {12'd0, fetch_inst_bp_hits_q} : debug_trap_conditions;
    assign hw_cr2_we            = fault_event && !inst_bp_fault && (queued_fault == FAULT_PF);
    assign hw_cr2_data          = active_fault_cr2;

    assign fe_sync_now = payload0.u.kind == U_SYSTEM &&
        payload0.u.op inside {SYSTEM_FE_SYNC, SYSTEM_SET_NEXT_IP};
    assign tf_active = architectural_flags[8] || (instruction_tf_loaded && instruction_tf);
    assign fe_sync_pending = fe_sync_seen_q || fe_sync_now;
    assign branch_taken_now = sig_e7_retired ||
        (payload0.u.kind == U_BR && payload0.data[32]) ||
        (accept1 && same_macro1 && payload1.u.kind == U_BR && payload1.data[32]) ||
        (accept2 && same_macro2 && payload2.u.kind == U_BR && payload2.data[32]);
    assign step_wp_hits = retire_wp_hits0 |
        ((accept1 && same_macro1) ? retire_wp_hits1 : 4'd0) |
        ((accept2 && same_macro2) ? retire_wp_hits2 : 4'd0);

    // 93: qualify the held retirement transaction before applying the local
    // event decision. Keep event_flush out of the payload/count/tag cones;
    // it cancels the accepted prefix and dominates clear on this same edge.
    assign retirement_enabled = !init_valid && !faulted && !event_hold;
    assign inst_bp_ready = !halted && commit_left == 0 && !rep_in_progress &&
        !architectural_flags[16] && !debug_shadow && !event_running &&
        fetch_inst_bp_hits_q != 4'd0 &&
        queued_valid && oldest_tag != 0 && queued_macro.valid &&
        queued_tag == oldest_tag &&
        (queued_macro.streaming ? queued_count >= 5'd1 :
            (queued_macro.closed && queued_count == queued_macro.count));
    assign inst_bp_fault = retirement_enabled && !event_flush && inst_bp_ready;
    // 93: stage 92 already captured the checked fault context. Qualify it
    // against the registered ROB head identity.
    assign fault_ready_local = !halted &&
        commit_left == 0 && queued_valid && fault_ready &&
        oldest_tag != 0 && queued_macro.valid &&
        queued_tag == oldest_tag &&
        (queued_macro.streaming ? queued_count == 5'd1 :
            queued_macro.closed && queued_count == queued_macro.count) &&
        queued_fault != 0;
    assign assist_request = retirement_enabled && !event_flush && !inst_bp_ready && fault_ready_local &&
        (queued_fault inside {FAULT_ASSIST, FAULT_DESC_ASSIST, FAULT_FP_ASSIST});
    assign replay_request = retirement_enabled && !event_flush && !inst_bp_ready && fault_ready_local &&
        (queued_fault == FAULT_REPLAY);
    assign fault_event = retirement_enabled && !event_flush &&
        (inst_bp_ready || (fault_ready_local && !(queued_fault inside {FAULT_ASSIST, FAULT_DESC_ASSIST, FAULT_FP_ASSIST, FAULT_REPLAY})));
    assign fault_request = fault_event && !diagnostic_events && (inst_bp_ready || queued_fault != 255);
    assign software_request = retirement_enabled && !event_flush && software_marker;
    assign requested_vector = software_request ? payload0.data[7:0] :
        inst_bp_ready ? 8'd1 :
        (queued_fault inside {FAULT_ASSIST, FAULT_DESC_ASSIST, FAULT_FP_ASSIST}) ? queued_fault : (queued_fault - 8'd1);
    assign software_length = context_macro.length;
    assign assist_length = queued_macro.length;
    // 93 -> speculative owners: async clear must not traverse acceptance,
    // pairing and finish before returning to this OR. Cross-macro pairing is
    // inhibited while `recovery_active`, so `pair_ok`/`triple_ok` never feed `clear`.
    // US5729728 ROClear (`micro_clear`): squashes wrong-path micro-uops inside an
    // active streaming macro while preserving committed prefix state and MAR/MS.
    assign clear = event_flush || (retirement_enabled &&
        (inst_bp_ready || fault_ready_local || software_marker ||
         (finish_ready && (branch_in_macro || micro_br_in_macro ||
             ((!context_macro.streaming || eom) && (fe_sync_seen_q || fe_sync_now))))));
    assign micro_clear = !event_flush && retirement_enabled &&
        !inst_bp_ready && !fault_ready_local && !software_marker &&
        finish_ready && micro_br_in_macro && !branch_in_macro &&
        !((!context_macro.streaming || eom) && (fe_sync_seen_q || fe_sync_now));
    // Redirect remains for mispredicts, FE_SYNC/SET_NEXT_IP, and serial far control.
    assign redirect = publish && (branch_in_macro || fe_sync_seen_q || (retire_accept && fe_sync_now) ||
        (context_macro.serial && context_macro.branch) ||
        (pair_macro && queued_macro.serial && queued_macro.branch));
    assign segment_discard = event_flush ||
        (retirement_enabled && (inst_bp_ready ||
                                (fault_ready_local && !(queued_fault inside {FAULT_ASSIST, FAULT_FP_ASSIST})) ||
                                software_marker));
    assign restore_repeat_flags = (fault_event || replay_request) && !inst_bp_ready && !post_commit_active &&
        ((repeat_flags_saved && repeat_comparing) ||
         (macro_flags_loaded && !(queued_macro.streaming && queued_macro.string_bytes != 3'd0)));
    assign repeat_flags = (repeat_flags_saved && repeat_comparing) ? repeat_flags_q : macro_flags_q;
    assign publish_prefix = fault_event && !inst_bp_ready && queued_macro.fault_prefix && queued_fault == 8'd13;

    // 93: halt/fault state, debug trap/conditions, TF/BTF sample and REP flag snapshot.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            halted <= 0;
            faulted <= 0;
            fault_vector <= 0;
            debug_trap <= 0;
            debug_trap_conditions <= 16'd0;
            instruction_tf <= 0;
            instruction_btf <= 0;
            instruction_tf_loaded <= 0;
            repeat_flags_saved <= 0;
            repeat_comparing <= 0;
            repeat_flags_q <= 0;
            macro_flags_loaded <= 0;
            macro_flags_q <= 0;
            fe_sync_seen_q <= 0;
            branch_taken_seen_q <= 0;
            macro_wp_hits_q <= 4'd0;
            delayed_wp_hits_q <= 4'd0;
        end else begin
            // Hold a pending boundary #DB trap until event_control actually accepts it
            // (`taking_debug`) so a concurrent `smc_busy` / senior-store wait cannot drop it.
            if (taking_debug || diagnostic_events || debug_shadow)
                debug_trap <= 0;
            if (event_flush || software_request || assist_request || replay_request) begin
                halted <= 0;
                instruction_tf_loaded <= 0;
                fe_sync_seen_q <= 0;
                branch_taken_seen_q <= 0;
                macro_wp_hits_q <= 4'd0;
                if (replay_request) macro_flags_loaded <= 0;
                if (event_flush || software_request) delayed_wp_hits_q <= 4'd0;
            end else if (fault_event) begin
                assert (inst_bp_ready || queued_macro.tag == oldest_macro_tag)
                    else $fatal(1, "Captured fault changed ROB macro ownership");
                assert (oldest.valid && oldest.tag == queued_macro.tag &&
                    (oldest.streaming || (oldest.closed && oldest.count == queued_count)))
                    else $fatal(1, "Captured fault lost its reserved macro context");
                faulted <= !fault_request;
                fault_vector <= inst_bp_ready ? 8'd1 :
                    (queued_fault == 255 ? 8'd255 : queued_fault - 8'd1);
                instruction_tf_loaded <= 0;
                fe_sync_seen_q <= 0;
                macro_flags_loaded <= 0;
                branch_taken_seen_q <= 0;
                macro_wp_hits_q <= 4'd0;
                delayed_wp_hits_q <= 4'd0;
            end
            if (retire_accept) begin
                automatic logic start_tf, start_btf, stepping, tf_cond, bt_cond;
                automatic logic [3:0] comb_wp, ready_wp;
                start_tf = instruction_tf_loaded ? instruction_tf : architectural_flags[8];
                start_btf = instruction_tf_loaded ? instruction_btf : debugctl_btf;
                stepping = start_tf && !start_btf;
                comb_wp = macro_wp_hits_q | step_wp_hits;
                if (fe_sync_now) fe_sync_seen_q <= 1;
                if (branch_taken_now) branch_taken_seen_q <= 1;
                macro_wp_hits_q <= comb_wp;
                if ((payload0.u.kind == U_SYSTEM && payload0.u.op == SYSTEM_ELEMENT_BEGIN ||
                     context_macro.rep_compare != 2'd0) && !repeat_flags_saved) begin
                    repeat_flags_saved <= 1;
                    repeat_flags_q <= architectural_flags;
                end
                if (!macro_flags_loaded) begin
                    macro_flags_loaded <= 1;
                    macro_flags_q <= architectural_flags;
                end
                if (!instruction_tf_loaded) begin
                    instruction_tf <= architectural_flags[8];
                    instruction_btf <= debugctl_btf;
                    instruction_tf_loaded <= 1;
                end
                if (checkpoint) begin
                    repeat_comparing <= context_macro.rep_compare != 2'd0;
                    ready_wp = (delayed_wp_hits_q | comb_wp) & enabled_wp_mask;
                    if (checkpoint_continue_in) begin
                        delayed_wp_hits_q <= 4'd0;
                        if (!debug_shadow && !event_running &&
                            (stepping || ready_wp != 4'd0)) begin
                            debug_trap <= 1'b1;
                            debug_trap_conditions <= {1'b0, stepping, 10'd0, ready_wp};
                        end
                    end else begin
                        delayed_wp_hits_q <= delayed_wp_hits_q | comb_wp;
                    end
                    macro_wp_hits_q <= 4'd0;
                end
                if (stop_retired) halted <= 1;
                if (retire_publish) begin
                    fe_sync_seen_q <= 0;
                    macro_flags_loaded <= 0;
                    branch_taken_seen_q <= 0;
                    macro_wp_hits_q <= 4'd0;
                    delayed_wp_hits_q <= 4'd0;
                    ready_wp = (!event_running && !debug_shadow_requested && !debug_shadow_result) ?
                        ((delayed_wp_hits_q | comb_wp) & enabled_wp_mask) : 4'd0;
                    tf_cond = !debug_shadow_requested && !debug_shadow_result && (
                        event_running ? (event_entry_btf && debugctl_btf) :
                        start_btf ? (start_tf && (branch_taken_seen_q || branch_taken_now) && debugctl_btf) :
                        (start_tf && next_tf));
                    bt_cond = altdr6_bt_armed && !debug_shadow_requested && !debug_shadow_result;
                    if (bt_cond || tf_cond || ready_wp != 4'd0) begin
                        debug_trap <= 1'b1;
                        debug_trap_conditions <= {bt_cond, tf_cond, 10'd0, ready_wp};
                    end
                    if (single_step && (!event_running || event_software)) halted <= 1;
                end
            end
            if (context_start) begin
                repeat_flags_saved <= 0;
                repeat_comparing <= 0;
                instruction_tf_loaded <= 0;
                fe_sync_seen_q <= 0;
                branch_taken_seen_q <= 0;
                macro_wp_hits_q <= 4'd0;
            end
        end
    end
endmodule
