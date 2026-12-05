// P6 issue-cluster ALLOC (US5721855 Fig. 1, unit 134), stage 21: admission,
// ordering barriers, and the ROB/RS/MOB entry writes. The RAT (unit 132) is its
// peer, not its subordinate -- it decodes its own requests and returns renamed
// sources, which this unit writes into the entries it has allocated. Capacity
// and identity are in `allocator_credits`, which keeps its own unit test.
// Shen & Lipasti Fig. 7.10 / §§7.3.4–7.3.5; US5627985 Fig. 2 and
// US5452426 operand sourcing. Keep queue entries unallocated until dequeue.
// Whole-macro capacity preflight is the bounded z86 simplification; each
// accepted head installs one ROB/RS/LB/SB owner atomically. No macro batcher.
// Streamed microcode retains one instruction owner. Shen & Lipasti §7.5.1.1
// and US5627985 Fig. 2 distinguish renamable ROB/RRF state from serialized
// effects. Renamed consumers can follow loads before retirement. Ordinary SB
// STD/STA pairs overlap in the store buffer; MOB_FENCE and other implicit-state
// operations retain drain-before/drain-after barriers.
module allocator
    import z86_pkg::*;
#(
    parameter int LANES = RENAME_LANES,
    parameter logic [31:0] ROB_TAG_LIMIT = UOP_TAG_LIMIT
) (
    input  logic                  clk,
    input  logic                  reset_n,
    input  logic                  init_valid,
    input  logic                  rat_clear,
    input  logic                  micro_clear = 1'b0,
    // Admission/recovery policy and matching retirement releases.
    input  logic                  single_step,
    input  logic                  halted,
    input  logic                  faulted,
    input  logic                  recovery_active,
    input  logic                  recovery_accept,
    input  uop_tag_t              recovery_cutoff,
    input  logic                  micro_rec_active = 1'b0,
    input  uop_tag_t              micro_rec_cutoff = '0,
    input  logic                  retirement_redirect,
    input  logic                  retirement_serial_release,
    input  logic [3:0]            commit_store_id_next,
    input  logic [3:0]            commit_store_id_out = 4'd0,
    input  logic [3:0]            tail_store_id_next = 4'd0,
    input  logic [3:0]            tail_store_id_out = 4'd0,
    input  logic                  retirement_flags_state_release,
    input  logic                  tag_draining,
    input  logic                  replay_serialize = 1'b0,
    input  logic                  replay_exec_idle = 1'b1,
    input  logic                  backend_restart_drained = 1'b0,
    input  logic                  backend_restart_cancel  = 1'b0,
    output logic                  rob_restart,
    // Registered capacity from the ROB, MOB and RS storage owners.
    input  logic [5:0]            rob_used,
    input  logic [5:0]            rob_tail,
    input  logic [NL-1:0]         allocated_loads,
    input  logic [NST-1:0]        allocated_stores,
    input  logic [$clog2(NL + 1)-1:0]  lb_used,
    input  logic [$clog2(NST + 1)-1:0] sb_used,
    input  logic                  lb_reserve_ready,
    input  logic                  sb_reserve_ready,
    input  logic                  writes_drained,
    input  logic [LANES-1:0]      rs_free_valid,
    input  logic [$clog2(NS)-1:0] rs_free_index[LANES],

    // Stage 21 reads ordered logical heads from the stage-16/20 ID queue.
    input  logic                 stream_active,
    output logic                 backend_stream_clear,
    input  logic [LANES-1:0]     template_pending,
    input  uop_t                 raw_uop[LANES],
    input  logic [31:0]          emitting_feedback_token[LANES],
    input  macro_info_t          raw_info[LANES],
    input  logic [LANES-1:0]     template_first,
    input  logic [LANES-1:0]     raw_last,
    // Stage-21 hardware x87 #NM/#MF gate inputs (active CR0 + committed FCW/FSW).
    input  logic [31:0]          active_cr0,
    input  logic [15:0]          fp_fcw,
    input  logic [15:0]          fp_fsw,
    input  logic [LANES-1:0]     fp_stall,
    output logic [LANES-1:0]     x87_wait_mf,
    output logic                 x87_trap_any0,
    output logic [LANES-1:0]     fxch_zero_exec,
    output logic [LANES-1:0]     combined_rat_ready_mask,
    output uop_t                 emitting_uop[LANES],
    output logic [LANES-1:0]     template_last,

    // Macro admission/recovery state. First-uop grants reserve the descriptor;
    // continuation µops retain it without re-running macro admission.
    output logic              stream_clear,
    output logic              recovery_release,
    output logic              rename_active_q,
    output logic              streaming_active,
    output logic              serial_active,
    output uop_tag_t          serial_start_tag,
    output logic              flags_state_busy,
    output uop_tag_t          flags_state_tag,
    output uop_tag_t          next_tag,
    // Identity restart waits for an open SB-backed REP element's boundary.
    output logic              stream_element_open,
    output logic              sb_spill_request,
    output uop_tag_t          sb_spill_macro,
    output uop_tag_t          emitting_tag[LANES],
    output logic [4:0]        template_index[LANES],
    output logic [5:0]        template_macro_slot[LANES],
    output uop_tag_t          template_macro_tag[LANES],
    output logic [LANES-1:0]  decode_accept,
    output macro_descriptor_t macro_reservation[LANES],
    output logic [31:0]       macro_prediction[LANES],
    output logic [4:0]        macro_rsb_used[LANES],
    output logic [10:0]       macro_train_ghr[LANES],
    output logic [10:0]       macro_restore_ghr[LANES],

    // 21L install: this mask also consumes the ID queue and launches stage 22.
    // RS owns source-name/control storage; ROB owns retirement metadata.
    output logic [LANES-1:0]      rs_insert_valid,
    output logic [$clog2(NS)-1:0] rs_insert_index[LANES],
    output rs_entry_t             rs_insert_entry[LANES],
    output source_names_t         rs_insert_sources[LANES],
    output issue_immediate_t      rs_insert_immediate[LANES],
    output logic [4:0]            macro_close_count[LANES],
    output retire_t               rob_install_metadata[LANES],
    // Stage-21 MOB reservation ports (one load + one store per cycle).
    output logic                  load_reserve,
    output uop_tag_t              load_reserve_tag,
    output logic [1:0]            load_reserve_rrf_merge_mode,
    output logic [2:0]            load_reserve_rrf_merge_gpr,
    output logic                  store_reserve,
    output uop_tag_t              store_reserve_tag,
    output uop_tag_t              store_reserve_macro,
    output logic [1:0]            store_reserve_size,
    output logic [4:0]            store_reserve_id,
    output logic                  serial_admitted,

    // Stage-21 RAT is a separate physical map owner in core.sv (US5721855
    // Fig. 1: RAT 132 and ALLOC 134 are distinct units of issue cluster 114).
    // It decodes its own requests from the µop stream; only its results and
    // its readiness cross into allocation.
    output logic [LANES-1:0] allocation_candidate,
    output logic [LANES-1:0] allocation_allowed,
    input  logic [LANES-1:0] rat_a_high8,
    input  logic [LANES-1:0] rat_b_high8,
    input  logic [1:0]       rat_merge_mode[LANES],
    input  logic [LANES-1:0] rat_merge_from_b = '0,
    input  logic [LANES-1:0] rat_merge_b_addr = '0,
    input  logic [1:0]       rat_load_rrf_merge_mode[LANES],
    input  logic [2:0]       rat_load_rrf_merge_gpr[LANES],
    input  logic [LANES-1:0] rat_ready_mask,
    input  read_source_t     renamed_a[LANES],
    input  read_source_t     renamed_b[LANES],
    input  logic [LANES-1:0] renamed_flags_in_rob = '0,
    input  logic [LANES-1:0] renamed_flags_local  = '0,
    input  uop_tag_t         renamed_flags_tag[LANES],
    input  psrc_t            fp_a_psrc[LANES],
    input  psrc_t            fp_b_psrc[LANES],
    input  logic [LANES-1:0] fp_a_is_stack    = '0,
    input  logic [LANES-1:0] fp_b_is_stack    = '0,
    input  logic [LANES-1:0] fp_dest_valid = '0,
    input  logic [2:0]       fp_dest_phys[LANES],
    input  fp_retire_t       fp_retire_out[LANES],
    input  logic [2:0]       fp_spec_top[LANES],
    input  logic [LANES-1:0] fp_st0_empty = '0
);

    // Stage 21: hardware x87 #NM/#MF gating (eliminates per-op X87_CHECK uops).
    logic [LANES-1:0] x87_trap_nm, x87_trap_mf, x87_trap_any, fp_ready_mask;
    logic x87_trap_hold_q;
    macro_info_t queue_info[LANES];
    logic [LANES-1:0] rat_eff_ready_mask;
    logic [LANES-1:0] rat_eff_a_high8, rat_eff_b_high8, rat_eff_merge_from_b, rat_eff_merge_b_addr;
    logic [1:0]       rat_eff_merge_mode[LANES];
    logic [LANES-1:0] fp_dest_valid_eff;
    read_source_t     effective_renamed_a[LANES], effective_renamed_b[LANES];
    logic [LANES-1:0] effective_flags_in_rob;
    uop_tag_t         effective_flags_tag[LANES];

    for (genvar lane = 0; lane < LANES; lane++) begin : x87_stage21_gate
        assign x87_wait_mf[lane]  = template_first[lane] && (raw_info[lane].x87_gate == 2'd2) &&
            active_cr0[5] && (fp_fcw[5:0] != 6'h3f);
        assign x87_trap_nm[lane]  = template_first[lane] && (raw_info[lane].x87_gate != 2'd0) &&
            (active_cr0[2] || active_cr0[3]);
        assign x87_trap_mf[lane]  = template_first[lane] && (raw_info[lane].x87_gate == 2'd2) &&
            active_cr0[5] && fp_fsw[7] && !x87_trap_nm[lane];
        assign x87_trap_any[lane] = x87_trap_nm[lane] || x87_trap_mf[lane];
    end
    assign x87_trap_any0 = x87_trap_any[0];
    // Stage 21: after injecting a 1-uop #NM/#MF fault on lane 0, freeze IDQ
    // dequeue until ROB retires the fault and flushes any remaining macro uops.
    always_ff @(posedge clk) begin : x87_trap_hold_reg
        if (!reset_n || init_valid || rat_clear || backend_stream_clear)
            x87_trap_hold_q <= 1'b0;
        else if (rs_insert_valid[0] && x87_trap_any[0])
            x87_trap_hold_q <= 1'b1;
    end
    assign fp_ready_mask[0] = (!fp_stall[0] || x87_trap_any[0]) && !x87_trap_hold_q;
    for (genvar lane = 1; lane < LANES; lane++) begin : gen_fp_ready_mask
        if (lane == 1) begin : l1
            assign fp_ready_mask[1] = fp_ready_mask[0] && !fp_stall[1] && !x87_trap_any[0] && !x87_trap_any[1];
        end else begin : ln
            assign fp_ready_mask[lane] = fp_ready_mask[lane - 1] && !fp_stall[lane] && !x87_trap_any[lane];
        end
    end
    for (genvar lane = 0; lane < LANES; lane++) begin : decode_exit
        if (lane == 0) begin : lane0_x87_trap
            assign emitting_uop[0]  = x87_trap_any[0] ?
                bad_uop(x87_trap_nm[0] ? BAD_X87_NM : BAD_X87_MF) : raw_uop[0];
            assign template_last[0] = x87_trap_any[0] ? 1'b1 : raw_last[0];
            // Stage 21: redirect trapping x87 macro BOM to a 1-uop serial #NM/#MF fault.
            always_comb begin : x87_trap_info0
                queue_info[0] = raw_info[0];
                if (x87_trap_any[0]) begin
                    queue_info[0].count           = 5'd1;
                    queue_info[0].loads           = 5'd0;
                    queue_info[0].stores          = 5'd0;
                    queue_info[0].serial          = 1'b1;
                    queue_info[0].md              = 1'b0;
                    queue_info[0].flags_state     = 1'b0;
                    queue_info[0].streaming       = 1'b0;
                    queue_info[0].buffered_stores = 1'b0;
                    queue_info[0].branch          = 1'b0;
                    queue_info[0].conditional     = 1'b0;
                    queue_info[0].fault_prefix    = 1'b0;
                end
            end
        end else begin : lane_n_normal
            assign emitting_uop[lane]  = raw_uop[lane];
            assign template_last[lane] = raw_last[lane];
            assign queue_info[lane]    = raw_info[lane];
        end
        // US5852726 / Ch.7 Fig. 7.12: FXCH and unconditional direct U_JMP
        // complete at ROB allocation without consuming an RS slot.
        assign fxch_zero_exec[lane]       = is_zero_exec_uop(emitting_uop[lane].kind,
                                                             emitting_uop[lane].op);
        assign rat_eff_ready_mask[lane]   = (lane == 0) ? (rat_ready_mask[0] || x87_trap_any[0]) : rat_ready_mask[lane];
        assign rat_eff_a_high8[lane]      = (lane == 0 && x87_trap_any[0]) ? 1'b0 : rat_a_high8[lane];
        assign rat_eff_b_high8[lane]      = (lane == 0 && x87_trap_any[0]) ? 1'b0 : rat_b_high8[lane];
        assign rat_eff_merge_mode[lane]   = (lane == 0 && x87_trap_any[0]) ? 2'd0 : rat_merge_mode[lane];
        assign rat_eff_merge_from_b[lane] = (lane == 0 && x87_trap_any[0]) ? 1'b0 : rat_merge_from_b[lane];
        assign rat_eff_merge_b_addr[lane] = (lane == 0 && x87_trap_any[0]) ? 1'b0 : rat_merge_b_addr[lane];
        // Stage 21: merge integer/FP RAT names and AIMM payload into RS source bundles.
        wire trap_lane0 = (lane == 0) && x87_trap_any[0];
        wire eff_fl_loc = !trap_lane0 && renamed_flags_local[lane];
        assign effective_renamed_a[lane] = (trap_lane0 || (emitting_uop[lane].kind == U_FP && emitting_uop[lane].op == FP_OP_FXCH)) ?
            '{imm: 1'b1, name: '0} :
            (fp_a_is_stack[lane] ? '{imm: 1'b0, name: fp_a_psrc[lane]} : renamed_a[lane]);
        assign effective_renamed_b[lane] = (trap_lane0 || (emitting_uop[lane].kind == U_FP && emitting_uop[lane].op == FP_OP_FXCH)) ?
            '{imm: 1'b1, name: '0} :
            (fp_b_is_stack[lane] ? '{imm: 1'b0, name: fp_b_psrc[lane]} : renamed_b[lane]);
        assign effective_flags_in_rob[lane] = trap_lane0 ? 1'b0 : (eff_fl_loc ?
            (!effective_renamed_a[lane].imm && !effective_renamed_a[lane].name.rrf) :
            renamed_flags_in_rob[lane]);
        assign effective_flags_tag[lane] = trap_lane0 ? uop_tag_t'(0) : (eff_fl_loc ?
            (effective_flags_in_rob[lane] ? uop_tag_t'(effective_renamed_a[lane].name.address) : uop_tag_t'(0)) :
            renamed_flags_tag[lane]);
        assign rs_insert_sources[lane] = '{a: effective_renamed_a[lane], b: effective_renamed_b[lane],
            flags_in_rob: effective_flags_in_rob[lane], flags_local: eff_fl_loc,
            flags_tag: effective_flags_tag[lane]};
        assign rs_insert_immediate[lane] = '{value: emitting_uop[lane].immediate,
            rom: emitting_uop[lane].immediate_rom,
            a_payload: emitting_uop[lane].a.selector == LITERAL_PAYLOAD,
            b_payload: emitting_uop[lane].b.selector == LITERAL_PAYLOAD};
        assign macro_close_count[lane] = template_index[lane] + 5'd1;
    end
    assign combined_rat_ready_mask = rat_eff_ready_mask & fp_ready_mask;
    assign fp_dest_valid_eff = fp_dest_valid & ~LANES'(x87_trap_any[0]);

    // 21 identity maintenance: register the all-owner drain before resetting
    // allocation identities/bias. tag_draining already blocks new owners.
    logic restart_eligible, restart_pending_q;
    assign restart_eligible = reset_n && !init_valid && tag_draining && rob_used == 6'd0 &&
        !stream_element_open && (!rename_active_q || streaming_active) && backend_restart_drained;
    always_ff @(posedge clk) begin : identity_restart_reg
        if (!reset_n || init_valid) restart_pending_q <= 1'b0;
        else restart_pending_q <= restart_eligible && !restart_pending_q;
    end
    assign rob_restart = restart_pending_q && reset_n && !init_valid && tag_draining && !backend_restart_cancel;
`ifndef SYNTHESIS
    // 21: the observed drain must remain safe through the restart edge.
    always_ff @(posedge clk) begin : identity_restart_assert
        if (rob_restart)
            assert (restart_eligible && !(|rs_insert_valid))
                else $fatal(1, "Registered identity restart lost its drained ownership: rob_used=%0d seo=%0d ren=%0d str=%0d rs=%b",
                    rob_used, stream_element_open, rename_active_q, streaming_active, rs_insert_valid);
    end
`endif

    logic [LANES-1:0] allocation_emit;
    logic [LANES-1:0] allocation_credits_available, emission_stop, is_load, is_store;
    logic [LANES-1:0] decserial, decstream, decmd, decflags_state;
    macro_info_t allocating_info[LANES], admitted_info_q;
    logic [4:0] uop_count[LANES], load_count[LANES], store_count[LANES];
    logic [5:0] admitted_slot_q;
    logic [4:0] rename_index_q;
    uop_tag_t admitted_tag_q;

    typedef enum logic {
        STREAM_NO_BARRIER, STREAM_EFFECT_BARRIER
    } stream_barrier_t;
    stream_barrier_t stream_barrier_q, stream_barrier_after[LANES];
    logic [LANES-1:0] stream_drain_before;
    logic [LANES-1:0] stream_emission_stop, is_sta_id_consumer;
    // US5778245 Fig. 2B: dual rolling 4-bit SB identities pair STD with its
    // matching STA/MOB_FENCE/paired-IO across both bounded and streamed flows.
    logic [3:0] sb_std_id_q, sb_sta_id_q;
    logic [3:0] lane_sb_std_id[LANES], lane_sb_sta_id[LANES];
    // An SB-backed REP element must not straddle an identity restart: its
    // stores become senior only at its REP_PROGRESS, and restart needs an
    // empty SB. An open element may use the 16-tag drain slack (an element
    // and the REP prologue are at most 14 µops); allocation then stops at
    // the next element boundary.
    logic element_open_q;

    // Streamed implicit effects retain their barrier protocol while non-barrier
    // MSROM triads issue up to RENAME_LANES wide. Ordinary bounded macros may
    // cross a B/E boundary within this rename group.
    // Stage 21: per-lane admission barriers from retained macro and backend ownership.
    always_comb begin : stream_barriers
        logic elem_open_cur;
        logic [8:0] cr_idx;
        cr_idx = 9'd0;
        for (int lane = 0; lane < LANES; lane++) begin
            stream_drain_before[lane] = 1'b1;
            stream_barrier_after[lane] = STREAM_EFFECT_BARRIER;
            case (emitting_uop[lane].kind)
                U_MOV: begin
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end
                U_ALU, U_SHIFT, U_DOUBLE_SHIFT, U_BIT, U_SEXT, U_SELECT,
                U_SET, U_FLAG_BYTE, U_FLAG_MERGE, U_MUL, U_DIV,
                U_EA, U_MICROBRANCH, U_CHECK_ADDR, U_FP_PIPE: begin
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end
                U_LD: begin
                    // MOB orders streamed loads against older stores and holds MMIO / A-bit
                    // updates until non-speculative (oldest in ROB); keep drain-before only
                    // for locked atomic descriptor/RMW loads.
                    stream_drain_before[lane] = (emitting_uop[lane].op == MEM_ATOMIC);
                    stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end
                U_SEG: if (emitting_uop[lane].op == SEG_READ_FIELD) begin
                    // Pure LSeg read: every older segment mutation already enforces STREAM_EFFECT_BARRIER.
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end else if (emitting_uop[lane].op == SEG_BUILD &&
                             emitting_uop[lane].displacement_payload &&
                             emitting_uop[lane].immediate[SEG_COMMAND_VALID_BIT] &&
                             (emitting_uop[lane].immediate[8:4] inside {5'h0f, 5'h10, 5'h11, 5'h12, 5'h13})) begin
                    // SEGBUILD query modes (LSL/LAR/VERR/VERW -> SEG_TEMP0 only) and OUTER_DATA
                    // (in-place ES..GS nullification before SYNC_CS_BASE): ordered in RS via
                    // older_seg_pending without full ROB drain bubbles.
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end else if (is_agu_segment_op(emitting_uop[lane].kind, emitting_uop[lane].op)) begin
                    // Mutating AGU segment ops enforce row_is_oldest + seg_busy in rs_ready.sv;
                    // only SEG_SYNC_SASZ alters Stage-16 decoder stack-size state (`sasz_q`).
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = (emitting_uop[lane].op == SEG_SYNC_SASZ) ?
                        STREAM_EFFECT_BARRIER : STREAM_NO_BARRIER;
                end
                U_FLAGS: begin
                    // System-flags mutations enforce row_is_oldest + barrier_active in rs_ready.sv.
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end
                U_SYSTEM: if (emitting_uop[lane].op inside {SYSTEM_MS_LOCAL, SYSTEM_MS_COUNT}) begin
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end else if (emitting_uop[lane].op inside {
                                 SYSTEM_ELEMENT_BEGIN, SYSTEM_WRITE_CREG, SYSTEM_COMMAND_CREG,
                                 SYSTEM_FE_SYNC, SYSTEM_SET_NEXT_IP}) begin
                    // Ordered via row_is_oldest + barrier_active in rs_ready.sv; keep Stage-21
                    // barrier only on CREG_FP_VALID_PHYS (0x1A3) which updates Stage-21 FP RAT occupancy.
                    stream_drain_before[lane] = 1'b0;
                    if (emitting_uop[lane].op == SYSTEM_WRITE_CREG &&
                        (!(emitting_uop[lane].b.imm && emitting_uop[lane].b.selector == LITERAL_PAYLOAD) ||
                         emitting_uop[lane].immediate[8:0] == CREG_FP_VALID_PHYS))
                        stream_barrier_after[lane] = STREAM_EFFECT_BARRIER;
                    else
                        stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end else if (emitting_uop[lane].op == SYSTEM_SIGEVENT && emitting_uop[lane].address_counted) begin
                    // Conditional privilege/fault check SIGEVENT(vec_pkt, enable): raises a ROB
                    // fault iff enable != 0; younger mutators still drain before executing.
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end else if (emitting_uop[lane].op == SYSTEM_READ_CREG &&
                             emitting_uop[lane].a.imm &&
                             emitting_uop[lane].a.selector == LITERAL_PAYLOAD) begin
                    cr_idx = emitting_uop[lane].immediate[8:0];
                    if (!(cr_idx inside {CREG_TSC_LOW, CREG_TSC_HIGH, CREG_MSRPLA_DATA,
                                         CREG_FP_VALID_PHYS, CREG_FP_OPCODE_1CA,
                                         CREG_FP_CONFIG_130, CREG_FP_DP_134})) begin
                        stream_drain_before[lane] = 1'b0;
                        stream_barrier_after[lane] = STREAM_NO_BARRIER;
                    end else if (cr_idx inside {CREG_FP_VALID_PHYS, CREG_FP_OPCODE_1CA,
                                                CREG_FP_CONFIG_130, CREG_FP_DP_134}) begin
                        stream_barrier_after[lane] = STREAM_NO_BARRIER;
                    end
                end
                U_STD: begin
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = STREAM_NO_BARRIER;
                end
                U_STA: begin
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = emitting_uop[lane].op[4] ? STREAM_EFFECT_BARRIER : STREAM_NO_BARRIER;
                end
                U_FP: begin
                    // FP_OP_CHECK/FSW/FIP/FCC enforce row_is_oldest + barrier_active in rs_ready.sv;
                    // only FP_OP_TOP_RESET alters Stage-21 FP RAT TOP mapping.
                    stream_drain_before[lane] = 1'b0;
                    stream_barrier_after[lane] = (emitting_uop[lane].op == FP_OP_TOP_RESET) ?
                        STREAM_EFFECT_BARRIER : STREAM_NO_BARRIER;
                end
                default: begin end
            endcase
        end
        stream_emission_stop = '0;
        elem_open_cur = element_open_q;
        for (int lane = 0; lane < LANES; lane++) begin
            logic stop_lane;
            stop_lane = 1'b0;
            if (lane > 0) begin
                if (allocating_info[lane].streaming != allocating_info[0].streaming)
                    stop_lane = 1'b1;
                if (allocating_info[lane].streaming && template_first[lane])
                    stop_lane = 1'b1;
                if (allocating_info[lane-1].streaming && template_last[lane-1])
                    stop_lane = 1'b1;
            end
            if (allocating_info[lane].streaming) begin
                if (tag_draining && !(elem_open_cur && allocating_info[lane].buffered_stores))
                    stop_lane = 1'b1;
                if (lane == 0) begin
                    if (rob_used != 0 && (stream_drain_before[0] || stream_barrier_q == STREAM_EFFECT_BARRIER))
                        stop_lane = 1'b1;
                end else begin
                    if (stream_drain_before[lane] || (rob_used != 0 && stream_barrier_q == STREAM_EFFECT_BARRIER))
                        stop_lane = 1'b1;
                    for (int older = 0; older < lane; older++)
                        if (stream_barrier_after[older] == STREAM_EFFECT_BARRIER)
                            stop_lane = 1'b1;
                end
                if (!allocating_info[lane].buffered_stores || allocating_info[lane].string_bytes == 3'd0 ||
                    emitting_uop[lane].flow_fl3 || template_last[lane] ||
                    (emitting_uop[lane].kind == U_SYSTEM && emitting_uop[lane].op == SYSTEM_SEQUENCE_END))
                    elem_open_cur = 1'b0;
                else if (is_store[lane] || is_sta_id_consumer[lane])
                    elem_open_cur = 1'b1;
            end
            stream_emission_stop[lane] = stop_lane || (lane > 0 && stream_emission_stop[lane-1]);
        end
    end
    // Stage 21: per-lane SB store_id prefix sum (independent of rs_insert_valid).
    always_comb begin : store_id_prefix
        logic [3:0] std_cur, sta_cur;
        std_cur = sb_std_id_q;
        sta_cur = sb_sta_id_q;
        for (int lane = 0; lane < LANES; lane++) begin
            lane_sb_std_id[lane] = std_cur;
            lane_sb_sta_id[lane] = sta_cur;
            if (is_store[lane]) std_cur = std_cur + 4'd1;
            if (is_sta_id_consumer[lane]) sta_cur = sta_cur + 4'd1;
        end
    end
    // Only request an on-demand senior spill for un-checkpointed streaming macros
    // (`string_bytes == 0`, e.g. PUSHA/ENTER/FSAVE); REP strings drain naturally on [Fl3].
    assign sb_spill_request = template_pending[0] && allocating_info[0].streaming &&
        (allocating_info[0].string_bytes == 3'd0) &&
        is_store[0] && !sb_reserve_ready && !emission_stop[0] && !rat_clear;
    assign sb_spill_macro = template_macro_tag[0];
    // 21L: an SB-backed memory-string element stays open from its first
    // SB-allocating µop (`U_STD`/`U_STA`/paired `U_IO`) through `Fl3` / EOM.
    // Pure loads (including `33E5` TSS IOPB reads in V86/ring-3 `REP INS`,
    // which precede `262A [Fl3]` by 27 µops) hold no SB state and must not
    // open the element across the 18-tag `tag_draining` slack.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || backend_stream_clear) element_open_q <= 0;
        else begin
            logic next_open;
            next_open = element_open_q;
            for (int lane = 0; lane < LANES; lane++) begin
                if (rs_insert_valid[lane] && allocating_info[lane].streaming) begin
                    if (!allocating_info[lane].buffered_stores || allocating_info[lane].string_bytes == 3'd0 ||
                        emitting_uop[lane].flow_fl3 ||
                        template_last[lane] ||
                        (emitting_uop[lane].kind == U_SYSTEM && emitting_uop[lane].op == SYSTEM_SEQUENCE_END))
                        next_open = 0;
                    else if (is_store[lane] || is_sta_id_consumer[lane])
                        next_open = 1;
                end
            end
            element_open_q <= next_open;
        end
    end
`ifndef SYNTHESIS
    // Simulation check: an open element always fits the drain slack.
    always_ff @(posedge clk)
        if (reset_n && !init_valid && element_open_q && allocating_info[0].streaming && template_pending[0])
            assert (33'(next_tag) + 33'd1 <= 33'(ROB_TAG_LIMIT))
            else $fatal(1, "REP element exceeded the identity-restart slack");
`endif
    assign stream_element_open = element_open_q;
    // 21L: advance rolling STD/STA SB identities on accepted lanes; snap to
    // registered `commit_store_id_out` on `rat_clear_q` (1 cycle after `rat_clear`,
    // while IDQ/ROB are flushed empty so 0 stores allocate or commit on `rat_clear_q`),
    // severing the 28-level `commit_index -> store_queue (12x CARRY8) -> sb_*_id_q` path.
    logic rat_clear_q, micro_clear_q;
`ifndef SYNTHESIS
    logic [3:0] sim_clear_sb_id_q;
`endif
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            rat_clear_q   <= 1'b0;
            micro_clear_q <= 1'b0;
            sb_std_id_q   <= 4'd0;
            sb_sta_id_q   <= 4'd0;
`ifndef SYNTHESIS
            sim_clear_sb_id_q <= 4'd0;
`endif
        end else begin
            rat_clear_q   <= rat_clear;
            micro_clear_q <= rat_clear && micro_clear;
`ifndef SYNTHESIS
            if (rat_clear) sim_clear_sb_id_q <= micro_clear ? tail_store_id_next : commit_store_id_next;
            if (rat_clear_q && !rat_clear) begin
                assert (rs_insert_valid == '0)
                    else $fatal(1, "allocator allocated during rat_clear_q quiescence");
                assert ((micro_clear_q ? tail_store_id_out : commit_store_id_out) == sim_clear_sb_id_q)
                    else $fatal(1, "allocator rat_clear_q sb_id_out (%0d) != sb_id_next (%0d) (micro=%0b)",
                                micro_clear_q ? tail_store_id_out : commit_store_id_out, sim_clear_sb_id_q, micro_clear_q);
            end
`endif
            if (rat_clear) begin
                // Hold for 1 cycle until store_queue registers commit_store_id_out / tail_store_id_out.
            end else if (rat_clear_q) begin
                sb_std_id_q <= micro_clear_q ? tail_store_id_out : commit_store_id_out;
                sb_sta_id_q <= micro_clear_q ? tail_store_id_out : commit_store_id_out;
            end else begin
                logic [3:0] std_inc, sta_inc;
                std_inc = 4'd0;
                sta_inc = 4'd0;
                for (int lane = 0; lane < LANES; lane++) begin
                    if (rs_insert_valid[lane] && is_store[lane])
                        std_inc = std_inc + 4'd1;
                    if (rs_insert_valid[lane] && is_sta_id_consumer[lane])
                        sta_inc = sta_inc + 4'd1;
                end
                sb_std_id_q <= sb_std_id_q + std_inc;
                sb_sta_id_q <= sb_sta_id_q + sta_inc;
            end
        end
    end
    // 21L: remember the accepted streaming operation's barrier across accepted lanes.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || backend_stream_clear || micro_clear) stream_barrier_q <= STREAM_NO_BARRIER;
        else begin
            if (rob_used == 0) stream_barrier_q <= STREAM_NO_BARRIER;
            for (int lane = 0; lane < LANES; lane++)
                if (rs_insert_valid[lane] && allocating_info[lane].streaming &&
                    stream_barrier_after[lane] != STREAM_NO_BARRIER)
                    stream_barrier_q <= stream_barrier_after[lane];
        end
    end

    // A serial far branch changes CS/IP. Its younger templates may be in the
    // ID output queue even though serial allocation kept them out of the ROB.
    // Discard those templates with the fetch redirect. Ordinary serial state
    // updates such as MOV DS still release without losing queued work.
    // US5729728 ROClear (`micro_clear`) does not flush ID/MS (JEClear already redirected them).
    assign backend_stream_clear = (rat_clear && !micro_clear) ||
        (retirement_redirect && retirement_serial_release);
    assign streaming_active = admitted_info_q.streaming && serial_active;
    // Corrected decode may run while recovery drains, but old macro tails must
    // retain ownership. Chapter 7 Fig. 7.5 / US5586278 Figs. 3A–3B.
    assign recovery_release = rat_clear && retirement_redirect && recovery_active &&
        !retirement_serial_release && !stream_active;
    assign stream_clear = backend_stream_clear && !recovery_release;

    // Stage 21: each candidate inherits or starts its ordered macro context.
    always_comb begin : lane_context
        macro_info_t cur_info;
        logic [5:0] cur_slot;
        uop_tag_t cur_tag;
        logic [4:0] cur_index;
        cur_info = admitted_info_q;
        cur_slot = admitted_slot_q;
        cur_tag = admitted_tag_q;
        cur_index = rename_index_q;
        for (int lane = 0; lane < LANES; lane++) begin
            emitting_tag[lane] = next_tag + uop_tag_t'(lane);
            if (template_first[lane]) begin
                cur_info = queue_info[lane];
                cur_slot = lane == 0 ? rob_tail : rob_add_wrap(rob_tail, 6'(lane));
                cur_tag = emitting_tag[lane];
                cur_index = 5'd0;
            end
            allocating_info[lane] = cur_info;
            template_macro_slot[lane] = cur_slot;
            template_macro_tag[lane] = cur_tag;
            template_index[lane] = cur_index;
            cur_index = cur_index + 5'd1;
            uop_count[lane] = cur_info.streaming ? 5'd1 : cur_info.count;
            load_count[lane] = cur_info.streaming ? 5'd0 : cur_info.loads;
            store_count[lane] = cur_info.streaming ? 5'd0 : cur_info.stores;
            decserial[lane] = cur_info.serial;
            decstream[lane] = cur_info.streaming;
            decmd[lane] = cur_info.md;
            decflags_state[lane] = cur_info.flags_state;
            is_load[lane] = emitting_uop[lane].kind == U_LD;
            is_store[lane] = emitting_uop[lane].kind == U_STD;
            is_sta_id_consumer[lane] = emitting_uop[lane].kind == U_STA ||
                (emitting_uop[lane].kind == U_IO &&
                 (emitting_uop[lane].op inside {IO_WRITE_PAIRED, IO_READ_PAIRED}));
            emission_stop[lane] = halted || faulted || micro_clear_q ||
                (recovery_active && emitting_tag[lane] > recovery_cutoff) ||
                (micro_rec_active && emitting_tag[lane] > micro_rec_cutoff) ||
                stream_emission_stop[lane] ||
                (replay_serialize && (lane > 0 || !replay_exec_idle));
        end
    end

    // 21L: retain context only for accepted operations, youngest lane wins.
    // On micro_clear (US5729728 ROClear), keep the streaming macro context open
    // (`rename_active_q <= 1`) so corrected continuation uops resume allocation.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || backend_stream_clear) begin
            rename_active_q <= 0;
            rename_index_q <= 0;
            admitted_slot_q <= 0;
            admitted_tag_q <= 0;
            admitted_info_q <= '0;
        end else if (micro_clear) begin
            rename_active_q <= 1'b1;
        end else begin
            // Ordered nonblocking writes leave the youngest accepted context.
            for (int lane = 0; lane < LANES; lane++) begin
                if (rs_insert_valid[lane]) begin
                    if (lane == 0)
                        assert (template_first[lane] == !rename_active_q)
                            else $fatal(1, "Allocation lost instruction boundary");
                    else
                        assert (rs_insert_valid[lane-1] && template_first[lane] == template_last[lane-1])
                            else $fatal(1, "Allocation group lost B/E ordering");
                    rename_active_q <= !template_last[lane];
                    rename_index_q <= template_index[lane] + 5'd1;
                end
                if (decode_accept[lane]) begin
                    admitted_slot_q <= template_macro_slot[lane];
                    admitted_tag_q <= template_macro_tag[lane];
                    admitted_info_q <= queue_info[lane];
                end
            end
        end
    end

    logic unused_alloc_masks;
    assign unused_alloc_masks = ^{allocated_loads, allocated_stores};
`ifndef SYNTHESIS
    // Simulation check: registered LB/SB occupancy counters match their owner bitmasks.
    always_ff @(posedge clk)
        if (reset_n && !init_valid && !rat_clear)
            assert (lb_used == ($clog2(NL + 1))'($countones(allocated_loads)) &&
                    sb_used == ($clog2(NST + 1))'($countones(allocated_stores)))
            else $fatal(1, "Allocator LB/SB counter diverged from owner bitmask");
`endif
    // ALLOC resource suballocators (US5778245 Fig. 2B): candidate generation
    // precedes RAT readiness, avoiding a reverse grant -> lookup loop.
    allocator_credits_core #(.LANES(LANES), .ROB_ENTRIES(NR)) credits (
        .clk,
        .reset_n           (reset_n && !init_valid),
        .clear             (rat_clear),
        .micro_clear       (micro_clear),
        .restart_identity  (rob_restart),
        .queue_valid       (template_pending),
        .first             (template_first),
        .is_load,
        .is_store,
        .macro_stop        (halted || faulted || recovery_active || recovery_accept || retirement_redirect ||
                            (replay_serialize && !rename_active_q && rob_used != 6'd0)),
        .load_ready        (lb_reserve_ready),
        .store_ready       (sb_reserve_ready),
        .emission_stop,
        .rs_ready          (rs_free_valid),
        .rename_ready      (combined_rat_ready_mask),
        .candidate         (allocation_candidate),
        .allowed_out       (allocation_allowed),
        .serial_release    (retirement_serial_release),
        .flags_state_release(retirement_flags_state_release),
        .serial_active,
        .macro_accept      (decode_accept),
        .emit_accept       (allocation_emit),
        .lb_used,
        .sb_used,
        .rob_used,
        .next_tag,
        .tag_limit         (ROB_TAG_LIMIT),
        .tag_draining,
        .uop_count,
        .load_count,
        .store_count,
        .writes_drained,
        .serializing       (decserial),
        .streaming         (decstream),
        .uses_flags_state  (decflags_state),
        .serial_start_tag,
        .flags_state_busy,
        .flags_state_tag,
        .single_step,
        .credits_available (allocation_credits_available)
    );

    // 21L accepted payloads. No operand-value mux or ROB/RRF read belongs here.
    for (genvar lane = 0; lane < LANES; lane++) begin : operands
        // Payloads are independent of acceptance. The captured PDst/PSrc names
        // cross the RAT -> RS 21L boundary before reading ROB/RRF values.
        always_comb begin : allocation_payload
            rs_insert_index[lane] = rs_free_index[lane];
            rs_insert_entry[lane] = '0;
            rs_insert_entry[lane].valid = 1;
            rs_insert_entry[lane].tag = emitting_tag[lane];
            rs_insert_entry[lane].u = execution(emitting_uop[lane], emitting_feedback_token[lane]);
            if (emitting_uop[lane].kind == U_STD)
                rs_insert_entry[lane].u.sb_idx = lane_sb_std_id[lane];
            else if (emitting_uop[lane].kind == U_STA)
                rs_insert_entry[lane].u.sb_idx = lane_sb_sta_id[lane];
            else if (emitting_uop[lane].kind == U_FP && emitting_uop[lane].op == FP_OP_MERGE)
                rs_insert_entry[lane].u.address.displacement = {28'd0, fp_st0_empty[lane], fp_spec_top[lane]};
            else if ((emitting_uop[lane].kind == U_FP && (emitting_uop[lane].op inside {FP_OP_EXAMINE, FP_OP_CHK_SPEC})) ||
                     (emitting_uop[lane].kind == U_FP_PIPE && emitting_uop[lane].op == FP_PIPE_CVT_FIX))
                rs_insert_entry[lane].u.address.displacement[3] = fp_st0_empty[lane];
            else if (emitting_uop[lane].kind == U_FP_PIPE &&
                     (emitting_uop[lane].op inside {FP_PIPE_ADD, FP_PIPE_SUB, FP_PIPE_MUL,
                                                    FP_PIPE_DIV, FP_PIPE_SQRT, FP_PIPE_CMP_X87, FP_PIPE_CMP_EF}))
                rs_insert_entry[lane].u.address.displacement[26] = fp_st0_empty[lane];
            if (!emitting_uop[lane].a.imm) rs_insert_entry[lane].u.a.high8 = rat_eff_a_high8[lane];
            if (!emitting_uop[lane].b.imm) rs_insert_entry[lane].u.b.high8 = rat_eff_b_high8[lane];
            rs_insert_entry[lane].u.merge_mode   = rat_eff_merge_mode[lane];
            rs_insert_entry[lane].u.merge_from_b = rat_eff_merge_from_b[lane];
            rs_insert_entry[lane].u.merge_b_addr = rat_eff_merge_b_addr[lane];
            rob_install_metadata[lane] = retirement(emitting_uop[lane]);
            if (rat_eff_merge_mode[lane] != 2'd0) begin
                if (rat_eff_merge_from_b[lane])
                    rs_insert_entry[lane].u.b = '{size: 2'd2, high8: 1'b0};
                else
                    rs_insert_entry[lane].u.a = '{size: 2'd2, high8: 1'b0};
                rob_install_metadata[lane].lane = '{size: 2'd2, high8: 1'b0};
            end
            rob_install_metadata[lane].eom = template_last[lane];
            rob_install_metadata[lane].fp = fp_retire_out[lane];
            if (fp_dest_valid_eff[lane])
                rob_install_metadata[lane].dest = REG_FST0 + {3'd0, fp_dest_phys[lane]};
            rs_insert_entry[lane].a.tag = !effective_renamed_a[lane].imm && !effective_renamed_a[lane].name.rrf ?
                uop_tag_t'(effective_renamed_a[lane].name.address) : 0;
            rs_insert_entry[lane].b.tag = !effective_renamed_b[lane].imm && !effective_renamed_b[lane].name.rrf ?
                uop_tag_t'(effective_renamed_b[lane].name.address) : 0;
            rs_insert_entry[lane].f.tag = effective_flags_tag[lane];
        end

        // Stage 21: macro descriptor for a first-operation admission.
`ifndef SYNTHESIS
        always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear && rs_insert_valid[lane]) begin
            assert (uop_mask_is_eflags(emitting_uop[lane].kind) || emitting_uop[lane].mask == 6'd0)
                else $fatal(1, "Non-EFLAGS uop kind=%0d carried non-zero eflags mask=%h",
                            emitting_uop[lane].kind, emitting_uop[lane].mask);
        end
`endif
        always_comb begin : macro_admission
            macro_reservation[lane] = '0;
            macro_reservation[lane].tag = emitting_tag[lane];
            macro_reservation[lane].pc = allocating_info[lane].pc;
            macro_reservation[lane].length = allocating_info[lane].length;
            macro_reservation[lane].count = allocating_info[lane].streaming ? 5'd0 : allocating_info[lane].count;
            macro_reservation[lane].streaming = allocating_info[lane].streaming;
            macro_reservation[lane].rep_compare = allocating_info[lane].rep_compare;
            macro_reservation[lane].string_bytes = allocating_info[lane].string_bytes;
            macro_reservation[lane].string_source = allocating_info[lane].string_source;
            macro_reservation[lane].addr32 = allocating_info[lane].addr32;
            macro_reservation[lane].serial = decserial[lane];
            macro_reservation[lane].md = decmd[lane];
            macro_reservation[lane].flags_state = decflags_state[lane];
            macro_reservation[lane].branch = allocating_info[lane].branch;
            macro_reservation[lane].conditional = allocating_info[lane].conditional;
            macro_reservation[lane].branch_type = allocating_info[lane].branch_type;
            macro_reservation[lane].fault_prefix = allocating_info[lane].fault_prefix;
            macro_reservation[lane].branch_target = allocating_info[lane].direct_target;
            macro_reservation[lane].fop11 = allocating_info[lane].fop11;
            macro_rsb_used[lane] = allocating_info[lane].rsb_used;
            macro_train_ghr[lane] = allocating_info[lane].train_ghr;
            macro_restore_ghr[lane] = allocating_info[lane].restore_ghr;
            macro_prediction[lane] = allocating_info[lane].pc + 32'(allocating_info[lane].length);
            if (allocating_info[lane].branch && !decserial[lane]) begin
                // Stage-15 in-window rewind (`early_suppressed16_q`) suppresses BAC's
                // stage-17 redirect, so unconditional JMPs with a stale in-window BTB
                // target must report `predicted_target` (where stage 15 actually went)
                // so JEU catches target mismatches via full ROB recovery.
                if (allocating_info[lane].predicted_taken)
                    macro_prediction[lane] = allocating_info[lane].predicted_target;
                else if (!allocating_info[lane].conditional)
                    macro_prediction[lane] = allocating_info[lane].direct_target;
            end
        end
    end

    assign rs_insert_valid = allocation_emit;

    // Stage 21: one reservation port per memory owner. Allocation truncates the
    // prefix before a second load or STD; either lane may own the port.
    always_comb begin : memory_reservations
        load_reserve                = 1'b0;
        load_reserve_rrf_merge_mode = 2'd0;
        load_reserve_rrf_merge_gpr  = 3'd0;
        store_reserve               = 1'b0;
        load_reserve_tag            = '0;
        store_reserve_tag           = '0;
        store_reserve_macro         = '0;
        store_reserve_size          = 2'd0;
        store_reserve_id            = 5'd0;
        serial_admitted             = 1'b0;
        for (int lane = 0; lane < LANES; lane++) begin
            serial_admitted |= decode_accept[lane] && macro_reservation[lane].serial;
            if (rs_insert_valid[lane] && emitting_uop[lane].kind == U_LD) begin
                load_reserve                = 1'b1;
                load_reserve_tag            = emitting_tag[lane];
                load_reserve_rrf_merge_mode = rat_load_rrf_merge_mode[lane];
                load_reserve_rrf_merge_gpr  = rat_load_rrf_merge_gpr[lane];
            end
            if (rs_insert_valid[lane] && emitting_uop[lane].kind == U_STD) begin
                store_reserve       = 1'b1;
                store_reserve_tag   = emitting_tag[lane];
                store_reserve_macro = template_macro_tag[lane];
                store_reserve_size  = emitting_uop[lane].size;
                store_reserve_id    = {1'b0, rs_insert_entry[lane].u.sb_idx};
            end
        end
    end

    // 21L acceptance invariants; these do not create a separate pipeline stage.
    always_ff @(posedge clk) begin
        if (reset_n && !init_valid) begin
            assert ((rs_insert_valid & ~combined_rat_ready_mask) == 0 &&
                    (rs_insert_valid & ~template_pending) == 0)
                else $fatal(1, "Allocation accepted an unavailable queue/RAT lane");
            for (int lane = 0; lane < LANES; lane++) begin
                if (rs_insert_valid[lane] && emitting_uop[lane].kind inside {U_MUL, U_DIV}) begin
                    assert (allocating_info[lane].md)
                        else $fatal(1, "Mul/div operation lacks decoded md attribute");
                end
            end
        end
    end
endmodule
