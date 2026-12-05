// ROB retirement control, commit half: US5721855 Fig. 16 block 1620, stage 93.
// Shen & Lipasti §§7.2.3, 7.5.1.1–7.5.1.2; US5463745 Figs. 4, 9 and 10.
// Commits a consecutive ROB prefix of 0–3 µops per clock:
//   - up to 3 same-macro µops (bounded or streamed MSROM),
//   - two consecutive macros (1+1, 2+1, or 1+2, including stores and near branches),
//   - three consecutive 1-µop macros (1+1+1, including near branches).
// A mispredicted branch in macro k commits macros 0..k and squashes macros > k.
module retire_commit
    import z86_pkg::*;
#(
    parameter bit ENABLE_SPAN = 1'b0
) (
    input  logic                clk,
    input  logic                reset_n,
    input  logic                init_valid,
    input  logic                single_step,
    input  logic                tf_active = 1'b0,
    input  logic                fe_sync_pending = 1'b0,
    input  logic                smc_block_pair = 1'b0,
    input  logic                smc_force_single = 1'b0,
    input  logic                wp_active,
    input  logic                inst_bp_fault,

    // Event detection 1640 decisions for this edge.
    input  logic                retirement_enabled,
    input  logic                event_flush,
    input  logic                event_hold,
    input  logic                fault_event,
    input  logic                software_request,
    input  logic                assist_request,
    input  logic                replay_request = 1'b0,
    input  logic                clear,
    input  logic                halted,
    input  logic                faulted,

    // Oldest reserved macro (macro table) and ROB head identity.
    input  macro_descriptor_t   oldest,
    input  uop_tag_t            oldest_tag,

    // 93: captured scanner heads for ordered fault and younger-macro pairing.
    input  logic                queued_valid,
    input  macro_descriptor_t   queued_macro,
    input  uop_tag_t            queued_tag,
    input  logic [4:0]          queued_count,
    input  logic                queued_eom,
    input  logic [7:0]          queued_fault,
    input  logic                queued1_valid = 1'b0,
    input  macro_descriptor_t   queued1_macro = '0,
    input  uop_tag_t            queued1_tag = '0,
    input  logic [4:0]          queued1_count = 5'd0,
    input  logic                queued1_eom = 1'b0,
    input  logic [7:0]          queued1_fault = 8'd0,

    // 92: registered lookahead candidates for next context and prefetch.
    input  logic                candidate_valid,
    input  macro_descriptor_t   candidate_macro,
    input  uop_tag_t            candidate_tag,
    input  logic [4:0]          candidate_count,
    input  logic                candidate_eom,
    input  logic [7:0]          candidate_fault,
    input  logic                candidate1_valid,
    input  macro_descriptor_t   candidate1_macro,
    input  uop_tag_t            candidate1_tag,
    input  logic [4:0]          candidate1_count,
    input  logic                candidate1_eom,
    input  logic [7:0]          candidate1_fault,
    input  logic                candidate2_valid,
    input  macro_descriptor_t   candidate2_macro,
    input  uop_tag_t            candidate2_tag,
    input  logic [4:0]          candidate2_count,
    input  logic                candidate2_eom,
    input  logic [7:0]          candidate2_fault,
    input  logic                candidate3_valid = 1'b0,
    input  macro_descriptor_t   candidate3_macro = '0,
    input  uop_tag_t            candidate3_tag = '0,
    input  logic [4:0]          candidate3_count = 5'd0,
    input  logic                candidate3_eom = 1'b0,
    input  logic [7:0]          candidate3_fault = 8'd0,
    input  logic                candidate4_valid = 1'b0,
    input  macro_descriptor_t   candidate4_macro = '0,
    input  uop_tag_t            candidate4_tag = '0,
    input  logic [4:0]          candidate4_count = 5'd0,
    input  logic                candidate4_eom = 1'b0,
    input  logic [7:0]          candidate4_fault = 8'd0,

    input  logic                start_ready,
    input  logic                walk_active = 1'b0,
    input  logic                intr_or_trap_pending = 1'b0,
    output logic                start_valid,
    output logic [2:0]          start_cand_idx,
    output logic [1:0]          start_skip,
    output uop_tag_t            start_tag,
    output uop_tag_t            start_macro_tag,
    output logic [4:0]          start_count,

    // 92 -> 93 held result payloads.
    input  logic [2:0]          payload_valid,
    output logic [2:0]          payload_ready,
    input  retirement_payload_t payload0,
    input  retirement_payload_t payload1,
    input  retirement_payload_t payload2 = '0,

    // JEU recovery window (macro branch and speculative microbranch).
    input  logic                recovery_active,
    input  uop_tag_t            recovery_cutoff,
    input  logic                micro_rec_active = 1'b0,
    input  uop_tag_t            micro_rec_cutoff = '0,

    // Retirement releases and pointer feedback.
    output logic                serial_release,
    output logic                flags_state_release,
    output logic                muldiv_release,
    output logic                release_valid,
    output uop_tag_t            release_tag,
    output uop_tag_t            release_macro,
    output uop_tag_t            publish_end_tag,
    output logic [4:0]          release_count,
    output logic                pair_macro,
    output logic                triple_macro,
    output logic                span_macro,
    output logic                macro0_ends_at_lane1,
    output logic                prefetch_valid,
    output logic [1:0]          prefetch_count,
    output uop_tag_t            prefetch_tag,
    output uop_tag_t            prefetch_macro,
    output uop_tag_t            prefetch1_macro,

    // RAT retirement override and RRF writes.
    output logic [RETIRE_LANES-1:0] rat_retire,
    output logic [RETIRE_LANES-1:0] rat_retire_flags,
    output logic [RETIRE_LANES-1:0] rat_retire_flags_raw,
    output uop_tag_t                rat_retire_tag[RETIRE_LANES],
    output logic [RETIRE_LANES-1:0] rrf_write,
    output logic [5:0]              rrf_destination[RETIRE_LANES],
    output logic [63:0]             rrf_write_data[RETIRE_LANES],
    output fp_hi22_t                rrf_write_fp_hi[RETIRE_LANES],
    output extraction_t             rrf_write_lane[RETIRE_LANES],
    output local_flags_t            rrf_write_local_flags[RETIRE_LANES],
    output count_packet_t           rrf_write_count_packet[RETIRE_LANES],
    output logic [RETIRE_LANES-1:0] rrf_flags_write,
    output logic [31:0]             rrf_flags_mask[RETIRE_LANES],
    output logic [31:0]             rrf_flags_data[RETIRE_LANES],
    input  logic [31:0]         current_ecx,
    input  logic                tmp2_zf,

    // Publication and MS checkpoint feedback.
    output logic                publish,
    output logic                publish_older,
    output logic                publish_older1,
    output logic                target_write,
    output logic                checkpoint,
    output logic                checkpoint_raw,
    output logic                fl3_checkpoint,
    output logic [1:0]          fl3_lane,
    output uop_tag_t            fl3_tag,
    output logic                checkpoint_continue_next,
    output logic                checkpoint_valid,
    output logic                checkpoint_continue,
    output logic [5:0]          checkpoint_elements,
    output logic                eom_out,
    output logic [4:0]          commit_index,
    output logic [4:0]          commit_left,
    output logic [31:0]         uops_retired,

    // Shared with 1630/1640/committed state: context and edge qualifiers.
    output macro_descriptor_t   context_macro,
    output logic                accept0,
    output logic                accept1,
    output logic                accept2,
    output logic                same_macro1_out,
    output logic                same_macro2_out,
    output logic                retire_accept,
    output logic                retire_publish,
    output logic                context_start,
    output logic                finish_ready,
    output logic                pair_ok,
    output logic                triple_ok,
    output logic                branch_in_macro,
    output logic                micro_br_in_macro,
    output logic                younger_has_recovery,
    output logic                branch_in_younger,
    output logic                younger2_has_recovery,
    output logic                branch_in_younger2,
    output logic                software_marker,
    output logic                stop_retired,
    output logic                rep_in_progress,
    output logic                macro_mid_retire,
    output retirement_payload_t last_payload
);
    macro_descriptor_t context_q;
    uop_tag_t end_tag_q, start_tag_q;
    logic [4:0] context_count_q;
    logic eom_q, instruction_active, macro_mid_q, macro0_has_store_q;
    logic finish, eligible0, macro0_has_store;
    logic exclusive0, exclusive1, exclusive2;
    logic near_branch0, near_branch1, near_branch2;
    logic same_macro1, same_macro2;
    logic macro0_can_pair, pair_1_1_ok, pair_1_2_ok, pair_2_1_ok;
    logic span_1_1_ok, span_1_2_ok, span_2_1_ok, span_ok;
    logic [1:0] accept_count;
    logic [2:0] pair_pop;
    retire_t u0, u1, u2;
    retirement_payload_t last_accepted_payload;

    typedef struct packed {
        logic valid;
        macro_descriptor_t macro;
        uop_tag_t tag;
        logic [4:0] count;
        logic eom;
        logic [7:0] fault;
    } cand_t;
    cand_t cands[5], start_cand, pf0, pf1;
    logic start_follow;

    function automatic logic exclusive_retire(input retire_t u);
        return u.kind inside {U_BR, U_MICROBRANCH, U_SEG, U_SYSTEM, U_STOP} ||
            (u.kind == U_FLAGS && u.op != 0);
    endfunction

    function automatic logic is_span_safe_uop(input retire_t u);
        return !exclusive_retire(u) && !u.flow_fl3 &&
               !(u.kind inside {U_FP, U_FP_PIPE}) &&
               !(u.kind == U_LD && (u.op inside {LD_FP_REAL32, LD_FP_REAL64})) &&
               !(u.kind == U_STD && u.op[4]) &&
               !is_fp_phys_reg(u.dest) && (u.dest != REG_FCC);
    endfunction

    function automatic logic [31:0] flags_mask_of(input retire_t u, input retirement_payload_t p);
        if (u.kind == U_FLAGS && u.op inside {FLAGS_STAGE, FLAGS_STAGE_IRQ, FLAGS_MOV_SYS, FLAGS_OR_SYS, FLAGS_AND_SYS,
                                              FLAGS_BTS_SYS, FLAGS_BTR_SYS, FLAGS_CMOV_SYS})
            return p.data[31:0];
        if (u.kind == U_FLAGS && u.op inside {5'd1, 5'd5, 5'd8, 5'd9, 5'd10, 5'd11, 5'd12, 5'd13})
            return 32'h0000_ffff;
        if (u.kind == U_FLAGS && u.op != 0) return 32'hffffffff;
        return unpack_flags(u.mask & p.flag_mask);
    endfunction

    function automatic logic [31:0] flags_data_of(input retire_t u, input retirement_payload_t p);
        if (u.kind == U_FLAGS && u.op inside {FLAGS_STAGE, FLAGS_STAGE_IRQ, FLAGS_MOV_SYS, FLAGS_OR_SYS, FLAGS_AND_SYS,
                                              FLAGS_BTS_SYS, FLAGS_BTR_SYS, FLAGS_CMOV_SYS}) return p.flags;
        if (u.kind == U_FLAGS && u.op != 0) return p.data[31:0];
        return p.flags;
    endfunction

    assign context_macro = context_q;
    assign u0 = payload0.u;
    assign u1 = payload1.u;
    assign u2 = payload2.u;
    assign exclusive0 = exclusive_retire(u0);
    assign exclusive1 = exclusive_retire(u1);
    assign exclusive2 = exclusive_retire(u2);
    assign near_branch0 = u0.kind == U_BR && u0.op != BR_ABSOLUTE;
    assign near_branch1 = u1.kind == U_BR && u1.op != BR_ABSOLUTE;
    assign near_branch2 = u2.kind == U_BR && u2.op != BR_ABSOLUTE;

    // -------------------------------------------------------------------------
    // Stage 93 — JEU recovery windows
    // -------------------------------------------------------------------------
    assign branch_in_macro = recovery_active && context_q.tag <= recovery_cutoff && recovery_cutoff < end_tag_q;
    assign micro_br_in_macro = micro_rec_active && context_q.streaming &&
        start_tag_q <= micro_rec_cutoff && micro_rec_cutoff < end_tag_q;
    assign younger_has_recovery = recovery_active &&
        queued_macro.tag <= recovery_cutoff &&
        recovery_cutoff < queued_tag + uop_tag_t'(queued_count);
    assign younger2_has_recovery = recovery_active &&
        queued1_macro.tag <= recovery_cutoff &&
        recovery_cutoff < queued1_tag + uop_tag_t'(queued1_count);

    // -------------------------------------------------------------------------
    // Stage 93 — acceptance, pairing (1+1, 1+2, 2+1, 1+1+1) and finish
    // -------------------------------------------------------------------------
    assign eligible0 = commit_left != 0 && payload_valid[0] &&
        payload0.macrotag == context_q.tag &&
        payload0.tag == start_tag_q + uop_tag_t'(commit_index);
    assign accept0 = retirement_enabled && !event_flush && !inst_bp_fault && eligible0;

    assign same_macro1 = (RETIRE_LANES >= 2) && commit_left >= 5'd2 && payload_valid[1] &&
        !exclusive0 && !u0.flow_fl3 && !exclusive1 &&
        (!u1.flow_fl3 || context_q.streaming) &&
        payload1.macrotag == context_q.tag &&
        payload1.tag == start_tag_q + uop_tag_t'(commit_index) + 16'd1;
    assign same_macro2 = (RETIRE_LANES >= 3) && same_macro1 && commit_left >= 5'd3 && payload_valid[2] &&
        !u1.flow_fl3 && !exclusive2 &&
        (!u2.flow_fl3 || context_q.streaming) &&
        payload2.macrotag == context_q.tag &&
        payload2.tag == start_tag_q + uop_tag_t'(commit_index) + 16'd2;
    assign same_macro1_out = same_macro1;
    assign same_macro2_out = same_macro2;

    assign macro0_has_store = macro0_has_store_q ||
        (u0.kind inside {U_STA, U_STD}) ||
        (same_macro1 && (u1.kind inside {U_STA, U_STD}));

    // Only block cross-macro pairing on `smc_block_pair` when macro0 actually commits a store
    // (or when `smc_force_single` signals a prior senior SMC hit awaiting an architectural boundary).
    // Also inhibit cross-macro pairing while a branch recovery is draining (`!recovery_active`)
    // so `rat_clear` never depends on the late `pair_ok` / `triple_ok` retirement_scan cones.
    assign macro0_can_pair = !single_step && !tf_active && !wp_active && !fe_sync_pending &&
        !smc_force_single && !(smc_block_pair && macro0_has_store) &&
        !recovery_active && !u0.flow_fl3 && !(same_macro1 && u1.flow_fl3) &&
        !context_q.streaming && !context_q.serial && !context_q.flags_state;

    assign pair_1_1_ok = (RETIRE_LANES >= 2) && macro0_can_pair && commit_left == 5'd1 && payload_valid[1] &&
        (!exclusive0 || near_branch0) && (!exclusive1 || near_branch1) && !u1.flow_fl3 &&
        queued_valid && queued_eom && queued_fault == 0 && queued_count == 5'd1 &&
        !queued_macro.streaming && !queued_macro.serial &&
        !queued_macro.flags_state && queued_macro.closed &&
        payload1.macrotag == queued_macro.tag && payload1.tag == queued_tag;

    assign pair_1_2_ok = (RETIRE_LANES >= 3) && macro0_can_pair && commit_left == 5'd1 &&
        payload_valid[1] && payload_valid[2] &&
        (!exclusive0 || near_branch0) && !exclusive1 && !exclusive2 &&
        !u1.flow_fl3 && !u2.flow_fl3 &&
        queued_valid && queued_eom && queued_fault == 0 && queued_count == 5'd2 &&
        !queued_macro.streaming && !queued_macro.serial &&
        !queued_macro.flags_state && queued_macro.closed &&
        payload1.macrotag == queued_macro.tag && payload1.tag == queued_tag &&
        payload2.macrotag == queued_macro.tag && payload2.tag == queued_tag + 16'd1;

    assign pair_2_1_ok = (RETIRE_LANES >= 3) && macro0_can_pair && commit_left == 5'd2 && same_macro1 &&
        payload_valid[2] && (!exclusive2 || near_branch2) && !u2.flow_fl3 &&
        queued_valid && queued_eom && queued_fault == 0 && queued_count == 5'd1 &&
        !queued_macro.streaming && !queued_macro.serial &&
        !queued_macro.flags_state && queued_macro.closed &&
        payload2.macrotag == queued_macro.tag && payload2.tag == queued_tag;

    // `pair_1_1_ok` already requires `queued_count == 1`, where `queued_macro.tag == queued_tag`,
    // so recovery in macro 1 reduces to a direct 16-bit equality test without `queued_count` CARRY8s.
    assign triple_ok = (RETIRE_LANES >= 3) && pair_1_1_ok && !(smc_block_pair && (u1.kind inside {U_STA, U_STD})) &&
        !(recovery_active && recovery_cutoff == queued_tag) && payload_valid[2] &&
        (!exclusive2 || near_branch2) && !u2.flow_fl3 &&
        queued1_valid && queued1_eom && queued1_fault == 0 && queued1_count == 5'd1 &&
        !queued1_macro.streaming && !queued1_macro.serial &&
        !queued1_macro.flags_state && queued1_macro.closed &&
        payload2.macrotag == queued1_macro.tag && payload2.tag == queued1_tag;

    // Cross-macro partial spanning (`span_1_2`, `span_1_1`, `span_2_1`): when `macro0`
    // finishes on lane 0 or lane 1 and `queued` (`cands[0]`) is a multi-uop fault-free
    // bounded integer macro (`count >= 2`), commit its leading 1–2 uops in the remaining
    // retirement lanes and start `cands[0]` at `commit_index = 1` or `2` next clock.
    logic queued_span_ok;
    assign queued_span_ok = ENABLE_SPAN && macro0_can_pair && !walk_active && !intr_or_trap_pending &&
        !clear && !event_hold && !event_flush && !assist_request && !replay_request &&
        !software_request && !fault_event &&
        (!exclusive0 || near_branch0) &&
        queued_valid && queued_eom && queued_fault == 0 &&
        !queued_macro.streaming && !queued_macro.serial &&
        !queued_macro.flags_state && queued_macro.closed &&
        cands[0].valid && (cands[0].fault == 0) &&
        (cands[0].macro.tag == queued_macro.tag) && (cands[0].tag == queued_tag) &&
        (cands[0].count == queued_count) && (cands[0].count == cands[0].macro.count) &&
        cands[0].macro.valid && cands[0].macro.closed && oldest.valid && (queued_tag == end_tag_q);

    assign span_1_2_ok = (RETIRE_LANES >= 3) && queued_span_ok && (commit_left == 5'd1) &&
        (queued_count >= 5'd3) && payload_valid[1] && payload_valid[2] &&
        is_span_safe_uop(u1) && is_span_safe_uop(u2) &&
        (payload1.macrotag == queued_macro.tag) && (payload1.tag == queued_tag) &&
        (payload2.macrotag == queued_macro.tag) && (payload2.tag == queued_tag + 16'd1);

    assign span_1_1_ok = (RETIRE_LANES >= 2) && queued_span_ok && (commit_left == 5'd1) &&
        (queued_count >= 5'd2) && !pair_1_2_ok && !span_1_2_ok && payload_valid[1] &&
        is_span_safe_uop(u1) &&
        (payload1.macrotag == queued_macro.tag) && (payload1.tag == queued_tag);

    assign span_2_1_ok = (RETIRE_LANES >= 3) && queued_span_ok && (commit_left == 5'd2) && same_macro1 &&
        (queued_count >= 5'd2) && !exclusive1 && payload_valid[2] &&
        is_span_safe_uop(u2) &&
        (payload2.macrotag == queued_macro.tag) && (payload2.tag == queued_tag);

    assign span_ok    = span_1_1_ok || span_1_2_ok || span_2_1_ok;
    assign pair_ok    = pair_1_1_ok || pair_1_2_ok || pair_2_1_ok;
    assign pair_macro = accept0 && pair_ok;
    assign triple_macro = accept0 && triple_ok;
    assign span_macro = accept0 && span_ok;
    assign macro0_ends_at_lane1 = accept0 && (pair_2_1_ok || span_2_1_ok);
    // Cross-macro pairing requires `!recovery_active`, so younger paired/tripled macros never carry recovery.
    assign branch_in_younger  = 1'b0;
    assign branch_in_younger2 = 1'b0;

    logic raw_accept1, raw_accept2;
    assign raw_accept1 = same_macro1 || pair_1_1_ok || pair_1_2_ok || span_1_1_ok || span_1_2_ok;
    assign raw_accept2 = same_macro2 || pair_1_2_ok || pair_2_1_ok || triple_ok || span_1_2_ok || span_2_1_ok;
    assign accept1 = accept0 && raw_accept1;
    assign accept2 = accept0 && raw_accept2;
    assign payload_ready = {accept2, accept1, accept0};
    assign accept_count = accept2 ? 2'd3 : accept1 ? 2'd2 : accept0 ? 2'd1 : 2'd0;

    // 93: compute last_payload / publish_end_tag off accept0/inst_bp_fault and span_ok
    // (which carries fault_event -> fault_bram_ready) so store_queue commit bounds
    // evaluate in parallel with breakpoint and fault-BRAM checks.
    // When `span_ok` is active, `queued` has not finished yet so `store_queue` commits only `macro0`.
    logic publish_use_lane2, publish_use_lane1;
    assign last_payload = same_macro2 ? payload2 :
        same_macro1 ? payload1 : payload0;
    assign last_accepted_payload = raw_accept2 ? payload2 : raw_accept1 ? payload1 : payload0;
    assign publish_use_lane2 = same_macro2 || pair_1_2_ok || pair_2_1_ok || triple_ok;
    assign publish_use_lane1 = same_macro1 || pair_1_1_ok;
    assign publish_end_tag = publish_use_lane2 ? payload2.tag :
                             publish_use_lane1 ? payload1.tag : payload0.tag;

    assign finish_ready = eligible0 && (commit_left == 5'd1 ||
        (same_macro1 && commit_left == 5'd2) ||
        (same_macro2 && commit_left == 5'd3));
    assign finish = retirement_enabled && !event_flush && finish_ready;
    assign software_marker = eligible0 && u0.kind == U_SYSTEM && u0.op == SYSTEM_SOFT_EVENT;
    assign stop_retired = u0.kind == U_STOP || (accept1 && u1.kind == U_STOP) || (accept2 && u2.kind == U_STOP);

    assign retire_accept = !(event_flush || software_request || assist_request || replay_request || fault_event) && accept0;
    assign retire_publish = retire_accept && publish;
    assign context_start = start_valid && (!instruction_active || publish);

    // -------------------------------------------------------------------------
    // Stages 92/93 — next context and result-read prefetch
    // -------------------------------------------------------------------------
    // 92/93: map registered scanner lookahead slots for start and 2-deep prefetch.
    always_comb begin : map_candidates
        cands[0] = '{candidate_valid,  candidate_macro,  candidate_tag,  candidate_count,  candidate_eom,  candidate_fault};
        cands[1] = '{candidate1_valid, candidate1_macro, candidate1_tag, candidate1_count, candidate1_eom, candidate1_fault};
        cands[2] = '{candidate2_valid, candidate2_macro, candidate2_tag, candidate2_count, candidate2_eom, candidate2_fault};
        cands[3] = '{candidate3_valid, candidate3_macro, candidate3_tag, candidate3_count, candidate3_eom, candidate3_fault};
        cands[4] = '{candidate4_valid, candidate4_macro, candidate4_tag, candidate4_count, candidate4_eom, candidate4_fault};
    end

    assign pair_pop = finish ? (triple_macro ? 3'd2 : pair_macro ? 3'd1 : 3'd0) : 3'd0;
    assign start_cand_idx = pair_pop;
    assign start_cand = cands[pair_pop];
    assign start_skip = (!span_macro) ? 2'd0 : (span_1_2_ok ? 2'd2 : 2'd1);
    assign start_tag = start_cand.tag + uop_tag_t'(start_skip);
    assign start_macro_tag = start_cand.macro.tag;
    assign start_count = start_cand.count - {3'd0, start_skip};

    // 92/93: verify contiguous tag follow across active finish + paired macros.
    always_comb begin : check_start_follow
        uop_tag_t expected_next_tag;
        if (!finish) begin
            expected_next_tag = oldest_tag;
            start_follow = start_cand.tag == expected_next_tag;
        end else if (triple_macro) begin
            expected_next_tag = cands[1].tag + uop_tag_t'(cands[1].count);
            start_follow = cands[0].valid && cands[0].fault == 0 &&
                cands[1].valid && cands[1].fault == 0 &&
                cands[1].tag == cands[0].tag + uop_tag_t'(cands[0].count) &&
                start_cand.tag == expected_next_tag;
        end else if (pair_macro) begin
            expected_next_tag = cands[0].tag + uop_tag_t'(cands[0].count);
            start_follow = cands[0].valid && cands[0].fault == 0 &&
                start_cand.tag == expected_next_tag;
        end else begin
            expected_next_tag = end_tag_q;
            start_follow = start_cand.tag == expected_next_tag;
        end
    end

    assign start_valid = reset_n && !init_valid && !faulted && !halted &&
        !event_hold && !event_flush && !assist_request && !inst_bp_fault &&
        (commit_left == 0 || (finish && !clear && !single_step && !wp_active &&
            last_accepted_payload.u.kind != U_STOP)) &&
        start_cand.valid && start_ready &&
        start_cand.macro.valid && (start_cand.macro.streaming || start_cand.macro.closed) &&
        oldest.valid && start_follow &&
        (start_cand.macro.streaming ?
            (start_cand.macro.tag == oldest.tag && start_cand.count >= 5'd1 && start_cand.count <= 5'(RETIRE_LANES)) :
            start_cand.count == start_cand.macro.count) &&
        start_cand.fault == 0;

    // 92/93: select up to (RETIRE_LANES-1) younger prefetch rows (1+1+1, 2+1, 1+2, or 1+1).
    always_comb begin : prefetch_source
        logic pf0_ok, pf1_ok;
        uop_tag_t active_end_tag;
        if (start_valid) begin
            pf0 = cands[pair_pop + 3'd1];
            pf1 = cands[pair_pop + 3'd2];
            active_end_tag = start_cand.tag + uop_tag_t'(start_cand.count);
        end else begin
            pf0 = cands[0];
            pf1 = cands[1];
            active_end_tag = end_tag_q;
        end

        pf0_ok = (RETIRE_LANES >= 2) && pf0.valid && pf0.eom && pf0.fault == 0 &&
            (ENABLE_SPAN ? (pf0.count >= 5'd1) :
                           (pf0.count == 5'd1 || ((RETIRE_LANES >= 3) && pf0.count == 5'd2))) &&
            !pf0.macro.streaming && !pf0.macro.serial &&
            !pf0.macro.flags_state && pf0.tag == active_end_tag;

        pf1_ok = (RETIRE_LANES >= 3) && pf0_ok && pf0.count == 5'd1 &&
            pf1.valid && pf1.eom && pf1.fault == 0 && pf1.count == 5'd1 &&
            !pf1.macro.streaming && !pf1.macro.serial &&
            !pf1.macro.flags_state && pf1.tag == (pf0.tag + 16'd1);

        prefetch_valid = pf0_ok && (start_valid || (instruction_active && commit_left != 0));
        prefetch_tag = pf0.tag;
        prefetch_macro = pf0.macro.tag;
        if (!pf0_ok) begin
            prefetch_count = 2'd0;
            prefetch1_macro = pf0.macro.tag;
        end else if (ENABLE_SPAN ? (pf0.count >= 5'd2) : (pf0.count == 5'd2)) begin
            prefetch_count = 2'd2;
            prefetch1_macro = pf0.macro.tag;
        end else if (pf1_ok) begin
            prefetch_count = 2'd2;
            prefetch1_macro = pf1.macro.tag;
        end else begin
            prefetch_count = 2'd1;
            prefetch1_macro = pf0.macro.tag;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 93 — releases, RAT/RRF ports and publication
    // -------------------------------------------------------------------------
    assign serial_release = publish && (context_q.serial || (pair_macro && queued_macro.serial));
    assign muldiv_release = publish && (context_q.md || (pair_macro && queued_macro.md) ||
        (triple_macro && queued1_macro.md));
    assign flags_state_release = publish && (context_q.flags_state ||
        (pair_macro && queued_macro.flags_state));
    assign release_valid = finish && !software_request;
    assign release_tag = start_tag_q;
    assign release_macro = context_q.tag;
    assign release_count = context_count_q +
        (pair_macro ? queued_count : 5'd0) +
        (triple_macro ? queued1_count : 5'd0);
    assign target_write = accept0 && (u0.kind == U_BR ||
        (u0.kind == U_SYSTEM && u0.op == SYSTEM_SET_NEXT_IP));

    // 93: acceptance qualifies writes across all RETIRE_LANES retirement lanes.
    always_comb begin : retire_ports
        for (int lane = 0; lane < RETIRE_LANES; lane++) begin
            retirement_payload_t p;
            logic accepted;
            p = lane == 0 ? payload0 : lane == 1 ? payload1 : payload2;
            accepted = lane == 0 ? accept0 : lane == 1 ? accept1 : accept2;
            rat_retire[lane] = accepted;
            rat_retire_tag[lane] = p.tag;
            rat_retire_flags[lane] = accepted && p.u.mask != 0;
            rat_retire_flags_raw[lane] = p.u.mask != 0;
            rrf_write[lane] = accepted && p.u.dest != 6'(NONE);
            rrf_destination[lane] = p.u.dest;
            rrf_write_data[lane] = p.data;
            rrf_write_fp_hi[lane] = p.fp_hi;
            rrf_write_lane[lane] = p.u.lane;
            rrf_write_local_flags[lane] = p.local_flags;
            rrf_write_count_packet[lane] = p.count_packet;
            rrf_flags_write[lane] = accepted && (p.u.mask != 0 ||
                (p.u.kind == U_FLAGS && p.u.op != 0));
            rrf_flags_mask[lane] = flags_mask_of(p.u, p);
            rrf_flags_data[lane] = flags_data_of(p.u, p);
        end
    end

    logic [31:0] fl3_asz_mask, fl3_elem_done, fl3_next_ecx, eff_ecx;
    logic [1:0] fl3_elem_shift;
    logic [5:0] fl3_step_elements;
    logic fl3_hit_raw, fl3_hit, fl3_continue, eff_tmp2_zf;
    retirement_payload_t fl3_payload;

    // 93: locate the retiring [Fl3] uop across lanes 0..2 and forward same-cycle ECX / T2 ZF.
    // Keep fl3_hit_raw / fl3_payload off accept0/inst_bp_fault so checkpoint_tag stays fast.
    always_comb begin : fl3_select
        fl3_hit_raw = 1'b0;
        fl3_lane = 2'd0;
        fl3_payload = payload0;
        if (u0.flow_fl3) begin
            fl3_hit_raw = !payload0.suppressed;
            fl3_lane = 2'd0;
            fl3_payload = payload0;
        end else if (same_macro1 && u1.flow_fl3) begin
            fl3_hit_raw = !payload1.suppressed;
            fl3_lane = 2'd1;
            fl3_payload = payload1;
        end else if (same_macro2 && u2.flow_fl3) begin
            fl3_hit_raw = !payload2.suppressed;
            fl3_lane = 2'd2;
            fl3_payload = payload2;
        end
        fl3_hit = accept0 && fl3_hit_raw;
        eff_ecx = current_ecx;
        eff_tmp2_zf = tmp2_zf;
        for (int lane = 0; lane < RETIRE_LANES; lane++) begin
            if (rrf_write[lane]) begin
                if (rrf_destination[lane] == 6'd1) begin
                    case (rrf_write_lane[lane].size)
                        2'd0: if (rrf_write_lane[lane].high8) eff_ecx[15:8] = rrf_write_data[lane][7:0];
                              else                            eff_ecx[7:0]  = rrf_write_data[lane][7:0];
                        2'd1: eff_ecx[15:0] = rrf_write_data[lane][15:0];
                        default: eff_ecx    = rrf_write_data[lane][31:0];
                    endcase
                end
                if (rrf_destination[lane] == 6'(T2))
                    eff_tmp2_zf = rrf_write_local_flags[lane].value[3];
            end
        end
    end

    assign publish = finish && eom_q && !software_request;
    assign publish_older = publish && pair_macro;
    assign publish_older1 = publish && triple_macro;
    assign eom_out = eom_q;
    assign fl3_checkpoint = fl3_hit && context_q.streaming && context_q.string_bytes != 3'd0;
    assign fl3_tag = fl3_payload.tag;
    assign checkpoint = fl3_checkpoint;
    assign checkpoint_raw = fl3_hit_raw && context_q.streaming && context_q.string_bytes != 3'd0;
    assign fl3_asz_mask = context_q.addr32 ? 32'hffff_ffff : 32'h0000_ffff;
    assign fl3_elem_shift = context_q.string_bytes == 3'd4 ? 2'd2 :
                            context_q.string_bytes == 3'd2 ? 2'd1 : 2'd0;
    assign fl3_elem_done = fl3_payload.data[31:0] >> fl3_elem_shift;
    assign fl3_step_elements = (fl3_payload.u.dest == 6'(T1)) ? (6'd32 >> fl3_elem_shift) : 6'd1;
    assign fl3_next_ecx = (fl3_payload.u.dest == 6'(T1) ? (eff_ecx - fl3_elem_done) : eff_ecx) & fl3_asz_mask;
    assign fl3_continue = (fl3_next_ecx != 32'd0) &&
        (context_q.rep_compare == 2'd0 || (eff_tmp2_zf == (context_q.rep_compare == 2'd2)));
    assign checkpoint_continue_next = fl3_continue;
    assign macro_mid_retire = macro_mid_q;

    // 93 commit and 91 pointer feedback: advance only the accepted prefix.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            context_q <= '0;
            end_tag_q <= 0;
            start_tag_q <= 0;
            context_count_q <= 0;
            eom_q <= 0;
            instruction_active <= 0;
            macro_mid_q <= 0;
            macro0_has_store_q <= 0;
            checkpoint_valid <= 0;
            checkpoint_continue <= 0;
            checkpoint_elements <= 6'd1;
            commit_index <= 0;
            commit_left <= 0;
            uops_retired <= 0;
            rep_in_progress <= 0;
        end else begin
            automatic logic [4:0] macro0_step;
            macro0_step = (pair_2_1_ok || span_2_1_ok) ? 5'd2 :
                          (pair_macro || span_macro)   ? 5'd1 : 5'(accept_count);
`ifndef SYNTHESIS
            assert (!span_macro || start_valid)
                else $fatal(1, "retire_commit span_macro committed younger uops without starting next macro");
`endif
            checkpoint_valid <= 0;
            if (event_flush || software_request || assist_request || replay_request) begin
                instruction_active <= 0;
                macro_mid_q <= 0;
                macro0_has_store_q <= 0;
                commit_left <= 0;
                rep_in_progress <= 0;
            end else if (fault_event) begin
                instruction_active <= 0;
                macro_mid_q <= 0;
                macro0_has_store_q <= 0;
                rep_in_progress <= 0;
            end else if (accept0) begin
                if (checkpoint) begin
                    checkpoint_valid <= 1;
                    checkpoint_continue <= checkpoint_continue_next;
                    checkpoint_elements <= fl3_step_elements;
                    rep_in_progress <= checkpoint_continue_next;
                end
                assert (oldest.valid && oldest.tag == context_q.tag &&
                        (context_q.streaming || oldest.count == context_q.count))
                else $fatal(1, "Retirement lost its reserved macro");
                commit_left <= commit_left - macro0_step;
                commit_index <= commit_index + macro0_step;
                uops_retired <= uops_retired + 32'(accept_count);
                if (publish) begin
                    instruction_active <= 0;
                    macro_mid_q <= 0;
                    macro0_has_store_q <= 0;
                    rep_in_progress <= 0;
                end else if (checkpoint && checkpoint_continue_next) begin
                    macro_mid_q <= 0;
                    macro0_has_store_q <= 0;
                end else begin
                    macro_mid_q <= 1;
                    if ((u0.kind inside {U_STA, U_STD}) ||
                        (accept1 && same_macro1 && (u1.kind inside {U_STA, U_STD})) ||
                        (accept2 && same_macro2 && (u2.kind inside {U_STA, U_STD})))
                        macro0_has_store_q <= 1;
                end
            end
            if (start_valid) begin
                if (instruction_active && !publish)
                    assert (start_cand.macro.tag == context_q.tag && start_cand.macro.streaming)
                    else $fatal(1, "Retirement replaced an unfinished instruction context");
                instruction_active <= 1;
                if (start_skip != 2'd0) begin
                    macro_mid_q <= 1'b1;
                    macro0_has_store_q <=
                        (span_1_2_ok && ((u1.kind inside {U_STA, U_STD}) || (u2.kind inside {U_STA, U_STD}))) ||
                        (span_1_1_ok && (u1.kind inside {U_STA, U_STD})) ||
                        (span_2_1_ok && (u2.kind inside {U_STA, U_STD}));
                end else if (!instruction_active || publish) begin
                    macro0_has_store_q <= 0;
                end
                context_q <= start_cand.macro;
                end_tag_q <= start_cand.tag + uop_tag_t'(start_cand.count);
                start_tag_q <= start_cand.tag;
                context_count_q <= start_cand.count;
                eom_q <= start_cand.eom;
                commit_left <= start_cand.count - {3'd0, start_skip};
                commit_index <= {3'd0, start_skip};
            end
        end
    end
endmodule
