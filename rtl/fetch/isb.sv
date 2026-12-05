// IFU instruction streaming buffer: US5721855 Fig. 4 block 410 with the
// ITLB 445, stages 11–13 (C7 §§7.3.1–7.3.2, Figs. 7.4, 7.6; US5630083 Fig. 8).
// The 32-byte ISB is two ping-pong 16-byte halves holding sequential or
// predicted-target bytes, each with its fill identity, ILD marks and captured
// BTB record. Stage 11 admits the next-IP 450 selection into a free or
// reclaimable half; stage 12 holds and commits the same identified request
// through the identity-mapped ITLB; stage 13 installs the fill, captures the
// BTB 124 result for its owning half, and writes ILD marks only for matching
// resident line versions. Stage 14 (the IFBR 470) reads the registered state.
// z86 deviations: the ITLB is identity mapped; the instruction cache 420 is
// an uncached stand-in at the z86 top, answering request_*/response_*.
//
// Signal map: ISB halves → state_q.lines (bytes, count, marks, prediction);
// held target → state_q.target_*; stage-12 request → state_q.held/address/id;
// ILD mark cursor → state_q.mark_pc; replacement policy → spare_half,
// target_slot, wanted; "Prediction Info to IFU" → btb_result_q/stage13_*.
// Read the file as: key state, stage 11 admission, stage 12 request,
// stage 13 fill/marks/BTB capture, then the redirect state and the register.
module isb
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter bit ENABLE_DEVICE_MMIO = 0,
    parameter logic [31:0] EPOCH_LIMIT = 32'h0fffffff,
    parameter bit HAS_PREDECODE = 0
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        init_valid,
    input  logic [31:0] init_ip,
    input  logic [31:0] cs_base,
    input  logic [31:0] cs_base_p16 = 32'd0,
    input  logic        code32,
    input  logic        a20_enable,
    input  logic        phys_a20_enable,
    input  logic        paging_enable = 1'b0,
    input  logic        user_mode = 1'b0,
    input  logic        cr4_pge = 1'b0,
    input  logic        itlb_inv_valid = 1'b0,
    input  logic [3:0]  itlb_inv_cmd = 4'd0,
    input  tlb_fill_t   itlb_fill = '0,
    output pmh_req_t    pmh_i_req,
    input  pmh_resp_t   pmh_i_resp = '0,
    input  logic        stop_fetch,
    input  logic        device_mmio_enable,
    input  logic [31:0] device_mmio_base,
    input  logic [31:0] device_mmio_mask,

    // Fetch address control: redirect, prefetch hint, taken-branch hold and
    // the registered request to revisit resident, unmarked bytes.
    input  logic        redirect_valid,
    input  logic [31:0] redirect_pc,
    input  logic [31:0] restart_pc,         // redirect_pc whenever the redirect retains blocks.
    input  logic        retain_blocks,      // Preserve matching lines on a same-CS recovery redirect.
    input  logic        prefetch_valid,     // Prepare a target in either available ISB half.
    input  logic [31:0] prefetch_pc,
    input  logic        hold_sequential,    // Suppress dead fall-through lookahead after a taken prediction.
    input  logic        mark_retry_valid,
    input  logic [31:0] mark_retry_pc,

    // Pointer logic 440: ID window cursor, its two blocks and a restart's blocks.
    input  logic [31:0] next_pc,
    input  logic [31:0] head_line,
    input  logic [31:0] head_linear,
    input  logic [31:0] next_line,
    input  logic [31:0] next_linear,
    input  logic [31:0] next2_line,
    input  logic [31:0] redirect_head,
    input  logic [31:0] redirect_next,

    // Next-IP 450, stage 11: the ISB's gates out, the selected lookup in,
    // the admitted lookup back to the stream cursor.
    output fetch_state_t state,
    output logic [31:0] target_line,
    output logic [31:0] target_next_line,
    output logic        head_predicted_taken,
    output logic        next_predicted_taken,
    output logic        target_predicted_taken,
    output logic        target_slot_available,
    output logic        target_next_slot_available,
    output logic        lookahead2_slot_available,
    output logic        target_btb_inflight,
    output logic        target_next_btb_inflight,
    output logic        stage13_taken,      // Stage-13 BTB feedback to the next-IP mux.
    output logic [31:0] stage13_target,
    output logic        spec_rsb_push,      // Stage-13/14 speculative CALL push to BAC RSB.
    output logic        spec_rsb_pop,       // Stage-13/14 speculative RET pop to BAC RSB.
    output logic [31:0] spec_rsb_return_pc,
    input  fetch_select_t selected,
    input  logic [31:0] selected_linear,
    input  logic [31:0] selected_physical,
    input  int          selected_resident,  // Half holding the selected line, or -1.
    output logic        candidate_valid,
    output logic [31:0] candidate_ip,

    // BTB 124 (branch_target_buffer, Fig. 6): stage-11 pre-lookup / stage-12 lookup
    // address out, stage-13 result in. Training invalidates resident ISB predictions here.
    input  logic        predictor_clear,
    input  logic        predictor_train,
    input  logic        predictor_conditional = 1'b0,
    input  logic        predictor_taken = 1'b1,
    input  logic        predictor_mispredict = 1'b0,
    input  logic [31:0] predictor_pc,
    output logic [31:0] btb_lookup_next_pc,
    output logic [31:0] btb_lookup_pc,
    input  btb_block_t  btb_lookup_result,
    input  logic        return_pin_refresh = 1'b0,
    input  logic        return_pin_valid = 1'b0,
    input  logic [31:0] return_pin_pc = 32'd0,

    // ILD 465 and IFBR 470: registered halves and window cursor out,
    // stage-13 marks in (accepted only for matching line IDs).
    output fetch_state_t state_view,
    input  logic        mark_busy,          // A marking pass is in flight; the cursor is spoken for.
    input  fetch_mark_result_t mark_result,

    // Instruction cache 420 stand-in: stage-11 VIPT lookup, stage-12
    // request, stage-13 response. Old-epoch fills drain without reviving
    // discarded lines.
    output logic         lookup_valid,
    output logic [31:0]  lookup_linear,
    output logic [31:0]  lookup_id,
    output logic         request_valid,
    input  logic         request_ready,
    output logic [31:0]  request_address,
    output logic [31:0]  request_id,        // Epoch/slot identity; pairs a fill with its owner.
    input  logic         response_valid,
    output logic         response_ready,
    input  logic [31:0]  response_id,
    input  logic [127:0] response_data,
    input  ild_byte_pre_t [15:0] response_pre = '0
);
    localparam int HALVES = FETCH_HALVES;
    localparam int LINES = FETCH_LINES;
    ild_byte_pre_t [15:0] eff_response_pre;
    assign eff_response_pre = HAS_PREDECODE ? response_pre : ild_predecode_line(response_data);

    // ---- Key state: ISB 410 halves and the stage-12 request ------------------
    // Two ping-pong halves hold sequential or predicted-target bytes. ID's
    // grab releases the old sequential window for target replacement.
    typedef fetch_line_t line_t;
    typedef fetch_state_t state_t;
    state_t state_q, state_d, redirect_state_d;
    logic [31:0] eff_cs_base_p16;
    assign eff_cs_base_p16 = (cs_base_p16 != 32'd0 || cs_base == 32'hffff_fff0) ? cs_base_p16 : (cs_base + 32'd16);
    // 13: write-once / CE-only line bytes, predecode, BTB payload, and ILD marks,
    // decoupled from `state_d` / `redirect_state_d` / `init_valid` / `reset_n` sync-reset
    // muxes (kills the fo=262 `/R` pin bottleneck across ~1,530 ISB payload FFs).
    (* extract_reset = "no" *) logic [127:0]                  line_data_q[LINES];
    (* extract_reset = "no" *) ild_byte_pre_t [15:0]          line_pre_q[LINES];
    (* extract_reset = "no" *) btb_block_t                    line_pred_q[LINES];
    (* extract_reset = "no" *) instruction_byte_mark_t [15:0] line_marks_q[LINES];
    logic [LINES-1:0]                                         line_marks_any_q, line_marks_any_d;
    logic [LINES-1:0]                                         mark_write_line_c;
    logic [LINES-1:0]                                         redir_is_head_c, redir_is_next_c, redir_is_victim_c;
    logic                                                     redir_keep_marks_c, redir_keep_next_marks_c;
    btb_block_t                                               cur_pred[LINES];
    instruction_byte_mark_t [15:0]                            cur_marks[LINES];
    logic [31:0] stage12_linear_q;           // Admitted lookup, held for the ITLB.
    logic stage12_a20_q;
    // BTB request two clocks ahead of its stage-13 result, and that result.
    typedef struct packed {
        logic valid;
        logic stream;
        logic [31:0] pc, physical, id;
    } btb_request_t;
    (* max_fanout = 32 *) btb_request_t btb_request_q;
    btb_request_t btb_request_d, btb_result_owner_q;
    btb_block_t btb_result_q;
    // Stage-11 admission into a half.
    logic [31:0] candidate_address, candidate_id;
    int candidate_slot;
    logic btb_owner_valid;
    // 11/13: attach CE-only line bytes/predecode/prediction/marks to registered ISB views.
    always_comb begin : bind_state_out
        state = state_q;
        for (int line = 0; line < LINES; line++) begin
            cur_pred[line]       = line_pred_q[line];
            cur_pred[line].valid = state_q.lines[line].prediction.valid;
            cur_marks[line]      = line_marks_any_q[line] ? line_marks_q[line] : '0;
            state.lines[line].data       = line_data_q[line];
            state.lines[line].pre        = line_pre_q[line];
            state.lines[line].prediction = cur_pred[line];
            state.lines[line].marks      = cur_marks[line];
        end
    end

    // ---- Stage 11 — replacement policy and next-IP gates ---------------------
    function automatic line_t clear_line_ctrl(input line_t old_line);
        line_t res;
        logic unused_old;
        unused_old = old_line.valid;
        res = '0;
        return res;
    endfunction

    // Shared Stage-13 line fill & speculative-target installation helpers.
    function automatic line_t install_filled_line(input line_t old_line, input logic is_pf, input logic [3:0] pf_err);
        line_t res;
        res                 = old_line;
        res.pending         = 1'b0;
        res.valid           = 1'b1;
        res.page_fault      = is_pf;
        res.pf_error        = is_pf ? pf_err : 4'd0;
        res.marks           = '0;
        res.marks_from_zero = 1'b0;
        return res;
    endfunction

    function automatic void set_spec_target(
        inout state_t       s,
        input logic [31:0]  t_pc,
        input logic         force_reset
    );
        logic [31:0] t_next_pc;
        t_next_pc = (FETCH_HALVES >= 3) ? fetch_successor_block_pc(t_pc, cs_base, code32) : 32'd0;
        if (!state_q.target_valid || state_q.target_pc != t_pc) begin
            for (int l = 0; l < LINES; l++)
                if (s.lines[l].mark_epoch == (state_q.mark_epoch + 2'd1))
                    s.lines[l].marks_self_only = 1'b1;
        end
        if (force_reset || !state_q.target_valid || state_q.target_pc != t_pc) begin
            s.target_mark_attempted = 1'b0;
            s.target_next_rescan    = 1'b0;
            s.target_deferred       = 1'b0;
        end
        s.target_valid        = 1'b1;
        s.target_pc           = t_pc;
        s.target_raw_lin      = cs_base + fetch_offset_mask(t_pc, code32);
        s.target_next_pc      = (FETCH_HALVES >= 3) ? t_next_pc : 32'd0;
        s.target_next_raw_lin = (FETCH_HALVES >= 3) ? (cs_base + fetch_offset_mask(t_next_pc, code32)) : 32'd0;
    endfunction

    function automatic logic is_device(input logic [31:0] address);
        return ENABLE_DEVICE_MMIO &&
            (is_vga_window(address) ||
             is_device_mmio(address, device_mmio_enable, device_mmio_base, device_mmio_mask));
    endfunction

    // 11: the held target's block and whether the window's head block
    // predicts a taken branch (or still has its BTB lookup in flight while
    // both ISB halves are valid, so speculative sequential lookahead does not
    // evict a preserved victim line like CALL/RET before BTB resolves).
    // Keep `head_actually_taken` separate from `head_btb_inflight` so
    // `target_slot()` only reclaims `next_line` when a taken branch actually
    // ends inside `head_line` (never evicting `next_line` under a split branch).
    logic head_actually_taken;
    assign target_line      = a20(state_q.target_raw_lin, a20_enable) & 32'hffff_fff0;
    assign target_next_line = a20(state_q.target_next_raw_lin, a20_enable) & 32'hffff_fff0;
    assign target_btb_inflight =
        (btb_request_q.valid && btb_request_q.physical == target_line && btb_request_q.pc == state_q.target_raw_lin) ||
        (btb_result_owner_q.valid && btb_result_owner_q.physical == target_line && btb_result_owner_q.pc == state_q.target_raw_lin);
    assign target_next_btb_inflight =
        (btb_request_q.valid && btb_request_q.physical == target_next_line && btb_request_q.pc == state_q.target_next_raw_lin) ||
        (btb_result_owner_q.valid && btb_result_owner_q.physical == target_next_line && btb_result_owner_q.pc == state_q.target_next_raw_lin);
    always_comb begin
        logic head_valid_any, head_pred_covers, all_halves_valid, head_btb_inflight;
        head_actually_taken = 0;
        head_predicted_taken = 0;
        next_predicted_taken = 0;
        target_predicted_taken = 0;
        head_valid_any = 0;
        head_pred_covers = 0;
        all_halves_valid = 1;
        for (int half = 0; half < HALVES; half++) begin
            if (!state_q.lines[half].valid) all_halves_valid = 0;
            if (state_q.lines[half].valid && state_q.lines[half].base == head_line) begin
                head_valid_any = 1;
                if (btb_result_covers(cur_pred[half], head_linear)) begin
                    head_pred_covers = 1;
                    if (cur_pred[half].taken) begin
                        head_actually_taken = 1;
                        head_predicted_taken = 1;
                    end
                end
            end
            if (state_q.lines[half].valid && state_q.lines[half].base == next_line &&
                    btb_result_covers(cur_pred[half], next_linear) &&
                    cur_pred[half].taken)
                next_predicted_taken = 1;
            if (state_q.lines[half].valid && state_q.lines[half].base == target_line &&
                    btb_result_covers(cur_pred[half], state_q.target_raw_lin) &&
                    cur_pred[half].taken)
                target_predicted_taken = 1;
        end
        head_btb_inflight = (btb_request_q.valid && btb_request_q.physical == head_line) ||
                            (btb_result_owner_q.valid && btb_result_owner_q.physical == head_line);
        if (head_valid_any && !head_pred_covers && all_halves_valid && head_btb_inflight)
            head_predicted_taken = 1;
    end

    // A block is still wanted while the window or the grabbed target needs it.
    // An arriving prediction counts on its own capture edge, so a backward
    // target resident in the line just left is not replaced underneath it
    // (C7 Fig. 7.6). Precompute per-half `wanted` / `next2` predicates once so
    // `spare_half()` and `target_slot()` never duplicate 32-bit add/compare cones.
    // 11: precompute per-half retention flags for replacement selection.
    // When `prefetch_valid && !state_q.target_valid`, protect resident valid halves
    // from speculative block+2 lookahead without cascading a 32-bit `prefetch_pc`
    // CARRY8 address calculation into `line_wanted -> lookahead2_slot_available`.
    logic [HALVES-1:0] line_is_head, line_is_next, line_is_next2, line_is_target, line_is_target_next, line_wanted;
    always_comb begin : precompute_wanted
        for (int half = 0; half < HALVES; half++) begin
            logic [31:0] b;
            b = state_q.lines[half].base;
            line_is_head[half]        = (b == head_line);
            line_is_next[half]        = (b == next_line);
            line_is_next2[half]       = (HALVES >= 3) && (b == next2_line);
            line_is_target[half]      = state_q.target_valid && (b == target_line);
            line_is_target_next[half] = (HALVES >= 3) && state_q.target_valid && (b == target_next_line);
            line_wanted[half]   = line_is_head[half] || line_is_next[half] ||
                line_is_target[half] ||
                (hold_sequential && line_is_target_next[half]) ||
                (prefetch_valid && !state_q.target_valid && state_q.lines[half].valid);
        end
    end

    // Non-evicting spare slot for speculative block+2 lookahead: never reclaims
    // a resident speculative target line (only free or genuinely unwanted halves).
    function automatic int spare_half_clean();
        spare_half_clean = -1;
        for (int half = 0; half < HALVES; half++)
            if (!state_q.lines[half].valid && !state_q.lines[half].pending)
                return half;
        for (int half = 0; half < HALVES; half++)
            if (!state_q.lines[half].pending && !line_wanted[half] && !line_is_next2[half])
                return half;
        for (int half = 0; half < HALVES; half++)
            if (!state_q.lines[half].pending && !line_wanted[half])
                return half;
    endfunction
    assign lookahead2_slot_available = spare_half_clean() >= 0;

    // US5630083: refill a free half, else the half entirely behind the window.
    // A pending half is never stolen, so an accepted request keeps its slot
    // until its response lands or a redirect drops it.
    function automatic int spare_half();
        spare_half = spare_half_clean();
        if (spare_half >= 0) return spare_half;
        // A split instruction may need both halves. Reclaim a speculative
        // target rather than deadlock; defer refetching it until ID's grab.
        if (!hold_sequential || (mark_retry_valid && mark_retry_pc == next_pc)) begin
            for (int half = 0; half < HALVES; half++)
                if (!state_q.lines[half].pending && !line_is_head[half] && !line_is_next[half])
                    return half;
        end
    endfunction

    // Where a speculative target may land: a spare half, else a non-pending
    // half this policy allows reclaiming. The request gate and the slot
    // assignment below must agree, or a target can win the next-IP mux with
    // nowhere to go and starve every lower-priority request behind it.
    function automatic int target_slot();
        target_slot = spare_half();
        for (int half = 0; half < HALVES; half++)
            if (target_slot < 0 && !state_q.lines[half].pending &&
                    (hold_sequential || ((head_actually_taken ||
                     (stage13_taken && btb_result_owner_q.physical == head_line)) &&
                     !line_is_head[half])))
                target_slot = half;
    endfunction
    assign target_slot_available = target_slot() >= 0;

    // Where a speculative target+16 block may land: never evict `target_line`
    // or a pending half, and only reclaim wanted sequential lines when
    // `hold_sequential` or `head_actually_taken` (never reclaiming `head_line`
    // while `!hold_sequential`).
    function automatic int target_next_slot();
        target_next_slot = -1;
        for (int half = 0; half < HALVES; half++)
            if (!state_q.lines[half].valid && !state_q.lines[half].pending)
                return half;
        for (int half = 0; half < HALVES; half++)
            if (!state_q.lines[half].pending && !line_wanted[half] && !line_is_next2[half])
                return half;
        for (int half = 0; half < HALVES; half++)
            if (!state_q.lines[half].pending && !line_wanted[half])
                return half;
        for (int half = 0; half < HALVES; half++)
            if (!state_q.lines[half].pending && !line_is_target[half] &&
                (hold_sequential || (head_actually_taken && !line_is_head[half])))
                return half;
    endfunction
    assign target_next_slot_available = target_next_slot() >= 0;

    logic [31:0] itlb_physical, stage12_phys_now, held_phys_addr_q;
    logic        itlb_hit, itlb_miss, held_pf_complete, held_phys_valid_q;
    logic [3:0]  held_pf_err;

    // Precompute redirect line retention and BTB-discovery kill bits from registered
    // `state_q`/`btb_result_q` in parallel with Stage-12 ITLB lookup so `request_valid`
    // never cascades through 32-bit `redirect_head` or `predictor_pc` CARRY8 comparators.
    logic [LINES-1:0] redir_match_head, redir_match_next;
    logic [LINES-1:0] line_pred_train_kill;
    (* keep = "true" *) logic [LINES-1:0] line_is_held_id, line_is_resp_id;
    logic             btb_res_train_kill, stage12_pf_train_kill;
    logic             redir_head_resident;
    int               redir_head_slot, redir_alloc_slot;
    logic [31:0]      redir_head_resident_id;

    // 11/13: evaluate registered line-tag, ID, and prediction-tag matches ahead of Stage-12 ITLB.
    always_comb begin : precompute_line_matches
        logic pred_alloc_event;
        // Match authentic P6 BTB allocation: cold not-taken forward conditional branches
        // are not allocated into the BTB and must not invalidate resident ISB predictions.
        pred_alloc_event = predictor_train &&
            (!predictor_conditional || predictor_taken || predictor_mispredict);
        for (int line = 0; line < LINES; line++) begin
            redir_match_head[line] = retain_blocks && (state_q.lines[line].base == redirect_head);
            redir_match_next[line] = retain_blocks && (state_q.lines[line].base == redirect_next);
            line_is_held_id[line]  = (state_q.lines[line].id == state_q.id);
            line_is_resp_id[line]  = (state_q.lines[line].id == response_id);
            line_pred_train_kill[line] = pred_alloc_event &&
                (cur_pred[line].linear_base[31:4] == predictor_pc[31:4]) &&
                !cur_pred[line].hit_marks[predictor_pc[3:0]];
        end
        btb_res_train_kill = pred_alloc_event &&
            (btb_result_q.linear_base[31:4] == predictor_pc[31:4]) &&
            !btb_result_q.hit_marks[predictor_pc[3:0]];
        stage12_pf_train_kill = pred_alloc_event &&
            (stage12_linear_q[31:4] == predictor_pc[31:4]);
    end

    // 11: resolve whether `redirect_head` survives in place and which slot a
    // retaining redirect claims on a miss (avoiding any 3x3 cross-slot data/pre mux).
    always_comb begin : resolve_redir_head_resident
        logic [LINES-1:0] line_survives, next_slot_mask, victim_mask;
        logic             alloc_found;
        redir_head_resident    = 1'b0;
        redir_head_slot        = -1;
        redir_alloc_slot       = 0;
        redir_head_resident_id = 32'd0;
        next_slot_mask         = '0;
        victim_mask            = '0;
        alloc_found            = 1'b0;
        for (int line = LINES - 1; line >= 0; line--) begin
            logic valid_after_resp;
            logic pend_after_req;
            valid_after_resp = state_q.lines[line].valid ||
                (response_valid && state_q.lines[line].pending && line_is_resp_id[line]);
            pend_after_req = state_q.lines[line].pending &&
                !(response_valid && line_is_resp_id[line]) &&
                (!state_q.held || request_valid || !line_is_held_id[line]);
            line_survives[line] = valid_after_resp || pend_after_req;
            next_slot_mask[line] = redir_match_next[line] && line_survives[line];
            victim_mask[line]    = retain_blocks && !redir_match_head[line] &&
                !next_slot_mask[line] && state_q.lines[line].valid;
            if (redir_match_head[line] && line_survives[line] &&
                (!redir_head_resident || valid_after_resp)) begin
                redir_head_resident    = 1'b1;
                redir_head_slot        = line;
                redir_head_resident_id = state_q.lines[line].id;
            end
        end
        // Prefer an empty/non-victim slot that does not hold `redirect_next`;
        // otherwise reclaim any victim slot (never evicting `redirect_next`).
        for (int line = 0; line < LINES; line++) begin
            if (!alloc_found && !next_slot_mask[line] && !victim_mask[line]) begin
                redir_alloc_slot = line;
                alloc_found      = 1'b1;
            end
        end
        for (int line = 0; line < LINES; line++) begin
            if (!alloc_found && !next_slot_mask[line]) begin
                redir_alloc_slot = line;
                alloc_found      = 1'b1;
            end
        end
    end

    // 11: admit the next-IP selection into a resident or reclaimed half.
    always_comb begin : accept_lookup
        int resident_slot, slot;
        resident_slot = -1;
        slot = -1;
        candidate_valid = 0;
        candidate_address = selected_physical;
        candidate_ip = selected.pc;
        candidate_id = 0;
        candidate_slot = -1;
        btb_request_d = '0;
        resident_slot = selected_resident;
        if (redirect_valid) begin
            // Only a retaining redirect admits a request; retained lines stay
            // in their own slots (zero cross-slot line permutation).
            resident_slot = redir_head_resident ? redir_head_slot : -1;
            if (!redir_head_resident) slot = redir_alloc_slot;
        end else if (selected.target_next) begin
            slot = target_next_slot();
        end else if (selected.target) begin
            // A taken branch ending in the head makes the next sequential
            // block dead. Otherwise retain both halves until ID grabs it.
            // Pending requests keep their identities until completion.
            slot = target_slot();
        end else if (selected.lookahead2) begin
            slot = spare_half_clean();
        end else slot = spare_half();

        if (selected.valid && reset_n && !init_valid && !stop_fetch &&
                (!redirect_valid || retain_blocks) && (paging_enable || !is_device(selected_physical)) &&
                state_q.epoch != 0 && (!state_q.held || (request_valid && request_ready) || held_pf_complete)) begin
            if (resident_slot >= 0) begin
                btb_request_d.valid = 1;
                btb_request_d.id = redirect_valid ? redir_head_resident_id :
                    state_q.lines[resident_slot].id;
            end else if (slot >= 0 && (!redirect_valid || redirect_state_d.epoch != 0)) begin
                candidate_valid = 1;
                candidate_slot = slot;
                candidate_id = ((redirect_valid ? redirect_state_d.epoch : state_q.epoch) << 2) | 32'(slot);
                btb_request_d.valid = 1;
                btb_request_d.id = candidate_id;
            end
            btb_request_d.pc = selected_linear;
            btb_request_d.physical = selected_physical;
            btb_request_d.stream = !selected.target;
        end
    end

    // ---- Stage 12 — ITLB 445 and the held request ----------------------------
    // 11 -> 12: retain the admitted lookup's linear address and physical A20 mode.
    always_ff @(posedge clk) begin
        if (candidate_valid) begin
            stage12_linear_q <= selected_linear;
            stage12_a20_q <= paging_enable ? phys_a20_enable : a20_enable;
        end
    end

    assign held_pf_complete = state_q.held && !held_phys_valid_q && reset_n && !init_valid &&
        (pmh_i_resp.valid && pmh_i_resp.fault);
    assign held_pf_err = pmh_i_resp.pf_error[3:0];
    // 12: commit the registered stage-11 lookup through the ITLB (or PMH on miss).
    itlb itlb (
        .clk          (clk),
        .reset_n      (reset_n),
        .flush_all    (init_valid),
        .paging_enable(paging_enable),
        .user_mode    (user_mode),
        .cr4_pge      (cr4_pge),
        .inv_valid    (itlb_inv_valid),
        .inv_cmd      (itlb_inv_cmd),
        .fill_valid   (itlb_fill.valid),
        .fill_linear  (itlb_fill.linear),
        .fill_pfn     (itlb_fill.pfn),
        .fill_large   (itlb_fill.large_page),
        .fill_u       (itlb_fill.u),
        .fill_g       (itlb_fill.g),
        .fill_pcd     (itlb_fill.pcd),
        .fill_pwt     (itlb_fill.pwt),
        .linear       (stage12_linear_q),
        .physical     (itlb_physical),
        .hit          (itlb_hit),
        .miss         (itlb_miss)
    );
    assign stage12_phys_now = a20(itlb_physical, stage12_a20_q) & 32'hfffffff0;
    // 12: hold translated physical address stable once presented under I-cache backpressure.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || !state_q.held || (request_valid && request_ready)) begin
            held_phys_valid_q <= 1'b0;
            held_phys_addr_q  <= 32'd0;
        end else if (!held_phys_valid_q && itlb_hit) begin
            held_phys_valid_q <= 1'b1;
            held_phys_addr_q  <= stage12_phys_now;
        end
    end
    wire pmh_i_req_v = state_q.held && !held_phys_valid_q && reset_n && !init_valid &&
                       !stop_fetch && !redirect_valid && itlb_miss;
    assign pmh_i_req = '{
        valid:   pmh_i_req_v,
        linear:  stage12_linear_q & 32'hffff_fff0,
        write:   1'b0,
        dirty:   1'b0,
        user:    user_mode,
        nonspec: 1'b0,
        cancel:  !pmh_i_req_v
    };
    assign lookup_valid = candidate_valid;
    assign lookup_linear = selected_linear;
    assign lookup_id = candidate_id;

    assign request_valid = state_q.held && reset_n && !init_valid && (held_phys_valid_q || itlb_hit);
    assign request_address = held_phys_valid_q ? held_phys_addr_q : stage12_phys_now;
    assign request_id = state_q.id;
    assign response_ready = 1;

    (* max_fanout = 32 *) logic [31:0] btb_lookup_pc_q;
    // 11 -> 12 -> 13: drive synchronous BTB BRAM address directly from Stage-11
    // `selected_linear` (independent of `request_ready`), matching `btb_lookup_pc_q`.
    assign btb_lookup_next_pc = selected_linear;
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            btb_request_q <= '0;
            btb_lookup_pc_q <= 32'd0;
            btb_result_owner_q <= '0;
            btb_result_q <= '0;
        end else begin
            btb_request_q <= btb_request_d;
            btb_lookup_pc_q <= selected_linear;
            btb_result_owner_q <= redirect_valid || predictor_clear ? '0 : btb_request_q;
            btb_result_q <= btb_lookup_result;
        end
    end
    assign btb_lookup_pc = btb_lookup_pc_q;

    // ---- Stage 13 — BTB capture, fill and ILD marks --------------------------
    // 13: does the BTB result's owning half still hold that identity?
    always_comb begin
        btb_owner_valid = 0;
        for (int line = 0; line < LINES; line++)
            if ((state_q.lines[line].valid || state_q.lines[line].pending) &&
                    state_q.lines[line].base == btb_result_owner_q.physical &&
                    state_q.lines[line].id == btb_result_owner_q.id)
                btb_owner_valid = 1;
    end
    logic stage13_taken_raw;
    assign stage13_taken_raw = btb_result_owner_q.valid && btb_result_owner_q.stream &&
        btb_owner_valid && btb_result_q.taken && !state_q.target_valid &&
        !predictor_clear;
    // Keep late `redirect_valid` off `stage13_taken -> target_slot()/nextip`;
    // `accept_lookup` and `select_source` already override non-restart paths on redirect.
    assign stage13_taken = stage13_taken_raw;
    assign stage13_target = btb_result_q.target;
    assign spec_rsb_push = BAC_SPEC_RSB_EN && stage13_taken_raw && !redirect_valid && btb_result_q.kind == 2'b10;
    assign spec_rsb_pop = BAC_SPEC_RSB_EN && stage13_taken_raw && !redirect_valid && btb_result_q.kind == 2'b01;
    assign spec_rsb_return_pc = BAC_SPEC_RSB_EN ? fetch_offset_mask(
        (btb_result_q.linear_base | {28'd0, btb_result_q.end_offset}) - cs_base + 32'd1, code32) : 32'd0;

    // 13: the ILD publishes chunks from its captured resident/response
    // payload. Bytes install before their marks; replacement wins over old marks.
    logic mark_result_valid;
    logic [5:0] marked_bytes;
    assign mark_result_valid = mark_result.valid;
    assign marked_bytes = mark_result.marked_bytes;

    // 13L: overlay registered ILD result_q onto matching resident lines ahead of
    // both Stage-14 IFBR view and retaining redirect state (zero redirect_valid cone).
    // Reject stale speculative target results whose block_pc no longer matches
    // `state_q.target_pc`, and track `marks_from_zero` so a partial-line scan
    // (starting at offset > 0) can never serve as a continuation block.
    localparam bit SPEC_TARGET_EN = ILD_SPEC_TARGET_EN && (ILD_SCAN_BYTES == 16);
    logic                          mark_target_stale;
    assign mark_target_stale = SPEC_TARGET_EN && mark_result.target &&
        (!state_q.target_valid || mark_result.target_epoch != state_q.target_epoch);
    instruction_byte_mark_t [15:0] line_marks_res[LINES];
    logic [1:0]                    line_epoch_res[LINES];
    logic [LINES-1:0]              line_self_only_res;
    logic [LINES-1:0]              line_from_zero_res;
    always_comb begin : overlay_registered_marks
        logic [1:0] res_epoch;
        logic       fresh_marks;
        res_epoch = SPEC_TARGET_EN ? (state_q.mark_epoch + 2'(mark_result.target)) : state_q.mark_epoch;
        fresh_marks = 1'b0;
        mark_write_line_c = '0;
        for (int line = 0; line < LINES; line++) begin
            line_marks_res[line]     = cur_marks[line];
            line_epoch_res[line]     = state_q.lines[line].mark_epoch;
            line_self_only_res[line] = state_q.lines[line].marks_self_only;
            line_from_zero_res[line] = state_q.lines[line].marks_from_zero;
            if (mark_result_valid && !mark_target_stale && mark_result.has_block_marks &&
                    state_q.lines[line].valid && mark_result.block_sel[line] &&
                    state_q.lines[line].id[5:0] == mark_result.block_id[5:0]) begin
                mark_write_line_c[line] = 1'b1;
                fresh_marks = (state_q.lines[line].mark_epoch != res_epoch) ||
                              (mark_result.target && mark_result.restart);
                if (fresh_marks)
                    line_marks_res[line] = '0;
                for (int bi = 0; bi < 16; bi++)
                    if (mark_result.block_mask[bi])
                        line_marks_res[line][bi] = mark_result.marks[bi];
                line_epoch_res[line]     = res_epoch;
                line_self_only_res[line] = 1'b0;
                line_from_zero_res[line] = fresh_marks ? mark_result.block_mask[0]
                    : (state_q.lines[line].marks_from_zero || mark_result.block_mask[0]);
            end
        end
    end

    // Preserve broader [old.lookup_offset .. new.lookup_offset-1] BTB coverage when a
    // resident line is re-probed at a higher offset and no taken branch existed below it.
    function automatic btb_block_t merge_btb_result(input btb_block_t old_p, input btb_block_t new_p);
        merge_btb_result = new_p;
        if (old_p.valid && new_p.valid &&
                old_p.linear_base == new_p.linear_base &&
                old_p.lookup_offset < new_p.lookup_offset &&
                (!old_p.taken || old_p.end_offset >= new_p.lookup_offset) &&
                old_p.kind != 2'b01 && new_p.kind != 2'b01) begin
            merge_btb_result.lookup_offset = old_p.lookup_offset;
            merge_btb_result.hit_marks     = old_p.hit_marks | new_p.hit_marks;
        end
    endfunction

    // 13 -> 14: registered halves and the ID window cursor for the ILD and IFBR.
    always_comb begin
        btb_block_t tagged_btb_result;
        tagged_btb_result = btb_result_q;
        tagged_btb_result.rsb_spec_applied = spec_rsb_push || spec_rsb_pop;
        state_view = state_q;
        state_view.pc = next_pc;
        // Stage 13 prediction can accompany registered bytes/ILD marks into
        // the stage-14 rotator on this edge. The ISB stores the same result
        // below; the bypass avoids an extra wait when a resident block is
        // re-probed from a new starting byte.
        for (int line = 0; line < LINES; line++) begin
            state_view.lines[line].data            = line_data_q[line];
            state_view.lines[line].pre             = line_pre_q[line];
            state_view.lines[line].prediction      = cur_pred[line];
            state_view.lines[line].marks           = line_marks_res[line];
            state_view.lines[line].mark_epoch      = line_epoch_res[line];
            state_view.lines[line].marks_self_only = line_self_only_res[line];
            state_view.lines[line].marks_from_zero = line_from_zero_res[line];
        end
        if (btb_result_owner_q.valid && !predictor_clear)
            for (int line = 0; line < LINES; line++)
                if (state_q.lines[line].id == btb_result_owner_q.id &&
                        state_q.lines[line].base == btb_result_owner_q.physical &&
                        (state_q.lines[line].valid || state_q.lines[line].pending))
                    state_view.lines[line].prediction = merge_btb_result(cur_pred[line], tagged_btb_result);
    end

    // 13: select fresh response control alongside the retained ISB half.
    // Line bytes/predecode/prediction-payload/marks live in dedicated CE-only regs.
    state_t fill_view;
    logic [LINES-1:0] fill_marks_any;
    always_comb begin : build_fill_view
        fill_view      = state_q;
        fill_marks_any = line_marks_any_q;
        if (response_valid)
            for (int line = 0; line < LINES; line++)
                if (state_q.lines[line].pending && line_is_resp_id[line]) begin
                    fill_view.lines[line] = install_filled_line(state_q.lines[line], 1'b0, 4'd0);
                    fill_marks_any[line]  = 1'b0;
                    fill_view.target_mark_attempted = 1'b0;
                    if (line_is_target_next[line]) fill_view.target_next_rescan = 1'b1;
                end
        if (held_pf_complete)
            for (int line = 0; line < LINES; line++)
                if (state_q.lines[line].pending && line_is_held_id[line]) begin
                    fill_view.lines[line] = install_filled_line(state_q.lines[line], 1'b1, held_pf_err);
                    fill_marks_any[line]  = 1'b0;
                    fill_view.lines[line].prediction = '0;
                    fill_view.lines[line].prediction.valid = !stage12_pf_train_kill;
                    fill_view.target_mark_attempted = 1'b0;
                    if (line_is_target_next[line]) fill_view.target_next_rescan = 1'b1;
                end
        for (int line = 0; line < LINES; line++)
            if (!(held_pf_complete && state_q.lines[line].pending && line_is_held_id[line]) &&
                    line_pred_train_kill[line])
                fill_view.lines[line].prediction.valid = 0;
    end

    // 13: next ISB state: marks, target capture, request/response
    // accounting, BTB capture, replacement and ILD cursor catch-up.

    always_comb begin : update_state
        logic [15:0] mark_distance;
        logic [31:0] mark_dist32;
        logic [15:0] mark_advance;
        logic [31:0] mark_off_m, mark_lin_p16;
        logic catch_up_ahead, catch_up_behind;
        logic block_current, mark_current, has_m;
        state_d = fill_view;
        line_marks_any_d = fill_marks_any;
        mark_distance = 0;
        mark_dist32 = 0;
        mark_advance = 0;
        mark_off_m = 32'd0;
        mark_lin_p16 = 32'd0;
        catch_up_ahead = 0;
        catch_up_behind = 0;
        block_current = 0;
        mark_current = 0;
        has_m = 1'b0;
        begin : normal_updates
            // Mark writes precede replacement and response installation.
            // Check registered `state_q.lines[line].valid` directly (registered ILD result
            // only ever references an already-valid resident line), severing late
            // `held_pf_complete` and `response_valid` from `mark_current` -> `mark_pc`.
            if (mark_result_valid && !mark_target_stale && !redirect_valid) begin
                for (int line = 0; line < LINES; line++) begin
                    block_current = mark_result.block_sel[line] &&
                        state_q.lines[line].id[5:0] == mark_result.block_id[5:0];
                    if (state_q.lines[line].valid && block_current) begin
                        mark_current = 1;
                        if (mark_result.has_block_marks) begin
                            line_marks_any_d[line]              = 1'b1;
                            state_d.lines[line].mark_epoch      = line_epoch_res[line];
                            state_d.lines[line].marks_self_only = line_self_only_res[line];
                            state_d.lines[line].marks_from_zero = line_from_zero_res[line];
                        end
                    end
                end
                if (mark_current && !mark_result.target && state_q.mark_pc == mark_result.block_pc) begin
                    state_d.mark_pc = fetch_offset_mask(state_q.mark_pc + 32'(marked_bytes), code32);
                    mark_advance = 16'(marked_bytes);
                end
                if (mark_current && mark_result.target && mark_result.done &&
                        mark_result.target_epoch == state_q.target_epoch) begin
                    state_d.target_mark_attempted = 1;
                    if (mark_result.rescan) state_d.target_next_rescan = 0;
                end
            end
            // Mux target PC before a single `set_spec_target` call (`stage13_taken` wins over `prefetch_valid`).
            if (stage13_taken || (prefetch_valid && !redirect_valid))
                set_spec_target(state_d, stage13_taken ? stage13_target : prefetch_pc, stage13_taken);
            if ((state_d.target_valid != state_q.target_valid) ||
                (state_d.target_valid && state_d.target_pc != state_q.target_pc)) begin
                state_d.target_epoch = state_q.target_epoch + 5'd1;
            end
            if (request_valid && request_ready) begin
                state_d.held = 0;
                state_d.outstanding = state_d.outstanding + 3'd1;
            end else if (held_pf_complete) begin
                state_d.held = 0;
            end
            if (btb_result_owner_q.valid && !redirect_valid && !predictor_clear) begin
                for (int line = 0; line < LINES; line++)
                    if (state_d.lines[line].id == btb_result_owner_q.id &&
                            state_d.lines[line].base == btb_result_owner_q.physical &&
                            (state_d.lines[line].valid || state_d.lines[line].pending)) begin
                        state_d.lines[line].prediction.valid = btb_res_train_kill ? 1'b0 : btb_result_q.valid;
                    end
            end
            if (candidate_valid) begin
                assert (paging_enable || !is_device(candidate_address))
                else $fatal(1, "Instruction fetch requires ordinary memory");
                if (!selected.target && state_q.lines[candidate_slot].valid && line_is_target[candidate_slot])
                    state_d.target_deferred = 1;
                state_d.held = 1;
                state_d.address = candidate_address;
                state_d.id = candidate_id;
                state_d.lines[candidate_slot] = clear_line_ctrl(state_d.lines[candidate_slot]);
                state_d.lines[candidate_slot].pending = 1'b1;
                state_d.lines[candidate_slot].base    = candidate_address;
                state_d.lines[candidate_slot].id      = candidate_id;
                line_marks_any_d[candidate_slot]      = 1'b0;
            end
            if (response_valid) begin
                state_d.outstanding = state_d.outstanding - 3'd1;
            end
            begin : catch_up_mark_pc
                logic retry_rewind;
                mark_dist32   = (next_pc - state_q.mark_pc) - {16'd0, mark_advance};
                mark_distance = mark_dist32[15:0];
                catch_up_ahead  = code32 ? (mark_dist32 != 32'd0 && !mark_dist32[31])
                                         : (mark_distance != 16'd0 && !mark_distance[15]);
                catch_up_behind = code32 ? (mark_dist32[31] && mark_dist32 != 32'h8000_0000)
                                         : (mark_distance[15] && mark_distance != 16'h8000);
                retry_rewind = !mark_busy && mark_retry_valid && mark_retry_pc == next_pc && catch_up_behind;
                if ((!mark_busy && catch_up_ahead) || retry_rewind)
                    state_d.mark_pc = next_pc;
                if (retry_rewind) begin
                    state_d.mark_epoch = state_q.mark_epoch + 2'd1;
                    line_marks_any_d   = '0;
                    for (int line = 0; line < LINES; line++) begin
                        state_d.lines[line].marks_self_only = 1'b0;
                        state_d.lines[line].marks_from_zero = 1'b0;
                    end
                end
            end
            if (state_d.epoch == 0 && state_d.outstanding == 0 && !state_d.held) state_d.epoch = 1;
        end
        if (redirect_valid) begin
            state_d = redirect_state_d;
            for (int line = 0; line < LINES; line++) begin
                has_m = line_marks_any_q[line] || mark_write_line_c[line];
                if (redir_is_head_c[line])
                    line_marks_any_d[line] = redir_keep_marks_c && state_q.lines[line].valid && has_m;
                else if (redir_is_next_c[line])
                    line_marks_any_d[line] = redir_keep_next_marks_c && state_q.lines[line].valid && has_m;
                else if (redir_is_victim_c[line])
                    line_marks_any_d[line] = has_m;
                else
                    line_marks_any_d[line] = 1'b0;
            end
            if (candidate_valid) begin
                state_d.held = 1;
                state_d.address = candidate_address;
                state_d.id = candidate_id;
                for (int line = 0; line < LINES; line++) begin
                    if (line == redir_alloc_slot) begin
                        state_d.lines[line] = clear_line_ctrl(state_d.lines[line]);
                        state_d.lines[line].pending = 1;
                        state_d.lines[line].base = candidate_address;
                        state_d.lines[line].id = candidate_id;
                        line_marks_any_d[line] = 1'b0;
                    end
                end
            end
        end
        if (itlb_inv_valid)
            for (int line = 0; line < LINES; line++)
                if (state_d.lines[line].valid && !state_d.lines[line].pending) begin
                    state_d.lines[line] = clear_line_ctrl(state_d.lines[line]);
                    line_marks_any_d[line] = 1'b0;
                end
        // 13H: compute `mark_raw_lin` and `mark_next_raw_lin` via 2 parallel adders
        // (`fast_succ_linear`) instead of 3 serial adders (`fetch_successor_block_pc` + `cs_base`).
        mark_off_m                = fetch_offset_mask(state_d.mark_pc, code32);
        state_d.mark_raw_lin      = cs_base + mark_off_m;
        mark_lin_p16              = eff_cs_base_p16 + mark_off_m;
        state_d.mark_next_raw_lin = fast_succ_linear(state_d.mark_pc, cs_base, eff_cs_base_p16,
                                                     state_d.mark_raw_lin, mark_lin_p16, code32);
    end

    // ---- Correction: redirect state and the ISB register ---------------------
    // 11 redirect: retain matching head/next/victim lines IN PLACE so `lines[*].data`
    // and `lines[*].pre` (1,056 FFs) never traverse a 3x3 cross-slot redirect crossbar.
    always_comb begin : redirect_state
        logic [LINES-1:0] is_head, is_next, is_victim;
        logic [3:0] redirect_low4;
        logic keep_marks, keep_next_marks, head_valid, head_self_only, head_has_last_from_redir;
        logic [1:0] retained_epoch, head_epoch;
        instruction_byte_mark_t [15:0] head_marks;

        redirect_state_d = state_q;
        for (int line = 0; line < LINES; line++)
            if (line_pred_train_kill[line])
                redirect_state_d.lines[line].prediction.valid = 0;
        // Kept lines exist only for a retaining restart, whose PC is restart_pc;
        // only the 4-bit block offset is needed to check the start mark.
        redirect_low4 = cs_base[3:0] + restart_pc[3:0];
        keep_marks = 0;
        keep_next_marks = 1'b0;
        retained_epoch = state_q.mark_epoch;

        // Separate `!request_valid` from `request_valid && request_ready` so
        // `redirect_state_d.lines[*]` never depends on Stage-12 `request_ready`.
        if (request_valid && request_ready) begin
            redirect_state_d.held = 0;
            redirect_state_d.outstanding = redirect_state_d.outstanding + 3'd1;
        end
        if (!request_valid) begin
            redirect_state_d.held = 0;
            if (state_q.held)
                for (int line = 0; line < LINES; line++)
                    if (redirect_state_d.lines[line].pending && line_is_held_id[line])
                        redirect_state_d.lines[line] = clear_line_ctrl(redirect_state_d.lines[line]);
        end
        if (response_valid) begin
            redirect_state_d.outstanding = redirect_state_d.outstanding - 3'd1;
            for (int line = 0; line < LINES; line++)
                if (redirect_state_d.lines[line].pending && line_is_resp_id[line]) begin
                    redirect_state_d.lines[line] = install_filled_line(redirect_state_d.lines[line], 1'b0, 4'd0);
                    redirect_state_d.target_mark_attempted = 1'b0;
                end
        end

        redirect_state_d.mark_pc = redirect_pc;
        redirect_state_d.mark_raw_lin = 32'd0;
        redirect_state_d.mark_next_raw_lin = 32'd0;
        redirect_state_d.epoch = (state_q.epoch == EPOCH_LIMIT || state_q.epoch == 0) ? 0 : state_q.epoch + 1;
        redirect_state_d.target_valid = 0;
        redirect_state_d.target_epoch = state_q.target_epoch + 5'd1;
        redirect_state_d.target_deferred = 0;
        redirect_state_d.target_mark_attempted = 0;
        redirect_state_d.target_next_rescan = 0;

        // Classify each slot in place; bases of valid/pending lines are unique,
        // so at most one slot matches `redirect_head` and at most one `redirect_next`.
        is_head        = '0;
        is_next        = '0;
        is_victim      = '0;
        head_valid     = 1'b0;
        head_self_only = 1'b0;
        head_epoch     = 2'd0;
        head_marks     = '0;
        for (int line = 0; line < LINES; line++) begin
            logic alive;
            alive = redirect_state_d.lines[line].valid || redirect_state_d.lines[line].pending;
            is_head[line]   = alive && redir_match_head[line];
            is_next[line]   = alive && redir_match_next[line];
            // Retain remaining valid non-pending halves as self-only victim lines
            // (e.g., CALL <-> RET ping-pong or loop bodies without re-fetch/re-mark).
            is_victim[line] = retain_blocks && !is_head[line] && !is_next[line] &&
                state_q.lines[line].valid;
            if (is_head[line]) begin
                head_valid     = redirect_state_d.lines[line].valid;
                head_marks     = state_q.lines[line].valid ? line_marks_res[line] : '0;
                head_epoch     = line_epoch_res[line];
                head_self_only = line_self_only_res[line];
            end
        end

        head_has_last_from_redir = 1'b0;
        for (int bi = 0; bi < 16; bi++)
            if (bi >= int'(redirect_low4) && head_marks[bi].last)
                head_has_last_from_redir = 1'b1;
        if (head_valid && head_marks[redirect_low4].start &&
            (!head_self_only || head_has_last_from_redir)) begin
            keep_marks = 1'b1;
            retained_epoch = head_epoch;
        end
        redirect_state_d.mark_epoch = keep_marks ? retained_epoch : state_q.mark_epoch + 2'd1;

        redir_is_head_c         = is_head;
        redir_is_next_c         = is_next;
        redir_is_victim_c       = is_victim;
        redir_keep_marks_c      = keep_marks;
        redir_keep_next_marks_c = 1'b0;

        for (int line = 0; line < LINES; line++) begin
            if (is_head[line]) begin
                redirect_state_d.lines[line].mark_epoch = line_epoch_res[line];
                redirect_state_d.lines[line].marks_self_only =
                    (keep_marks && state_q.lines[line].valid) ? line_self_only_res[line] : 1'b0;
                redirect_state_d.lines[line].marks_from_zero =
                    (keep_marks && state_q.lines[line].valid) ? line_from_zero_res[line] : 1'b0;
                // Refresh a retained RET line's dynamic RSB target immediately on BAC redirects
                // (and invalidate on JEU/rsb_restore so BTB re-probes the restored RSB).
                if (redirect_state_d.lines[line].valid &&
                    redirect_state_d.lines[line].prediction.valid &&
                    line_pred_q[line].kind == 2'b01 && !return_pin_refresh) begin
                    redirect_state_d.lines[line].prediction.valid = 1'b0;
                end
            end else if (is_next[line]) begin
                keep_next_marks = keep_marks && !head_self_only &&
                    !line_self_only_res[line] && line_from_zero_res[line] &&
                    (line_epoch_res[line] == retained_epoch);
                redir_keep_next_marks_c = keep_next_marks;
                redirect_state_d.lines[line].mark_epoch = line_epoch_res[line];
                redirect_state_d.lines[line].marks_self_only =
                    (keep_next_marks && state_q.lines[line].valid) ? line_self_only_res[line] : 1'b0;
                redirect_state_d.lines[line].marks_from_zero =
                    (keep_next_marks && state_q.lines[line].valid) ? line_from_zero_res[line] : 1'b0;
            end else if (is_victim[line]) begin
                redirect_state_d.lines[line].mark_epoch = line_epoch_res[line];
                redirect_state_d.lines[line].marks_self_only = 1'b1;
                redirect_state_d.lines[line].marks_from_zero = line_from_zero_res[line];
            end else begin
                redirect_state_d.lines[line] = clear_line_ctrl(redirect_state_d.lines[line]);
            end
        end
        // Equivalent to `redirect_state_d.outstanding == 0 && !redirect_state_d.held`
        // without depending on Stage-12 `request_ready` (ICache/SAB conflict) or the
        // 32-bit `outstanding++` adder: whenever `request_valid` is true, either `held`
        // stays 1 (!request_ready) or `outstanding` stays >= 1 (request_ready).
        if (redirect_state_d.epoch == 0 && !request_valid &&
            (state_q.outstanding == 3'd0 || (state_q.outstanding == 3'd1 && response_valid)))
            redirect_state_d.epoch = 1;
    end

    // 13: CE-only line bytes, predecode, BTB payload, and ILD marks capture (no sync reset/init).
    always_ff @(posedge clk) begin : line_payload_regs
        for (int line = 0; line < LINES; line++) begin
            if (response_valid && state_q.lines[line].pending && line_is_resp_id[line]) begin
                line_data_q[line] <= response_data;
                line_pre_q[line]  <= eff_response_pre;
            end else if (!redirect_valid && held_pf_complete &&
                         state_q.lines[line].pending && line_is_held_id[line]) begin
                line_data_q[line] <= {16{8'hc3}};
                line_pre_q[line]  <= '0;
            end
            if (mark_write_line_c[line]) begin
                line_marks_q[line] <= line_marks_res[line];
            end
            if (!redirect_valid) begin
                if (btb_result_owner_q.valid && !predictor_clear &&
                        fill_view.lines[line].id == btb_result_owner_q.id &&
                        fill_view.lines[line].base == btb_result_owner_q.physical &&
                        (fill_view.lines[line].valid || fill_view.lines[line].pending)) begin
                    btb_block_t old_p, merged_p;
                    old_p = line_pred_q[line];
                    old_p.valid = fill_view.lines[line].prediction.valid;
                    if (held_pf_complete && state_q.lines[line].pending && line_is_held_id[line]) begin
                        old_p = '{valid: !stage12_pf_train_kill,
                                  linear_base: stage12_linear_q & 32'hffff_fff0,
                                  default: '0};
                    end
                    merged_p = merge_btb_result(old_p, btb_result_q);
                    merged_p.rsb_spec_applied = spec_rsb_push || spec_rsb_pop;
                    line_pred_q[line] <= merged_p;
                end else if (held_pf_complete && state_q.lines[line].pending && line_is_held_id[line]) begin
                    line_pred_q[line] <= '{valid: !stage12_pf_train_kill,
                                           linear_base: stage12_linear_q & 32'hffff_fff0,
                                           default: '0};
                end
            end else if (redir_is_head_c[line] && redirect_state_d.lines[line].valid &&
                         redirect_state_d.lines[line].prediction.valid &&
                         line_pred_q[line].kind == 2'b01 && return_pin_refresh) begin
                line_pred_q[line].taken            <= return_pin_valid;
                line_pred_q[line].target           <= return_pin_pc;
                line_pred_q[line].rsb_spec_applied <= 1'b0;
            end
        end
    end

    // 13: register the next ISB state (or the redirect's); simulation checks
    // that every response has an owner and the halves stay distinct.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            state_q <= '{default: '0};
            state_q.mark_pc <= 32'hfff0;
            state_q.mark_raw_lin <= 32'hffff_fff0;
            state_q.mark_next_raw_lin <= 32'hffff_0000;
            state_q.mark_epoch <= 1;
            state_q.epoch <= 1;
            line_marks_any_q <= '0;
        end else if (init_valid) begin
            logic [31:0] init_off_m, init_lin, init_lin_p16;
            init_off_m   = fetch_offset_mask(init_ip, code32);
            init_lin     = cs_base + init_off_m;
            init_lin_p16 = eff_cs_base_p16 + init_off_m;
            state_q <= '{default: '0};
            state_q.mark_pc <= init_ip;
            state_q.mark_raw_lin <= init_lin;
            state_q.mark_next_raw_lin <= fast_succ_linear(init_ip, cs_base, eff_cs_base_p16,
                                                          init_lin, init_lin_p16, code32);
            state_q.mark_epoch <= 1;
            state_q.epoch <= 1;
            line_marks_any_q <= '0;
        end else begin
            state_q <= state_d;
            line_marks_any_q <= line_marks_any_d;
        end
        if (reset_n && !init_valid) begin
`ifndef SYNTHESIS
            if (mark_result_valid && !mark_target_stale && !redirect_valid) begin
                for (int line = 0; line < LINES; line++)
                    assert (!(fill_view.lines[line].valid && !state_q.lines[line].valid &&
                              mark_result.block_sel[line] &&
                              state_q.lines[line].id[5:0] == mark_result.block_id[5:0]))
                        else $fatal(1, "ISB mark_result matched a newly filled non-resident line");
            end
`endif
            assert (!(response_valid && state_q.outstanding == 3'd0 && !(request_valid && request_ready)))
            else $fatal(1, "Unowned instruction response");
            for (int i = 0; i < HALVES; i++)
                for (int j = i + 1; j < HALVES; j++)
                    assert (!(state_d.lines[i].valid || state_d.lines[i].pending) ||
                            !(state_d.lines[j].valid || state_d.lines[j].pending) ||
                            state_d.lines[i].base != state_d.lines[j].base)
                    else $fatal(1, "Duplicate ISB halves block sequential refill");
            if (mark_result_valid && !mark_target_stale) begin
                assert (mark_result.has_block_marks === (|mark_result.block_mask))
                    else $fatal(1, "ISB mark_result.has_block_marks mismatch");
                for (int line = 0; line < LINES; line++)
                    if (mark_result.block_sel[line] && (state_q.lines[line].valid || fill_view.lines[line].valid))
                        assert ((state_q.lines[line].id[5:0] == mark_result.block_id[5:0]) ===
                                (state_q.lines[line].id == mark_result.block_id))
                            else $fatal(1, "ISB 6-bit mark_result.block_id alias: line=%h res=%h",
                                        state_q.lines[line].id, mark_result.block_id);
            end
        end
    end
endmodule
