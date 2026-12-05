// IFU next-IP logic: US5721855 Fig. 4 block 450 (Figs. 5, 7a), stage 11.
// C7 §7.3.1/Fig. 7.6: one linear address per clock drives both the cache
// index and the BTB lookup. BTB feedback belongs to the lookup launched two
// clocks earlier. The ISB 410 holds the selected request through stage 12.
// This block builds each fetch-address source from registered ISB state and
// the pointer logic 440, precomputes each source's physical line and resident
// half in parallel with its validity, then applies the authored narrow-IFU
// priority: restart > prediction > demand > target > sequential > revisit.
// The late select therefore picks precomputed results; the segment add and
// residency compare do not follow it.
//
// Signal map: "Fetch Address from BTB, BAC and IEU" → redirect_* (restart),
// stage13_* (prediction); the ISB's held target → target; pointer logic's
// window → demand/sequential/revisit; selected IP → selected/linear/physical.
module nextip
    import z86_pkg::*;
    import z86_fetch_pkg::*;
(
    input  logic          clk,
    input  logic          reset_n,
    input  logic          init_valid,
    input  logic [31:0]   cs_base,
    input  logic          cs_base_changed = 1'b0,
    input  logic          code32,
    input  logic          a20_enable,

    // ISB 410: registered halves, held target and speculation gates.
    input  fetch_state_t  state,
    input  logic [31:0]   target_line,
    input  logic [31:0]   target_next_line,
    input  logic          head_predicted_taken,
    input  logic          next_predicted_taken,
    input  logic          target_predicted_taken,
    input  logic          target_slot_available,      // A target has a half to land in.
    input  logic          target_next_slot_available, // Target+16 has a half to land in.
    input  logic          lookahead2_slot_available = 1'b1, // Non-evicting slot for block+2 lookahead.
    input  logic          target_btb_inflight,
    input  logic          target_next_btb_inflight,
    input  logic          hold_sequential,            // Suppress dead fall-through after a taken grab.
    input  logic          mark_retry_active = 1'b0,   // Registered IFU watchdog: ID stuck waiting for marks at next_pc.

    // Pointer logic 440: ID window cursor, its two blocks, 2-ahead block, and redirect line.
    input  logic [31:0]   next_pc,
    input  logic [31:0]   next_block_pc,
    input  logic [31:0]   head_line,
    input  logic [31:0]   head_linear,
    input  logic [31:0]   next_line,
    input  logic [31:0]   next_linear,
    input  logic [31:0]   next2_block_pc,
    input  logic [31:0]   next2_line,
    input  logic [31:0]   next2_linear,
    input  logic [31:0]   redirect_head,
    input  logic [31:0]   redirect_linear,

    // Restart (BAC/JEU/retirement, arbitrated by core) and stage-13 BTB feedback.
    input  logic          redirect_valid,
    input  logic [31:0]   restart_pc,     // redirect_pc whenever the restart is valid.
    input  logic          retain_blocks,
    input  logic          stage13_taken,
    input  logic [31:0]   stage13_target,

    // Selected stage-11 lookup: request, linear address, physical line and
    // the half already holding it (-1 when not resident).
    output fetch_select_t selected,
    output logic [31:0]   linear,
    output logic [31:0]   physical,
    output int            resident
);
    localparam int LINES = FETCH_LINES;

    // ---- Stage 11 — fetch-address sources (450 inputs) ----------------------
    fetch_select_t restart_request, prediction_request, demand_request;
    fetch_select_t target_request, target_next_request, sequential_request, lookahead2_request, revisit_request;
    logic [31:0] prediction_linear, prediction_line, revisit_line, revisit_linear;

    // Pending halves count as resident: never issue the same fill twice.
    function automatic logic half_resident(input logic [31:0] base);
        half_resident = 0;
        for (int line = 0; line < LINES; line++)
            if ((state.lines[line].valid || state.lines[line].pending) &&
                state.lines[line].base == base)
                half_resident = 1;
    endfunction

    // 11: buffer space bounds sequential lookahead; it does not delay the BTB
    // target feedback.
    always_comb begin : nextip_sources
        logic target_valid_resident, target_needs_btb, target_next_needs_btb;
        restart_request = '0;
        prediction_request = '0;
        demand_request = '0;
        target_request = '0;
        target_next_request = '0;
        sequential_request = '0;
        lookahead2_request = '0;
        revisit_request = '0;
        revisit_line = next_line;
        revisit_linear = next_linear;
        target_valid_resident = 1'b0;
        target_needs_btb = 1'b0;
        target_next_needs_btb = 1'b0;
        for (int line = 0; line < LINES; line++) begin
            if (state.lines[line].valid && state.lines[line].base == target_line) begin
                target_valid_resident = 1'b1;
                if (!btb_result_covers(state.lines[line].prediction, state.target_raw_lin))
                    target_needs_btb = 1'b1;
            end
            if ((LINES >= 3) && state.lines[line].valid && state.lines[line].base == target_next_line &&
                    !btb_result_covers(state.lines[line].prediction, state.target_next_raw_lin))
                target_next_needs_btb = 1'b1;
        end
        // Far/event redirects change CS on this edge; use the new base next
        // clock. Same-CS BAC/JEU requests can enter the mux immediately.
        restart_request.valid = redirect_valid && retain_blocks;
        restart_request.pc = restart_pc;
        prediction_request.valid = stage13_taken;
        prediction_request.target = 1;
        prediction_request.pc = stage13_target;
        demand_request.valid = (!hold_sequential || mark_retry_active) && !half_resident(head_line);
        demand_request.pc = next_pc;
        // Speculation yields when it has nowhere to land. A target request
        // that cannot be serviced - not resident, and no half free or
        // reclaimable - would otherwise win this mux every clock and starve
        // the revisit request the IFBR needs to make progress. That deadlocks
        // the machine: the head block's prediction never arrives, so the IFBR
        // never accepts its window, so ID never advances, so both halves stay
        // wanted and no half ever frees. Observed as a hard stall at
        // F000:07F9 with an unservable target at 0x000f05e0.
        target_request.valid = !mark_retry_active && state.target_valid && !half_resident(target_line) &&
            (!state.target_deferred || hold_sequential) && target_slot_available;
        target_request.target = 1;
        target_request.pc = state.target_pc;
        // 3+-half ISB target+16 lookahead (and resident target BTB revisit):
        // placed below sequential/revisit so it never delays active-window fetches,
        // yet launches immediately once target_line is resident or hold_sequential=1.
        // Never re-probe BTB on `head_line`/`next_line` while `!hold_sequential`,
        // or a same-line speculative target (`target_pc` in `head_line`) can overwrite
        // `head_linear`'s BTB result and livelock with `revisit_request`.
        if (!mark_retry_active && state.target_valid && (!state.target_deferred || hold_sequential) &&
                (hold_sequential || (target_line != head_line && target_line != next_line)) &&
                target_needs_btb && !target_btb_inflight) begin
            target_next_request.valid = 1;
            target_next_request.target = 1;
            target_next_request.target_next = 0;
            target_next_request.pc = state.target_pc;
        end else if (!mark_retry_active && (LINES >= 3) && state.target_valid &&
                (!state.target_deferred || hold_sequential) &&
                target_valid_resident && !target_needs_btb && !target_btb_inflight &&
                !target_predicted_taken &&
                ((!half_resident(target_next_line) && target_next_slot_available) ||
                 ((hold_sequential || (target_next_line != head_line && target_next_line != next_line)) &&
                  target_next_needs_btb && !target_next_btb_inflight))) begin
            target_next_request.valid = 1;
            target_next_request.target = 1;
            target_next_request.target_next = 1;
            target_next_request.pc = state.target_next_pc;
        end
        // When `mark_retry_active` is asserted (ID stuck waiting for marks on a
        // split instruction whose head block carries a stale/aliased BTB taken
        // hit, e.g. JIT/SMC code), override `!head_predicted_taken` and
        // `!hold_sequential` so `next_line` is fetched and ILD/BAC can resolve
        // the split instruction and clear the phantom BTB prediction.
        sequential_request.valid = ((!hold_sequential && !head_predicted_taken) || mark_retry_active) &&
            !half_resident(next_line);
        sequential_request.pc = next_block_pc;
        // 3+-half ISB lookahead: fetch block+2 ahead so unaligned 16B windows
        // never stall waiting for the 3rd line's fetch + ILD mark pass, without
        // ever evicting a resident speculative target line.
        lookahead2_request.valid = (LINES >= 3) && !hold_sequential &&
            !head_predicted_taken && !next_predicted_taken && !half_resident(next2_line) &&
            lookahead2_slot_available;
        lookahead2_request.lookahead2 = 1'b1;
        lookahead2_request.pc = next2_block_pc;
        revisit_line = next_line;
        revisit_linear = next_linear;
        // ID's cursor can already point past a grabbed taken branch. Its
        // fall-through is dead even when the bytes are resident: refreshing
        // that offset would replace the prediction needed on a backward grab.
        if (LINES >= 3) begin
            for (int line = 0; line < LINES; line++) begin
                if (!hold_sequential && !head_predicted_taken && !next_predicted_taken &&
                        state.lines[line].valid && state.lines[line].base == next2_line &&
                        !btb_result_covers(state.lines[line].prediction, next2_linear)) begin
                    revisit_request.valid = 1;
                    revisit_request.pc = next2_block_pc;
                    revisit_line = next2_line;
                    revisit_linear = next2_linear;
                end
            end
        end
        for (int line = 0; line < LINES; line++) begin
            if ((!hold_sequential || mark_retry_active) && state.lines[line].valid && state.lines[line].base == next_line &&
                    !btb_result_covers(state.lines[line].prediction, next_linear)) begin
                revisit_request.valid = 1;
                revisit_request.pc = next_block_pc;
                revisit_line = next_line;
                revisit_linear = next_linear;
            end
        end
        for (int line = 0; line < LINES; line++) begin
            if ((!hold_sequential || mark_retry_active) && state.lines[line].valid && state.lines[line].base == head_line &&
                    !btb_result_covers(state.lines[line].prediction, head_linear)) begin
                revisit_request.valid = 1;
                revisit_request.pc = next_pc;
                revisit_line = head_line;
                revisit_linear = head_linear;
            end
        end
    end

    // ---- Stage 11 — per-source line and residency precompute ----------------
    // Each source's physical line and resident half come from registered
    // state (or the redirect's own line), in parallel with request validity.
    function automatic int resident_half(input logic [31:0] base);
        resident_half = -1;
        for (int line = 0; line < LINES; line++)
            if ((state.lines[line].valid || state.lines[line].pending) &&
                    state.lines[line].base == base)
                resident_half = line;
    endfunction
    assign prediction_linear = cs_base + fetch_offset_mask(stage13_target, code32);
    assign prediction_line   = a20(prediction_linear, a20_enable) & 32'hfffffff0;

    // ---- Stage 11 — priority select (the authored narrow-IFU order) ---------
    // 11: select the request and its precomputed linear address in parallel
    // (T4: no post-mux 32-bit `cs_base + pc` adder on the Stage-11 critical path).
    always_comb begin : select_source
        fetch_select_t non_restart_sel;
        logic [31:0] non_restart_lin;
        non_restart_sel = lookahead2_request;
        non_restart_lin = next2_linear;
        if (target_next_request.valid) begin
            non_restart_sel = target_next_request;
            non_restart_lin = target_next_request.target_next ? state.target_next_raw_lin : state.target_raw_lin;
        end
        if (revisit_request.valid) begin
            non_restart_sel = revisit_request;
            non_restart_lin = revisit_linear;
        end
        if (sequential_request.valid) begin
            non_restart_sel = sequential_request;
            non_restart_lin = next_linear;
        end
        if (target_request.valid) begin
            non_restart_sel = target_request;
            non_restart_lin = state.target_raw_lin;
        end
        if (demand_request.valid) begin
            non_restart_sel = demand_request;
            non_restart_lin = head_linear;
        end
        if (prediction_request.valid) begin
            non_restart_sel = prediction_request;
            non_restart_lin = prediction_linear;
        end
        selected = restart_request.valid ? restart_request :
            ((redirect_valid && !retain_blocks) || cs_base_changed) ? '0 : non_restart_sel;
        linear   = restart_request.valid ? redirect_linear : non_restart_lin;
    end
    // 11: the selected source's physical line and resident half.
    always_comb begin : source_lines
        physical = (LINES >= 3) ? next2_line : head_line;
        resident = (LINES >= 3) ? resident_half(next2_line) : -1;
        if (target_next_request.valid) begin
            physical = target_next_request.target_next ? target_next_line : target_line;
            resident = resident_half(target_next_request.target_next ? target_next_line : target_line);
        end
        if (revisit_request.valid) begin
            physical = revisit_line;
            resident = resident_half(revisit_line);
        end
        if (sequential_request.valid) begin
            physical = next_line;
            resident = resident_half(next_line);
        end
        if (target_request.valid) begin
            physical = target_line;
            resident = resident_half(target_line);
        end
        if (demand_request.valid) begin
            physical = head_line;
            resident = resident_half(head_line);
        end
        if (prediction_request.valid) begin
            physical = prediction_line;
            resident = resident_half(prediction_line);
        end
        if (restart_request.valid) begin
            physical = redirect_head;
            resident = resident_half(redirect_head);
        end
    end

`ifndef SYNTHESIS
    // 11 simulation check: the parallel lines and precomputed linear address agree.
    always_ff @(posedge clk) if (reset_n && !init_valid && selected.valid) begin
        assert (linear == (cs_base + fetch_offset_mask(selected.pc, code32)))
            else $fatal(1, "Next-IP precomputed linear=%h disagrees with cs_base+pc=%h (sel=%h)",
                        linear, cs_base + fetch_offset_mask(selected.pc, code32), selected);
        assert (physical == (a20(linear, a20_enable) & 32'hfffffff0))
            else $fatal(1, "Next-IP source line disagrees with the selected linear address");
    end
`endif
endmodule
