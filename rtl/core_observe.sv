// Simulation-only observation of core owners' private interfaces.
// Bound into core, so every CPU simulation build (unit composition, rs_checks,
// performance_checks, benchmarks, and z86_pc) reads the same
// named views as `observe.<name>` without widening an owner's ports and
// without simulation wiring in core.sv. Excluded from synthesis.
//
// Simulation-only experiment switches ($test$plusargs) in RTL:
//   +z86_ordered_issue   RS dispatch in program order (out_of_order/dispatch_read.sv)
//   +z86_compare_issue   compare out-of-order issue against the ordered choice
//                        (implied by +z86_ordered_issue; dispatch_read.sv)
//   +z86_one_rename      limit rename to one µop per clock (issue/allocator_credits.sv)
// Bench-side switches (for example +retirement_trace in
// tests/rtl/retirement_profile.sv) belong to their monitors. Owner assertions
// stay beside their state as `ifndef SYNTHESIS` blocks.
//
// player_* signals are the pipeline player's stable FST contract
// (tools/pipeline_player): the ISB halves in the player's
// {valid, pending, base, id, data} line layout, the IFU window cursor, the
// decode PC, the ID window rotated to its first lane, the decode slot's µop
// kinds and the MOB's load and store buffer rows. The FST traces
// packed structs as flat vectors, so the player reads these names rather
// than struct bit offsets or owner-internal paths; a hierarchy or layout
// change updates this file, not the player.
`ifndef SYNTHESIS
module core_observe
    import z86_pkg::*;
    import z86_fetch_pkg::*;
    import z86_memory_pkg::*;
(
    // Pipeline player sources (see player_* below).
    input  fetch_state_t              isb_state,
    input  logic [31:0]               ifu_next_pc,
    input  decode_window_t            id_window,
    input  logic [31:0]               decode_pc,
    input  logic                      dec_lookup,       // decoder 0 owns a stage-16 row
    input  logic                      dec_row_valid,    // that row is presented this clock
    input  logic [3:0]                dec_mask,
    input  auop_t                     dec_auops[4],
    input  logic [31:0]               dec_row_pc,
    input  logic                      dec_pair,         // decoder 1's Auop joins the row
    input  auop_t                     dec_simple,
    input  load_entry_t               lb_entries[NL],
    input  logic [$clog2(NL)-1:0]     lb_head,
    input  store_entry_t              sb_entries[NST],
    input  logic [$clog2(NST + 1)-1:0] sb_used,
    input  logic [$clog2(NST)-1:0]    sb_head,
    input  logic [$clog2(NS)-1:0]     dispatch_index[DISPATCH_PORTS],
    input  logic [DISPATCH_PORTS-1:0] dispatch_valid,
    input  rs_entry_t                 integer_preview,
    input  logic                      ordered_issue,
    input  logic [NS-1:0]             rs_eligible[DISPATCH_PORTS],
    input  rs_entry_t                 rs_entries[NS],
    input  logic [NS-1:0]             rs_int_available,
    input  logic [NS-1:0]             rs_mem_available,
    input  logic [$clog2(NS)-1:0]     rs_preview_index,
    input  logic [NS-1:0]             rs_release,
    input  uop_tag_t                  rs_release_tag[NS],
    input  logic [NS-1:0]             rs_resident,
    input  logic [NS-1:0]             rs_schedule_ready,
    input  logic [NS-1:0]             rs_schedule_ready_early,
    input  logic [$clog2(NS)-1:0]     rs_selected[DISPATCH_PORTS],
    input  logic [DISPATCH_PORTS-1:0] rs_selected_valid,
    input  logic [NS-1:0]             rs_sta_available,
    input  logic [NS-1:0]             rs_std_available,
    input  retirement_payload_t       commit_payload0,
    input  logic [5:0]                rob_head,
    input  logic [5:0]                source_a_address[RENAME_LANES],
    input  logic [5:0]                source_b_address[RENAME_LANES],
    input  logic [63:0]               rrf_a[RENAME_LANES],
    input  logic [63:0]               rrf_b[RENAME_LANES],
    input  local_flags_t              rrf_local_flags[RENAME_LANES],
    input  count_packet_t             rrf_count_packet[RENAME_LANES],
    input  logic [15:0]               retirement_window_done,
    input  logic [7:0]                retirement_window_fault[16],
    input  uop_tag_t                  retirement_query_tag,
    input  logic                      retirement_stream_valid,
    input  logic                      retirement_eom,
    input  uop_tag_t                  retirement_data_tag0,
    input  rob_entry_t                rob_commit_entry0,
    input  uop_tag_t                  retirement_data_tag1,
    input  rob_entry_t                rob_commit_entry1,
    input  macro_descriptor_t         macro_oldest,
    input  macro_descriptor_t         retirement_query_macro,
    input  uop_tag_t                  retirement_query_tag1,
    input  macro_descriptor_t         retirement_query_macro1,
    input  logic                      retirement_candidate_valid,
    input  macro_descriptor_t         retirement_candidate_macro,
    input  z86_pkg::uop_tag_t         retirement_candidate_tag,
    input  logic [4:0]                retirement_candidate_count,
    input  logic                      retirement_candidate_eom,
    input  logic [7:0]                retirement_candidate_fault,
    input  logic                      retirement_candidate1_valid,
    input  macro_descriptor_t         retirement_candidate1_macro,
    input  z86_pkg::uop_tag_t         retirement_candidate1_tag,
    input  logic [4:0]                retirement_candidate1_count,
    input  logic                      retirement_candidate1_eom,
    input  logic [7:0]                retirement_candidate1_fault,
    input  logic                      retirement_candidate2_valid,
    input  macro_descriptor_t         retirement_candidate2_macro,
    input  z86_pkg::uop_tag_t         retirement_candidate2_tag,
    input  logic [4:0]                retirement_candidate2_count,
    input  logic                      retirement_candidate2_eom,
    input  logic [7:0]                retirement_candidate2_fault,
    input  logic                      retirement_start,
    input  logic                      retirement_start_ready,
    input  logic                      retirement_fault_ready,
    input  z86_pkg::uop_tag_t         retirement_start_tag,
    input  z86_pkg::uop_tag_t         retirement_start_macro,
    input  logic [4:0]                retirement_start_count,
    input  logic                      retirement_data_read0,
    input  logic                      retirement_data_read1,
    input  logic                      retirement_data_read2,
    input  logic [2:0]                retirement_data_valid,
    input  logic [2:0]                retirement_data_ready,
    input  retirement_payload_t       commit_payload1,
    input  retirement_payload_t       commit_payload2,
    input  logic                      retirement_prefetch_valid,
    input  uop_tag_t                  retirement_prefetch_tag,
    input  uop_tag_t                  retirement_prefetch_macro,
    input  logic                      restore_repeat_flags,
    input  logic [31:0]               repeat_flags,
    input  logic                      event_running,
    input  logic                      event_software,
    input  logic                      event_hold,
    input  logic                      debug_trap,
    input  logic [7:0]                requested_vector,
    input  logic [4:0]                software_length,
    input  logic                      interrupt_shadow,
    input  logic                      debug_shadow,
    input  logic                      retirement_pair,
    input  logic                      retirement_triple,
    input  logic [63:0]               rrf_write_data[RETIRE_LANES],
    input  extraction_t               rrf_write_lane[RETIRE_LANES],
    input  local_flags_t              rrf_write_local_flags[RETIRE_LANES],
    input  count_packet_t             rrf_write_count_packet[RETIRE_LANES],
    input  logic [RETIRE_LANES-1:0]   rrf_flags_write,
    input  logic [31:0]               rrf_flags_mask[RETIRE_LANES],
    input  logic [31:0]               rrf_flags_data[RETIRE_LANES],
    input  logic                      rrf_publish_older,
    input  logic                      publish_prefix,
    input  logic                      macro_target_write,
    input  logic [4:0]                commit_index,
    input  logic [4:0]                commit_left,
    input  logic [31:0]               recovery_target,
    input  logic                      clk,
    input  logic                      ms_resume_valid,
    input  logic                      ms_resume_ready,
    input  logic [32:0]               ms_resume_data
);
    // Pipeline player views (simulation-only FST contract).
    logic [193:0] player_isb_line[FETCH_HALVES];
    logic [31:0] player_ifu_pc, player_decode_pc, player_isb_address, player_isb_target_pc;
    logic [31:0] player_isb_outstanding;
    logic player_isb_held, player_isb_target_valid;
    logic [127:0] player_iq_bytes;
    logic [31:0] player_iq_pc;
    logic [4:0] player_iq_count, player_iq_len0, player_iq_len1;
    logic player_iq_ok0, player_iq_ok1;
    // Stage-16 decode slot: decoder 0's row lanes, then decoder 1's paired
    // Auop as a fifth lane, each as its µop kind.
    logic player_dec_slot, player_dec_pair;
    logic [4:0] player_dec_mask;
    logic [4:0] player_dec_kind[5];
    // MOB 2520/2535: load buffer rows as {phase[2:0], tag, address} and store
    // buffer rows as {valid, ar, dr, senior, pending, tag, address, data}.
    logic [50:0] player_lb[NL];
    logic [84:0] player_sb[NST];
    logic [$clog2(NL)-1:0] player_lb_head;
    logic [$clog2(NST)-1:0] player_sb_head;
    logic [$clog2(NST + 1)-1:0] player_sb_used;
    for (genvar half = 0; half < FETCH_HALVES; half++) begin : player_lines
        assign player_isb_line[half] = {isb_state.lines[half].valid, isb_state.lines[half].pending,
            isb_state.lines[half].base, isb_state.lines[half].id, isb_state.lines[half].data};
    end
    assign player_ifu_pc = ifu_next_pc;
    // The slot's instruction while decoder 0 owns a row, else the lookup PC.
    assign player_decode_pc = dec_lookup ? dec_row_pc : decode_pc;
    assign player_dec_slot = dec_row_valid;
    assign player_dec_pair = dec_pair;
    assign player_dec_mask = {dec_pair, dec_mask};
    for (genvar lane = 0; lane < 4; lane++) begin : player_dec_lanes
        assign player_dec_kind[lane] = 5'(dec_auops[lane].u.kind);
    end
    assign player_dec_kind[4] = 5'(dec_simple.u.kind);
    assign player_isb_held = isb_state.held;
    assign player_isb_outstanding = 32'(isb_state.outstanding);
    assign player_isb_address = isb_state.address;
    assign player_isb_target_valid = isb_state.target_valid;
    assign player_isb_target_pc = isb_state.target_pc;
    // The ID window from its first steered lane, as the player draws it.
    assign player_iq_bytes = id_window.bytes >> (id_window.lanes[0].offset[3:0] * 8);
    assign player_iq_pc = id_window.pc + 32'(id_window.lanes[0].offset);
    assign player_iq_count = id_window.count > id_window.lanes[0].offset ?
        id_window.count - id_window.lanes[0].offset : 5'd0;
    assign player_iq_len0 = id_window.lanes[0].length;
    assign player_iq_len1 = id_window.lanes[1].length;
    assign player_iq_ok0 = id_window.lanes[0].valid;
    assign player_iq_ok1 = id_window.lanes[1].valid;
    for (genvar row = 0; row < NL; row++) begin : player_loads
        assign player_lb[row] = {3'(lb_entries[row].phase), lb_entries[row].tag, lb_entries[row].address};
    end
    for (genvar row = 0; row < NST; row++) begin : player_stores
        assign player_sb[row] = {sb_entries[row].valid, sb_entries[row].ar, sb_entries[row].dr,
            sb_entries[row].senior, sb_entries[row].pending, sb_entries[row].tag,
            sb_entries[row].address, sb_entries[row].data[31:0]};
    end
    assign player_lb_head = lb_head;
    assign player_sb_head = sb_head;
    assign player_sb_used = sb_used;
    logic trace_ms_replies = 0;
    initial trace_ms_replies = $test$plusargs("z86_trace_ms_replies");
    always @(posedge clk)
        if (trace_ms_replies && ms_resume_valid && ms_resume_ready)
            $display("FRONTEND_REPLY %09x", ms_resume_data);
endmodule

bind core core_observe observe (
    .isb_state(ifu.instruction_fetch.state_q),
    .ifu_next_pc(ifu.pointer_logic.next_pc_q),
    .id_window(decoder.decode_window),
    .decode_pc(decoder.full_decoder.fetch_pc),
    .dec_lookup(decoder.full_decoder.lookup_pending_q),
    .dec_row_valid(decoder.full_decoder.row_valid),
    .dec_mask(decoder.full_decoder.image_mask),
    .dec_auops(decoder.full_decoder.auops),
    .dec_row_pc(decoder.full_decoder.image_metadata.pc),
    .dec_pair(decoder.full_decoder.pair_valid),
    .dec_simple(decoder.simple_packet),
    .lb_entries(mob.lb_entries),
    .lb_head(mob.lb_head),
    .sb_entries(mob.sb_entries),
    .sb_used(mob.sb_used),
    .sb_head(mob.sb_head),
    .dispatch_index(reservation_station.dispatch_index),
    .dispatch_valid(reservation_station.dispatch_valid),
    .integer_preview(reservation_station.integer_preview),
    .ordered_issue(reservation_station.ordered_issue),
    .rs_eligible(reservation_station.rs_eligible),
    .rs_entries(reservation_station.rs_entries),
    .rs_int_available(reservation_station.rs_int_available),
    .rs_mem_available(reservation_station.rs_mem_available),
    .rs_preview_index(reservation_station.rs_preview_index),
    .rs_release(reservation_station.rs_release),
    .rs_release_tag(reservation_station.rs_release_tag),
    .rs_resident(reservation_station.rs_resident),
    .rs_schedule_ready(reservation_station.rs_schedule_ready),
    .rs_schedule_ready_early(reservation_station.rs_schedule_ready_early),
    .rs_selected(reservation_station.rs_selected),
    .rs_selected_valid(reservation_station.rs_selected_valid),
    .rs_sta_available(reservation_station.rs_sta_available),
    .rs_std_available(reservation_station.rs_std_available),
    .commit_payload0(reorder_buffer.commit_payload0),
    .rob_head(reorder_buffer.rob_head),
    .source_a_address(reorder_buffer.source_a_address),
    .source_b_address(reorder_buffer.source_b_address),
    .rrf_a(reorder_buffer.rrf_a),
    .rrf_b(reorder_buffer.rrf_b),
    .rrf_local_flags(reorder_buffer.rrf_local_flags),
    .rrf_count_packet(reorder_buffer.rrf_count_packet),
    .retirement_window_done(reorder_buffer.retirement_window_done),
    .retirement_window_fault(reorder_buffer.retirement_window_fault),
    .retirement_query_tag(reorder_buffer.retirement_query_tag),
    .retirement_stream_valid(reorder_buffer.retirement_stream_valid),
    .retirement_eom(reorder_buffer.retirement_eom),
    .retirement_data_tag0(reorder_buffer.retirement_data_tag0),
    .rob_commit_entry0(reorder_buffer.rob_commit_entry0),
    .retirement_data_tag1(reorder_buffer.retirement_data_tag1),
    .rob_commit_entry1(reorder_buffer.rob_commit_entry1),
    .macro_oldest(reorder_buffer.macro_oldest),
    .retirement_query_macro(reorder_buffer.retirement_query_macro),
    .retirement_query_tag1(reorder_buffer.retirement_query_tag1),
    .retirement_query_macro1(reorder_buffer.retirement_query_macro1),
    .retirement_candidate_valid(reorder_buffer.retirement_candidate_valid),
    .retirement_candidate_macro(reorder_buffer.retirement_candidate_macro),
    .retirement_candidate_tag(reorder_buffer.retirement_candidate_tag),
    .retirement_candidate_count(reorder_buffer.retirement_candidate_count),
    .retirement_candidate_eom(reorder_buffer.retirement_candidate_eom),
    .retirement_candidate_fault(reorder_buffer.retirement_candidate_fault),
    .retirement_candidate1_valid(reorder_buffer.retirement_candidate1_valid),
    .retirement_candidate1_macro(reorder_buffer.retirement_candidate1_macro),
    .retirement_candidate1_tag(reorder_buffer.retirement_candidate1_tag),
    .retirement_candidate1_count(reorder_buffer.retirement_candidate1_count),
    .retirement_candidate1_eom(reorder_buffer.retirement_candidate1_eom),
    .retirement_candidate1_fault(reorder_buffer.retirement_candidate1_fault),
    .retirement_candidate2_valid(reorder_buffer.retirement_candidate2_valid),
    .retirement_candidate2_macro(reorder_buffer.retirement_candidate2_macro),
    .retirement_candidate2_tag(reorder_buffer.retirement_candidate2_tag),
    .retirement_candidate2_count(reorder_buffer.retirement_candidate2_count),
    .retirement_candidate2_eom(reorder_buffer.retirement_candidate2_eom),
    .retirement_candidate2_fault(reorder_buffer.retirement_candidate2_fault),
    .retirement_start(reorder_buffer.retirement_start),
    .retirement_start_ready(reorder_buffer.retirement_start_ready),
    .retirement_fault_ready(reorder_buffer.retirement_fault_ready),
    .retirement_start_tag(reorder_buffer.retirement_start_tag),
    .retirement_start_macro(reorder_buffer.retirement_start_macro),
    .retirement_start_count(reorder_buffer.retirement_start_count),
    .retirement_data_read0(reorder_buffer.retirement_data_read0),
    .retirement_data_read1(reorder_buffer.retirement_data_read1),
    .retirement_data_read2(reorder_buffer.retirement_data_read2),
    .retirement_data_valid(reorder_buffer.retirement_data_valid),
    .retirement_data_ready(reorder_buffer.retirement_data_ready),
    .commit_payload1(reorder_buffer.commit_payload1),
    .commit_payload2(reorder_buffer.commit_payload2),
    .retirement_prefetch_valid(reorder_buffer.retirement_prefetch_valid),
    .retirement_prefetch_tag(reorder_buffer.retirement_prefetch_tag),
    .retirement_prefetch_macro(reorder_buffer.retirement_prefetch_macro),
    .restore_repeat_flags(reorder_buffer.restore_repeat_flags),
    .repeat_flags(reorder_buffer.repeat_flags),
    .event_running(reorder_buffer.event_running),
    .event_software(reorder_buffer.event_software),
    .event_hold(reorder_buffer.event_hold),
    .debug_trap(reorder_buffer.debug_trap),
    .requested_vector(reorder_buffer.requested_vector),
    .software_length(reorder_buffer.software_length),
    .interrupt_shadow(reorder_buffer.interrupt_shadow),
    .debug_shadow(reorder_buffer.debug_shadow),
    .retirement_pair(reorder_buffer.retirement_pair),
    .retirement_triple(reorder_buffer.retirement_triple),
    .rrf_write_data(reorder_buffer.rrf_write_data),
    .rrf_write_lane(reorder_buffer.rrf_write_lane),
    .rrf_write_local_flags(reorder_buffer.rrf_write_local_flags),
    .rrf_write_count_packet(reorder_buffer.rrf_write_count_packet),
    .rrf_flags_write(reorder_buffer.rrf_flags_write),
    .rrf_flags_mask(reorder_buffer.rrf_flags_mask),
    .rrf_flags_data(reorder_buffer.rrf_flags_data),
    .rrf_publish_older(reorder_buffer.rrf_publish_older),
    .publish_prefix(reorder_buffer.publish_prefix),
    .macro_target_write(reorder_buffer.macro_target_write),
    .commit_index(reorder_buffer.commit_index),
    .commit_left(reorder_buffer.commit_left),
    .recovery_target(reorder_buffer.recovery_target),
    .clk(clk),
    .ms_resume_valid(ms.micro_resume_valid),
    .ms_resume_ready(ms.micro_resume_ready),
    .ms_resume_data(ms.micro_resume_data)
);
`endif
