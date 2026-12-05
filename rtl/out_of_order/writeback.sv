// Writeback bus: US5721855 Fig. 1 writeback bus 139 and Fig. 25, stages 81–83.
// Execution and memory producers offer completions; three full result lanes
// carry the granted ones to the ROB result buffer (Fig. 16 "Write back data")
// and the RS CAMs (Fig. 14 "WB Tag"), while STA (P3) and STD (P4) complete
// through dedicated status-only ROB ports (Fig. 17b), qualified by live ROB ownership.
// z86 deviation: P6 schedules result buses at dispatch (C7 §7.4.1.3); z86
// arbitrates registered completions at 82. The AGU/segment status is held at
// 81 before arbitration, so a ROB fault lookup cannot reach the integer grant
// and stage-32 early wakeup in the same cycle.
//
// Signal map: producer offers → wb_requests/wb_candidates; bus 139 lanes →
// wb_valid/wb_payload; accepted broadcast → wb_broadcast/wb_rs_payload.
module writeback
    import z86_pkg::*;
(
    input  logic                  clk,
    input  logic                  reset_n,
    input  logic                  init_valid,

    // 81: AGU/segment status offered by the MOB and the segment unit.
    input  logic                  mob_status_request,
    input  writeback_t            mob_status_candidate,
    input  logic                  segment_result_valid,
    input  writeback_t            segment_candidate,
    output logic                  status_accept,
    output logic                  status_ready,
    output writeback_t            status_candidate,
    output logic                  status_held_valid,

    // 82: producer requests and candidates.
    input  logic                  md_resp,
    input  logic                  md_response_live,
    input  logic                  md_req,
    input  logic                  md_ready,
    input  logic                  md_reserved,
    input  writeback_t            md_candidate,
    input  logic                  integer_execute,
    input  execution_payload_t    integer_payload,
    input  logic                  integer_live,
    input  logic                  integer_supported,
    input  writeback_t            integer_candidate,
    input  logic                  integer1_execute = 1'b0,
    input  execution_payload_t    integer1_payload = '0,
    input  logic                  integer1_live = 1'b0,
    input  logic                  integer1_supported = 1'b1,
    input  logic                  micro_result_ready = 1'b1,
    input  writeback_t            integer1_candidate = '0,
    input  logic                  load_request,
    input  writeback_t            load_candidate,
    input  logic                  io_request,
    input  writeback_t            io_candidate,
    input  logic                  sta_status_request = 1'b0,
    input  uop_tag_t              sta_status_tag = '0,
    input  logic [7:0]            sta_status_fault = '0,
    input  logic                  std_status_request = 1'b0,
    input  writeback_t            std_status_candidate = '0,
    output logic [WB_SOURCES-1:0] wb_requests,
    output logic [WB_SOURCES-1:0] wb_grants,

    // 83: bus lanes, ROB ownership per lane and accepted broadcast.
    input  rob_owner_t            wb_owner[WB_LANES],
    input  rob_owner_t            sta_owner = '0,
    input  rob_owner_t            std_owner = '0,
    output logic [WB_LANES-1:0]   wb_valid,
    output writeback_t            wb_payload[WB_LANES],
    output logic [WB_LANES-1:0]   wb_broadcast,
    output writeback_t            wb_rs_payload[WB_LANES],
    output logic                  sta_wb_valid,
    output uop_tag_t              sta_wb_tag,
    output logic [7:0]            sta_wb_fault,
    output logic                  std_wb_valid,
    output uop_tag_t              std_wb_tag,
    output logic [15:0]           std_wb_fp_flags,
    output logic                  std_wb_suppressed,
    output logic                  sta_std_held_valid,
    output uop_tag_t              macro_observation_tag[COMPLETE_LANES],
    output logic [5:0]            wb_kind[COMPLETE_LANES]
);
    /* verilator no_inline_module */
    writeback_t status_held_payload;
    logic status_request;
    writeback_t wb_candidates[WB_SOURCES];
    logic [WB_LANES-1:0] wb_live;
    uop_tag_t wb_macro_tag[WB_LANES];
    logic [5:0] wb_lane_kind[WB_LANES];
    logic sta_held_valid, std_held_valid;
    uop_tag_t sta_held_tag, std_held_tag;
    logic [7:0] sta_held_fault;
    logic [15:0] std_held_fp_flags;
    logic        std_held_suppressed;
    assign sta_std_held_valid = sta_held_valid || std_held_valid;

    assign status_request = mob_status_request || segment_result_valid;
    assign status_candidate = segment_result_valid ? segment_candidate : mob_status_candidate;
    // Stage 81: hold the complete AGU/segment status before shared arbitration.
    // A producer transfers its side effects on status_accept. Stage 82 then
    // arbitrates registered ownership, so a ROB fault lookup cannot reach the
    // integer grant and stage-32 early wakeup in this same cycle.
    assign status_ready = reset_n && !init_valid &&
        (!status_held_valid || wb_grants[WB_MEMORY]);
    assign status_accept = status_ready && status_request;
    // Stage 81 completion capture: consume/refill is permitted. Ordinary
    // recovery leaves held tags to drain through WB's existing live-ROB check.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            status_held_valid <= 0;
        end else if (status_accept) begin
            status_held_valid <= 1;
            status_held_payload <= status_candidate;
        end else if (wb_grants[WB_MEMORY]) begin
            status_held_valid <= 0;
        end
    end

    // Stage 82 -> 83: dedicated non-arbitrated ROB status ports for STA (P3)
    // and STD (P4), US5721855 Fig. 17b. Each accepts one completion per clock.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            sta_held_valid <= 0;
            sta_held_tag <= 0;
            sta_held_fault <= 0;
            std_held_valid <= 0;
            std_held_tag <= 0;
            std_held_fp_flags <= 16'd0;
            std_held_suppressed <= 1'b0;
        end else begin
            sta_held_valid <= sta_status_request;
            if (sta_status_request) begin
                sta_held_tag <= sta_status_tag;
                sta_held_fault <= sta_status_fault;
            end
            std_held_valid <= std_status_request;
            if (std_status_request) begin
                std_held_tag <= std_status_candidate.tag;
                std_held_fp_flags <= std_status_candidate.flags[15:0];
                std_held_suppressed <= std_status_candidate.suppressed;
            end
        end
    end
    assign sta_wb_valid = sta_held_valid && sta_owner.valid;
    assign sta_wb_tag = sta_held_tag;
    assign sta_wb_fault = sta_held_fault;
    assign std_wb_valid = std_held_valid && std_owner.valid;
    assign std_wb_tag = std_held_tag;
    assign std_wb_fp_flags = std_held_fp_flags;
    assign std_wb_suppressed = std_held_suppressed;

    // 82: eligibility precedes arbitration; grants only affect receiver side effects.
    // WB_MULDIV omits Stage-82 ROB live lookup (matching WB_LOAD/MEMORY/IO); Stage-83
    // `writeback_broadcast` discards squashed tags via `wb_owner[0].valid`, severing the
    // `ieu -> rob -> writeback -> rs` critical loop on Port 0.
    always_comb begin : writeback_requests
        wb_requests = '0;
        if (reset_n && !init_valid) begin
            wb_requests[WB_MULDIV] = md_resp;
            wb_requests[WB_LOAD] = load_request;
            wb_requests[WB_INTEGER] = integer_execute && !(integer_payload.u.kind inside {U_MUL, U_DIV, U_FP_PIPE}) &&
                (!SINGLE_ALU || !has_ms_feedback(integer_payload.u.kind, integer_payload.u.op) ||
                 (integer_payload.u.kind == U_MICROBRANCH && integer_payload.u.counted) || micro_result_ready);
            wb_requests[WB_INTEGER1] = integer1_execute &&
                (!has_ms_feedback(integer1_payload.u.kind, integer1_payload.u.op) ||
                 (integer1_payload.u.kind == U_MICROBRANCH && integer1_payload.u.counted) || micro_result_ready);
            wb_requests[WB_MEMORY] = status_held_valid;
            wb_requests[WB_IO] = io_request;
        end
    end
    // Each producer calculates a candidate independently. Only its grant
    // transfers ownership; WB acceptance is a later, separate transaction.
    assign wb_candidates[WB_MULDIV] = md_candidate;
    assign wb_candidates[WB_LOAD] = load_candidate;
    assign wb_candidates[WB_INTEGER] = integer_candidate;
    assign wb_candidates[WB_INTEGER1] = integer1_candidate;
    assign wb_candidates[WB_MEMORY] = status_held_payload;
    assign wb_candidates[WB_IO] = io_candidate;
    writeback_arbitrate #(
        .LANES(WB_LANES)
    ) writeback_arbitrate (
        .clk,
        .reset_n    (reset_n && !init_valid),
        .requests   (wb_requests),
        .grants     (wb_grants),
        .candidates (wb_candidates),
        .valid      (wb_valid),
        .payload    (wb_payload),
        .ready      ('1),
        .live       (wb_live)
    );
    writeback_broadcast writeback_broadcast (
        .valid      (wb_valid),
        .payload    (wb_payload),
        .ready      ('1),
        .owner      (wb_owner),
        .live       (wb_live),
        .accepted   (wb_broadcast),
        .rs_payload (wb_rs_payload),
        .macro_tag  (wb_macro_tag),
        .kind       (wb_lane_kind)
    );
    for (genvar lane = 0; lane < WB_LANES; lane++) begin : complete_wb_map
        assign macro_observation_tag[lane] = wb_macro_tag[lane];
        assign wb_kind[lane] = wb_lane_kind[lane];
    end
    assign macro_observation_tag[WB_LANES] = sta_owner.macrotag;
    assign wb_kind[WB_LANES] = 6'(sta_owner.kind);
    assign macro_observation_tag[WB_LANES + 1] = std_owner.macrotag;
    assign wb_kind[WB_LANES + 1] = 6'(std_owner.kind);

    // Every issued operation already owns a result slot; variable-latency units
    // additionally retain their completion until a writeback lane accepts it.
    // 83 simulation checks: sample accepted transactions after reset, not
    // time-zero combinational transients before the WB owner is initialized.
    always @(posedge clk)
        if (reset_n && !init_valid) begin
            for (int lane = 0; lane < WB_LANES; lane++)
                for (int older = 0; older < lane; older++)
                    assert (!(wb_broadcast[lane] && wb_broadcast[older]) ||
                            wb_payload[lane].tag != wb_payload[older].tag)
                        else $fatal(1, "Duplicate completion identity");
            if (wb_grants[WB_INTEGER])
                assert (integer_supported) else $fatal(1, "Unknown integer0 uop");
            if (wb_grants[WB_INTEGER1])
                assert (integer1_supported) else $fatal(1, "Unknown integer1 uop");
            if (md_req && md_ready)
                assert (integer_live)
                else $fatal(1, "Mul/div lacks ROB credit");
        end
endmodule
