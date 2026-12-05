// ALLOC's capacity core (US5721855 Fig. 1 unit 134, stages 21H/21L; Fig. 13/17a).
// Credits, the accepted prefix and identity live here, apart from the unit's
// admission policy and entry writes, so this much stays independently testable.
// Source data is stage 22 (`source_read`). Shen & Lipasti §§7.3.4.5–7.3.5.
// z86 accepts an exact 0..LANES prefix rather than P6's three-or-none ROB policy.
// Whole-macro preflight prevents a bounded instruction deadlocking on its tail.
// LB and SB each retain one reservation port; a second same-kind request waits.
module allocator_credits_core
    import z86_pkg::*;
#(
    parameter int LANES         = 1,
    parameter int ROB_ENTRIES   = NR,
    parameter int LOAD_ENTRIES  = NL,
    parameter int STORE_ENTRIES = NST
) (
    input  logic clk,
    input  logic reset_n,
    input  logic clear,
    input  logic micro_clear = 1'b0,
    input  logic restart_identity,

    input  logic [LANES-1:0] queue_valid,
    input  logic [LANES-1:0] first,
    input  logic [LANES-1:0] is_load,
    input  logic [LANES-1:0] is_store,
    input  logic             macro_stop,
    input  logic             load_ready,
    input  logic             store_ready,
    input  logic [LANES-1:0] emission_stop,
    input  logic [LANES-1:0] rs_ready,
    input  logic [LANES-1:0] rename_ready,
    output logic [LANES-1:0] candidate,   // speculative RAT lookup; not an acceptance
    output logic [LANES-1:0] allowed_out,
    output logic [LANES-1:0] credits_available,
    output logic [LANES-1:0] macro_accept,
    output logic [LANES-1:0] emit_accept,

    input  logic [$clog2(LOAD_ENTRIES + 1)-1:0]  lb_used,
    input  logic [$clog2(STORE_ENTRIES + 1)-1:0] sb_used,
    input  logic [5:0]               rob_used,
    output uop_tag_t                 next_tag,
    input  logic [31:0]              tag_limit,
    input  logic                     tag_draining,
    input  logic [4:0]               uop_count[LANES],
    input  logic [4:0]               load_count[LANES],
    input  logic [4:0]               store_count[LANES],

    input  logic [LANES-1:0] serializing,
    input  logic [LANES-1:0] streaming,
    input  logic [LANES-1:0] uses_flags_state,
    input  logic             serial_release,
    input  logic             flags_state_release,
    input  logic             single_step,
    // Every store the store buffer has released has been performed in the
    // memory system (v16: the D-cache posts cacheable stores).
    input  logic             writes_drained,
    output logic             flags_state_busy,
    output uop_tag_t         flags_state_tag,
    output logic             serial_active,
    output uop_tag_t         serial_start_tag
);
    localparam int FLAGS_Q = 8;
    uop_tag_t flags_q[FLAGS_Q];
    logic [3:0] flags_n;
    logic limit_one;
`ifdef SYNTHESIS
    assign limit_one = 0;
`else
    initial limit_one = $test$plusargs("z86_one_rename");
`endif

    // 21: accept an ordered prefix with capacity for each macro's remaining
    // requests. Younger lanes include resources consumed by older admissions.
    // Consumes registered `lb_used` and `sb_used` counters directly rather than
    // popcounting 16-bit LB and 12-bit SB valid bitmasks on the critical path.
    logic [LANES-1:0] unstopped, allowed;
    always_comb begin : resource_prefix
        logic [5:0] free_loads, free_stores, loads, stores;
        logic blocked, serial_busy;
        free_loads = 6'(LOAD_ENTRIES) - 6'(lb_used);
        free_stores = 6'(STORE_ENTRIES) - 6'(sb_used);
        loads = 6'd0;
        stores = 6'd0;
        // `clear` and `macro_stop` carry this clock's retirement decision.
        // They are held out of this prefix and applied once below: seeding a
        // serial per-lane chain with them ran the ROB scan and its fanout
        // through every lane's credit check and out into the ROB macro
        // table's write enables. The prefix is sticky and a lane masked at
        // the end contributes nothing a younger lane reads, so the result is
        // the same function with the late inputs one gate from the register.
        blocked = 0;
        serial_busy = serial_active;
        unstopped = '0;
        credits_available = '0;
        for (int lane = 0; lane < LANES; lane++) begin
            credits_available[lane] = uop_count[lane] >= 5'd1 && uop_count[lane] <= 5'd16 &&
                7'(rob_used) + 7'(lane) + 7'(uop_count[lane]) <= 7'(ROB_ENTRIES) &&
                !tag_draining && 33'(next_tag) + 33'(lane) + 33'(uop_count[lane]) <= 33'(tag_limit) &&
                6'(load_count[lane]) + loads <= free_loads &&
                6'(store_count[lane]) + stores <= free_stores &&
                (!serializing[lane] || streaming[lane] ||
                 (rob_used == 0 && lane == 0 && sb_used == 0 && writes_drained)) &&
                (!single_step || (rob_used == 0 && lane == 0));
            blocked |= emission_stop[lane] || !rs_ready[lane] ||
                (limit_one && lane != 0) || 7'(rob_used) + 7'(lane) >= 7'(ROB_ENTRIES) ||
                33'(next_tag) + 33'(lane) + 33'd1 > 33'(tag_limit) ||
                (is_load[lane] && (!load_ready || loads != 6'd0 || free_loads <= loads)) ||
                (is_store[lane] && (!store_ready || stores != 6'd0 || free_stores <= stores)) ||
                (first[lane] && (serial_busy || !credits_available[lane]));
            unstopped[lane] = !blocked;
            if (unstopped[lane]) begin
                loads = loads + 6'(is_load[lane]);
                stores = stores + 6'(is_store[lane]);
                if (first[lane]) begin
                    serial_busy |= serializing[lane] && !streaming[lane];
                end
            end
        end
    end
    // Stage 21: queue/BAC availability and backend stop qualify acceptance
    // after RAT lookup. macro_stop blocks only a macro's first lane; missing
    // queue data blocks any lane. Once one stops, every younger lane stops.
    always_comb begin : late_backend_stop
        logic stopped;
        stopped = !reset_n || clear;
        for (int lane = 0; lane < LANES; lane++) begin
            stopped |= !queue_valid[lane] || (first[lane] && macro_stop);
            allowed[lane] = !stopped;
        end
    end
    // Stage 21: keep explicit synthesis barriers on credit/RAT/emit boundaries
    // so Vivado pre-computes `candidate & allowed`, applies late `rename_ready`
    // in 1 LUT2/LUT3, and does not dissolve credit cones into `rs_insert_valid`
    // (fixes `HAPSPathLenReduct` crash on `combined_rat_ready_mask[0]`).
    (* keep = "true", max_fanout = 32 *) logic [LANES-1:0] candidate_k, allowed_k, cand_allowed_k;
    (* keep = "true", max_fanout = 32 *) logic [LANES-1:0] rename_ready_k, emit_accept_k, macro_accept_k;
    assign candidate_k    = unstopped;
    assign allowed_k      = allowed;
    assign cand_allowed_k = candidate_k & allowed_k;
    assign rename_ready_k = rename_ready;
    assign emit_accept_k  = cand_allowed_k & rename_ready_k;
    assign macro_accept_k = emit_accept_k & first;

    assign candidate    = candidate_k;
    assign allowed_out  = allowed_k;
    assign emit_accept  = emit_accept_k;
    assign macro_accept = macro_accept_k;

    assign flags_state_busy = flags_n != 0;
    assign flags_state_tag = flags_q[0];

    logic [3:0] flags_n_next;
    uop_tag_t flags_q_next[FLAGS_Q];
    // 21/93: combine ordered flags-state admissions with an older release.
    always_comb begin
        flags_n_next = flags_n;
        flags_q_next = flags_q;
        if (flags_state_release && flags_n_next != 0) begin
            for (int i = 0; i < FLAGS_Q - 1; i++)
                flags_q_next[i] = flags_q_next[i + 1];
            flags_q_next[FLAGS_Q - 1] = 0;
            flags_n_next -= 1'b1;
        end
        for (int lane = 0; lane < LANES; lane++) begin
            if (macro_accept[lane] && uses_flags_state[lane]) begin
                flags_q_next[flags_n_next[2:0]] = next_tag + uop_tag_t'(lane);
                flags_n_next += 1'b1;
            end
        end
    end

    // 21L allocation state / 93 release: clear overrides reservations;
    // identity restart is permitted only after every owner has drained.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            next_tag <= 1;
            serial_active <= 0;
            serial_start_tag <= 0;
            flags_n <= 0;
            flags_q <= '{default: '0};
        end else begin
            assert (tag_limit >= 32 && tag_limit <= UOP_TAG_LIMIT)
                else $fatal(1, "ROB tag limit exceeds compact identity range or cannot admit a macro");
            assert (((emit_accept + 1'b1) & emit_accept) == '0)
                else $fatal(1, "Allocation accepted a non-prefix group");
            if (serial_release) serial_active <= 0;
            if (|emit_accept) next_tag <= next_tag + uop_tag_t'($countones(emit_accept));
            for (int lane = 0; lane < LANES; lane++) begin
                if (macro_accept[lane]) begin
                    serial_active <= serializing[lane];
                    if (serializing[lane]) serial_start_tag <= next_tag + uop_tag_t'(lane);
                end
            end
            flags_n <= flags_n_next;
            flags_q <= flags_q_next;
            if (clear) begin
                if (!micro_clear) serial_active <= 0;
                flags_n <= 0;
                flags_q <= '{default: '0};
            end
            if (restart_identity) begin
                assert (rob_used == 0 && !(|emit_accept))
                    else $fatal(1, "Allocator identity restart with live grants");
                next_tag <= 1;
            end
        end
    end
endmodule
