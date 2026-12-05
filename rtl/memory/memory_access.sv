// Stages 41–43: held backend-to-cache request and accepted-response drain count.
// Ordinary recovery cannot cancel a presented request or forget its response.
// C7 §7.6.2 / US5751983 Fig. 6: a checked new load can bypass the holder.
// Backpressure captures it at the edge; ordinary replay/store/IO stays registered.
module memory_access
    import z86_pkg::*;
    import z86_memory_pkg::*;
#(
    parameter bit ENABLE_SKID = 1'b0
) (
    input  logic clk,
    input  logic reset_n,

    input  logic            candidate_valid,
    output logic            candidate_ready,
    output logic            candidate_ready_no_direct,
    input  memory_request_t candidate,

    input  logic            direct_valid,
    output logic            direct_ready,
    input  memory_request_t direct_request,

    output logic            request_valid,
    input  logic            request_ready,
    output memory_request_t request,
    output logic            accepted,

    // The registered holder alone. `request` muxes in this clock's direct
    // bypass, so a consumer that only needs to know which owner is already
    // presented must read this instead of re-deriving it through the bypass.
    output logic            held_presented,
    output memory_request_t held_presented_request,
    output logic            skid_presented,

    input  logic        response_valid,
    output logic        response_ready,
    output logic [31:0] outstanding,
    output logic        drained
);
    logic held_valid, skid_valid_q;
    (* extract_reset = "no" *) z86_memory_pkg::memory_request_t held_request, skid_request_q;
    assign request_valid = held_valid || direct_valid;
    assign request = held_valid ? held_request : direct_request;
    assign accepted = request_valid && request_ready;
    assign direct_ready = !held_valid;
    // When ENABLE_SKID=1 (store-preemption mode), non-urgent senior stores (`MEMORY_STORE`)
    // never depend on `direct_valid` (20-lvl STLF cone): if `!held_valid && direct_valid`,
    // `direct_request` wins the bus while a simultaneous `MEMORY_STORE` captures into
    // `held_request` (`request_ready`) or `skid_request_q` (`!request_ready`). Retry loads
    // (`MEMORY_LOAD`) never enter `skid_request_q`, preserving strict age-order retry selection
    // across L1D misses.
    assign candidate_ready_no_direct = !skid_valid_q && (!held_valid || request_ready);
    assign candidate_ready = (ENABLE_SKID && candidate.owner == MEMORY_STORE) ?
        candidate_ready_no_direct :
        (!skid_valid_q && (held_valid ? request_ready : !direct_valid));
    // Local LB/SB/IO owners always accept or discard tagged responses directly.
    // This counter establishes drain; it is not an associative response table.
    assign response_ready = 1'b1;
    assign held_presented = held_valid;
    assign held_presented_request = held_request;
    assign skid_presented = skid_valid_q;
    assign drained = !request_valid && outstanding == 0;

    // 41–43: advance 1-entry holder (plus 1-entry store preemption skid) and drain counter.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            held_valid <= 0;
            skid_valid_q <= 0;
`ifndef SYNTHESIS
            held_request <= '0;
            skid_request_q <= '0;
`endif
            outstanding <= 0;
        end else begin
            if (ENABLE_SKID) begin
                if (!held_valid) begin
                    if (direct_valid) begin
                        if (request_ready) begin
                            if (candidate_valid && candidate.owner == MEMORY_STORE) begin
                                held_valid   <= 1'b1;
                                held_request <= candidate;
                            end else begin
                                held_valid <= 1'b0;
                            end
                        end else begin
                            held_valid   <= 1'b1;
                            held_request <= direct_request;
                            if (candidate_valid && candidate.owner == MEMORY_STORE) begin
                                skid_valid_q   <= 1'b1;
                                skid_request_q <= candidate;
                            end
                        end
                    end else begin
                        held_valid <= candidate_valid;
                        if (candidate_valid) held_request <= candidate;
                    end
                end else if (skid_valid_q) begin
                    if (request_ready) begin
                        held_valid   <= 1'b1;
                        held_request <= skid_request_q;
                        skid_valid_q <= 1'b0;
                    end
                end else if (request_ready) begin
                    held_valid <= candidate_valid;
                    if (candidate_valid) held_request <= candidate;
                end
            end else begin
                if (direct_valid && direct_ready) begin
                    held_valid <= !request_ready;
                    held_request <= direct_request;
                end else if (candidate_ready) begin
                    held_valid <= candidate_valid;
                    if (candidate_valid) held_request <= candidate;
                end
            end
            // Acceptance refers to the presented owner, never its replacement.
            case ({
                accepted, response_valid
            })
                2'b10: outstanding <= outstanding + 1'b1;
                2'b01: outstanding <= outstanding - 1'b1;
                default: ;
            endcase
            assert (!skid_valid_q || held_valid)
                else $fatal(1, "memory_access skid_valid_q set without held_valid");
            if (response_valid)
                assert (outstanding != 0 || accepted)
                else $fatal(1, "Unowned cache response");
            if (accepted && !response_valid)
                assert (outstanding != 32'hffffffff)
                else $fatal(1, "Memory transport count overflow");
        end
    end
endmodule
