// Registered misprediction cutoff. Retirement's common clear has final priority.
module recovery
    import z86_pkg::*;
(
    input  logic        clk,
    input  logic        reset_n,
    input  logic        clear,
    input  logic        faulted,
    input  logic        event_valid,
    input  logic        event_live,
    input  uop_tag_t    event_tag,
    input  uop_tag_t    event_last_tag,
    input  logic [31:0] event_target,
    (* max_fanout = 48 *) output logic accept,
    output logic        active,
    output uop_tag_t    cutoff,
    output logic [31:0] target
);
    logic active_d;
    z86_pkg::uop_tag_t cutoff_d;
    z86_pkg::uop_tag_t branch_tag_q;
    logic [31:0] target_d;

    // Qualification uses only the recorded branch. A simultaneous retirement clear
    // cancels the newly recorded state, without a clear-to-event ready loop.
    assign accept = event_valid && event_live && !faulted && (!active || event_tag < branch_tag_q);
    assign active_d = clear ? 1'b0 : accept ? 1'b1 : active;
    // CALL can resolve before its store and stack update. Keep the complete
    // instruction executable; age arbitration still uses the actual branch.
    assign cutoff_d = accept ? event_last_tag : cutoff;
    assign target_d = accept ? event_target : target;
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            active <= 0;
            cutoff <= 0;
            target <= 0;
            branch_tag_q <= 0;
        end else begin
            active <= active_d;
            cutoff <= cutoff_d;
            target <= target_d;
            if (accept) branch_tag_q <= event_tag;
        end
    end
endmodule
