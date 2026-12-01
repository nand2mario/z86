// Stage 83: qualify live result buses and broadcast PDst/data to ROB and RS.
// Shen & Lipasti §§7.2.2, 7.4.1 / Fig. 7.14; US5721855 Fig. 17b.
// The ROB identity check precedes acceptance. No architectural RRF write
// occurs here; stage 93 owns in-order publication.
module writeback_broadcast
    import z86_pkg::*;
#(
    parameter int LANES = WB_LANES
) (
    input  logic [LANES-1:0] valid,
    input  writeback_t       payload[LANES],
    input  logic [LANES-1:0] ready,
    input  rob_owner_t       owner[LANES],
    output logic [LANES-1:0] live,
    output logic [LANES-1:0] accepted,
    output writeback_t       rs_payload[LANES],
    output uop_tag_t        macro_tag[LANES],
    output logic [5:0]      kind[LANES]
);
    for (genvar lane = 0; lane < LANES; lane++) begin : result_lane
        assign live[lane] = owner[lane].valid;
        assign accepted[lane] = valid[lane] && ready[lane] && live[lane];
        assign macro_tag[lane] = owner[lane].macrotag;
        assign kind[lane] = 6'(owner[lane].kind);
        // 83: publish only flags owned by the completing operation.
        always_comb begin
            rs_payload[lane] = payload[lane];
            rs_payload[lane].flag_mask = uop_mask_is_eflags(owner[lane].kind) ?
                (payload[lane].flag_mask & owner[lane].mask) : 6'd0;
        end
    end
endmodule
