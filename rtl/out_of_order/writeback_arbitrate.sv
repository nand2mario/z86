// Stages 81–82: shared producer arbitration and held completion lanes.
// Chapter 7 §7.4.1.3 / Fig. 7.14: simultaneous result buses wake distinct PDsts.
// z86 starts with two full lanes rather than P6's three full/two partial ports.
// Each producer is granted once; a stalled live lane holds every payload bit.
module writeback_arbitrate
    import z86_pkg::*;
#(
    parameter int LANES              = WB_LANES,
    parameter bit DEDICATED_P6_LANES = 1'b0
) (
    input  logic clk,
    input  logic reset_n,

    input  logic [WB_SOURCES-1:0] requests,
    output logic [WB_SOURCES-1:0] grants,
    input  writeback_t            candidates[WB_SOURCES],

    output logic [LANES-1:0] valid,
    output writeback_t       payload[LANES],
    input  logic [LANES-1:0] ready,
    input  logic [LANES-1:0] live
);
    logic [2:0] priority_q, priority_d;
    logic [LANES-1:0] available, selected;
    logic [2:0] source[LANES];

    assign available = ~valid | ready | ~live;

    if (DEDICATED_P6_LANES && LANES == 3) begin : dedicated_p6
        // Stages 81-82 (US5721855 Fig. 14 / Shen & Lipasti Fig. 7.14):
        // Dedicated P6 result buses:
        //   Lane 0 (Port 0, 64b+FP): WB_MULDIV > WB_INTEGER
        //   Lane 1 (Port 1, 33b):    WB_INTEGER1 (dedicated, zero contention)
        //   Lane 2 (Port 2, 64b+FP): rotating {WB_LOAD, WB_IO, WB_MEMORY}
        always_comb begin : dedicated_arbitration
            logic [1:0] p2_prio;
            grants = '0;
            selected = '0;
            source = '{default: 3'd0};
            p2_prio = priority_q[1:0];
            priority_d = priority_q;
            if (reset_n) begin
                // Lane 0: Port 0 (MULDIV > INTEGER)
                if (available[0]) begin
                    if (requests[WB_MULDIV]) begin
                        grants[WB_MULDIV] = 1'b1;
                        selected[0] = 1'b1;
                        source[0] = 3'(WB_MULDIV);
                    end else if (requests[WB_INTEGER]) begin
                        grants[WB_INTEGER] = 1'b1;
                        selected[0] = 1'b1;
                        source[0] = 3'(WB_INTEGER);
                    end
                end
                // Lane 1: Port 1 (dedicated INTEGER1/JEU, 33-bit payload)
                if (available[1] && requests[WB_INTEGER1]) begin
                    grants[WB_INTEGER1] = 1'b1;
                    selected[1] = 1'b1;
                    source[1] = 3'(WB_INTEGER1);
                end
                // Lane 2: Port 2 (rotating LOAD / IO / MEMORY status)
                if (available[2]) begin
                    case (p2_prio)
                        2'd0: begin
                            if (requests[WB_LOAD]) begin
                                grants[WB_LOAD] = 1'b1; selected[2] = 1'b1; source[2] = 3'(WB_LOAD); priority_d = 3'd1;
                            end else if (requests[WB_IO]) begin
                                grants[WB_IO] = 1'b1; selected[2] = 1'b1; source[2] = 3'(WB_IO); priority_d = 3'd2;
                            end else if (requests[WB_MEMORY]) begin
                                grants[WB_MEMORY] = 1'b1; selected[2] = 1'b1; source[2] = 3'(WB_MEMORY); priority_d = 3'd0;
                            end
                        end
                        2'd1: begin
                            if (requests[WB_IO]) begin
                                grants[WB_IO] = 1'b1; selected[2] = 1'b1; source[2] = 3'(WB_IO); priority_d = 3'd2;
                            end else if (requests[WB_MEMORY]) begin
                                grants[WB_MEMORY] = 1'b1; selected[2] = 1'b1; source[2] = 3'(WB_MEMORY); priority_d = 3'd0;
                            end else if (requests[WB_LOAD]) begin
                                grants[WB_LOAD] = 1'b1; selected[2] = 1'b1; source[2] = 3'(WB_LOAD); priority_d = 3'd1;
                            end
                        end
                        default: begin
                            if (requests[WB_MEMORY]) begin
                                grants[WB_MEMORY] = 1'b1; selected[2] = 1'b1; source[2] = 3'(WB_MEMORY); priority_d = 3'd0;
                            end else if (requests[WB_LOAD]) begin
                                grants[WB_LOAD] = 1'b1; selected[2] = 1'b1; source[2] = 3'(WB_LOAD); priority_d = 3'd1;
                            end else if (requests[WB_IO]) begin
                                grants[WB_IO] = 1'b1; selected[2] = 1'b1; source[2] = 3'(WB_IO); priority_d = 3'd2;
                            end
                        end
                    endcase
                end
            end
        end
        // 82->83: register per-lane narrowed candidate muxes (2:1, 1:1, 3:1).
        always_ff @(posedge clk) begin : register_dedicated_lanes
            if (!reset_n) begin
                valid <= '0;
                payload <= '{default: '0};
                priority_q <= 3'd0;
            end else begin
                priority_q <= priority_d;
                if (available[0]) begin
                    valid[0] <= selected[0];
                    if (selected[0])
                        payload[0] <= (source[0] == 3'(WB_MULDIV)) ? candidates[WB_MULDIV] : candidates[WB_INTEGER];
                end
                if (available[1]) begin
                    valid[1] <= selected[1];
                    if (selected[1]) begin
                        payload[1] <= candidates[WB_INTEGER1];
                        payload[1].data[63:33] <= 31'd0;
                    end
                end
                if (available[2]) begin
                    valid[2] <= selected[2];
                    if (selected[2]) begin
                        case (source[2])
                            3'(WB_LOAD): payload[2] <= candidates[WB_LOAD];
                            3'(WB_IO):   payload[2] <= candidates[WB_IO];
                            default:     payload[2] <= candidates[WB_MEMORY];
                        endcase
                    end
                end
                assert ($countones(grants) == $countones(selected) && (grants & ~requests) == '0)
                    else $fatal(1, "Invalid dedicated completion producer grants");
                if (available[1] && selected[1])
                    assert (candidates[WB_INTEGER1].data[63:33] == 31'd0)
                        else $fatal(1, "Port 1 WB lane 1 produced non-zero upper bits [63:33]");
            end
        end
    end else if (DEDICATED_P6_LANES && LANES == 2) begin : dedicated_p6_2lane
        // Stages 81-82: 2-lane dedicated P6 result buses (KV260 LITE/MINI):
        //   Lane 0 (64b+FP): WB_MULDIV > rotating {WB_INTEGER, WB_INTEGER1}
        //     (keeps WB_MULDIV unconditional priority for ieu.sv muldiv/fp_pipe!)
        //   Lane 1 (64b+FP): rotating {WB_LOAD, WB_IO, WB_MEMORY}
        logic int_prio_q, int_prio_d;
        always_comb begin : dedicated_arbitration_2lane
            logic [1:0] p2_prio;
            grants = '0;
            selected = '0;
            source = '{default: 3'd0};
            int_prio_d = int_prio_q;
            p2_prio = priority_q[1:0];
            priority_d = priority_q;
            if (reset_n) begin
                // Lane 0: MULDIV (unconditional) > alternating INTEGER / INTEGER1
                if (available[0]) begin
                    if (requests[WB_MULDIV]) begin
                        grants[WB_MULDIV] = 1'b1; selected[0] = 1'b1; source[0] = 3'(WB_MULDIV);
                    end else if (!int_prio_q) begin
                        if (requests[WB_INTEGER]) begin
                            grants[WB_INTEGER] = 1'b1; selected[0] = 1'b1; source[0] = 3'(WB_INTEGER); int_prio_d = 1'b1;
                        end else if (requests[WB_INTEGER1]) begin
                            grants[WB_INTEGER1] = 1'b1; selected[0] = 1'b1; source[0] = 3'(WB_INTEGER1); int_prio_d = 1'b0;
                        end
                    end else begin
                        if (requests[WB_INTEGER1]) begin
                            grants[WB_INTEGER1] = 1'b1; selected[0] = 1'b1; source[0] = 3'(WB_INTEGER1); int_prio_d = 1'b0;
                        end else if (requests[WB_INTEGER]) begin
                            grants[WB_INTEGER] = 1'b1; selected[0] = 1'b1; source[0] = 3'(WB_INTEGER); int_prio_d = 1'b1;
                        end
                    end
                end
                // Lane 1: rotating LOAD / IO / MEMORY status (full 64b+FP)
                if (available[1]) begin
                    case (p2_prio)
                        2'd0: begin
                            if (requests[WB_LOAD]) begin
                                grants[WB_LOAD] = 1'b1; selected[1] = 1'b1; source[1] = 3'(WB_LOAD); priority_d = 3'd1;
                            end else if (requests[WB_IO]) begin
                                grants[WB_IO] = 1'b1; selected[1] = 1'b1; source[1] = 3'(WB_IO); priority_d = 3'd2;
                            end else if (requests[WB_MEMORY]) begin
                                grants[WB_MEMORY] = 1'b1; selected[1] = 1'b1; source[1] = 3'(WB_MEMORY); priority_d = 3'd0;
                            end
                        end
                        2'd1: begin
                            if (requests[WB_IO]) begin
                                grants[WB_IO] = 1'b1; selected[1] = 1'b1; source[1] = 3'(WB_IO); priority_d = 3'd2;
                            end else if (requests[WB_MEMORY]) begin
                                grants[WB_MEMORY] = 1'b1; selected[1] = 1'b1; source[1] = 3'(WB_MEMORY); priority_d = 3'd0;
                            end else if (requests[WB_LOAD]) begin
                                grants[WB_LOAD] = 1'b1; selected[1] = 1'b1; source[1] = 3'(WB_LOAD); priority_d = 3'd1;
                            end
                        end
                        default: begin
                            if (requests[WB_MEMORY]) begin
                                grants[WB_MEMORY] = 1'b1; selected[1] = 1'b1; source[1] = 3'(WB_MEMORY); priority_d = 3'd0;
                            end else if (requests[WB_LOAD]) begin
                                grants[WB_LOAD] = 1'b1; selected[1] = 1'b1; source[1] = 3'(WB_LOAD); priority_d = 3'd1;
                            end else if (requests[WB_IO]) begin
                                grants[WB_IO] = 1'b1; selected[1] = 1'b1; source[1] = 3'(WB_IO); priority_d = 3'd2;
                            end
                        end
                    endcase
                end
            end
        end
        // 82->83: register 2-lane dedicated candidate muxes (3:1, 3:1).
        always_ff @(posedge clk) begin : register_dedicated_2lanes
            if (!reset_n) begin
                valid <= '0;
                payload <= '{default: '0};
                priority_q <= 3'd0;
                int_prio_q <= 1'b0;
            end else begin
                priority_q <= priority_d;
                int_prio_q <= int_prio_d;
                if (available[0]) begin
                    valid[0] <= selected[0];
                    if (selected[0]) begin
                        case (source[0])
                            3'(WB_MULDIV):  payload[0] <= candidates[WB_MULDIV];
                            3'(WB_INTEGER): payload[0] <= candidates[WB_INTEGER];
                            default:        payload[0] <= candidates[WB_INTEGER1];
                        endcase
                    end
                end
                if (available[1]) begin
                    valid[1] <= selected[1];
                    if (selected[1]) begin
                        case (source[1])
                            3'(WB_LOAD): payload[1] <= candidates[WB_LOAD];
                            3'(WB_IO):   payload[1] <= candidates[WB_IO];
                            default:     payload[1] <= candidates[WB_MEMORY];
                        endcase
                    end
                end
                assert ($countones(grants) == $countones(selected) && (grants & ~requests) == '0)
                    else $fatal(1, "Invalid 2-lane dedicated completion producer grants");
            end
        end
    end else begin : shared_rr
        logic [2:0] num_avail;
        logic [WB_SOURCES-1:0] req_rot, grant_rot;
        assign num_avail = 3'($countones(available));

        // Stages 81-82: compute producer grants in 3 LUT levels (rotate -> parallel
        // prefix threshold per available count -> inverse rotate) instead of an
        // 18-step nested serial loop, shortening `load_request -> wb_grants -> early_valid`.
        always_comb begin : fast_grants
            logic [WB_SOURCES-1:0] g_c1, g_c2, g_c3;
            int rot_src, inv_off;
            for (int offset = 0; offset < WB_SOURCES; offset++) begin
                rot_src = int'(priority_q) + offset;
                if (rot_src >= WB_SOURCES) rot_src -= WB_SOURCES;
                req_rot[offset] = requests[rot_src];
            end
            for (int offset = 0; offset < WB_SOURCES; offset++) begin
                logic [2:0] older_reqs;
                older_reqs = 3'd0;
                for (int older = 0; older < offset; older++)
                    older_reqs = older_reqs + 3'(req_rot[older]);
                g_c1[offset] = req_rot[offset] && (older_reqs < 3'd1);
                g_c2[offset] = req_rot[offset] && (older_reqs < 3'd2);
                g_c3[offset] = req_rot[offset] && (older_reqs < 3'd3);
                if (!reset_n || num_avail == 3'd0)
                    grant_rot[offset] = 1'b0;
                else if (num_avail == 3'd1)
                    grant_rot[offset] = g_c1[offset];
                else if (num_avail == 3'd2)
                    grant_rot[offset] = g_c2[offset];
                else
                    grant_rot[offset] = g_c3[offset];
            end
            for (int src = 0; src < WB_SOURCES; src++) begin
                inv_off = src >= int'(priority_q) ? (src - int'(priority_q)) : (src + WB_SOURCES - int'(priority_q));
                grants[src] = grant_rot[inv_off];
            end
        end

        // Stages 81-82: map granted rotated producers in order onto available output lanes.
        always_comb begin : arbitration
            int source_index;
            source_index = 0;
            selected = '0;
            source = '{default: 0};
            priority_d = priority_q;
            for (int offset = 0; offset < WB_SOURCES; offset++) begin
                logic assigned;
                assigned = 0;
                source_index = int'(priority_q) + offset;
                if (source_index >= WB_SOURCES) source_index -= WB_SOURCES;
                for (int lane = 0; lane < LANES; lane++) begin
                    if (reset_n && requests[source_index] && available[lane] && !selected[lane] && !assigned) begin
                        selected[lane] = 1;
                        source[lane] = 3'(source_index);
                        assigned = 1;
                        priority_d = source_index == WB_SOURCES - 1 ? 3'd0 : 3'(source_index + 1);
                    end
                end
            end
        end

`ifndef SYNTHESIS
        // Simulation equivalence check between parallel `fast_grants` and serial lane assignment.
        // Evaluated on `@(posedge clk)` so four-state XSim settles transitive combinational assigns first.
        always_ff @(posedge clk) if (reset_n && int'(priority_q) < WB_SOURCES) begin : verify_grants
            logic [WB_SOURCES-1:0] ref_grants;
            logic [LANES-1:0] ref_sel;
            int s_idx;
            ref_grants = '0;
            ref_sel = '0;
            for (int offset = 0; offset < WB_SOURCES; offset++) begin
                logic took;
                took = 0;
                s_idx = int'(priority_q) + offset;
                if (s_idx >= WB_SOURCES) s_idx -= WB_SOURCES;
                for (int lane = 0; lane < LANES; lane++) begin
                    if (reset_n && requests[s_idx] && available[lane] && !ref_sel[lane] && !took) begin
                        ref_grants[s_idx] = 1;
                        ref_sel[lane] = 1;
                        took = 1;
                    end
                end
            end
            assert (grants === ref_grants)
                else $fatal(1, "Fast WB grants diverged from reference arbiter");
        end
`endif

        // 82->83: register granted writeback payloads and round-robin priority pointer.
        always_ff @(posedge clk) begin
            if (!reset_n) begin
                valid <= '0;
                payload <= '{default:'0};
                priority_q <= 0;
            end else begin
                priority_q <= priority_d;
                for (int lane = 0; lane < LANES; lane++) begin
                    if (available[lane]) begin
                        valid[lane] <= selected[lane];
                        if (selected[lane]) payload[lane] <= candidates[source[lane]];
                    end
                end
                assert ($countones(grants) == $countones(selected) && (grants & ~requests) == '0)
                    else $fatal(1, "Invalid completion producer grants");
                assert (int'(priority_q) < WB_SOURCES)
                    else $fatal(1, "Invalid writeback priority");
            end
        end
    end
endmodule
