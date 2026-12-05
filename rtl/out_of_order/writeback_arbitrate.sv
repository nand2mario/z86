// Stages 81–82: shared producer arbitration and held completion lanes.
// Chapter 7 §7.4.1.3 / Fig. 7.14: simultaneous result buses wake distinct PDsts.
// z86 starts with two full lanes rather than P6's three full/two partial ports.
// Each producer is granted once; a stalled live lane holds every payload bit.
module writeback_arbitrate
    import z86_pkg::*;
#(
    parameter int LANES = WB_LANES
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

    if (LANES == 3) begin : dedicated_p6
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
    end else begin : dedicated_p6_2lane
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
    end
endmodule
