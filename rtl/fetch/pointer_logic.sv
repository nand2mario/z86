// IFU pointer logic: US5721855 Fig. 4 block 440, stage 11.
// Two cursors: the ID window cursor (next_pc) that ID's grab advances and a
// redirect replaces, and the fetch stream cursor (stream_pc) that advances
// when a lookup is admitted. The window's head block and the one after it are
// the pair the IFBR rotator reads for a 16-byte window; anchoring on the window
// rather than a 16-byte logical grid keeps the pair sufficient even when CS
// base is not a paragraph (C7 §7.3.1).
//
// The ILD mark cursor (mark_pc) stays in the ISB state record: it is
// written together with the marks it describes.
//
// Signal map: "Instruction Pointers to ID" → next_pc; stream pointer →
// stream_pc; head/next block of the window → head_line/next_line (physical)
// and head_linear/next_linear; a restart's blocks → redirect_head/next.
module pointer_logic
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter bit HAS_SPLIT_RESTART = 0,
    parameter bit HAS_CS_BASE_P16 = 0
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        init_valid,
    input  logic [31:0] init_ip,
    input  logic [31:0] cs_base,
    input  logic [31:0] cs_base_p16,
    input  logic        code32,
    input  logic        a20_enable,

    // Cursor updates: redirect, ID's accepted advance, admitted lookup.
    input  logic        redirect_valid,
    input  logic [31:0] redirect_pc,
    input  logic [31:0] restart_pc,        // redirect_pc whenever a restart retains blocks.
    input  logic        jeu_restart_sel,
    input  logic [31:0] jeu_restart_pc,
    input  logic [31:0] bac_restart_pc,
    input  logic        advance_valid,
    input  logic [31:0] advance_pc,
    input  logic        candidate_valid,
    input  logic [31:0] candidate_ip,

    output logic [31:0] next_pc,
    output logic [31:0] stream_pc,
    output logic [31:0] head_line,
    output logic [31:0] head_linear,
    output logic [31:0] next_block_pc,
    output logic [31:0] next_line,
    output logic [31:0] next_linear,
    output logic [31:0] next2_block_pc,
    output logic [31:0] next2_line,
    output logic [31:0] next2_linear,
    output logic [31:0] redirect_head,     // Blocks a same-CS restart would read.
    output logic [31:0] redirect_next,
    output logic [31:0] redirect_linear
);
    logic [31:0] next_pc_q, stream_pc_q;
    assign next_pc = next_pc_q;
    assign stream_pc = stream_pc_q;

    // 11: ID window cursor. Redirects override an accepted sequential advance;
    // the next-IP mux can fetch a target before ID changes this cursor.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) next_pc_q <= init_valid ? init_ip : 32'hfff0;
        else if (redirect_valid) next_pc_q <= redirect_pc;
        else if (advance_valid) next_pc_q <= advance_pc;
    end

    // 11: fetch progress and ID consumption have separate cursors. The stream
    // advances on an admitted lookup; ID's PC changes only on its grab.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            stream_pc_q <= init_valid ? init_ip : 32'hfff0;
        end else if (redirect_valid) begin
            stream_pc_q <= redirect_pc;
        end else if (candidate_valid) begin
            stream_pc_q <= fetch_successor_block_pc(candidate_ip, cs_base, code32);
        end
    end

    // 11: explicit CS/A20/code32 dependencies also retrigger continuous assignments
    // when an IP is held across initialization or a segment/mode update.
    // Compute head_linear and head_linear_p16 in parallel (from registered cs_base_p16)
    // so next_linear never cascades a second 28-bit CARRY8 incrementer after head_linear.
    logic [3:0]  h_lo4;
    logic [4:0]  step1;
    logic [5:0]  step2;
    logic        wraps16_1, wraps16_2;
    logic [27:0] wrap_hi, wrap_hi_p1;
    logic [31:0] eff_cs_base_p16, head_linear_p16;
    assign eff_cs_base_p16 = HAS_CS_BASE_P16 ? cs_base_p16 : (cs_base + 32'd16);
    assign h_lo4           = cs_base[3:0] + next_pc_q[3:0];
    assign step1           = 5'd16 - {1'b0, h_lo4};
    assign step2           = 6'd32 - {2'b0, h_lo4};
    assign head_linear     = cs_base + fetch_offset_mask(next_pc_q, code32);
    assign head_linear_p16 = eff_cs_base_p16 + fetch_offset_mask(next_pc_q, code32);
    assign head_line       = a20(head_linear, a20_enable) & 32'hffff_fff0;
    assign next_block_pc   = fetch_offset_mask(next_pc_q + {27'd0, step1}, code32);
    assign wraps16_1       = !code32 && (next_pc_q[15:4] == 12'hfff) && (next_pc_q[3:0] >= head_linear[3:0]);
    assign wrap_hi         = (cs_base[3:0] == 4'd0) ? cs_base[31:4] : eff_cs_base_p16[31:4];
    assign next_linear     = {wraps16_1 ? wrap_hi : head_linear_p16[31:4], 4'b0000};
    assign next_line       = a20(next_linear, a20_enable) & 32'hffff_fff0;
    assign next2_block_pc  = (FETCH_HALVES >= 3) ? fetch_offset_mask(next_pc_q + {26'd0, step2}, code32) : 32'd0;
    assign wraps16_2       = !code32 && (next_block_pc[15:4] == 12'hfff) && (next_block_pc[3:0] >= next_linear[3:0]);
    assign wrap_hi_p1      = wrap_hi + 28'd1;
    assign next2_linear    = (FETCH_HALVES >= 3) ?
                             {wraps16_1 ? wrap_hi_p1 :
                              wraps16_2 ? wrap_hi : (head_linear_p16[31:4] + 28'd1), 4'b0000} : 32'd0;
    assign next2_line      = (FETCH_HALVES >= 3) ? (a20(next2_linear, a20_enable) & 32'hffff_fff0) : 32'd0;
`ifndef SYNTHESIS
    // Simulation check: single-increment next_linear/next2_linear match full cs_base + next*_block_pc.
    always_comb begin
        if (reset_n && !init_valid) begin
            assert (next_linear == (cs_base + next_block_pc))
                else $fatal(1, "pointer_logic fast next_linear=%h diverged from cs_base+next_block_pc=%h",
                            next_linear, cs_base + next_block_pc);
            if (FETCH_HALVES >= 3) begin
                assert (next2_block_pc == fetch_successor_block_pc(next_block_pc, cs_base, code32))
                    else $fatal(1, "pointer_logic parallel next2_block_pc diverged from fetch_successor_block_pc");
                assert (next2_linear == (cs_base + next2_block_pc))
                    else $fatal(1, "pointer_logic fast next2_linear=%h diverged from cs_base+next2_block_pc=%h",
                                next2_linear, cs_base + next2_block_pc);
            end
        end
    end
`endif
    // 11: a restart's blocks matter only when it retains blocks (JEU recovery
    // or a BAC redirect). Precompute JEU and BAC block addresses in parallel
    // with `jeu_restart_sel` (`recovery_accept`) so no 32-bit adder follows it.
    logic [31:0] jeu_head, jeu_next, jeu_lin, bac_head, bac_next, bac_lin;
    assign jeu_lin  = HAS_SPLIT_RESTART ? (cs_base + fetch_offset_mask(jeu_restart_pc, code32)) : 32'd0;
    assign jeu_head = HAS_SPLIT_RESTART ? (a20(jeu_lin, a20_enable) & 32'hffff_fff0) : 32'd0;
    assign jeu_next = HAS_SPLIT_RESTART ? fetch_line_of(jeu_restart_pc + 32'd16, cs_base, a20_enable, code32) : 32'd0;
    assign bac_lin  = HAS_SPLIT_RESTART ? (cs_base + fetch_offset_mask(bac_restart_pc, code32)) : 32'd0;
    assign bac_head = HAS_SPLIT_RESTART ? (a20(bac_lin, a20_enable) & 32'hffff_fff0) : 32'd0;
    assign bac_next = HAS_SPLIT_RESTART ? fetch_line_of(bac_restart_pc + 32'd16, cs_base, a20_enable, code32) : 32'd0;
    assign redirect_linear = HAS_SPLIT_RESTART ?
        (jeu_restart_sel ? jeu_lin : bac_lin) :
        (cs_base + fetch_offset_mask(restart_pc, code32));
    assign redirect_head = HAS_SPLIT_RESTART ?
        (jeu_restart_sel ? jeu_head : bac_head) :
        (a20(redirect_linear, a20_enable) & 32'hffff_fff0);
    assign redirect_next = HAS_SPLIT_RESTART ?
        (jeu_restart_sel ? jeu_next : bac_next) :
        fetch_line_of(restart_pc + 32'd16, cs_base, a20_enable, code32);
    logic unused_split_restart;
    assign unused_split_restart = ^{jeu_restart_sel, jeu_restart_pc, bac_restart_pc, restart_pc};
endmodule
