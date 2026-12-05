// Floating-Point Register Alias Table (fRAT) and Retirement fRAT (RfRAT):
// Shen & Lipasti §7.3.4.2, Fig. 7.12; US5852726 (stack-addressed x87 register
// renaming and zero-data FXCH pointer swap); E174/E176/E221/E267 stack controls.
//
// Owns:
//   - Stage 21 speculative TOP (`f_top_q`), 8-entry physical stack rename map
//     (`f_rat_q[0..7]`), 8-bit speculative occupancy (`f_occ_q`), and 4-bit
//     renamed FP condition-code tracker (`fcc_rat_q`).
//   - Stage 93 nonspeculative RfRAT (`rfrat_q[0..7]`), `ret_top_q`, `ret_occ_q`,
//     and macro-boundary architectural snapshots (`arch_*_q`) for fault discard.
//
// Logical stack selectors `REG_ST0..REG_ST7` (40..47) map through
// `p = (TOP + i) & 7` to physical stack slots `0..7`, which `fRAT` maps to
// either a live ROB tag or committed RRF slot `REG_FST0 + rrf_slot` (32..39).
// `FXCH` swaps `fRAT[p0] <-> fRAT[pi]` at Stage 21 and `RfRAT[p0] <-> RfRAT[pi]`
// at Stage 93 with zero 86-bit data movement; `rat_clear` restores `fRAT` from
// `RfRAT` so retired exchanges survive branch-misprediction flushes.
module fp_rat
    import z86_pkg::*;
    import z86_uop_pkg::*;
#(
    parameter int LANES        = RENAME_LANES,
    parameter int RETIRE_LANES = z86_pkg::RETIRE_LANES,
    parameter bit USE_PREDEC   = 1'b0
) (
    input  logic clk,
    input  logic reset_n,
    input  logic init_valid,
    input  logic clear,

    // Stage 21 rename inputs (3-wide).
    input  logic [LANES-1:0]        lane_valid,
    input  logic [LANES-1:0]        accept,
    input  logic [LANES-1:0]        ready_mask,
    input  uop_t                    emitting_uop[LANES],
    input  fp_rat_dec_t             predec_fp[LANES],
    input  uop_tag_t                destination_tag[LANES],
    input  logic [15:0]             fp_fcw = 16'h037f,
    input  logic [LANES-1:0]        x87_wait_mf = '0,

    // Stage 21 renamed FP source PSrcs, destination slot, retirement control & stalls.
    output psrc_t                   fp_a_psrc[LANES],
    output psrc_t                   fp_b_psrc[LANES],
    output logic [LANES-1:0]        fp_a_is_stack,
    output logic [LANES-1:0]        fp_b_is_stack,
    output logic [LANES-1:0]        fp_dest_valid,
    output logic [2:0]              fp_dest_phys[LANES],
    output fp_retire_t              fp_retire_out[LANES],
    output logic [2:0]              fp_spec_top[LANES],
    output logic [LANES-1:0]        fp_st0_empty,
    output logic [LANES-1:0]        fp_stack_fault,
    output logic [LANES-1:0]        fp_stall,

    // Stage 93 retirement inputs (3-wide, ordered oldest-first).
    input  logic [RETIRE_LANES-1:0] retire_valid,
    input  logic [RETIRE_LANES-1:0] retire_suppressed = '0,
    input  uop_tag_t                retire_tag[RETIRE_LANES],
    input  fp_retire_t              retire_fp[RETIRE_LANES],
    input  logic [RETIRE_LANES-1:0] retire_fp_dest_valid,
    input  logic [2:0]              retire_fp_dest_phys[RETIRE_LANES],
    input  logic [3:0]              retire_fcc_mask[RETIRE_LANES],
    input  logic [2:0]              retire_fsw_top[RETIRE_LANES],
    input  logic                    retire_creg_1a3_valid,
    input  logic [15:0]             retire_creg_1a3_data,
    input  logic                    publish,
    input  logic                    discard,

    // Stage 93 retirement RRF physical target slots and committed architectural views.
    output logic [2:0]              retire_rrf_fp_slot[RETIRE_LANES],
    output logic [2:0]              rfrat_out[8],
    output logic [2:0]              arch_top_out,
    output logic [7:0]              arch_occ_out,
    output logic [7:0]              ret_occ_out
);
    // Decouple 3-bit stack-to-physical RRF pointer map (`f_ptr_q[8]`, 24b total,
    // swapped in-place by FXCH per US5852726) from physical-slot ROB producer map
    // (`phys_rob_q[8]`, indexed by permanent physical RRF slot so FXCH never moves
    // 16-bit ROB tags and retirement release needs zero 8-way associative CAMs).
    typedef struct packed {
        logic     in_rob;
        uop_tag_t tag;
    } phys_rob_t;

    typedef struct packed {
        logic     in_rob;
        logic     from_cmp;
        uop_tag_t tag;
    } fcc_map_t;

    // Speculative Stage-21 state.
    logic [2:0]  f_ptr_q[8], f_ptr_d[8], lane_next_ptr[LANES][8];
    phys_rob_t   phys_rob_q[8], phys_rob_rel[8], phys_rob_d[8];
    logic [2:0]  lane_dst_r[LANES];
    logic [2:0]  f_top_q, f_top_d, lane_next_top[LANES];
    logic [7:0]  f_occ_q, f_occ_d, lane_next_occ[LANES];
    fcc_map_t    fcc_rat_q, fcc_rat_rel, fcc_rat_d, lane_next_fcc[LANES];

    // Retirement Stage-93 working state (private within macro) + architectural snapshots.
    logic [2:0]  rfrat_q[8], rfrat_d[8], arch_rfrat_q[8];
    logic [2:0]  ret_top_q, ret_top_d, arch_top_q;
    logic [7:0]  ret_occ_q, ret_occ_d, arch_occ_q;

    assign rfrat_out    = rfrat_q;
    assign arch_top_out = arch_top_q;
    assign arch_occ_out = arch_occ_q;
    assign ret_occ_out  = ret_occ_q;

    // 93/21H: release retired ROB producers in `phys_rob_q[0..7]` and `fcc_rat_q`
    // directly by 6-bit tag match (precomputed from FFs) so Stage-21 `fp_a/b_psrc`
    // and `fp_stall` never serialize behind the 3-lane `rfrat_d` FXCH swap chain.
    logic [RETIRE_LANES-1:0] ret_rel_fcc;
    (* keep = "true" *) logic fcc_in_rob_rel;
    always_comb begin : parallel_phys_rob_release
        phys_rob_rel = phys_rob_q;
        for (int s = 0; s < 8; s++) begin
            logic rel_s;
            rel_s = 1'b0;
            for (int r = 0; r < RETIRE_LANES; r++) begin
                if (retire_valid[r] && retire_fp_dest_valid[r] &&
                    phys_rob_q[s].tag[5:0] == retire_tag[r][5:0])
                    rel_s = 1'b1;
            end
            if (rel_s) phys_rob_rel[s].in_rob = 1'b0;
        end
        for (int r = 0; r < RETIRE_LANES; r++) begin
            ret_rel_fcc[r] = (retire_fcc_mask[r] != 4'd0) &&
                             (fcc_rat_q.tag[5:0] == retire_tag[r][5:0]);
        end
        fcc_in_rob_rel = fcc_rat_q.in_rob && !(|(ret_rel_fcc & retire_valid));
        fcc_rat_rel = fcc_rat_q;
        fcc_rat_rel.in_rob = fcc_in_rob_rel;
    end

    // 93: apply ordered Stage-93 retirement updates to RfRAT/TOP/occupancy and FCC
    // release. Decouple f_ptr_q/f_top_q/f_occ_q from Stage-93 retire_valid during 21H
    // rename_lookup; serialized TOP/1A3 retirement overrides apply at 21L FF capture.
    logic       ret_top_override, ret_occ_override, ret_ptr_reset_all;
    logic [2:0] ret_top_override_val;
`ifndef SYNTHESIS
    phys_rob_t  sim_phys_rob_rel[8];
`endif
    always_comb begin : retirement_release
        logic [2:0] p_dst, rrf_s, tmp_slot;
        p_dst = 3'd0;
        rrf_s = 3'd0;
        tmp_slot = 3'd0;
        rfrat_d      = rfrat_q;
        ret_top_d    = ret_top_q;
        ret_occ_d    = ret_occ_q;
`ifndef SYNTHESIS
        sim_phys_rob_rel = phys_rob_q;
`endif
        ret_top_override     = 1'b0;
        ret_top_override_val = 3'd0;
        ret_occ_override     = 1'b0;
        ret_ptr_reset_all    = 1'b0;
        for (int r = 0; r < RETIRE_LANES; r++)
            retire_rrf_fp_slot[r] = 3'd0;

        for (int r = 0; r < RETIRE_LANES; r++) begin
            if (retire_valid[r]) begin
                p_dst = retire_fp_dest_phys[r];
                rrf_s = rfrat_d[p_dst];
                retire_rrf_fp_slot[r] = rrf_s;

`ifndef SYNTHESIS
                // Reference physical-slot tag release for simulation equivalence check.
                if (retire_fp_dest_valid[r] && sim_phys_rob_rel[rrf_s].in_rob &&
                    sim_phys_rob_rel[rrf_s].tag[5:0] == retire_tag[r][5:0])
                    sim_phys_rob_rel[rrf_s].in_rob = 1'b0;
`endif

                // Apply retiring stack/exchange action to RfRAT, ret_top_d, ret_occ_d
                // unless suppressed by an unmasked pre-operation FP exception.
                if (!retire_suppressed[r]) begin
                    case (retire_fp[r].op)
                        FP_RET_PUSH: begin
                            ret_occ_d[retire_fp[r].slot_b] = 1'b1;
                            ret_top_d = ret_top_d - 3'd1;
                        end
                        FP_RET_MARK_DST: begin
                            ret_occ_d[retire_fp[r].slot_b] = 1'b1;
                        end
                        FP_RET_POP_MARK: begin
                            ret_occ_d[retire_fp[r].slot_b] = 1'b1;
                            ret_top_d = ret_top_d + 3'd1;
                        end
                        FP_RET_FSTP: begin
                            // E176/E221: mark destination occupied, then free old ST0 so self-dest ends empty.
                            ret_occ_d[retire_fp[r].slot_b] = 1'b1;
                            ret_occ_d[retire_fp[r].slot_a] = 1'b0;
                            ret_top_d = ret_top_d + 3'd1;
                        end
                        FP_RET_FREE_POP: begin
                            ret_occ_d[retire_fp[r].slot_a] = 1'b0;
                            ret_top_d = ret_top_d + 3'd1;
                        end
                        FP_RET_FREE_SLOT: begin
                            ret_occ_d[retire_fp[r].slot_a] = 1'b0;
                        end
                        FP_RET_INC_TOP: begin
                            ret_top_d = ret_top_d + 3'd1;
                        end
                        FP_RET_DEC_TOP: begin
                            ret_top_d = ret_top_d - 3'd1;
                        end
                        FP_RET_FXCH: begin
                            tmp_slot = rfrat_d[retire_fp[r].slot_a];
                            rfrat_d[retire_fp[r].slot_a] = rfrat_d[retire_fp[r].slot_b];
                            rfrat_d[retire_fp[r].slot_b] = tmp_slot;
                            ret_occ_d[retire_fp[r].slot_a] = 1'b1;
                            ret_occ_d[retire_fp[r].slot_b] = 1'b1;
                        end
                        FP_RET_SYNC_0F4: begin
                            ret_occ_d[retire_fp[r].slot_a] = 1'b1;
                        end
                        FP_RET_TOP_RESET: begin
                            ret_top_d            = 3'd0;
                            ret_top_override     = 1'b1;
                            ret_top_override_val = 3'd0;
                        end
                        FP_RET_FSW_WRITE: begin
                            ret_top_d            = retire_fsw_top[r];
                            ret_top_override     = 1'b1;
                            ret_top_override_val = retire_fsw_top[r];
                        end
                        default: ;
                    endcase
                end
            end
        end

        // CREG_FP_VALID_PHYS (1A3h) write (FNINIT 24B2 / FLDENV / FRSTOR):
        // update physical occupancy mask; FFFFh (all empty) also resets RfRAT to identity.
        if (retire_creg_1a3_valid) begin
            for (int p = 0; p < 8; p++)
                ret_occ_d[p] = (retire_creg_1a3_data[2*p +: 2] != 2'b11);
            ret_occ_override = 1'b1;
            if (retire_creg_1a3_data == 16'hffff) begin
                for (int p = 0; p < 8; p++)
                    rfrat_d[p] = 3'(p);
                ret_ptr_reset_all = 1'b1;
            end
        end
    end

    // 21H: per-lane FP control predecode (registered in `id_output_queue.row_rat_q`
    // when USE_PREDEC=1, so Stage-21H fRAT bypasses SIMM LUTRAM + 150-line decode).
    fp_rat_dec_t lane_dec[LANES];
    for (genvar gl = 0; gl < LANES; gl++) begin : gen_lane_fp_dec
        assign lane_dec[gl] = USE_PREDEC ? predec_fp[gl] : decode_fp_rat_uop(emitting_uop[gl]);
    end

    // 21H: precompute `fp_stall` for both initial `fcc_rat_rel.in_rob` states (0 and 1)
    // purely from FFs so late Stage-93 `retire_valid` hits a single 1-LUT6 mux.
    function automatic logic [LANES-1:0] eval_fp_stall_for_fcc(
        input logic                  init_in_rob,
        input logic                  init_from_cmp,
        input logic [LANES-1:0]      lv,
        input logic [LANES-1:0]      wait_mf,
        input logic [5:0]            fcw_masks,
        input fp_rat_dec_t           dec[LANES]
    );
        logic [LANES-1:0] st_out;
        logic c_in_rob, c_from_cmp;
        c_in_rob   = init_in_rob;
        c_from_cmp = init_from_cmp;
        for (int l = 0; l < LANES; l++) begin
            logic f_st;
            f_st = (wait_mf[l] && c_in_rob) ||
                   (dec[l].is_check_wait && (fcw_masks != 6'h3f) && c_in_rob) ||
                   (dec[l].is_merge && c_in_rob && !c_from_cmp);
            st_out[l] = f_st;
            if (lv[l] && dec[l].fcc_wr_mask != 4'd0) begin
                c_in_rob   = 1'b1;
                c_from_cmp = dec[l].is_cmp_x87 && (dec[l].fcc_wr_mask == 4'b1111);
            end
        end
        return st_out;
    endfunction

    (* keep = "true" *) logic [LANES-1:0] fp_stall_fcc0, fp_stall_fcc1;
`ifndef SYNTHESIS
    logic [LANES-1:0] ref_fp_stall;
`endif
    assign fp_stall_fcc0 = eval_fp_stall_for_fcc(1'b0, fcc_rat_q.from_cmp, lane_valid, x87_wait_mf, fp_fcw[5:0], lane_dec);
    assign fp_stall_fcc1 = eval_fp_stall_for_fcc(1'b1, fcc_rat_q.from_cmp, lane_valid, x87_wait_mf, fp_fcw[5:0], lane_dec);
    assign fp_stall      = fcc_in_rob_rel ? fp_stall_fcc1 : fp_stall_fcc0;

    // 21H: precompute intra-group older-lane FCC writes purely from FFs so
    // `fp_a_psrc[l]` / `fp_st0_empty[l]` and `lane_next_fcc[l]` depend on late
    // `fcc_in_rob_rel` by at most 1 LUT instead of chaining through lanes 0->1->2.
    logic [LANES-1:0] older_fcc_wr, older_fcc_from_cmp;
    uop_tag_t         older_fcc_tag[LANES];
    always_comb begin : parallel_fcc_prefix
        logic     seen;
        logic     from_cmp;
        uop_tag_t tag;
        seen     = 1'b0;
        from_cmp = 1'b0;
        tag      = '0;
        for (int l = 0; l < LANES; l++) begin
            older_fcc_wr[l]       = seen;
            older_fcc_from_cmp[l] = from_cmp;
            older_fcc_tag[l]      = tag;
            if (lane_valid[l] && lane_dec[l].fcc_wr_mask != 4'd0) begin
                seen     = 1'b1;
                from_cmp = lane_dec[l].is_cmp_x87 && (lane_dec[l].fcc_wr_mask == 4'b1111);
                tag      = destination_tag[l];
            end
        end
    end

    // 21H: 3-wide speculative stack-relative lookup, intra-cycle physical forwarding,
    // 3-bit FXCH pointer swap, TOP/occupancy tracking, and stall generation (consuming
    // parallel `lane_dec[l]` so opcode decoding stays off the lane 0->1->2 chain).
    always_comb begin : rename_lookup
        logic [2:0]  cur_ptr[8];
        logic [2:0]  cur_top;
        logic [7:0]  cur_occ;

        cur_ptr = f_ptr_q;
        cur_top = f_top_q;
        cur_occ = f_occ_q;

        for (int l = 0; l < LANES; l++) begin
            uop_t u;
            fp_rat_dec_t d;
            logic [2:0] p_a, p_b, p_dst, r_a, r_b, r_dst, tmp_p, sa, sb;
            logic a_in_rob, b_in_rob, stk_fault, src_empty, apply_pipe;
            logic fcc_cur_in_rob, fcc_cur_from_cmp;
            uop_tag_t fcc_cur_tag;
`ifndef SYNTHESIS
            logic fcc_st;
`endif
            uop_tag_t a_tag, b_tag;
            fp_retire_t fp_ret;
            logic [2:0] next_ptr[8];
            logic [2:0] next_top;
            logic [7:0] next_occ;
            fcc_map_t   next_fcc;
            tmp_p     = 3'd0;

            u     = emitting_uop[l];
            d     = lane_dec[l];
            fcc_cur_in_rob   = older_fcc_wr[l] || fcc_in_rob_rel;
            fcc_cur_from_cmp = older_fcc_wr[l] ? older_fcc_from_cmp[l] : fcc_rat_q.from_cmp;
            fcc_cur_tag      = older_fcc_wr[l] ? older_fcc_tag[l]      : fcc_rat_q.tag;
            p_a   = cur_top + u.a.selector[2:0];
            p_b   = cur_top + u.b.selector[2:0];
            p_dst = cur_top + u.dest[2:0];
            r_a   = cur_ptr[p_a];
            r_b   = cur_ptr[p_b];
            r_dst = cur_ptr[p_dst];
            lane_dst_r[l]    = r_dst;
            fp_dest_valid[l] = d.d_stk;
            fp_dest_phys[l]  = p_dst;

            fp_a_is_stack[l] = d.a_stk;
            fp_b_is_stack[l] = d.b_stk;
            fp_spec_top[l]   = cur_top;
            src_empty        = (d.env_reg || d.env_mem) &&
                               ((d.a_stk && !cur_occ[p_a]) || (d.b_stk && !cur_occ[p_b]));
            fp_st0_empty[l]  = d.pipe_arith_src ? src_empty : !cur_occ[cur_top];

            a_in_rob = phys_rob_rel[r_a].in_rob;
            a_tag    = phys_rob_rel[r_a].tag;
            b_in_rob = phys_rob_rel[r_b].in_rob;
            b_tag    = phys_rob_rel[r_b].tag;
            for (int older = 0; older < l; older++) begin
                if (lane_valid[older] && fp_dest_valid[older]) begin
                    if (lane_dst_r[older] == r_a) begin
                        a_in_rob = 1'b1;
                        a_tag    = destination_tag[older];
                    end
                    if (lane_dst_r[older] == r_b) begin
                        b_in_rob = 1'b1;
                        b_tag    = destination_tag[older];
                    end
                end
            end

            fp_a_psrc[l] = d.a_stk ?
                (a_in_rob ?
                    '{rrf: 1'b0, address: a_tag} :
                    '{rrf: 1'b1, address: {10'd0, REG_FST0 + {3'd0, r_a}}}) :
                '0;
            fp_b_psrc[l] = d.b_stk ?
                (b_in_rob ?
                    '{rrf: 1'b0, address: b_tag} :
                    '{rrf: 1'b1, address: {10'd0, REG_FST0 + {3'd0, r_b}}}) :
                '0;

            sa = (d.slot_a_is_a && d.a_stk) ? p_a :
                 (d.slot_a_is_b && d.b_stk) ? p_b : cur_top;
            sb = d.slot_b_is_b ? (d.b_stk ? p_b : cur_top) : p_dst;

            fp_ret           = '0;
            fp_ret.op        = d.op;
            fp_ret.fcc_write = d.fcc_write;
            fp_ret.env_reg   = d.env_reg;
            fp_ret.env_mem   = d.env_mem;

            stk_fault  = (d.chk_dst_occ && cur_occ[p_dst]) ||
                         (d.chk_src_b && d.b_stk && !cur_occ[p_b]) ||
                         (d.chk_st0_empty && !cur_occ[cur_top]) ||
                         (d.chk_fxch && (!cur_occ[sa] || !cur_occ[sb]));
`ifndef SYNTHESIS
            fcc_st     = (x87_wait_mf[l] && fcc_cur_in_rob) ||
                         (d.is_check_wait && fp_fcw[5:0] != 6'h3f && fcc_cur_in_rob);
`endif
            apply_pipe = !(d.pipe_pop_guard && src_empty && !fp_fcw[0]);

            next_ptr = cur_ptr;
            next_top = cur_top;
            next_occ = cur_occ;
            next_fcc = '{in_rob: fcc_cur_in_rob, from_cmp: fcc_cur_from_cmp, tag: fcc_cur_tag};

            if (d.is_merge) begin
                // FMERGE(FCC, FSW): bypass full 4-bit FCOMPARE.X87 directly via ROB tag.
                if (fcc_cur_in_rob && fcc_cur_from_cmp) begin
                    fp_a_is_stack[l] = 1'b1;
                    fp_a_psrc[l]     = '{rrf: 1'b0, address: fcc_cur_tag};
                    fp_st0_empty[l]  = 1'b1;
                end else begin
                    fp_st0_empty[l]  = 1'b0;
`ifndef SYNTHESIS
                    if (fcc_cur_in_rob) fcc_st = 1'b1;
`endif
                end
            end

            case (d.op)
                FP_RET_PUSH: begin
                    fp_ret.slot_b   = p_dst;
                    next_occ[p_dst] = 1'b1;
                    next_top        = cur_top - 3'd1;
                end
                FP_RET_MARK_DST: begin
                    fp_ret.slot_b = p_dst;
                    if (apply_pipe) next_occ[p_dst] = 1'b1;
                end
                FP_RET_POP_MARK: begin
                    fp_ret.slot_b   = p_dst;
                    next_occ[p_dst] = 1'b1;
                    next_top        = cur_top + 3'd1;
                end
                FP_RET_FSTP: begin
                    fp_ret.slot_a = sa;
                    fp_ret.slot_b = p_dst;
                    if (apply_pipe) begin
                        next_occ[p_dst] = 1'b1;
                        next_occ[sa]    = 1'b0;
                        next_top        = cur_top + 3'd1;
                    end
                end
                FP_RET_FREE_POP: begin
                    fp_ret.slot_a = sa;
                    if (apply_pipe) begin
                        next_occ[sa] = 1'b0;
                        next_top     = cur_top + 3'd1;
                    end
                end
                FP_RET_FREE_SLOT: begin
                    fp_ret.slot_a = sa;
                    next_occ[sa]  = 1'b0;
                end
                FP_RET_INC_TOP: begin
                    next_top = cur_top + 3'd1;
                end
                FP_RET_DEC_TOP: begin
                    if (d.d_stk && u.kind == U_FP_PIPE) begin
                        fp_ret.slot_b   = p_dst;
                        next_occ[p_dst] = 1'b1;
                    end
                    next_top = cur_top - 3'd1;
                end
                FP_RET_FXCH: begin
                    fp_ret.slot_a = sa;
                    fp_ret.slot_b = sb;
                    tmp_p         = next_ptr[sa];
                    next_ptr[sa]  = next_ptr[sb];
                    next_ptr[sb]  = tmp_p;
                    next_occ[sa]  = 1'b1;
                    next_occ[sb]  = 1'b1;
                end
                FP_RET_SYNC_0F4: begin
                    fp_ret.slot_a     = cur_top;
                    next_occ[cur_top] = 1'b1;
                end
                FP_RET_TOP_RESET: begin
                    next_top = 3'd0;
                end
                default: ;
            endcase

            // Update speculative FCC tracker before advancing to younger lane.
            if (d.fcc_wr_mask != 4'd0) begin
                next_fcc.in_rob   = 1'b1;
                next_fcc.from_cmp = d.is_cmp_x87 && (d.fcc_wr_mask == 4'b1111);
                next_fcc.tag      = destination_tag[l];
            end

            fp_retire_out[l]  = fp_ret;
            fp_stack_fault[l] = stk_fault;
`ifndef SYNTHESIS
            ref_fp_stall[l]   = fcc_st;
`endif

            lane_next_ptr[l] = next_ptr;
            lane_next_top[l] = next_top;
            lane_next_occ[l] = next_occ;
            lane_next_fcc[l] = next_fcc;

            if (lane_valid[l]) begin
                cur_ptr = next_ptr;
                cur_top = next_top;
                cur_occ = next_occ;
            end
        end
    end

    // 21L: select youngest accepted lane's 3-bit pointer/TOP/occ state, apply
    // accepted physical-slot ROB producer writes, then apply serialized retirement
    // TOP/1A3 overrides directly at the register boundary (never through 21H lookup).
    always_comb begin : accept_select
        f_ptr_d    = f_ptr_q;
        phys_rob_d = phys_rob_rel;
        f_top_d    = f_top_q;
        f_occ_d    = f_occ_q;
        fcc_rat_d  = fcc_rat_rel;
        for (int l = 0; l < LANES; l++) begin
            if (accept[l] && ready_mask[l]) begin
                f_ptr_d   = lane_next_ptr[l];
                f_top_d   = lane_next_top[l];
                f_occ_d   = lane_next_occ[l];
                fcc_rat_d = lane_next_fcc[l];
                if (fp_dest_valid[l])
                    phys_rob_d[lane_dst_r[l]] = '{in_rob: 1'b1, tag: destination_tag[l]};
            end
        end
        if (ret_top_override) f_top_d = ret_top_override_val;
        if (ret_occ_override) f_occ_d = ret_occ_d;
        if (ret_ptr_reset_all) begin
            for (int p = 0; p < 8; p++)
                if (!phys_rob_rel[f_ptr_q[p]].in_rob)
                    f_ptr_d[p] = 3'(p);
        end
    end
`ifndef SYNTHESIS
    // Simulation-only contract checks: serialized TOP/1A3 retirement overrides never coincide
    // with FP rename, and parallel tag-match `phys_rob_rel` matches sequential RfRAT release.
    always_ff @(posedge clk) if (reset_n && !init_valid && !clear && !discard) begin
        assert (fp_stall == ref_fp_stall)
            else $fatal(1, "fp_rat precomputed fp_stall (%b) diverged from ref (%b)", fp_stall, ref_fp_stall);
        if (USE_PREDEC) begin
            for (int l = 0; l < LANES; l++) begin
                if (lane_valid[l])
                    assert (predec_fp[l] == decode_fp_rat_uop(emitting_uop[l]))
                        else $fatal(1, "fp_rat predec_fp[%0d] mismatch: got=%b exp=%b",
                            l, predec_fp[l], decode_fp_rat_uop(emitting_uop[l]));
            end
        end
        for (int s = 0; s < 8; s++) begin
            assert (phys_rob_rel[s] == sim_phys_rob_rel[s])
                else $fatal(1, "fp_rat parallel phys_rob_rel[%0d] diverged from RfRAT release", s);
        end
        if (ret_top_override || ret_occ_override || ret_ptr_reset_all) begin
            for (int l = 0; l < LANES; l++) begin
                if (accept[l] && ready_mask[l]) begin
                    assert (!fp_a_is_stack[l] && !fp_b_is_stack[l] && !fp_dest_valid[l] &&
                            emitting_uop[l].kind != U_FP && emitting_uop[l].kind != U_FP_PIPE)
                        else $fatal(1, "fp_rat serialized TOP/1A3 retirement overlapped active FP rename");
                end
            end
        end
    end
`endif

    // 21L / 93: commit RfRAT, architectural snapshots, and speculative f_ptr/phys_rob/TOP/occ;
    // reset/init/discard/rat_clear recover speculative mappings from RfRAT.
`ifdef Z86_SIM_ARCH_LOAD
    // Simulation-only x87 TOP/occupancy load for z86_pc portable snapshots.
    int unsigned sim_frat_req = 0, sim_frat_ack = 0;
    wire         sim_frat_pending = sim_frat_req != sim_frat_ack;
    logic [2:0]  sim_top = 3'd0;
    logic [7:0]  sim_occ = 8'd0;
    export "DPI-C" task z86_sim_fp_rat_load;
    task z86_sim_fp_rat_load(input int unsigned v_top, v_occ);
        sim_top = v_top[2:0];
        sim_occ = v_occ[7:0];
        sim_frat_req++;
    endtask
`endif
    always_ff @(posedge clk) begin : state_update
        if (!reset_n || init_valid) begin
            for (int p = 0; p < 8; p++) begin
                rfrat_q[p]      <= 3'(p);
                arch_rfrat_q[p] <= 3'(p);
                f_ptr_q[p]      <= 3'(p);
                phys_rob_q[p]   <= '{in_rob: 1'b0, tag: 16'd0};
            end
            ret_top_q  <= 3'd0;
            arch_top_q <= 3'd0;
            f_top_q    <= 3'd0;
            ret_occ_q  <= 8'd0;
            arch_occ_q <= 8'd0;
            f_occ_q    <= 8'd0;
            fcc_rat_q  <= '0;
`ifdef Z86_SIM_ARCH_LOAD
            if (reset_n && init_valid && sim_frat_pending) begin
                ret_top_q    <= sim_top;
                arch_top_q   <= sim_top;
                f_top_q      <= sim_top;
                ret_occ_q    <= sim_occ;
                arch_occ_q   <= sim_occ;
                f_occ_q      <= sim_occ;
                sim_frat_ack <= sim_frat_req;
            end
`endif
        end else if (discard) begin
            rfrat_q   <= arch_rfrat_q;
            ret_top_q <= arch_top_q;
            ret_occ_q <= arch_occ_q;
            f_ptr_q   <= arch_rfrat_q;
            for (int p = 0; p < 8; p++)
                phys_rob_q[p].in_rob <= 1'b0;
            f_top_q   <= arch_top_q;
            f_occ_q   <= arch_occ_q;
            fcc_rat_q <= '0;
        end else begin
            rfrat_q   <= rfrat_d;
            ret_top_q <= ret_top_d;
            ret_occ_q <= ret_occ_d;
            if (publish) begin
                arch_rfrat_q <= rfrat_d;
                arch_top_q   <= ret_top_d;
                arch_occ_q   <= ret_occ_d;
            end
            if (clear) begin
                f_ptr_q <= rfrat_d;
                for (int p = 0; p < 8; p++)
                    phys_rob_q[p].in_rob <= 1'b0;
                f_top_q   <= ret_top_d;
                f_occ_q   <= ret_occ_d;
                fcc_rat_q <= '0;
            end else begin
                f_ptr_q    <= f_ptr_d;
                phys_rob_q <= phys_rob_d;
                f_top_q    <= f_top_d;
                f_occ_q    <= f_occ_d;
                fcc_rat_q  <= fcc_rat_d;
            end
        end
    end
endmodule
