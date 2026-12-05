// P6 BAC: C7 §§7.2.1/7.3.3.2; US5721855 Fig. 11a-b; US5574871 Fig. 11.
// Stage 13/14 updates the speculative BTB RSB pointer on predicted CALL/RET;
// Stage 15 captures decoded facts and precomputes registered holds_younger;
// Stage 16 calculates addresses/reads decode-order RSB; Stage 17 validates the
// prediction, writes decode-order RSB, and resynchronizes speculative RSB on
// redirects. Only one branch is admitted per cycle across all three decoders.
module bac_address (
    input  logic [31:0] instruction_ip,
    input  logic [4:0]  instruction_length,
    input  logic [31:0] displacement,
    output logic [31:0] fallthrough_ip,
    output logic [31:0] relative_target,
    output logic [31:0] rel_csa_s,
    output logic [31:0] rel_csa_c
);
    // 16: parallel 3:2 CSA reduces `ip + len + disp` from 2 serial 32b CARRY8s to 1 LUT3 + 1 CARRY8.
    logic [31:0] len32, csa_s, csa_maj, csa_c;
    assign len32           = 32'(instruction_length);
    assign fallthrough_ip  = instruction_ip + len32;
    assign csa_s           = instruction_ip ^ len32 ^ displacement;
    assign csa_maj         = (instruction_ip & len32) | (instruction_ip & displacement) | (len32 & displacement);
    assign csa_c           = {csa_maj[30:0], 1'b0};
    assign rel_csa_s       = csa_s;
    assign rel_csa_c       = csa_c;
    assign relative_target = csa_s + csa_c;
endmodule

module bac
    import z86_pkg::*;
    import z86_uop_pkg::*;
#(
    parameter bit USE_FAST_SPEC_RSB = 1'b0
) (
    input  logic clk,
    input  logic reset_n,
    input  logic clear,
    input  logic stream_clear,

    // Stage 13/14 speculative BTB CALL/RET assist from IFU ISB.
    input  logic        spec_rsb_push = 1'b0,
    input  logic        spec_rsb_pop = 1'b0,
    input  logic [31:0] spec_rsb_return_pc = 32'd0,

    // Stage 15: accepted decoder transactions. busy guards a stream selection
    // that remains unresolved; queue headers complete by transaction identity.
    input  logic         primary_valid,
    input  bac_request_t primary,
    input  logic         secondary_valid,
    input  bac_request_t secondary,
    input  logic         early_redirect_suppress,
    output logic         busy,

    // Stage 16 address aliases accompany Cuop expansion into the ID queue.
    output logic        address_valid,
    output logic        address_present, // 16: registered owner for data bypass only.
    output logic        address_secondary,
    output bac_result_t address_result,

    // Stage 17: prediction completion accompanies the branch's queue header.
    // It also updates its decoder context if queue admission was stalled.
    output logic        result_valid,
    output logic        result_present, // 17: registered owner for queue-exit readiness only.
    output logic        result_secondary,
    output bac_result_t result,

    // RSB recovery and current pointer for nonbranch macro headers / IFU hint.
    input  logic        rsb_restore,
    input  logic [4:0]  rsb_restore_used,
    output logic [4:0] rsb_used,
    output logic       return_pin_valid,
    output logic [31:0] return_pin_pc,
    output logic       spec_return_pin_valid,
    output logic [31:0] spec_return_pin_pc,
    output logic       ret_fast_valid,
    output logic [31:0] ret_fast_pc,

    // Early BTB adoption or stage-17 correction; backend recovery wins in IFU.
    // The request is the redirect before this clock's backend cancellation.
    // Only fetch rotation and prepared-target selection may use it; every
    // consumer that retains an effect uses fetch_redirect_valid.
    output logic        fetch_redirect_request,
    output logic        fetch_redirect_valid,
    output logic [31:0] fetch_redirect_pc,
    output logic        perf_bac_clear,
    output logic        perf_btb_miss
);
    // UltraScale+ RAM32M distributed LUTRAM holds 32 words per primitive: RSB_DEPTH=31
    // uses the full 5-bit `rsb_used` range (0..31) with 0 extra LUTRAMs and 0 header growth.
    localparam int RSB_DEPTH = 31;
    localparam int RSB_STORAGE = 32;
    (* ram_style = "distributed" *) logic [31:0] return_addresses[RSB_STORAGE];
    logic [31:0] arch_top_q;
    logic [4:0] rsb_sp;
    logic [4:0] arch_pin_rd_idx, arch_top_rd_idx;
    logic [31:0] arch_pin_rd_data, arch_top_rd_data;
    logic valid16_q, valid17_q, secondary16_q, secondary17_q;
    logic holds16_q, holds17_q;
    logic early_suppressed16_q, early_suppressed17_q;
    (* extract_reset = "no" *) bac_request_t request16_q, request17_q;
    bac_request_t incoming15;
    logic incoming15_valid;
    logic early_valid_q;
    (* extract_reset = "no" *) logic [31:0] early_pc_q;
    logic [31:0] fallthrough16, relative16;
    (* extract_reset = "no" *) logic [31:0] fallthrough17_q, relative17_q;
    logic return_valid17_q;
    logic take16, take17, correction17, correction17_q, push17, pop17;
    (* extract_reset = "no" *) logic [31:0] redirect17_pc_q;
    logic [4:0] rsb_used_16;
    logic [4:0] rsb_sp_16;
    logic [31:0] push17_data;
    logic arch_return_valid;
    logic [31:0] arch_return_pc;
    logic id_spec_push, id_spec_pop;
    logic [31:0] id_spec_return_pc, id_fallthrough15;
    logic [31:0] target16;
    (* extract_reset = "no" *) logic [31:0] target17_q;
    logic cancel, cancel_nostream, push17_pin, pop17_pin;
    logic [4:0] rsb_used_16_pin;
    logic [4:0] rsb_sp_16_pin;
    logic arch_return_valid_pin;
    logic [31:0] arch_return_pc_pin;

    assign cancel = !reset_n || clear || stream_clear || rsb_restore;
    // Omit both late `stream_clear` (retirement_redirect) and `clear` (rat_clear) from
    // Stage-16/17 pin/target bypasses: on either clear edge, BAC/IFU/ID all flush synchronously.
    assign cancel_nostream = !reset_n || rsb_restore;
    assign incoming15_valid = primary_valid || secondary_valid;
    assign incoming15 = primary_valid ? primary : secondary;

    function automatic logic quiet(input bac_request_t r);
        // A forward conditional miss also keeps the sequential stream. Only
        // an enabled, backward miss can acquire a static taken prediction.
        return r.kind == 2'd1 && r.conditional && !r.prediction_taken && !r.serial &&
               (r.prediction_hit || !r.prediction_enabled || !r.payload[31]);
    endfunction
    function automatic logic early(input bac_request_t r);
        return r.prediction_taken && !r.serial;
    endfunction
    function automatic logic holds_younger(input bac_request_t r);
        return !(quiet(r) || early(r));
    endfunction
    // 16/17: single-LUT2 registered busy cut keeps request16_q/request17_q decode
    // off the instruction_window clock-enable cone.
    assign busy = holds16_q || holds17_q;

    // Decode-order stage-16 RSB read, bypassed from the stage-17 update in flight.
    assign rsb_used_16 = push17 ? rsb_used + 5'd1 : pop17 ? rsb_used - 5'd1 : rsb_used;
    assign rsb_sp_16 = push17 ? rsb_sp + 5'd1 : pop17 ? rsb_sp - 5'd1 : rsb_sp;
    assign push17_data = request17_q.operand32 ? fallthrough17_q : {16'd0, fallthrough17_q[15:0]};
    assign arch_return_valid = rsb_used_16 != 0;
    // 17: sever late `stream_clear` (retirement_redirect) from `return_pin_{valid,pc}` -> IFU -> ID:
    // on a retirement redirect, IFU ignores `return_pin_refresh` and clears ID synchronously.
    assign push17_pin = valid17_q && !cancel_nostream && request17_q.near_call && rsb_used != 5'(RSB_DEPTH);
    assign pop17_pin  = valid17_q && !cancel_nostream && request17_q.near_ret && return_valid17_q;
    assign rsb_used_16_pin = push17_pin ? rsb_used + 5'd1 : pop17_pin ? rsb_used - 5'd1 : rsb_used;
    assign rsb_sp_16_pin   = push17_pin ? rsb_sp + 5'd1   : pop17_pin ? rsb_sp - 5'd1   : rsb_sp;
    assign arch_pin_rd_idx = rsb_sp_16_pin - 5'd1;
    assign arch_pin_rd_data = return_addresses[arch_pin_rd_idx];
    assign arch_top_rd_idx = rsb_restore ? (rsb_restore_used - 5'd1) : (rsb_sp - 5'd2);
    assign arch_top_rd_data = return_addresses[arch_top_rd_idx];
    assign arch_return_valid_pin = rsb_used_16_pin != 0;
    assign arch_return_pc_pin    = push17_pin ? push17_data : arch_pin_rd_data;
    // When !cancel (e.g., correction17 without reset/clear/stream_clear/rsb_restore),
    // push17_pin/pop17_pin match push17/pop17 so arch_return_pc shares the same read port.
    assign arch_return_pc        = arch_return_pc_pin;

    // Speculative BTB RSB output (US5721855 Fig. 11b): updated in stage 13/14 on
    // stream BTB CALL/RET hits and in stage 15 on target-line early CALL/RET,
    // resynchronizing immediately on stage-17 corrections and backend recovery.
    // On compact profiles (BAC_SPEC_RSB_EN == 0), serve spec_return_pin directly
    // from the decode-order RSB top without the duplicate 16x32b speculative stack.
    assign id_fallthrough15 = primary.pc + 32'(primary.length);
    assign id_spec_return_pc = primary.operand32 ? id_fallthrough15 : {16'd0, id_fallthrough15[15:0]};
    // Registered decode-order RSB top (including in-flight Stage-16/17 CALLs)
    // for zero-bubble Stage-15 RET take_from_ifbr (guarantees target16 == grabbed_target).
    logic [31:0] push16_data_q, inc15_fallthrough;
    (* max_fanout = 16 *) logic fire_corr17_q;
    assign inc15_fallthrough = incoming15.pc + 32'(incoming15.length);
    always_comb begin : ret_fast_top
        ret_fast_valid = 1'b0;
        ret_fast_pc    = arch_top_q;
        if (!fire_corr17_q) begin
            if (valid16_q && request16_q.near_call) begin
                ret_fast_valid = (rsb_used < 5'(RSB_DEPTH - 1));
                ret_fast_pc    = push16_data_q;
            end else if (!(valid16_q && request16_q.near_ret) && valid17_q && request17_q.near_call) begin
                ret_fast_valid = (rsb_used != 5'(RSB_DEPTH));
                ret_fast_pc    = push17_data;
            end else if (!(valid16_q && request16_q.near_ret) && !(valid17_q && request17_q.near_ret)) begin
                ret_fast_valid = (rsb_used != 5'd0);
                ret_fast_pc    = arch_top_q;
            end
        end
    end
    assign return_pin_valid = (!cancel_nostream && correction17) ? arch_return_valid_pin : spec_return_pin_valid;
    assign return_pin_pc = (!cancel_nostream && correction17) ? arch_return_pc_pin : spec_return_pin_pc;

    // Stage 15 -> 16: register decoded branch facts and precomputed holds_younger.
    always_ff @(posedge clk) begin
        if (cancel) begin
            valid16_q <= 0;
            holds16_q <= 0;
            early_valid_q <= 0;
            early_suppressed16_q <= 0;
        end else begin
            valid16_q <= incoming15_valid;
            holds16_q <= incoming15_valid && holds_younger(incoming15);
            early_valid_q <= incoming15_valid && early(incoming15) && !early_redirect_suppress;
            early_suppressed16_q <= incoming15_valid && early(incoming15) &&
                (incoming15.kind inside {2'd1, 2'd2}) && early_redirect_suppress;
        end
        // 15 -> 16: only validity needs cancellation. Invalid payload is never
        // consumed by address_result, busy, or the qualified redirect request.
        request16_q <= incoming15;
        push16_data_q <= incoming15.operand32 ? inc15_fallthrough : {16'd0, inc15_fallthrough[15:0]};
        secondary16_q <= !primary_valid;
        early_pc_q <= incoming15.prediction_target;
    end

    // Stage 16 -> 17: registered target/fall-through and decode-order RSB read.
    logic [31:0] rel16_csa_s, rel16_csa_c;
    bac_address addresses (
        .instruction_ip    (request16_q.pc),
        .instruction_length(request16_q.length),
        .displacement      (request16_q.payload),
        .fallthrough_ip    (fallthrough16),
        .relative_target   (relative16),
        .rel_csa_s         (rel16_csa_s),
        .rel_csa_c         (rel16_csa_c)
    );
    // 16: carry-free sum-equality (`(csa_s + csa_c) == pred_t`) runs in parallel with
    // `relative16` CARRY8 instead of adding a serial 32-bit comparator after `target16`.
    logic rel_eq_pred16, target_eq_pred16;
    always_comb begin : bac_target_sumeq
        logic [31:0] pt, x, y, u, m;
        pt = request16_q.prediction_target;
        x  = rel16_csa_s;
        y  = rel16_csa_c;
        u  = x ^ y ^ pt;
        m  = (x & y) | ((x ^ y) & ~pt);
        rel_eq_pred16 = request16_q.wide ?
            (u == {m[30:0], 1'b0}) :
            ((pt[31:16] == 16'd0) && (u[15:0] == {m[14:0], 1'b0}));
        if (request16_q.near_ret && arch_return_valid_pin)
            target_eq_pred16 = (arch_return_pc_pin == pt);
        else if (request16_q.kind == 2'd1)
            target_eq_pred16 = rel_eq_pred16;
        else
            target_eq_pred16 = (target16 == pt);
    end
    // 16: compute target and address_result for MAR/header alias bypass.
    always_comb begin
        case (request16_q.kind)
            1: target16 = request16_q.wide ? relative16 : {16'd0, relative16[15:0]};
            2: target16 = request16_q.prediction_taken ? request16_q.prediction_target : fallthrough16;
            3: target16 = {16'd0, request16_q.payload[15:0]};
            default: target16 = fallthrough16;
        endcase
        if (request16_q.near_ret && arch_return_valid_pin) target16 = arch_return_pc_pin;
        address_result = '0;
        address_result.pc = request16_q.pc;
        address_result.token = request16_q.token;
        address_result.lane2 = request16_q.lane2;
        address_result.target = target16;
        address_result.relative_ip = relative16;
    end
    assign address_valid = valid16_q && !cancel;
    assign address_present = valid16_q;
    assign address_secondary = secondary16_q;
    // 16: precompute stage-17 prediction from the address/RSB read.
    always_comb begin
        take16 = request16_q.prediction_taken;
        if (request16_q.prediction_enabled && !request16_q.prediction_hit &&
                request16_q.conditional && request16_q.kind == 1 && request16_q.payload[31])
            take16 = 1;
        if (!request16_q.conditional) take16 = 1;
        if (request16_q.kind == 0) take16 = 0;
        if (request16_q.near_ret && arch_return_valid_pin) take16 = 1;
    end
    // 16 -> 17: payload, holds17_q and precomputed correction share validity.
    always_ff @(posedge clk) begin
        logic corr16;
        // When stage-15 in-window rewind (`early_suppressed16_q`) already advanced
        // the frontend without stalling stage 15, younger instructions may already
        // be in IDQ/ROB; leave `macro_prediction` at the taken PC so JEU catches
        // any target mismatch via full ROB recovery instead of a frontend-only redirect.
        corr16 = !request16_q.serial && !early_suppressed16_q &&
            (take16 ? (!request16_q.prediction_taken || !target_eq_pred16) :
                request16_q.prediction_taken);
`ifndef SYNTHESIS
        if (reset_n && valid16_q && !cancel)
            assert (target_eq_pred16 == (target16 == request16_q.prediction_target))
                else $fatal(1, "bac target_eq_pred16 sumeq mismatch: got=%b exp=%b target=%h pred=%h",
                            target_eq_pred16, (target16 == request16_q.prediction_target), target16, request16_q.prediction_target);
`endif
        if (cancel) begin
            valid17_q <= 0;
            holds17_q <= 0;
            fire_corr17_q <= 0;
            early_suppressed17_q <= 0;
        end else begin
            valid17_q <= valid16_q;
            holds17_q <= holds16_q;
            fire_corr17_q <= valid16_q && corr16;
            early_suppressed17_q <= early_suppressed16_q;
        end
        request17_q <= request16_q;
        secondary17_q <= secondary16_q;
        fallthrough17_q <= fallthrough16;
        relative17_q <= relative16;
        return_valid17_q <= arch_return_valid_pin;
        target17_q <= target16;
        take17 <= take16;
        correction17_q <= corr16;
        redirect17_pc_q <= take16 ? target16 : fallthrough16;
    end

    // Stage 17: publish validated prediction and decode-order RSB occupancy.
    always_comb begin
        result = '0;
        result.pc = request17_q.pc;
        result.token = request17_q.token;
        result.lane2 = request17_q.lane2;
        result.target = target17_q;
        result.relative_ip = relative17_q;
        result.prediction_taken = early_suppressed17_q ? request17_q.prediction_taken : take17;
        result.prediction_target = early_suppressed17_q ? request17_q.prediction_target :
            (take17 ? target17_q : request17_q.prediction_target);
        result.rsb_used = push17 ? rsb_used + 5'd1 : pop17 ? rsb_used - 5'd1 : rsb_used;
    end
    assign result_valid = valid17_q && !cancel;
    assign result_present = valid17_q;
    assign result_secondary = secondary17_q;
    assign push17 = result_valid && request17_q.near_call && rsb_used != 5'(RSB_DEPTH);
    assign pop17 = result_valid && request17_q.near_ret && return_valid17_q;
    assign correction17 = fire_corr17_q;
    assign fetch_redirect_request = early_valid_q || fire_corr17_q;
    // Keep late `stream_clear` (retirement_redirect) off `fetch_redirect_valid -> ifu/isb`:
    // retirement_ifu_redirect_q unconditionally overrides IFU on the next cycle and BAC clears synchronously.
    assign fetch_redirect_valid = reset_n && !clear && fetch_redirect_request;
    assign fetch_redirect_pc = fire_corr17_q ? redirect17_pc_q : early_pc_q;
    assign perf_bac_clear = reset_n && !clear && fire_corr17_q;
    assign perf_btb_miss  = reset_n && !clear && fire_corr17_q && !request17_q.prediction_hit;

    // 17: decode-order RSB pointer update, top-of-stack cache, and JEU/ROB recovery restoration.
    always_ff @(posedge clk) begin
        if (!reset_n || (clear && !rsb_restore)) begin
            rsb_sp <= 0;
            rsb_used <= 0;
            arch_top_q <= 32'd0;
        end else if (rsb_restore) begin
            rsb_used <= rsb_restore_used;
            rsb_sp <= rsb_restore_used;
            arch_top_q <= arch_top_rd_data;
        end else if (push17) begin
            rsb_sp <= rsb_sp + 5'd1;
            rsb_used <= rsb_used + 5'd1;
            arch_top_q <= push17_data;
        end else if (pop17) begin
            rsb_sp <= rsb_sp - 5'd1;
            rsb_used <= rsb_used - 5'd1;
            arch_top_q <= arch_top_rd_data;
        end
    end
    // 17: decode-order RSB distributed LUTRAM write (1W).
    always_ff @(posedge clk) begin
        if (push17) return_addresses[rsb_sp] <= push17_data;
    end

    // 13/14/15/17: speculative BTB RSB pointer, overlay LUTRAM stack, and top-of-stack cache.
    // On rsb_restore/stream_clear/correction17, clearing 16-bit spec_dirty_q O(1)-resyncs
    // spec_addresses to return_addresses without a 16x32b parallel FF copy mux.
    generate
        if (BAC_SPEC_RSB_EN) begin : gen_spec_rsb
            (* ram_style = "distributed" *) logic [31:0] spec_addresses[RSB_STORAGE];
            logic [RSB_STORAGE-1:0] spec_dirty_q;
            logic [31:0] spec_top_q;
            logic [4:0]  spec_sp_q;
            logic [4:0]  spec_used_q;
            logic [4:0]  spec_pop_idx;
            logic [31:0] spec_pop_arch_data, spec_pop_spec_data, spec_pop_data;
            logic        spec_do_btb_push, spec_we;
            logic [31:0] spec_wdata;

            wire spec_primary_ok = USE_FAST_SPEC_RSB ? primary.fast_spec_valid : (primary_valid && early(primary));
            assign id_spec_push = !cancel && !correction17 && spec_primary_ok &&
                !primary.rsb_spec_applied && primary.near_call && spec_used_q != 5'(RSB_DEPTH);
            assign id_spec_pop = !cancel && !correction17 && spec_primary_ok &&
                !primary.rsb_spec_applied && primary.near_ret && spec_used_q != 5'd0;
            assign spec_do_btb_push = !cancel && !correction17 && !id_spec_push && !id_spec_pop &&
                !early_valid_q && spec_rsb_push && (spec_used_q != 5'(RSB_DEPTH));
            assign spec_we    = id_spec_push || spec_do_btb_push;
            assign spec_wdata = id_spec_push ? id_spec_return_pc : spec_rsb_return_pc;
            assign spec_pop_idx       = spec_sp_q - 5'd2;
            assign spec_pop_arch_data = return_addresses[spec_pop_idx];
            assign spec_pop_spec_data = spec_addresses[spec_pop_idx];
            wire   spec_pop_bypass_p17 = push17 && !spec_dirty_q[spec_pop_idx] && (rsb_sp == spec_pop_idx);
            assign spec_pop_data      = spec_dirty_q[spec_pop_idx] ? spec_pop_spec_data :
                                        (spec_pop_bypass_p17 ? push17_data : spec_pop_arch_data);
`ifndef SYNTHESIS
            always_ff @(posedge clk) if (USE_FAST_SPEC_RSB && !cancel && !correction17) begin
                logic ref_push, ref_pop;
                ref_push = primary_valid && early(primary) && !primary.rsb_spec_applied &&
                           primary.near_call && (spec_used_q != 5'(RSB_DEPTH));
                ref_pop  = primary_valid && early(primary) && !primary.rsb_spec_applied &&
                           primary.near_ret && (spec_used_q != 5'd0);
                assert (id_spec_push == ref_push && id_spec_pop == ref_pop)
                    else $fatal(1, "bac fast_spec_valid mismatch: push=%b/%b pop=%b/%b",
                                id_spec_push, ref_push, id_spec_pop, ref_pop);
            end
`endif
            assign spec_return_pin_valid = (spec_used_q != 5'd0);
            assign spec_return_pin_pc = spec_top_q;

            // 13/14/15: speculative RSB distributed LUTRAM write (1W1R).
            always_ff @(posedge clk) begin
                if (spec_we) spec_addresses[spec_sp_q] <= spec_wdata;
            end

            // 13/14/15/17: speculative RSB pointer, dirty overlay bitmap, and top cache.
            always_ff @(posedge clk) begin
                if (!reset_n || (clear && !rsb_restore)) begin
                    spec_sp_q <= 0;
                    spec_used_q <= 0;
                    spec_top_q <= 32'd0;
                    spec_dirty_q <= '0;
                end else if (rsb_restore) begin
                    spec_used_q <= rsb_restore_used;
                    spec_sp_q <= rsb_restore_used;
                    spec_top_q <= arch_top_rd_data;
                    spec_dirty_q <= '0;
                end else if (stream_clear) begin
                    spec_used_q <= rsb_used;
                    spec_sp_q <= rsb_sp;
                    spec_top_q <= arch_top_q;
                    spec_dirty_q <= '0;
                end else if (correction17) begin
                    spec_used_q <= rsb_used_16;
                    spec_sp_q <= rsb_sp_16;
                    spec_top_q <= arch_return_pc;
                    spec_dirty_q <= '0;
                end else if (id_spec_push) begin
                    spec_dirty_q[spec_sp_q] <= 1'b1;
                    spec_sp_q <= spec_sp_q + 5'd1;
                    spec_used_q <= spec_used_q + 5'd1;
                    spec_top_q <= id_spec_return_pc;
                end else if (id_spec_pop) begin
                    spec_sp_q <= spec_sp_q - 5'd1;
                    spec_used_q <= spec_used_q - 5'd1;
                    spec_top_q <= spec_pop_data;
                end else if (!early_valid_q && spec_rsb_push && spec_used_q != 5'(RSB_DEPTH)) begin
                    spec_dirty_q[spec_sp_q] <= 1'b1;
                    spec_sp_q <= spec_sp_q + 5'd1;
                    spec_used_q <= spec_used_q + 5'd1;
                    spec_top_q <= spec_rsb_return_pc;
                end else if (!early_valid_q && spec_rsb_pop && spec_used_q != 5'd0) begin
                    spec_sp_q <= spec_sp_q - 5'd1;
                    spec_used_q <= spec_used_q - 5'd1;
                    spec_top_q <= spec_pop_data;
                end else if (push17 && spec_used_q != 5'd0 && !spec_dirty_q[rsb_sp] &&
                             ((spec_sp_q - 5'd1) == rsb_sp)) begin
                    spec_top_q <= push17_data;
                end
            end
`ifndef SYNTHESIS
            logic [RSB_STORAGE-1:0] spec_written;
            logic [31:0] ref_spec_addresses[RSB_STORAGE];
            logic [31:0] ref_spec_top_q;
            always_ff @(posedge clk) begin
                if (!reset_n || (clear && !rsb_restore)) begin
                    spec_written <= '0;
                    ref_spec_top_q <= 32'd0;
                end else begin
                    if (rsb_restore) begin
                        spec_written <= rsb_written;
                        ref_spec_top_q <= return_addresses[rsb_restore_used - 5'd1];
                        for (int i = 0; i < RSB_STORAGE; i++) ref_spec_addresses[i] <= return_addresses[i];
                    end else if (stream_clear) begin
                        spec_written <= rsb_written;
                        ref_spec_top_q <= return_addresses[rsb_sp - 5'd1];
                        for (int i = 0; i < RSB_STORAGE; i++) ref_spec_addresses[i] <= return_addresses[i];
                    end else if (correction17) begin
                        spec_written <= rsb_written | (push17 ? (RSB_STORAGE'(1) << rsb_sp) : '0);
                        ref_spec_top_q <= push17 ? push17_data : return_addresses[rsb_sp_16 - 5'd1];
                        for (int i = 0; i < RSB_STORAGE; i++)
                            ref_spec_addresses[i] <= (push17 && rsb_sp == 5'(i)) ? push17_data : return_addresses[i];
                    end else begin
                        if (push17 && !spec_dirty_q[rsb_sp] && !(spec_we && spec_sp_q == rsb_sp)) begin
                            spec_written[rsb_sp] <= 1'b1;
                            ref_spec_addresses[rsb_sp] <= push17_data;
                        end
                        if (id_spec_push) begin
                            spec_written[spec_sp_q] <= 1;
                            ref_spec_addresses[spec_sp_q] <= id_spec_return_pc;
                            ref_spec_top_q <= id_spec_return_pc;
                        end else if (id_spec_pop) begin
                            ref_spec_top_q <= spec_pop_bypass_p17 ? push17_data : ref_spec_addresses[spec_sp_q - 5'd2];
                        end else if (!early_valid_q && spec_rsb_push && spec_used_q != 5'(RSB_DEPTH)) begin
                            spec_written[spec_sp_q] <= 1;
                            ref_spec_addresses[spec_sp_q] <= spec_rsb_return_pc;
                            ref_spec_top_q <= spec_rsb_return_pc;
                        end else if (!early_valid_q && spec_rsb_pop && spec_used_q != 5'd0) begin
                            ref_spec_top_q <= spec_pop_bypass_p17 ? push17_data : ref_spec_addresses[spec_sp_q - 5'd2];
                        end else if (push17 && spec_used_q != 5'd0 && !spec_dirty_q[rsb_sp] &&
                                     ((spec_sp_q - 5'd1) == rsb_sp)) begin
                            ref_spec_top_q <= push17_data;
                        end
                    end
                end
                if (!cancel && !correction17 && spec_used_q != 5'd0) begin
                    assert (spec_written[spec_sp_q - 5'd1]) else $fatal(1, "BAC read unwritten spec RSB row");
                    assert (spec_top_q == ref_spec_top_q)
                        else $fatal(1, "BAC LUTRAM spec_top_q=%h diverged from ref_spec_top_q=%h",
                                    spec_top_q, ref_spec_top_q);
                    assert (spec_top_q == (spec_dirty_q[spec_sp_q - 5'd1] ?
                                           spec_addresses[spec_sp_q - 5'd1] : return_addresses[spec_sp_q - 5'd1]))
                        else $fatal(1, "BAC spec_top_q diverged from spec/arch overlay at spec_sp_q - 1");
                end
                if (!cancel)
                    assert (spec_sp_q == spec_used_q) else $fatal(1, "BAC spec RSB pointer drift");
            end
`endif
        end else begin : no_spec_rsb
            assign id_spec_push          = 1'b0;
            assign id_spec_pop           = 1'b0;
            assign spec_return_pin_valid = (rsb_used != 5'd0);
            assign spec_return_pin_pc    = arch_top_q;
        end
    endgenerate

`ifndef SYNTHESIS
    logic [RSB_STORAGE-1:0] rsb_written;
    // 17: track initialized words independently of speculative pointer repair.
    always_ff @(posedge clk) begin
        if (!reset_n || (clear && !rsb_restore)) begin
            rsb_written <= '0;
        end else begin
            if (push17) rsb_written[rsb_sp] <= 1;
        end
        if (!cancel && rsb_used != 5'd0)
            assert (arch_top_q == return_addresses[rsb_sp - 5'd1])
                else $fatal(1, "BAC arch_top_q diverged from return_addresses[rsb_sp - 1]");
        if (!cancel && arch_return_valid && !push17)
            assert (rsb_written[rsb_sp_16 - 5'd1]) else $fatal(1, "BAC read unwritten RSB row");
    end
    // Simulation-only checks: single-owner BAC acceptance and RSB pointer invariants.
    always_ff @(posedge clk) if (!cancel) begin
        assert (!(primary_valid && secondary_valid)) else $fatal(1, "Two BAC branches accepted");
        assert (!(busy && (primary_valid || secondary_valid))) else $fatal(1, "BAC owner overwritten");
        assert (!(early_redirect_suppress && incoming15_valid && !(incoming15.kind inside {2'd1, 2'd2})))
            else $fatal(1, "BAC early redirect suppressed on non-branch or far branch");
        assert (rsb_sp == rsb_used) else $fatal(1, "BAC RSB pointer drift");
    end
`endif
endmodule
