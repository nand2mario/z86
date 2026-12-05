// Load Converter: US5721855 Fig. 25 Load Converter (2525) and Shen & Lipasti
// Ch. 7 §7.6 load writeback formatting. Owns per-LB partial-register merge
// sidecar metadata (RRF + in-flight AGU merge), integer sign/zero extension,
// fast indexed DCU-response integer bypass, and x87 86-bit FLD unpacking.
module load_converter
    import z86_pkg::*;
    import z86_memory_pkg::*;
    import z86_fp_pkg::*;
#(
    parameter int LOADS = NL
) (
    input  logic                    clk,
    input  logic                    reset_n,
    input  logic                    init_valid,
    input  logic                    rat_clear,
    input  logic                    lb_reserve,
    input  logic                    lb_reserve_ready,
    input  logic [$clog2(LOADS)-1:0] lb_tail_idx,
    input  logic [1:0]              lb_reserve_rrf_merge_mode,
    input  logic [23:0]             lb_reserve_rrf_merge_data,
    input  logic                    lb_address_valid,
    input  logic                    arriving_slot_hit,
    input  logic [$clog2(LOADS)-1:0] arriving_slot_index,
    input  logic [1:0]              arrival_merge_mode,
    input  logic [31:0]             arrival_merge_data,
    input  load_entry_t             lb_entries[LOADS],
    input  logic                    lb_response_complete,
    input  logic [$clog2(LOADS)-1:0] lb_response_index,
    input  writeback_t              lb_response_candidate,
    input  int                      completion_lb,
    input  logic [63:0]             lb_comp_read_data,
    input  logic [31:0]             d_resp_id,
    input  logic [15:0]             fp_fcw,
    output logic                    load_request,
    output writeback_t              load_candidate,
    output logic [$clog2(LOADS)-1:0] lb_publish_index,
    output uop_tag_t                lb_publish_tag,
    output logic                    load_bypass_valid,
    output writeback_t              load_bypass_payload,
    output logic                    load_bypass_int_valid,
    output uop_tag_t                load_bypass_int_tag,
    output logic [63:0]             load_bypass_int_data,
    output logic                    arriving_no_rrf_merge
);
    localparam int LB_IDX_BITS = $clog2(LOADS);

    // 21L / 41: sidecar upper-bit merge metadata per LB slot for partial loads:
    //   - `lb_rrf_merge_data_mem`: invariant committed RRF upper 24 bits captured at Stage 21L
    //     (eliminates 256 cross-die `rrf_working_gpr` wires and 8:1 muxes on Stage-82 bypass).
    //   - `lb_inflight_merge_*`: old 32-bit dest forwarded via AGU (`arrival_merge_data`).
    logic [1:0]  lb_rrf_merge_mode_q[LOADS];
    (* ram_style = "distributed" *) logic [23:0] lb_rrf_merge_data_mem[LOADS];
    logic [1:0]  lb_inflight_merge_mode_q[LOADS];
    (* ram_style = "distributed" *) logic [31:0] lb_inflight_merge_data_mem[LOADS];

    // 82/83: merge partial byte/word load data with either in-flight or committed RRF upper bytes.
    function automatic logic [31:0] merge_partial_load(
        input logic [31:0] raw32,
        input logic [1:0]  inflight_mode,
        input logic [31:0] inflight_old,
        input logic [1:0]  rrf_mode,
        input logic [23:0] rrf_hi24
    );
        logic [31:0] res;
        res = raw32;
        if (inflight_mode != 2'd0) begin
            case (inflight_mode)
                2'd1: res = {inflight_old[31:8],  raw32[7:0]};
                2'd2: res = {inflight_old[31:16], raw32[7:0], inflight_old[7:0]};
                2'd3: res = {inflight_old[31:16], raw32[15:0]};
                default: ;
            endcase
        end else begin
            case (rrf_mode)
                2'd1: res[31:8]  = rrf_hi24;
                2'd2: res[31:16] = rrf_hi24[23:8];
                default: ;
            endcase
        end
        return res;
    endfunction

    assign arriving_no_rrf_merge = (lb_rrf_merge_mode_q[arriving_slot_index] == 2'd0);

    // 21L / 41: capture partial-load upper-byte merge metadata on LB reserve and arrival.
    always_ff @(posedge clk) begin : lb_rrf_merge_capture
        if (!reset_n || init_valid || rat_clear) begin
            for (int i = 0; i < LOADS; i++) begin
                lb_rrf_merge_mode_q[i]      <= 2'd0;
                lb_inflight_merge_mode_q[i] <= 2'd0;
            end
        end else begin
            if (lb_reserve && lb_reserve_ready) begin
`ifndef SYNTHESIS
                assert (lb_entries[lb_tail_idx].phase == LB_FREE)
                    else $fatal(1, "MOB lb_tail_idx=%0d pointed to non-free LB row", lb_tail_idx);
`endif
                lb_rrf_merge_mode_q[lb_tail_idx]      <= lb_reserve_rrf_merge_mode;
                lb_inflight_merge_mode_q[lb_tail_idx] <= 2'd0;
                if (lb_reserve_rrf_merge_mode != 2'd0)
                    lb_rrf_merge_data_mem[lb_tail_idx] <= lb_reserve_rrf_merge_data;
            end
            if (lb_address_valid && arriving_slot_hit) begin
                lb_inflight_merge_mode_q[arriving_slot_index] <= arrival_merge_mode;
                if (arrival_merge_mode != 2'd0)
                    lb_inflight_merge_data_mem[arriving_slot_index] <= arrival_merge_data;
            end
        end
    end

    // 82/83: select completed load data, sign/zero-extend, merge partial integer
    // destinations, and unpack FLD.REAL32/64 onto 86-bit WB. Give transient
    // `lb_response_complete` priority over resident `completion_lb` so Cycle-2
    // `load_wake` consumers always see exact Cycle-3 data on `load_bypass_payload`.
    always_comb begin : completions
        logic [2:0]      comp_fp_mode;
        fp_result_t      fp_ld_r;
        logic [63:0]     raw_load_data;
        logic [LB_IDX_BITS-1:0] b_idx;
        load_request = lb_response_complete || completion_lb >= 0;
        load_candidate = lb_response_complete ? lb_response_candidate : writeback_t'('0);
        // Keep `load_candidate.tag` directly on registered `d_resp_id` when
        // `lb_response_complete` wins so RS early wakeup bypasses the 16-way LB tag CAM.
        load_candidate.tag = lb_response_candidate.tag;
        lb_publish_index = lb_response_index;
        lb_publish_tag = lb_response_candidate.tag;
        comp_fp_mode = lb_response_complete ? lb_entries[lb_response_index].fp_mode : 3'd0;
        fp_ld_r = '0;
        if (!lb_response_complete && completion_lb >= 0) begin
            load_candidate = writeback_t'('0);
            load_candidate.tag = lb_entries[completion_lb].tag;
            lb_publish_index = LB_IDX_BITS'(completion_lb);
            lb_publish_tag = lb_entries[completion_lb].tag;
            comp_fp_mode = lb_entries[completion_lb].fp_mode;
            case (lb_entries[completion_lb].size)
                0: load_candidate.data = {32'd0, {24{lb_entries[completion_lb].sign_extend && lb_comp_read_data[7]}}, lb_comp_read_data[7:0]};
                1: load_candidate.data = {32'd0, {16{lb_entries[completion_lb].sign_extend && lb_comp_read_data[15]}}, lb_comp_read_data[15:0]};
                2: load_candidate.data = {32'd0, lb_comp_read_data[31:0]};
                default: load_candidate.data = lb_comp_read_data;
            endcase
            if (lb_entries[completion_lb].clear_flags)
                load_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
            else if (lb_entries[completion_lb].cancel_cf)
                load_candidate.local_flags = '{value: 6'h01, valid: 6'h01};
            else if (lb_entries[completion_lb].size == 2'd3)
                load_candidate.local_flags = '{value: 6'h00, valid: 6'h01};
        end

        // Snapshot raw un-merged load data before integer partial-register RRF merge
        // so `fp_unpack_real` stays strictly off the `rrf_working_gpr` cone.
        raw_load_data = load_candidate.data;
        if (load_request && load_candidate.fault == 8'd0 && comp_fp_mode == FP_LD_NONE) begin
            load_candidate.data[31:0] = merge_partial_load(
                raw_load_data[31:0],
                lb_inflight_merge_mode_q[lb_publish_index],
                lb_inflight_merge_data_mem[lb_publish_index],
                lb_rrf_merge_mode_q[lb_publish_index],
                lb_rrf_merge_data_mem[lb_publish_index]
            );
        end

        // Fast 32-bit integer bypass directly from indexed `lb_response_candidate`
        // (pure FF `d_resp_id[19:16]`), completely off `lb_response_complete`,
        // `completion_lb`, `lb_publish_index`, and `fp_unpack_real`.
        b_idx = d_resp_id[16 +: LB_IDX_BITS];
        load_bypass_int_data = {32'd0, merge_partial_load(
            lb_response_candidate.data[31:0],
            lb_inflight_merge_mode_q[b_idx],
            lb_inflight_merge_data_mem[b_idx],
            lb_rrf_merge_mode_q[b_idx],
            lb_rrf_merge_data_mem[b_idx]
        )};

        if (load_request && comp_fp_mode != FP_LD_NONE) begin
            case (comp_fp_mode)
                FP_LD_REAL32, FP_LD_REAL64: begin
                    fp_ld_r = fp_unpack_real(raw_load_data, comp_fp_mode == FP_LD_REAL64, fp_fcw);
                    load_candidate.data        = fp_ld_r.data;
                    load_candidate.fp_hi       = fp_ld_r.fp_hi;
                    load_candidate.suppressed  = fp_ld_r.suppress;
                    load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                    load_candidate.flags[6:0]  = fp_ld_r.exc;
                    load_candidate.flags[15]   = |fp_ld_r.exc;
                end
                FP_LD_SINT16: begin
                    load_candidate.data        = {32'd0, {16{raw_load_data[15]}}, raw_load_data[15:0]};
                    load_candidate.fp_hi       = '0;
                    load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                end
                FP_LD_SEXPT16: begin
                    load_candidate.data        = {48'd0, raw_load_data[15:0]};
                    load_candidate.fp_hi       = '0;
                    load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                end
                FP_LD_RAW32: begin
                    logic [31:0] r32;
                    r32 = raw_load_data[31:0];
                    load_candidate.data        = {32'd0, r32};
                    load_candidate.fp_hi       = '{sign: r32[31], exp17: {r32[30], 9'd0, r32[29:23]}, dtype: 4'd0};
                    load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                end
                FP_LD_RAW64: begin
                    logic [63:0] r64;
                    r64 = raw_load_data;
                    load_candidate.data        = r64;
                    load_candidate.fp_hi       = '{sign: r64[31], exp17: {r64[30], 9'd0, r64[29:23]}, dtype: {2'b00, r64[22:21]}};
                    load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                end
                FP_LD_MANT64: begin
                    load_candidate.data        = raw_load_data;
                    load_candidate.fp_hi       = '0;
                end
                default: ;
            endcase
        end

        load_bypass_valid     = load_request && load_candidate.fault == 8'd0;
        load_bypass_payload   = load_candidate;
        // Fast indexed DCU-response integer bypass is strictly valid only when
        // `lb_response_complete` wins (never when a store-forwarded load completes
        // via `completion_lb`, which carries its data on `load_candidate` instead).
        load_bypass_int_valid = lb_response_complete &&
            (lb_entries[b_idx].fp_mode == FP_LD_NONE);
        load_bypass_int_tag   = d_resp_id[15:0];
    end

`ifndef SYNTHESIS
    // 82/83 simulation check: fast indexed AGU load bypass strictly matches load_candidate.
    always_ff @(posedge clk) if (reset_n && !init_valid && load_bypass_int_valid) begin
        assert (load_bypass_valid && load_bypass_int_tag == load_candidate.tag &&
                load_bypass_int_data[31:0] == load_candidate.data[31:0])
            else $fatal(1, "MOB load_bypass_int (%h/%h) diverged from load_candidate (%h/%h)",
                        load_bypass_int_tag, load_bypass_int_data[31:0],
                        load_candidate.tag, load_candidate.data[31:0]);
    end
`endif
endmodule
