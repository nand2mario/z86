// ID input buffer: US5721855 Fig. 8 block 810, stages 14L–15. It owns the
// retained window, cursor, next-window request and branch grab, and feeds the
// three instruction steering 820 lanes (instruction_steer, 4-1-1 D0+D1+D2).
// P6 ID buffer / steering (C7 §7.3.3/Fig. 7.10; US5630083 Figs. 6, 8-10).
// One retained 16-byte window supplies one full decoder and two simple decoders.
// Acceptance advances a cursor; a simple decoder miss keeps its original bytes for the full decoder.
// The next-window request runs ahead of consumption, but its bytes remain in
// IFU until this window drains.
module id_input_buffer
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter int DECODE_WIDTH = z86_pkg::DECODE_WIDTH,
    parameter bit GSHARE_EN    = z86_pkg::GSHARE_EN,
    parameter bit LOOP_PRED_EN = z86_pkg::LOOP_PRED_EN
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        clear,
    input  logic        enable,
    input  logic [31:0] cs_base,
    input  logic [31:0] cs_limit,
    input  logic        code32,
    input  logic        redirect_valid,
    input  logic [31:0] redirect_pc,
    input  logic        consume,
    input  logic [31:0] consume_pc,
    input  logic [4:0]  consume_length,
    input  logic [4:0]  consume_primary_length,
    input  logic        consume_paired,
    input  logic        consume_tripled,
    input  logic [2:0]  consume_taken_lane,
    output logic        take_in_window,
    // Speculative 4-bit local-history conditional predictor sideband (P6 Yeh-Patt).
    input  logic        prediction_enabled,
    input  logic        predictor_clear,
    input  logic        predictor_train,
    input  logic        predictor_conditional,
    input  logic        predictor_taken,
    input  logic        predictor_mispredict = 1'b0,
    input  logic [31:0] predictor_pc,
    input  logic [31:0] predictor_target,
    input  logic        rsb_restore,
    input  logic [10:0] ghr_restore_val = 11'd0,
    output logic [10:0] spec_ghr,
    input  logic        return_pin_valid = 1'b0,
    input  logic [31:0] return_pin_pc = 32'd0,
    input  logic        ret_fast_valid = 1'b0,
    input  logic [31:0] ret_fast_pc = 32'd0,
    input  logic        consume_cond_valid,
    input  logic        consume_cond_taken,
    input  logic [4:0]  consume_cond_end_index,
    input  logic        consume_cond_use_lane = 1'b0,
    input  logic [2:0]  consume_cond_lane = 3'b000,

    input  marked_instruction_window_t fetch_window,
    output logic                       fetch_request_valid,
    output logic                       fetch_cursor_valid,
    output logic                       target_grab_sync,
    output logic [31:0]                fetch_request_pc,
    output logic                       waiting_for_marks,

    input  logic        input_grab_valid,
    input  logic [4:0]  input_grab_end_offset,
    input  logic [31:0] input_grab_target,
    input  logic [1:0]  input_grab_kind = 2'd0,
    output logic        grabbed_valid,
    output logic        [31:0] grabbed_target,
    output logic [1:0]  grabbed_kind,
    output logic [31:0] grabbed_call_ret_pc,

    // Prefetch hint: a predicted-taken branch lies at or after the cursor in
    // this window. It is deliberately not the steered lane's exact prediction.
    output logic        taken_ahead,
    output logic [31:0] taken_ahead_target,

    // The output 16-byte window, along with three steered instruction views (D0, D1, D2)
    output decode_window_t decode_window,
    // Pre-extracted 4 opcode/ModRM/SIB bytes at `byte_opc_abs_q` (skips serial 128b shifter in D0/D1/D2).
    output logic [31:0]    primary_opc_bytes,
    output logic [31:0]    secondary1_opc_bytes,
    output logic [31:0]    secondary2_opc_bytes
);
    /* verilator no_inline_module */
    marked_instruction_window_t window_q;
    logic valid_q, initialized_q;
    (* max_fanout = 32 *) logic advance_pending_q;
    // 15: only resident byte positions 0-15 are stored. Draining resets to
    // zero, so an empty-window sentinel needs no fifth cursor bit. Public
    // lane offsets remain five bits for the successor's absent value 16.
    logic [3:0] cursor_q;
    // Fig. 9: window_q.count stores the exclusive complete endpoint, not
    // the raw fetch byte count. This alias introduces no additional state.
    wire [4:0] complete_end_q = window_q.count;
    logic [4:0] incoming_complete_end;
    logic [31:0] next_window_pc_q;
    // Compute the incoming endpoint independently of the late drain/refill
    // decision. Keep the sum so synthesis cannot move load_window into its
    // carry chain by sharing the redirect/load data mux with the adder.
    (* keep = "true" *) logic [31:0] incoming_end_pc;
    logic [4:0] remaining_bytes;
    logic [3:0] fetch_head_offset;
    logic [3:0] window_head_offset_q;
    logic [4:0] fetch_head_bytes;
    logic load_window, input_ready, drain_window;
    logic primary_drains, successor_drains, successor2_drains;
    instruction_view_t views[3];
    logic [4:0] offsets[3];
    logic [4:0] grabbed_end_offset_q;
    logic grabbed_valid_q;
    logic grabbed_spec_nt;
    logic [15:0] input_last, last_complete, f_in_range;
    logic [4:0]  f_next_start[16];
    (* extract_reset = "no" *) logic [4:0] next_start_q[16];
    logic [4:0]  f_next2_start[16];
    (* extract_reset = "no" *) logic [4:0] next2_start_q[16];
    logic [4:0]  f_byte_end_bi[16];
    (* extract_reset = "no" *) logic [4:0] byte_end_bi_q[16];
    logic [3:0]  f_byte_len[16];
    (* extract_reset = "no" *) logic [3:0] byte_len_q[16];
    logic [15:0] f_byte_len_ok;
    (* extract_reset = "no" *) logic [15:0] byte_len_ok_q;
    logic [3:0]  f_byte_opc_abs[16];
    (* extract_reset = "no" *) logic [3:0] byte_opc_abs_q[16];
    logic [3:0]  f_byte_opc_off[16];
    (* extract_reset = "no" *) logic [3:0] byte_opc_off_q[16];
    (* extract_reset = "no" *) logic [127:0] window_bytes_q;
    assign window_q.bytes = window_bytes_q;
    logic [15:0] f_byte_opc_valid;
    (* extract_reset = "no" *) logic [15:0] byte_opc_valid_q;
    logic [15:0] f_byte_single_pfx;
    (* extract_reset = "no" *) logic [15:0] byte_single_pfx_q;
    // 14L->15: always pre-register `escaped` / `has_modrm` hints (32 FFs, ~50 LUTs)
    // so even 1-wide profiles (KV260) skip the Stage-15 `cursor_q -> classify` cone.
    localparam bit FAST_MODRM_HINTS = 1'b1;
    logic [15:0] f_byte_escaped, f_byte_has_modrm;
    (* extract_reset = "no" *) logic [15:0] byte_escaped_q, byte_has_modrm_q;
    prefix_byte_vector_t [15:0] prefix_vectors;

    // US5630083 Fig. 6 blocks 620a-p: decode each unsteered byte exactly
    // once. All three lanes select from this common bank; these are z86's compact
    // semantic fields rather than the patent's unspecified 13-bit encoding.
    for (genvar byte_index = 0; byte_index < 16; byte_index++) begin : decode_prefix_byte
        assign prefix_vectors[byte_index] = z86_fetch_pkg::decode_prefix_byte(window_q.bytes[byte_index * 8 +: 8]);
    end

    // 14L: find the last complete instruction independently of ID acceptance
    // (US5630083 Fig. 9, 910-918). Keep `input_last_fast` isolated from
    // `precompute_steer_tables` (`m_last`) so Vivado never CSE-factors
    // `any_last_quad` out of `byte_len_q`'s 5-LUT suffix-OR cascade.
    (* keep = "true" *) logic [15:0] input_last_fast;
    (* keep = "true" *) logic [3:0] any_last_quad;
    for (genvar byte_index = 0; byte_index < 16; byte_index++) begin : incoming_marks
        assign input_last[byte_index] = byte_index < int'(fetch_window.count) &&
            fetch_window.marks[byte_index].last;
        assign input_last_fast[byte_index] = byte_index < int'(fetch_window.count) &&
            fetch_window.marks[byte_index].last;
    end
    for (genvar q = 0; q < 4; q++) begin : incoming_last_quads
        assign any_last_quad[q] = |input_last_fast[q*4 +: 4];
    end
    for (genvar byte_index = 0; byte_index < 16; byte_index++) begin : incoming_range
        localparam int Q = byte_index / 4;
        localparam int QHI = Q * 4 + 3;
        if (Q == 3) begin : top_quad
            assign f_in_range[byte_index] = |input_last_fast[QHI:byte_index];
            if (byte_index == 15) assign last_complete[byte_index] = input_last_fast[byte_index];
            else assign last_complete[byte_index] = input_last_fast[byte_index] && !(|input_last_fast[QHI:byte_index + 1]);
        end else begin : lower_quad
            assign f_in_range[byte_index] = (|input_last_fast[QHI:byte_index]) || (|any_last_quad[3:Q + 1]);
            if (byte_index == QHI) assign last_complete[byte_index] = input_last_fast[byte_index] && !(|any_last_quad[3:Q + 1]);
            else assign last_complete[byte_index] = input_last_fast[byte_index] && !(|input_last_fast[QHI:byte_index + 1]) && !(|any_last_quad[3:Q + 1]);
        end
    end
    // 14L: 4-stage backward Kogge-Stone suffix-nearest-one mux tree (replaces 48x 16-bit
    // CARRY8 priority encoders with zero carry chains and O(log 16) = 4 LUT levels).
    function automatic void ks_suffix_nearest16(
        input  logic [15:0] mask,
        output logic [15:0] valid,
        output logic [3:0]  pos[16]
    );
        logic [15:0] v0, v1, v2, v3, v4;
        logic [3:0]  p0[16], p1[16], p2[16], p3[16], p4[16];
        for (int i = 0; i < 16; i++) begin
            v0[i] = mask[i];
            p0[i] = 4'(i);
        end
        for (int i = 0; i < 16; i++) begin
            v1[i] = v0[i] | ((i < 15) ? v0[i + 1] : 1'b0);
            p1[i] = v0[i] ? p0[i] : ((i < 15) ? p0[i + 1] : 4'd0);
        end
        for (int i = 0; i < 16; i++) begin
            v2[i] = v1[i] | ((i < 14) ? v1[i + 2] : 1'b0);
            p2[i] = v1[i] ? p1[i] : ((i < 14) ? p1[i + 2] : 4'd0);
        end
        for (int i = 0; i < 16; i++) begin
            v3[i] = v2[i] | ((i < 12) ? v2[i + 4] : 1'b0);
            p3[i] = v2[i] ? p2[i] : ((i < 12) ? p2[i + 4] : 4'd0);
        end
        for (int i = 0; i < 16; i++) begin
            v4[i] = v3[i] | ((i < 8)  ? v3[i + 8] : 1'b0);
            p4[i] = v3[i] ? p3[i] : ((i < 8)  ? p3[i + 8] : 4'd0);
        end
        valid = v4;
        pos   = p4;
    endfunction

    // 14L: precompute per-byte length, opcode position, pre-sliced opcode bytes, and single-prefix
    // metadata at window capture via 3 Kogge-Stone trees (0 CARRY8s) so Stage-15 steering stays
    // off the critical `cursor_q -> full_decoder -> grabbed_valid_q/CE` path.
    always_comb begin : precompute_steer_tables
        logic [15:0] f_in_cnt, f_starts, f_opcodes, raw_pos_esc, raw_pos_modrm;
        logic [15:0] ks_st_v, ks_last_v, ks_opc_v;
        logic [3:0]  ks_st_p[16], ks_last_p[16], ks_opc_p[16];
        for (int j = 0; j < 16; j++) begin
            logic [7:0] jb0, jb1;
            jb0 = fetch_window.bytes[j * 8 +: 8];
            jb1 = fetch_window.bytes[((j + 1) & 15) * 8 +: 8];
            raw_pos_esc[j]   = (jb0 == 8'h0f);
            raw_pos_modrm[j] = raw_opc_has_modrm({jb1, jb0});
            f_in_cnt[j]  = j < int'(fetch_window.count);
            f_starts[j]  = f_in_range[j] && fetch_window.marks[j].start;
            f_opcodes[j] = f_in_range[j] && fetch_window.marks[j].opcode;
        end
        ks_suffix_nearest16(f_starts,   ks_st_v,   ks_st_p);
        ks_suffix_nearest16(input_last, ks_last_v, ks_last_p);
        ks_suffix_nearest16(f_opcodes,  ks_opc_v,  ks_opc_p);
        for (int i = 0; i < 16; i++) begin
            logic [4:0]  ns1_pos, raw_len;
            logic [3:0]  last_pos, opc_pos;
            ns1_pos  = (i < 15 && ks_st_v[i + 1]) ? {1'b0, ks_st_p[i + 1]} : 5'd16;
            last_pos = ks_last_v[i] ? ks_last_p[i] : 4'd0;
            opc_pos  = ks_opc_v[i]  ? ks_opc_p[i]  : 4'd0;
            raw_len              = ({1'b0, last_pos} - 5'(i)) + 5'd1;
            f_next_start[i]      = (DECODE_WIDTH >= 2) ? ns1_pos : 5'd16;
            f_byte_len[i]        = raw_len[3:0];
            f_byte_len_ok[i]     = f_in_cnt[i] && fetch_window.marks[i].start && ks_last_v[i] && (raw_len <= 5'd15);
            f_byte_opc_valid[i]  = ks_opc_v[i];
            f_byte_opc_abs[i]    = opc_pos;
            f_byte_opc_off[i]    = ks_opc_v[i] ? 4'({1'b0, opc_pos} - 5'(i)) : 4'd0;
            f_byte_escaped[i]    = FAST_MODRM_HINTS && (fetch_window.marks[i].opcode ? raw_pos_esc[i]   : raw_pos_esc[(i + 1) & 15]);
            f_byte_has_modrm[i]  = FAST_MODRM_HINTS && (fetch_window.marks[i].opcode ? raw_pos_modrm[i] : raw_pos_modrm[(i + 1) & 15]);
            f_byte_single_pfx[i] = (i < 15) && f_in_range[i] && !fetch_window.marks[i].opcode &&
                                   f_in_range[i + 1] && fetch_window.marks[i + 1].opcode;
            f_byte_end_bi[i]     = {1'b0, fetch_head_offset} + {1'b0, last_pos};
        end
        for (int i = 0; i < 16; i++) begin
            f_next2_start[i] = (DECODE_WIDTH >= 3 && !f_next_start[i][4]) ?
                f_next_start[f_next_start[i][3:0]] : 5'd16;
        end
    end

    // 15: read D1 and D2 starts directly from registered `next_start_q` / `next2_start_q`
    // in parallel (T2: eliminates serial `next_start_q -> offsets[1] -> next_start_q` hop).
    assign offsets[0] = {1'b0, cursor_q};
    assign offsets[1] = (DECODE_WIDTH >= 2) ? next_start_q[cursor_q] : 5'd16;
    assign offsets[2] = (DECODE_WIDTH >= 3) ? next2_start_q[cursor_q] : 5'd16;
    assign primary_opc_bytes    = 32'(window_bytes_q >> (byte_opc_abs_q[cursor_q] * 8));
    assign secondary1_opc_bytes = (DECODE_WIDTH >= 2) ? 32'(window_bytes_q >> (byte_opc_abs_q[offsets[1][3:0]] * 8)) : 32'd0;
    assign secondary2_opc_bytes = (DECODE_WIDTH >= 3) ? 32'(window_bytes_q >> (byte_opc_abs_q[offsets[2][3:0]] * 8)) : 32'd0;
    for (genvar lane = 0; lane < 3; lane++) begin : steer_fast
        if (lane < DECODE_WIDTH) begin : gen_lane
            always_comb begin : build_view
                logic                   in_win;
                logic [3:0]             off4;
                instruction_byte_mark_t sm;
                logic [4:0]             len;
                logic                   opc_v;
                prefixes_t              pfx;
                prefix_byte_vector_t    spfx;
                in_win = !offsets[lane][4];
                off4   = offsets[lane][3:0];
                sm     = in_win ? window_q.marks[off4] : '0;
                len    = (in_win && byte_len_ok_q[off4]) ? {1'b0, byte_len_q[off4]} : 5'd0;
                opc_v  = in_win && byte_opc_valid_q[off4];
                spfx   = (in_win && byte_single_pfx_q[off4]) ? prefix_vectors[off4] : '0;
                pfx    = '0;
                pfx.present       = opc_v;
                pfx.opcode_offset = in_win ? byte_opc_off_q[off4] : 4'd0;
                pfx.operand32     = code32 ^ spfx.operand32;
                pfx.address32     = code32 ^ spfx.address32;
                pfx.locked        = spfx.locked;
                pfx.rep           = spfx.rep;
                pfx.segment_valid = spfx.segment_valid;
                pfx.segment       = spfx.segment;
                views[lane] = '0;
                views[lane].pc              = window_q.pc + 32'(offsets[lane]);
                views[lane].length          = len;
                views[lane].opcode_position = in_win ? byte_opc_abs_q[off4] : 4'd0;
                views[lane].overlength      = sm.start && sm.overlength;
                views[lane].known           = (len != 5'd0) && !sm.unknown;
                views[lane].complete        = views[lane].known && !views[lane].overlength &&
                                              ((lane == 0) || len <= 5'd8);
                views[lane].prefixes        = pfx;
            end
        end else begin : no_lane
            assign views[lane] = '0;
        end
    end
`ifdef Z86_CHECK_STEER
    // Simulation-only equivalence proof: precomputed Stage-14L steering matches instruction_steer bit-for-bit.
    instruction_view_t ref_views[3];
    for (genvar lane = 0; lane < DECODE_WIDTH; lane++) begin : ref_steer_chk
        instruction_steer #(.PARTIAL(lane != 0)) ref_select_instruction (
            .window     (window_q),
            .byte_offset(offsets[lane]),
            .dbit       (code32),
            .prefix_vectors,
            .view       (ref_views[lane])
        );
    end
    always_ff @(posedge clk) if (reset_n && valid_q) begin
        for (int l = 0; l < DECODE_WIDTH; l++) begin
            assert (views[l] === ref_views[l])
                else $fatal(1, "Precomputed steer lane %0d mismatch: got=%p ref=%p", l, views[l], ref_views[l]);
        end
    end
`endif
    // 14L: encode the incoming endpoint for its count and next-window request.
    always_comb begin
        incoming_complete_end = 0;
        for (int byte_index = 0; byte_index < 16; byte_index++)
            incoming_complete_end |= {5{last_complete[byte_index]}} & 5'(byte_index + 1);
    end
    assign fetch_head_offset = cs_base[3:0] + fetch_window.pc[3:0];
    assign fetch_head_bytes = 5'd16 - {1'b0, fetch_head_offset};
    // 14L: isolate the 16-input OR reduction via balanced 2-level `any_last_quad`.
    (* keep = "true" *) logic any_input_last;
    assign any_input_last = |any_last_quad;
    assign input_ready = fetch_window.marks[0].start && any_input_last &&
        fetch_window.predictions[0].valid &&
        (fetch_window.count <= fetch_head_bytes || fetch_window.predictions[1].valid);
    assign waiting_for_marks = !valid_q && fetch_window.count != 0 && !input_ready;
    assign remaining_bytes = complete_end_q - cursor_q;
    assign incoming_end_pc = fetch_window.pc + 32'(incoming_complete_end);
    // Calculate all three marked endpoints before simple-decoder eligibility arrives.
    // The late pair/triple decision selects a ready drain bit, rather than feeding
    // an add/compare on the same-edge window-refill enable. A one-byte fault
    // advance cannot claim a full primary instruction's endpoint.
    // 15: zero-bubble in-window taken branch rewind using pre-registered target
    // bounds/START checks (`btb_inwin_*_q`, `spec_inwin_*_q`) so no 32-bit
    // subtractor or mark mux sits on the late `consume -> drain_window -> load_window` cone.
    logic [2:0]  lane_inwin_ok, lane_spec_hit, lane_spec_grab_ok, lane_grab_hit;
    logic [3:0]  lane_inwin_off[3];
    logic [3:0]  take_off4;
    logic        take_in_window_local, target_grab_ready, take_from_ifbr, grab_sync_arm_q;
    always_comb begin : in_window_take_eval
        logic [2:0] lane_take_raw, lane_take_hit;
        lane_take_raw    = consume_taken_lane & lane_inwin_ok;
        lane_take_hit[0] = lane_take_raw[0] && consume;
        lane_take_hit[1] = (DECODE_WIDTH >= 2) && lane_take_raw[1] && consume_paired && !lane_take_raw[0];
        lane_take_hit[2] = (DECODE_WIDTH >= 3) && lane_take_raw[2] && consume_tripled && !lane_take_raw[0] && !lane_take_raw[1];
        take_in_window_local = valid_q && !redirect_valid && (|lane_take_hit);
        take_off4 = lane_take_hit[0] ? lane_inwin_off[0] :
                    lane_take_hit[1] ? lane_inwin_off[1] : lane_inwin_off[2];
    end
    // Stage 15 speculative 4-bit local-history conditional branch predictor
    // (P6 Yeh-Patt front-end overlay): tracks live speculative BHR & 16x2-bit
    // pattern counters for up to 4 hot conditional branches, synced from JEU
    // `predictor_train` and restored to architectural BHR on `clear`/`rsb_restore`.
    // Block-line matches (`spec_blk_match_q`) and live taken bits (`spec_pred_taken_q`)
    // are registered on `load_window`/train/consume so Stage 15 sees zero 28-bit
    // comparators and zero 16:1 pattern muxes.
    localparam int SPEC_COND_ENTRIES = 4;
    logic [SPEC_COND_ENTRIES-1:0] spec_valid_q;
    logic [31:0] spec_pc_q[SPEC_COND_ENTRIES];
    logic [31:0] spec_target_q[SPEC_COND_ENTRIES];
    logic [3:0]  spec_arch_bhr_q[SPEC_COND_ENTRIES];
    logic [3:0]  spec_bhr_q[SPEC_COND_ENTRIES];
    logic [31:0] spec_pat_q[SPEC_COND_ENTRIES];
    logic [1:0]  spec_repl_q;
    logic [SPEC_COND_ENTRIES-1:0] spec_pred_taken_q;
    logic [1:0][SPEC_COND_ENTRIES-1:0] spec_blk_match_q;
    logic [1:0]  btb_inwin_ok_q;
    logic [3:0]  btb_inwin_off_q[2];
    logic [SPEC_COND_ENTRIES-1:0] spec_inwin_ok_q, grab_spec_entry_q;
    logic [3:0]  spec_inwin_off_q[SPEC_COND_ENTRIES];

    // Stage 15 11-bit Global History Register (for BRAM Gshare/Tournament) and
    // 8-entry constant-trip-count Loop Predictor (Pentium M / Core class).
    // Pre-registers `loop_active_q`, `loop_pred_taken_q`, `loop_blk_match_q`,
    // `loop_inwin_*_q`, and `grab_loop_entry_q` so Stage 15 sees zero 10-bit
    // adders/comparators and zero 28-bit PC comparators.
    localparam int LOOP_ENTRIES = 8;
    logic [10:0] spec_ghr_q, arch_ghr_q;
    assign spec_ghr = spec_ghr_q;
    logic [LOOP_ENTRIES-1:0] loop_valid_q;
    logic [31:0] loop_pc_q[LOOP_ENTRIES];
    logic [31:0] loop_target_q[LOOP_ENTRIES];
    logic [LOOP_ENTRIES-1:0] loop_dir_q;
    logic [9:0]  loop_trip_q[LOOP_ENTRIES];
    logic [9:0]  loop_arch_cnt_q[LOOP_ENTRIES];
    logic [9:0]  loop_spec_cnt_q[LOOP_ENTRIES];
    logic [1:0]  loop_conf_q[LOOP_ENTRIES];
    logic [2:0]  loop_repl_q;
    logic [LOOP_ENTRIES-1:0] loop_active_q;
    logic [LOOP_ENTRIES-1:0] loop_pred_taken_q;
    logic [1:0][LOOP_ENTRIES-1:0] loop_blk_match_q;
    logic [LOOP_ENTRIES-1:0] loop_inwin_ok_q, grab_loop_entry_q;
    logic [3:0]  loop_inwin_off_q[LOOP_ENTRIES];

    // 15: suppress pre-rotation/hold when confident loop predictor or spec_cond overrides
    // the grabbed branch to not-taken (loop takes priority over spec_cond).
    logic grabbed_loop_hit, grabbed_loop_nt, grabbed_spec_nt_only;
    assign grabbed_loop_hit     = |(grab_loop_entry_q & loop_active_q);
    assign grabbed_loop_nt      = |(grab_loop_entry_q & loop_active_q & ~loop_pred_taken_q);
    assign grabbed_spec_nt_only = |(grab_spec_entry_q & ~spec_pred_taken_q);
    assign grabbed_spec_nt      = grabbed_valid_q && (grabbed_loop_hit ? grabbed_loop_nt : grabbed_spec_nt_only);
    assign grabbed_valid = grabbed_valid_q && !grabbed_spec_nt;
    // 15: zero-bubble external taken-branch grab when IFBR already pre-rotated
    // `grabbed_target` (`hold_sequential == 1`) with valid marks & BTB records.
    // Keep 32-bit target/RET comparisons and static lane grab predicates isolated
    // AND free of late `input_ready` so `input_ready` only enters at the final
    // `lw_c*` / `cur_c*` / `lane_grab_hit` LUT (saves ~6 LUT levels on Cone 1).
    (* keep = "true" *) logic target_grab_match_k;
    (* keep = "true" *) logic [2:0] lane_grab_pre_k;
    assign target_grab_match_k = valid_q && grabbed_valid && !redirect_valid &&
        (fetch_window.pc == grabbed_target);
    assign target_grab_ready = target_grab_match_k && input_ready;
    always_comb begin : grab_target_eval
        logic g_ret_match;
        g_ret_match = ret_fast_valid && (grabbed_target == ret_fast_pc);
        for (int lane = 0; lane < 3; lane++) begin
            if (lane < DECODE_WIDTH) begin
                logic [5:0] g_bi;
                logic       g_is_ret;
                g_bi = 6'(window_head_offset_q) + 6'(offsets[lane] + views[lane].length - 5'd1);
                // Allow zero-bubble RET take_from_ifbr only when grabbed_target matches the
                // registered decode-order RSB top (guaranteed Stage-17 agreement, zero JEU flush).
                g_is_ret = !g_bi[5] && window_q.predictions[g_bi[4]].valid &&
                           (window_q.predictions[g_bi[4]].kind == 2'b01);
                lane_grab_pre_k[lane] = target_grab_match_k && !lane_inwin_ok[lane] &&
                    (!lane_spec_hit[lane] || lane_spec_grab_ok[lane]) && (!g_is_ret || g_ret_match) &&
                    ((offsets[lane] + views[lane].length) == grabbed_end_offset_q);
                lane_grab_hit[lane] = input_ready && lane_grab_pre_k[lane] && consume_taken_lane[lane] &&
                    (lane == 0 ? consume :
                     lane == 1 ? (consume_paired && !consume_taken_lane[0]) :
                                 (consume_tripled && !consume_taken_lane[0] && !consume_taken_lane[1]));
            end else begin
                lane_grab_pre_k[lane] = 1'b0;
                lane_grab_hit[lane]   = 1'b0;
            end
        end
        take_from_ifbr = |lane_grab_hit;
    end
    assign take_in_window = take_in_window_local || take_from_ifbr;
    assign target_grab_sync = grab_sync_arm_q && !grabbed_valid;

    assign primary_drains = consume_primary_length == views[0].length &&
        views[0].length == remaining_bytes;
    assign successor_drains = offsets[1] + views[1].length == complete_end_q;
    assign successor2_drains = offsets[2] + views[2].length == complete_end_q;
    assign drain_window = valid_q && consume && !take_in_window_local &&
        (consume_tripled ? successor2_drains : consume_paired ? successor_drains : primary_drains);

    // 15: Shannon-expand `load_window`, `valid_q`, `grabbed_valid_q`, and `cursor_q`
    // across `(consume, consume_paired, consume_tripled)` so late `full_decoder.advance_valid`
    // (`consume`) traverses only 1 single final LUT before `load_window_ce` and FF `/D` pins.
    (* keep = "true" *) logic lw_nc_k, lw_c0_k, lw_c1_k, lw_c2_k;
    (* keep = "true" *) logic val_nc_k, val_c0_k, val_c1_k, val_c2_k;
    (* keep = "true" *) logic gv_nc_k, gv_c0_k, gv_c1_k, gv_c2_k;
    (* keep = "true" *) logic [3:0] cur_nc_k, cur_c0_k, cur_c1_k, cur_c2_k;
    always_comb begin : shannon_window_ctrl
        logic [2:0] t_raw, g_raw;
        logic       tiw_c0, tiw_c1, tiw_c2;
        logic       ifbr_c0, ifbr_c1, ifbr_c2;
        logic       drw_c0, drw_c1, drw_c2;
        logic       lw_base, lw_redir, lw_seq_match;
        logic [3:0] off_c0, off_c1, off_c2;
        logic [4:0] end_c0, end_c1, end_c2;

        t_raw   = consume_taken_lane & lane_inwin_ok;
        g_raw   = lane_grab_pre_k & consume_taken_lane;
        tiw_c0  = valid_q && !redirect_valid && t_raw[0];
        tiw_c1  = valid_q && !redirect_valid && (t_raw[0] || ((DECODE_WIDTH >= 2) && t_raw[1]));
        tiw_c2  = valid_q && !redirect_valid && (t_raw[0] || ((DECODE_WIDTH >= 2) && t_raw[1]) || ((DECODE_WIDTH >= 3) && t_raw[2]));
        ifbr_c0 = g_raw[0];
        ifbr_c1 = g_raw[0] || ((DECODE_WIDTH >= 2) && !consume_taken_lane[0] && g_raw[1]);
        ifbr_c2 = g_raw[0] || ((DECODE_WIDTH >= 2) && !consume_taken_lane[0] &&
                  (g_raw[1] || ((DECODE_WIDTH >= 3) && !consume_taken_lane[1] && g_raw[2])));
        drw_c0  = valid_q && !tiw_c0 && primary_drains;
        drw_c1  = valid_q && !tiw_c1 && successor_drains;
        drw_c2  = valid_q && !tiw_c2 && successor2_drains;

        lw_base      = !clear && !redirect_valid && input_ready && enable;
        lw_redir     = !clear && redirect_valid && input_ready && enable && (fetch_window.pc == redirect_pc);
        lw_seq_match = !initialized_q || (fetch_window.pc == next_window_pc_q);
        lw_nc_k = lw_redir || (lw_base && !valid_q && lw_seq_match);
        lw_c0_k = lw_redir || (lw_base && (((!valid_q || drw_c0) && lw_seq_match) || ifbr_c0));
        lw_c1_k = lw_redir || (lw_base && (((!valid_q || drw_c1) && lw_seq_match) || ifbr_c1));
        lw_c2_k = lw_redir || (lw_base && (((!valid_q || drw_c2) && lw_seq_match) || ifbr_c2));

        off_c0 = lane_inwin_off[0];
        off_c1 = t_raw[0] ? lane_inwin_off[0] : lane_inwin_off[1];
        off_c2 = t_raw[0] ? lane_inwin_off[0] : (t_raw[1] ? lane_inwin_off[1] : lane_inwin_off[2]);
        end_c0 = {1'b0, cursor_q} + consume_primary_length;
        end_c1 = end_c0 + views[1].length;
        end_c2 = end_c1 + views[2].length;

        val_nc_k = lw_nc_k ? 1'b1 : (redirect_valid ? 1'b0 : valid_q);
        val_c0_k = lw_c0_k ? 1'b1 : (redirect_valid ? 1'b0 :
            ((!tiw_c0 && (drw_c0 || views[0].length == 5'd0 || consume_primary_length < views[0].length)) ? 1'b0 : valid_q));
        val_c1_k = lw_c1_k ? 1'b1 : (redirect_valid ? 1'b0 :
            ((!tiw_c1 && (drw_c1 || views[0].length == 5'd0 || (consume_primary_length + views[1].length) < views[0].length)) ? 1'b0 : valid_q));
        val_c2_k = lw_c2_k ? 1'b1 : (redirect_valid ? 1'b0 :
            ((!tiw_c2 && (drw_c2 || views[0].length == 5'd0 || (consume_primary_length + views[1].length + views[2].length) < views[0].length)) ? 1'b0 : valid_q));

        gv_nc_k = lw_nc_k ? input_grab_valid : (redirect_valid ? 1'b0 : grabbed_valid_q);
        gv_c0_k = lw_c0_k ? input_grab_valid :
            ((redirect_valid || (!tiw_c0 && (end_c0 >= grabbed_end_offset_q)) || (tiw_c0 && ({1'b0, off_c0} >= grabbed_end_offset_q))) ? 1'b0 : grabbed_valid_q);
        gv_c1_k = lw_c1_k ? input_grab_valid :
            ((redirect_valid || (!tiw_c1 && (end_c1 >= grabbed_end_offset_q)) || (tiw_c1 && ({1'b0, off_c1} >= grabbed_end_offset_q))) ? 1'b0 : grabbed_valid_q);
        gv_c2_k = lw_c2_k ? input_grab_valid :
            ((redirect_valid || (!tiw_c2 && (end_c2 >= grabbed_end_offset_q)) || (tiw_c2 && ({1'b0, off_c2} >= grabbed_end_offset_q))) ? 1'b0 : grabbed_valid_q);

        cur_nc_k = (redirect_valid || !valid_q) ? 4'd0 : cursor_q;
        cur_c0_k = (redirect_valid || !valid_q || (input_ready && ifbr_c0)) ? 4'd0 : (tiw_c0 ? off_c0 : (drw_c0 ? 4'd0 : 4'(end_c0)));
        cur_c1_k = (redirect_valid || !valid_q || (input_ready && ifbr_c1)) ? 4'd0 : (tiw_c1 ? off_c1 : (drw_c1 ? 4'd0 : 4'(end_c1)));
        cur_c2_k = (redirect_valid || !valid_q || (input_ready && ifbr_c2)) ? 4'd0 : (tiw_c2 ? off_c2 : (drw_c2 ? 4'd0 : 4'(end_c2)));
    end

    assign load_window = !consume ? lw_nc_k :
        (DECODE_WIDTH >= 3 && consume_tripled) ? lw_c2_k :
        (DECODE_WIDTH >= 2 && consume_paired)  ? lw_c1_k : lw_c0_k;

    // Register the request at window capture. Same-cycle drain/refill remains
    // local; decode -> consume -> load_window must not propagate back into
    // IFU request selection. The held request retries until IFU presents its
    // matching window and survives a redirect masking the capture edge.
    assign fetch_request_valid = !clear && initialized_q && fetch_window.pc != next_window_pc_q;
    assign fetch_cursor_valid = advance_pending_q;
    assign fetch_request_pc = next_window_pc_q;

    function automatic logic [1:0] spec_sat2(input logic [1:0] st, input logic t);
        if (t && st != 2'b11) return st + 2'b01;
        if (!t && st != 2'b00) return st - 2'b01;
        return st;
    endfunction

    // 14L: precompute in-window rewind eligibility for registered BTB/spec targets
    // against incoming `fetch_window` and current `window_q` (off the late `load_window` cone).
    // Require exact 32-bit `target == base + off4` (no 16-bit wraparound) so
    // `window_q.pc + cursor_q` always equals `prediction.target` in V86/P16/RM/PM32.
    // 14L: evaluate `32'(target - base) < complete_end` using a single shared
    // 28-bit `base[31:4] + 1` incrementer + 4-bit low nibble subtractor (eliminating
    // 14 separate 32-bit CARRY8 subtractors while staying 100% bit-exact).
    function automatic void eval_inwin_target(
        input  logic [31:0]                  target,
        input  logic [31:0]                  base,
        input  logic [27:0]                  base_hi_p1,
        input  logic [4:0]                   limit_end,
        input  logic                         is_code32,
        input  instruction_byte_mark_t [15:0] marks,
        output logic [3:0]                   off4_out,
        output logic                         ok_out
    );
        logic [4:0] sub4;
        logic       hi_ok;
        sub4     = {1'b0, target[3:0]} - {1'b0, base[3:0]};
        hi_ok    = sub4[4] ? (target[31:4] == base_hi_p1) : (target[31:4] == base[31:4]);
        off4_out = sub4[3:0];
        ok_out   = hi_ok && ({1'b0, sub4[3:0]} < limit_end) &&
                   (is_code32 || (base[31:16] == 16'd0 && target[31:16] == 16'd0)) &&
                   marks[sub4[3:0]].start;
    endfunction

    // 33 -> 15: 1-cycle pipeline register on JEU predictor training inputs (while keeping
    // `clear`, `rsb_restore`, `ghr_restore_val` immediate), severing the cross-die
    // `ieu -> id_input_buffer` training cone and sharing 4x28b `pt_pc_q` match comparators.
    logic        pt_valid_q, pt_cond_q, pt_taken_q, pt_misp_q, pt_resync_q, pt_resync_nonrsb_q;
    (* extract_reset = "no" *) logic [31:0] pt_pc_q, pt_target_q;
    always_ff @(posedge clk) begin : predictor_train_pipe
        if (!reset_n || predictor_clear) begin
            pt_valid_q         <= 1'b0;
            pt_cond_q          <= 1'b0;
            pt_taken_q         <= 1'b0;
            pt_misp_q          <= 1'b0;
            pt_resync_q        <= 1'b0;
            pt_resync_nonrsb_q <= 1'b0;
`ifndef SYNTHESIS
            pt_pc_q            <= 32'd0;
            pt_target_q        <= 32'd0;
`endif
        end else begin
            pt_valid_q         <= predictor_train;
            pt_cond_q          <= predictor_conditional;
            pt_taken_q         <= predictor_taken;
            pt_misp_q          <= predictor_mispredict;
            pt_resync_q        <= clear || rsb_restore;
            pt_resync_nonrsb_q <= clear && !rsb_restore;
            if (predictor_train) begin
                pt_pc_q     <= predictor_pc;
                pt_target_q <= predictor_target;
            end
        end
    end

    logic [1:0]  f_btb_inwin_ok;
    logic [3:0]  f_btb_inwin_off[2];
    logic [SPEC_COND_ENTRIES-1:0] f_spec_inwin_ok;
    logic [3:0]  f_spec_inwin_off[SPEC_COND_ENTRIES];
    logic [LOOP_ENTRIES-1:0] f_loop_inwin_ok;
    logic [3:0]  f_loop_inwin_off[LOOP_ENTRIES];
    logic        t_cur_inwin_ok, t_inc_inwin_ok;
    logic [3:0]  t_cur_inwin_off, t_inc_inwin_off;
    always_comb begin : precompute_inwin_targets
        logic [27:0] f_pc_hi_p1, w_pc_hi_p1;
        f_pc_hi_p1 = fetch_window.pc[31:4] + 28'd1;
        w_pc_hi_p1 = window_q.pc[31:4]     + 28'd1;
        for (int blk = 0; blk < 2; blk++) begin
            eval_inwin_target(fetch_window.predictions[blk].target, fetch_window.pc, f_pc_hi_p1,
                incoming_complete_end, code32, fetch_window.marks, f_btb_inwin_off[blk], f_btb_inwin_ok[blk]);
        end
        for (int e = 0; e < SPEC_COND_ENTRIES; e++) begin
            if (SPEC_COND_EN) begin
                eval_inwin_target(spec_target_q[e], fetch_window.pc, f_pc_hi_p1,
                    incoming_complete_end, code32, fetch_window.marks, f_spec_inwin_off[e], f_spec_inwin_ok[e]);
            end else begin
                f_spec_inwin_off[e] = 4'd0;
                f_spec_inwin_ok[e]  = 1'b0;
            end
        end
        for (int e = 0; e < LOOP_ENTRIES; e++) begin
            if (LOOP_PRED_EN) begin
                eval_inwin_target(loop_target_q[e], fetch_window.pc, f_pc_hi_p1,
                    incoming_complete_end, code32, fetch_window.marks, f_loop_inwin_off[e], f_loop_inwin_ok[e]);
            end else begin
                f_loop_inwin_off[e] = 4'd0;
                f_loop_inwin_ok[e]  = 1'b0;
            end
        end
        if (SPEC_COND_EN || LOOP_PRED_EN) begin
            eval_inwin_target(pt_target_q, window_q.pc, w_pc_hi_p1,
                complete_end_q, code32, window_q.marks, t_cur_inwin_off, t_cur_inwin_ok);
            eval_inwin_target(pt_target_q, fetch_window.pc, f_pc_hi_p1,
                incoming_complete_end, code32, fetch_window.marks, t_inc_inwin_off, t_inc_inwin_ok);
        end else begin
            t_cur_inwin_off = 4'd0;
            t_cur_inwin_ok  = 1'b0;
            t_inc_inwin_off = 4'd0;
            t_inc_inwin_ok  = 1'b0;
        end
    end

    // 14L/15: shared 2x28b comparators for pipelined `pt_pc_q` against incoming/held
    // window block bases (replaces 24x28b `*_h_match_k` comparators across spec+loop).
    logic [1:0] pt_f_blk_match, pt_h_blk_match;
    logic       pt_f_gmatch, pt_h_gmatch;
    always_comb begin : shared_pt_blk_cmp
        logic [5:0] f_gbi, h_gbi;
        f_gbi = 6'(fetch_head_offset) + 6'(input_grab_end_offset) - 6'd1;
        h_gbi = 6'(window_head_offset_q) + 6'(grabbed_end_offset_q) - 6'd1;
        for (int blk = 0; blk < 2; blk++) begin
            pt_f_blk_match[blk] = prediction_enabled && fetch_window.predictions[blk].valid &&
                (pt_pc_q[31:4] == fetch_window.predictions[blk].linear_base[31:4]);
            pt_h_blk_match[blk] = prediction_enabled && window_q.predictions[blk].valid &&
                (pt_pc_q[31:4] == window_q.predictions[blk].linear_base[31:4]);
        end
        pt_f_gmatch = !f_gbi[5] && pt_f_blk_match[f_gbi[4]] && (pt_pc_q[3:0] == f_gbi[3:0]);
        pt_h_gmatch = !h_gbi[5] && pt_h_blk_match[h_gbi[4]] && (pt_pc_q[3:0] == h_gbi[3:0]);
    end

    // 15: precompute per-lane speculative-BHR and loop entry matches in parallel with
    // simple-decoder eligibility so late `consume` only gates a 3-way 1-bit select.
    logic [SPEC_COND_ENTRIES-1:0] lane_cond_match[3];
    logic [LOOP_ENTRIES-1:0]      lane_loop_match[3];
    always_comb begin : precompute_lane_cond_match
        for (int ln = 0; ln < 3; ln++) begin
            if (ln < DECODE_WIDTH && (SPEC_COND_EN || LOOP_PRED_EN)) begin
                logic [4:0] ln_blk_idx;
                ln_blk_idx = byte_end_bi_q[offsets[ln][3:0]];
                for (int e = 0; e < SPEC_COND_ENTRIES; e++) begin
                    lane_cond_match[ln][e] = SPEC_COND_EN && !offsets[ln][4] && views[ln].complete &&
                        spec_blk_match_q[ln_blk_idx[4]][e] &&
                        (spec_pc_q[e][3:0] == ln_blk_idx[3:0]);
                end
                for (int e = 0; e < LOOP_ENTRIES; e++) begin
                    lane_loop_match[ln][e] = LOOP_PRED_EN && !offsets[ln][4] && views[ln].complete &&
                        loop_blk_match_q[ln_blk_idx[4]][e] &&
                        (loop_pc_q[e][3:0] == ln_blk_idx[3:0]);
                end
            end else begin
                lane_cond_match[ln] = '0;
                lane_loop_match[ln] = '0;
            end
        end
    end

    (* keep = "true" *) logic [1:0][SPEC_COND_ENTRIES-1:0] spec_f_match_k;
    (* keep = "true" *) logic [SPEC_COND_ENTRIES-1:0]      spec_f_gmatch_k;
    (* keep = "true" *) logic [1:0][LOOP_ENTRIES-1:0]      loop_f_match_k;
    (* keep = "true" *) logic [LOOP_ENTRIES-1:0]           loop_f_gmatch_k;

    // 14L/15/33: train architectural BHR/pattern on pipelined JEU resolve, shift speculative BHR
    // on Stage-15 conditional branch acceptance, resync on recovery, clear valid on SMC/CS change,
    // and maintain block-line matches via shared 2x28b `pt_*_blk_match` comparators.
    if (SPEC_COND_EN) begin : gen_spec_cond
    always_comb begin : spec_match_pre_k
        logic [5:0] f_gbi;
        f_gbi = 6'(fetch_head_offset) + 6'(input_grab_end_offset) - 6'd1;
        for (int blk = 0; blk < 2; blk++) begin
            for (int e = 0; e < SPEC_COND_ENTRIES; e++) begin
                spec_f_match_k[blk][e] = prediction_enabled && spec_valid_q[e] &&
                    fetch_window.predictions[blk].valid &&
                    (spec_pc_q[e][31:4] == fetch_window.predictions[blk].linear_base[31:4]);
            end
        end
        for (int e = 0; e < SPEC_COND_ENTRIES; e++) begin
            spec_f_gmatch_k[e] = !f_gbi[5] && spec_f_match_k[f_gbi[4]][e] && (spec_pc_q[e][3:0] == f_gbi[3:0]);
        end
    end
    always_ff @(posedge clk) begin : spec_cond_owner
        logic [SPEC_COND_ENTRIES-1:0] next_valid;
        logic [31:0] next_pc[SPEC_COND_ENTRIES];
        logic [3:0]  next_arch[SPEC_COND_ENTRIES];
        logic [3:0]  next_bhr[SPEC_COND_ENTRIES];
        logic [31:0] next_pat[SPEC_COND_ENTRIES];
        logic        t_hit, t_do_alloc, do_resync;
        logic [1:0]  t_way;
        logic [5:0]  cond_blk_idx;
        t_hit = 1'b0;
        t_way = spec_repl_q;
        cond_blk_idx = 6'(window_head_offset_q) + 6'(consume_cond_end_index);
        next_valid = spec_valid_q;
        for (int e = SPEC_COND_ENTRIES - 1; e >= 0; e--) begin
            next_pc[e]   = spec_pc_q[e];
            next_arch[e] = spec_arch_bhr_q[e];
            next_bhr[e]  = spec_bhr_q[e];
            next_pat[e]  = spec_pat_q[e];
            if (!spec_valid_q[e]) t_way = 2'(e);
        end
        for (int e = 0; e < SPEC_COND_ENTRIES; e++) begin
            if (spec_valid_q[e] && spec_pc_q[e] == pt_pc_q) begin
                t_hit = 1'b1;
                t_way = 2'(e);
            end
        end
        t_do_alloc = !t_hit && (pt_taken_q || pt_misp_q);
        do_resync  = clear || rsb_restore || pt_resync_q;

        if (!reset_n || predictor_clear) begin
            spec_valid_q      <= '0;
            spec_repl_q       <= 2'd0;
            spec_pred_taken_q <= '0;
            spec_blk_match_q  <= '0;
            spec_inwin_ok_q   <= '0;
            grab_spec_entry_q <= '0;
`ifndef SYNTHESIS
            for (int e = 0; e < SPEC_COND_ENTRIES; e++) begin
                spec_pc_q[e]        <= 32'd0;
                spec_target_q[e]    <= 32'd0;
                spec_arch_bhr_q[e]  <= 4'd0;
                spec_bhr_q[e]       <= 4'd0;
                spec_pat_q[e]       <= 32'haaaa_aaaa;
                spec_inwin_off_q[e] <= 4'd0;
            end
`endif
        end else begin
            if (pt_valid_q && pt_cond_q) begin
                if (t_hit) begin
                    logic [1:0] old_st;
                    old_st = spec_pat_q[t_way][spec_arch_bhr_q[t_way] * 2 +: 2];
                    next_pat[t_way][spec_arch_bhr_q[t_way] * 2 +: 2] = spec_sat2(old_st, pt_taken_q);
                    next_arch[t_way] = {spec_arch_bhr_q[t_way][2:0], pt_taken_q};
                    spec_target_q[t_way] <= pt_target_q;
                end else if (t_do_alloc) begin
                    next_valid[t_way]      = 1'b1;
                    next_pc[t_way]         = pt_pc_q;
                    next_arch[t_way]       = {3'b0, pt_taken_q};
                    next_bhr[t_way]        = {3'b0, pt_taken_q};
                    next_pat[t_way]        = 32'haaaa_aaa9;
                    next_pat[t_way][1:0]   = spec_sat2(2'b01, pt_taken_q);
                    spec_target_q[t_way]  <= pt_target_q;
                    spec_repl_q           <= t_way + 2'd1;
                end
            end
            spec_valid_q <= next_valid;
            for (int e = 0; e < SPEC_COND_ENTRIES; e++) begin
                logic is_tw, is_alloc_w, shift_en, pred_stay, pred_s0, pred_s1, pred_run, pred_resync;
                logic [3:0] bhr_run;
                is_tw      = pt_valid_q && pt_cond_q && (t_hit || t_do_alloc) && (t_way == 2'(e));
                is_alloc_w = pt_valid_q && pt_cond_q && t_do_alloc && (t_way == 2'(e));
                shift_en = valid_q && consume && !redirect_valid && !is_alloc_w &&
                    (consume_cond_use_lane ?
                        ((consume_cond_lane[0] && lane_cond_match[0][e]) ||
                         (consume_cond_lane[1] && lane_cond_match[1][e]) ||
                         (consume_cond_lane[2] && lane_cond_match[2][e])) :
                        (consume_cond_valid && !cond_blk_idx[5] &&
                         spec_blk_match_q[cond_blk_idx[4]][e] && spec_pc_q[e][3:0] == cond_blk_idx[3:0]));
                bhr_run = shift_en ? {next_bhr[e][2:0], consume_cond_taken} : next_bhr[e];
                pred_stay   = next_pat[e][next_bhr[e] * 2 + 1];
                pred_s0     = next_pat[e][{next_bhr[e][2:0], 1'b0} * 2 + 1];
                pred_s1     = next_pat[e][{next_bhr[e][2:0], 1'b1} * 2 + 1];
                pred_run    = shift_en ? (consume_cond_taken ? pred_s1 : pred_s0) : pred_stay;
                pred_resync = next_pat[e][next_arch[e] * 2 + 1];
                spec_pc_q[e]         <= next_pc[e];
                spec_arch_bhr_q[e]   <= next_arch[e];
                spec_bhr_q[e]        <= do_resync ? next_arch[e] : bhr_run;
                spec_pat_q[e]        <= next_pat[e];
                spec_pred_taken_q[e] <= do_resync ? pred_resync : pred_run;
                spec_inwin_ok_q[e]   <= load_window ? (is_tw ? t_inc_inwin_ok  : f_spec_inwin_ok[e])
                                                    : (is_tw ? t_cur_inwin_ok  : spec_inwin_ok_q[e]);
                spec_inwin_off_q[e]  <= load_window ? (is_tw ? t_inc_inwin_off : f_spec_inwin_off[e])
                                                    : (is_tw ? t_cur_inwin_off : spec_inwin_off_q[e]);
                for (int blk = 0; blk < 2; blk++) begin
                    spec_blk_match_q[blk][e] <= load_window ?
                        (is_alloc_w ? pt_f_blk_match[blk] : spec_f_match_k[blk][e]) :
                        (!prediction_enabled ? 1'b0 : (is_alloc_w ? pt_h_blk_match[blk] : spec_blk_match_q[blk][e]));
                end
                grab_spec_entry_q[e] <= load_window ?
                    (is_alloc_w ? pt_f_gmatch : spec_f_gmatch_k[e]) :
                    (!prediction_enabled ? 1'b0 : (is_alloc_w ? pt_h_gmatch : grab_spec_entry_q[e]));
            end
        end
    end
    end else begin : no_spec_cond
        assign spec_f_match_k    = '0;
        assign spec_f_gmatch_k   = '0;
        assign spec_valid_q      = '0;
        assign spec_repl_q       = 2'd0;
        assign spec_pred_taken_q = '0;
        assign spec_blk_match_q  = '0;
        assign spec_inwin_ok_q   = '0;
        assign grab_spec_entry_q = '0;
        for (genvar e = 0; e < SPEC_COND_ENTRIES; e++) begin : zero_spec
            assign spec_pc_q[e]        = 32'd0;
            assign spec_target_q[e]    = 32'd0;
            assign spec_arch_bhr_q[e]  = 4'd0;
            assign spec_bhr_q[e]       = 4'd0;
            assign spec_pat_q[e]       = 32'd0;
            assign spec_inwin_off_q[e] = 4'd0;
        end
    end

    // 14L/15/33: maintain 11-bit architectural/speculative GHR (for BRAM Gshare/Tournament).
    if (GSHARE_EN) begin : gen_ghr
        always_ff @(posedge clk) begin : ghr_owner
            if (!reset_n || predictor_clear) begin
                spec_ghr_q <= 11'd0;
                arch_ghr_q <= 11'd0;
            end else begin
                logic [10:0] next_arch_ghr;
                logic        cond_any_shift;
                next_arch_ghr = (pt_valid_q && pt_cond_q) ?
                    {arch_ghr_q[9:0], pt_taken_q} : arch_ghr_q;
                arch_ghr_q <= next_arch_ghr;
                cond_any_shift = valid_q && consume && !redirect_valid &&
                    (consume_cond_use_lane ? (|consume_cond_lane) : consume_cond_valid);
                if (rsb_restore)
                    spec_ghr_q <= ghr_restore_val;
                else if (clear || pt_resync_nonrsb_q)
                    spec_ghr_q <= next_arch_ghr;
                else if (cond_any_shift)
                    spec_ghr_q <= {spec_ghr_q[9:0], consume_cond_taken};
            end
        end
    end else begin : no_ghr
        assign spec_ghr_q = 11'd0;
        assign arch_ghr_q = 11'd0;
    end

    // 14L/15/33: 8-entry constant-trip-count Loop Predictor with exact checkpoint recovery.
    if (LOOP_PRED_EN) begin : gen_loop_pred
        always_comb begin : loop_match_pre_k
            logic [5:0] f_gbi;
            f_gbi = 6'(fetch_head_offset) + 6'(input_grab_end_offset) - 6'd1;
            for (int blk = 0; blk < 2; blk++) begin
                for (int e = 0; e < LOOP_ENTRIES; e++) begin
                    loop_f_match_k[blk][e] = prediction_enabled && loop_valid_q[e] &&
                        fetch_window.predictions[blk].valid &&
                        (loop_pc_q[e][31:4] == fetch_window.predictions[blk].linear_base[31:4]);
                end
            end
            for (int e = 0; e < LOOP_ENTRIES; e++) begin
                loop_f_gmatch_k[e] = !f_gbi[5] && loop_f_match_k[f_gbi[4]][e] && (loop_pc_q[e][3:0] == f_gbi[3:0]);
            end
        end
        always_ff @(posedge clk) begin : loop_pred_owner
            logic [LOOP_ENTRIES-1:0] next_valid, next_dir;
            logic [31:0] next_pc[LOOP_ENTRIES];
            logic [9:0]  next_trip[LOOP_ENTRIES];
            logic [9:0]  next_arch[LOOP_ENTRIES];
            logic [9:0]  next_spec[LOOP_ENTRIES];
            logic [1:0]  next_conf[LOOP_ENTRIES];
            logic        t_hit, t_do_alloc, do_resync;
            logic [2:0]  t_way;
            logic [5:0]  cond_blk_idx;

            cond_blk_idx = 6'(window_head_offset_q) + 6'(consume_cond_end_index);
            t_hit = 1'b0;
            t_way = loop_repl_q;
            next_valid = loop_valid_q;
            next_dir   = loop_dir_q;
            for (int e = LOOP_ENTRIES - 1; e >= 0; e--) begin
                next_pc[e]   = loop_pc_q[e];
                next_trip[e] = loop_trip_q[e];
                next_arch[e] = loop_arch_cnt_q[e];
                next_spec[e] = loop_spec_cnt_q[e];
                next_conf[e] = loop_conf_q[e];
                if (loop_valid_q[e] && loop_conf_q[e] == 2'd0) t_way = 3'(e);
            end
            for (int e = LOOP_ENTRIES - 1; e >= 0; e--) begin
                if (!loop_valid_q[e]) t_way = 3'(e);
            end
            for (int e = 0; e < LOOP_ENTRIES; e++) begin
                if (loop_valid_q[e] && loop_pc_q[e] == pt_pc_q) begin
                    t_hit = 1'b1;
                    t_way = 3'(e);
                end
            end
            t_do_alloc = !t_hit && (pt_taken_q || pt_misp_q) &&
                         (!loop_valid_q[t_way] || loop_conf_q[t_way] < 2'd2);
            do_resync  = clear || rsb_restore || pt_resync_q;

            if (!reset_n || predictor_clear) begin
                loop_valid_q      <= '0;
                loop_dir_q        <= '0;
                loop_repl_q       <= 3'd0;
                loop_active_q     <= '0;
                loop_pred_taken_q <= '0;
                loop_blk_match_q  <= '0;
                loop_inwin_ok_q   <= '0;
                grab_loop_entry_q <= '0;
`ifndef SYNTHESIS
                for (int e = 0; e < LOOP_ENTRIES; e++) begin
                    loop_pc_q[e]        <= 32'd0;
                    loop_target_q[e]    <= 32'd0;
                    loop_trip_q[e]      <= 10'd0;
                    loop_arch_cnt_q[e]  <= 10'd0;
                    loop_spec_cnt_q[e]  <= 10'd0;
                    loop_conf_q[e]      <= 2'd0;
                    loop_inwin_off_q[e] <= 4'd0;
                end
`endif
            end else begin
                if (pt_valid_q && pt_cond_q) begin
                    if (t_hit) begin
                        loop_target_q[t_way] <= pt_target_q;
                        if (pt_taken_q == loop_dir_q[t_way]) begin
                            if (loop_arch_cnt_q[t_way] == 10'd1023 ||
                                (loop_conf_q[t_way] >= 2'd2 && loop_arch_cnt_q[t_way] >= loop_trip_q[t_way])) begin
                                next_conf[t_way] = 2'd0;
                            end
                            next_arch[t_way] = (loop_arch_cnt_q[t_way] == 10'd1023) ?
                                10'd1023 : (loop_arch_cnt_q[t_way] + 10'd1);
                        end else begin
                            if (loop_arch_cnt_q[t_way] >= 10'd2 && loop_arch_cnt_q[t_way] < 10'd1023) begin
                                if (loop_arch_cnt_q[t_way] == loop_trip_q[t_way]) begin
                                    next_conf[t_way] = (loop_conf_q[t_way] == 2'd3) ?
                                        2'd3 : (loop_conf_q[t_way] + 2'd1);
                                end else begin
                                    next_trip[t_way] = loop_arch_cnt_q[t_way];
                                    next_conf[t_way] = 2'd1;
                                end
                                next_arch[t_way] = 10'd0;
                            end else if (loop_arch_cnt_q[t_way] == 10'd0 && loop_conf_q[t_way] == 2'd0) begin
                                next_dir[t_way]  = pt_taken_q;
                                next_arch[t_way] = 10'd1;
                            end else begin
                                next_conf[t_way] = 2'd0;
                                next_trip[t_way] = 10'd0;
                                next_arch[t_way] = 10'd0;
                            end
                        end
                    end else if (t_do_alloc) begin
                        next_valid[t_way]    = 1'b1;
                        next_pc[t_way]       = pt_pc_q;
                        next_dir[t_way]      = pt_taken_q;
                        next_trip[t_way]     = 10'd0;
                        next_arch[t_way]     = 10'd1;
                        next_spec[t_way]     = 10'd1;
                        next_conf[t_way]     = 2'd0;
                        loop_target_q[t_way] <= pt_target_q;
                        loop_repl_q          <= t_way + 3'd1;
                    end
                end
                loop_valid_q <= next_valid;
                loop_dir_q   <= next_dir;
                for (int e = 0; e < LOOP_ENTRIES; e++) begin
                    logic is_tw, is_alloc_w, l_shift_en;
                    logic [9:0] spec_run, spec_final;
                    is_tw      = pt_valid_q && pt_cond_q && (t_hit || t_do_alloc) && (t_way == 3'(e));
                    is_alloc_w = pt_valid_q && pt_cond_q && t_do_alloc && (t_way == 3'(e));
                    l_shift_en = valid_q && consume && !redirect_valid && !is_alloc_w &&
                        (consume_cond_use_lane ?
                            ((consume_cond_lane[0] && lane_loop_match[0][e]) ||
                             (consume_cond_lane[1] && lane_loop_match[1][e]) ||
                             (consume_cond_lane[2] && lane_loop_match[2][e])) :
                            (consume_cond_valid && !cond_blk_idx[5] &&
                             loop_blk_match_q[cond_blk_idx[4]][e] && loop_pc_q[e][3:0] == cond_blk_idx[3:0]));
                    if (l_shift_en) begin
                        spec_run = (consume_cond_taken == next_dir[e]) ?
                            ((next_spec[e] == 10'd1023) ? 10'd1023 : (next_spec[e] + 10'd1)) : 10'd0;
                    end else begin
                        spec_run = next_spec[e];
                    end
                    spec_final = do_resync ? next_arch[e] : spec_run;
                    loop_pc_q[e]         <= next_pc[e];
                    loop_trip_q[e]       <= next_trip[e];
                    loop_arch_cnt_q[e]   <= next_arch[e];
                    loop_spec_cnt_q[e]   <= spec_final;
                    loop_conf_q[e]       <= next_conf[e];
                    loop_active_q[e]     <= next_valid[e] && (next_conf[e] >= 2'd2);
                    loop_pred_taken_q[e] <= (spec_final == next_trip[e]) ? !next_dir[e] : next_dir[e];
                    loop_inwin_ok_q[e]   <= load_window ? (is_tw ? t_inc_inwin_ok  : f_loop_inwin_ok[e])
                                                        : (is_tw ? t_cur_inwin_ok  : loop_inwin_ok_q[e]);
                    loop_inwin_off_q[e]  <= load_window ? (is_tw ? t_inc_inwin_off : f_loop_inwin_off[e])
                                                        : (is_tw ? t_cur_inwin_off : loop_inwin_off_q[e]);
                    for (int blk = 0; blk < 2; blk++) begin
                        loop_blk_match_q[blk][e] <= load_window ?
                            (is_alloc_w ? pt_f_blk_match[blk] : loop_f_match_k[blk][e]) :
                            (!prediction_enabled ? 1'b0 : (is_alloc_w ? pt_h_blk_match[blk] : loop_blk_match_q[blk][e]));
                    end
                    grab_loop_entry_q[e] <= load_window ?
                        (is_alloc_w ? pt_f_gmatch : loop_f_gmatch_k[e]) :
                        (!prediction_enabled ? 1'b0 : (is_alloc_w ? pt_h_gmatch : grab_loop_entry_q[e]));
                end
            end
        end
    end else begin : no_loop_pred
        assign loop_f_match_k    = '0;
        assign loop_f_gmatch_k   = '0;
        assign loop_valid_q      = '0;
        assign loop_dir_q        = '0;
        assign loop_repl_q       = 3'd0;
        assign loop_active_q     = '0;
        assign loop_pred_taken_q = '0;
        assign loop_blk_match_q  = '0;
        assign loop_inwin_ok_q   = '0;
        assign grab_loop_entry_q = '0;
        assign loop_pc_q         = '{default: 32'd0};
        assign loop_target_q     = '{default: 32'd0};
        assign loop_trip_q       = '{default: 10'd0};
        assign loop_arch_cnt_q   = '{default: 10'd0};
        assign loop_spec_cnt_q   = '{default: 10'd0};
        assign loop_conf_q       = '{default: 2'd0};
        assign loop_inwin_off_q  = '{default: 4'd0};
    end

    (* direct_enable = "yes", max_fanout = 48 *) logic load_window_ce;
    assign load_window_ce = load_window;

    // 14L: precompute per-block prefetch-hint limit, cursor-relative end offset, & taken predicates
    // at window load so `window_q.count` and `window_head_offset_q + cursor_q` stay off Stage-15 -> ISB.
    logic [1:0] hint_blk_le_limit_q, hint_blk_ret_defer_q, hint_blk_taken_const_q;
    logic [1:0] hint_blk_rel_ok_q;
    logic [4:0] hint_blk_rel_end_q[2];
    logic [1:0] f_hint_blk_le_limit, f_hint_blk_ret_defer, f_hint_blk_taken_const;
    logic [1:0] f_hint_blk_rel_ok;
    logic [4:0] f_hint_blk_rel_end[2];
    always_comb begin : precompute_hint_blocks
        logic [5:0] f_branch_idx, f_rel;
        logic       le_when_any;
        for (int blk = 0; blk < 2; blk++) begin
            f_branch_idx = 6'(blk * 16) + 6'(fetch_window.predictions[blk].end_offset);
            f_rel = f_branch_idx - 6'(fetch_head_offset);
            f_hint_blk_rel_ok[blk]  = (f_branch_idx >= 6'(fetch_head_offset));
            f_hint_blk_rel_end[blk] = f_rel[4:0];
            // Evaluate `f_branch_idx <= f_limit_idx` directly via `f_in_range[f_rel[3:0]]`
            // (16:1 MUXF8 + 1 LUT) instead of `last_complete -> incoming_complete_end -> +head-1 -> <=`.
            le_when_any = !f_hint_blk_rel_ok[blk] || (!f_rel[4] && f_in_range[f_rel[3:0]]);
            f_hint_blk_le_limit[blk] = fetch_window.predictions[blk].valid &&
                ((|any_last_quad) ? le_when_any : (f_branch_idx == 6'd0));
            f_hint_blk_ret_defer[blk] = (fetch_window.predictions[blk].kind == 2'b01) &&
                !fetch_window.predictions[blk].taken &&
                !fetch_window.predictions[blk].rsb_spec_applied;
            f_hint_blk_taken_const[blk] = fetch_window.predictions[blk].taken;
        end
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !clear && load_window_ce) begin
        logic [5:0] ref_limit_idx, ref_branch_idx;
        ref_limit_idx = incoming_complete_end == 5'd0 ? 6'd0 :
            6'(fetch_head_offset) + 6'(incoming_complete_end) - 6'd1;
        for (int blk = 0; blk < 2; blk++) begin
            ref_branch_idx = 6'(blk * 16) + 6'(fetch_window.predictions[blk].end_offset);
            assert (f_hint_blk_le_limit[blk] ===
                    (fetch_window.predictions[blk].valid && (ref_branch_idx <= ref_limit_idx)))
                else $fatal(1, "id_input_buffer f_hint_blk_le_limit[%0d] mismatch", blk);
        end
    end
`endif

    // 14L: capture pre-evaluated BTB in-window target and prefetch-hint flags alongside window_q payload.
    always_ff @(posedge clk) begin : btb_inwin_owner
        if (!reset_n) begin
            btb_inwin_ok_q <= '0;
            for (int blk = 0; blk < 2; blk++) begin
                btb_inwin_off_q[blk]    <= 4'd0;
                hint_blk_rel_end_q[blk] <= 5'd0;
            end
            hint_blk_le_limit_q    <= '0;
            hint_blk_rel_ok_q      <= '0;
            hint_blk_ret_defer_q   <= '0;
            hint_blk_taken_const_q <= '0;
        end else if (load_window_ce) begin
            btb_inwin_ok_q <= f_btb_inwin_ok;
            for (int blk = 0; blk < 2; blk++) begin
                btb_inwin_off_q[blk]    <= f_btb_inwin_off[blk];
                hint_blk_rel_end_q[blk] <= f_hint_blk_rel_end[blk];
            end
            hint_blk_le_limit_q    <= f_hint_blk_le_limit;
            hint_blk_rel_ok_q      <= f_hint_blk_rel_ok;
            hint_blk_ret_defer_q   <= f_hint_blk_ret_defer;
            hint_blk_taken_const_q <= f_hint_blk_taken_const;
        end
    end

    // Which stage-12 lookup covers a byte, and its offset within that block,
    // follow from the byte's position in the retained window: the two block
    // results accompany the window's two 16-byte halves in fetch order, and
    // `input_ready` refuses a spanning window whose second block is missing.
    // Selecting by position keeps the decode cursor out of linear-address
    // arithmetic. Matching `linear_base` instead placed three serial 32-bit
    // adds -- steered view PC, instruction end, segment base -- in the
    // cursor -> IFU prediction cone, twelve of the sixteen CARRY8 on the
    // `v11-target-yield` worst path.
    function automatic btb_prediction_t prediction_at_block_idx(input logic [4:0] block_index);
        btb_prediction_t result;
        logic       loop_hit, spec_hit;
        result = '0;
        loop_hit = 1'b0;
        spec_hit = 1'b0;
        result.restore_ghr = spec_ghr_q;
        if (window_q.predictions[block_index[4]].valid) begin
            result.train_ghr = window_q.predictions[block_index[4]].ghr;
            for (int e = 0; e < LOOP_ENTRIES; e++) begin
                if (loop_active_q[e] && loop_blk_match_q[block_index[4]][e] &&
                        loop_pc_q[e][3:0] == block_index[3:0]) begin
                    loop_hit = 1'b1;
                    result.valid = 1'b1;
                    result.end_offset = block_index[3:0];
                    result.taken = loop_pred_taken_q[e];
                    result.rsb_spec_applied = 1'b0;
                    result.target = loop_target_q[e];
                end
            end
            if (!loop_hit) begin
                for (int e = 0; e < SPEC_COND_ENTRIES; e++) begin
                    if (spec_blk_match_q[block_index[4]][e] && spec_pc_q[e][3:0] == block_index[3:0]) begin
                        spec_hit = 1'b1;
                        result.valid = 1'b1;
                        result.end_offset = block_index[3:0];
                        result.taken = spec_pred_taken_q[e];
                        result.rsb_spec_applied = 1'b0;
                        result.target = spec_target_q[e];
                    end
                end
            end
            if (!loop_hit && !spec_hit && window_q.predictions[block_index[4]].hit_marks[block_index[3:0]]) begin
                result.valid = 1;
                result.end_offset = block_index[3:0];
                if (window_q.predictions[block_index[4]].kind == 2'b01 &&
                        !window_q.predictions[block_index[4]].taken &&
                        !window_q.predictions[block_index[4]].rsb_spec_applied &&
                        window_q.predictions[block_index[4]].end_offset == block_index[3:0]) begin
                    result.taken = return_pin_valid;
                    result.rsb_spec_applied = 1'b0;
                    result.target = return_pin_pc;
                end else if (window_q.predictions[block_index[4]].taken &&
                        window_q.predictions[block_index[4]].end_offset == block_index[3:0]) begin
                    result.taken = 1;
                    result.rsb_spec_applied = window_q.predictions[block_index[4]].rsb_spec_applied;
                    result.target = window_q.predictions[block_index[4]].target;
                end
            end
        end
        return result;
    endfunction

    // The IFU only needs to know that a predicted-taken branch lies at or
    // after the cursor in this window, so it can prefetch that target. It does
    // not need to know which instruction ends on the branch. Answering it from
    // the block result's own `end_offset` against the cursor keeps
    // `views[0].length` -- a 16-byte rotate of the stored marks and a priority
    // scan, 4.465 ns of the worst `v11-lb-registered-return-synth` path -- out
    // of the ID -> IFU path entirely. `decode_window.lanes[0].prediction` stays
    // exact for BAC metadata, and that use terminates inside the decoder.
    //
    // A hint may name a branch beyond the window's truncated `count`, so it is
    // bounded by the last stored byte; a hint is allowed to be approximate,
    // but it must not send the IFU after a line this window never marked.
    // 15: select a retained prediction independently of decoder acceptance.
    always_comb begin : prefetch_hint
        taken_ahead = 0;
        taken_ahead_target = 0;
        for (int block = 1; block >= 0; block--) begin
            logic blk_taken;
            logic [31:0] blk_target;
            blk_taken  = hint_blk_ret_defer_q[block] ? return_pin_valid : hint_blk_taken_const_q[block];
            blk_target = hint_blk_ret_defer_q[block] ? return_pin_pc    : window_q.predictions[block].target;
            if (valid_q && hint_blk_le_limit_q[block] && hint_blk_rel_ok_q[block] &&
                    blk_taken &&
                    (hint_blk_rel_end_q[block] >= 5'(cursor_q))) begin
                taken_ahead = 1;
                taken_ahead_target = blk_target;
            end
        end
    end

    assign decode_window.bytes = window_q.bytes;
    assign decode_window.pc = window_q.pc;
    assign decode_window.count = valid_q ? complete_end_q : 5'd0;
    assign decode_window.page_fault = window_q.page_fault;
    assign decode_window.pf_error = window_q.pf_error;
    assign decode_window.prefix_vectors = prefix_vectors;
    for (genvar lane = 0; lane < 3; lane++) begin : annotate
        if (lane < DECODE_WIDTH) begin : gen_ann
            decode_diagnostic_t diagnostic;
            logic [4:0] lane_bi;
            assign lane_bi = byte_end_bi_q[offsets[lane][3:0]];
            assign decode_window.lanes[lane].offset = offsets[lane];
            assign decode_window.lanes[lane].length = views[lane].length;
            assign decode_window.lanes[lane].opcode_position = views[lane].opcode_position;
            // 15: count is the exclusive end of the last complete instruction.
            // Only decoder 0 receives explicit unknown/overlength/page-fault diagnostics.
            assign diagnostic = window_q.marks[offsets[lane][3:0]].overlength ?
                DECODE_OVERLENGTH : window_q.marks[offsets[lane][3:0]].unknown ? DECODE_UNKNOWN : DECODE_NORMAL;
            assign decode_window.lanes[lane].diagnostic = diagnostic;
            assign decode_window.lanes[lane].valid = valid_q &&
                offsets[lane] < complete_end_q && (lane == 0 ||
                    (diagnostic == DECODE_NORMAL && views[lane].length <= 8 && window_q.page_fault == 16'd0));
            assign decode_window.lanes[lane].prefixes = views[lane].prefixes;
            assign decode_window.lanes[lane].prediction = valid_q && views[lane].complete ?
                prediction_at_block_idx(lane_bi) : '0;
            assign decode_window.lanes[lane].fast_hints_valid = FAST_MODRM_HINTS;
            assign decode_window.lanes[lane].fast_escaped     = FAST_MODRM_HINTS && byte_escaped_q[offsets[lane][3:0]];
            assign decode_window.lanes[lane].fast_has_modrm   = FAST_MODRM_HINTS && byte_has_modrm_q[offsets[lane][3:0]];
            // 15: select pre-registered in-window target validity/offset for this lane.
            always_comb begin : lane_inwin_select
                logic loop_hit, spec_hit;
                lane_inwin_ok[lane]     = 1'b0;
                lane_inwin_off[lane]    = 4'd0;
                lane_spec_hit[lane]     = 1'b0;
                lane_spec_grab_ok[lane] = 1'b0;
                loop_hit = 1'b0;
                spec_hit = 1'b0;
                if (valid_q && views[lane].complete && window_q.predictions[lane_bi[4]].valid) begin
                    for (int e = 0; e < LOOP_ENTRIES; e++) begin
                        if (LOOP_PRED_EN && loop_active_q[e] && loop_blk_match_q[lane_bi[4]][e] &&
                                loop_pc_q[e][3:0] == lane_bi[3:0]) begin
                            loop_hit                = 1'b1;
                            lane_spec_hit[lane]     = 1'b1;
                            lane_spec_grab_ok[lane] = (loop_target_q[e] == grabbed_target);
                            lane_inwin_ok[lane]     = loop_inwin_ok_q[e];
                            lane_inwin_off[lane]    = loop_inwin_off_q[e];
                        end
                    end
                    if (!loop_hit) begin
                        for (int e = 0; e < SPEC_COND_ENTRIES; e++) begin
                            if (spec_blk_match_q[lane_bi[4]][e] && spec_pc_q[e][3:0] == lane_bi[3:0]) begin
                                spec_hit                = 1'b1;
                                lane_spec_hit[lane]     = 1'b1;
                                lane_spec_grab_ok[lane] = (spec_target_q[e] == grabbed_target);
                                lane_inwin_ok[lane]     = spec_inwin_ok_q[e];
                                lane_inwin_off[lane]    = spec_inwin_off_q[e];
                            end
                        end
                    end
                    if (!loop_hit && !spec_hit && window_q.predictions[lane_bi[4]].taken &&
                            window_q.predictions[lane_bi[4]].kind != 2'b01 &&
                            window_q.predictions[lane_bi[4]].end_offset == lane_bi[3:0]) begin
                        lane_inwin_ok[lane]  = btb_inwin_ok_q[lane_bi[4]];
                        lane_inwin_off[lane] = btb_inwin_off_q[lane_bi[4]];
                    end
                end
            end
        end else begin : no_ann
            assign decode_window.lanes[lane] = '0;
            assign lane_inwin_ok[lane]       = 1'b0;
            assign lane_inwin_off[lane]      = 4'd0;
            assign lane_spec_hit[lane]       = 1'b0;
            assign lane_spec_grab_ok[lane]   = 1'b0;
        end
    end

    // 14L/15: capture retained byte/mark/BTB payload only on `load_window_ce`.
    always_ff @(posedge clk) begin : buffer_bytes_owner
`ifndef SYNTHESIS
        if (!reset_n) window_bytes_q <= '0;
        else
`endif
        if (load_window_ce) window_bytes_q <= fetch_window.bytes;
    end
    // 14L/15: resetless CE-only window payload in synthesis (always gated by `valid_q` in Stage 15),
    // reducing unique `{CE, SR}` control sets across marks/predictions/fault metadata.
    always_ff @(posedge clk) begin : buffer_payload_owner
`ifndef SYNTHESIS
        if (!reset_n) begin
            window_q.marks       <= '0;
            window_q.page_fault  <= '0;
            window_q.pf_error    <= '0;
            window_q.predictions <= '0;
        end else
`endif
        if (load_window_ce) begin
            for (int b = 0; b < 16; b++)
                window_q.marks[b] <= f_in_range[b] ? fetch_window.marks[b] : '0;
            window_q.page_fault  <= fetch_window.page_fault;
            window_q.pf_error    <= fetch_window.pf_error;
            window_q.predictions <= fetch_window.predictions;
        end
    end
    always_ff @(posedge clk) begin : buffer_count_owner
        if (!reset_n) window_q.count <= '0;
        else if (load_window_ce) window_q.count <= incoming_complete_end;
    end
    // 14L: resetless CE-only precomputed steering tables in synthesis (gated by `valid_q`
    // in Stage 15), keeping `load_window_ce` completely off FF synchronous `/R` pins.
    always_ff @(posedge clk) begin : steer_tables_owner
`ifndef SYNTHESIS
        if (!reset_n) begin
            for (int b = 0; b < 16; b++) begin
                next_start_q[b]     <= 5'd16;
                next2_start_q[b]    <= 5'd16;
                byte_end_bi_q[b]    <= 5'd0;
                byte_len_q[b]       <= 4'd0;
                byte_opc_abs_q[b]   <= 4'd0;
                byte_opc_off_q[b]   <= 4'd0;
            end
            byte_len_ok_q     <= 16'd0;
            byte_opc_valid_q  <= 16'd0;
            byte_single_pfx_q <= 16'd0;
            byte_escaped_q    <= 16'd0;
            byte_has_modrm_q  <= 16'd0;
        end else
`endif
        if (load_window_ce) begin
            for (int b = 0; b < 16; b++) begin
                next_start_q[b]     <= f_next_start[b];
                next2_start_q[b]    <= f_next2_start[b];
                byte_end_bi_q[b]    <= f_byte_end_bi[b];
                byte_len_q[b]       <= f_byte_len[b];
                byte_opc_abs_q[b]   <= f_byte_opc_abs[b];
                byte_opc_off_q[b]   <= f_byte_opc_off[b];
            end
            byte_len_ok_q     <= f_byte_len_ok;
            byte_opc_valid_q  <= f_byte_opc_valid;
            byte_single_pfx_q <= f_byte_single_pfx;
            byte_escaped_q    <= f_byte_escaped;
            byte_has_modrm_q  <= f_byte_has_modrm;
        end
    end

    // 14L/15: capture retained window PC/request owner only on `load_window_ce` or `redirect_valid`.
    always_ff @(posedge clk) begin : buffer_owner
        if (!reset_n || clear) begin
            window_q.pc          <= 32'd0;
            initialized_q        <= 1'b0;
            next_window_pc_q     <= 32'd0;
            window_head_offset_q <= 4'd0;
        end else if (load_window_ce) begin
            window_q.pc          <= fetch_window.pc;
            initialized_q        <= 1'b1;
            next_window_pc_q     <= incoming_end_pc;
            window_head_offset_q <= fetch_head_offset;
        end else if (redirect_valid) begin
            window_q.pc          <= redirect_pc;
            initialized_q        <= 1'b1;
            next_window_pc_q     <= redirect_pc;
        end
    end

    // 14L/15: unconditional CE=1 `/D` mux for `valid_q` via Shannon-expanded `val_*_k`.
    always_ff @(posedge clk) begin : valid_owner
        if (!reset_n || clear)
            valid_q <= 1'b0;
        else
            valid_q <= !consume ? val_nc_k :
                (DECODE_WIDTH >= 3 && consume_tripled) ? val_c2_k :
                (DECODE_WIDTH >= 2 && consume_paired)  ? val_c1_k : val_c0_k;
    end

    // 14L -> 15: one-cycle registered pulse after `load_window` updates `next_window_pc_q`,
    // selecting `advance_pc` in IFBR before `pointer_logic.next_pc_q` catches up.
    // `grab_sync_arm_q` defers IFU resync while the newly grabbed window itself holds a
    // predicted-taken branch (`grabbed_valid`), preventing dead fall-through restarts from
    // erasing resident callee/caller ILD marks on back-to-back CALL/RET `take_from_ifbr`.
    always_ff @(posedge clk) begin : advance_pulse_owner
        if (!reset_n || clear) begin
            advance_pending_q <= 1'b0;
            grab_sync_arm_q   <= 1'b0;
        end else begin
            advance_pending_q <= load_window_ce;
            grab_sync_arm_q   <= !redirect_valid &&
                (take_from_ifbr ? enable : (grab_sync_arm_q && grabbed_valid));
        end
    end

    // 15: unconditional CE=1 `/D` mux for `cursor_q` via Shannon-expanded `cur_*_k`.
    always_ff @(posedge clk) begin : cursor_owner
        if (!reset_n || clear)
            cursor_q <= 4'd0;
        else
            cursor_q <= !consume ? cur_nc_k :
                (DECODE_WIDTH >= 3 && consume_tripled) ? cur_c2_k :
                (DECODE_WIDTH >= 2 && consume_paired)  ? cur_c1_k : cur_c0_k;
    end

    // 14L/15: capture grabbed target/offset/kind and CALL return PC only on `load_window_ce`;
    // update `grabbed_valid_q` via unconditional CE=1 `/D` Shannon-expanded `gv_*_k`.
    logic [1:0]  grabbed_kind_q;
    logic [31:0] grabbed_call_ret_pc_q;
    assign grabbed_kind        = grabbed_kind_q;
    assign grabbed_call_ret_pc = grabbed_call_ret_pc_q;
    always_ff @(posedge clk) begin : prediction_payload_owner
        if (!reset_n || clear) begin
            grabbed_target        <= 32'd0;
            grabbed_end_offset_q  <= 5'd0;
            grabbed_kind_q        <= 2'd0;
            grabbed_call_ret_pc_q <= 32'd0;
        end else if (load_window_ce) begin
            logic [31:0] call_ret_next;
            call_ret_next         = fetch_window.pc + 32'(input_grab_end_offset);
            grabbed_target        <= input_grab_target;
            grabbed_end_offset_q  <= input_grab_end_offset;
            grabbed_kind_q        <= input_grab_kind;
            grabbed_call_ret_pc_q <= code32 ? call_ret_next : {16'd0, call_ret_next[15:0]};
        end
    end

    always_ff @(posedge clk) begin : prediction_valid_owner
        if (!reset_n || clear)
            grabbed_valid_q <= 1'b0;
        else
            grabbed_valid_q <= !consume ? gv_nc_k :
                (DECODE_WIDTH >= 3 && consume_tripled) ? gv_c2_k :
                (DECODE_WIDTH >= 2 && consume_paired)  ? gv_c1_k : gv_c0_k;
    end

`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !clear) begin
        logic       ref_lw, ref_val, ref_gv, got_val, got_gv;
        logic [3:0] ref_cur, got_cur;
        ref_lw = !clear && input_ready && enable &&
            (redirect_valid ? (fetch_window.pc == redirect_pc) :
             (((!valid_q || drain_window) && (!initialized_q || fetch_window.pc == next_window_pc_q)) ||
              take_from_ifbr));
        ref_val = ref_lw ? 1'b1 : (redirect_valid ? 1'b0 :
            (consume && !take_in_window_local &&
             (drain_window || views[0].length == 5'd0 || consume_length < views[0].length) ? 1'b0 : valid_q));
        ref_gv = ref_lw ? input_grab_valid :
            ((redirect_valid ||
              (consume && !take_in_window_local && ({1'b0, cursor_q} + consume_length >= grabbed_end_offset_q)) ||
              (take_in_window_local && {1'b0, take_off4} >= grabbed_end_offset_q)) ? 1'b0 : grabbed_valid_q);
        ref_cur = (redirect_valid || !valid_q || take_from_ifbr) ? 4'd0 :
            (consume ? (take_in_window_local ? take_off4 : (drain_window ? 4'd0 : cursor_q + 4'(consume_length))) : cursor_q);

        got_val = !consume ? val_nc_k :
            (DECODE_WIDTH >= 3 && consume_tripled) ? val_c2_k :
            (DECODE_WIDTH >= 2 && consume_paired)  ? val_c1_k : val_c0_k;
        got_gv = !consume ? gv_nc_k :
            (DECODE_WIDTH >= 3 && consume_tripled) ? gv_c2_k :
            (DECODE_WIDTH >= 2 && consume_paired)  ? gv_c1_k : gv_c0_k;
        got_cur = !consume ? cur_nc_k :
            (DECODE_WIDTH >= 3 && consume_tripled) ? cur_c2_k :
            (DECODE_WIDTH >= 2 && consume_paired)  ? cur_c1_k : cur_c0_k;

        assert (load_window === ref_lw && got_val === ref_val && got_gv === ref_gv && got_cur === ref_cur)
            else $fatal(1, "id_input_buffer Shannon ctrl mismatch: lw=%b/%b val=%b/%b gv=%b/%b cur=%0d/%0d",
                        load_window, ref_lw, got_val, ref_val, got_gv, ref_gv, got_cur, ref_cur);
    end
`endif

`ifndef SYNTHESIS
    // A checking aid, with no synthesized owner. A code-segment change updates
    // `cs_base` one cycle before the resident window is cleared, so the live
    // base is not the reference for a window captured under the old one.
    // `prediction_at_end` no longer reads `cs_base` at all, which is what makes
    // the resident window and its two block results stay consistent across
    // that edge; the stale bytes they describe are wrong-path either way.
    logic [31:0] window_cs_base_q, window_cs_limit_q;
    logic window_code32_q;
    // 14: remember the segment context of the captured window for monitors.
    always_ff @(posedge clk)
        if (load_window) begin
            window_cs_base_q <= cs_base;
            window_cs_limit_q <= cs_limit;
            window_code32_q <= code32;
        end

    // 15: check acceptance against resident marks and the complete endpoint.
    always_ff @(posedge clk) begin
        if (reset_n && !clear && !redirect_valid && consume) begin
            assert (!consume_tripled || consume_paired)
                else $fatal(1, "ID consumed decoder 2 without decoder 1");
            assert (consume_tripled ?
                consume_length == consume_primary_length + views[1].length + views[2].length :
                consume_paired ?
                consume_length == consume_primary_length + views[1].length :
                consume_length == consume_primary_length)
                else $fatal(1, "ID consume pair/triple length disagrees with its marked lanes");
            assert(enable && valid_q && consume_length != 0 &&
                   consume_pc == window_q.pc + 32'(cursor_q) + 32'(consume_length) &&
                   cursor_q + consume_length <= complete_end_q)
                else $fatal(1, "ID consumed outside its retained window");
            assert(consume_length == views[0].length ||
                   (views[1].complete && consume_length == views[0].length + views[1].length) ||
                   (views[1].complete && views[2].complete &&
                    consume_length == views[0].length + views[1].length + views[2].length) ||
                   (code32 != window_code32_q) ||
                   (consume_length == 1 && (!code_extent_ok(views[0].pc, views[0].length, window_cs_limit_q) ||
                                            !code_extent_ok(views[0].pc, views[0].length, cs_limit) ||
                                            (!code32 && views[0].pc[31:16] != 16'd0) ||
                                            window_q.marks[offsets[0][3:0]].overlength ||
                                            (|window_q.page_fault))))
                else $fatal(1, "ID consume disagrees with stored instruction marks");
        end
        if (reset_n && !clear && !redirect_valid && take_in_window_local) begin
            logic [2:0]  take_hit_chk;
            logic [31:0] expected_target;
            take_hit_chk[0] = consume_taken_lane[0] && lane_inwin_ok[0] && consume;
            take_hit_chk[1] = consume_taken_lane[1] && lane_inwin_ok[1] && consume_paired && !take_hit_chk[0];
            take_hit_chk[2] = consume_taken_lane[2] && lane_inwin_ok[2] && consume_tripled && !take_hit_chk[0] && !take_hit_chk[1];
            expected_target = take_hit_chk[0] ? decode_window.lanes[0].prediction.target :
                              take_hit_chk[1] ? decode_window.lanes[1].prediction.target :
                                                decode_window.lanes[2].prediction.target;
            assert (window_q.pc + 32'(take_off4) == expected_target &&
                    window_q.marks[take_off4].start &&
                    5'(take_off4) < complete_end_q)
                else $fatal(1, "take_in_window target mismatch pc=%h off=%0d expected=%h",
                            window_q.pc, take_off4, expected_target);
        end
        if (reset_n && !clear && !redirect_valid && take_from_ifbr) begin
            logic [2:0]  grab_hit_chk;
            logic [31:0] expected_grab_target;
            grab_hit_chk = lane_grab_hit;
            expected_grab_target = grab_hit_chk[0] ? decode_window.lanes[0].prediction.target :
                                   grab_hit_chk[1] ? decode_window.lanes[1].prediction.target :
                                                     decode_window.lanes[2].prediction.target;
            assert ((grab_hit_chk[0] && consume) ||
                    (grab_hit_chk[1] && consume_paired) ||
                    (grab_hit_chk[2] && consume_tripled))
                else $fatal(1, "take_from_ifbr fired on an unconsumed lane");
            assert (fetch_window.pc == expected_grab_target)
                else $fatal(1, "take_from_ifbr target mismatch fetch=%h expected=%h",
                            fetch_window.pc, expected_grab_target);
        end
        if (reset_n && load_window && input_grab_valid)
            assert(input_grab_end_offset != 0 && input_grab_end_offset <= incoming_complete_end)
                else $fatal(1, "Grabbed branch end lies outside its captured window");
        if (reset_n && valid_q && views[0].complete && decode_window.lanes[0].prediction.valid &&
                decode_window.lanes[0].prediction.taken) begin
            logic [5:0] lane0_bi;
            logic       lane0_spec;
            lane0_bi = 6'(window_head_offset_q) + 6'(offsets[0] + views[0].length - 5'd1);
            lane0_spec = 1'b0;
            if (!lane0_bi[5]) begin
                for (int e = 0; e < LOOP_ENTRIES; e++)
                    if (loop_active_q[e] && loop_blk_match_q[lane0_bi[4]][e] && loop_pc_q[e][3:0] == lane0_bi[3:0])
                        lane0_spec = 1'b1;
                for (int e = 0; e < SPEC_COND_ENTRIES; e++)
                    if (spec_blk_match_q[lane0_bi[4]][e] && spec_pc_q[e][3:0] == lane0_bi[3:0])
                        lane0_spec = 1'b1;
            end
            if (!lane0_spec)
                assert (taken_ahead && taken_ahead_target == decode_window.lanes[0].prediction.target)
                    else $fatal(1, "Prefetch hint missed the steered lane's taken prediction");
        end
        if (reset_n && valid_q && views[0].complete) begin
            logic [31:0] linear_end, raw_end;
            logic [5:0] block_index;
            raw_end = views[0].pc + 32'(views[0].length) - 32'd1;
            linear_end = window_cs_base_q + (window_code32_q ? raw_end : (raw_end & 32'hffff));
            block_index = 6'(window_head_offset_q) + 6'(offsets[0] + views[0].length - 5'd1);
            assert(!block_index[5])
                else $fatal(1, "Instruction end lies outside the retained window's two blocks");
            // Blocks IFU has filled must agree with the address they cover,
            // including a window whose offset wraps the segment: IFU stores
            // each half's own base, in window order. A block still at its
            // reset value carries neither an address nor hit marks, so both
            // forms report no prediction and nothing is compared.
            if (window_q.predictions[block_index[4]].linear_base != 0)
                assert(block_index[3:0] == linear_end[3:0] &&
                       window_q.predictions[block_index[4]].linear_base == {linear_end[31:4], 4'b0})
                    else $fatal(1, "Positional prediction block disagrees with its linear address");
        end
        if (reset_n && valid_q) begin
            assert(5'(cursor_q) < complete_end_q && window_q.marks[cursor_q[3:0]].start);
            assert(views[0].length != 0)
                else $fatal(1, "Complete endpoint admitted a head without a LAST mark");
            assert(DECODE_WIDTH < 2 || offsets[1] == 16 || offsets[1] == cursor_q + views[0].length)
                else $fatal(1, "Successor is not adjacent in the retained window");
            assert(DECODE_WIDTH < 3 || offsets[2] == 16 || (offsets[1] < 16 && offsets[2] == offsets[1] + views[1].length))
                else $fatal(1, "Second successor is not adjacent in the retained window");
        end
    end
`endif
endmodule
