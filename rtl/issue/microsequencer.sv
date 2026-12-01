// Decoder 0 owns one active MSROM flow. Separate ROM row predecode advances
// the micro-PC on ID2 acceptance; execution supplies tagged stop resolutions.
// A resolved branch is deliberately not predicted in this first implementation.
`ifndef Z86_MICROCODE_DIR
`define Z86_MICROCODE_DIR ".build/microcode-rtl"
`endif
// P6 15→16 ROM (US5721855 Fig. 9/10, C7 Fig. 7.4): table address in 15,
// registered Cuops, up to four XLAT or three MSROM lanes. Field/alias decode
// belongs to full_decoder in stage 16. Raw words and transport state cross
// this boundary with separate, generated row sequencing predecode.
// No extra FPGA holding register follows the ROM.
module image_lookup
#(
    parameter string IMAGE_DIR = `Z86_MICROCODE_DIR
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              clear,
    input  logic              in_valid,
    output logic              in_ready,
    input  logic [2:0]        in_route,
    input  logic [15:0]       in_row,
    input  logic [15:0]       in_context,
    output logic              out_valid,
    input  logic              out_ready,
    output logic              out_error,
    output logic [3:0]        out_mask,
    output logic [3:0][71:0]  out_words,
    output logic [3:0][71:0]  out_predecode,
    output logic [19:0]       out_sequence,
    output logic [15:0]       out_context,
    output logic [2:0]        out_route,
    output logic [15:0]       out_fallthrough
);
    // 15 -> 16 table output, not local state. A net also gives diagnostic
    // Cuop injection the ordinary force/release driver semantics.
    wire [3:0][71:0] row_words;
    wire [3:0][71:0] row_predecode;

    cuop_tables #(.IMAGE_DIR(IMAGE_DIR)) table_read (
        .clk(clk),
        .reset(!reset_n),
        .kill(clear),
        .in_valid(in_valid),
        .in_ready(in_ready),
        .in_route(in_route),
        .in_row(in_row),
        .in_context(in_context),
        .out_valid(out_valid),
        .out_ready(out_ready),
        .out_error(out_error),
        .out_context(out_context),
        .out_route(out_route),
        .out_mask(out_mask),
        .out_words(row_words),
        .out_predecode(row_predecode),
        .out_sequence(out_sequence),
        .out_fallthrough(out_fallthrough)
    );
    assign out_words = row_words;
    assign out_predecode = row_predecode;
endmodule

// P6 separates microcode control from architectural branch prediction:
// Shen & Lipasti §§7.3.3.1, 7.5.1.1; US5987600 Fig. 2 (MS/ROB paths).
// z86 does not predict microbranches. One accepted execution result retains
// its full PDst and sequencer token until the matching frontend stop resumes.
module microcode_resolution
    import z86_pkg::*;
(
    input  logic        clk,
    input  logic        reset_n,
    input  logic        clear,
    input  logic        squash_valid,
    input  uop_tag_t    squash_cutoff,
    input  logic        input_valid,
    output logic        input_ready,
    input  uop_tag_t    input_tag,
    input  logic [31:0] input_token,
    input  logic [32:0] input_data,
    input  logic        input_wait_retire,
    input  logic        retire_valid,
    input  uop_tag_t    retire_tag,
    output logic        valid,
    input  logic        ready,
    output logic [31:0] token,
    output logic [32:0] data,
    output logic        drained
);
    z86_pkg::uop_tag_t tag_q;
    logic occupied, killed, released;
    assign killed = squash_valid && tag_q > squash_cutoff;
    assign valid = occupied && (released || (retire_valid && retire_tag == tag_q)) && !killed && !clear && reset_n;
    // Registered credit only: retirement release and ID readiness must not
    // feed back through WB arbitration into unrelated execution units.
    // A consumed/killed slot becomes available on the following clock.
    // Reset/clear cancels this speculative owner and its producer together.
    assign input_ready = !occupied;
    assign drained = !occupied;
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            occupied <= 0;
            released <= 0;
            tag_q <= 0;
            token <= 0;
            data <= 0;
        end else begin
            if (killed || (valid && ready)) occupied <= 0;
            if (retire_valid && retire_tag == tag_q) released <= 1;
            if (input_valid && input_ready && !(squash_valid && input_tag > squash_cutoff)) begin
                occupied <= 1;
                released <= !input_wait_retire;
                tag_q <= input_tag;
                token <= input_token;
                data <= input_data;
            end
            assert (!input_valid || input_ready)
                else $fatal(1, "Microcode resolution lost under backpressure");
        end
    end
endmodule

module microsequencer
    import z86_microcode_image_pkg::*;
#(
    parameter string IMAGE_DIR = `Z86_MICROCODE_DIR
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              clear,
    input  logic              in_valid,
    output logic              in_ready,
    input  logic [2:0]        in_route,
    input  logic [15:0]       in_row,
    input  logic [15:0]       in_context,
    output logic              out_valid,
    input  logic              out_ready,
    output logic              out_error,
    output logic [3:0]        out_mask,
    // Stage-15 payload; full_decoder owns stage-16 field/alias expansion.
    output logic [3:0][71:0]  out_words,
    output logic [3:0][71:0]  out_predecode,
    output logic [19:0]       out_sequence,
    output logic [15:0]       out_context,
    output logic              out_continue,
    output logic [15:0]       out_target,

    // Saved stop owner only: resumption never depends on current-row preview.
    output logic              stop_valid,
    output logic [2:0]        stop_action,
    output logic [15:0]       stop_context,
    output logic [31:0]       stop_token,
    output logic [15:0]       stop_target,
    output logic [15:0]       stop_fallthrough,
    // Current-row values for Auop construction and queue token capture.
    output logic [31:0]       row_token,
    output logic [15:0]       row_fallthrough,
    output logic [15:0]       row_uip,
    output logic [2:0]        row_route,
    input  logic              resume_valid,
    output logic              resume_ready,
    input  logic [15:0]       resume_context,
    input  logic [31:0]       resume_token,
    input  logic [15:0]       resume_row,
    input  logic              resume_msrom,
    input  logic              loop_ready = 1'b0,
    input  logic              loop_exit = 1'b0,
    input  logic              loop_load_pending = 1'b0,
    output logic [1:0]        row_loop_cmd,
    output logic              local_loop_fast,
    output logic              loop_load_fast
);

    logic active_q, waiting_q;
    logic [15:0] context_q;
    logic [31:0] token_counter_q;
    logic [2:0] action_q, stop_route_q;
    logic [15:0] target_q, fallthrough_q, row_uip_q;
    logic [31:0] token_q;
    logic lookup_valid, lookup_ready;
    (* max_fanout = 16 *) logic [2:0] lookup_route;
    (* max_fanout = 16 *) logic [15:0] lookup_row;
    logic [15:0] lookup_context;
    logic read_valid, read_ready, read_error, read_continue;
    logic [2:0] read_action;
    logic [15:0] read_context, read_target, read_fallthrough, read_continuation;
    logic read_fire, read_finishes, read_advances, read_stops;
    logic row_finishes, row_advances, row_stops;
    logic resume_matches, resume_fire, accept_macro;
    logic table_error, route_mismatch;
    logic [2:0] read_route;
    logic row_control_supported;
    logic [2:0] row_action;
    logic [15:0] row_target;

    assign {row_control_supported, row_action, row_target} = out_sequence;

    assign read_valid = out_valid;
    assign read_ready = out_ready;
    assign read_context = out_context;
    assign read_action = row_action;
    assign read_target = row_target;
    assign read_continue = read_route != ROUTE_MSROM && row_action == ACTION_GOTO;
    assign read_continuation = row_target;
    assign route_mismatch = read_route != ROUTE_MSROM &&
        ((read_route == ROUTE_XLAT4_THEN_MSROM) != read_continue);
    assign read_error = table_error || !row_control_supported || route_mismatch;
    assign out_error = read_error;
    assign out_continue = !route_mismatch && read_continue;
    assign out_target = out_continue ? row_target : 16'd0;

    // 16: decode local MS loop command directly from registered BRAM predecode
    // (`cuop_predecode_t.loop_cmd = [2:1]`) so MISJMP/MISDECLP advance on `read_fire`
    // with zero waiting_q bubble, and WRMSLOOPCTRFBR (`loop_cmd == 1`) launches
    // asynchronously without stopping MS (US5404473 Fig. 5).
    logic [1:0] row_term_lane;
    logic       local_loop_take_target;
    assign row_term_lane          = out_mask[3] ? 2'd3 : out_mask[2] ? 2'd2 : out_mask[1] ? 2'd1 : 2'd0;
    assign row_loop_cmd           = out_predecode[row_term_lane][2:1];
    assign local_loop_fast        = (row_loop_cmd inside {2'd2, 2'd3}) && loop_ready;
    assign loop_load_fast         = (row_loop_cmd == 2'd1) && !loop_load_pending;
    assign local_loop_take_target = (row_loop_cmd == 2'd2) && loop_exit;

    assign read_fire = read_valid && read_ready && reset_n && !clear;
    assign row_finishes = read_valid && !read_error && !read_continue && read_action == ACTION_END;
    assign row_advances = read_valid && !read_error &&
        (read_continue || read_action == ACTION_NEXT || read_action == ACTION_GOTO ||
         (read_action == ACTION_LOOP && (local_loop_fast || loop_load_fast)));
    assign read_finishes = read_fire && row_finishes;
    assign read_advances = read_fire && row_advances;
    assign read_stops = read_fire && !read_finishes && !read_advances;
    assign row_stops = read_valid && !row_finishes && !row_advances;
    assign resume_matches = waiting_q && resume_context == context_q && resume_token == token_q;

    // A stale reply is drained even while another flow runs. Only the exact
    // outstanding stop can redirect; matching replies obey table backpressure.
    assign resume_ready = reset_n && !clear && (!resume_matches || lookup_ready);
    assign resume_fire = resume_valid && resume_ready && resume_matches;
    assign in_ready = reset_n && !clear && lookup_ready && (!active_q || read_finishes);
    assign accept_macro = in_valid && in_ready;

    // Stage 15: choose the next request from predecoded row or saved resume.
    always_comb begin
        lookup_valid = 0;
        lookup_route = 3'd3;
        lookup_context = context_q;
        lookup_row = read_fallthrough;
        // Select the ROM address from held control, independently of ready,
        // resume matching, or recovery. Acceptance still uses read_fire /
        // resume_valid && resume_matches. Otherwise a backend clear or
        // retirement propagates through this mux and the entire ROM.
        if (row_advances) begin
            lookup_valid = read_fire;
            if (read_continue || read_action == ACTION_GOTO ||
                (read_action == ACTION_LOOP && local_loop_take_target))
                lookup_row = read_target;
        end else if (waiting_q) begin
            lookup_valid = resume_valid && resume_matches;
            lookup_route = resume_msrom ? 3'd3 : stop_route_q;
            lookup_row = resume_row;
        end else if (!active_q || row_finishes) begin
            lookup_valid = in_valid && (!active_q || read_finishes);
            lookup_route = in_route;
            lookup_row = in_row;
            lookup_context = in_context;
        end
    end

    // Stage 15: the outstanding stop is a registered transaction. Current-row
    // preview has separate outputs and cannot enter resume-token selection.
    assign stop_valid = waiting_q && reset_n && !clear;
    assign stop_context = context_q;
    assign stop_action = action_q;
    assign stop_target = target_q;
    assign stop_fallthrough = fallthrough_q;
    assign stop_token = token_q;
    assign row_token = (row_stops || (read_valid && !read_error && read_action == ACTION_LOOP && loop_load_fast)) ?
        token_counter_q : token_q;
    assign row_fallthrough = read_fallthrough;
    assign row_uip = row_uip_q;
    assign row_route = read_route;

    image_lookup #(.IMAGE_DIR(IMAGE_DIR)) image_lookup (
        .clk(clk),
        .reset_n(reset_n),
        .clear(clear),
        .in_valid(lookup_valid),
        .in_ready(lookup_ready),
        .in_route(lookup_route),
        .in_row(lookup_row),
        .in_context(lookup_context),
        .out_valid(out_valid),
        .out_ready(out_ready),
        .out_error(table_error),
        .out_mask(out_mask),
        .out_words(out_words),
        .out_predecode(out_predecode),
        .out_sequence(out_sequence),
        .out_context(out_context),
        .out_route(read_route),
        .out_fallthrough(read_fallthrough)
    );

    // Stage 15 MS ownership: stage-16 acceptance advances or saves one stop.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            active_q <= 0;
            waiting_q <= 0;
            context_q <= 0;
            token_counter_q <= 0;
            token_q <= 0;
            action_q <= 0;
            stop_route_q <= 3'd3;
            target_q <= 0;
            fallthrough_q <= 0;
            row_uip_q <= 0;
        end else if (clear) begin
            active_q <= 0;
            waiting_q <= 0;
            row_uip_q <= 0;
            // Do not recycle stop identities on redirect. Reset requires the
            // resolution producer to reset too; token wrap requires its drain.
        end else begin
            if (lookup_valid && lookup_ready) row_uip_q <= lookup_row;
            if (read_finishes) active_q <= 0;
            if (read_stops) begin
                waiting_q <= 1;
                action_q <= read_error ? ACTION_FAULT : read_action;
                stop_route_q <= read_route;
                target_q <= read_target;
                fallthrough_q <= read_fallthrough;
                token_q <= token_counter_q;
                token_counter_q <= token_counter_q + 1;
            end else if (read_fire && !read_error && read_action == ACTION_LOOP && loop_load_fast) begin
                token_counter_q <= token_counter_q + 1;
            end
            if (resume_fire) waiting_q <= 0;
            if (accept_macro) begin
                active_q <= 1;
                context_q <= in_context;
            end

            if (read_fire) begin
                assert (active_q && !waiting_q && read_context == context_q)
                    else $fatal(1, "MSROM response lost sequence ownership");
                assert (!read_advances || lookup_ready)
                    else $fatal(1, "MSROM continuation dropped under backpressure");
            end
        end
    end
endmodule
