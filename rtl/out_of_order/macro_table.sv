// Macro metadata lives until the complete instruction publishes or is squashed.
// The ROB owns capacity/physical order; this owner stores the associated context.
// Shen & Lipasti §7.5.1.1 and US5463745 Fig. 4: decode-known IPDELTA
// bypasses the RS. Prediction storage is separate from retirement metadata.
module macro_table
    import z86_pkg::*;
#(
    parameter int LANES = 1,
    parameter bit USE_SCAN_PORTS = 1'b0,
    parameter bit SYNC_BRAM = 1'b0
) (
    input  logic       clk,
    input  logic       reset_n,
    input  logic       clear,
    input  logic [5:0] bias,

    input  logic [LANES-1:0]  reserve_valid,
    input  logic [5:0]        reserve_index[LANES],
    input  macro_descriptor_t reserve_payload[LANES],
    input  logic [31:0]       reserve_prediction[LANES],

    input  logic [LANES-1:0] close_valid,
    input  logic [5:0]       close_index[LANES],
    input  uop_tag_t         close_tag[LANES],
    input  logic [4:0]       close_count[LANES],

    input  logic       release_valid,
    input  logic [5:0] release_index,
    input  uop_tag_t   release_tag,
    input  logic       release_valid1,
    input  logic [5:0] release_index1,
    input  uop_tag_t   release_tag1,
    input  logic       release_valid2 = 1'b0,
    input  logic [5:0] release_index2 = 6'd0,
    input  uop_tag_t   release_tag2 = '0,

    input  logic [5:0]        head_index,
    input  uop_tag_t          head_tag = '0,
    output macro_descriptor_t oldest,

    input  uop_tag_t          retirement_tag,
    output macro_descriptor_t retirement_macro,
    input  uop_tag_t          retirement_tag1,
    output macro_descriptor_t retirement_macro1,
    input  uop_tag_t          retirement_tag2 = '0,
    output macro_descriptor_t retirement_macro2,
    input  logic              retirement_use_slots,
    input  logic [5:0]        retirement_slot,
    input  logic [5:0]        retirement_slot1,
    input  logic [5:0]        retirement_slot2,
    input  logic [5:0]        next_retirement_slot = 6'd0,
    input  logic [5:0]        next_retirement_slot1 = 6'd0,
    input  logic [5:0]        next_retirement_slot2 = 6'd0,
    input  logic [2:0]        retirement_stream = 3'b000,

    // Stage-91 lightweight scan ports (ctrl_q + tag_bank + stream_q; zero payload_bank reads).
    input  uop_tag_t          scan_tag = '0,
    input  uop_tag_t          scan_tag1 = '0,
    input  uop_tag_t          scan_tag2 = '0,
    input  logic [5:0]        scan_slot = 6'd0,
    input  logic [5:0]        scan_slot1 = 6'd0,
    input  logic [5:0]        scan_slot2 = 6'd0,
    input  logic [2:0]        scan_owns = 3'b000,
    output macro_descriptor_t scan_macro,
    output macro_descriptor_t scan_macro1,
    output macro_descriptor_t scan_macro2,
    output uop_tag_t          stream_tag,

    input  uop_tag_t    dispatch_tag,
    input  logic        dispatch_use_slot,
    input  logic [5:0]  dispatch_slot,
    input  logic [5:0]  next_dispatch_slot = 6'd0,
    output logic [31:0] dispatch_predicted,
    output logic        dispatch_conditional,
    output logic        dispatch_streaming,
    output logic [1:0]  dispatch_branch_type,
    output logic [31:0] dispatch_branch_target,
    output uop_tag_t    dispatch_last_tag,

    input  uop_tag_t                  observation_tag[COMPLETE_LANES],
    output logic [COMPLETE_LANES-1:0] observation_valid,
    output logic [31:0]               observation_pc[COMPLETE_LANES]
);
    // Keep only dynamic 9-bit row control (`valid`, `closed`, `count`, `serial`, `flags_state`)
    // in FFs so Stage-91 scan never touches payload LUTRAMs; immutable `tag`, `payload`, and
    // dispatch-only `prediction` live in separate distributed LUTRAM banks.
    typedef struct packed {
        logic valid, closed, serial, flags_state;
        logic [4:0] count;
    } row_ctrl_t;
    row_ctrl_t ctrl_q[NR], ctrl_d[NR];
`ifndef SYNTHESIS
    uop_tag_t sim_tag_q[NR];
`endif
    // Serialized long instructions outlive their first ROB slot and PDst epoch.
    // One context is allocated at B and released at E; retiring a temporary
    // never creates or destroys an instruction (chapter 7 §7.5.1.1).
    macro_descriptor_t stream_q;
    // Non-branch instructions multiplex 11-bit x87 `fop11` into `branch_target[10:0]`
    // and `prediction[31:0]` lives in a dedicated 1-read-port LUTRAM for dispatch only.
    typedef struct packed {
        logic [31:0] pc, branch_target;
        logic md, branch, conditional, fault_prefix;
        logic [1:0] branch_type;
        logic [4:0] length;
    } payload_t;
    // Ports 0/1/2/3: head and three retirement contexts; 4: dispatch; 5+: WB trace.
`ifdef SYNTHESIS
    localparam int PAYLOAD_READS = 5;
`else
    localparam int PAYLOAD_READS = 5 + COMPLETE_LANES;
`endif
    localparam int TAG_READS = PAYLOAD_READS;
    localparam int PAYLOAD_WRITER_BITS = LANES > 1 ? $clog2(LANES) : 1;
    logic [PAYLOAD_WRITER_BITS-1:0] payload_writer[NR];
    logic [PAYLOAD_WRITER_BITS-1:0] ret_writer_q[3], disp_writer_q;
    logic [5:0] payload_index[PAYLOAD_READS];
    logic [5:0] tag_index[TAG_READS];
    payload_t payload_bank[PAYLOAD_READS][LANES], payload[PAYLOAD_READS];
    logic [31:0] pred_bank[LANES], dispatch_pred_word;
    uop_tag_t tag_bank[TAG_READS][LANES], tag_read[TAG_READS];
    logic [5:0] dispatch_index;
    logic dispatch_valid;
    logic [ROB_IDX_BITS-1:0] next_ret_idx0, next_ret_idx1, next_ret_idx2, next_disp_idx;
    assign next_ret_idx0 = next_retirement_slot[ROB_IDX_BITS-1:0];
    assign next_ret_idx1 = next_retirement_slot1[ROB_IDX_BITS-1:0];
    assign next_ret_idx2 = next_retirement_slot2[ROB_IDX_BITS-1:0];
    assign next_disp_idx = next_dispatch_slot[ROB_IDX_BITS-1:0];

    assign stream_tag = stream_q.tag;

    function automatic macro_descriptor_t descriptor(input row_ctrl_t control, input uop_tag_t row_tag_v,
                                                     input payload_t data);
        macro_descriptor_t result;
        result = '0;
        result.valid  = control.valid;
        result.closed = control.closed;
        result.count  = control.count;
        // Invalid descriptors must not expose unwritten RAM in simulation.
        if (control.valid) begin
            result.tag = row_tag_v;
            result.pc = data.pc;
            result.branch_target = data.branch ? data.branch_target : 32'd0;
            result.serial = control.serial;
            result.md = data.md;
            result.flags_state = control.flags_state;
            result.branch = data.branch;
            result.conditional = data.conditional;
            result.fault_prefix = data.fault_prefix;
            result.branch_type = data.branch_type;
            result.length = data.length;
            result.fop11 = data.branch ? 11'd0 : data.branch_target[10:0];
        end
        return result;
    endfunction

    // Pure payload unpack without reading `ctrl_q` (retire_scan supplies fast FF control bits).
    function automatic macro_descriptor_t payload_only_descriptor(input payload_t data);
        macro_descriptor_t result;
        result = '0;
        result.pc            = data.pc;
        result.branch_target = data.branch ? data.branch_target : 32'd0;
        result.md            = data.md;
        result.branch        = data.branch;
        result.conditional   = data.conditional;
        result.fault_prefix  = data.fault_prefix;
        result.branch_type   = data.branch_type;
        result.length        = data.length;
        result.fop11         = data.branch ? 11'd0 : data.branch_target[10:0];
        return result;
    endfunction

    function automatic macro_descriptor_t scan_descriptor(input row_ctrl_t control, input uop_tag_t row_tag_v);
        macro_descriptor_t result;
        result = '0;
        result.valid  = control.valid;
        result.closed = control.closed;
        result.count  = control.count;
        if (control.valid) begin
            result.tag         = row_tag_v;
            result.serial      = control.serial;
            result.flags_state = control.flags_state;
        end
        return result;
    endfunction
    assign payload_index[0] = head_index;
    assign payload_index[1] = retirement_use_slots ? retirement_slot  : rob_slot(retirement_tag, bias);
    assign payload_index[2] = retirement_use_slots ? retirement_slot1 : rob_slot(retirement_tag1, bias);
    assign payload_index[3] = retirement_use_slots ? retirement_slot2 : rob_slot(retirement_tag2, bias);
    assign payload_index[4] = dispatch_index;
    for (genvar port_index = 0; port_index < PAYLOAD_READS; port_index++) begin : payload_reads
        if (SYNC_BRAM && (port_index >= 1 && port_index <= 3)) begin : sync_ret_sel
            assign payload[port_index] = (LANES == 1) ? payload_bank[port_index][0]
                : payload_bank[port_index][ret_writer_q[port_index - 1]];
        end else begin : async_sel
            assign payload[port_index] = (LANES == 1) ? payload_bank[port_index][0]
                : payload_bank[port_index][payload_writer[payload_index[port_index][ROB_IDX_BITS-1:0]]];
        end
    end
    assign tag_index[0] = payload_index[0];
    assign tag_index[1] = USE_SCAN_PORTS ? scan_slot  : payload_index[1];
    assign tag_index[2] = USE_SCAN_PORTS ? scan_slot1 : payload_index[2];
    assign tag_index[3] = USE_SCAN_PORTS ? scan_slot2 : payload_index[3];
    for (genvar port_index = 4; port_index < PAYLOAD_READS; port_index++) begin : upper_tag_indices
        assign tag_index[port_index] = payload_index[port_index];
    end
    for (genvar tp = 0; tp < TAG_READS; tp++) begin : tag_reads
        assign tag_read[tp] = (LANES == 1) ? tag_bank[tp][0]
            : tag_bank[tp][payload_writer[tag_index[tp][ROB_IDX_BITS-1:0]]];
    end

    assign dispatch_index = dispatch_use_slot ? dispatch_slot : rob_slot(dispatch_tag, bias);
    assign dispatch_pred_word = (LANES == 1) ? pred_bank[0]
        : pred_bank[payload_writer[dispatch_index[ROB_IDX_BITS-1:0]]];
    assign dispatch_streaming = stream_q.valid && stream_q.tag == dispatch_tag;
    assign dispatch_valid = SYNC_BRAM ?
        (!dispatch_streaming && ctrl_q[dispatch_index[ROB_IDX_BITS-1:0]].valid) :
        (ctrl_q[dispatch_index[ROB_IDX_BITS-1:0]].valid && tag_read[4] == dispatch_tag);
    assign dispatch_predicted = dispatch_valid && payload[4].branch ?
        dispatch_pred_word : 0;
    assign dispatch_conditional = dispatch_valid && payload[4].branch &&
        payload[4].conditional;
    assign dispatch_branch_type = dispatch_valid && payload[4].branch ?
        payload[4].branch_type : 2'b00;
    assign dispatch_branch_target = dispatch_valid && payload[4].branch ?
        payload[4].branch_target : 0;
    assign dispatch_last_tag = dispatch_valid ? dispatch_tag + uop_tag_t'(ctrl_q[dispatch_index[ROB_IDX_BITS-1:0]].count) - 1'b1 : 0;
`ifdef SYNTHESIS
    assign observation_valid = '0;
    assign observation_pc = '{default: 0};
`else
    for (genvar lane = 0; lane < COMPLETE_LANES; lane++) begin : observation
        logic [5:0] observation_index;
        assign observation_index = rob_slot(observation_tag[lane], bias);
        assign payload_index[5 + lane] = observation_index;
        assign observation_valid[lane] = (ctrl_q[observation_index[ROB_IDX_BITS-1:0]].valid &&
            tag_read[5 + lane] == observation_tag[lane]) ||
            (stream_q.valid && !(ctrl_q[observation_index[ROB_IDX_BITS-1:0]].valid &&
                tag_read[5 + lane] == observation_tag[lane]));
        assign observation_pc[lane] = (ctrl_q[observation_index[ROB_IDX_BITS-1:0]].valid &&
            tag_read[5 + lane] == observation_tag[lane]) ?
            payload[5 + lane].pc : (stream_q.valid ? stream_q.pc : 0);
    end
`endif
    // Streamed instructions may allocate while older table rows are still live.
    // Retirement oldest is the ROB-head bounded macro until those rows drain.
    assign oldest = ctrl_q[head_index[ROB_IDX_BITS-1:0]].valid ?
        descriptor(ctrl_q[head_index[ROB_IDX_BITS-1:0]], SYNC_BRAM ? head_tag : tag_read[0], payload[0]) : stream_q;
    if (USE_SCAN_PORTS) begin : gen_scan_and_queued
        logic [ROB_IDX_BITS-1:0] sc0, sc1, sc2;
        assign sc0 = scan_slot[ROB_IDX_BITS-1:0];
        assign sc1 = scan_slot1[ROB_IDX_BITS-1:0];
        assign sc2 = scan_slot2[ROB_IDX_BITS-1:0];
        if (SYNC_BRAM) begin : sync_scan_owns
            assign scan_macro = (ctrl_q[sc0].valid && scan_owns[0]) ?
                scan_descriptor(ctrl_q[sc0], scan_tag) : stream_q;
            assign scan_macro1 = (stream_q.valid && !ctrl_q[head_index[ROB_IDX_BITS-1:0]].valid) ? '0 :
                ((ctrl_q[sc1].valid && scan_owns[1]) ? scan_descriptor(ctrl_q[sc1], scan_tag1) : '0);
            assign scan_macro2 = (stream_q.valid && !ctrl_q[head_index[ROB_IDX_BITS-1:0]].valid) ? '0 :
                ((ctrl_q[sc2].valid && scan_owns[2]) ? scan_descriptor(ctrl_q[sc2], scan_tag2) : '0);
        end else begin : async_scan_tags
            assign scan_macro = (ctrl_q[sc0].valid && tag_read[1] == scan_tag) ?
                scan_descriptor(ctrl_q[sc0], tag_read[1]) : stream_q;
            assign scan_macro1 = (stream_q.valid && !ctrl_q[head_index[ROB_IDX_BITS-1:0]].valid) ? '0 :
                scan_descriptor(ctrl_q[sc1], tag_read[2]);
            assign scan_macro2 = (stream_q.valid && !ctrl_q[head_index[ROB_IDX_BITS-1:0]].valid) ? '0 :
                scan_descriptor(ctrl_q[sc2], tag_read[3]);
        end

        assign retirement_macro  = retirement_stream[0] ? stream_q : payload_only_descriptor(payload[1]);
        assign retirement_macro1 = retirement_stream[1] ? stream_q : payload_only_descriptor(payload[2]);
        assign retirement_macro2 = retirement_stream[2] ? stream_q : payload_only_descriptor(payload[3]);
    end else begin : gen_legacy_retire
        assign scan_macro  = '0;
        assign scan_macro1 = '0;
        assign scan_macro2 = '0;
        assign retirement_macro = (ctrl_q[payload_index[1][ROB_IDX_BITS-1:0]].valid &&
            tag_read[1] == retirement_tag) ?
            descriptor(ctrl_q[payload_index[1][ROB_IDX_BITS-1:0]], tag_read[1], payload[1]) : stream_q;
        // Pairing scans younger table rows only while the oldest owner is bounded.
        assign retirement_macro1 = (stream_q.valid && !ctrl_q[head_index[ROB_IDX_BITS-1:0]].valid) ? '0 :
            descriptor(ctrl_q[payload_index[2][ROB_IDX_BITS-1:0]], tag_read[2], payload[2]);
        assign retirement_macro2 = (stream_q.valid && !ctrl_q[head_index[ROB_IDX_BITS-1:0]].valid) ? '0 :
            descriptor(ctrl_q[payload_index[3][ROB_IDX_BITS-1:0]], tag_read[3], payload[3]);
    end

    // Full descriptor views for independent ownership monitors only.
`ifndef SYNTHESIS
    // synthesis translate_off
    payload_t monitor_payload[LANES][NR];
    macro_descriptor_t entries_q[NR];
    for (genvar row = 0; row < NR; row++) begin : monitor_views
        assign entries_q[row] = descriptor(ctrl_q[row], sim_tag_q[row],
            (LANES == 1) ? monitor_payload[0][row] : monitor_payload[payload_writer[row]][row]);
    end
    // synthesis translate_on
`endif

    // 21L write / 92L->93H sync SDP BRAM reads for retirement (when SYNC_BRAM=1) or
    // distributed LUTRAM banks (when SYNC_BRAM=0 for standalone unit tests).
    // Keep P1 JEU dispatch port (`disp_ram`) in distributed LUTRAM at Stage 32H to
    // avoid cross-chip Stage-31L RS-scheduler -> macro_table `disp_writer_q` paths.
    if (SYNC_BRAM) begin : sync_bram_writers
        // 92L: register bank-writer selectors alongside sync retirement BRAM addresses.
        // Use explicit scalar indices (avoids 4-state xsim bug on nested unpacked-array slices).
        always_ff @(posedge clk) begin : reg_bram_writers
            ret_writer_q[0] <= payload_writer[next_ret_idx0];
            ret_writer_q[1] <= payload_writer[next_ret_idx1];
            ret_writer_q[2] <= payload_writer[next_ret_idx2];
        end
        assign disp_writer_q = '0;
    end else begin : async_unused_writers
        for (genvar k = 0; k < 3; k++) begin : zero_ret_w
            assign ret_writer_q[k] = '0;
        end
        assign disp_writer_q = '0;
    end
    for (genvar lane = 0; lane < LANES; lane++) begin : payload_banks
        if (SYNC_BRAM) begin : sync_bram_banks
            // 51b <= 72b (1 RAMB36 per port/lane -> 9 RAMB36 total for retirement_macro0..2).
            typedef struct packed {
                logic [31:0] pc;
                logic [10:0] fop11;
                logic [4:0]  length;
                logic        md;
                logic        branch;
                logic        fault_prefix;
            } ret_macro_bram_t;
            // 68b <= 72b (1 RAMB36 per lane -> 3 RAMB36 total for P1 JEU dispatch).
            typedef struct packed {
                logic [31:0] branch_target;
                logic [31:0] prediction;
                logic [1:0]  branch_type;
                logic        branch;
                logic        conditional;
            } disp_macro_bram_t;
            ret_macro_bram_t  w_ret_m;
            disp_macro_bram_t w_disp_m;
            logic             w_en;
            logic [ROB_IDX_BITS-1:0] w_slot;
            assign w_en   = reset_n && reserve_valid[lane] && !reserve_payload[lane].streaming;
            assign w_slot = reserve_index[lane][ROB_IDX_BITS-1:0];
            assign w_ret_m = '{
                pc:           reserve_payload[lane].pc,
                fop11:        reserve_payload[lane].fop11,
                length:       reserve_payload[lane].length,
                md:           reserve_payload[lane].md,
                branch:       reserve_payload[lane].branch,
                fault_prefix: reserve_payload[lane].fault_prefix
            };
            assign w_disp_m = '{
                branch_target: reserve_payload[lane].branch_target,
                prediction:    reserve_prediction[lane],
                branch_type:   reserve_payload[lane].branch_type,
                branch:        reserve_payload[lane].branch,
                conditional:   reserve_payload[lane].conditional
            };
            for (genvar rp = 0; rp < 3; rp++) begin : sync_ret_reads
                if (rp < RETIRE_LANES) begin : active_ret_bram
                    (* ram_style = "block" *) logic [$bits(ret_macro_bram_t)-1:0] ret_ram[NR];
                    logic [$bits(ret_macro_bram_t)-1:0] rdata_q;
                    logic [ROB_IDX_BITS-1:0] r_idx;
                    ret_macro_bram_t rm;
                    assign r_idx = (rp == 0) ? next_ret_idx0 : (rp == 1) ? next_ret_idx1 : next_ret_idx2;
`ifndef SYNTHESIS
                    initial for (int i = 0; i < NR; i++) ret_ram[i] = '0;
`endif
                    // 21L write / 92L->93H sync SDP BRAM read for retirement macro context.
                    always_ff @(posedge clk) begin : ret_macro_rw
                        if (w_en) ret_ram[w_slot] <= w_ret_m;
                        rdata_q <= ret_ram[r_idx];
                    end
                    assign rm = ret_macro_bram_t'(rdata_q);
                    assign payload_bank[1 + rp][lane] = '{
                        pc:            rm.pc,
                        branch_target: {21'd0, rm.fop11},
                        md:            rm.md,
                        branch:        rm.branch,
                        conditional:   1'b0,
                        fault_prefix:  rm.fault_prefix,
                        branch_type:   2'b00,
                        length:        rm.length
                    };
                end else begin : unused_ret_bram
                    assign payload_bank[1 + rp][lane] = '0;
                end
            end
            (* ram_style = "distributed" *) logic [$bits(disp_macro_bram_t)-1:0] disp_ram[NR];
            disp_macro_bram_t dm;
            // 21L write / 32H async LUTRAM read for P1 JEU dispatch branch context (1 read port).
            always_ff @(posedge clk) begin : disp_macro_w
                if (w_en) disp_ram[w_slot] <= w_disp_m;
            end
            assign dm = disp_macro_bram_t'(disp_ram[dispatch_index[ROB_IDX_BITS-1:0]]);
            assign payload_bank[4][lane] = '{
                pc:            32'd0,
                branch_target: dm.branch_target,
                md:            1'b0,
                branch:        dm.branch,
                conditional:   dm.conditional,
                fault_prefix:  1'b0,
                branch_type:   dm.branch_type,
                length:        5'd0
            };
            assign pred_bank[lane] = dm.prediction;
`ifdef SYNTHESIS
            assign payload_bank[0][lane] = '0;
            for (genvar tp = 0; tp < TAG_READS; tp++) begin : no_tag_ram_synth
                assign tag_bank[tp][lane] = 16'd0;
            end
`else
            // synthesis translate_off
            payload_t sim_words[NR];
            uop_tag_t sim_tags[NR];
            always_ff @(posedge clk) begin
                if (w_en) begin
                    sim_words[w_slot] <= payload_t'{reserve_payload[lane].pc,
                        reserve_payload[lane].branch ? reserve_payload[lane].branch_target : {21'd0, reserve_payload[lane].fop11},
                        reserve_payload[lane].md,
                        reserve_payload[lane].branch,
                        reserve_payload[lane].conditional, reserve_payload[lane].fault_prefix,
                        reserve_payload[lane].branch_type, reserve_payload[lane].length};
                    sim_tags[w_slot] <= reserve_payload[lane].tag;
                end
            end
            assign payload_bank[0][lane] = sim_words[payload_index[0][ROB_IDX_BITS-1:0]];
            for (genvar ob = 5; ob < PAYLOAD_READS; ob++) begin : sim_obs_reads
                assign payload_bank[ob][lane] = sim_words[payload_index[ob][ROB_IDX_BITS-1:0]];
            end
            for (genvar tp = 0; tp < TAG_READS; tp++) begin : sim_tag_reads
                assign tag_bank[tp][lane] = sim_tags[tag_index[tp][ROB_IDX_BITS-1:0]];
            end
            for (genvar row = 0; row < NR; row++) begin : monitor
                assign monitor_payload[lane][row] = sim_words[row];
            end
            // synthesis translate_on
`endif
        end else begin : async_lutram_banks
            (* ram_style = "distributed" *) logic [$bits(payload_t)-1:0] words[NR];
            (* ram_style = "distributed" *) logic [31:0] pred_words[NR];
            (* ram_style = "distributed" *) logic [15:0] tag_words[NR];
            always_ff @(posedge clk) begin
                if (reset_n && reserve_valid[lane] && !reserve_payload[lane].streaming) begin
                    words[reserve_index[lane][ROB_IDX_BITS-1:0]] <= payload_t'{reserve_payload[lane].pc,
                        reserve_payload[lane].branch ? reserve_payload[lane].branch_target : {21'd0, reserve_payload[lane].fop11},
                        reserve_payload[lane].md,
                        reserve_payload[lane].branch,
                        reserve_payload[lane].conditional, reserve_payload[lane].fault_prefix,
                        reserve_payload[lane].branch_type, reserve_payload[lane].length};
                    pred_words[reserve_index[lane][ROB_IDX_BITS-1:0]] <= reserve_prediction[lane];
                    tag_words[reserve_index[lane][ROB_IDX_BITS-1:0]] <= reserve_payload[lane].tag;
                end
            end
            for (genvar port_index = 0; port_index < PAYLOAD_READS; port_index++) begin : reads
                if (port_index == 0) begin : head_read
`ifdef SYNTHESIS
                    // Hardware `oldest` consumes only `ctrl_q` + `tag_read[0]` + `stream_q`;
                    // drop the unused 75-bit × LANES LUTRAM read port in synthesis.
                    assign payload_bank[0][lane] = '0;
`else
                    assign payload_bank[0][lane] = payload_t'(words[payload_index[0][ROB_IDX_BITS-1:0]]);
`endif
                end else begin : active_read
                    assign payload_bank[port_index][lane] = payload_t'(words[payload_index[port_index][ROB_IDX_BITS-1:0]]);
                end
            end
            assign pred_bank[lane] = pred_words[dispatch_index[ROB_IDX_BITS-1:0]];
            for (genvar tp = 0; tp < TAG_READS; tp++) begin : tag_port_reads
                assign tag_bank[tp][lane] = tag_words[tag_index[tp][ROB_IDX_BITS-1:0]];
            end
            // Constant-index views below must not add NR hardware RAM read ports.
`ifndef SYNTHESIS
            // synthesis translate_off
            for (genvar row = 0; row < NR; row++) begin : monitor
                assign monitor_payload[lane][row] = payload_t'(words[row]);
            end
            // synthesis translate_on
`endif
        end
    end

    // 21L reserve/close, 93 release, recovery clear: persistent stream context.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) stream_q <= '0;
        else begin
            for (int lane = 0; lane < LANES; lane++) begin
                if (reserve_valid[lane] && reserve_payload[lane].streaming) begin
                    assert (!stream_q.valid && $countones(reserve_valid) == 1)
                        else $fatal(1, "Overlapping streamed instructions");
                    stream_q <= reserve_payload[lane];
                    stream_q.valid <= 1;
                    stream_q.closed <= close_valid[lane];
                end
                if (close_valid[lane] && stream_q.valid && close_tag[lane] == stream_q.tag)
                    stream_q.closed <= 1;
            end
            if (release_valid && stream_q.valid && release_tag == stream_q.tag) begin
                assert (stream_q.closed) else $fatal(1, "Stream released before EOM allocation");
                stream_q.valid <= 0;
            end
        end
    end

    // 21L/93: bounded release/close target the unique resident owner at the indexed ROB slot
    // (disjoint from `stream_q`; full identity verified by `sim_tag_q` assertions below),
    // eliminating 6 redundant 16-bit × LANES LUTRAM read ports from `tag_words`.
    logic rel0_match, rel1_match, rel2_match;
    logic [LANES-1:0] close_ctrl_tag_eq;
    logic [LANES-1:0][LANES-1:0] close_res_tag_eq;
    assign rel0_match = release_valid  && !(stream_q.valid && release_tag == stream_q.tag) &&
        ctrl_q[release_index[ROB_IDX_BITS-1:0]].valid;
    assign rel1_match = release_valid1 && ctrl_q[release_index1[ROB_IDX_BITS-1:0]].valid;
    assign rel2_match = release_valid2 && ctrl_q[release_index2[ROB_IDX_BITS-1:0]].valid;
    for (genvar cl = 0; cl < LANES; cl++) begin : close_tag_precomp
        assign close_ctrl_tag_eq[cl] = ctrl_q[close_index[cl][ROB_IDX_BITS-1:0]].valid &&
            !ctrl_q[close_index[cl][ROB_IDX_BITS-1:0]].closed &&
            !(stream_q.valid && close_tag[cl] == stream_q.tag);
        for (genvar st = 0; st < LANES; st++) begin : res_eq
            assign close_res_tag_eq[cl][st] = reserve_payload[st].tag == close_tag[cl];
        end
    end

    for (genvar row = 0; row < NR; row++) begin : rows
        logic [LANES-1:0] reserve_here;
        logic release_here;
        logic [LANES-1:0] close_owner_matches;

        // 21L/93: match hoisted identity results by 6-bit row index.
        assign release_here =
            (rel0_match && release_index  == 6'(row)) ||
            (rel1_match && release_index1 == 6'(row)) ||
            (rel2_match && release_index2 == 6'(row));
        for (genvar lane = 0; lane < LANES; lane++) begin : reservation_match
            assign reserve_here[lane] = reserve_valid[lane] && !reserve_payload[lane].streaming &&
                reserve_index[lane] == 6'(row);
        end
        // 21L: an accepted reservation replaces the released/resident owner.
        // Every open ROB macro slot has at most one unclosed owner, so `close_valid`
        // targeting `row` closes either the same-cycle reservation (`|reserve_here`)
        // or the resident open row (`close_ctrl_tag_eq[lane]`), keeping `release_here`
        // and `close_res_tag_eq` off `ctrl_d[row].count` / `closed`.
        always_comb begin : select_close_owner
            for (int lane = 0; lane < LANES; lane++) begin
                close_owner_matches[lane] = (|reserve_here) || close_ctrl_tag_eq[lane];
            end
        end
`ifndef SYNTHESIS
        always_ff @(posedge clk) if (reset_n && !clear) begin
            for (int lane = 0; lane < LANES; lane++) begin
                if (close_valid[lane] && close_index[lane] == 6'(row)) begin
                    logic ref_match;
                    ref_match = !release_here && close_ctrl_tag_eq[lane];
                    for (int start = 0; start < LANES; start++)
                        if (reserve_here[start])
                            ref_match = close_res_tag_eq[lane][start];
                    assert (close_owner_matches[lane] == ref_match)
                        else $fatal(1, "macro_table close_owner_matches diverged on row %0d lane %0d", row, lane);
                end
            end
        end
`endif

        // 21L reserve/close, 93 release, recovery clear: 7-bit row state priority.
        always_comb begin : update_entry
            ctrl_d[row] = ctrl_q[row];
            if (release_here) ctrl_d[row].valid = 0;
            for (int lane = 0; lane < LANES; lane++) begin
                if (reserve_here[lane]) begin
                    ctrl_d[row].valid       = 1'b1;
                    ctrl_d[row].closed      = 1'b0;
                    ctrl_d[row].serial      = reserve_payload[lane].serial;
                    ctrl_d[row].flags_state = reserve_payload[lane].flags_state;
                    ctrl_d[row].count       = reserve_payload[lane].count;
                end
            end
            // A macro can begin in lane 0 and end in lane 1/2 on the same edge.
            for (int lane = 0; lane < LANES; lane++) begin
                if (close_valid[lane] && close_index[lane] == 6'(row) &&
                    close_owner_matches[lane]) begin
                    ctrl_d[row].closed = 1'b1;
                    ctrl_d[row].count  = close_count[lane];
                end
            end
            if (clear) ctrl_d[row].valid = 1'b0;
        end
        // 21L/93: retain 7-bit row control state after simultaneous ownership transactions.
        always_ff @(posedge clk)
            if (!reset_n) ctrl_q[row] <= '0;
            else ctrl_q[row] <= ctrl_d[row];
        // 21L: the selector and its bank word install on the same edge.
        // Distinct reservations have distinct rows; retain youngest priority.
        always_ff @(posedge clk) begin
            if (reset_n)
                for (int lane = 0; lane < LANES; lane++)
                    if (reserve_here[lane]) payload_writer[row] <= PAYLOAD_WRITER_BITS'(lane);
        end
`ifndef SYNTHESIS
        always_ff @(posedge clk) begin
            if (!reset_n) sim_tag_q[row] <= 16'd0;
            else for (int lane = 0; lane < LANES; lane++)
                if (reserve_here[lane]) sim_tag_q[row] <= reserve_payload[lane].tag;
        end
`endif
    end

`ifndef SYNTHESIS
    // Simulation ownership checks: 21L admission/close and 93 release.
    always_ff @(posedge clk) begin
        if (reset_n && !clear) begin
            for (int lane = 0; lane < LANES; lane++) begin
                if (reserve_valid[lane]) begin
                    assert ((reserve_payload[lane].streaming ? reserve_payload[lane].count == 0 &&
                            reserve_payload[lane].serial : reserve_payload[lane].count != 0 &&
                            reserve_payload[lane].count <= 16) &&
                            reserve_index[lane] == rob_slot(reserve_payload[lane].tag, bias))
                        else $fatal(1, "Invalid macro reservation identity/count");
                    assert (!ctrl_q[reserve_index[lane][ROB_IDX_BITS-1:0]].valid ||
                            (release_valid && release_index == reserve_index[lane] &&
                             release_tag == sim_tag_q[reserve_index[lane][ROB_IDX_BITS-1:0]]) ||
                            (release_valid1 && release_index1 == reserve_index[lane] &&
                             release_tag1 == sim_tag_q[reserve_index[lane][ROB_IDX_BITS-1:0]]) ||
                            (release_valid2 && release_index2 == reserve_index[lane] &&
                             release_tag2 == sim_tag_q[reserve_index[lane][ROB_IDX_BITS-1:0]]))
                        else $fatal(1, "Macro reservation overwrote live context");
                    for (int older = 0; older < lane; older++)
                        assert (!reserve_valid[older] || reserve_index[lane] != reserve_index[older])
                            else $fatal(1, "Macro reservations share a slot");
                end
                if (close_valid[lane]) begin
                    macro_descriptor_t closing;
                    closing = stream_q.valid ? stream_q : entries_q[close_index[lane][ROB_IDX_BITS-1:0]];
                    for (int start = 0; start < LANES; start++)
                        if (reserve_valid[start] && reserve_payload[start].tag == close_tag[lane]) begin
                            closing = reserve_payload[start];
                            closing.valid = 1;
                            closing.closed = 0;
                        end
                    assert (closing.valid && closing.tag == close_tag[lane] && !closing.closed)
                        else $fatal(1, "Macro close lacks an open matching owner");
                    if (!closing.streaming)
                        assert (close_count[lane] != 0 && close_count[lane] <= closing.count)
                            else $fatal(1, "Macro close exceeds its admission budget");
                end
            end
            if (release_valid && !stream_q.valid)
                assert (ctrl_q[release_index[ROB_IDX_BITS-1:0]].valid && sim_tag_q[release_index[ROB_IDX_BITS-1:0]] == release_tag &&
                        ctrl_q[release_index[ROB_IDX_BITS-1:0]].closed)
                    else $fatal(1, "Macro release lacks a closed matching owner");
            if (release_valid1 && !stream_q.valid)
                assert (ctrl_q[release_index1[ROB_IDX_BITS-1:0]].valid && sim_tag_q[release_index1[ROB_IDX_BITS-1:0]] == release_tag1 &&
                        ctrl_q[release_index1[ROB_IDX_BITS-1:0]].closed)
                    else $fatal(1, "Paired macro release lacks a closed matching owner");
            if (release_valid2 && !stream_q.valid)
                assert (ctrl_q[release_index2[ROB_IDX_BITS-1:0]].valid && sim_tag_q[release_index2[ROB_IDX_BITS-1:0]] == release_tag2 &&
                        ctrl_q[release_index2[ROB_IDX_BITS-1:0]].closed)
                    else $fatal(1, "Triple macro release lacks a closed matching owner");
        end
    end
`endif
endmodule
