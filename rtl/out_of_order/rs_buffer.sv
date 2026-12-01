`ifndef Z86_MICROCODE_DIR
`define Z86_MICROCODE_DIR ".build/microcode-rtl"
`endif
// RS buffer: US5721855 Fig. 14 block 1410. Each row holds the entry valid
// bit, micro-op/control/info columns and the source data columns. Fig. 15:
// 21L writes control and PSrcs, 22L writes initial data from ROB/RRF (and
// AIMM/constants), 83L writes WB data where CAM 1420 matched; a dispatched
// row is deallocated. Only explicit insert, accepted dispatch, accepted
// broadcast and squash events change it. Shen & Lipasti §7.4.1 / Fig. 7.14.
// z86: RS_ENTRIES rows (16 FULL / 12 LITE) and three sources (A, B, flags);
// dispatch-only controls sit in distributed RAM beside the FF rows.
//
// Signal map (Fig. 14): entry valid bit, micro-op/control → resident[].valid
// and resident[].u (kind/op/flags_local) plus control_banks (the other
// execute controls); info → resident[].tag/initialized; data → resident[].a/b/f
// and count_packet; CAM write enables → wb_match_* from rs_cam.
// The 21L write carries names only. A producer that broadcasts on its
// consumer's allocation edge has already written the ROB on that edge, so
// the 22H read returns its value to the 22L write (US5721855 Fig. 15).
module rs_buffer
    import z86_pkg::*;
#(
    parameter int LANES         = 1,
    parameter int ENTRIES       = NS,
    parameter int PREVIEW_PORTS = 1,
    parameter int INDEX_BITS    = $clog2(ENTRIES),
    parameter int LANE_BITS     = LANES > 1 ? $clog2(LANES) : 1,
    parameter bit USE_REGISTERED_CTRL_LANE = 1'b0,
    parameter bit EU_BYPASS_FAULT_FREE = 1'b0,
    parameter bit PORT1_32BIT   = 1'b0,
    parameter bit WB_LANE1_32BIT = 1'b0,
    parameter bit USE_WB_VALID_PORT = 1'b0,
    parameter bit USE_REG_AGU_BYPASS = 1'b0,
    parameter bit AGU_LD_BYPASS      = 1'b1,
    parameter bit NARROW_SOURCE_TAGS = 1'b0,
    parameter bit SYNC_WB_BANKS = 1'b0,
    parameter bit SHARED_AGU    = 1'b0
) (
    input  logic clk,
    input  logic reset_n,
    input  logic clear,

    // 21L install (from ALLOC/RAT): one free row per accepted µop; control and
    // PSrc names precede values. The allocation bitmap uses registered rows.
    input  logic [LANES-1:0]      insert_valid,
    input  logic [INDEX_BITS-1:0] insert_index[LANES],
    input  rs_entry_t             insert_entry[LANES],
    input  source_names_t         insert_sources[LANES],
    input  issue_immediate_t      insert_immediate[LANES],
    input  logic [5:0]            insert_macro_slot[LANES],
    output logic [LANES-1:0]      free_valid,
    output logic [INDEX_BITS-1:0] free_index[LANES],

    // 22H/22L source read (ROB/RRF): names registered here at 21L; values
    // return without backpressure. The initial-write slot/tag and AIMM stay
    // private to the RS.
    output source_names_t         source_request[LANES],
    input  source_values_t        source_response[LANES],
    output logic [LANES-1:0]      source_pending,

    // 83L data column writes: accepted WB values, enabled by CAM 1420 lines
    // for resident rows.
    input  logic [WB_LANES-1:0]   wb_bank_valid = '0,
    input  writeback_t            wb_payload[WB_LANES],
    input  logic [WB_LANES-1:0]   wb_match_a[ENTRIES],
    input  logic [WB_LANES-1:0]   wb_match_b[ENTRIES],
    input  logic [WB_LANES-1:0]   wb_match_f[ENTRIES],
    input  logic [WB_LANES-1:0]   agu_wb_sel_a[2] = '{default: '0},
    input  logic [WB_LANES-1:0]   agu_wb_sel_b[2] = '{default: '0},
    input  logic [1:0]            agu_wb_sel_f    = 2'b00,
    input  logic [1:0]            agu_ld_bypass_a = 2'b00,
    input  logic [1:0]            agu_ld_bypass_b = 2'b00,
    input  logic [1:0]            agu_ld_bypass_f = 2'b00,

    // 32 dispatch reads at registered tokens: execute_slot ports (P0, P1, P4)
    // with WB + Stage-33 EU bypass (US6101597) + 3-cycle load-hit bypass,
    // and each port's execute controls.
    input  logic                  eu_bypass0_valid = 1'b0,
    input  writeback_t            eu_bypass0_payload = '0,
    input  logic                  eu_bypass1_valid = 1'b0,
    input  writeback_t            eu_bypass1_payload = '0,
    input  logic                  eu_bypass2_valid = 1'b0,
    input  writeback_t            eu_bypass2_payload = '0,
    input  logic                  eu_bypass2_int_valid = 1'b0,
    input  uop_tag_t              eu_bypass2_int_tag = '0,
    input  logic [63:0]           eu_bypass2_int_data = 64'd0,
    input  logic                  eu_bypass3_valid = 1'b0,
    input  writeback_t            eu_bypass3_payload = '0,
    input  logic [INDEX_BITS-1:0] preview_index[PREVIEW_PORTS],
    output rs_entry_t             preview_entry[PREVIEW_PORTS],
    input  logic [DISPATCH_PORTS-1:0] dispatch_valid_in = '0,
    input  logic [DISPATCH_PORTS-1:0] dispatch_next_take = '0,
    input  logic [INDEX_BITS-1:0] dispatch_next_index[DISPATCH_PORTS] = '{default: '0},
    input  logic [INDEX_BITS-1:0] dispatch_read_index[DISPATCH_PORTS],
    input  logic [LANE_BITS-1:0]  dispatch_control_lane[DISPATCH_PORTS] = '{default: '0},
    output logic [LANE_BITS-1:0]  control_lane[ENTRIES],
    output logic [5:0]            macro_slot[ENTRIES],
    output execute_t              dispatch_control[DISPATCH_PORTS],
    output logic [31:0]           agu_a_data[2],
    output logic [63:0]           agu_b_data[2],
    output logic [1:0]            agu_a_ready,
    output logic [1:0]            agu_b_ready,
    output logic [1:0]            agu_f_ready,
    output logic [1:0]            agu_a_device,

    // 32 release: an accepted dispatch returns its row (full identity checked).
    input  logic [ENTRIES-1:0]    release_valid,
    input  uop_tag_t              release_tag[ENTRIES],

    // Resident rows for 31H ready generation, 1420 CAM and observation. Rows
    // carry only the controls read per row: kind/op for scheduling and
    // flags_local for flag capture. Dispatch-only controls read as zero here.
    output rs_entry_t             resident[ENTRIES]
);
    // -------------------------------------------------------------------------
    // Fig. 14 RS buffer 1410 — rows, control RAM and the 21L->22L source registers
    // -------------------------------------------------------------------------
    rs_entry_t entries_d[ENTRIES];
    rs_entry_t incoming[LANES];

    // Dispatch-only execute controls: written once at 21L, read only through
    // the four registered dispatch tokens. They take no WB capture, CAM or
    // identity check, so they live in distributed RAM beside the FF rows
    // (US5546597 Fig. 4 keeps source-name CAMs apart from the payload).
    // One bank per insert lane; a per-row lane bit selects the last writer.
    typedef struct packed {
        extraction_t a, b;
        logic [1:0] size;
        flag_mask_t mask;
        flag_mask_t required_flags;
        logic high8, counted, alloc_line, cache_maint;
        logic [1:0] merge_mode;
        logic       merge_from_b;
        logic       merge_b_addr;
        logic [3:0] seg;
        address_t address;
    } dispatch_control_t;
    logic [LANE_BITS-1:0] control_lane_q[ENTRIES];
    logic [5:0]           macro_slot_q[ENTRIES];
    assign control_lane = control_lane_q;
    assign macro_slot   = macro_slot_q;
    dispatch_control_t bank_read[LANES][DISPATCH_PORTS];

    function automatic dispatch_control_t control_of(input execute_t u);
        return '{a: u.a, b: u.b, size: u.size, mask: u.mask, required_flags: u.required_flags,
                 high8: u.high8, counted: u.counted, alloc_line: u.alloc_line, cache_maint: u.cache_maint,
                 merge_mode: u.merge_mode, merge_from_b: u.merge_from_b, merge_b_addr: u.merge_b_addr,
                 seg: u.seg, address: u.address};
    endfunction
    function automatic execute_t schedule_controls(input execute_t u);
        execute_t result;
        result = '0;
        result.kind = u.kind;
        result.op = u.op;
        result.flags_read = u.flags_read;
        result.flags_local = u.flags_local;
        result.high8 = u.high8;
        result.counted = u.counted;
        result.reg37_write = u.reg37_write;
        return result;
    endfunction

    // 21L -> 22L input transaction. Keep per-lane read addresses beside the
    // resident CAM names; rereading an indexed RS row would add a mux to 22H.
    logic [LANES-1:0] initial_valid;
    logic [INDEX_BITS-1:0] initial_index[LANES];
    uop_tag_t initial_tag[LANES];
    operand_t initial_a[LANES], initial_b[LANES];
    flag_operand_t initial_f[LANES];
    count_packet_t initial_count_packet[LANES];
    logic [LANES-1:0] initial_a_hit, initial_b_hit, initial_f_hit;
    uop_tag_t expected_a_tag_q[LANES], expected_b_tag_q[LANES], expected_f_tag_q[LANES];
    assign source_pending = initial_valid;


    // -------------------------------------------------------------------------
    // Data-column selection shared by the 22L initial write, 83L WB and 32 read
    // -------------------------------------------------------------------------
    // 22L/83L data selection. A held captured value wins; source names never
    // change after allocation, even when data arrives by a different path.
    // `wb_match` is this source's CAM 1420 line for each WB lane.
    function automatic operand_t capture_source(input operand_t original, input operand_t initial_source,
                                                input logic initialize, input logic [WB_LANES-1:0] wb_match);
        operand_t result;
        result = original;
        // Compare every producer against the registered source name. A captured
        // value wins over the initial read; that read wins over accepted WB.
        if (!original.ready) begin
            if (initialize && initial_source.ready && original.tag == initial_source.tag) begin
                // Names are written only at allocation. Keep source-read data
                // qualification out of the CAM tag register's clock enable.
                result.ready = 1;
                result.data = initial_source.data;
                result.fp_hi = initial_source.fp_hi;
                result.device = initial_source.device;
            end
            else begin
                for (int lane = 0; lane < WB_LANES; lane++) begin
                    if (wb_match[lane]) begin
                        result.ready = 1;
                        result.data = wb_payload[lane].data;
                        result.fp_hi = (WB_LANE1_32BIT && lane == 1) ? fp_hi22_t'('0) : wb_payload[lane].fp_hi;
                        result.device = wb_payload[lane].device;
                    end
                end
            end
        end
        return result;
    endfunction

    function automatic flag_operand_t capture_flags(input flag_operand_t original,
        input flag_operand_t initial_source, input logic initialize, input logic is_local,
        input logic [WB_LANES-1:0] wb_match);
        flag_operand_t result;
        result = original;
        if (!original.ready) begin
            if (initialize && initial_source.ready && original.tag == initial_source.tag) begin
                result.ready = 1;
                result.data = initial_source.data;
                result.flags_valid = initial_source.flags_valid;
            end else begin
                for (int lane = 0; lane < WB_LANES; lane++) begin
                    if (wb_match[lane]) begin
                        result.ready = 1;
                        result.data = is_local ? {1'b0, wb_payload[lane].local_flags.value} :
                            pack_execution_flags(wb_payload[lane].flags);
                        result.flags_valid = is_local ? wb_payload[lane].local_flags.valid : wb_payload[lane].flag_mask;
                    end
                end
            end
        end
        return result;
    endfunction

    // Match the data capture priority exactly: held value, initial read, WB.
    // The count has no independent readiness or producer identity.
    function automatic count_packet_t capture_count(input rs_entry_t entry, input operand_t initial_source,
        input count_packet_t initial_packet, input logic initialize, input logic [WB_LANES-1:0] wb_match_source_a);
        if (entry.a.ready) return entry.count_packet;
        if (initialize && initial_source.ready && entry.a.tag == initial_source.tag) return initial_packet;
        for (int lane = 0; lane < WB_LANES; lane++)
            if (wb_match_source_a[lane])
                return wb_payload[lane].count_packet;
        return entry.count_packet;
    endfunction


    // -------------------------------------------------------------------------
    // Stage 21L — free rows and the control/PSrc write
    // -------------------------------------------------------------------------
    function automatic logic [1:0] cap3_add(input logic [1:0] a, input logic [1:0] b);
        logic [2:0] sum;
        sum = 3'(a) + 3'(b);
        return sum >= 3'd3 ? 2'd3 : sum[1:0];
    endfunction

    function automatic logic [1:0] cap3_count3(input logic [2:0] v);
        case (v)
            3'b000:                  return 2'd0;
            3'b001, 3'b010, 3'b100:  return 2'd1;
            3'b011, 3'b101, 3'b110:  return 2'd2;
            default:                 return 2'd3;
        endcase
    endfunction

    function automatic logic [1:0] cap3_count6(input logic [5:0] v);
        return cap3_add(cap3_count3(v[2:0]), cap3_count3(v[5:3]));
    endfunction

    logic [ENTRIES-1:0] free_mask;
    (* keep = "true" *) logic [1:0] free_cap3;
    // Stage 21: compute 0..3+ free-slot availability in three LUT levels
    // without CARRY8 chains or priority-index sharing.
    always_comb begin : free_count_tree
        logic [23:0] free_padded;
        logic [1:0] c0, c1, c2, c3;
        free_mask = '0;
        for (int row = 0; row < ENTRIES; row++)
            free_mask[row] = !resident[row].valid;
        free_padded = 24'(free_mask);
        c0 = cap3_count6(free_padded[5:0]);
        c1 = cap3_count6(free_padded[11:6]);
        c2 = cap3_count6(free_padded[17:12]);
        c3 = cap3_count6(free_padded[23:18]);
        free_cap3 = cap3_add(cap3_add(c0, c1), cap3_add(c2, c3));
        for (int lane = 0; lane < LANES; lane++)
            free_valid[lane] = free_cap3 > 2'(lane);
    end

    // Stage 21: select lowest LANES free physical indices from registered state.
    always_comb begin : free_slots
        logic [ENTRIES-1:0] rem, sel;
        rem = free_mask;
        free_index = '{default: '0};
        for (int lane = 0; lane < LANES; lane++) begin
            sel = '0;
            for (int row = 0; row < ENTRIES; row++) begin
                sel[row] = rem[row] && ((rem & ((ENTRIES'(1) << row) - ENTRIES'(1))) == '0);
            end
            for (int row = 0; row < ENTRIES; row++)
                if (sel[row]) free_index[lane] |= INDEX_BITS'(row);
            rem &= ~sel;
        end
    end
    // 21L: keep `control_banks` in distributed LUTRAM so Stage-31L scheduler
    // outputs stay off control BRAM ADDRB.
    for (genvar lane = 0; lane < LANES; lane++) begin : control_banks
        (* ram_style = "distributed" *) logic [$bits(dispatch_control_t)-1:0] words[ENTRIES];
        always_ff @(posedge clk)
            if (insert_valid[lane]) words[insert_index[lane]] <= control_of(insert_entry[lane].u);
        // 32: one asynchronous read per registered active dispatch token.
        for (genvar port = 0; port < DISPATCH_PORTS; port++) begin : reads
            if ((SINGLE_ALU && port == PORT_P1) || (SHARED_AGU && port == PORT_P3)) begin : unused_ctrl_rd
                assign bank_read[lane][port] = '0;
            end else begin : active_ctrl_rd
                assign bank_read[lane][port] = dispatch_control_t'(words[dispatch_read_index[port]]);
            end
        end
    end
    // 21L: record which bank holds each row and its macro_table slot; a younger lane wins, as rows do.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            for (int row = 0; row < ENTRIES; row++) begin
                control_lane_q[row] <= '0;
                macro_slot_q[row]   <= 6'd0;
            end
        end else begin
            for (int lane = 0; lane < LANES; lane++)
                if (insert_valid[lane]) begin
                    control_lane_q[insert_index[lane]] <= LANE_BITS'(lane);
                    macro_slot_q[insert_index[lane]]   <= insert_macro_slot[lane];
                end
        end
    end
    // 21L control/PSrc write (Fig. 15): names only; data columns start empty
    // and the 22L initial write fills them. A producer broadcasting on this
    // edge writes its ROB result on the same edge, so the 22H read returns
    // it; rs.sv checks that invariant in simulation.
    localparam int CAM_TAG_BITS = (NR <= 16) ? 5 : (NR <= 32) ? 6 : 7;
    function automatic uop_tag_t pack_src_tag(input uop_tag_t t);
`ifdef SYNTHESIS
        return NARROW_SOURCE_TAGS ?
            uop_tag_t'({{(16 - CAM_TAG_BITS - 1){1'b0}}, |t, t[CAM_TAG_BITS-1:0]}) : t;
`else
        return t;
`endif
    endfunction
    function automatic logic src_tag_eq(input uop_tag_t src_tag, input uop_tag_t prod_tag);
        if (NARROW_SOURCE_TAGS) begin
`ifdef SYNTHESIS
            return src_tag[CAM_TAG_BITS] && (src_tag[CAM_TAG_BITS-1:0] == prod_tag[CAM_TAG_BITS-1:0]);
`else
            return (|src_tag) && (src_tag[CAM_TAG_BITS-1:0] == prod_tag[CAM_TAG_BITS-1:0]);
`endif
        end else begin
            return src_tag == prod_tag;
        end
    endfunction
    for (genvar lane = 0; lane < LANES; lane++) begin : insertion
        always_comb begin
            incoming[lane] = '0;
            incoming[lane].valid = 1;
            incoming[lane].initialized = insert_entry[lane].initialized;
            incoming[lane].port1 = insert_entry[lane].port1;
            incoming[lane].tag = insert_entry[lane].tag;
            incoming[lane].u = schedule_controls(insert_entry[lane].u);
            incoming[lane].a.tag = pack_src_tag(insert_entry[lane].a.tag);
            incoming[lane].b.tag = pack_src_tag(insert_entry[lane].b.tag);
            incoming[lane].f.tag = pack_src_tag(insert_entry[lane].f.tag);
        end
    end


    // -------------------------------------------------------------------------
    // Stage 21L -> 22H/22L — source names, AIMM/constants and initial values
    // -------------------------------------------------------------------------
    for (genvar lane = 0; lane < LANES; lane++) begin : source_input
        logic [31:0] immediate_q;
        logic [63:0] constant_data, literal;
        logic rom_q, a_payload_q, b_payload_q, constant_valid;

        // 21L launches the synchronous constant read; its output and AIMM
        // reach the 22H input mux together. US5673427 Fig. 6, issue-width ports.
        constant_table #(.IMAGE_DIR(`Z86_MICROCODE_DIR)) constants (
            .clk,
            .enable  (insert_valid[lane]),
            .address (insert_immediate[lane].value[8:0]),
            .data    (constant_data),
            .valid   (constant_valid)
        );

        // 21L: capture accepted source names, AIMM and the reserved RS owner.
        // A newer admission stall cannot delay this transaction's 22L write.
        always_ff @(posedge clk) begin
            if (!reset_n || clear) begin
                initial_valid[lane] <= 0;
                initial_index[lane] <= 0;
                initial_tag[lane] <= 0;
                expected_a_tag_q[lane] <= '0;
                expected_b_tag_q[lane] <= '0;
                expected_f_tag_q[lane] <= '0;
                source_request[lane] <= '0;
                immediate_q <= 0;
                rom_q <= 0;
                a_payload_q <= 0;
                b_payload_q <= 0;
            end else begin
                initial_valid[lane] <= insert_valid[lane];
                if (insert_valid[lane]) begin
                    initial_index[lane] <= insert_index[lane];
                    initial_tag[lane] <= insert_entry[lane].tag;
                    expected_a_tag_q[lane] <= insert_entry[lane].a.tag;
                    expected_b_tag_q[lane] <= insert_entry[lane].b.tag;
                    expected_f_tag_q[lane] <= insert_entry[lane].f.tag;
                    source_request[lane] <= insert_sources[lane];
                    immediate_q <= insert_immediate[lane].value;
                    rom_q <= insert_immediate[lane].rom;
                    a_payload_q <= insert_immediate[lane].a_payload;
                    b_payload_q <= insert_immediate[lane].b_payload;
                end
            end
        end

        // 22H: ROB has selected register values/validity. Join the parallel
        // immediate path here (US5452426 Fig. 5 muxes 94/96). Both operands
        // may share AIMM; LITERAL_ZERO must never select CROM[0].
        always_comb begin
            literal = rom_q ? constant_data : {32'd0, immediate_q};
            initial_a[lane] = source_response[lane].a;
            initial_b[lane] = source_response[lane].b;
            if (source_request[lane].a.imm)
                initial_a[lane] = '{ready:1, tag:0, data:a_payload_q ? literal : 64'd0, fp_hi:'0, device:0};
            if (source_request[lane].b.imm)
                initial_b[lane] = '{ready:1, tag:0, data:b_payload_q ? literal : 64'd0, fp_hi:'0, device:0};
            initial_f[lane] = source_response[lane].f;
            initial_count_packet[lane] = source_response[lane].count_packet;
            initial_a_hit[lane] = NARROW_SOURCE_TAGS ? initial_a[lane].ready :
                (initial_a[lane].ready && initial_a[lane].tag == expected_a_tag_q[lane]);
            initial_b_hit[lane] = NARROW_SOURCE_TAGS ? initial_b[lane].ready :
                (initial_b[lane].ready && initial_b[lane].tag == expected_b_tag_q[lane]);
            initial_f_hit[lane] = NARROW_SOURCE_TAGS ? initial_f[lane].ready :
                (initial_f[lane].ready && initial_f[lane].tag == expected_f_tag_q[lane]);
        end

`ifndef SYNTHESIS
        // Stage-boundary monitors: fixed delivery, full identity, no replay.
        assert property (@(posedge clk) disable iff (!reset_n || clear)
            insert_valid[lane] |=> initial_valid[lane] &&
                initial_tag[lane] == $past(insert_entry[lane].tag) &&
                initial_index[lane] == $past(insert_index[lane]))
            else $fatal(1, "Stage-21 acceptance lost its stage-22 RS owner");
        assert property (@(posedge clk) disable iff (!reset_n || clear)
            !insert_valid[lane] |=> !initial_valid[lane])
            else $fatal(1, "Stage-22 source transaction replayed without acceptance");
        always_ff @(posedge clk) if (reset_n && !clear) begin
            if (NARROW_SOURCE_TAGS && initial_valid[lane]) begin
                if (initial_a[lane].ready)
                    assert (initial_a[lane].tag == expected_a_tag_q[lane])
                        else $fatal(1, "Stage-22 initial A tag diverged from expected RS PSrc");
                if (initial_b[lane].ready)
                    assert (initial_b[lane].tag == expected_b_tag_q[lane])
                        else $fatal(1, "Stage-22 initial B tag diverged from expected RS PSrc");
                if (initial_f[lane].ready)
                    assert (initial_f[lane].tag == expected_f_tag_q[lane])
                        else $fatal(1, "Stage-22 initial F tag diverged from expected RS PSrc");
                if (!resident[initial_index[lane]].initialized)
                    assert (resident[initial_index[lane]].valid &&
                            resident[initial_index[lane]].tag == initial_tag[lane])
                        else $fatal(1, "Stage-22 initial owner tag diverged from uninitialized RS row");
            end
            if (insert_valid[lane]) begin
                assert ((insert_sources[lane].a.imm ||
                         (insert_sources[lane].a.name.rrf &&
                          insert_sources[lane].a.name.address == 16'(REG_FP_IP_STATE)) ||
                         int'(insert_sources[lane].a.name.address) <
                         (insert_sources[lane].a.name.rrf ? NLOG : UOP_TAG_LIMIT + 1)) &&
                        (insert_sources[lane].b.imm ||
                         (insert_sources[lane].b.name.rrf &&
                          insert_sources[lane].b.name.address == 16'(REG_FP_IP_STATE)) ||
                         int'(insert_sources[lane].b.name.address) <
                         (insert_sources[lane].b.name.rrf ? NLOG : UOP_TAG_LIMIT + 1)))
                    else $fatal(1, "PSrc exceeds selected RRF/ROB address space");
                if (insert_immediate[lane].rom)
                    assert ((insert_sources[lane].a.imm && insert_immediate[lane].a_payload) ||
                            (insert_sources[lane].b.imm && insert_immediate[lane].b_payload))
                        else $fatal(1, "Constant-table index on a uop with no literal operand");
            end
            if (initial_valid[lane] && rom_q)
                assert (constant_valid) else $fatal(1, "Stage-22 constant response is invalid");
        end
`endif
    end


    // -------------------------------------------------------------------------
    // Stages 22L/83L/32 — row transactions, release, clear and storage
    // -------------------------------------------------------------------------
    // 22L: store Stage-22 initial operands in per-lane distributed LUTRAM banks
    // (one write port per lane, fanout 1 instead of fanning 384 wires across 20 FF rows).
    // 83L: store WB-captured operands in 3 single-write-port 128-entry ROB-tag-indexed
    // distributed LUTRAM banks (`wb_payload[lane].tag[6:0]`), eliminating 3,700 WB FFs,
    // 20x185 3:1 write muxes, and 5x20:1 read muxes. Because consumer R and producer P
    // coexist in the NR=40 ROB at allocation (`R.tag - P <= 39`) and younger producer Q
    // coexists with R (`Q - R.tag <= 39`), `Q - P <= 78 < 128`, so `P[6:0]` cannot be
    // overwritten while R stays resident in RS (checked by simulation assertion below).
    // Per-row 3-bit source selectors (`0..2` = init bank, `4..6` = WB bank) resolve Stage-32 reads.
    localparam int WB_BANK_DEPTH = (NR <= 16) ? 32 : (NR <= 32) ? 64 : 128;
    localparam int WB_IDX_BITS   = $clog2(WB_BANK_DEPTH);
    logic [ENTRIES-1:0] a_src_we, b_src_we, f_src_we;
    logic [2:0]         a_src_d[ENTRIES], b_src_d[ENTRIES], f_src_d[ENTRIES];
    logic [2:0]         a_src_q[ENTRIES], b_src_q[ENTRIES], f_src_q[ENTRIES];
    logic [WB_LANES-1:0] wb_bank_we;
    logic [WB_IDX_BITS-1:0] preview_a_tag[PREVIEW_PORTS], preview_b_tag[PREVIEW_PORTS], preview_f_tag[PREVIEW_PORTS];
    logic [WB_IDX_BITS-1:0] agu_a_tag[2], agu_b_tag[2];
    logic [63:0] init_a_preview[LANES][PREVIEW_PORTS];
    logic [63:0] init_b_preview[LANES][PREVIEW_PORTS];
    fp_hi22_t    init_a_fp_preview[LANES][PREVIEW_PORTS];
    fp_hi22_t    init_b_fp_preview[LANES][PREVIEW_PORTS];
    logic [12:0] init_f_preview[LANES][PREVIEW_PORTS];
    logic [31:0] init_a_agu[LANES][2];
    logic [63:0] init_b_agu[LANES][2];
    logic [63:0] wb_a_preview[WB_LANES][PREVIEW_PORTS];
    logic [63:0] wb_b_preview[WB_LANES][PREVIEW_PORTS];
    fp_hi22_t    wb_a_fp_preview[WB_LANES][PREVIEW_PORTS];
    fp_hi22_t    wb_b_fp_preview[WB_LANES][PREVIEW_PORTS];
    logic [24:0] wb_f_preview[WB_LANES][PREVIEW_PORTS];
    logic [31:0] wb_a_agu[WB_LANES][2];
    logic [63:0] wb_b_agu[WB_LANES][2];
`ifndef SYNTHESIS
    logic [63:0] sim_init_a_all[LANES][ENTRIES];
    logic [63:0] sim_init_b_all[LANES][ENTRIES];
    fp_hi22_t    sim_init_a_fp_all[LANES][ENTRIES];
    fp_hi22_t    sim_init_b_fp_all[LANES][ENTRIES];
    logic [12:0] sim_init_f_all[LANES][ENTRIES];
    logic [63:0] sim_wb_data_all[WB_LANES][WB_BANK_DEPTH];
    fp_hi22_t    sim_wb_fp_all[WB_LANES][WB_BANK_DEPTH];
    logic [24:0] sim_wb_f_all[WB_LANES][WB_BANK_DEPTH];
    logic [WB_IDX_BITS-1:0] sim_a_tag7_q[ENTRIES], sim_b_tag7_q[ENTRIES], sim_f_tag7_q[ENTRIES];
    logic                   sim_f_local_q[ENTRIES];
`endif
    // 83L: per-lane WB LUTRAM write enable (direct wb_bank_valid in core; unready-capture match-OR in unit tests).
    always_comb begin : wb_bank_write_enables
        for (int lane = 0; lane < WB_LANES; lane++) begin
            logic any_m;
            any_m = 1'b0;
            for (int row = 0; row < ENTRIES; row++)
                any_m |= resident[row].valid &&
                    ((!resident[row].a.ready && wb_match_a[row][lane]) ||
                     (!resident[row].b.ready && wb_match_b[row][lane]) ||
                     (!resident[row].f.ready && wb_match_f[row][lane]));
            wb_bank_we[lane] = USE_WB_VALID_PORT ?
                (wb_bank_valid[lane] && wb_payload[lane].fault == 8'd0) :
                ((wb_bank_valid[lane] && wb_payload[lane].fault == 8'd0) || any_m);
        end
    end
    // 31L/32: narrow ROB-tag indices for WB dispatch reads (current token + Stage-31L next token).
    // Pre-index scheduled vs held preview tags in parallel before late `dispatch_next_take`
    // so only a single 2:1 LUT sits between `dispatch_next_take` and BRAM ADDRARDADDR.
    logic [WB_IDX_BITS-1:0] next_a_tag[PREVIEW_PORTS], next_b_tag[PREVIEW_PORTS], next_f_tag[PREVIEW_PORTS];
    logic [WB_IDX_BITS-1:0] sel_prev_a_tag[PREVIEW_PORTS], sel_prev_b_tag[PREVIEW_PORTS], sel_prev_f_tag[PREVIEW_PORTS];
    logic [WB_IDX_BITS-1:0] next_agu_a_tag[2], next_agu_b_tag[2];
    for (genvar p = 0; p < PREVIEW_PORTS; p++) begin : wb_preview_tags
        localparam int DISP_PORT = (p == 0) ? PORT_P0 : (p == 1) ? PORT_P1 : PORT_P4;
        assign preview_a_tag[p]  = resident[preview_index[p]].a.tag[WB_IDX_BITS-1:0];
        assign preview_b_tag[p]  = resident[preview_index[p]].b.tag[WB_IDX_BITS-1:0];
        assign preview_f_tag[p]  = resident[preview_index[p]].f.tag[WB_IDX_BITS-1:0];
        assign sel_prev_a_tag[p] = resident[dispatch_next_index[DISP_PORT]].a.tag[WB_IDX_BITS-1:0];
        assign sel_prev_b_tag[p] = resident[dispatch_next_index[DISP_PORT]].b.tag[WB_IDX_BITS-1:0];
        assign sel_prev_f_tag[p] = resident[dispatch_next_index[DISP_PORT]].f.tag[WB_IDX_BITS-1:0];
        assign next_a_tag[p]     = dispatch_next_take[DISP_PORT] ? sel_prev_a_tag[p] : preview_a_tag[p];
        assign next_b_tag[p]     = dispatch_next_take[DISP_PORT] ? sel_prev_b_tag[p] : preview_b_tag[p];
        assign next_f_tag[p]     = dispatch_next_take[DISP_PORT] ? sel_prev_f_tag[p] : preview_f_tag[p];
    end
    logic [INDEX_BITS-1:0] eff_agu_idx[2];
    logic [WB_IDX_BITS-1:0] sel_agu_a_tag[2], sel_agu_b_tag[2];
    assign eff_agu_idx[0] = dispatch_next_take[PORT_P2] ? dispatch_next_index[PORT_P2] : dispatch_read_index[PORT_P2];
    assign eff_agu_idx[1] = dispatch_next_take[PORT_P3] ? dispatch_next_index[PORT_P3] : dispatch_read_index[PORT_P3];
    assign agu_a_tag[0] = resident[dispatch_read_index[PORT_P2]].a.tag[WB_IDX_BITS-1:0];
    assign agu_a_tag[1] = resident[dispatch_read_index[PORT_P3]].a.tag[WB_IDX_BITS-1:0];
    assign agu_b_tag[0] = resident[dispatch_read_index[PORT_P2]].b.tag[WB_IDX_BITS-1:0];
    assign agu_b_tag[1] = resident[dispatch_read_index[PORT_P3]].b.tag[WB_IDX_BITS-1:0];
    // 31L: pre-index scheduled vs held AGU tags in parallel before late `dispatch_next_take[P2/P3]`
    // so AGU->MOB->address_ready->dispatch_ready only traverses a single 2:1 LUT before BRAM ADDRARDADDR.
    assign sel_agu_a_tag[0] = resident[dispatch_next_index[PORT_P2]].a.tag[WB_IDX_BITS-1:0];
    assign sel_agu_a_tag[1] = resident[dispatch_next_index[PORT_P3]].a.tag[WB_IDX_BITS-1:0];
    assign sel_agu_b_tag[0] = resident[dispatch_next_index[PORT_P2]].b.tag[WB_IDX_BITS-1:0];
    assign sel_agu_b_tag[1] = resident[dispatch_next_index[PORT_P3]].b.tag[WB_IDX_BITS-1:0];
    assign next_agu_a_tag[0] = dispatch_next_take[PORT_P2] ? sel_agu_a_tag[0] : agu_a_tag[0];
    assign next_agu_a_tag[1] = dispatch_next_take[PORT_P3] ? sel_agu_a_tag[1] : agu_a_tag[1];
    assign next_agu_b_tag[0] = dispatch_next_take[PORT_P2] ? sel_agu_b_tag[0] : agu_b_tag[0];
    assign next_agu_b_tag[1] = dispatch_next_take[PORT_P3] ? sel_agu_b_tag[1] : agu_b_tag[1];

    // 83L -> 32H: shared write-first shadow outputs and per-port bypass flags folded
    // directly into Stage-32H 16:1 MUXF8 slots 13..15 (avoids 11 separate 2:1 bypass muxes).
    logic [31:0] wb_prev_lo_q[WB_LANES], wb_prev_hi_q[WB_LANES];
    fp_hi22_t    wb_prev_fp_q[WB_LANES];
    logic [24:0] wb_prev_f_q[WB_LANES];
    logic        wb_a_prev_byp_q[WB_LANES][PREVIEW_PORTS];
    logic        wb_b_prev_byp_q[WB_LANES][PREVIEW_PORTS];
    logic        wb_f_prev_byp_q[WB_LANES][PREVIEW_PORTS];
    logic        wb_a_agu_byp_q[WB_LANES][2];
    logic        wb_b_agu_byp_q[WB_LANES][2];

    localparam bit COMPACT_MUX8 = (LANES == 1) && (WB_LANES == 2) && SINGLE_ALU && SHARED_AGU;
    for (genvar lane = 0; lane < WB_LANES; lane++) begin : wb_data_banks
        logic [WB_IDX_BITS-1:0] w_idx;
        logic [31:0] w_lo, w_hi;
        fp_hi22_t    w_fp;
        logic [24:0] w_f;
        assign w_idx  = wb_payload[lane].tag[WB_IDX_BITS-1:0];
        assign w_lo   = wb_payload[lane].data[31:0];
        assign w_hi   = (WB_LANE1_32BIT && lane == 1) ? 32'd0 : wb_payload[lane].data[63:32];
        assign w_fp   = (WB_LANE1_32BIT && lane == 1) ? fp_hi22_t'('0) : wb_payload[lane].fp_hi;
        assign w_f    = {wb_payload[lane].local_flags.value, wb_payload[lane].local_flags.valid,
                         pack_execution_flags(wb_payload[lane].flags), wb_payload[lane].flag_mask};

        if (SYNC_WB_BANKS) begin : sync_bram
            // 83L -> 32H: 1-cycle shared write-first bypass shadow per WB lane so
            // back-to-back Stage-31L SDP BRAM reads hitting same-edge WB writes
            // return fresh data without READ_FIRST staleness.
            logic [31:0] prev_lo_q, prev_hi_q;
            fp_hi22_t    prev_fp_q;
            logic [24:0] prev_f_q;
            always_ff @(posedge clk) begin : capture_wb_prev
                if (wb_bank_we[lane]) begin
                    prev_lo_q <= w_lo;
                    prev_hi_q <= w_hi;
                    prev_fp_q <= w_fp;
                    prev_f_q  <= w_f;
                end
            end
            assign wb_prev_lo_q[lane] = prev_lo_q;
            assign wb_prev_hi_q[lane] = prev_hi_q;
            assign wb_prev_fp_q[lane] = prev_fp_q;
            assign wb_prev_f_q[lane]  = prev_f_q;

            for (genvar p = 0; p < PREVIEW_PORTS; p++) begin : sync_preview
                localparam bit INLINE_PREV_BYP = COMPACT_MUX8 && (p != 2 || RS_STD_EU_BYPASS);
                if (SINGLE_ALU && p == 1) begin : p1_unused
                    assign wb_a_preview[lane][p]    = 64'd0;
                    assign wb_a_fp_preview[lane][p] = fp_hi22_t'('0);
                    assign wb_a_prev_byp_q[lane][p] = 1'b0;
                    assign wb_b_preview[lane][p]    = 64'd0;
                    assign wb_b_fp_preview[lane][p] = fp_hi22_t'('0);
                    assign wb_f_preview[lane][p]    = 25'd0;
                    assign wb_b_prev_byp_q[lane][p] = 1'b0;
                    assign wb_f_prev_byp_q[lane][p] = 1'b0;
                end else begin : p_active
                if (!(PORT1_32BIT && p == 1) && !(WB_LANE1_32BIT && lane == 1)) begin : a_wide
                    (* ram_style = "block" *) logic [31:0]                  a_lo_ram[WB_BANK_DEPTH];
                    (* ram_style = "block" *) logic [31:0]                  a_hi_ram[WB_BANK_DEPTH];
                    (* ram_style = "block" *) logic [$bits(fp_hi22_t)-1:0]  a_fp_ram[WB_BANK_DEPTH];
                    logic [31:0]                  a_lo_q, a_hi_q;
                    logic [$bits(fp_hi22_t)-1:0]  a_fp_raw_q;
                    fp_hi22_t                     a_fp_q;
                    logic a_byp_q;
`ifndef SYNTHESIS
                    initial for (int i = 0; i < WB_BANK_DEPTH; i++) begin
                        a_lo_ram[i] = '0;
                        a_hi_ram[i] = '0;
                        a_fp_ram[i] = '0;
                    end
`endif
                    // 83L write / 31L->32H sync 36b RAMB18 SDP BRAM read for wide operand A (P0/P4).
                    always_ff @(posedge clk) begin : a_wide_rw
                        if (wb_bank_we[lane]) begin
                            a_lo_ram[w_idx] <= w_lo;
                            a_hi_ram[w_idx] <= w_hi;
                            a_fp_ram[w_idx] <= w_fp;
                        end
                        a_lo_q     <= a_lo_ram[next_a_tag[p]];
                        a_hi_q     <= a_hi_ram[next_a_tag[p]];
                        a_fp_raw_q <= a_fp_ram[next_a_tag[p]];
                        a_byp_q    <= wb_bank_we[lane] && (w_idx == next_a_tag[p]);
                    end
                    assign a_fp_q = fp_hi22_t'(a_fp_raw_q);
                    assign wb_a_preview[lane][p]    = (INLINE_PREV_BYP && a_byp_q) ? {prev_hi_q, prev_lo_q} : {a_hi_q, a_lo_q};
                    assign wb_a_fp_preview[lane][p] = (INLINE_PREV_BYP && a_byp_q) ? prev_fp_q              : a_fp_q;
                    assign wb_a_prev_byp_q[lane][p] = INLINE_PREV_BYP ? 1'b0 : a_byp_q;
                end else begin : a_lo32
                    (* ram_style = "block" *) logic [31:0] a_ram[WB_BANK_DEPTH];
                    logic [31:0] a_rdata_q;
                    logic a_byp_q;
`ifndef SYNTHESIS
                    initial for (int i = 0; i < WB_BANK_DEPTH; i++) a_ram[i] = '0;
`endif
                    // 83L write / 31L->32H sync SDP BRAM read for 32-bit operand A.
                    always_ff @(posedge clk) begin : a_lo_rw
                        if (wb_bank_we[lane]) a_ram[w_idx] <= w_lo;
                        a_rdata_q <= a_ram[next_a_tag[p]];
                        a_byp_q   <= wb_bank_we[lane] && (w_idx == next_a_tag[p]);
                    end
                    assign wb_a_preview[lane][p]    = {32'd0, (INLINE_PREV_BYP && a_byp_q) ? prev_lo_q : a_rdata_q};
                    assign wb_a_fp_preview[lane][p] = fp_hi22_t'('0);
                    assign wb_a_prev_byp_q[lane][p] = INLINE_PREV_BYP ? 1'b0 : a_byp_q;
                end

                if (p == 2) begin : b_f_unused
                    assign wb_b_preview[lane][p]    = 64'd0;
                    assign wb_b_fp_preview[lane][p] = fp_hi22_t'('0);
                    assign wb_f_preview[lane][p]    = 25'd0;
                    assign wb_b_prev_byp_q[lane][p] = 1'b0;
                    assign wb_f_prev_byp_q[lane][p] = 1'b0;
                end else begin : b_f_active
                    if (!(PORT1_32BIT && p == 1) && !(WB_LANE1_32BIT && lane == 1)) begin : b_wide
                        (* ram_style = "block" *) logic [31:0]                  b_lo_ram[WB_BANK_DEPTH];
                        (* ram_style = "block" *) logic [31:0]                  b_hi_ram[WB_BANK_DEPTH];
                        (* ram_style = "block" *) logic [$bits(fp_hi22_t)-1:0]  b_fp_ram[WB_BANK_DEPTH];
                        logic [31:0]                  b_lo_q, b_hi_q;
                        logic [$bits(fp_hi22_t)-1:0]  b_fp_raw_q;
                        fp_hi22_t                     b_fp_q;
                        logic b_byp_q;
`ifndef SYNTHESIS
                        initial for (int i = 0; i < WB_BANK_DEPTH; i++) begin
                            b_lo_ram[i] = '0;
                            b_hi_ram[i] = '0;
                            b_fp_ram[i] = '0;
                        end
`endif
                        // 83L write / 31L->32H sync 36b RAMB18 SDP BRAM read for wide operand B (P0).
                        always_ff @(posedge clk) begin : b_wide_rw
                            if (wb_bank_we[lane]) begin
                                b_lo_ram[w_idx] <= w_lo;
                                b_hi_ram[w_idx] <= w_hi;
                                b_fp_ram[w_idx] <= w_fp;
                            end
                            b_lo_q     <= b_lo_ram[next_b_tag[p]];
                            b_hi_q     <= b_hi_ram[next_b_tag[p]];
                            b_fp_raw_q <= b_fp_ram[next_b_tag[p]];
                            b_byp_q    <= wb_bank_we[lane] && (w_idx == next_b_tag[p]);
                        end
                        assign b_fp_q = fp_hi22_t'(b_fp_raw_q);
                        assign wb_b_preview[lane][p]    = (INLINE_PREV_BYP && b_byp_q) ? {prev_hi_q, prev_lo_q} : {b_hi_q, b_lo_q};
                        assign wb_b_fp_preview[lane][p] = (INLINE_PREV_BYP && b_byp_q) ? prev_fp_q              : b_fp_q;
                        assign wb_b_prev_byp_q[lane][p] = INLINE_PREV_BYP ? 1'b0 : b_byp_q;
                    end else begin : b_lo32
                        (* ram_style = "block" *) logic [31:0] b_ram[WB_BANK_DEPTH];
                        logic [31:0] b_rdata_q;
                        logic b_byp_q;
`ifndef SYNTHESIS
                        initial for (int i = 0; i < WB_BANK_DEPTH; i++) b_ram[i] = '0;
`endif
                        // 83L write / 31L->32H sync SDP BRAM read for 32-bit operand B.
                        always_ff @(posedge clk) begin : b_lo_rw
                            if (wb_bank_we[lane]) b_ram[w_idx] <= w_lo;
                            b_rdata_q <= b_ram[next_b_tag[p]];
                            b_byp_q   <= wb_bank_we[lane] && (w_idx == next_b_tag[p]);
                        end
                        assign wb_b_preview[lane][p]    = {32'd0, (INLINE_PREV_BYP && b_byp_q) ? prev_lo_q : b_rdata_q};
                        assign wb_b_fp_preview[lane][p] = fp_hi22_t'('0);
                        assign wb_b_prev_byp_q[lane][p] = INLINE_PREV_BYP ? 1'b0 : b_byp_q;
                    end

                    (* ram_style = "block" *) logic [24:0] f_ram[WB_BANK_DEPTH];
                    logic [24:0] f_rdata_q;
                    logic f_byp_q;
`ifndef SYNTHESIS
                    initial for (int i = 0; i < WB_BANK_DEPTH; i++) f_ram[i] = '0;
`endif
                    // 83L write / 31L->32H sync SDP BRAM read for flags (P0/P1).
                    always_ff @(posedge clk) begin : f_rw
                        if (wb_bank_we[lane]) f_ram[w_idx] <= w_f;
                        f_rdata_q <= f_ram[next_f_tag[p]];
                        f_byp_q   <= wb_bank_we[lane] && (w_idx == next_f_tag[p]);
                    end
                    assign wb_f_preview[lane][p]    = (INLINE_PREV_BYP && f_byp_q) ? prev_f_q : f_rdata_q;
                    assign wb_f_prev_byp_q[lane][p] = INLINE_PREV_BYP ? 1'b0 : f_byp_q;
                end
                end
            end

            for (genvar a = 0; a < 2; a++) begin : sync_agu
                if (!SHARED_AGU || a == 0) begin : gen_agu
                    (* ram_style = "block" *) logic [31:0] agu_a_ram[WB_BANK_DEPTH];
                    (* ram_style = "block" *) logic [31:0] agu_b_ram[WB_BANK_DEPTH];
                    logic [31:0] agu_a_rdata_q, agu_b_rdata_q;
                    logic agu_a_byp_q, agu_b_byp_q;
`ifndef SYNTHESIS
                    initial for (int i = 0; i < WB_BANK_DEPTH; i++) begin
                        agu_a_ram[i] = '0;
                        agu_b_ram[i] = '0;
                    end
`endif
                    // 83L write / 31L->32H sync SDP BRAM read for AGU P2/P3 32-bit operands.
                    always_ff @(posedge clk) begin : agu_rw
                        if (wb_bank_we[lane]) begin
                            agu_a_ram[w_idx] <= w_lo;
                            agu_b_ram[w_idx] <= w_lo;
                        end
                        agu_a_rdata_q <= agu_a_ram[next_agu_a_tag[a]];
                        agu_b_rdata_q <= agu_b_ram[next_agu_b_tag[a]];
                        agu_a_byp_q   <= wb_bank_we[lane] && (w_idx == next_agu_a_tag[a]);
                        agu_b_byp_q   <= wb_bank_we[lane] && (w_idx == next_agu_b_tag[a]);
                    end
                    assign wb_a_agu[lane][a]      = agu_a_rdata_q;
                    assign wb_b_agu[lane][a]      = {32'd0, agu_b_rdata_q};
                    assign wb_a_agu_byp_q[lane][a] = agu_a_byp_q;
                    assign wb_b_agu_byp_q[lane][a] = agu_b_byp_q;
                end else begin : tie_agu
                    assign wb_a_agu[lane][a]       = 32'd0;
                    assign wb_b_agu[lane][a]       = 64'd0;
                    assign wb_a_agu_byp_q[lane][a] = 1'b0;
                    assign wb_b_agu_byp_q[lane][a] = 1'b0;
                end
            end
`ifndef SYNTHESIS
            always_ff @(posedge clk) begin : sim_wb_shadow
                if (!reset_n) begin
                    for (int s = 0; s < WB_BANK_DEPTH; s++) begin
                        sim_wb_data_all[lane][s] <= 64'd0;
                        sim_wb_fp_all[lane][s]   <= '0;
                        sim_wb_f_all[lane][s]    <= 25'd0;
                    end
                end else if (wb_bank_we[lane]) begin
                    sim_wb_data_all[lane][w_idx] <= {w_hi, w_lo};
                    sim_wb_fp_all[lane][w_idx]   <= w_fp;
                    sim_wb_f_all[lane][w_idx]    <= w_f;
                end
            end
`endif
        end else begin : async_lutram
            assign wb_prev_lo_q[lane] = 32'd0;
            assign wb_prev_hi_q[lane] = 32'd0;
            assign wb_prev_fp_q[lane] = fp_hi22_t'('0);
            assign wb_prev_f_q[lane]  = 25'd0;
            for (genvar p = 0; p < PREVIEW_PORTS; p++) begin : no_byp_p
                assign wb_a_prev_byp_q[lane][p] = 1'b0;
                assign wb_b_prev_byp_q[lane][p] = 1'b0;
                assign wb_f_prev_byp_q[lane][p] = 1'b0;
            end
            for (genvar a = 0; a < 2; a++) begin : no_byp_a
                assign wb_a_agu_byp_q[lane][a] = 1'b0;
                assign wb_b_agu_byp_q[lane][a] = 1'b0;
            end
            (* ram_style = "distributed" *) logic [31:0] lo_ram[WB_BANK_DEPTH];
            (* ram_style = "distributed" *) logic [24:0] f_ram[WB_BANK_DEPTH];
            // 83L: single-write-port 128-entry LUTRAM capture of WB lower-32 data and both flag roles.
            always_ff @(posedge clk) begin : write_wb_lo_f
                if (wb_bank_we[lane]) begin
                    lo_ram[w_idx] <= w_lo;
                    f_ram[w_idx]  <= w_f;
                end
            end
            if (!(WB_LANE1_32BIT && lane == 1)) begin : hi_fp_banks
                (* ram_style = "distributed" *) logic [31:0] hi_ram[WB_BANK_DEPTH];
                (* ram_style = "distributed" *) logic [$bits(fp_hi22_t)-1:0] fp_ram[WB_BANK_DEPTH];
                // 83L: single-write-port 128-entry LUTRAM capture of WB upper-32 data and 22-bit FP sideband.
                always_ff @(posedge clk) begin : write_wb_hi_fp
                    if (wb_bank_we[lane]) begin
                        hi_ram[w_idx] <= w_hi;
                        fp_ram[w_idx] <= w_fp;
                    end
                end
                for (genvar p = 0; p < PREVIEW_PORTS; p++) begin : wb_hi_preview_reads
                    if (SINGLE_ALU && p == 1) begin : p1_wb_unused
                        assign wb_a_preview[lane][p]    = 64'd0;
                        assign wb_b_preview[lane][p]    = 64'd0;
                        assign wb_a_fp_preview[lane][p] = fp_hi22_t'('0);
                        assign wb_b_fp_preview[lane][p] = fp_hi22_t'('0);
                        assign wb_f_preview[lane][p]    = 25'd0;
                    end else begin : p_wb_active
                        assign wb_a_preview[lane][p] = (PORT1_32BIT && p == 1) ?
                            {32'd0, lo_ram[preview_a_tag[p]]} : {hi_ram[preview_a_tag[p]], lo_ram[preview_a_tag[p]]};
                        assign wb_b_preview[lane][p] = (p == 2) ? 64'd0 :
                            (PORT1_32BIT && p == 1) ? {32'd0, lo_ram[preview_b_tag[p]]} :
                            {hi_ram[preview_b_tag[p]], lo_ram[preview_b_tag[p]]};
                        assign wb_a_fp_preview[lane][p] = (PORT1_32BIT && p == 1) ?
                            fp_hi22_t'('0) : fp_hi22_t'(fp_ram[preview_a_tag[p]]);
                        assign wb_b_fp_preview[lane][p] = (p == 2 || (PORT1_32BIT && p == 1)) ?
                            fp_hi22_t'('0) : fp_hi22_t'(fp_ram[preview_b_tag[p]]);
                        assign wb_f_preview[lane][p] = (p == 2) ? 25'd0 : f_ram[preview_f_tag[p]];
                    end
                end
                assign wb_a_agu[lane][0] = lo_ram[agu_a_tag[0]];
                assign wb_a_agu[lane][1] = SHARED_AGU ? 32'd0 : lo_ram[agu_a_tag[1]];
                assign wb_b_agu[lane][0] = {32'd0, lo_ram[agu_b_tag[0]]};
                assign wb_b_agu[lane][1] = SHARED_AGU ? 64'd0 : {32'd0, lo_ram[agu_b_tag[1]]};
`ifndef SYNTHESIS
                for (genvar s = 0; s < WB_BANK_DEPTH; s++) begin : sim_wb_hi_mon
                    assign sim_wb_data_all[lane][s] = {hi_ram[s], lo_ram[s]};
                    assign sim_wb_fp_all[lane][s]   = fp_hi22_t'(fp_ram[s]);
                    assign sim_wb_f_all[lane][s]    = f_ram[s];
                end
`endif
            end else begin : lane1_32bit_reads
                for (genvar p = 0; p < PREVIEW_PORTS; p++) begin : wb_l1_preview_reads
                    if (SINGLE_ALU && p == 1) begin : p1_wb_l1_unused
                        assign wb_a_preview[lane][p]    = 64'd0;
                        assign wb_b_preview[lane][p]    = 64'd0;
                        assign wb_a_fp_preview[lane][p] = fp_hi22_t'('0);
                        assign wb_b_fp_preview[lane][p] = fp_hi22_t'('0);
                        assign wb_f_preview[lane][p]    = 25'd0;
                    end else begin : p_wb_l1_active
                        assign wb_a_preview[lane][p]    = {32'd0, lo_ram[preview_a_tag[p]]};
                        assign wb_b_preview[lane][p]    = (p == 2) ? 64'd0 : {32'd0, lo_ram[preview_b_tag[p]]};
                        assign wb_a_fp_preview[lane][p] = fp_hi22_t'('0);
                        assign wb_b_fp_preview[lane][p] = fp_hi22_t'('0);
                        assign wb_f_preview[lane][p]    = (p == 2) ? 25'd0 : f_ram[preview_f_tag[p]];
                    end
                end
                assign wb_a_agu[lane][0] = lo_ram[agu_a_tag[0]];
                assign wb_a_agu[lane][1] = SHARED_AGU ? 32'd0 : lo_ram[agu_a_tag[1]];
                assign wb_b_agu[lane][0] = {32'd0, lo_ram[agu_b_tag[0]]};
                assign wb_b_agu[lane][1] = SHARED_AGU ? 64'd0 : {32'd0, lo_ram[agu_b_tag[1]]};
`ifndef SYNTHESIS
                for (genvar s = 0; s < WB_BANK_DEPTH; s++) begin : sim_wb_l1_mon
                    assign sim_wb_data_all[lane][s] = {32'd0, lo_ram[s]};
                    assign sim_wb_fp_all[lane][s]   = fp_hi22_t'('0);
                    assign sim_wb_f_all[lane][s]    = f_ram[s];
                end
`endif
            end
        end
    end
    for (genvar lane = 0; lane < LANES; lane++) begin : init_data_banks
        // Mirror wb_data_banks lo/hi 32-bit split so upper 32-bit LUTRAMs only
        // build read ports for 64-bit consumers (P0, P4 A), not P1/P2/P3.
        (* ram_style = "distributed" *) logic [31:0] a_lo_ram[ENTRIES];
            (* ram_style = "distributed" *) logic [31:0] a_hi_ram[ENTRIES];
            (* ram_style = "distributed" *) logic [31:0] b_lo_ram[ENTRIES];
            (* ram_style = "distributed" *) logic [31:0] b_hi_ram[ENTRIES];
            (* ram_style = "distributed" *) logic [$bits(fp_hi22_t)-1:0] a_fp_ram[ENTRIES];
            (* ram_style = "distributed" *) logic [$bits(fp_hi22_t)-1:0] b_fp_ram[ENTRIES];
            (* ram_style = "distributed" *) logic [12:0] f_ram[ENTRIES];
            // 22L: single-write-port LUTRAM capture of Stage-22 initial operands/flags and 22-bit FP sideband.
            always_ff @(posedge clk) begin
                if (initial_valid[lane] && initial_a_hit[lane]) begin
                    a_lo_ram[initial_index[lane]] <= initial_a[lane].data[31:0];
                    a_hi_ram[initial_index[lane]] <= initial_a[lane].data[63:32];
                    a_fp_ram[initial_index[lane]] <= initial_a[lane].fp_hi;
                end
                if (initial_valid[lane] && initial_b_hit[lane]) begin
                    b_lo_ram[initial_index[lane]] <= initial_b[lane].data[31:0];
                    b_hi_ram[initial_index[lane]] <= initial_b[lane].data[63:32];
                    b_fp_ram[initial_index[lane]] <= initial_b[lane].fp_hi;
                end
                if (initial_valid[lane] && initial_f_hit[lane])
                    f_ram[initial_index[lane]] <= {initial_f[lane].data, initial_f[lane].flags_valid};
            end
            for (genvar p = 0; p < PREVIEW_PORTS; p++) begin : preview_reads
                if (SINGLE_ALU && p == 1) begin : p1_init_unused
                    assign init_a_preview[lane][p]    = 64'd0;
                    assign init_b_preview[lane][p]    = 64'd0;
                    assign init_a_fp_preview[lane][p] = fp_hi22_t'('0);
                    assign init_b_fp_preview[lane][p] = fp_hi22_t'('0);
                    assign init_f_preview[lane][p]    = 13'd0;
                end else begin : p_init_active
                    assign init_a_preview[lane][p] = (PORT1_32BIT && p == 1) ?
                        {32'd0, a_lo_ram[preview_index[p]]} :
                        {a_hi_ram[preview_index[p]], a_lo_ram[preview_index[p]]};
                    assign init_b_preview[lane][p] = (p == 2) ? 64'd0 :
                        (PORT1_32BIT && p == 1) ? {32'd0, b_lo_ram[preview_index[p]]} :
                        {b_hi_ram[preview_index[p]], b_lo_ram[preview_index[p]]};
                    // FP sideband read strictly on Port 0 (p==0: A & B) and Port 4 (p==2: A only).
                    assign init_a_fp_preview[lane][p] = (PORT1_32BIT && p == 1) ? fp_hi22_t'('0) : fp_hi22_t'(a_fp_ram[preview_index[p]]);
                    assign init_b_fp_preview[lane][p] = (p == 2 || (PORT1_32BIT && p == 1)) ? fp_hi22_t'('0) : fp_hi22_t'(b_fp_ram[preview_index[p]]);
                    assign init_f_preview[lane][p] = (p == 2) ? 13'd0 : f_ram[preview_index[p]];
                end
            end
            assign init_a_agu[lane][0] = a_lo_ram[dispatch_read_index[PORT_P2]];
            assign init_a_agu[lane][1] = SHARED_AGU ? 32'd0 : a_lo_ram[dispatch_read_index[PORT_P3]];
            assign init_b_agu[lane][0] = {32'd0, b_lo_ram[dispatch_read_index[PORT_P2]]};
            assign init_b_agu[lane][1] = SHARED_AGU ? 64'd0 : {32'd0, b_lo_ram[dispatch_read_index[PORT_P3]]};
`ifndef SYNTHESIS
            for (genvar row = 0; row < ENTRIES; row++) begin : sim_monitor
                assign sim_init_a_all[lane][row] = {a_hi_ram[row], a_lo_ram[row]};
                assign sim_init_b_all[lane][row] = {b_hi_ram[row], b_lo_ram[row]};
                assign sim_init_a_fp_all[lane][row] = fp_hi22_t'(a_fp_ram[row]);
                assign sim_init_b_fp_all[lane][row] = fp_hi22_t'(b_fp_ram[row]);
                assign sim_init_f_all[lane][row] = f_ram[row];
            end
`endif
    end

    // Stages 21/22/31: per-row initial/WB capture, matching release,
    // new allocation, then clear. Free-slot selection uses registered state,
    // so allocation cannot borrow a row being released on this edge.
    always_comb begin : transactions
        entries_d = resident;
        a_src_we = '0;
        b_src_we = '0;
        f_src_we = '0;
        for (int row = 0; row < ENTRIES; row++) begin
            logic initialize;
            logic [LANES-1:0] initial_owner;
            operand_t a, b;
            logic f_init_ready;
            count_packet_t packet;
            logic [1:0] init_a_lane, init_b_lane, init_f_lane;
            initialize = 0;
            initial_owner = '0;
            a = '0;
            b = '0;
            f_init_ready = 0;
            a.tag = resident[row].a.tag;
            b.tag = resident[row].b.tag;
            packet = '0;
            init_a_lane = 2'd0;
            init_b_lane = 2'd0;
            init_f_lane = 2'd0;
            a_src_d[row]  = a_src_q[row];
            b_src_d[row]  = b_src_q[row];
            f_src_d[row]  = f_src_q[row];
            for (int lane = 0; lane < LANES; lane++) begin
                initial_owner[lane] = initial_valid[lane] && initial_index[lane] == INDEX_BITS'(row) &&
                    !resident[row].initialized &&
                    (NARROW_SOURCE_TAGS || resident[row].tag == initial_tag[lane]);
            end
            initialize = |initial_owner;
            // Compare names in parallel with owner selection, before the wide
            // data mux (US5546597 Fig. 4). Only qualified values enter the mux;
            // capture_source still gives held data priority over initial/WB.
            // Allocation guarantees distinct owners. Retain the old highest
            // lane priority even if that invariant is violated by an input.
            for (int lane = LANES - 1; lane >= 0; lane--) begin
                for (int newer = lane + 1; newer < LANES; newer++)
                    initial_owner[lane] &= !initial_owner[newer];
                if (initial_owner[lane] && initial_a_hit[lane]) begin
                    a.ready = 1;
                    a.device |= initial_a[lane].device;
                    packet |= initial_count_packet[lane];
                    init_a_lane = 2'(lane);
                end
                if (initial_owner[lane] && initial_b_hit[lane]) begin
                    b.ready = 1;
                    b.device |= initial_b[lane].device;
                    init_b_lane = 2'(lane);
                end
                if (initial_owner[lane] && initial_f_hit[lane]) begin
                    f_init_ready = 1;
                    init_f_lane = 2'(lane);
                end
            end
            if (resident[row].valid) begin
                if (!resident[row].a.ready) begin
                    if (a.ready) begin
                        entries_d[row].a.ready = 1;
                        entries_d[row].a.device = a.device;
                        a_src_we[row] = 1'b1;
                        a_src_d[row]  = {1'b0, init_a_lane};
                    end else begin
                        for (int lane = 0; lane < WB_LANES; lane++) begin
                            if (wb_match_a[row][lane]) begin
                                entries_d[row].a.ready = 1;
                                entries_d[row].a.device = wb_payload[lane].device;
                                a_src_we[row] = 1'b1;
                                a_src_d[row]  = {1'b1, 2'(lane)};
                            end
                        end
                    end
                end
                entries_d[row].count_packet = capture_count(resident[row], a, packet, initialize, wb_match_a[row]);
                if (!resident[row].b.ready) begin
                    if (b.ready) begin
                        entries_d[row].b.ready = 1;
                        entries_d[row].b.device = b.device;
                        b_src_we[row] = 1'b1;
                        b_src_d[row]  = {1'b0, init_b_lane};
                    end else begin
                        for (int lane = 0; lane < WB_LANES; lane++) begin
                            if (wb_match_b[row][lane]) begin
                                entries_d[row].b.ready = 1;
                                entries_d[row].b.device = wb_payload[lane].device;
                                b_src_we[row] = 1'b1;
                                b_src_d[row]  = {1'b1, 2'(lane)};
                            end
                        end
                    end
                end
                if (!resident[row].f.ready) begin
                    if (f_init_ready) begin
                        entries_d[row].f.ready = 1;
                        f_src_we[row] = 1'b1;
                        f_src_d[row]  = {1'b0, init_f_lane};
                    end else begin
                        for (int lane = 0; lane < WB_LANES; lane++) begin
                            if (wb_match_f[row][lane]) begin
                                entries_d[row].f.ready = 1;
                                f_src_we[row] = 1'b1;
                                f_src_d[row]  = {1'b1, 2'(lane)};
                            end
                        end
                    end
                end
                if (initialize) entries_d[row].initialized = 1;
            end
            if (release_valid[row] && resident[row].tag == release_tag[row]) entries_d[row].valid = 0;
            for (int lane = 0; lane < LANES; lane++) begin
                if (insert_valid[lane] && insert_index[lane] == INDEX_BITS'(row)) begin
                    entries_d[row] = incoming[lane];
                end
            end
            if (clear) entries_d[row].valid = 0;
        end
    end
    // Shared RS control/tag/flag state: 21L control, 22L initial ready, later WB/release/clear.
    always_ff @(posedge clk) begin
        for (int row = 0; row < ENTRIES; row++) begin
            if (!reset_n) begin
                resident[row].valid <= 0;
                resident[row].initialized <= 0;
                resident[row].port1 <= 0;
                resident[row].tag <= '0;
                resident[row].u <= '0;
                resident[row].a.ready <= 0;
                resident[row].a.tag <= '0;
                resident[row].a.device <= 0;
                resident[row].b.ready <= 0;
                resident[row].b.tag <= '0;
                resident[row].b.device <= 0;
                resident[row].f.ready <= 0;
                resident[row].f.tag <= '0;
                resident[row].count_packet <= '0;
                a_src_q[row] <= 3'd0;
                b_src_q[row] <= 3'd0;
                f_src_q[row] <= 3'd0;
`ifndef SYNTHESIS
                sim_a_tag7_q[row]  <= '0;
                sim_b_tag7_q[row]  <= '0;
                sim_f_tag7_q[row]  <= '0;
                sim_f_local_q[row] <= 1'b0;
`endif
            end else begin
                resident[row].valid <= entries_d[row].valid;
                resident[row].initialized <= entries_d[row].initialized;
                resident[row].port1 <= entries_d[row].port1;
                resident[row].tag <= entries_d[row].tag;
                resident[row].u <= entries_d[row].u;
                resident[row].a.ready <= entries_d[row].a.ready;
                resident[row].a.tag <= entries_d[row].a.tag;
                resident[row].a.device <= entries_d[row].a.device;
                resident[row].b.ready <= entries_d[row].b.ready;
                resident[row].b.tag <= entries_d[row].b.tag;
                resident[row].b.device <= entries_d[row].b.device;
                resident[row].f.ready <= entries_d[row].f.ready;
                resident[row].f.tag <= entries_d[row].f.tag;
                resident[row].count_packet <= entries_d[row].count_packet;
                if (a_src_we[row]) a_src_q[row] <= a_src_d[row];
                if (b_src_we[row]) b_src_q[row] <= b_src_d[row];
                if (f_src_we[row]) f_src_q[row] <= f_src_d[row];
`ifndef SYNTHESIS
                sim_a_tag7_q[row]  <= entries_d[row].a.tag[WB_IDX_BITS-1:0];
                sim_b_tag7_q[row]  <= entries_d[row].b.tag[WB_IDX_BITS-1:0];
                sim_f_tag7_q[row]  <= entries_d[row].f.tag[WB_IDX_BITS-1:0];
                sim_f_local_q[row] <= entries_d[row].u.flags_local;
`endif
            end
        end
        if (reset_n) begin
            for (int lane = 0; lane < LANES; lane++) begin
                if (insert_valid[lane] && !clear) begin
                    assert (int'(insert_index[lane]) < ENTRIES && !resident[insert_index[lane]].valid)
                        else $fatal(1, "RS insertion lacks a free reserved slot");
                    assert (insert_entry[lane].tag != 0)
                        else $fatal(1, "RS inserted unowned identity");
                    for (int older = 0; older < lane; older++)
                        assert (!insert_valid[older] || (insert_index[older] != insert_index[lane] &&
                                insert_entry[older].tag != insert_entry[lane].tag))
                            else $fatal(1, "RS insertion lanes share an owner");
                end
            end
        end
    end
`ifndef SYNTHESIS
    // Simulation-only invariant checks: verify 128-entry WB LUTRAM slot non-collision and Port-1 32-bit bound.
    always_ff @(posedge clk) begin : sim_wb_bank_invariants
        if (reset_n && !clear) begin
            if (WB_LANE1_32BIT && wb_bank_we[1]) begin
                assert (wb_payload[1].data[63:33] == 31'd0 && wb_payload[1].fp_hi == '0)
                    else $fatal(1, "RS Port-1 WB lane 1 wrote non-zero data[63:33] or fp_hi");
            end
            if (WB_LANE1_32BIT && eu_bypass1_valid && (EU_BYPASS_FAULT_FREE || eu_bypass1_payload.fault == 0)) begin
                assert (eu_bypass1_payload.data[63:32] == 32'd0 && eu_bypass1_payload.fp_hi == '0)
                    else $fatal(1, "RS Port-1 EU bypass 1 produced non-zero data[63:32] or fp_hi");
            end
            if (WB_LANE1_32BIT) begin
                for (int row = 0; row < ENTRIES; row++) begin
                    if (a_src_we[row] && a_src_d[row] == 3'd5)
                        assert (wb_payload[1].data[63:32] == 32'd0)
                            else $fatal(1, "RS operand A captured non-zero upper 32 bits from Port-1 WB lane 1");
                    if (b_src_we[row] && b_src_d[row] == 3'd5)
                        assert (wb_payload[1].data[63:32] == 32'd0)
                            else $fatal(1, "RS operand B captured non-zero upper 32 bits from Port-1 WB lane 1");
                end
            end
            for (int lane = 0; lane < WB_LANES; lane++) begin
                if (wb_bank_we[lane]) begin
                    logic [WB_IDX_BITS-1:0] w_slot;
                    w_slot = wb_payload[lane].tag[WB_IDX_BITS-1:0];
                    for (int row = 0; row < ENTRIES; row++) begin
                        if (resident[row].valid && !(release_valid[row] && resident[row].tag == release_tag[row])) begin
                            assert (!(resident[row].a.ready && a_src_q[row] == {1'b1, 2'(lane)} &&
                                      resident[row].a.tag[WB_IDX_BITS-1:0] == w_slot &&
                                      resident[row].a.tag != wb_payload[lane].tag))
                                else $fatal(1, "RS WB LUTRAM slot collision on operand A (row %0d)", row);
                            assert (!(resident[row].b.ready && b_src_q[row] == {1'b1, 2'(lane)} &&
                                      resident[row].b.tag[WB_IDX_BITS-1:0] == w_slot &&
                                      resident[row].b.tag != wb_payload[lane].tag))
                                else $fatal(1, "RS WB LUTRAM slot collision on operand B (row %0d)", row);
                            assert (!(resident[row].f.ready && f_src_q[row] == {1'b1, 2'(lane)} &&
                                      resident[row].f.tag[WB_IDX_BITS-1:0] == w_slot &&
                                      resident[row].f.tag != wb_payload[lane].tag))
                                else $fatal(1, "RS WB LUTRAM slot collision on flags (row %0d)", row);
                        end
                    end
                end
            end
            if (SYNC_WB_BANKS) begin
                localparam int WB_IDX_BITS = (WB_LANES > 1) ? $clog2(WB_LANES) : 1;
                for (int p = 0; p < PREVIEW_PORTS; p++) begin
                    int dp;
                    dp = (p == 0) ? PORT_P0 : (p == 1) ? PORT_P1 : PORT_P4;
                    if (dispatch_valid_in[dp] && resident[preview_index[p]].valid) begin
                        if (resident[preview_index[p]].a.ready && a_src_q[preview_index[p]][2]) begin
                            logic [WB_IDX_BITS-1:0] wl;
                            logic [63:0] exp_d;
                            fp_hi22_t exp_fp;
                            logic [63:0] got_d;
                            fp_hi22_t got_fp;
                            wl = a_src_q[preview_index[p]][WB_IDX_BITS-1:0];
                            exp_d = (PORT1_32BIT && p == 1) ?
                                {32'd0, sim_wb_data_all[wl][preview_a_tag[p]][31:0]} :
                                sim_wb_data_all[wl][preview_a_tag[p]];
                            exp_fp = (PORT1_32BIT && p == 1) ? fp_hi22_t'('0) :
                                sim_wb_fp_all[wl][preview_a_tag[p]];
                            got_d = wb_a_prev_byp_q[wl][p] ?
                                ((PORT1_32BIT && p == 1) ? {32'd0, wb_prev_lo_q[wl]} : {wb_prev_hi_q[wl], wb_prev_lo_q[wl]}) :
                                wb_a_preview[wl][p];
                            got_fp = wb_a_prev_byp_q[wl][p] ?
                                ((PORT1_32BIT && p == 1) ? fp_hi22_t'('0) : wb_prev_fp_q[wl]) :
                                wb_a_fp_preview[wl][p];
                            assert (got_d == exp_d && got_fp == exp_fp)
                                else $fatal(1, "SYNC_WB_BANKS preview[%0d] A mismatch", p);
                        end
                        if (p != 2 && resident[preview_index[p]].b.ready && b_src_q[preview_index[p]][2]) begin
                            logic [WB_IDX_BITS-1:0] wl;
                            logic [63:0] exp_d, got_d;
                            fp_hi22_t exp_fp, got_fp;
                            wl = b_src_q[preview_index[p]][WB_IDX_BITS-1:0];
                            exp_d = (PORT1_32BIT && p == 1) ?
                                {32'd0, sim_wb_data_all[wl][preview_b_tag[p]][31:0]} :
                                sim_wb_data_all[wl][preview_b_tag[p]];
                            exp_fp = (PORT1_32BIT && p == 1) ? fp_hi22_t'('0) :
                                sim_wb_fp_all[wl][preview_b_tag[p]];
                            got_d = wb_b_prev_byp_q[wl][p] ?
                                ((PORT1_32BIT && p == 1) ? {32'd0, wb_prev_lo_q[wl]} : {wb_prev_hi_q[wl], wb_prev_lo_q[wl]}) :
                                wb_b_preview[wl][p];
                            got_fp = wb_b_prev_byp_q[wl][p] ?
                                ((PORT1_32BIT && p == 1) ? fp_hi22_t'('0) : wb_prev_fp_q[wl]) :
                                wb_b_fp_preview[wl][p];
                            assert (got_d == exp_d && got_fp == exp_fp)
                                else $fatal(1, "SYNC_WB_BANKS preview[%0d] B mismatch", p);
                        end
                        if (p != 2 && resident[preview_index[p]].f.ready && f_src_q[preview_index[p]][2]) begin
                            logic [WB_IDX_BITS-1:0] wl;
                            logic [24:0] got_f;
                            wl = f_src_q[preview_index[p]][WB_IDX_BITS-1:0];
                            got_f = wb_f_prev_byp_q[wl][p] ? wb_prev_f_q[wl] : wb_f_preview[wl][p];
                            assert (got_f == sim_wb_f_all[wl][preview_f_tag[p]])
                                else $fatal(1, "SYNC_WB_BANKS preview[%0d] F mismatch", p);
                        end
                    end
                end
                for (int a = 0; a < (SHARED_AGU ? 1 : 2); a++) begin
                    int dp;
                    logic [INDEX_BITS-1:0] ridx;
                    dp = (a == 0) ? PORT_P2 : PORT_P3;
                    ridx = dispatch_read_index[dp];
                    if (dispatch_valid_in[dp] && resident[ridx].valid) begin
                        if (resident[ridx].a.ready && a_src_q[ridx][2]) begin
                            logic [WB_IDX_BITS-1:0] wl;
                            logic [31:0] got_a;
                            wl = a_src_q[ridx][WB_IDX_BITS-1:0];
                            got_a = wb_a_agu_byp_q[wl][a] ? wb_prev_lo_q[wl] : wb_a_agu[wl][a];
                            assert (got_a == sim_wb_data_all[wl][agu_a_tag[a]][31:0])
                                else $fatal(1, "SYNC_WB_BANKS agu[%0d] A mismatch", a);
                        end
                        if (resident[ridx].b.ready && b_src_q[ridx][2]) begin
                            logic [WB_IDX_BITS-1:0] wl;
                            logic [63:0] got_b;
                            wl = b_src_q[ridx][WB_IDX_BITS-1:0];
                            got_b = wb_b_agu_byp_q[wl][a] ? {32'd0, wb_prev_lo_q[wl]} : wb_b_agu[wl][a];
                            assert (got_b == {32'd0, sim_wb_data_all[wl][agu_b_tag[a]][31:0]})
                                else $fatal(1, "SYNC_WB_BANKS agu[%0d] B mismatch", a);
                        end
                    end
                end
            end
        end
    end
`endif
    for (genvar row = 0; row < ENTRIES; row++) begin : bind_operand_data
`ifdef SYNTHESIS
        assign resident[row].a.data = 64'd0;
        assign resident[row].b.data = 64'd0;
        assign resident[row].a.fp_hi = '0;
        assign resident[row].b.fp_hi = '0;
        assign resident[row].f.data = 7'd0;
        assign resident[row].f.flags_valid = 6'd0;
`else
        logic [63:0]            sim_a_data, sim_b_data;
        fp_hi22_t               sim_a_fp, sim_b_fp;
        logic [12:0]            sim_f_word;
        always_comb begin : sim_bind_row_data
            localparam int WB_IDX_BITS  = (WB_LANES > 1) ? $clog2(WB_LANES) : 1;
            localparam int INS_IDX_BITS = (LANES > 1) ? $clog2(LANES) : 1;
            logic [24:0] wb_f_word;
            logic [1:0]  al, bl, fl;
            logic [WB_IDX_BITS-1:0]  al_w, bl_w, fl_w;
            logic [INS_IDX_BITS-1:0] al_i, bl_i, fl_i;
            al = a_src_q[row][1:0];
            bl = b_src_q[row][1:0];
            fl = f_src_q[row][1:0];
            al_w = (al < 2'(WB_LANES)) ? al[WB_IDX_BITS-1:0] : '0;
            bl_w = (bl < 2'(WB_LANES)) ? bl[WB_IDX_BITS-1:0] : '0;
            fl_w = (fl < 2'(WB_LANES)) ? fl[WB_IDX_BITS-1:0] : '0;
            al_i = (al < 2'(LANES)) ? al[INS_IDX_BITS-1:0] : '0;
            bl_i = (bl < 2'(LANES)) ? bl[INS_IDX_BITS-1:0] : '0;
            fl_i = (fl < 2'(LANES)) ? fl[INS_IDX_BITS-1:0] : '0;
            wb_f_word = 25'd0;
            sim_f_word = 13'd0;
            if (a_src_q[row][2]) begin
                sim_a_data = sim_wb_data_all[al_w][sim_a_tag7_q[row]];
                sim_a_fp   = sim_wb_fp_all[al_w][sim_a_tag7_q[row]];
            end else begin
                sim_a_data = sim_init_a_all[al_i][row];
                sim_a_fp   = sim_init_a_fp_all[al_i][row];
            end
            if (b_src_q[row][2]) begin
                sim_b_data = sim_wb_data_all[bl_w][sim_b_tag7_q[row]];
                sim_b_fp   = sim_wb_fp_all[bl_w][sim_b_tag7_q[row]];
            end else begin
                sim_b_data = sim_init_b_all[bl_i][row];
                sim_b_fp   = sim_init_b_fp_all[bl_i][row];
            end
            if (f_src_q[row][2]) begin
                wb_f_word  = sim_wb_f_all[fl_w][sim_f_tag7_q[row]];
                sim_f_word = sim_f_local_q[row] ?
                    {1'b0, wb_f_word[24:19], wb_f_word[18:13]} : {wb_f_word[12:6], wb_f_word[5:0]};
            end else begin
                sim_f_word = sim_init_f_all[fl_i][row];
            end
        end
        assign resident[row].a.data        = sim_a_data;
        assign resident[row].a.fp_hi       = sim_a_fp;
        assign resident[row].b.data        = sim_b_data;
        assign resident[row].b.fp_hi       = sim_b_fp;
        assign resident[row].f.data        = sim_f_word[12:6];
        assign resident[row].f.flags_valid = sim_f_word[5:0];
`endif
    end

    // 32: resolve Stage-32 AGU operands (P2/P3) with flat 4-bit 16:1 MUXF8
    // selects (or dense 3-bit 8:1 MUXF7 when COMPACT_MUX8=1) folding init/WB banks,
    // SYNC_WB_BANKS write-first bypasses (`wb_prev_lo_q`), Stage-83 `wb_payload`
    // and 3-cycle load-hit bypass.
    function automatic logic [2:0] dense_src3(input logic [2:0] s);
        return s[2] ? (s[0] ? 3'd2 : 3'd1) : 3'd0;
    endfunction
    always_comb begin : agu_operand_reads
        logic [INDEX_BITS-1:0] idx_agu[2];
        logic [2:0] sa_src[2], sb_src[2], sel3_a[2], sel3_b[2];
        logic [3:0] sel_a[2], sel_b[2];
        logic [1:0] ld_a_ok, ld_b_ok, ld_f_ok;
        logic [31:0] b_lo[2];
        idx_agu[0] = dispatch_read_index[PORT_P2];
        idx_agu[1] = dispatch_read_index[PORT_P3];
        for (int a = 0; a < 2; a++) begin
            if (SHARED_AGU && a == 1) begin
                agu_a_data[a]   = 32'd0;
                agu_b_data[a]   = 64'd0;
                agu_a_ready[a]  = 1'b0;
                agu_b_ready[a]  = 1'b0;
                agu_f_ready[a]  = 1'b0;
                agu_a_device[a] = 1'b0;
                sel3_a[a]       = 3'd0;
                sel3_b[a]       = 3'd0;
                continue;
            end
            sa_src[a] = a_src_q[idx_agu[a]];
            sb_src[a] = b_src_q[idx_agu[a]];
            sel3_a[a] = dense_src3(sa_src[a]);
            sel3_b[a] = dense_src3(sb_src[a]);
            if (COMPACT_MUX8 && !AGU_LD_BYPASS) begin
                if (resident[idx_agu[a]].a.ready) begin
                    if (sa_src[a] == 3'd4 && wb_a_agu_byp_q[0][a])      sel3_a[a] = 3'd5;
                    else if (sa_src[a] == 3'd5 && wb_a_agu_byp_q[1][a]) sel3_a[a] = 3'd6;
                end
                if (resident[idx_agu[a]].b.ready) begin
                    if (sb_src[a] == 3'd4 && wb_b_agu_byp_q[0][a])      sel3_b[a] = 3'd5;
                    else if (sb_src[a] == 3'd5 && wb_b_agu_byp_q[1][a]) sel3_b[a] = 3'd6;
                end
            end
            ld_a_ok[a] = 1'b0;
            ld_b_ok[a] = 1'b0;
            ld_f_ok[a] = 1'b0;
            sel_a[a] = (sa_src[a] == 3'd4 && wb_a_agu_byp_q[0][a]) ? 4'd13 :
                       (sa_src[a] == 3'd5 && wb_a_agu_byp_q[1][a]) ? 4'd14 :
                       ((WB_LANES > 2) && sa_src[a] == 3'd6 && wb_a_agu_byp_q[(WB_LANES > 2) ? 2 : 0][a]) ? 4'd15 : {1'b0, sa_src[a]};
            sel_b[a] = (sb_src[a] == 3'd4 && wb_b_agu_byp_q[0][a]) ? 4'd13 :
                       (sb_src[a] == 3'd5 && wb_b_agu_byp_q[1][a]) ? 4'd14 :
                       ((WB_LANES > 2) && sb_src[a] == 3'd6 && wb_b_agu_byp_q[(WB_LANES > 2) ? 2 : 0][a]) ? 4'd15 : {1'b0, sb_src[a]};
            agu_a_device[a] = resident[idx_agu[a]].a.device;
            if (USE_REG_AGU_BYPASS) begin
                // 32: registered Stage-31L WB-grant & DCU load-hit bypass selects decouple AGU bypass
                // from wb_payload.tag -> rs_cam -> 16:1 MUXF8 and rob_wb_accepted.
                // `sel_a`/`sel_b`/`agu_a_device` switch purely on registered `agu_ld_bypass_*`
                // (never on late `eu_bypass2_int_valid` / `any_row_wait_will_complete`), because
                // `agu_ld_bypass_*` is only pulsed when `ready==0 && agu_wb_sel==0`, so a missed
                // speculative VIPT load sets `agu_*_ready=0` and suppresses AGU capture cleanly.
                ld_a_ok[a] = AGU_LD_BYPASS && agu_ld_bypass_a[a] && eu_bypass2_int_valid &&
                             src_tag_eq(resident[idx_agu[a]].a.tag, eu_bypass2_int_tag);
                ld_b_ok[a] = AGU_LD_BYPASS && agu_ld_bypass_b[a] && eu_bypass2_int_valid &&
                             src_tag_eq(resident[idx_agu[a]].b.tag, eu_bypass2_int_tag);
                ld_f_ok[a] = AGU_LD_BYPASS && agu_ld_bypass_f[a] && eu_bypass2_int_valid &&
                             src_tag_eq(resident[idx_agu[a]].f.tag, eu_bypass2_int_tag);
                agu_a_ready[a] = resident[idx_agu[a]].a.ready || (|agu_wb_sel_a[a]) || ld_a_ok[a];
                agu_b_ready[a] = resident[idx_agu[a]].b.ready || (|agu_wb_sel_b[a]) || ld_b_ok[a];
                agu_f_ready[a] = resident[idx_agu[a]].f.ready || agu_wb_sel_f[a]    || ld_f_ok[a];
                for (int lane = 0; lane < WB_LANES; lane++) begin
                    if (agu_wb_sel_a[a][lane]) begin
                        sel_a[a]        = 4'd8 + 4'(lane);
                        sel3_a[a]       = 3'd3 + 3'(lane);
                        agu_a_device[a] = wb_payload[lane].device;
                    end
                    if (agu_wb_sel_b[a][lane]) begin
                        sel_b[a]  = 4'd8 + 4'(lane);
                        sel3_b[a] = 3'd3 + 3'(lane);
                    end
                end
                if (AGU_LD_BYPASS && agu_ld_bypass_a[a]) begin
                    sel_a[a]        = 4'd11;
                    sel3_a[a]       = 3'd5;
                    agu_a_device[a] = 1'b0;
                end
                if (AGU_LD_BYPASS && agu_ld_bypass_b[a]) begin
                    sel_b[a]  = 4'd11;
                    sel3_b[a] = 3'd5;
                end
            end else begin
                agu_a_ready[a] = resident[idx_agu[a]].a.ready || (|wb_match_a[idx_agu[a]]);
                agu_b_ready[a] = resident[idx_agu[a]].b.ready || (|wb_match_b[idx_agu[a]]);
                agu_f_ready[a] = resident[idx_agu[a]].f.ready || (|wb_match_f[idx_agu[a]]);
                if (!resident[idx_agu[a]].a.ready) begin
                    for (int lane = 0; lane < WB_LANES; lane++) begin
                        if (wb_match_a[idx_agu[a]][lane]) begin
                            sel_a[a]        = 4'd8 + 4'(lane);
                            sel3_a[a]       = 3'd3 + 3'(lane);
                            agu_a_device[a] = wb_payload[lane].device;
                        end
                    end
                end
                if (!resident[idx_agu[a]].b.ready) begin
                    for (int lane = 0; lane < WB_LANES; lane++) begin
                        if (wb_match_b[idx_agu[a]][lane]) begin
                            sel_b[a]  = 4'd8 + 4'(lane);
                            sel3_b[a] = 3'd3 + 3'(lane);
                        end
                    end
                end
            end

            if (COMPACT_MUX8) begin
                case (sel3_a[a])
                    3'd0:    agu_a_data[a] = init_a_agu[0][a];
                    3'd1:    agu_a_data[a] = wb_a_agu[0][a];
                    3'd2:    agu_a_data[a] = wb_a_agu[1][a];
                    3'd3:    agu_a_data[a] = wb_payload[0].data[31:0];
                    3'd4:    agu_a_data[a] = wb_payload[1].data[31:0];
                    3'd5:    agu_a_data[a] = AGU_LD_BYPASS ? eu_bypass2_int_data[31:0] : wb_prev_lo_q[0];
                    3'd6:    agu_a_data[a] = AGU_LD_BYPASS ? eu_bypass2_int_data[31:0] : wb_prev_lo_q[1];
                    default: agu_a_data[a] = AGU_LD_BYPASS ? eu_bypass2_int_data[31:0] : 32'd0;
                endcase
                case (sel3_b[a])
                    3'd0:    b_lo[a] = init_b_agu[0][a][31:0];
                    3'd1:    b_lo[a] = wb_b_agu[0][a][31:0];
                    3'd2:    b_lo[a] = wb_b_agu[1][a][31:0];
                    3'd3:    b_lo[a] = wb_payload[0].data[31:0];
                    3'd4:    b_lo[a] = wb_payload[1].data[31:0];
                    3'd5:    b_lo[a] = AGU_LD_BYPASS ? eu_bypass2_int_data[31:0] : wb_prev_lo_q[0];
                    3'd6:    b_lo[a] = AGU_LD_BYPASS ? eu_bypass2_int_data[31:0] : wb_prev_lo_q[1];
                    default: b_lo[a] = AGU_LD_BYPASS ? eu_bypass2_int_data[31:0] : 32'd0;
                endcase
            end else begin
                case (sel_a[a])
                    4'd0:    agu_a_data[a] = init_a_agu[0][a];
                    4'd1:    agu_a_data[a] = init_a_agu[(LANES > 1) ? 1 : 0][a];
                    4'd2:    agu_a_data[a] = init_a_agu[(LANES > 2) ? 2 : 0][a];
                    4'd4:    agu_a_data[a] = wb_a_agu[0][a];
                    4'd5:    agu_a_data[a] = wb_a_agu[1][a];
                    4'd6:    agu_a_data[a] = wb_a_agu[(WB_LANES > 2) ? 2 : 0][a];
                    4'd8:    agu_a_data[a] = wb_payload[0].data[31:0];
                    4'd9:    agu_a_data[a] = wb_payload[1].data[31:0];
                    4'd10:   agu_a_data[a] = wb_payload[(WB_LANES > 2) ? 2 : 0].data[31:0];
                    4'd11:   agu_a_data[a] = AGU_LD_BYPASS ? eu_bypass2_int_data[31:0] : 32'd0;
                    4'd13:   agu_a_data[a] = wb_prev_lo_q[0];
                    4'd14:   agu_a_data[a] = wb_prev_lo_q[1];
                    default: agu_a_data[a] = wb_prev_lo_q[(WB_LANES > 2) ? 2 : 0];
                endcase

                case (sel_b[a])
                    4'd0:    b_lo[a] = init_b_agu[0][a][31:0];
                    4'd1:    b_lo[a] = init_b_agu[(LANES > 1) ? 1 : 0][a][31:0];
                    4'd2:    b_lo[a] = init_b_agu[(LANES > 2) ? 2 : 0][a][31:0];
                    4'd4:    b_lo[a] = wb_b_agu[0][a][31:0];
                    4'd5:    b_lo[a] = wb_b_agu[1][a][31:0];
                    4'd6:    b_lo[a] = wb_b_agu[(WB_LANES > 2) ? 2 : 0][a][31:0];
                    4'd8:    b_lo[a] = wb_payload[0].data[31:0];
                    4'd9:    b_lo[a] = wb_payload[1].data[31:0];
                    4'd10:   b_lo[a] = wb_payload[(WB_LANES > 2) ? 2 : 0].data[31:0];
                    4'd11:   b_lo[a] = AGU_LD_BYPASS ? eu_bypass2_int_data[31:0] : 32'd0;
                    4'd13:   b_lo[a] = wb_prev_lo_q[0];
                    4'd14:   b_lo[a] = wb_prev_lo_q[1];
                    default: b_lo[a] = wb_prev_lo_q[(WB_LANES > 2) ? 2 : 0];
                endcase
            end
            agu_b_data[a] = {32'd0, b_lo[a]};
        end
    end

    // -------------------------------------------------------------------------
    // Stage 32 — dispatch reads at the registered tokens
    // -------------------------------------------------------------------------
    // 32: asynchronous reads at the registered tokens, merged with the
    // per-row scheduling controls held in FFs.
    for (genvar port = 0; port < DISPATCH_PORTS; port++) begin : control_read
        if ((SINGLE_ALU && port == PORT_P1) || (SHARED_AGU && port == PORT_P3)) begin : unused_ctrl_out
            assign dispatch_control[port] = '0;
        end else begin : active_ctrl_out
            dispatch_control_t control;
            logic [LANE_BITS-1:0] ctrl_lane_sel;
            assign ctrl_lane_sel = USE_REGISTERED_CTRL_LANE ? dispatch_control_lane[port] :
                control_lane_q[dispatch_read_index[port]];
            assign control = (LANES == 1) ? bank_read[0][port] :
                bank_read[ctrl_lane_sel[(LANES > 1 ? $clog2(LANES) : 1)-1:0]][port];
            always_comb begin
                dispatch_control[port] = resident[dispatch_read_index[port]].u;
                dispatch_control[port].a = control.a;
                dispatch_control[port].b = control.b;
                dispatch_control[port].size = control.size;
                dispatch_control[port].mask = control.mask;
                dispatch_control[port].required_flags = control.required_flags;
                dispatch_control[port].high8 = control.high8;
                dispatch_control[port].counted = control.counted;
                dispatch_control[port].alloc_line = control.alloc_line;
                dispatch_control[port].cache_maint = control.cache_maint;
                dispatch_control[port].merge_mode = control.merge_mode;
                dispatch_control[port].merge_from_b = control.merge_from_b;
                dispatch_control[port].merge_b_addr = control.merge_b_addr;
                dispatch_control[port].seg = control.seg;
                dispatch_control[port].address = control.address;
            end
        end
    end

    // 32: execute_slot ports (P0, P1, P4) read operands with accepted-WB (1450)
    // and Stage-33 EU bypass (US6101597) before row release via a single flat
    // 4-bit binary select (`sel4`) instead of 13 cascaded mux layers.
    function automatic logic [12:0] unpack_wb_flags(input logic [24:0] w, input logic is_local);
        return is_local ? {1'b0, w[24:19], w[18:13]} : {w[12:6], w[5:0]};
    endfunction
    function automatic logic [12:0] extract_wb_flags(input writeback_t wb, input logic is_local);
        return is_local ? {1'b0, wb.local_flags.value, wb.local_flags.valid} :
                          {pack_execution_flags(wb.flags), wb.flag_mask};
    endfunction

    for (genvar p = 0; p < PREVIEW_PORTS; p++) begin : preview_ports
        if (SINGLE_ALU && p == 1) begin : p1_preview_unused
            assign preview_entry[p] = '0;
        end else begin : p_preview_active
        // 32: encode 13 operand sources (3 init RAM + 3 WB RAM + 3 WB payload + 4 EU bypass)
        // into one 4-bit binary select per operand so synthesis maps a flat 16:1 MUXF8.
        // Preview port 2 (Port 4 STD) consumes only operand A and readiness bits.
        always_comb begin : preview_dispatch
            rs_entry_t row_entry;
            logic [INDEX_BITS-1:0] pidx;
            logic b0_ok, b1_ok, b2_ok, b3_ok;
            logic [3:0] sel_a, sel_b, sel_f;
            logic [2:0] sel3_a, sel3_b, sel3_f;
            logic a_ready, b_ready, f_ready;
            logic a_dev, b_dev;
            logic [31:0] a_lo, a_hi, b_lo, b_hi;
            fp_hi22_t    a_fp, b_fp;
            logic [12:0] f_word;
            pidx = preview_index[p];
            row_entry = resident[pidx];
            b0_ok = (p != 2 || RS_STD_EU_BYPASS) && eu_bypass0_valid && (EU_BYPASS_FAULT_FREE || eu_bypass0_payload.fault == 0);
            b1_ok = (p != 2 || RS_STD_EU_BYPASS) && !SINGLE_ALU && eu_bypass1_valid && (EU_BYPASS_FAULT_FREE || eu_bypass1_payload.fault == 0);
            b2_ok = (p != 2 || RS_STD_EU_BYPASS) && eu_bypass2_valid && (EU_BYPASS_FAULT_FREE || eu_bypass2_payload.fault == 0);
            b3_ok = (p != 2 || RS_STD_EU_BYPASS) && eu_bypass3_valid && (EU_BYPASS_FAULT_FREE || eu_bypass3_payload.fault == 0);

            // Operand A flat 4-bit select (or dense 3-bit MUXF7 when COMPACT_MUX8=1).
            sel3_a = dense_src3(a_src_q[pidx]);
            if (row_entry.a.ready) begin
                sel_a = (a_src_q[pidx] == 3'd4 && wb_a_prev_byp_q[0][p]) ? 4'd13 :
                        (a_src_q[pidx] == 3'd5 && wb_a_prev_byp_q[1][p]) ? 4'd14 :
                        ((WB_LANES > 2) && a_src_q[pidx] == 3'd6 && wb_a_prev_byp_q[(WB_LANES > 2) ? 2 : 0][p]) ? 4'd15 : {1'b0, a_src_q[pidx]};
                if (COMPACT_MUX8 && p == 2 && !RS_STD_EU_BYPASS) begin
                    if (a_src_q[pidx] == 3'd4 && wb_a_prev_byp_q[0][p])      sel3_a = 3'd5;
                    else if (a_src_q[pidx] == 3'd5 && wb_a_prev_byp_q[1][p]) sel3_a = 3'd6;
                end
                a_ready = 1'b1;
                a_dev = row_entry.a.device;
            end else if ((WB_LANES > 2) && wb_match_a[pidx][(WB_LANES > 2) ? 2 : 0]) begin
                sel_a = 4'd10; a_ready = 1'b1; a_dev = wb_payload[(WB_LANES > 2) ? 2 : 0].device;
            end else if (wb_match_a[pidx][1]) begin
                sel_a = 4'd9;  sel3_a = 3'd4; a_ready = 1'b1; a_dev = wb_payload[1].device;
            end else if (wb_match_a[pidx][0]) begin
                sel_a = 4'd8;  sel3_a = 3'd3; a_ready = 1'b1; a_dev = wb_payload[0].device;
            end else if (b0_ok && src_tag_eq(row_entry.a.tag, eu_bypass0_payload.tag)) begin
                sel_a = 4'd11; sel3_a = 3'd5; a_ready = 1'b1; a_dev = eu_bypass0_payload.device;
            end else if (b1_ok && src_tag_eq(row_entry.a.tag, eu_bypass1_payload.tag)) begin
                sel_a = 4'd12; a_ready = 1'b1; a_dev = eu_bypass1_payload.device;
            end else if (b2_ok && src_tag_eq(row_entry.a.tag, eu_bypass2_payload.tag)) begin
                sel_a = 4'd7;  sel3_a = 3'd6; a_ready = 1'b1; a_dev = eu_bypass2_payload.device;
            end else if (b3_ok && src_tag_eq(row_entry.a.tag, eu_bypass3_payload.tag)) begin
                sel_a = 4'd3;  sel3_a = 3'd7; a_ready = 1'b1; a_dev = eu_bypass3_payload.device;
            end else begin
                sel_a = {1'b0, a_src_q[pidx]};
                a_ready = 1'b0;
                a_dev = row_entry.a.device;
            end

            if (COMPACT_MUX8) begin
                case (sel3_a)
                    3'd0:    begin a_lo = init_a_preview[0][p][31:0];      a_hi = init_a_preview[0][p][63:32];      a_fp = init_a_fp_preview[0][p]; end
                    3'd1:    begin a_lo = wb_a_preview[0][p][31:0];        a_hi = wb_a_preview[0][p][63:32];        a_fp = wb_a_fp_preview[0][p]; end
                    3'd2:    begin a_lo = wb_a_preview[1][p][31:0];        a_hi = wb_a_preview[1][p][63:32];        a_fp = wb_a_fp_preview[1][p]; end
                    3'd3:    begin a_lo = wb_payload[0].data[31:0];        a_hi = wb_payload[0].data[63:32];        a_fp = wb_payload[0].fp_hi; end
                    3'd4:    begin a_lo = wb_payload[1].data[31:0];        a_hi = wb_payload[1].data[63:32];        a_fp = wb_payload[1].fp_hi; end
                    3'd5:    begin
                        a_lo = (p == 2 && !RS_STD_EU_BYPASS) ? wb_prev_lo_q[0] : eu_bypass0_payload.data[31:0];
                        a_hi = (p == 2 && !RS_STD_EU_BYPASS) ? wb_prev_hi_q[0] : eu_bypass0_payload.data[63:32];
                        a_fp = (p == 2 && !RS_STD_EU_BYPASS) ? wb_prev_fp_q[0] : eu_bypass0_payload.fp_hi;
                    end
                    3'd6:    begin
                        a_lo = (p == 2 && !RS_STD_EU_BYPASS) ? wb_prev_lo_q[1] : eu_bypass2_payload.data[31:0];
                        a_hi = (p == 2 && !RS_STD_EU_BYPASS) ? wb_prev_hi_q[1] : eu_bypass2_payload.data[63:32];
                        a_fp = (p == 2 && !RS_STD_EU_BYPASS) ? wb_prev_fp_q[1] : eu_bypass2_payload.fp_hi;
                    end
                    default: begin a_lo = eu_bypass3_payload.data[31:0];   a_hi = eu_bypass3_payload.data[63:32];   a_fp = eu_bypass3_payload.fp_hi; end
                endcase
            end else begin
                case (sel_a)
                    4'd0:    a_lo = init_a_preview[0][p][31:0];
                    4'd1:    a_lo = init_a_preview[(LANES > 1) ? 1 : 0][p][31:0];
                    4'd2:    a_lo = init_a_preview[(LANES > 2) ? 2 : 0][p][31:0];
                    4'd3:    a_lo = eu_bypass3_payload.data[31:0];
                    4'd4:    a_lo = wb_a_preview[0][p][31:0];
                    4'd5:    a_lo = wb_a_preview[1][p][31:0];
                    4'd6:    a_lo = wb_a_preview[(WB_LANES > 2) ? 2 : 0][p][31:0];
                    4'd7:    a_lo = eu_bypass2_payload.data[31:0];
                    4'd8:    a_lo = wb_payload[0].data[31:0];
                    4'd9:    a_lo = wb_payload[1].data[31:0];
                    4'd10:   a_lo = wb_payload[(WB_LANES > 2) ? 2 : 0].data[31:0];
                    4'd11:   a_lo = eu_bypass0_payload.data[31:0];
                    4'd12:   a_lo = eu_bypass1_payload.data[31:0];
                    4'd13:   a_lo = wb_prev_lo_q[0];
                    4'd14:   a_lo = wb_prev_lo_q[1];
                    default: a_lo = wb_prev_lo_q[(WB_LANES > 2) ? 2 : 0];
                endcase

                if (PORT1_32BIT && p == 1) begin
                    a_hi = 32'd0;
                    a_fp = fp_hi22_t'('0);
                end else begin
                    case (sel_a)
                        4'd0:    begin a_hi = init_a_preview[0][p][63:32];                  a_fp = init_a_fp_preview[0][p]; end
                        4'd1:    begin a_hi = init_a_preview[(LANES > 1) ? 1 : 0][p][63:32]; a_fp = init_a_fp_preview[(LANES > 1) ? 1 : 0][p]; end
                        4'd2:    begin a_hi = init_a_preview[(LANES > 2) ? 2 : 0][p][63:32]; a_fp = init_a_fp_preview[(LANES > 2) ? 2 : 0][p]; end
                        4'd3:    begin a_hi = eu_bypass3_payload.data[63:32];               a_fp = eu_bypass3_payload.fp_hi; end
                        4'd4:    begin a_hi = wb_a_preview[0][p][63:32];                    a_fp = wb_a_fp_preview[0][p]; end
                        4'd5:    begin a_hi = wb_a_preview[1][p][63:32];                    a_fp = wb_a_fp_preview[1][p]; end
                        4'd6:    begin a_hi = wb_a_preview[(WB_LANES > 2) ? 2 : 0][p][63:32]; a_fp = wb_a_fp_preview[(WB_LANES > 2) ? 2 : 0][p]; end
                        4'd7:    begin a_hi = eu_bypass2_payload.data[63:32];               a_fp = eu_bypass2_payload.fp_hi; end
                        4'd8:    begin a_hi = wb_payload[0].data[63:32];                    a_fp = wb_payload[0].fp_hi; end
                        4'd9:    begin a_hi = WB_LANE1_32BIT ? 32'd0 : wb_payload[1].data[63:32];
                                       a_fp = WB_LANE1_32BIT ? fp_hi22_t'('0) : wb_payload[1].fp_hi; end
                        4'd10:   begin a_hi = wb_payload[(WB_LANES > 2) ? 2 : 0].data[63:32]; a_fp = wb_payload[(WB_LANES > 2) ? 2 : 0].fp_hi; end
                        4'd11:   begin a_hi = eu_bypass0_payload.data[63:32];               a_fp = eu_bypass0_payload.fp_hi; end
                        4'd12:   begin a_hi = WB_LANE1_32BIT ? 32'd0 : eu_bypass1_payload.data[63:32];
                                       a_fp = WB_LANE1_32BIT ? fp_hi22_t'('0) : eu_bypass1_payload.fp_hi; end
                        4'd13:   begin a_hi = wb_prev_hi_q[0];                              a_fp = wb_prev_fp_q[0]; end
                        4'd14:   begin a_hi = WB_LANE1_32BIT ? 32'd0 : wb_prev_hi_q[1];
                                       a_fp = WB_LANE1_32BIT ? fp_hi22_t'('0) : wb_prev_fp_q[1]; end
                        default: begin a_hi = wb_prev_hi_q[(WB_LANES > 2) ? 2 : 0];         a_fp = wb_prev_fp_q[(WB_LANES > 2) ? 2 : 0]; end
                    endcase
                end
            end

            preview_entry[p] = row_entry;
            preview_entry[p].a.ready  = a_ready;
            preview_entry[p].a.data   = {a_hi, a_lo};
            preview_entry[p].a.fp_hi  = a_fp;
            preview_entry[p].a.device = a_dev;

            sel_b = 4'd0; sel3_b = dense_src3(b_src_q[pidx]); b_ready = row_entry.b.ready; b_dev = row_entry.b.device;
            b_lo = 32'd0; b_hi = 32'd0; b_fp = fp_hi22_t'('0);
            sel_f = 4'd0; sel3_f = dense_src3(f_src_q[pidx]); f_ready = row_entry.f.ready; f_word = 13'd0;

            if (p != 2) begin
                if (COMPACT_MUX8) begin
                    case (sel3_a)
                        3'd3:    preview_entry[p].count_packet = wb_payload[0].count_packet;
                        3'd4:    preview_entry[p].count_packet = wb_payload[1].count_packet;
                        3'd5:    preview_entry[p].count_packet = eu_bypass0_payload.count_packet;
                        default: preview_entry[p].count_packet = row_entry.count_packet;
                    endcase
                end else begin
                    case (sel_a)
                        4'd8:    preview_entry[p].count_packet = wb_payload[0].count_packet;
                        4'd9:    preview_entry[p].count_packet = wb_payload[1].count_packet;
                        4'd10:   preview_entry[p].count_packet = wb_payload[(WB_LANES > 2) ? 2 : 0].count_packet;
                        4'd11:   preview_entry[p].count_packet = eu_bypass0_payload.count_packet;
                        4'd12:   preview_entry[p].count_packet = eu_bypass1_payload.count_packet;
                        default: preview_entry[p].count_packet = row_entry.count_packet;
                    endcase
                end

                if (row_entry.b.ready) begin
                    sel_b = (b_src_q[pidx] == 3'd4 && wb_b_prev_byp_q[0][p]) ? 4'd13 :
                            (b_src_q[pidx] == 3'd5 && wb_b_prev_byp_q[1][p]) ? 4'd14 :
                            ((WB_LANES > 2) && b_src_q[pidx] == 3'd6 && wb_b_prev_byp_q[(WB_LANES > 2) ? 2 : 0][p]) ? 4'd15 : {1'b0, b_src_q[pidx]};
                    b_ready = 1'b1;
                    b_dev = row_entry.b.device;
                end else if ((WB_LANES > 2) && wb_match_b[pidx][(WB_LANES > 2) ? 2 : 0]) begin
                    sel_b = 4'd10; b_ready = 1'b1; b_dev = wb_payload[(WB_LANES > 2) ? 2 : 0].device;
                end else if (wb_match_b[pidx][1]) begin
                    sel_b = 4'd9;  sel3_b = 3'd4; b_ready = 1'b1; b_dev = wb_payload[1].device;
                end else if (wb_match_b[pidx][0]) begin
                    sel_b = 4'd8;  sel3_b = 3'd3; b_ready = 1'b1; b_dev = wb_payload[0].device;
                end else if (b0_ok && src_tag_eq(row_entry.b.tag, eu_bypass0_payload.tag)) begin
                    sel_b = 4'd11; sel3_b = 3'd5; b_ready = 1'b1; b_dev = eu_bypass0_payload.device;
                end else if (b1_ok && src_tag_eq(row_entry.b.tag, eu_bypass1_payload.tag)) begin
                    sel_b = 4'd12; b_ready = 1'b1; b_dev = eu_bypass1_payload.device;
                end else if (b2_ok && src_tag_eq(row_entry.b.tag, eu_bypass2_payload.tag)) begin
                    sel_b = 4'd7;  sel3_b = 3'd6; b_ready = 1'b1; b_dev = eu_bypass2_payload.device;
                end else if (b3_ok && src_tag_eq(row_entry.b.tag, eu_bypass3_payload.tag)) begin
                    sel_b = 4'd3;  sel3_b = 3'd7; b_ready = 1'b1; b_dev = eu_bypass3_payload.device;
                end else begin
                    sel_b = {1'b0, b_src_q[pidx]};
                    b_ready = 1'b0;
                    b_dev = row_entry.b.device;
                end

                if (COMPACT_MUX8) begin
                    case (sel3_b)
                        3'd0:    begin b_lo = init_b_preview[0][p][31:0];      b_hi = init_b_preview[0][p][63:32];      b_fp = init_b_fp_preview[0][p]; end
                        3'd1:    begin b_lo = wb_b_preview[0][p][31:0];        b_hi = wb_b_preview[0][p][63:32];        b_fp = wb_b_fp_preview[0][p]; end
                        3'd2:    begin b_lo = wb_b_preview[1][p][31:0];        b_hi = wb_b_preview[1][p][63:32];        b_fp = wb_b_fp_preview[1][p]; end
                        3'd3:    begin b_lo = wb_payload[0].data[31:0];        b_hi = wb_payload[0].data[63:32];        b_fp = wb_payload[0].fp_hi; end
                        3'd4:    begin b_lo = wb_payload[1].data[31:0];        b_hi = wb_payload[1].data[63:32];        b_fp = wb_payload[1].fp_hi; end
                        3'd5:    begin b_lo = eu_bypass0_payload.data[31:0];   b_hi = eu_bypass0_payload.data[63:32];   b_fp = eu_bypass0_payload.fp_hi; end
                        3'd6:    begin b_lo = eu_bypass2_payload.data[31:0];   b_hi = eu_bypass2_payload.data[63:32];   b_fp = eu_bypass2_payload.fp_hi; end
                        default: begin b_lo = eu_bypass3_payload.data[31:0];   b_hi = eu_bypass3_payload.data[63:32];   b_fp = eu_bypass3_payload.fp_hi; end
                    endcase
                end else begin
                    case (sel_b)
                        4'd0:    b_lo = init_b_preview[0][p][31:0];
                        4'd1:    b_lo = init_b_preview[(LANES > 1) ? 1 : 0][p][31:0];
                        4'd2:    b_lo = init_b_preview[(LANES > 2) ? 2 : 0][p][31:0];
                        4'd3:    b_lo = eu_bypass3_payload.data[31:0];
                        4'd4:    b_lo = wb_b_preview[0][p][31:0];
                        4'd5:    b_lo = wb_b_preview[1][p][31:0];
                        4'd6:    b_lo = wb_b_preview[(WB_LANES > 2) ? 2 : 0][p][31:0];
                        4'd7:    b_lo = eu_bypass2_payload.data[31:0];
                        4'd8:    b_lo = wb_payload[0].data[31:0];
                        4'd9:    b_lo = wb_payload[1].data[31:0];
                        4'd10:   b_lo = wb_payload[(WB_LANES > 2) ? 2 : 0].data[31:0];
                        4'd11:   b_lo = eu_bypass0_payload.data[31:0];
                        4'd12:   b_lo = eu_bypass1_payload.data[31:0];
                        4'd13:   b_lo = wb_prev_lo_q[0];
                        4'd14:   b_lo = wb_prev_lo_q[1];
                        default: b_lo = wb_prev_lo_q[(WB_LANES > 2) ? 2 : 0];
                    endcase

                    if (PORT1_32BIT && p == 1) begin
                        b_hi = 32'd0;
                        b_fp = fp_hi22_t'('0);
                    end else begin
                        case (sel_b)
                            4'd0:    begin b_hi = init_b_preview[0][p][63:32];                  b_fp = init_b_fp_preview[0][p]; end
                            4'd1:    begin b_hi = init_b_preview[(LANES > 1) ? 1 : 0][p][63:32]; b_fp = init_b_fp_preview[(LANES > 1) ? 1 : 0][p]; end
                            4'd2:    begin b_hi = init_b_preview[(LANES > 2) ? 2 : 0][p][63:32]; b_fp = init_b_fp_preview[(LANES > 2) ? 2 : 0][p]; end
                            4'd3:    begin b_hi = eu_bypass3_payload.data[63:32];               b_fp = eu_bypass3_payload.fp_hi; end
                            4'd4:    begin b_hi = wb_b_preview[0][p][63:32];                    b_fp = wb_b_fp_preview[0][p]; end
                            4'd5:    begin b_hi = wb_b_preview[1][p][63:32];                    b_fp = wb_b_fp_preview[1][p]; end
                            4'd6:    begin b_hi = wb_b_preview[(WB_LANES > 2) ? 2 : 0][p][63:32]; b_fp = wb_b_fp_preview[(WB_LANES > 2) ? 2 : 0][p]; end
                            4'd7:    begin b_hi = eu_bypass2_payload.data[63:32];               b_fp = eu_bypass2_payload.fp_hi; end
                            4'd8:    begin b_hi = wb_payload[0].data[63:32];                    b_fp = wb_payload[0].fp_hi; end
                            4'd9:    begin b_hi = WB_LANE1_32BIT ? 32'd0 : wb_payload[1].data[63:32];
                                           b_fp = WB_LANE1_32BIT ? fp_hi22_t'('0) : wb_payload[1].fp_hi; end
                            4'd10:   begin b_hi = wb_payload[(WB_LANES > 2) ? 2 : 0].data[63:32]; b_fp = wb_payload[(WB_LANES > 2) ? 2 : 0].fp_hi; end
                            4'd11:   begin b_hi = eu_bypass0_payload.data[63:32];               b_fp = eu_bypass0_payload.fp_hi; end
                            4'd12:   begin b_hi = WB_LANE1_32BIT ? 32'd0 : eu_bypass1_payload.data[63:32];
                                           b_fp = WB_LANE1_32BIT ? fp_hi22_t'('0) : eu_bypass1_payload.fp_hi; end
                            4'd13:   begin b_hi = wb_prev_hi_q[0];                              b_fp = wb_prev_fp_q[0]; end
                            4'd14:   begin b_hi = WB_LANE1_32BIT ? 32'd0 : wb_prev_hi_q[1];
                                           b_fp = WB_LANE1_32BIT ? fp_hi22_t'('0) : wb_prev_fp_q[1]; end
                            default: begin b_hi = wb_prev_hi_q[(WB_LANES > 2) ? 2 : 0];         b_fp = wb_prev_fp_q[(WB_LANES > 2) ? 2 : 0]; end
                        endcase
                    end
                end

                if (row_entry.f.ready) begin
                    sel_f = (f_src_q[pidx] == 3'd4 && wb_f_prev_byp_q[0][p]) ? 4'd13 :
                            (f_src_q[pidx] == 3'd5 && wb_f_prev_byp_q[1][p]) ? 4'd14 :
                            ((WB_LANES > 2) && f_src_q[pidx] == 3'd6 && wb_f_prev_byp_q[(WB_LANES > 2) ? 2 : 0][p]) ? 4'd15 : {1'b0, f_src_q[pidx]};
                    f_ready = 1'b1;
                end else if ((WB_LANES > 2) && wb_match_f[pidx][(WB_LANES > 2) ? 2 : 0]) begin
                    sel_f = 4'd10; f_ready = 1'b1;
                end else if (wb_match_f[pidx][1]) begin
                    sel_f = 4'd9;  sel3_f = 3'd4; f_ready = 1'b1;
                end else if (wb_match_f[pidx][0]) begin
                    sel_f = 4'd8;  sel3_f = 3'd3; f_ready = 1'b1;
                end else if (b0_ok && src_tag_eq(row_entry.f.tag, eu_bypass0_payload.tag)) begin
                    sel_f = 4'd11; sel3_f = 3'd5; f_ready = 1'b1;
                end else if (b1_ok && src_tag_eq(row_entry.f.tag, eu_bypass1_payload.tag)) begin
                    sel_f = 4'd12; f_ready = 1'b1;
                end else if (b2_ok && src_tag_eq(row_entry.f.tag, eu_bypass2_payload.tag)) begin
                    sel_f = 4'd7;  sel3_f = 3'd6; f_ready = 1'b1;
                end else if (b3_ok && src_tag_eq(row_entry.f.tag, eu_bypass3_payload.tag)) begin
                    sel_f = 4'd3;  sel3_f = 3'd7; f_ready = 1'b1;
                end else begin
                    sel_f = {1'b0, f_src_q[pidx]};
                    f_ready = 1'b0;
                end

                if (COMPACT_MUX8) begin
                    case (sel3_f)
                        3'd0:    f_word = init_f_preview[0][p];
                        3'd1:    f_word = unpack_wb_flags(wb_f_preview[0][p], row_entry.u.flags_local);
                        3'd2:    f_word = unpack_wb_flags(wb_f_preview[1][p], row_entry.u.flags_local);
                        3'd3:    f_word = extract_wb_flags(wb_payload[0], row_entry.u.flags_local);
                        3'd4:    f_word = extract_wb_flags(wb_payload[1], row_entry.u.flags_local);
                        3'd5:    f_word = extract_wb_flags(eu_bypass0_payload, row_entry.u.flags_local);
                        3'd6:    f_word = row_entry.u.flags_local ?
                                          {1'b0, eu_bypass2_payload.local_flags.value, eu_bypass2_payload.local_flags.valid} :
                                          13'd0;
                        default: f_word = extract_wb_flags(eu_bypass3_payload, row_entry.u.flags_local);
                    endcase
                end else begin
                    case (sel_f)
                        4'd0:    f_word = init_f_preview[0][p];
                        4'd1:    f_word = init_f_preview[(LANES > 1) ? 1 : 0][p];
                        4'd2:    f_word = init_f_preview[(LANES > 2) ? 2 : 0][p];
                        4'd3:    f_word = extract_wb_flags(eu_bypass3_payload, row_entry.u.flags_local);
                        4'd4:    f_word = unpack_wb_flags(wb_f_preview[0][p], row_entry.u.flags_local);
                        4'd5:    f_word = unpack_wb_flags(wb_f_preview[1][p], row_entry.u.flags_local);
                        4'd6:    f_word = unpack_wb_flags(wb_f_preview[(WB_LANES > 2) ? 2 : 0][p], row_entry.u.flags_local);
                        // Loads (eu_bypass2) only ever supply local_flags, never architectural EFLAGS
                        // (`flags[6:0]` holds x87 FP load exceptions for ROB retirement only).
                        4'd7:    f_word = row_entry.u.flags_local ?
                                          {1'b0, eu_bypass2_payload.local_flags.value, eu_bypass2_payload.local_flags.valid} :
                                          13'd0;
                        4'd8:    f_word = extract_wb_flags(wb_payload[0], row_entry.u.flags_local);
                        4'd9:    f_word = extract_wb_flags(wb_payload[1], row_entry.u.flags_local);
                        4'd10:   f_word = extract_wb_flags(wb_payload[(WB_LANES > 2) ? 2 : 0], row_entry.u.flags_local);
                        4'd11:   f_word = extract_wb_flags(eu_bypass0_payload, row_entry.u.flags_local);
                        4'd12:   f_word = extract_wb_flags(eu_bypass1_payload, row_entry.u.flags_local);
                        4'd13:   f_word = unpack_wb_flags(wb_prev_f_q[0], row_entry.u.flags_local);
                        4'd14:   f_word = unpack_wb_flags(wb_prev_f_q[1], row_entry.u.flags_local);
                        default: f_word = unpack_wb_flags(wb_prev_f_q[(WB_LANES > 2) ? 2 : 0], row_entry.u.flags_local);
                    endcase
                end

                preview_entry[p].b.ready       = b_ready;
                preview_entry[p].b.data        = {b_hi, b_lo};
                preview_entry[p].b.fp_hi       = b_fp;
                preview_entry[p].b.device      = b_dev;
                preview_entry[p].f.ready       = f_ready;
                preview_entry[p].f.data        = f_word[12:6];
                preview_entry[p].f.flags_valid = f_word[5:0];
            end else begin
                preview_entry[p].count_packet = '0;
                preview_entry[p].b = '0;
                preview_entry[p].b.ready = row_entry.b.ready;
                preview_entry[p].f = '0;
                preview_entry[p].f.ready = row_entry.f.ready;
            end
        end
`ifndef SYNTHESIS
        // Simulation check: narrow EU-bypass tag compare matches full 16-bit equality.
        always_ff @(posedge clk) if (reset_n && !clear && NARROW_SOURCE_TAGS && resident[preview_index[p]].valid) begin
            rs_entry_t re;
            re = resident[preview_index[p]];
            if (eu_bypass0_valid && (EU_BYPASS_FAULT_FREE || eu_bypass0_payload.fault == 0)) begin
                if (!re.a.ready) assert (src_tag_eq(re.a.tag, eu_bypass0_payload.tag) == (re.a.tag == eu_bypass0_payload.tag)) else $fatal(1, "Narrow bypass0 A tag mismatch");
                if (p != 2 && !re.b.ready) assert (src_tag_eq(re.b.tag, eu_bypass0_payload.tag) == (re.b.tag == eu_bypass0_payload.tag)) else $fatal(1, "Narrow bypass0 B tag mismatch");
                if (p != 2 && !re.f.ready) assert (src_tag_eq(re.f.tag, eu_bypass0_payload.tag) == (re.f.tag == eu_bypass0_payload.tag)) else $fatal(1, "Narrow bypass0 F tag mismatch");
            end
            if (eu_bypass1_valid && (EU_BYPASS_FAULT_FREE || eu_bypass1_payload.fault == 0)) begin
                if (!re.a.ready) assert (src_tag_eq(re.a.tag, eu_bypass1_payload.tag) == (re.a.tag == eu_bypass1_payload.tag)) else $fatal(1, "Narrow bypass1 A tag mismatch");
                if (p != 2 && !re.b.ready) assert (src_tag_eq(re.b.tag, eu_bypass1_payload.tag) == (re.b.tag == eu_bypass1_payload.tag)) else $fatal(1, "Narrow bypass1 B tag mismatch");
                if (p != 2 && !re.f.ready) assert (src_tag_eq(re.f.tag, eu_bypass1_payload.tag) == (re.f.tag == eu_bypass1_payload.tag)) else $fatal(1, "Narrow bypass1 F tag mismatch");
            end
            if (eu_bypass2_valid && (EU_BYPASS_FAULT_FREE || eu_bypass2_payload.fault == 0)) begin
                if (!re.a.ready) assert (src_tag_eq(re.a.tag, eu_bypass2_payload.tag) == (re.a.tag == eu_bypass2_payload.tag)) else $fatal(1, "Narrow bypass2 A tag mismatch");
                if (p != 2 && !re.b.ready) assert (src_tag_eq(re.b.tag, eu_bypass2_payload.tag) == (re.b.tag == eu_bypass2_payload.tag)) else $fatal(1, "Narrow bypass2 B tag mismatch");
                if (p != 2 && !re.f.ready) begin
                    assert (src_tag_eq(re.f.tag, eu_bypass2_payload.tag) == (re.f.tag == eu_bypass2_payload.tag)) else $fatal(1, "Narrow bypass2 F tag mismatch");
                    if (re.f.tag == eu_bypass2_payload.tag)
                        assert (re.u.flags_local || (eu_bypass2_payload.flag_mask == 6'd0 && eu_bypass2_payload.flags == 32'd0))
                            else $fatal(1, "Load bypass2 drove non-local EFLAGS onto RS flags source");
                end
            end
            if (eu_bypass3_valid && (EU_BYPASS_FAULT_FREE || eu_bypass3_payload.fault == 0)) begin
                if (!re.a.ready) assert (src_tag_eq(re.a.tag, eu_bypass3_payload.tag) == (re.a.tag == eu_bypass3_payload.tag)) else $fatal(1, "Narrow bypass3 A tag mismatch");
                if (p != 2 && !re.b.ready) assert (src_tag_eq(re.b.tag, eu_bypass3_payload.tag) == (re.b.tag == eu_bypass3_payload.tag)) else $fatal(1, "Narrow bypass3 B tag mismatch");
                if (p != 2 && !re.f.ready) assert (src_tag_eq(re.f.tag, eu_bypass3_payload.tag) == (re.f.tag == eu_bypass3_payload.tag)) else $fatal(1, "Narrow bypass3 F tag mismatch");
            end
        end
`endif
        end
    end
endmodule
