// RS ready-bit generation: US5721855 Fig. 14 block 1430, Fig. 15 stage 31H.
// Combines each row's entry valid bit and controls (1410), its source CAM
// match lines (1420) and EU/MEM arbitration state into per-interface entry
// ready vectors for the micro-op scheduler 1440. Shen & Lipasti §7.4.1 /
// Fig. 7.14: each dispatch interface has its own scheduler, so this also
// binds every row to one interface's scan. Stage 32 owns held tokens and
// the operand handoff; a held token excludes its row here until released.
// z86: four interfaces (integer, load/IO/check/segment address, store
// address, store data); operand wakeup only from accepted WB, plus the
// granted integer result for the integer interface.
//
// Signal map: "CAM match Src" inputs → wb_match_*/early_match_*; "Controls"
// → rs_entries[].valid/initialized/u.kind/u.op; "EU/MEM Arbitration" →
// md_*, paired_store_*, flags_state_*, oldest_tag and recovery/fault stops;
// "Entry Ready Info" → rs_eligible[port] (rs_schedule_ready* before
// interface binding); interface binding for 1440 → rs_age_poll[port].
module rs_ready
    import z86_pkg::*;
#(
    parameter int ENTRIES = NS,
    parameter bit NARROW_TAG_COMPARE = 1'b0
) (
    input  logic                      clk,
    input  logic                      reset_n,
    input  logic                      init_valid,
    input  logic                      clear = 1'b0,
    input  logic                      faulted,
    input  logic                      halted,
    input  logic                      recovery_active,
    input  uop_tag_t                  recovery_cutoff,
    input  logic                      flags_state_busy,
    input  uop_tag_t                  flags_state_tag,
    input  logic                      pe_mode = 1'b0,
    input  logic                      serial_active = 1'b0,
    input  uop_tag_t                  serial_start_tag = '0,
    input  logic                      wb_p0_valid = 1'b0,
    input  uop_tag_t                  wb_p0_tag = '0,
    input  logic                      mem_slot_busy = 1'b0,
    input  logic                      seg_busy = 1'b0,
    input  logic                      spec_microbr_inflight = 1'b0,
    input  logic                      cache_maint_busy = 1'b0,
    output logic                      has_spec_microbr,
    input  uop_tag_t                  oldest_tag,
    input  logic                      md_ready,
    input  logic                      md_reserved,
    input  logic                      p0_slot_md_busy = 1'b0,
    input  logic                      fp_div_ready = 1'b1,
    input  logic                      p0_slot_fp_div_busy = 1'b0,
    input  logic                      paired_store_ready,
    input  uop_tag_t                  paired_store_tag,
    input  rs_entry_t                 rs_entries[ENTRIES],
    // CAM 1420 lines per source: accepted WB lanes and the early grant.
    input  logic [WB_LANES-1:0]       wb_match_a[ENTRIES],
    input  logic [WB_LANES-1:0]       wb_match_b[ENTRIES],
    input  logic [WB_LANES-1:0]       wb_match_f[ENTRIES],
    input  logic [ENTRIES-1:0]        early_match_a,
    input  logic [ENTRIES-1:0]        early_match_b,
    input  logic [ENTRIES-1:0]        early_match_f,
    input  logic [ENTRIES-1:0]        wb_early_match_a = '0,
    input  logic [ENTRIES-1:0]        wb_early_match_b = '0,
    input  logic [ENTRIES-1:0]        wb_early_match_f = '0,
    input  logic [ENTRIES-1:0]        ld_early_match_a = '0,
    input  logic [ENTRIES-1:0]        ld_early_match_b = '0,
    input  logic [ENTRIES-1:0]        ld_early_match_f = '0,
    output logic [ENTRIES-1:0]        rs_schedule_ready,
    output logic [ENTRIES-1:0]        rs_schedule_ready_early,
    input  logic [ENTRIES-1:0]        rs_release,
    input  logic                      p0_capture,
    input  logic [ENTRIES-1:0]        rs_live,
    input  logic [DISPATCH_PORTS-1:0] dispatch_valid,
    input  logic [$clog2(ENTRIES)-1:0] dispatch_index[DISPATCH_PORTS],
    input  logic                      ordered_issue,
    // Per-interface availability, the scheduler's scan binding and the
    // entry ready vectors ("Entry Ready Info" to 1440).
    output logic [ENTRIES-1:0]        rs_int0_available,
    output logic [ENTRIES-1:0]        rs_int1_available,
    output logic [ENTRIES-1:0]        rs_mem_available,
    output logic [ENTRIES-1:0]        rs_sta_available,
    output logic [ENTRIES-1:0]        rs_std_available,
    output logic [ENTRIES-1:0]        rs_age_poll[DISPATCH_PORTS],
    output logic [ENTRIES-1:0]        rs_eligible[DISPATCH_PORTS]
);
    localparam int CMP_TAG_BITS   = (NR <= 16) ? 5 : (NR <= 32) ? 6 : 7;
    localparam int TRACK_TAG_BITS = NARROW_TAG_COMPARE ? CMP_TAG_BITS : 16;
    logic [ENTRIES-1:0] rs_int_available, rs_schedule_ready_wb_early;
    logic [ENTRIES-1:0] was_valid_q, new_row, is_all_order_q, is_seg_q;
    logic [ENTRIES-1:0] is_barrier_q, is_spec_barrier_q, is_sflags_q, is_spec_microbr_q;
    logic [ENTRIES-1:0] any_spec_microbr_vec;
    logic [ENTRIES-1:0] older_pair_q[ENTRIES];
    logic               barrier_inflight_q, spec_barrier_inflight_q, sflags_retire_inflight_q;
    logic               serial_at_head_q;
    logic [TRACK_TAG_BITS-1:0] barrier_tag_q, spec_barrier_tag_q, sflags_retire_tag_q, serial_start_tag_q;
    for (genvar r = 0; r < ENTRIES; r++) begin : detect_spec_microbr
        assign any_spec_microbr_vec[r] = rs_entries[r].valid &&
            (rs_entries[r].u.kind == U_MICROBRANCH) && rs_entries[r].u.counted;
    end
    assign has_spec_microbr = |any_spec_microbr_vec;

    // 31H: operand readiness from initialized rows and CAM lines. A selected
    // token is registered on the same edge as WB value capture, so its
    // following operand read sees all three captured values. Ports with an
    // execute_slot (P0, P1, P4 STD) may select on WB grants and stage-32
    // EU-bypass wakeups; AGU ports (P2/P3) select on WB grants (registered
    // `wb_payload` bypass next cycle, no combinational EU bypass).
    for (genvar row = 0; row < ENTRIES; row++) begin : operand_readiness
        always_comb begin
            rs_schedule_ready[row] = rs_entries[row].valid && rs_entries[row].initialized &&
                (rs_entries[row].a.ready || |wb_match_a[row]) &&
                (rs_entries[row].b.ready || |wb_match_b[row]) &&
                (rs_entries[row].f.ready || |wb_match_f[row]);
            rs_schedule_ready_wb_early[row] = rs_entries[row].valid && rs_entries[row].initialized &&
                (rs_entries[row].a.ready || |wb_match_a[row] || wb_early_match_a[row] || ld_early_match_a[row]) &&
                (rs_entries[row].b.ready || |wb_match_b[row] || wb_early_match_b[row] || ld_early_match_b[row]) &&
                (rs_entries[row].f.ready || |wb_match_f[row] || wb_early_match_f[row] || ld_early_match_f[row]);
            rs_schedule_ready_early[row] = rs_entries[row].valid && rs_entries[row].initialized &&
                (rs_entries[row].a.ready || |wb_match_a[row] || early_match_a[row]) &&
                (rs_entries[row].b.ready || |wb_match_b[row] || early_match_b[row]) &&
                (rs_entries[row].f.ready || |wb_match_f[row] || early_match_f[row]);
        end
    end

    // Stage 21L/22L: track relative insertion age between RS rows in 1-bit FFs
    // (`0` CARRY8s) and cache `is_seg` / `is_creg` class bits per row. A newly
    // inserted row has `initialized == 0` during Stage 22H, so `older_pair_q`,
    // `is_seg_q`, and `is_creg_q` are registered on the 22L edge before Stage 31H
    // ever tests `rs_entries[j].initialized`.
    for (genvar r = 0; r < ENTRIES; r++) begin : detect_new_rows
        assign new_row[r] = rs_entries[r].valid && !was_valid_q[r];
    end
    always_ff @(posedge clk) begin : age_matrix_update
        if (!reset_n || init_valid) begin
            was_valid_q              <= '0;
            is_all_order_q           <= '0;
            is_seg_q                 <= '0;
            is_barrier_q             <= '0;
            is_spec_barrier_q        <= '0;
            is_sflags_q              <= '0;
            is_spec_microbr_q        <= '0;
            barrier_inflight_q       <= 1'b0;
            barrier_tag_q            <= '0;
            spec_barrier_inflight_q  <= 1'b0;
            spec_barrier_tag_q       <= '0;
            sflags_retire_inflight_q <= 1'b0;
            sflags_retire_tag_q      <= '0;
            serial_at_head_q         <= 1'b0;
            serial_start_tag_q       <= '0;
            for (int a = 0; a < ENTRIES; a++) older_pair_q[a] <= '0;
        end else begin
            if (!serial_active) begin
                serial_at_head_q <= 1'b0;
            end else if (serial_start_tag[TRACK_TAG_BITS-1:0] != serial_start_tag_q) begin
                serial_at_head_q <= (oldest_tag != 16'd0) &&
                    (oldest_tag[TRACK_TAG_BITS-1:0] == serial_start_tag[TRACK_TAG_BITS-1:0]);
            end else if (!serial_at_head_q && oldest_tag != 16'd0 &&
                         (oldest_tag[TRACK_TAG_BITS-1:0] == serial_start_tag[TRACK_TAG_BITS-1:0])) begin
                serial_at_head_q <= 1'b1;
            end
            serial_start_tag_q <= serial_active ? serial_start_tag[TRACK_TAG_BITS-1:0] : '0;
            if (clear) begin
                barrier_inflight_q       <= 1'b0;
                spec_barrier_inflight_q  <= 1'b0;
                sflags_retire_inflight_q <= 1'b0;
            end else begin
                if (barrier_inflight_q && (oldest_tag[TRACK_TAG_BITS-1:0] != barrier_tag_q)) begin
                    barrier_inflight_q <= 1'b0;
                end
                if (spec_barrier_inflight_q && wb_p0_valid &&
                    (wb_p0_tag[TRACK_TAG_BITS-1:0] == spec_barrier_tag_q)) begin
                    spec_barrier_inflight_q <= 1'b0;
                end
                if (sflags_retire_inflight_q) begin
                    logic [CMP_TAG_BITS-1:0] diff_sf;
                    diff_sf = oldest_tag[CMP_TAG_BITS-1:0] - sflags_retire_tag_q[CMP_TAG_BITS-1:0];
                    if (oldest_tag == 16'd0 ||
                        (NARROW_TAG_COMPARE ? (!diff_sf[CMP_TAG_BITS-1] && diff_sf != '0)
                                            : (oldest_tag[TRACK_TAG_BITS-1:0] > sflags_retire_tag_q))) begin
                        sflags_retire_inflight_q <= 1'b0;
                    end
                end
            end
            if (!clear && p0_capture && rs_entries[dispatch_index[PORT_P0]].valid) begin
                logic [$clog2(ENTRIES)-1:0] p0_idx;
                p0_idx = dispatch_index[PORT_P0];
                if (is_barrier_q[p0_idx]) begin
                    barrier_inflight_q <= 1'b1;
                    barrier_tag_q      <= rs_entries[p0_idx].tag[TRACK_TAG_BITS-1:0];
                end
                if (is_spec_barrier_q[p0_idx]) begin
                    spec_barrier_inflight_q <= 1'b1;
                    spec_barrier_tag_q      <= rs_entries[p0_idx].tag[TRACK_TAG_BITS-1:0];
                end
                if (is_sflags_q[p0_idx]) begin
                    sflags_retire_inflight_q <= 1'b1;
                    sflags_retire_tag_q      <= rs_entries[p0_idx].tag[TRACK_TAG_BITS-1:0];
                end
            end
            for (int r = 0; r < ENTRIES; r++) begin
                was_valid_q[r] <= rs_entries[r].valid && !rs_release[r];
`ifndef SYNTHESIS
                if (!clear && rs_entries[r].valid && rs_release[r] &&
                        (is_barrier_q[r] || is_spec_barrier_q[r] || is_sflags_q[r])) begin
                    assert (p0_capture && dispatch_index[PORT_P0] == $clog2(ENTRIES)'(r))
                        else $fatal(1, "Port-0 barrier/sflags uop released on non-P0 port");
                end
`endif
                if (new_row[r]) begin
                    logic row_is_sflags, row_is_spec_creg, row_is_agu_seg;
                    logic row_is_mem, row_is_creg, row_is_bar, row_is_sbar, row_is_mbr;
                    row_is_sflags = (rs_entries[r].u.kind == U_FLAGS) &&
                        (rs_entries[r].u.op inside {
                            FLAGS_MOV_SYS, FLAGS_OR_SYS, FLAGS_AND_SYS,
                            FLAGS_BTS_SYS, FLAGS_BTR_SYS, FLAGS_CMOV_SYS});
                    row_is_spec_creg = pe_mode &&
                        (rs_entries[r].u.kind == U_SYSTEM) &&
                        (rs_entries[r].u.op == SYSTEM_WRITE_CREG) &&
                        rs_entries[r].u.high8;
                    row_is_agu_seg = is_agu_segment_op(rs_entries[r].u.kind, rs_entries[r].u.op);
                    row_is_mem = (rs_entries[r].u.kind inside {U_LD, U_STA, U_IO, U_CHECK_ADDR}) ||
                        (rs_entries[r].u.kind == U_SELECT && rs_entries[r].u.op[4]);
                    row_is_creg = rs_entries[r].u.kind == U_SYSTEM &&
                        (rs_entries[r].u.op inside {
                            SYSTEM_READ_CREG, SYSTEM_WRITE_CREG, SYSTEM_COMMAND_CREG,
                            SYSTEM_CHECK_INST_BP, SYSTEM_LOADMAR});
                    row_is_sbar = rs_entries[r].u.reg37_write || row_is_sflags || row_is_spec_creg;
                    row_is_bar  =
                        (rs_entries[r].u.kind == U_SYSTEM &&
                         ((rs_entries[r].u.op == SYSTEM_WRITE_CREG && !row_is_spec_creg) ||
                          (rs_entries[r].u.op == SYSTEM_COMMAND_CREG))) ||
                        (rs_entries[r].u.kind == U_FP &&
                         (rs_entries[r].u.op inside {
                             FP_OP_FSW_WRITE, FP_OP_FSW_AND, FP_OP_TOP_RESET,
                             FP_OP_FIP_WRITE, FP_OP_FCC_CLEAR}));
                    row_is_mbr = (rs_entries[r].u.kind == U_MICROBRANCH) && rs_entries[r].u.counted;
                    is_seg_q[r]          <= row_is_agu_seg;
                    is_sflags_q[r]       <= row_is_sflags;
                    is_spec_barrier_q[r] <= row_is_sbar;
                    is_barrier_q[r]      <= row_is_bar;
                    is_spec_microbr_q[r] <= row_is_mbr;
                    is_all_order_q[r]    <= row_is_mem || row_is_agu_seg || row_is_creg ||
                                            row_is_bar || row_is_sbar || row_is_mbr;
                end
            end
            for (int a = 0; a < ENTRIES; a++) begin
                for (int b = a + 1; b < ENTRIES; b++) begin
                    if (new_row[a] && new_row[b]) begin
                        // Same-cycle 21L admissions have consecutive tags within 0..2;
                        // 3-bit modular difference avoids 16-bit CARRY8 comparators.
                        logic a_older;
                        a_older = 3'(rs_entries[b].tag[2:0] - rs_entries[a].tag[2:0]) inside {3'd1, 3'd2};
                        older_pair_q[a][b] <= !a_older;
                        older_pair_q[b][a] <= a_older;
                    end else if (new_row[a]) begin
                        older_pair_q[a][b] <= 1'b1;
                        older_pair_q[b][a] <= 1'b0;
                    end else if (new_row[b]) begin
                        older_pair_q[a][b] <= 1'b0;
                        older_pair_q[b][a] <= 1'b1;
                    end
                end
            end
        end
    end

    // Age polling is independent of readiness and ends at a priority register.
    // Fig. 7.14 / §7.4.1.1 / US5689674: five RS interfaces (P0 IEU0/MUL/SHIFT,
    // P1 IEU1/JEU, P2 LDA, P3 STA, P4 STD), bound at 21L via rs_entries[].port1.
    // 31H: EU/MEM arbitration input and interface binding per row.
    // Include sflags_retire_inflight_q so non-renamed state readers (U_LD/U_STA/U_SEG/
    // U_IO/U_SELECT/U_SYSTEM) never observe stale committed EFLAGS/IOPL/VM before a
    // preceding SystemFlags write retires at Stage 93.
    wire barrier_active = (barrier_inflight_q &&
        (oldest_tag[TRACK_TAG_BITS-1:0] == barrier_tag_q)) ||
        spec_barrier_inflight_q || sflags_retire_inflight_q;
    always_comb begin : rs_resources
        logic [ENTRIES-1:0] live_all_order_vec, live_seg_vec, live_barrier_vec, live_microbr_vec;
        logic older_all_order_pending;
        logic older_seg_pending;
        logic older_barrier_pending;
        logic older_microbr_pending, microbr_blocks_sidefx;
        logic [CMP_TAG_BITS-1:0] paired_store_next_narrow;
        paired_store_next_narrow = paired_store_tag[CMP_TAG_BITS-1:0] + CMP_TAG_BITS'(1);
        for (int k = 0; k < ENTRIES; k++) begin
            live_all_order_vec[k] = rs_entries[k].valid && was_valid_q[k] && is_all_order_q[k];
            live_seg_vec[k]       = rs_entries[k].valid && was_valid_q[k] && is_seg_q[k];
            live_barrier_vec[k]   = rs_entries[k].valid && was_valid_q[k] && (is_barrier_q[k] || is_spec_barrier_q[k]);
            live_microbr_vec[k]   = rs_entries[k].valid && was_valid_q[k] && is_spec_microbr_q[k];
        end
        older_all_order_pending = 1'b0;
        older_seg_pending = 1'b0;
        older_barrier_pending = 1'b0;
        older_microbr_pending = 1'b0;
        microbr_blocks_sidefx = 1'b0;
        rs_int_available = '0;
        rs_int0_available = '0;
        rs_int1_available = '0;
        rs_mem_available = '0;
        rs_sta_available = '0;
        rs_std_available = '0;
        for (int p = 0; p < DISPATCH_PORTS; p++) rs_age_poll[p] = '0;
        for (int j = 0; j < ENTRIES; j++) begin
            logic [CMP_TAG_BITS-1:0] diff_cutoff, diff_flags;
            logic a_nz, row_within_cutoff, row_is_oldest, row_a_is_oldest, row_older_flags, row_is_paired_next, seg_needs_order, ld_desc_sel_sidefx;
            logic spec_barrier_ready, sflags_read_ready, sys_spec_creg;
            seg_needs_order = 1'b0;
            ld_desc_sel_sidefx = 1'b0;
            spec_barrier_ready = 1'b0;
            sflags_read_ready = 1'b0;
            sys_spec_creg = 1'b0;
`ifdef Z86_HW_PATH
            a_nz = NARROW_TAG_COMPARE ? rs_entries[j].a.tag[CMP_TAG_BITS] : (|rs_entries[j].a.tag);
`else
            a_nz = |rs_entries[j].a.tag;
`endif
            diff_cutoff = recovery_cutoff[CMP_TAG_BITS-1:0] - rs_entries[j].tag[CMP_TAG_BITS-1:0];
            diff_flags  = rs_entries[j].tag[CMP_TAG_BITS-1:0] - flags_state_tag[CMP_TAG_BITS-1:0];
            row_within_cutoff  = NARROW_TAG_COMPARE ? !diff_cutoff[CMP_TAG_BITS-1] : (rs_entries[j].tag <= recovery_cutoff);
            row_is_oldest      = NARROW_TAG_COMPARE ? (rs_entries[j].tag[CMP_TAG_BITS-1:0] == oldest_tag[CMP_TAG_BITS-1:0]) :
                                                      (rs_entries[j].tag == oldest_tag);
            row_a_is_oldest    = NARROW_TAG_COMPARE ? (a_nz && rs_entries[j].a.tag[CMP_TAG_BITS-1:0] == oldest_tag[CMP_TAG_BITS-1:0]) :
                                                      (rs_entries[j].a.tag == oldest_tag);
            row_older_flags    = NARROW_TAG_COMPARE ? diff_flags[CMP_TAG_BITS-1] : (rs_entries[j].tag < flags_state_tag);
            row_is_paired_next = NARROW_TAG_COMPARE ? (rs_entries[j].tag[CMP_TAG_BITS-1:0] == paired_store_next_narrow) :
                                                      (paired_store_tag + uop_tag_t'(1) == rs_entries[j].tag);
            older_all_order_pending = |(live_all_order_vec & older_pair_q[j]);
            older_seg_pending       = |(live_seg_vec       & older_pair_q[j]);
            older_barrier_pending   = |(live_barrier_vec   & older_pair_q[j]);
            older_microbr_pending   = |(live_microbr_vec   & older_pair_q[j]);
            microbr_blocks_sidefx   = older_microbr_pending || spec_microbr_inflight;
            spec_barrier_ready      = serial_at_head_q ?
                                      (!older_all_order_pending && !mem_slot_busy && !seg_busy &&
                                       !barrier_active && !spec_microbr_inflight) :
                                      row_is_oldest;
            // is_sflags_q is a subset of is_spec_barrier_q -> live_barrier_vec, so
            // !older_barrier_pending already covers all older in-RS system-flag writes.
            sflags_read_ready       = serial_at_head_q ?
                                      (!sflags_retire_inflight_q &&
                                       !older_barrier_pending && !barrier_active) :
                                      ((!flags_state_busy || row_older_flags) && !older_barrier_pending && !barrier_active);
            if (rs_entries[j].valid) begin
                case (rs_entries[j].u.kind)
                    U_LD, U_IO, U_CHECK_ADDR: rs_age_poll[PORT_P2][j] = 1;
                    U_STA: rs_age_poll[SHARED_AGU ? PORT_P2 : PORT_P3][j] = 1;
                    U_SEG: rs_age_poll[is_agu_segment_op(rs_entries[j].u.kind, rs_entries[j].u.op) ? PORT_P2 : PORT_P0][j] = 1;
                    U_STD: rs_age_poll[PORT_P4][j] = 1;
                    default: rs_age_poll[(!SINGLE_ALU && rs_entries[j].port1) ? PORT_P1 : PORT_P0][j] = 1;
                endcase
            end
            if (rs_entries[j].valid && rs_entries[j].initialized && !faulted && !halted) begin
                if (!recovery_active || row_within_cutoff) begin
                    if (rs_entries[j].u.kind == U_STD) begin
                        rs_std_available[j] = 1;
                    end else if (rs_entries[j].u.kind == U_STA) begin
                        rs_sta_available[j] = !older_barrier_pending && !barrier_active &&
                            !older_seg_pending && !seg_busy && !microbr_blocks_sidefx;
                    end else if (rs_entries[j].u.kind == U_LD ||
                        rs_entries[j].u.kind == U_IO || rs_entries[j].u.kind == U_CHECK_ADDR ||
                        is_agu_segment_op(rs_entries[j].u.kind, rs_entries[j].u.op)) begin
                        seg_needs_order = is_agu_segment_op(rs_entries[j].u.kind, rs_entries[j].u.op) &&
                            (rs_entries[j].u.op != SEG_READ_FIELD) &&
                            !(rs_entries[j].u.op == SEG_BUILD &&
                              rs_entries[j].u.address.displacement[SEG_COMMAND_VALID_BIT] &&
                              (rs_entries[j].u.address.displacement[8:4] inside {5'h0f, 5'h10, 5'h11, 5'h12, 5'h13}));
                        ld_desc_sel_sidefx = (rs_entries[j].u.kind == U_LD) &&
                            (rs_entries[j].u.size == 2'd3) &&
                            (decode_uop_lseg(rs_entries[j].u.seg) inside {LSEG_GDTR, LSEG_LDTR, LSEG_IDTR});
                        rs_mem_available[j] = !older_barrier_pending && !barrier_active && !older_seg_pending && !seg_busy &&
                            (!seg_needs_order || spec_barrier_ready) &&
                            (!(is_seg_q[j] || rs_entries[j].u.kind == U_IO || ld_desc_sel_sidefx) || !microbr_blocks_sidefx) &&
                            (!(rs_entries[j].u.kind == U_IO &&
                               (rs_entries[j].u.op inside {IO_WRITE_PAIRED, IO_READ_PAIRED})) ||
                             (paired_store_ready && row_is_paired_next));
                    end
                    else begin
                        case (rs_entries[j].u.kind)
                            U_MUL: rs_int_available[j] = 1'b1;
                            U_DIV: rs_int_available[j] = md_ready && !p0_slot_md_busy &&
                                !(dispatch_valid[PORT_P0] &&
                                  dispatch_index[PORT_P0] != $clog2(ENTRIES)'(j) &&
                                  (rs_entries[dispatch_index[PORT_P0]].u.kind == U_DIV));
                            U_FP: rs_int_available[j] =
                                !older_barrier_pending && !barrier_active &&
                                (!(rs_entries[j].u.op inside {
                                    FP_OP_CHECK, FP_OP_FSW_WRITE, FP_OP_FSW_AND,
                                    FP_OP_TOP_RESET, FP_OP_FIP_WRITE, FP_OP_FCC_CLEAR}) || row_is_oldest) &&
                                ((rs_entries[j].u.op != FP_OP_MERGE) ||
                                 !rs_entries[j].u.address.displacement[3] ||
                                 row_is_oldest ||
                                 row_a_is_oldest);
                            U_FP_PIPE: rs_int_available[j] =
                                !older_barrier_pending && !barrier_active &&
                                (!(rs_entries[j].u.op inside {FP_PIPE_DIV, FP_PIPE_SQRT, FP_PIPE_REM}) ||
                                 (fp_div_ready && !p0_slot_fp_div_busy &&
                                  !(dispatch_valid[PORT_P0] &&
                                    dispatch_index[PORT_P0] != $clog2(ENTRIES)'(j) &&
                                    (rs_entries[dispatch_index[PORT_P0]].u.kind == U_FP_PIPE) &&
                                    (rs_entries[dispatch_index[PORT_P0]].u.op inside {FP_PIPE_DIV, FP_PIPE_SQRT, FP_PIPE_REM}))));
                            U_ALU: rs_int_available[j] =
                                (!rs_entries[j].u.reg37_write || spec_barrier_ready) &&
                                ((rs_entries[j].u.flags_local && rs_entries[j].u.flags_read) ?
                                 row_is_oldest : 1'b1) &&
                                (rs_entries[j].u.op != ALU_ADD_DF || sflags_read_ready);
                            U_BIT: rs_int_available[j] =
                                (!rs_entries[j].u.reg37_write || spec_barrier_ready) &&
                                (!((rs_entries[j].u.high8 && rs_entries[j].u.flags_read) || rs_entries[j].u.counted) ||
                                 row_is_oldest);
                            U_EA: rs_int_available[j] =
                                (!rs_entries[j].u.reg37_write || spec_barrier_ready) &&
                                (rs_entries[j].u.op != EA_REG37_FINAL || row_is_oldest) &&
                                (rs_entries[j].u.op != EA_STRIDE || sflags_read_ready);
                            U_MOV: rs_int_available[j] =
                                (!rs_entries[j].u.reg37_write || spec_barrier_ready) &&
                                (rs_entries[j].u.op != MOV_FLAG_EXTRACT ||
                                 (sflags_read_ready && (serial_at_head_q || row_is_oldest))) &&
                                (!(rs_entries[j].u.op inside {MOV_CONTROL_REG37, MOV_EVENT_RETURN_IP}) || row_is_oldest);
                            U_SELECT: rs_int_available[j] =
                                (!rs_entries[j].u.reg37_write || spec_barrier_ready) &&
                                (!rs_entries[j].u.op[4] || (!older_barrier_pending && !barrier_active));
                            U_FLAGS: rs_int_available[j] =
                                (rs_entries[j].u.op == FLAGS_SNAPSHOT) ? row_is_oldest :
                                (is_sflags_q[j] ?
                                 (serial_at_head_q ? (sflags_read_ready && spec_barrier_ready) : row_is_oldest) : 1'b1);
                            U_SYSTEM: begin
                                sys_spec_creg = pe_mode && (rs_entries[j].u.op == SYSTEM_WRITE_CREG) && rs_entries[j].u.high8;
                                rs_int_available[j] =
                                    (!(rs_entries[j].u.op inside {SYSTEM_READ_CREG, SYSTEM_LOADMAR}) ||
                                     (!older_barrier_pending && !barrier_active && !microbr_blocks_sidefx)) &&
                                    ((rs_entries[j].u.op != SYSTEM_MS_COUNT) || !microbr_blocks_sidefx) &&
                                    ((rs_entries[j].u.op != SYSTEM_FE_SYNC) ||
                                     ((serial_at_head_q ? (!older_barrier_pending && !barrier_active) : row_is_oldest) &&
                                      !microbr_blocks_sidefx && !cache_maint_busy)) &&
                                    ((rs_entries[j].u.op != SYSTEM_SET_NEXT_IP) ||
                                     (((pe_mode && serial_at_head_q) ?
                                       (!older_seg_pending && !seg_busy && !older_barrier_pending && !barrier_active) :
                                       row_is_oldest) && !microbr_blocks_sidefx)) &&
                                    (!((rs_entries[j].u.op == SYSTEM_WRITE_CREG && !sys_spec_creg) ||
                                       (rs_entries[j].u.op inside {SYSTEM_COMMAND_CREG, SYSTEM_CHECK_INST_BP}) ||
                                       (rs_entries[j].u.op == SYSTEM_SIGEVENT && !rs_entries[j].u.counted)) || row_is_oldest) &&
                                    (!sys_spec_creg || spec_barrier_ready);
                            end
                            U_SEG: rs_int_available[j] = !microbr_blocks_sidefx && (!rs_entries[j].u.reg37_write || spec_barrier_ready);
                            default: rs_int_available[j] = !rs_entries[j].u.reg37_write || spec_barrier_ready;
                        endcase
                        rs_int0_available[j] = rs_int_available[j] && (SINGLE_ALU || !rs_entries[j].port1);
                        rs_int1_available[j] = !SINGLE_ALU && rs_int_available[j] && rs_entries[j].port1;
                    end
                end
            end
        end
    end
`ifndef SYNTHESIS
    // Simulation check: 1-bit registered age matrix and narrow 7-bit tag compares
    // match full 16-bit tag order for every initialized RS entry.
    always_ff @(posedge clk) if (reset_n && !init_valid && !faulted && !halted) begin
        for (int j = 0; j < ENTRIES; j++) begin
            if (rs_entries[j].valid && rs_entries[j].initialized) begin
                if (NARROW_TAG_COMPARE) begin
                    logic [CMP_TAG_BITS-1:0] dc, df;
                    dc = recovery_cutoff[CMP_TAG_BITS-1:0] - rs_entries[j].tag[CMP_TAG_BITS-1:0];
                    df = rs_entries[j].tag[CMP_TAG_BITS-1:0] - flags_state_tag[CMP_TAG_BITS-1:0];
                    if (recovery_active)
                        assert ((!dc[CMP_TAG_BITS-1]) == (rs_entries[j].tag <= recovery_cutoff))
                            else $fatal(1, "RS narrow recovery_cutoff compare diverged from 16-bit");
                    assert ((rs_entries[j].tag[CMP_TAG_BITS-1:0] == oldest_tag[CMP_TAG_BITS-1:0]) ==
                            (rs_entries[j].tag == oldest_tag))
                        else $fatal(1, "RS narrow oldest_tag compare diverged from 16-bit");
                    if (!Z86_HW_PATH_EN && rs_entries[j].u.kind == U_FP && rs_entries[j].u.op == FP_OP_MERGE)
                        assert (((|rs_entries[j].a.tag) &&
                                 rs_entries[j].a.tag[CMP_TAG_BITS-1:0] == oldest_tag[CMP_TAG_BITS-1:0]) ==
                                (rs_entries[j].a.tag == oldest_tag))
                            else $fatal(1, "RS narrow FP_OP_MERGE a.tag == oldest_tag diverged from 16-bit");
                    if (flags_state_busy)
                        assert (df[CMP_TAG_BITS-1] == (rs_entries[j].tag < flags_state_tag))
                            else $fatal(1, "RS narrow flags_state_tag compare diverged from 16-bit");
                    if (paired_store_ready && rs_entries[j].u.kind == U_IO &&
                        (rs_entries[j].u.op inside {IO_WRITE_PAIRED, IO_READ_PAIRED}))
                        assert ((rs_entries[j].tag[CMP_TAG_BITS-1:0] ==
                                 paired_store_tag[CMP_TAG_BITS-1:0] + CMP_TAG_BITS'(1)) ==
                                (paired_store_tag + uop_tag_t'(1) == rs_entries[j].tag))
                            else $fatal(1, "RS narrow paired_store_tag compare diverged from 16-bit");
                end
            end
            if (rs_entries[j].valid && rs_entries[j].initialized && !new_row[j]) begin
                if (is_agu_segment_op(rs_entries[j].u.kind, rs_entries[j].u.op)) begin
                    logic ref_seg_older;
                    ref_seg_older = 1'b0;
                    for (int k = 0; k < ENTRIES; k++)
                        if (rs_entries[k].valid && is_agu_segment_op(rs_entries[k].u.kind, rs_entries[k].u.op) &&
                            rs_entries[k].tag < rs_entries[j].tag)
                            ref_seg_older = 1'b1;
                    assert ((|(rs_resources.live_seg_vec & older_pair_q[j])) == ref_seg_older)
                        else $fatal(1, "RS registered seg age matrix diverged from tag order");
                end
            end
        end
    end
`endif
    // 31H: entry ready = operand ready & interface available & not held.
    always_comb begin : unreserved_candidates
        // Prospective operand readiness ends at the schedule-token register.
        // Ports with execute_slot (P0, P1, P4 STD) may wake early; stage 32
        // verifies ready operands and releases unready tokens safely.
        rs_eligible[PORT_P0] = rs_int0_available & rs_schedule_ready_early;
        rs_eligible[PORT_P1] = SINGLE_ALU ? '0 : (rs_int1_available & rs_schedule_ready_early);
        rs_eligible[PORT_P2] = (SHARED_AGU ? (rs_mem_available | rs_sta_available) : rs_mem_available) & rs_schedule_ready_wb_early;
        rs_eligible[PORT_P3] = SHARED_AGU ? '0 : (rs_sta_available & rs_schedule_ready_wb_early);
        rs_eligible[PORT_P4] = rs_std_available & (RS_STD_EU_BYPASS ? rs_schedule_ready_early : rs_schedule_ready_wb_early);
        for (int port_index = 0; port_index < DISPATCH_PORTS; port_index++) begin
            if (dispatch_valid[port_index]) begin
                for (int p = 0; p < DISPATCH_PORTS; p++)
                    rs_eligible[p][dispatch_index[port_index]] = 0;
            end
        end
`ifndef SYNTHESIS
        if (ordered_issue) begin
            for (int row = 0; row < ENTRIES; row++) begin
                for (int older = 0; older < ENTRIES; older++) begin
                    // An accepted older dispatch can refill with its successor
                    // on this edge. Held tokens remain owners until accepted;
                    // an unready older row blocks every port class.
                    if (rs_entries[older].valid && !rs_release[older] &&
                        rs_entries[older].tag < rs_entries[row].tag) begin
                        for (int p = 0; p < DISPATCH_PORTS; p++)
                            rs_eligible[p][row] = 0;
                    end
                end
            end
        end
`endif
    end
    // Simulation checks: ROB credit and the mul/div macro reservation.
    logic unused_md_sim;
    assign unused_md_sim = md_reserved ^ (&rs_live);
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !init_valid) begin
            for (int x = 0; x < ENTRIES; x++)
            if (rs_entries[x].valid) begin
                assert (rs_live[x])
                else $fatal(1, "RS lacks ROB credit");
            end
    end
`endif
endmodule
