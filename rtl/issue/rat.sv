// P6-style integer RAT: independent low/high-byte mappings, producer widths,
// same-group forwarding and exact-tag retirement release. Values live in ROB/RRF.
// Shen & Lipasti §§7.3.4.3–7.3.4.5 / Fig. 7.13; US6047369 Figs. 15C–16B:
// read -> retirement override -> older-lane override -> coverage/prefix checks.
// US5721855 Fig. 13: 21H array/retirement, 21L PDst override/stall/map write.
// Dynamic flag writers may advertise no guaranteed coverage until retirement.
//
// Signal map for US5721855 Fig. 12 (RAT 132): RAT array 1220 → low_banks /
// low_q, high_q, cf_q, oszap_q (split CF vs. OSZAP flag banks per Shen &
// Lipasti §7.3.4.3 / US6047369 so INC/DEC and CLC/STC/BT do not false-stall
// independent flag readers); retirement override logic 1230 → retirement_release
// (*_released); read override logic 1250 → source_lookup (older-lane PDst
// override, then coverage stalls in accepted_prefix); priority write logic
// 1210 → map_updates and the 21L map write. Next pointer logic 1240 is in
// ALLOC (allocator.sv), which assigns PDsts; z86 has no separate block for it.
module rat
    import z86_pkg::*;
#(
    parameter int LANES = 1,
    parameter int RETIRE_LANES = 1,
    parameter bit ENABLE_PARTIAL_MERGE = 1'b0,
    parameter bit PREFIX_RETIRE = 1'b0,
    parameter bit USE_PREDEC = 1'b0
) (
    input  logic                    clk,
    input  logic                    reset_n,
    input  logic                    clear,
    // Stage 21 coordination: lane_valid permits speculative lookup. ALLOC
    // supplies the final accepted prefix as a mask, after queue/BAC readiness
    // and recovery. Retirement remains independent when admission is blocked.
    input  logic [LANES-1:0]        accept,
    input  logic [LANES-1:0]        lane_valid,

    // The µop stream itself: every logical name, width and flag request this
    // map needs is a field of it. A wrapper used to decompose these into
    // twelve separate request arrays and reassemble the renamed result from
    // nine more, which put twenty-two ports between the ID queue and the RAT.
    input  uop_t                    emitting_uop[LANES],
    input  rat_int_predec_t         predec_int[LANES] = '{default: '0},
    input  uop_tag_t                destination_tag[LANES],

    output logic [LANES-1:0]        flags_stall,
    output logic [LANES-1:0]        partial_register_stall,
    output logic [LANES-1:0]        ready_mask,
    output psrc_t                   source_a_psrc[LANES],
    output psrc_t                   source_b_psrc[LANES],
    output logic [LANES-1:0]        source_a_stall,
    output logic [LANES-1:0]        source_b_stall,
    output logic [LANES-1:0]        source_a_high8,
    output logic [LANES-1:0]        source_b_high8,
    output logic [1:0]              merge_mode[LANES],
    output logic [LANES-1:0]        merge_from_b,
    output logic [LANES-1:0]        merge_b_addr,
    output logic [1:0]              load_rrf_merge_mode[LANES],
    output logic [2:0]              load_rrf_merge_gpr[LANES],
    output psrc_t                   flags_psrc[LANES],

    // Stage-21 PSrc names, captured in RS at 21L for its 22H ROB/RRF read.
    // AIMM bypasses this block; only source kind and physical name cross E1.
    output read_source_t            renamed_a[LANES],
    output read_source_t            renamed_b[LANES],
    output logic [LANES-1:0]        renamed_flags_in_rob,
    output logic [LANES-1:0]        renamed_flags_local,
    output uop_tag_t                renamed_flags_tag[LANES],

    // Retirement feedback: release only the exact mapped producer. A newer
    // accepted writer wins a same-edge release; values are written by RRF.
    input  logic [RETIRE_LANES-1:0] retire_valid,
    input  logic [RETIRE_LANES-1:0] retire_destination_valid,
    input  logic [RETIRE_LANES-1:0] retire_flags,
    input  logic [5:0]              retire_destination[RETIRE_LANES],
    input  uop_tag_t                retire_tag[RETIRE_LANES],

    // Committed RRF upper-zero flags (values_q[0..7]) for zero-upper partial-reg elision.
    input  logic [7:0]              rrf_hi24_zero = 8'd0,
    input  logic [7:0]              rrf_hi16_zero = 8'd0,
    input  logic [3:0]              rrf_hi8_zero  = 4'd0,
    input  logic                    code32 = 1'b1
);
    typedef struct packed {
        logic in_rob;
        z86_pkg::uop_tag_t tag;
        logic [1:0] size;
    } mapping_t;
    typedef struct packed {
        logic in_rob, stall, high8;
        z86_pkg::uop_tag_t tag;
    } lookup_t;
    typedef struct packed {
        logic in_rob;
        logic [5:0] position;
    } low_control_t;
    typedef struct packed {
        uop_tag_t tag;
        logic [1:0] size;
    } producer_t;
    low_control_t low_q[NLOG_INT], low_released[NLOG_INT], low_d[NLOG_INT];
    localparam int WRITER_BITS = LANES > 1 ? $clog2(LANES) : 1;
    logic [WRITER_BITS-1:0] low_writer[NLOG_INT];
    logic [LANES-1:0] low_write;
    logic [4:0] low_address[2*LANES];
    producer_t low_read_bank[2*LANES][LANES], low_read[2*LANES];
    // Full payload views are for identity assertions only, never hardware ports.
`ifndef SYNTHESIS
    // synthesis translate_off
    producer_t low_monitor_bank[LANES][NLOG_INT], low_monitor[NLOG_INT];
    for (genvar row = 0; row < NLOG_INT; row++) begin : low_monitor_views
        assign low_monitor[row] = low_monitor_bank[low_writer[row]][row];
    end
    // synthesis translate_on
`endif
    mapping_t high_q[4], high_released[4], high_d[4];
    typedef struct packed {
        logic in_rob;
        z86_pkg::uop_tag_t tag;
        logic coverage;
    } cf_mapping_t;
    typedef struct packed {
        logic in_rob;
        z86_pkg::uop_tag_t tag;
        logic [4:0] coverage;
    } oszap_mapping_t;
    cf_mapping_t cf_q, cf_released, cf_d;
    oszap_mapping_t oszap_q, oszap_released, oszap_d;
    // 21L: speculative upper-zero tracking for GPRs 0..7 (hi24: [31:8]==0, hi16: [31:16]==0,
    // hi8: [15:8]==0). When an 8-bit/16-bit zero-extending producer writes a GPR whose upper
    // bits are already known zero, promote its RAT width so wider reads avoid stalling.
    logic [7:0] spec_hi24_zero_q, spec_hi24_zero_d;
    logic [7:0] spec_hi16_zero_q, spec_hi16_zero_d;
    logic [3:0] spec_hi8_zero_q,  spec_hi8_zero_d;
    // 21L: speculative upper-bytes-in-RRF tracking for GPRs 0..7. When a partial
    // U_LD (MOV AL/AX, [mem]) writes a GPR whose upper bytes match committed RRF
    // `values_q[r]`, splice `values_q[r][31:8/16]` at WB_LOAD and promote RAT to 32-bit.
    logic [7:0] spec_hi24_rrf_q, spec_hi24_rrf_d;
    logic [7:0] spec_hi16_rrf_q, spec_hi16_rrf_d;
    // 21L: registered effective low-bank write size for GPRs 0..7 so partial-merge
    // eligibility reads pure FFs rather than LUTRAM `low_read`.
    logic [1:0] low_size_q[8], low_size_d[8];
    extraction_t eff_lane[LANES];
    logic [LANES-1:0] lane_next_hi24, lane_next_hi16, lane_next_hi8;
    logic [LANES-1:0] lane_next_hi24_rrf, lane_next_hi16_rrf;
    logic [LANES-1:0] redirect_b;

    function automatic logic is_zext_partial_writer(input uop_t u);
        return (u.kind == U_LD    && (u.op inside {LD_READ, LD_RMW, LD_RAM_ONLY})) ||
               (u.kind == U_ALU   && !(u.op inside {ALU_AAA, ALU_AAS, ALU_DAA, ALU_DAS, ALU_SUB_NZ})) ||
               (u.kind == U_MOV   && (u.op == 5'd0)) ||
               (u.kind == U_FP    && (u.op == FP_OP_MERGE)) ||
               (u.kind == U_SHIFT) ||
               (u.kind == U_SET);
    endfunction

    // Stage-21 request decode. These are pure
    // functions of the µop; naming them here keeps the map's own reads local.
    logic [LANES-1:0] destination_valid, cf_write, oszap_write, source_a_valid, source_b_valid;
    logic [LANES-1:0] merge_a_cand, merge_b_cand, merge_ld_b_cand;
    logic [4:0] source_a[LANES], source_b[LANES], destination[LANES];
    extraction_t source_a_lane[LANES], source_b_lane[LANES], destination_lane[LANES];
    flag_mask_t flags_read_mask[LANES], flags_write_mask[LANES];
    rat_int_predec_t lane_int_dec[LANES];
    for (genvar lane = 0; lane < LANES; lane++) begin : requests
        assign lane_int_dec[lane] = USE_PREDEC ? predec_int[lane] : compute_rat_int_predec(emitting_uop[lane]);
        assign destination_valid[lane] = emitting_uop[lane].dest != 8'(NONE) &&
            emitting_uop[lane].dest < 8'(NLOG_INT);
        assign destination[lane] = emitting_uop[lane].dest[4:0];
        assign destination_lane[lane] = written_lane(emitting_uop[lane]);
        assign cf_write[lane] = uop_mask_is_eflags(emitting_uop[lane].kind) && emitting_uop[lane].mask[0];
        assign oszap_write[lane] = uop_mask_is_eflags(emitting_uop[lane].kind) && (|emitting_uop[lane].mask[5:1]);
        assign flags_write_mask[lane] = lane_int_dec[lane].guaranteed_fmask;
        assign flags_read_mask[lane] = emitting_uop[lane].flags_read ? emitting_uop[lane].required_flags : 6'd0;
        assign source_a_valid[lane] = !emitting_uop[lane].a.imm &&
            emitting_uop[lane].a.selector < 8'(NLOG_INT);
        assign source_b_valid[lane] = !emitting_uop[lane].b.imm &&
            emitting_uop[lane].b.selector < 8'(NLOG_INT);
        assign source_a[lane] = emitting_uop[lane].a.selector[4:0];
        assign source_b[lane] = emitting_uop[lane].b.selector[4:0];
        assign source_a_lane[lane] = '{emitting_uop[lane].a.size, emitting_uop[lane].a.high8};
        assign source_b_lane[lane] = '{emitting_uop[lane].b.size, emitting_uop[lane].b.high8};
        // 21H: partial GPR writers eligible for in-place 32-bit upper-bit merge on Port 0/1 ALU
        // or Port 2 AGU/MOB (`U_LD`). `merge_b_cand` reuses idle `source_b` (LITERAL_ZERO) to fetch
        // old 32-bit `dest`; `merge_a_cand` reuses `source_a` (ALU/SHIFT or `[dest+idx]` U_LD);
        // `merge_ld_b_cand` reuses 32-bit `source_b` on indexed loads (`[base+dest]`, e.g. shade tables).
        assign merge_b_cand[lane] = ENABLE_PARTIAL_MERGE &&
            (lane_int_dec[lane].merge_b_base || (code32 && lane_int_dec[lane].merge_b_cs_dep));
        assign merge_a_cand[lane] = ENABLE_PARTIAL_MERGE &&
            destination_valid[lane] && (destination[lane] < 5'd8) && (destination_lane[lane].size < 2'd2) &&
            !emitting_uop[lane].a.imm && (emitting_uop[lane].a.selector == {3'd0, destination[lane]}) &&
            ((!destination_lane[lane].high8 &&
              ((emitting_uop[lane].kind == U_ALU &&
                !(emitting_uop[lane].op inside {ALU_AAA, ALU_AAS, ALU_DAA, ALU_DAS, ALU_SUB_NZ}) &&
                !(emitting_uop[lane].flags_local && emitting_uop[lane].flags_read)) ||
               (emitting_uop[lane].kind == U_SHIFT))) ||
             (emitting_uop[lane].kind == U_LD &&
              (emitting_uop[lane].op inside {LD_READ, LD_RMW, LD_RAM_ONLY}) &&
              !emitting_uop[lane].address_counted &&
              emitting_uop[lane].a.size == 2'd2 && !emitting_uop[lane].a.high8));
        assign merge_ld_b_cand[lane] = ENABLE_PARTIAL_MERGE &&
            destination_valid[lane] && (destination[lane] < 5'd8) && (destination_lane[lane].size < 2'd2) &&
            !emitting_uop[lane].b.imm && (emitting_uop[lane].b.selector == {3'd0, destination[lane]}) &&
            emitting_uop[lane].b.size == 2'd2 && !emitting_uop[lane].b.high8 &&
            emitting_uop[lane].kind == U_LD &&
            (emitting_uop[lane].op inside {LD_READ, LD_RMW, LD_RAM_ONLY}) &&
            !emitting_uop[lane].address_counted;
    end

    // ---- Fig. 12 RAT array 1220 -----------------------------------------------
    // 21L single-write banks / 21H asynchronous source reads. The latest
    // accepted lane owns each logical row; in_rob hides unwritten payload.
    // P6 Fig. 12 supplies array/override ownership; these banks implement its
    // multiport access on FPGA LUTRAM without changing rename latency.
    for (genvar lane = 0; lane < LANES; lane++) begin : low_banks
        (* ram_style = "distributed" *) logic [$bits(producer_t)-1:0] words[NLOG_INT];
        assign low_write[lane] = accept[lane] && ready_mask[lane] && destination_valid[lane] &&
            (!eff_lane[lane].high8 || eff_lane[lane].size != 0);
        assign low_address[2*lane] = source_a[lane];
        assign low_address[2*lane+1] = merge_b_cand[lane] ? destination[lane] : source_b[lane];
        // 21L: reset/clear mask installation, but never reset payload RAM.
        always_ff @(posedge clk) begin
            if (reset_n && !clear && low_write[lane])
                words[destination[lane]] <= producer_t'{destination_tag[lane], eff_lane[lane].size};
        end
        for (genvar port_index = 0; port_index < 2*LANES; port_index++) begin : reads
            assign low_read_bank[port_index][lane] = producer_t'(words[low_address[port_index]]);
        end
`ifndef SYNTHESIS
        // synthesis translate_off
        for (genvar row = 0; row < NLOG_INT; row++) begin : monitor
            assign low_monitor_bank[lane][row] = producer_t'(words[row]);
        end
        // synthesis translate_on
`endif
    end
    for (genvar port_index = 0; port_index < 2*LANES; port_index++) begin : low_reads
        assign low_read[port_index] = (LANES == 1) ? low_read_bank[port_index][0]
            : low_read_bank[port_index][low_writer[low_address[port_index]]];
    end
    // 21L: install the youngest accepted writer, independently of retirement.
    always_ff @(posedge clk) begin
        if (reset_n && !clear)
            for (int lane = 0; lane < LANES; lane++)
                if (low_write[lane]) low_writer[destination[lane]] <= WRITER_BITS'(lane);
    end

    // 21H: propagate zero-upper flags and in-place partial-register upper-bit merge
    // eligibility across rename lanes. Zero-upper writers promote with zero false
    // dependency; non-zero-upper eligible writers merge old 32-bit `dest` in-place
    // on Port 0/1 ALU so subsequent wider reads never stall waiting for ROB retirement.
    // Reads only registered `low_q`/`high_q`/`low_read`/`spec_hi*_zero_q`/`rrf_hi*_zero`
    // (zero dependence on late `retire_valid`).
    // 21H: compute effective destination lanes and parallel zero-upper / RRF-upper /
    // in-place partial-merge eligibility directly from registered RAT/RRF state.
    // Younger lanes targeting the same GPR as an older lane in this cycle stay conservative
    // so zero 0->1->2 serial chains sit in front of `ready_mask` / `rs_insert_valid`.
    always_comb begin : zero_upper_promote
        logic [7:0] init_hi24, init_hi16, init_hi24_rrf, init_hi16_rrf, init_full32;
        logic [3:0] init_hi8;
        init_hi24     = '0;
        init_hi16     = '0;
        init_hi8      = '0;
        init_hi24_rrf = '0;
        init_hi16_rrf = '0;
        init_full32   = '0;
        lane_next_hi24     = '0;
        lane_next_hi16     = '0;
        lane_next_hi8      = '0;
        lane_next_hi24_rrf = '0;
        lane_next_hi16_rrf = '0;
        merge_from_b       = '0;
        merge_b_addr       = '0;
        redirect_b         = '0;
        for (int r = 0; r < 8; r++) begin
            logic in_rob_r;
            in_rob_r         = low_q[r].in_rob || (r < 4 && high_q[r].in_rob);
            init_hi24[r]     = in_rob_r ? spec_hi24_zero_q[r] : rrf_hi24_zero[r];
            init_hi16[r]     = in_rob_r ? spec_hi16_zero_q[r] : rrf_hi16_zero[r];
            init_hi24_rrf[r] = in_rob_r ? spec_hi24_rrf_q[r]  : 1'b1;
            init_hi16_rrf[r] = in_rob_r ? spec_hi16_rrf_q[r]  : 1'b1;
            init_full32[r]   =
                (!low_q[r].in_rob && (r >= 4 || !high_q[r].in_rob)) ||
                (low_q[r].in_rob && (low_size_q[r] == 2'd2) &&
                 (r >= 4 || (high_q[r].in_rob &&
                             high_q[r].tag[5:0] == low_q[r].position &&
                             high_q[r].size == 2'd2)));
            if (r < 4) init_hi8[r] = in_rob_r ? spec_hi8_zero_q[r] : rrf_hi8_zero[r];
        end
        for (int lane = 0; lane < LANES; lane++) begin
            uop_t u;
            extraction_t dl;
            rat_int_predec_t pdec;
            logic same_reg_zero, zext_from8, zext_from16, zext_pw;
            logic zext_promote_32, load_rrf_ok, in_place_merge_ok;
            logic dest_full_ready, older_writes_r3, older_full32_r3, older_dl32_r3;
            logic older_hi24_r3, older_hi16_r3, older_hi8_r3;
            logic p24, p16, p8, n24, n16, n8;
            logic p24_rrf, p16_rrf, n24_rrf, n16_rrf;
            logic [2:0] r3;
            u    = emitting_uop[lane];
            dl   = destination_lane[lane];
            pdec = lane_int_dec[lane];
            eff_lane[lane]            = dl;
            merge_mode[lane]          = 2'd0;
            load_rrf_merge_mode[lane] = 2'd0;
            load_rrf_merge_gpr[lane]  = 3'd0;
            r3 = destination[lane][2:0];
            older_writes_r3 = 1'b0;
            older_full32_r3 = 1'b0;
            older_dl32_r3   = 1'b0;
            older_hi24_r3   = 1'b0;
            older_hi16_r3   = 1'b0;
            older_hi8_r3    = 1'b0;
            for (int older = 0; older < lane; older++) begin
                if (lane_valid[older] && destination_valid[older] &&
                    destination[older] == destination[lane]) begin
                    older_writes_r3 = 1'b1;
                    older_full32_r3 = (destination_lane[older].size == 2'd2);
                    older_dl32_r3   = (destination_lane[older].size == 2'd2);
                    older_hi24_r3   = lane_next_hi24[older];
                    older_hi16_r3   = lane_next_hi16[older];
                    older_hi8_r3    = lane_next_hi8[older];
                end
            end
            p24     = older_writes_r3 ? (older_dl32_r3 ? older_hi24_r3 : 1'b0) : init_hi24[r3];
            p16     = older_writes_r3 ? (older_dl32_r3 ? older_hi16_r3 : 1'b0) : init_hi16[r3];
            p8      = (destination[lane] < 5'd4) ?
                      (older_writes_r3 ? (older_dl32_r3 ? older_hi8_r3 : 1'b0) : init_hi8[destination[lane][1:0]]) : 1'b0;
            p24_rrf = older_writes_r3 ? 1'b0 : init_hi24_rrf[r3];
            p16_rrf = older_writes_r3 ? 1'b0 : init_hi16_rrf[r3];
            n24     = 1'b0;
            n16     = 1'b0;
            n8      = 1'b0;
            n24_rrf = 1'b0;
            n16_rrf = 1'b0;
            same_reg_zero     = 1'b0;
            zext_from8        = 1'b0;
            zext_from16       = 1'b0;
            zext_pw           = 1'b0;
            zext_promote_32   = 1'b0;
            load_rrf_ok       = 1'b0;
            in_place_merge_ok = 1'b0;
            dest_full_ready   = 1'b0;
            if (destination_valid[lane] && destination[lane] < 5'd8) begin
                same_reg_zero = (u.kind == U_ALU) && (u.op inside {ALU_XOR, ALU_SUBT}) &&
                    !u.a.imm && !u.b.imm && (u.a.selector == u.b.selector) &&
                    (u.a.size == u.b.size) && (u.a.high8 == u.b.high8);
                zext_from8 = ((u.kind == U_MOV && u.op == 5'd0 && u.dest_size_override && u.size == 2'd0) ||
                              (u.kind == U_LD && u.op == LD_ZX8));
                zext_from16 = ((u.kind == U_MOV && u.op == 5'd0 && u.dest_size_override && u.size == 2'd1) ||
                               (u.kind == U_LD && u.op == LD_ZX16));
                zext_pw = is_zext_partial_writer(u);
                if (dl.size == 2'd2) begin
                    n24 = same_reg_zero || pdec.z24_imm || zext_from8 || (u.kind == U_SET);
                    n16 = n24 || pdec.z16_imm || zext_from16;
                    n8  = n24;
                    n24_rrf = 1'b0;
                    n16_rrf = 1'b0;
                end else if (dl.size == 2'd1) begin
                    n16 = p16;
                    n8  = same_reg_zero || pdec.z8_mid_imm || zext_from8 || (u.kind == U_SET);
                    n24 = p16 && n8;
                    n24_rrf = 1'b0;
                    n16_rrf = p16_rrf;
                    zext_promote_32 = p16 && zext_pw;
                end else if (!dl.high8) begin
                    n24 = p24;
                    n16 = p16;
                    n8  = p8;
                    n24_rrf = p24_rrf;
                    n16_rrf = p16_rrf;
                    zext_promote_32 = p24 && zext_pw;
                    if (!zext_promote_32 && p8 && zext_pw) eff_lane[lane].size = 2'd1;
                end else begin
                    n16 = p16;
                    n8  = same_reg_zero || pdec.z8_lo_imm;
                    n24 = p16 && n8;
                    n24_rrf = 1'b0;
                    n16_rrf = p16_rrf;
                end
                // 21H: evaluate RRF-load merge and ALU/MOV/LD in-place merge in parallel
                // instead of chaining `eff_lane` serially through `load_rrf_merge_mode`.
                load_rrf_ok = ENABLE_PARTIAL_MERGE && (dl.size < 2'd2) && !zext_promote_32 && !dl.high8 &&
                    (u.kind == U_LD) && (u.op inside {LD_READ, LD_RMW, LD_RAM_ONLY}) && !u.address_counted &&
                    ((dl.size == 2'd0 && p24_rrf) || (dl.size == 2'd1 && p16_rrf));
                if (load_rrf_ok) begin
                    load_rrf_merge_mode[lane] = (dl.size == 2'd0) ? 2'd1 : 2'd2;
                    load_rrf_merge_gpr[lane]  = r3;
                end
                dest_full_ready = older_writes_r3 ? older_full32_r3 : init_full32[r3];
                in_place_merge_ok = ENABLE_PARTIAL_MERGE && (dl.size < 2'd2) && !zext_promote_32 &&
                    dest_full_ready &&
                    (merge_b_cand[lane] || merge_a_cand[lane] || (merge_ld_b_cand[lane] && !load_rrf_ok));
                if (in_place_merge_ok) begin
                    merge_from_b[lane] = merge_b_cand[lane] || merge_ld_b_cand[lane];
                    merge_b_addr[lane] = merge_ld_b_cand[lane];
                    redirect_b[lane]   = merge_b_cand[lane];
                    merge_mode[lane]   = (dl.size == 2'd1) ? 2'd3 : dl.high8 ? 2'd2 : 2'd1;
                end
                if (zext_promote_32 || load_rrf_ok || in_place_merge_ok)
                    eff_lane[lane] = '{size: 2'd2, high8: 1'b0};
            end
            lane_next_hi24[lane]     = n24;
            lane_next_hi16[lane]     = n16;
            lane_next_hi8[lane]      = n8;
            lane_next_hi24_rrf[lane] = n24_rrf;
            lane_next_hi16_rrf[lane] = n16_rrf;
        end
    end

    // ---- Fig. 12 retirement override logic 1230 --------------------------------
    // This edge publishes the retiring value into RRF. Source-read occurs on
    // the following edge, after the matching bank has become committed.
    // 21H: index once per retire lane (3×6b tag compares instead of 3×32×12b)
    // and share the match bits with `precompute_stall_factors`.
    logic [RETIRE_LANES-1:0] ret_low_match, ret_high_match, ret_rel_cf, ret_rel_oszap;
    logic [RETIRE_LANES-1:0] ret_rel_low[8], ret_rel_high[4];
    always_comb begin : retirement_release
        low_released   = low_q;
        high_released  = high_q;
        cf_released    = cf_q;
        oszap_released = oszap_q;
        for (int r = 0; r < RETIRE_LANES; r++) begin
            logic [4:0] rdst5;
            rdst5 = retire_destination[r][4:0];
            ret_low_match[r]  = retire_destination_valid[r] && (retire_destination[r] < 6'(NLOG_INT)) &&
                                (low_q[rdst5].position == retire_tag[r][5:0]);
            ret_high_match[r] = retire_destination_valid[r] && (retire_destination[r] < 6'd4) &&
                                (high_q[rdst5[1:0]].tag[5:0] == retire_tag[r][5:0]);
            ret_rel_cf[r]     = retire_flags[r] && (cf_q.tag[5:0] == retire_tag[r][5:0]);
            ret_rel_oszap[r]  = retire_flags[r] && (oszap_q.tag[5:0] == retire_tag[r][5:0]);
            if (retire_valid[r]) begin
                if (ret_low_match[r])  low_released[rdst5].in_rob       = 1'b0;
                if (ret_high_match[r]) high_released[rdst5[1:0]].in_rob = 1'b0;
                if (ret_rel_cf[r])     cf_released.in_rob               = 1'b0;
                if (ret_rel_oszap[r])  oszap_released.in_rob            = 1'b0;
            end
        end
        for (int g = 0; g < 8; g++) begin
            for (int r = 0; r < RETIRE_LANES; r++)
                ret_rel_low[g][r] = ret_low_match[r] && (retire_destination[r][4:0] == 5'(g));
        end
        for (int g = 0; g < 4; g++) begin
            for (int r = 0; r < RETIRE_LANES; r++)
                ret_rel_high[g][r] = ret_high_match[r] && (retire_destination[r][1:0] == 2'(g));
        end
    end

    // 21L: factor intra-group forwarding, LUTRAM reads, and narrow/mismatch predicates ONCE
    // outside both `source_lookup` and `precompute_ready_masks` so each retirement-valid slice
    // evaluates only 1-bit `in_rob` release masks (eliminates duplicate 16b tag/stall trees).
    logic [LANES-1:0] ov_a_low, ov_a_high, ov_b_low, ov_b_high, ov_cf, ov_oszap;
    logic [LANES-1:0] a_low_narrow, a_high_narrow, a_lh_mismatch;
    logic [LANES-1:0] b_low_narrow, b_high_narrow, b_lh_mismatch;
    logic [LANES-1:0] cf_uncov, oszap_uncov, cf_os_mismatch;
    always_comb begin : precompute_stall_factors
        for (int lane = 0; lane < LANES; lane++) begin
            logic [5:0] al_t6, ah_t6, bl_t6, bh_t6, cf_t6, os_t6;
            logic [1:0] al_sz, ah_sz, bl_sz, bh_sz;
            logic       cf_cov;
            logic [4:0] os_cov;
            ov_a_low[lane]  = 1'b0;
            ov_a_high[lane] = 1'b0;
            ov_b_low[lane]  = 1'b0;
            ov_b_high[lane] = 1'b0;
            ov_cf[lane]     = 1'b0;
            ov_oszap[lane]  = 1'b0;
            al_t6 = low_read[2*lane].tag[5:0];
            al_sz = low_read[2*lane].size;
            bl_t6 = low_read[2*lane+1].tag[5:0];
            bl_sz = low_read[2*lane+1].size;
            ah_t6 = high_q[source_a[lane][1:0]].tag[5:0];
            ah_sz = high_q[source_a[lane][1:0]].size;
            bh_t6 = high_q[source_b[lane][1:0]].tag[5:0];
            bh_sz = high_q[source_b[lane][1:0]].size;
            cf_t6  = cf_q.tag[5:0];
            cf_cov = cf_q.coverage;
            os_t6  = oszap_q.tag[5:0];
            os_cov = oszap_q.coverage;
            for (int older = 0; older < lane; older++) begin
                if (lane_valid[older]) begin
                    if (destination_valid[older]) begin
                        if (destination[older] == source_a[lane]) begin
                            if (!eff_lane[older].high8 || eff_lane[older].size != 0) begin
                                ov_a_low[lane] = 1'b1;
                                al_t6 = destination_tag[older][5:0];
                                al_sz = eff_lane[older].size;
                            end
                            if (eff_lane[older].high8 || eff_lane[older].size != 0) begin
                                ov_a_high[lane] = 1'b1;
                                ah_t6 = destination_tag[older][5:0];
                                ah_sz = eff_lane[older].size;
                            end
                        end
                        if (destination[older] == source_b[lane]) begin
                            if (!eff_lane[older].high8 || eff_lane[older].size != 0) begin
                                ov_b_low[lane] = 1'b1;
                                bl_t6 = destination_tag[older][5:0];
                                bl_sz = eff_lane[older].size;
                            end
                            if (eff_lane[older].high8 || eff_lane[older].size != 0) begin
                                ov_b_high[lane] = 1'b1;
                                bh_t6 = destination_tag[older][5:0];
                                bh_sz = eff_lane[older].size;
                            end
                        end
                    end
                    if (cf_write[older]) begin
                        ov_cf[lane] = 1'b1;
                        cf_t6  = destination_tag[older][5:0];
                        cf_cov = flags_write_mask[older][0];
                    end
                    if (oszap_write[older]) begin
                        ov_oszap[lane] = 1'b1;
                        os_t6  = destination_tag[older][5:0];
                        os_cov = flags_write_mask[older][5:1];
                    end
                end
            end
            a_low_narrow[lane]   = al_sz < source_a_lane[lane].size;
            a_high_narrow[lane]  = ah_sz < source_a_lane[lane].size;
            a_lh_mismatch[lane]  = (al_t6 != ah_t6) || (al_sz != ah_sz);
            b_low_narrow[lane]   = bl_sz < source_b_lane[lane].size;
            b_high_narrow[lane]  = bh_sz < source_b_lane[lane].size;
            b_lh_mismatch[lane]  = (bl_t6 != bh_t6) || (bl_sz != bh_sz);
            cf_uncov[lane]       = !cf_cov;
            oszap_uncov[lane]    = (flags_read_mask[lane][5:1] & ~os_cov) != 5'd0;
            cf_os_mismatch[lane] = (cf_t6 != os_t6) || cf_uncov[lane] || oszap_uncov[lane];
        end
    end

    // ---- Fig. 12 read override logic 1250 ---------------------------------------
    // 21H -> 21L: select low vs. high bank once per source before older-lane 16b
    // PDst override, and reuse factored stall predicates from `precompute_stall_factors`.
    always_comb begin : source_lookup
        for (int lane = 0; lane < LANES; lane++) begin
            mapping_t a_sel, b_sel;
            logic a_sel_int, b_sel_int, a_want_high, b_want_high;
            logic al_in, ah_in, bl_in, bh_in, cf_in, os_in;
            logic need_cf, need_oszap;
            logic [4:0] b_sel5;
            uop_tag_t cf_tag, os_tag;
            a_sel_int   = (emitting_uop[lane].a.selector < 8'(NLOG_INT));
            b_sel_int   = redirect_b[lane] || (emitting_uop[lane].b.selector < 8'(NLOG_INT));
            b_sel5      = redirect_b[lane] ? destination[lane] : source_b[lane];
            a_want_high = a_sel_int && (source_a_lane[lane].size == 2'd0) &&
                          source_a_lane[lane].high8 && (source_a[lane] < 5'd4);
            b_want_high = !redirect_b[lane] && b_sel_int && (source_b_lane[lane].size == 2'd0) &&
                          source_b_lane[lane].high8 && (b_sel5 < 5'd4);
            a_sel = '0;
            b_sel = '0;
            if (a_want_high)
                a_sel = high_released[source_a[lane][1:0]];
            else if (a_sel_int && low_released[source_a[lane]].in_rob)
                a_sel = '{1'b1, low_read[2*lane].tag, low_read[2*lane].size};
            if (b_want_high)
                b_sel = high_released[b_sel5[1:0]];
            else if (b_sel_int && low_released[b_sel5].in_rob)
                b_sel = '{1'b1, low_read[2*lane+1].tag, low_read[2*lane+1].size};
            cf_tag = cf_released.tag;
            os_tag = oszap_released.tag;
            // Apply older writes to the single selected bank per source.
            for (int older = 0; older < lane; older++) begin
                if (lane_valid[older]) begin
                    if (destination_valid[older]) begin
                        if (a_sel_int && destination[older] == source_a[lane] &&
                            (a_want_high ? (eff_lane[older].high8 || eff_lane[older].size != 2'd0) :
                                           (!eff_lane[older].high8 || eff_lane[older].size != 2'd0)))
                            a_sel = '{1'b1, destination_tag[older], eff_lane[older].size};
                        if (b_sel_int && destination[older] == b_sel5 &&
                            (b_want_high ? (eff_lane[older].high8 || eff_lane[older].size != 2'd0) :
                                           (!eff_lane[older].high8 || eff_lane[older].size != 2'd0)))
                            b_sel = '{1'b1, destination_tag[older], eff_lane[older].size};
                    end
                    if (cf_write[older])    cf_tag = destination_tag[older];
                    if (oszap_write[older]) os_tag = destination_tag[older];
                end
            end
            // Integer RRF addresses are implicit in the logical bank index.
            // Preserve 6-bit selector for special RRF cells >= 32 (e.g. REG_FP_IP_STATE=48).
            source_a_psrc[lane] = '{rrf: !a_sel.in_rob,
                address: a_sel.in_rob ? a_sel.tag : uop_tag_t'(emitting_uop[lane].a.selector[5:0])};
            source_b_psrc[lane] = '{rrf: !b_sel.in_rob,
                address: b_sel.in_rob ? b_sel.tag :
                    (redirect_b[lane] ? uop_tag_t'({1'b0, destination[lane]}) :
                                        uop_tag_t'(emitting_uop[lane].b.selector[5:0]))};
            // Byte producers store their result in data[7:0], including AH. A
            // word/dword producer and RRF retain AH in data[15:8].
            source_a_high8[lane] = source_a_lane[lane].high8 && (!a_sel.in_rob || a_sel.size != 2'd0);
            source_b_high8[lane] = redirect_b[lane] ? 1'b0 :
                (source_b_lane[lane].high8 && (!b_sel.in_rob || b_sel.size != 2'd0));

            al_in = ov_a_low[lane]  || (source_a[lane] < 5'd8 && low_released[source_a[lane]].in_rob);
            ah_in = ov_a_high[lane] || (source_a[lane] < 5'd4 && high_released[source_a[lane][1:0]].in_rob);
            bl_in = ov_b_low[lane]  || (source_b[lane] < 5'd8 && low_released[source_b[lane]].in_rob);
            bh_in = ov_b_high[lane] || (source_b[lane] < 5'd4 && high_released[source_b[lane][1:0]].in_rob);
            if (a_sel_int && source_a[lane] < 5'd8) begin
                if (a_want_high)
                    source_a_stall[lane] = ah_in && a_high_narrow[lane];
                else
                    source_a_stall[lane] = (al_in && a_low_narrow[lane]) ||
                        (source_a[lane] < 5'd4 && source_a_lane[lane].size != 2'd0 &&
                         ((al_in != ah_in) || (al_in && a_lh_mismatch[lane])));
            end else begin
                source_a_stall[lane] = 1'b0;
            end
            if (!redirect_b[lane] && (emitting_uop[lane].b.selector < 8'(NLOG_INT)) && source_b[lane] < 5'd8) begin
                if (b_want_high)
                    source_b_stall[lane] = bh_in && b_high_narrow[lane];
                else
                    source_b_stall[lane] = (bl_in && b_low_narrow[lane]) ||
                        (source_b[lane] < 5'd4 && source_b_lane[lane].size != 2'd0 &&
                         ((bl_in != bh_in) || (bl_in && b_lh_mismatch[lane])));
            end else begin
                source_b_stall[lane] = 1'b0;
            end

            cf_in      = ov_cf[lane]    || cf_released.in_rob;
            os_in      = ov_oszap[lane] || oszap_released.in_rob;
            need_cf    = flags_read_mask[lane][0];
            need_oszap = |flags_read_mask[lane][5:1];
            if (need_cf && !need_oszap) begin
                flags_psrc[lane]  = '{rrf: !cf_in, address: cf_in ? cf_tag : '0};
                flags_stall[lane] = cf_in && cf_uncov[lane];
            end else if (!need_cf && need_oszap) begin
                flags_psrc[lane]  = '{rrf: !os_in, address: os_in ? os_tag : '0};
                flags_stall[lane] = os_in && oszap_uncov[lane];
            end else if (need_cf && need_oszap) begin
                flags_psrc[lane]  = '{rrf: !os_in, address: os_in ? os_tag : '0};
                flags_stall[lane] = (cf_in != os_in) || (cf_in && cf_os_mismatch[lane]);
            end else begin
                flags_psrc[lane]  = '{rrf: !os_in, address: os_in ? os_tag : '0};
                flags_stall[lane] = 1'b0;
            end
        end
    end

    // The caller consumes only this prefix when accept is asserted. A blocked
    // younger lane must not prevent its older partial writer from making progress.
    // A lane stalls when a source it reads has no usable mapping at the width
    // it wants. C7 §7.3.4.1's two banks remove the false AL/AH dependence;
    // what remains is the real partial-width case, where a wider read follows
    // a narrower write and must wait for retirement.
    for (genvar lane = 0; lane < LANES; lane++) begin : stalls
        assign partial_register_stall[lane] = (source_a_valid[lane] && source_a_stall[lane]) ||
            (source_b_valid[lane] && source_b_stall[lane]) || flags_stall[lane];
    end

    function automatic logic [LANES-1:0] eval_ready_mask_for_rv(input logic [RETIRE_LANES-1:0] rv_mask);
        logic [7:0] low8_in_rob;
        logic [3:0] high4_in_rob;
        logic       cf_in_rob_c, oszap_in_rob_c, blocked_c;
        logic [LANES-1:0] res;
        for (int g = 0; g < 8; g++)
            low8_in_rob[g] = low_q[g].in_rob && !(|(ret_rel_low[g] & rv_mask));
        for (int g = 0; g < 4; g++)
            high4_in_rob[g] = high_q[g].in_rob && !(|(ret_rel_high[g] & rv_mask));
        cf_in_rob_c    = cf_q.in_rob    && !(|(ret_rel_cf    & rv_mask));
        oszap_in_rob_c = oszap_q.in_rob && !(|(ret_rel_oszap & rv_mask));
        blocked_c = 1'b0;
        res = '0;
        for (int lane = 0; lane < LANES; lane++) begin
            logic al_in, ah_in, bl_in, bh_in, cf_in, os_in, a_st, b_st, f_st, pst;
            al_in = ov_a_low[lane]  || (source_a[lane] < 5'd8 && low8_in_rob[source_a[lane][2:0]]);
            ah_in = ov_a_high[lane] || (source_a[lane] < 5'd4 && high4_in_rob[source_a[lane][1:0]]);
            bl_in = ov_b_low[lane]  || (source_b[lane] < 5'd8 && low8_in_rob[source_b[lane][2:0]]);
            bh_in = ov_b_high[lane] || (source_b[lane] < 5'd4 && high4_in_rob[source_b[lane][1:0]]);
            cf_in = ov_cf[lane]     || cf_in_rob_c;
            os_in = ov_oszap[lane]  || oszap_in_rob_c;
            if (source_a_valid[lane] && source_a[lane] < 5'd8) begin
                if (source_a_lane[lane].size == 2'd0 && source_a_lane[lane].high8 && source_a[lane] < 5'd4)
                    a_st = ah_in && a_high_narrow[lane];
                else
                    a_st = (al_in && a_low_narrow[lane]) ||
                        (source_a[lane] < 5'd4 && source_a_lane[lane].size != 2'd0 &&
                         ((al_in != ah_in) || (al_in && a_lh_mismatch[lane])));
            end else begin
                a_st = 1'b0;
            end
            if (source_b_valid[lane] && source_b[lane] < 5'd8) begin
                if (source_b_lane[lane].size == 2'd0 && source_b_lane[lane].high8 && source_b[lane] < 5'd4)
                    b_st = bh_in && b_high_narrow[lane];
                else
                    b_st = (bl_in && b_low_narrow[lane]) ||
                        (source_b[lane] < 5'd4 && source_b_lane[lane].size != 2'd0 &&
                         ((bl_in != bh_in) || (bl_in && b_lh_mismatch[lane])));
            end else begin
                b_st = 1'b0;
            end
            if (flags_read_mask[lane][0] && (|flags_read_mask[lane][5:1]))
                f_st = (cf_in != os_in) || (cf_in && cf_os_mismatch[lane]);
            else if (flags_read_mask[lane][0])
                f_st = cf_in && cf_uncov[lane];
            else if (|flags_read_mask[lane][5:1])
                f_st = os_in && oszap_uncov[lane];
            else
                f_st = 1'b0;
            pst  = a_st || b_st || f_st;
            if (lane_valid[lane]) begin
                blocked_c |= pst;
                res[lane] = !blocked_c;
            end
        end
        return res;
    endfunction

    if (PREFIX_RETIRE) begin : prefix_ret_ready
        // 21L: in-order ROB retirement only ever produces prefix masks
        // (`000, 001, 011, 111`), cutting the precomputed slice count in half
        // (4 slices + 1 LUT6 final mux instead of 8 slices + MUXF7).
        (* keep = "true" *) logic [LANES-1:0] ready_mask_by_cnt[RETIRE_LANES + 1];
        always_comb begin : precompute_prefix_ready_masks
            for (int c = 0; c <= RETIRE_LANES; c++) begin
                logic [RETIRE_LANES-1:0] pmask;
                pmask = '0;
                for (int b = 0; b < RETIRE_LANES; b++)
                    if (b < c) pmask[b] = 1'b1;
                ready_mask_by_cnt[c] = eval_ready_mask_for_rv(pmask);
            end
            ready_mask = ready_mask_by_cnt[0];
            for (int c = 1; c <= RETIRE_LANES; c++)
                if (retire_valid[c-1]) ready_mask = ready_mask_by_cnt[c];
        end
    end else begin : full_ret_ready
        (* keep = "true" *) logic [LANES-1:0] ready_mask_by_ret[1 << RETIRE_LANES];
        // 21L: evaluate compact 1-bit `in_rob` release slices across `2^RETIRE_LANES`
        // retirement-valid masks so late `retire_valid` selects `ready_mask` in one final mux.
        always_comb begin : precompute_ready_masks
            for (int rv = 0; rv < (1 << RETIRE_LANES); rv++)
                ready_mask_by_ret[rv] = eval_ready_mask_for_rv(rv[RETIRE_LANES-1:0]);
        end
        assign ready_mask = ready_mask_by_ret[retire_valid];
    end
`ifndef SYNTHESIS
    // Simulation check: precomputed `ready_mask` matches sequential `accepted_prefix`,
    // and PREFIX_RETIRE mode only receives prefix `retire_valid` masks.
    always_ff @(posedge clk) if (reset_n && !clear) begin
        logic ref_blocked;
        logic [LANES-1:0] ref_ready_mask;
        if (PREFIX_RETIRE) begin
            assert ((retire_valid & (retire_valid + RETIRE_LANES'(1))) == '0)
                else $fatal(1, "RAT PREFIX_RETIRE received non-prefix retire_valid=%b", retire_valid);
        end
        if (USE_PREDEC) begin
            for (int l = 0; l < LANES; l++) begin
                if (lane_valid[l])
                    assert (predec_int[l] == compute_rat_int_predec(emitting_uop[l]))
                        else $fatal(1, "RAT predec_int[%0d] mismatch: got=%b exp=%b",
                            l, predec_int[l], compute_rat_int_predec(emitting_uop[l]));
            end
        end
        ref_blocked = 1'b0;
        ref_ready_mask = '0;
        for (int lane = 0; lane < LANES; lane++) begin
            if (lane_valid[lane]) begin
                ref_blocked |= partial_register_stall[lane];
                ref_ready_mask[lane] = !ref_blocked;
            end
        end
        assert (ready_mask == ref_ready_mask)
            else $fatal(1, "RAT precomputed ready_mask diverged from accepted_prefix");
    end
`endif

    // Renamed sources leave with the map that produced them.
    // 21L: PSrc/flag names sent to the accepting RS; AIMM bypasses RAT.
    for (genvar lane = 0; lane < LANES; lane++) begin : renamed
        always_comb begin
            // A PSrc only. US5673427 Fig. 6 feeds the immediate path from the
            // main queue's outputs, never through renaming circuit 130 -- "the
            // immediate data is not required by the RAT" -- so an immediate
            // operand leaves no value here; RS captures AIMM alongside these names.
            renamed_a[lane] = '{imm: emitting_uop[lane].a.imm,
                name: emitting_uop[lane].a.imm ? psrc_t'('0) : source_a_psrc[lane]};
            renamed_b[lane] = '{imm: emitting_uop[lane].b.imm && !redirect_b[lane],
                name: (emitting_uop[lane].b.imm && !redirect_b[lane]) ? psrc_t'('0) : source_b_psrc[lane]};
            renamed_flags_local[lane] = emitting_uop[lane].flags_local;
            renamed_flags_in_rob[lane] = emitting_uop[lane].flags_local ?
                (!renamed_a[lane].imm && !renamed_a[lane].name.rrf) :
                emitting_uop[lane].flags_read && !flags_psrc[lane].rrf;
            renamed_flags_tag[lane] = renamed_flags_in_rob[lane] ?
                (emitting_uop[lane].flags_local ? uop_tag_t'(renamed_a[lane].name.address) :
                 flags_psrc[lane].address) : 0;
        end
    end

    // ---- Fig. 12 priority write logic 1210 --------------------------------------
    // 21L: youngest accepted writer updates each map after retirement release.
    always_comb begin : map_updates
        low_d = low_released;
        high_d = high_released;
        cf_d = cf_released;
        oszap_d = oszap_released;
        spec_hi24_zero_d = spec_hi24_zero_q;
        spec_hi16_zero_d = spec_hi16_zero_q;
        spec_hi8_zero_d  = spec_hi8_zero_q;
        spec_hi24_rrf_d  = spec_hi24_rrf_q;
        spec_hi16_rrf_d  = spec_hi16_rrf_q;
        low_size_d       = low_size_q;
        // New writers override matching retirement releases on the same edge.
        if (|accept) begin
            for (int lane = 0; lane < LANES; lane++) begin
                if (accept[lane] && ready_mask[lane]) begin
                    if (destination_valid[lane]) begin
                        if (!eff_lane[lane].high8 || eff_lane[lane].size != 0) begin
                            low_d[destination[lane]] = '{1'b1, destination_tag[lane][5:0]};
                            if (destination[lane] < 5'd8)
                                low_size_d[destination[lane][2:0]] = eff_lane[lane].size;
                        end
                        if (destination[lane] < 4 && (eff_lane[lane].high8 || eff_lane[lane].size != 0))
                            high_d[destination[lane][1:0]] = '{1'b1, destination_tag[lane], eff_lane[lane].size};
                        if (destination[lane] < 5'd8) begin
                            spec_hi24_zero_d[destination[lane][2:0]] = lane_next_hi24[lane];
                            spec_hi16_zero_d[destination[lane][2:0]] = lane_next_hi16[lane];
                            spec_hi24_rrf_d[destination[lane][2:0]]  = lane_next_hi24_rrf[lane];
                            spec_hi16_rrf_d[destination[lane][2:0]]  = lane_next_hi16_rrf[lane];
                            if (destination[lane] < 5'd4)
                                spec_hi8_zero_d[destination[lane][1:0]] = lane_next_hi8[lane];
                        end
                    end
                    if (cf_write[lane])
                        cf_d = '{1'b1, destination_tag[lane], flags_write_mask[lane][0]};
                    if (oszap_write[lane])
                        oszap_d = '{1'b1, destination_tag[lane], flags_write_mask[lane][5:1]};
                end
            end
        end
    end

    // 21H: comparisons above involve live producers only. At most NR (32 < 64)
    // consecutive identities can be live; equal 6-bit positions therefore mean
    // equal producers. Keep full identities in storage/PSrc and verify the
    // local shortcut against them, including retirement and partial registers.
`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n && !clear) begin
            for (int lane = 0; lane < RETIRE_LANES; lane++) begin
                if (retire_valid[lane]) begin
                    for (int regno = 0; regno < NLOG_INT; regno++) begin
                        if (retire_destination_valid[lane] && retire_destination[lane] == 6'(regno) &&
                                low_q[regno].in_rob)
                            assert ((low_q[regno].position == retire_tag[lane][5:0]) ==
                                    (low_monitor[regno].tag == retire_tag[lane]))
                                else $fatal(1, "RAT low producer position aliases a different live tag");
                    end
                    for (int regno = 0; regno < 4; regno++) begin
                        if (retire_destination_valid[lane] && retire_destination[lane] == 6'(regno) &&
                                high_q[regno].in_rob)
                            assert ((high_q[regno].tag[5:0] == retire_tag[lane][5:0]) ==
                                    (high_q[regno].tag == retire_tag[lane]))
                                else $fatal(1, "RAT high producer position aliases a different live tag");
                    end
                    if (retire_flags[lane] && cf_q.in_rob)
                        assert ((cf_q.tag[5:0] == retire_tag[lane][5:0]) == (cf_q.tag == retire_tag[lane]))
                            else $fatal(1, "RAT CF producer position aliases a different live tag");
                    if (retire_flags[lane] && oszap_q.in_rob)
                        assert ((oszap_q.tag[5:0] == retire_tag[lane][5:0]) == (oszap_q.tag == retire_tag[lane]))
                            else $fatal(1, "RAT OSZAP producer position aliases a different live tag");
                end
            end
            for (int regno = 0; regno < 4; regno++) begin
                if (low_q[regno].in_rob && high_q[regno].in_rob)
                    assert ((low_q[regno].position == high_q[regno].tag[5:0]) ==
                            (low_monitor[regno].tag == high_q[regno].tag))
                        else $fatal(1, "RAT byte-bank positions alias different live tags");
            end
            if (cf_q.in_rob && oszap_q.in_rob)
                assert ((cf_q.tag[5:0] == oszap_q.tag[5:0]) == (cf_q.tag == oszap_q.tag))
                    else $fatal(1, "RAT CF/OSZAP positions alias different live tags");
        end
    end
`endif

    // 21L map write; reset/recovery wins over retirement and accepted renames.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            low_q <= '{default: '0};
            high_q <= '{default: '0};
            cf_q <= '0;
            oszap_q <= '0;
            spec_hi24_zero_q <= 8'd0;
            spec_hi16_zero_q <= 8'd0;
            spec_hi8_zero_q  <= 4'd0;
            spec_hi24_rrf_q  <= 8'hff;
            spec_hi16_rrf_q  <= 8'hff;
            low_size_q       <= '{default: 2'd0};
        end else begin
            low_q <= low_d;
            high_q <= high_d;
            cf_q <= cf_d;
            oszap_q <= oszap_d;
            spec_hi24_zero_q <= spec_hi24_zero_d;
            spec_hi16_zero_q <= spec_hi16_zero_d;
            spec_hi8_zero_q  <= spec_hi8_zero_d;
            spec_hi24_rrf_q  <= spec_hi24_rrf_d;
            spec_hi16_rrf_q  <= spec_hi16_rrf_d;
            low_size_q       <= low_size_d;
            for (int lane = 0; lane < LANES; lane++) begin
                if (accept[lane] && ready_mask[lane] && destination_valid[lane]) begin
                    assert ((destination[lane] < 8 ? destination_lane[lane].size < 3 :
                             (is_packet_cell({1'b0, destination[lane]}) ?
                              destination_lane[lane].size == 3 :
                              destination_lane[lane].size == 2)) &&
                            (!destination_lane[lane].high8 ||
                             (destination[lane] < 4 && destination_lane[lane].size == 0)))
                        else $fatal(1, "Invalid RAT destination lane");
                end
            end
        end
    end
endmodule
