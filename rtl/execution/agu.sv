// Address generation unit: US5721855 Fig. 1 AGU 146, stage 33 (Figs. 24a–24b).
// Two address generators, one per memory interface (C7 Fig. 7.14: AGU0 load
// address, AGU1 store address), and the segment unit whose segment loads
// Fig. 24b places in the AGU. Each generator latches its RS operands at 33
// and computes offset, segment rights/limit, #AC, A20 and extent together.
module agu
    import z86_pkg::*;
#(
    parameter bit ENABLE_DEVICE_MMIO = 0,
    parameter bit WB_CACHEABLE       = 0,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000
) (
    input  logic                      clk,
    input  logic                      reset_n,
    input  logic                      init_valid,
    input  logic [15:0]               init_seg[6],
    input  logic                      tag_restart,
    input  logic                      rat_clear,
    input  logic                      faulted,
    input  logic                      halted,
    input  logic                      recovery_active,
    input  uop_tag_t                  recovery_cutoff,

    // RS dispatch (32) into the AGU latches (33).
    input  logic [DISPATCH_PORTS-1:0] execution_capture,
    input  execution_payload_t        execution_input[DISPATCH_PORTS],
    output logic                      address_ready,
    output logic                      sta_ready,

    // Platform address attributes and mode flags.
    input  logic                      df,
    input  logic                      pe_mode,
    input  logic                      paging_enable,
    input  logic                      vm86_mode,
    input  logic                      committed_vm86,
    input  logic [31:0]               live_reg37,
    input  logic                      cr0_am,
    input  logic                      cr4_de,
    input  logic [31:0]               dr0,
    input  logic [31:0]               dr1,
    input  logic [31:0]               dr2,
    input  logic [31:0]               dr3,
    input  logic [31:0]               dr7,
    input  logic                      sasz_override_pending,
    input  logic                      sasz_override_stack32,
    input  logic                      checkpoint_publish,
    input  logic                      eflags_ac,
    input  logic                      cpl_write_valid,
    input  logic [1:0]                cpl_write_value,
    input  logic                      a20_enable,
    input  logic                      protect_uma,
    input  logic                      device_mmio_enable,
    input  logic [31:0]               device_mmio_base,
    input  logic [31:0]               device_mmio_mask,

    // AGU results to the MOB (40–43), consumed by it.
    output logic                      memory_valid,
    output logic                      memory_payload_valid_raw,
    output logic                      address_drained,
    input  logic                      memory_consume,
    output memory_execution_t         memory_payload,
    output logic [15:0]               memory_fault_error,
    output logic [3:0]                memory_wp_hits,
    output logic                      sta_valid,
    output logic                      sta_payload_valid_raw,
    output logic                      sta_drained,
    input  logic                      sta_consume,
    output memory_execution_t         sta_payload,
    output logic [15:0]               sta_fault_error,
    output logic [3:0]                sta_wp_hits,

    // Segment updates: request from the load AGU result, completion to WB,
    // and retirement publication.
    input  logic                      memory_execute,
    input  logic                      rob_oldest_fault_valid_d,
    input  uop_tag_t                  rob_oldest_fault_tag_d,
    output logic                      memory_fault,
    output logic                      sta_fault,
    input  logic                      segment_discard,
    input  logic                      assist_preserve,
    input  logic                      status_accept,
    input  logic                      rrf_publish,
    input  uop_tag_t                  retirement_release_macro,
    output logic                      segment_result_valid,
    output writeback_t                segment_candidate,
    output logic [15:0]               segment_fault_error,
    output logic                      segment_prepared,
    output logic                      segment_owned,
    output logic                      segment_idle_owned,
    output logic                      segment_busy,
    output uop_tag_t                  segment_prepared_tag,
    output uop_tag_t                  segment_prepared_macro,
    output logic                      segment_code_changed,
    output logic [31:0]               segment_cs_base,
    output logic [31:0]               segment_cs_limit,
    output logic                      sync_cs_base_pulse,
    output logic                      sync_sasz_pulse,
    output logic                      sync_sasz_stack32,
    output logic [15:0]               desc_lookup_sel_out,
    input  logic [15:0]               fp_fcs = 16'd0,
    input  logic [15:0]               fp_fds = 16'd0,
    input  logic [31:0]               fp_data_base = 32'd0,
    output logic                      seg_fcs_we,
    output logic                      seg_fds_we,
    output logic                      seg_fp_dbase_we,
    output logic [15:0]               seg_fp_sel_data,
    output logic [31:0]               seg_fp_dbase_data,
    output logic                      fp_dp_ld_we,
    output uop_tag_t                  fp_dp_ld_tag,
    output logic [31:0]               fp_dp_ld_offset,
    output logic [31:0]               fp_dp_ld_linear,
    output logic [15:0]               fp_dp_ld_sel,
    output logic                      fp_dp_sta_we,
    output uop_tag_t                  fp_dp_sta_tag,
    output logic [31:0]               fp_dp_sta_offset,
    output logic [31:0]               fp_dp_sta_linear,
    output logic [15:0]               fp_dp_sta_sel,
    output logic                      segment_drained,

    // Committed segment view.
    output logic [15:0]               segments[6],
    output logic [31:0]               cs_base,
    output logic [31:0]               cs_base_p16,
    output logic [3:0][31:0]          cs_base_ifu_rep,
    output logic [1:0][31:0]          cs_base_p16_ifu_rep,
    output logic [31:0]               cs_limit,
    output logic                      code32,
    output logic                      cs_d_bit,
    output logic                      stack32,
    output logic [1:0]                committed_cpl,
    output logic [1:0]                active_cpl
);
    segment_state_t p2_seg, p2_seg_eff, p3_seg, committed_cs_rec, active_cs_rec, active_ldtr_rec;
    logic committed_ss_b_bit;
    logic ldtr_usable, align_check;
    logic desc_lookup_sel_we;
    logic [15:0] desc_lookup_sel_in;
    logic [3:0] p2_lseg, p3_lseg;

    logic p2_desc_ti_auto;
    assign p2_desc_ti_auto =
        (execution_input[PORT_P2].u.kind == U_LD) &&
        (execution_input[PORT_P2].u.size == 2'd3) &&
        (decode_uop_lseg(execution_input[PORT_P2].u.seg) == LSEG_GDTR) &&
        (execution_input[PORT_P2].u.address.displacement == 32'd4);
    // 32H/33: index lseg_ram purely from registered u.seg so LUTRAM lookup runs in
    // parallel with rs_buffer/wb_data_banks, then 2:1 mux shadowed active_ldtr on TI=1.
    assign p2_lseg = decode_uop_lseg(execution_input[PORT_P2].u.seg);
    assign p2_seg_eff = (p2_desc_ti_auto && execution_input[PORT_P2].a[2]) ? active_ldtr_rec : p2_seg;
    assign p3_lseg = SHARED_AGU ? 4'd0 : decode_uop_lseg(execution_input[PORT_P3].u.seg);
    assign align_check = pe_mode && cr0_am && eflags_ac &&
        ((committed_vm86 && vm86_mode) || active_cpl == 2'd3);

    // US5517651 Fig. 6: retain the 16-bit selector of IA04.002 / DESC_READ_TI descriptor-table reads in SEG.2.
    // Pre-decode selector-load match off `execution_capture[PORT_P2]` and register by 1 cycle
    // so `address_ready -> execution_capture[PORT_P2]` never drives `segment_unit/desc_lookup_sel_q/CE`
    // (still lands >=2 cycles before any fault retirement or dependent SEG_BUILD reads it).
    (* keep = "true" *) logic desc_lookup_sel_match;
    logic        desc_lookup_sel_we_q;
    logic [15:0] desc_lookup_sel_in_q;
    assign desc_lookup_sel_match =
        !(recovery_active && execution_input[PORT_P2].tag > recovery_cutoff) &&
        execution_input[PORT_P2].u.kind == U_LD && execution_input[PORT_P2].u.size == 2'd3 &&
        (p2_lseg inside {LSEG_GDTR, LSEG_LDTR, LSEG_IDTR}) &&
        (execution_input[PORT_P2].u.address.displacement inside {32'd2, 32'd4});
    // 33: register descriptor-table selector capture pulse alongside address_generation.
    always_ff @(posedge clk) begin : desc_lookup_sel_stage
        if (!reset_n || init_valid || rat_clear || faulted || halted) begin
            desc_lookup_sel_we_q <= 1'b0;
            desc_lookup_sel_in_q <= 16'd0;
        end else begin
            desc_lookup_sel_we_q <= execution_capture[PORT_P2] && desc_lookup_sel_match;
            if (execution_capture[PORT_P2] && desc_lookup_sel_match)
                desc_lookup_sel_in_q <= execution_input[PORT_P2].a[15:0];
        end
    end
    assign desc_lookup_sel_we = desc_lookup_sel_we_q;
    assign desc_lookup_sel_in = desc_lookup_sel_in_q;

    logic              ag_valid, ag_payload_valid_raw, ag_drained, ag_consume;
    memory_execution_t ag_payload;
    logic [15:0]       ag_fault_error;
    logic [3:0]        ag_wp_hits;
    logic              ag_fp_dp_we, ag_fp_dp_is_sta;
    uop_tag_t          ag_fp_dp_tag;
    logic [31:0]       ag_fp_dp_offset, ag_fp_dp_linear;
    logic [15:0]       ag_fp_dp_sel;

    execute_address #(
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .WB_CACHEABLE      (WB_CACHEABLE),
        .CACHEABLE_LIMIT   (CACHEABLE_LIMIT),
        .FAST_CLEAR_READY  (1'b1)
    ) address_generation (
        .clk,
        .reset_n,
        .clear          (init_valid || rat_clear || faulted || halted),
        .squash_valid   (recovery_active),
        .squash_cutoff  (recovery_cutoff),
        .input_valid    (execution_capture[PORT_P2]),
        .input_ready    (address_ready),
        .input_payload  (execution_input[PORT_P2]),
        .segment_selector(p2_seg_eff.selector),
        .segment_base   (p2_seg_eff.base),
        .segment_limit  (p2_seg_eff.limit),
        .segment_access (p2_seg_eff.access),
        .ldtr_usable    (ldtr_usable),
        .align_check    (align_check),
        .df,
        .pe_mode,
        .paging_enable,
        .vm86_mode,
        .committed_vm86,
        .active_cpl,
        .live_reg37,
        .cr4_de,
        .dr0,
        .dr1,
        .dr2,
        .dr3,
        .dr7,
        .a20_enable,
        .protect_uma,
        .device_mmio_enable,
        .device_mmio_base,
        .device_mmio_mask,
        .valid          (ag_valid),
        .payload_valid_raw (ag_payload_valid_raw),
        .drained        (ag_drained),
        .consume        (ag_consume),
        .payload        (ag_payload),
        .fault_error    (ag_fault_error),
        .wp_hits        (ag_wp_hits),
        .fp_dp_we       (ag_fp_dp_we),
        .fp_dp_is_sta   (ag_fp_dp_is_sta),
        .fp_dp_tag      (ag_fp_dp_tag),
        .fp_dp_offset   (ag_fp_dp_offset),
        .fp_dp_linear   (ag_fp_dp_linear),
        .fp_dp_sel      (ag_fp_dp_sel)
    );

    if (!SHARED_AGU) begin : dual_agu
        assign memory_valid             = ag_valid;
        assign memory_payload_valid_raw = ag_payload_valid_raw;
        assign address_drained          = ag_drained;
        assign ag_consume               = memory_consume;
        assign memory_payload           = ag_payload;
        assign memory_fault_error       = ag_fault_error;
        assign memory_wp_hits           = ag_wp_hits;
        assign fp_dp_ld_we              = ag_fp_dp_we;
        assign fp_dp_ld_tag             = ag_fp_dp_tag;
        assign fp_dp_ld_offset          = ag_fp_dp_offset;
        assign fp_dp_ld_linear          = ag_fp_dp_linear;
        assign fp_dp_ld_sel             = ag_fp_dp_sel;

        execute_address #(
            .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
            .WB_CACHEABLE      (WB_CACHEABLE),
            .CACHEABLE_LIMIT   (CACHEABLE_LIMIT),
            .FAST_CLEAR_READY  (1'b1),
            .STA_ONLY          (1'b1)
        ) sta_generation (
            .clk,
            .reset_n,
            .clear          (init_valid || rat_clear || faulted || halted),
            .squash_valid   (recovery_active),
            .squash_cutoff  (recovery_cutoff),
            .input_valid    (execution_capture[PORT_P3]),
            .input_ready    (sta_ready),
            .input_payload  (execution_input[PORT_P3]),
            .segment_selector(p3_seg.selector),
            .segment_base   (p3_seg.base),
            .segment_limit  (p3_seg.limit),
            .segment_access (p3_seg.access),
            .ldtr_usable    (ldtr_usable),
            .align_check    (align_check),
            .df,
            .pe_mode,
            .paging_enable,
            .vm86_mode,
            .committed_vm86,
            .active_cpl,
            .live_reg37,
            .cr4_de,
            .dr0,
            .dr1,
            .dr2,
            .dr3,
            .dr7,
            .a20_enable,
            .protect_uma,
            .device_mmio_enable,
            .device_mmio_base,
            .device_mmio_mask,
            .valid          (sta_valid),
            .payload_valid_raw (sta_payload_valid_raw),
            .drained        (sta_drained),
            .consume        (sta_consume),
            .payload        (sta_payload),
            .fault_error    (sta_fault_error),
            .wp_hits        (sta_wp_hits),
            .fp_dp_we       (fp_dp_sta_we),
            .fp_dp_is_sta   (),
            .fp_dp_tag      (fp_dp_sta_tag),
            .fp_dp_offset   (fp_dp_sta_offset),
            .fp_dp_linear   (fp_dp_sta_linear),
            .fp_dp_sel      (fp_dp_sta_sel)
        );
    end else begin : shared_single_agu
        logic is_sta_out;
        assign is_sta_out               = (ag_payload.kind == U_STA);
        assign memory_valid             = ag_valid && !is_sta_out;
        assign memory_payload_valid_raw = ag_payload_valid_raw && !is_sta_out;
        assign address_drained          = ag_drained;
        assign memory_payload           = ag_payload;
        assign memory_fault_error       = ag_fault_error;
        assign memory_wp_hits           = ag_wp_hits;

        assign sta_ready                = 1'b0;
        assign sta_valid                = ag_valid && is_sta_out;
        assign sta_payload_valid_raw    = ag_payload_valid_raw && is_sta_out;
        assign sta_drained              = 1'b1;
        assign sta_payload              = ag_payload;
        assign sta_fault_error          = ag_fault_error;
        assign sta_wp_hits              = ag_wp_hits;
        assign ag_consume               = is_sta_out ? sta_consume : memory_consume;

        assign fp_dp_ld_we              = ag_fp_dp_we && !ag_fp_dp_is_sta;
        assign fp_dp_ld_tag             = ag_fp_dp_tag;
        assign fp_dp_ld_offset          = ag_fp_dp_offset;
        assign fp_dp_ld_linear          = ag_fp_dp_linear;
        assign fp_dp_ld_sel             = ag_fp_dp_sel;
        assign fp_dp_sta_we             = ag_fp_dp_we && ag_fp_dp_is_sta;
        assign fp_dp_sta_tag            = ag_fp_dp_tag;
        assign fp_dp_sta_offset         = ag_fp_dp_offset;
        assign fp_dp_sta_linear         = ag_fp_dp_linear;
        assign fp_dp_sta_sel            = ag_fp_dp_sel;
    end

    // 32->33 simulation checks: each AGU port carries only its µop class.
    always_ff @(posedge clk) begin
        if (reset_n && !init_valid && execution_capture[PORT_P2])
            assert (execution_input[PORT_P2].u.kind != U_STD &&
                    (SHARED_AGU || execution_input[PORT_P2].u.kind != U_STA))
            else $fatal(1, "STA/STD entered the load AGU");
        if (reset_n && !init_valid && execution_capture[PORT_P3])
            assert (!SHARED_AGU && execution_input[PORT_P3].u.kind == U_STA)
            else $fatal(1, "Non-STA entered the store AGU");
    end

    // Segment file publication view.
    assign cs_limit = committed_cs_rec.limit;
    assign cs_d_bit = committed_cs_rec.access[14];
    assign code32   = pe_mode && !committed_vm86 && cs_d_bit;
    assign stack32  = pe_mode && !committed_vm86 && committed_ss_b_bit;
    assign segment_cs_base  = active_cs_rec.base;
    assign segment_cs_limit = active_cs_rec.limit;

    // 33->41: pre-register older-ROB-fault flags alongside AGU payload latches so Stage-41
    // `memory_fault` / `sta_fault` never traverse `payload_reg[tag] -> ROB -> MOB -> AGU` (27 lvls).
    logic rob_memory_fault_q, rob_sta_fault_q;
    always_ff @(posedge clk) begin : stage33_rob_fault_regs
        if (!reset_n || init_valid || rat_clear || tag_restart) begin
            rob_memory_fault_q <= 1'b0;
            rob_sta_fault_q    <= 1'b0;
        end else begin
            logic p2_in_fault, p2_held_fault, p3_in_fault, p3_held_fault;
            p2_in_fault   = rob_oldest_fault_valid_d && (rob_oldest_fault_tag_d < execution_input[PORT_P2].tag);
            p2_held_fault = rob_oldest_fault_valid_d && (rob_oldest_fault_tag_d < memory_payload.tag);
            p3_in_fault   = rob_oldest_fault_valid_d && (rob_oldest_fault_tag_d < execution_input[PORT_P3].tag);
            p3_held_fault = rob_oldest_fault_valid_d && (rob_oldest_fault_tag_d < sta_payload.tag);
            rob_memory_fault_q <= address_ready ? p2_in_fault : p2_held_fault;
            rob_sta_fault_q    <= SHARED_AGU ? (address_ready ? p2_in_fault : p2_held_fault) :
                                               (sta_ready     ? p3_in_fault : p3_held_fault);
        end
    end
    assign memory_fault = rob_memory_fault_q || memory_payload.fault != 0;
    assign sta_fault    = rob_sta_fault_q    || sta_payload.fault    != 0;

    segment_unit #(
        .UIP_SEG_QUERY_FAIL     ({48'd0, z86_microcode_image_pkg::UIP_SEG_QUERY_FAIL}),
        .UIP_SEG_OUTER_CLEAR    ({48'd0, z86_microcode_image_pkg::UIP_SEG_OUTER_CLEAR}),
        .UIP_SEG_IDT_TASK_GATE  ({48'd0, z86_microcode_image_pkg::UIP_SEG_IDT_TASK_GATE}),
        .UIP_SEG_JMP_TASK_GATE  ({48'd0, z86_microcode_image_pkg::UIP_SEG_JMP_TASK_GATE}),
        .UIP_SEG_CALL_TASK_GATE ({48'd0, z86_microcode_image_pkg::UIP_SEG_CALL_TASK_GATE}),
        .UIP_SEG_JMP_TSS        ({48'd0, z86_microcode_image_pkg::UIP_SEG_JMP_TSS}),
        .UIP_SEG_CALL_TSS       ({48'd0, z86_microcode_image_pkg::UIP_SEG_CALL_TSS}),
        .UIP_SEG_CALL_GATE      ({48'd0, z86_microcode_image_pkg::UIP_SEG_CALL_GATE}),
        .UIP_SEG_JMP_GATE       ({48'd0, z86_microcode_image_pkg::UIP_SEG_JMP_GATE}),
        .UIP_SEG_SAME_PRIV_GATE ({48'd0, z86_microcode_image_pkg::UIP_SEG_SAME_PRIV_GATE}),
        .UIP_SEG_OUTER_RET      ({48'd0, z86_microcode_image_pkg::UIP_SEG_OUTER_RET})
    ) segment_unit (
        .clk, .reset_n, .init_valid, .init_seg, .tag_restart,
        .clear              (faulted || segment_discard),
        .assist_preserve,
        .squash_valid       (recovery_active),
        .squash_cutoff      (recovery_cutoff),
        .pe_mode,
        .vm86_mode,
        .committed_vm86,
        .live_reg37,
        .sasz_override_pending,
        .sasz_override_stack32,
        .checkpoint_publish,
        .desc_lookup_sel_we,
        .desc_lookup_sel_in,
        .desc_lookup_sel_out,
        .cpl_write_valid,
        .cpl_write_value,
        .request_valid      (memory_execute && is_agu_segment_op(memory_payload.kind, memory_payload.op)),
        .request_fault      (memory_valid && memory_fault),
        .request            (memory_payload),
        .result_valid       (segment_result_valid),
        .result             (segment_candidate),
        .result_fault_error (segment_fault_error),
        .result_grant       (status_accept && segment_result_valid),
        .commit_valid       (rrf_publish),
        .commit_macro       (retirement_release_macro),
        .p2_index           (p2_lseg),
        .p3_index           (p3_lseg),
        .p2_seg             (p2_seg),
        .p3_seg             (p3_seg),
        .committed_selectors (segments),
        .committed_cs       (committed_cs_rec),
        .committed_ss_b     (committed_ss_b_bit),
        .active_cs          (active_cs_rec),
        .active_ldtr        (active_ldtr_rec),
        .active_ldtr_usable (ldtr_usable),
        .prepared           (segment_prepared),
        .owned              (segment_owned),
        .idle_owned         (segment_idle_owned),
        .prepared_tag       (segment_prepared_tag),
        .prepared_macro     (segment_prepared_macro),
        .committed          (),
        .active_lseg        (),
        .committed_cpl,
        .active_cpl,
        .cs_base_fast       (cs_base),
        .cs_base_p16_fast   (cs_base_p16),
        .cs_base_ifu_rep,
        .cs_base_p16_ifu_rep,
        .changed            (),
        .code_changed       (segment_code_changed),
        .publish_cs_base    (),
        .sync_cs_base_pulse,
        .sync_sasz_pulse,
        .sync_sasz_stack32,
        .fp_fcs,
        .fp_fds,
        .fp_data_base,
        .seg_fcs_we,
        .seg_fds_we,
        .seg_fp_dbase_we,
        .seg_fp_sel_data,
        .seg_fp_dbase_data,
        .busy               (segment_busy),
        .drained            (segment_drained)
    );
endmodule
