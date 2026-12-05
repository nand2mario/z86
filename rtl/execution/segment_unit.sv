// AGU segment side: US5517651 Figs. 5/6/7/8 and cols. 14-15; chapter 7 §7.5.1.1.
// Executes WRSEGFLD (033h), RDSEGFLD (03Ah), MOVSEG (038h), SEGBUILD (03Ch),
// SYNC_CS_BASE (034h) and SYNC_SASZ (1CAh) against the 16-entry LSeg file.
// Tagged AGU completion goes to the ROB; retirement alone publishes architectural
// LSeg[6..15], while pure reads release immediately without holding ownership.
module segment_unit
    import z86_pkg::*;
#(
    parameter logic [63:0] UIP_SEG_QUERY_FAIL     = 64'h0000_0000_0000_16dd,
    parameter logic [63:0] UIP_SEG_OUTER_CLEAR    = 64'h0000_0000_0000_16e1,
    parameter logic [63:0] UIP_SEG_IDT_TASK_GATE  = 64'h0000_0000_0000_16f5,
    parameter logic [63:0] UIP_SEG_JMP_TASK_GATE  = 64'h0000_0000_0000_16fa,
    parameter logic [63:0] UIP_SEG_CALL_TASK_GATE = 64'h0000_0000_0000_1705,
    parameter logic [63:0] UIP_SEG_JMP_TSS        = 64'h0000_0000_0000_170e,
    parameter logic [63:0] UIP_SEG_CALL_TSS       = 64'h0000_0000_0000_171c,
    parameter logic [63:0] UIP_SEG_CALL_GATE      = 64'h0000_0000_0000_1800,
    parameter logic [63:0] UIP_SEG_JMP_GATE       = 64'h0000_0000_0000_1996,
    parameter logic [63:0] UIP_SEG_SAME_PRIV_GATE = 64'h0000_0000_0000_1a51,
    parameter logic [63:0] UIP_SEG_OUTER_RET      = 64'h0000_0000_0000_1a6c
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              init_valid,
    input  logic [15:0]       init_seg[6],
    input  logic              tag_restart,
    input  logic              clear,
    input  logic              assist_preserve,
    input  logic              squash_valid,
    input  uop_tag_t          squash_cutoff,
    input  logic              pe_mode,
    input  logic              vm86_mode,
    input  logic              committed_vm86,
    input  logic [31:0]       live_reg37,
    input  logic              sasz_override_pending,
    input  logic              sasz_override_stack32,
    input  logic              checkpoint_publish,
    input  logic              desc_lookup_sel_we,
    input  logic [15:0]       desc_lookup_sel_in,
    output logic [15:0]       desc_lookup_sel_out,
    input  logic              cpl_write_valid,
    input  logic [1:0]        cpl_write_value,
    input  logic              request_valid,
    input  logic              request_fault,
    input  memory_execution_t request,
    output logic              result_valid,
    output writeback_t        result,
    output logic [15:0]       result_fault_error,
    input  logic              result_grant,
    input  logic              commit_valid,
    input  uop_tag_t          commit_macro,
    input  logic [3:0]        p2_index = 4'd0,
    input  logic [3:0]        p3_index = 4'd0,
    output segment_state_t    p2_seg,
    output segment_state_t    p3_seg,
    output logic [15:0]       committed_selectors[6],
    output segment_state_t    committed_cs,
    output logic              committed_ss_b,
    output segment_state_t    active_cs,
    output segment_state_t    active_ldtr,
    output logic              active_ldtr_usable,
    output logic              prepared,
    output logic              owned,
    output logic              idle_owned,
    output uop_tag_t          prepared_tag,
    output uop_tag_t          prepared_macro,
    output segment_state_t    committed[6],
    output segment_state_t    active_lseg[16],
    output logic [1:0]        committed_cpl,
    output logic [1:0]        active_cpl,
    output logic [31:0]       cs_base_fast,
    output logic [31:0]       cs_base_p16_fast,
    output logic [3:0][31:0]  cs_base_ifu_rep,
    output logic [1:0][31:0]  cs_base_p16_ifu_rep,
    output logic              changed,
    output logic              code_changed,
    output logic [31:0]       publish_cs_base,
    output logic              sync_cs_base_pulse,
    output logic              sync_sasz_pulse,
    output logic              sync_sasz_stack32,
    input  logic [15:0]       fp_fcs = 16'd0,
    input  logic [15:0]       fp_fds = 16'd0,
    input  logic [31:0]       fp_data_base = 32'd0,
    output logic              seg_fcs_we,
    output logic              seg_fds_we,
    output logic              seg_fp_dbase_we,
    output logic [15:0]       seg_fp_sel_data,
    output logic [31:0]       seg_fp_dbase_data,
    output logic              busy,
    output logic              drained
);
    typedef enum logic [1:0] {IDLE, EXECUTE_RAW, RESULT} phase_t;
    // 619 WRSEGFLD / RDSEGFLD immediate field selectors.
    localparam logic [8:0] SEG_FLD_SELECTOR   = 9'd0,
                           SEG_FLD_ACCESS_LO  = 9'd1,
                           SEG_FLD_LIMIT      = 9'd2,
                           SEG_FLD_BASE       = 9'd3,
                           SEG_FLD_INIT_SEL   = 9'd4,
                           SEG_FLD_ACCESS_DPL = 9'd6,
                           SEG_FLD_FP_FCS     = 9'd9,
                           SEG_FLD_FP_FDS     = 9'd10,
                           SEG_FLD_FP_DBASE   = 9'd11;
    // 619 SEGBUILD (03Ch) build_mode[4:0] = cmd_imm[8:4] encodings.
    localparam logic [4:0] SEGBUILD_RAW          = 5'h00,
                           SEGBUILD_DATA         = 5'h01,
                           SEGBUILD_STACK        = 5'h02,
                           SEGBUILD_JMP_FAR      = 5'h03,
                           SEGBUILD_CALL_FAR     = 5'h04,
                           SEGBUILD_RETF         = 5'h05,
                           SEGBUILD_JMP_GATE_CS  = 5'h07,
                           SEGBUILD_CALL_GATE_CS = 5'h08,
                           SEGBUILD_TSS_BACKLINK = 5'h0a,
                           SEGBUILD_TSS_AVAIL    = 5'h0b,
                           SEGBUILD_IDT_GATE     = 5'h0c,
                           SEGBUILD_LDTR         = 5'h0e,
                           SEGBUILD_QUERY_LSL    = 5'h0f,
                           SEGBUILD_QUERY_LAR    = 5'h10,
                           SEGBUILD_QUERY_VERR   = 5'h11,
                           SEGBUILD_QUERY_VERW   = 5'h12,
                           SEGBUILD_OUTER_DATA   = 5'h13;
    // IA-32 system descriptor type codes (desc_high[11:8] when S=0).
    localparam logic [3:0] DESC_SYS_TSS16_AVAIL = 4'h1,
                           DESC_SYS_LDT         = 4'h2,
                           DESC_SYS_TSS16_BUSY  = 4'h3,
                           DESC_SYS_CALL16      = 4'h4,
                           DESC_SYS_TASK_GATE   = 4'h5,
                           DESC_SYS_INT16       = 4'h6,
                           DESC_SYS_TRAP16      = 4'h7,
                           DESC_SYS_TSS32_AVAIL = 4'h9,
                           DESC_SYS_TSS32_BUSY  = 4'hb,
                           DESC_SYS_CALL32      = 4'hc,
                           DESC_SYS_INT32       = 4'he,
                           DESC_SYS_TRAP32      = 4'hf;
    phase_t phase;
    logic owner_valid, owner_restarted_q, complete, fault_pending_q;
    logic sync_cs_base_pulse_q, sync_sasz_pulse_q, sync_sasz_stack32_q;
    uop_tag_t owner_tag, owner_macro, active_tag_q, active_macro_q;
    logic [4:0]  command_op_q;
    logic [12:0] command_addr_q;
    logic launch, killed, uop_killed, owns_commit, file_start, file_publish, file_command_valid;
    logic file_changed, file_code_changed;
    logic [31:0] file_cs_base;
    segment_command_t file_command;
    logic [3:0] file_source, file_destination;
    segment_state_t initial_state[6], committed_lseg[16], built_desc, file_source_seg;
    logic file_active_ss_b;
    logic [1:0] built_cpl, eff_cpl;
    logic [63:0] result_data_q;
    local_flags_t result_lflags_q;
    count_packet_t result_count_q, exec_count;
    logic [7:0]  result_fault_q, exec_fault;
    logic [15:0] result_fault_error_q, exec_fault_error;
    logic [15:0] desc_lookup_sel_q, launch_src_sel_q;
    logic        query_valid_q, query_next_we, query_next_valid;
    logic [31:0] query_result_q, query_next_result;
    logic vm86_build;

    for (genvar i = 0; i < 6; i++) begin : initialization
        assign initial_state[i].selector = init_valid ? init_seg[i] : (i == 1 ? 16'hf000 : 16'd0);
        assign initial_state[i].base = init_valid ? {12'd0, init_seg[i], 4'd0} :
            (i == 1 ? 32'hffff0000 : 32'd0);
        assign initial_state[i].limit = 32'hffff;
        assign initial_state[i].access = i == 1 ? 16'h009b : 16'h0093;
    end

    assign eff_cpl = !pe_mode ? 2'd0 : vm86_mode ? 2'd3 : active_cpl;

    // 33/93: separate macro-level discard (`killed`) from in-flight micro-uop squash
    // (`uop_killed`). When a streaming macro crosses a ROB identity restart (`tag_restart`),
    // `owner_restarted_q` records that `owner_macro` belongs to the prior tag epoch and is
    // strictly older than any post-restart `squash_cutoff`, preventing false discard on
    // subsequent in-macro microbranch recoveries.
    assign killed = clear ||
        (owner_valid && squash_valid && !owner_restarted_q && owner_macro > squash_cutoff) ||
        (owner_valid && phase != IDLE && request_fault && is_agu_segment_op(request.kind, request.op) &&
         request.macrotag == owner_macro && request.tag == active_tag_q);
    assign uop_killed = killed || (phase != IDLE && squash_valid && active_tag_q > squash_cutoff);
    assign launch = request_valid && !request_fault && phase == IDLE &&
        (!owner_valid || request.macrotag == owner_macro) &&
        !checkpoint_publish &&
        !uop_killed && (!squash_valid || request.tag <= squash_cutoff);
    assign owns_commit = (owner_valid && owner_macro == commit_macro) ||
        (cpl_write_valid && !owner_valid);
    assign file_start = launch && !owner_valid && is_segment_update(request.kind, request.op) &&
        exec_fault != FAULT_DESC_ASSIST;
    assign file_publish = commit_valid && owns_commit && !killed;
    assign changed = owns_commit && file_changed;
    assign code_changed = owns_commit && file_code_changed;
    assign publish_cs_base = owns_commit ? file_cs_base : committed_cs.base;
    assign prepared = owner_valid && complete && phase == IDLE && !killed;
    assign owned = owner_valid && !killed;
    assign idle_owned = owner_valid && phase == IDLE && !killed;
    assign prepared_tag = owner_tag;
    assign prepared_macro = owner_macro;
    assign busy = (phase != IDLE) || fault_pending_q;
    assign drained = !owner_valid && phase == IDLE;
    assign result_valid = request_valid && !uop_killed && phase == RESULT &&
        request.tag == active_tag_q && request.macrotag == active_macro_q;
    assign result_fault_error = result_fault_error_q;
    assign desc_lookup_sel_out = desc_lookup_sel_q;
    assign sync_cs_base_pulse = sync_cs_base_pulse_q && !uop_killed;
    assign sync_sasz_pulse = sync_sasz_pulse_q && !uop_killed;
    assign sync_sasz_stack32 = sync_sasz_stack32_q;
    wire   sync_sasz_stack32_n = sasz_override_pending ? sasz_override_stack32 : file_active_ss_b;
    logic [3:0] cmd_lseg;
    logic [8:0] cmd_imm;
    logic       real_build_nonraw, real_build_raw, exec_active;
    assign cmd_lseg          = (phase == EXECUTE_RAW) ? command_addr_q[12:9] : request.address[12:9];
    assign cmd_imm           = (phase == EXECUTE_RAW) ? command_addr_q[8:0]  : request.address[8:0];
    // 33/41: decode `real_build_nonraw` strictly from registered `phase`/`request` so
    // `file_source` (lseg_ram read address) never depends on late `rat_clear -> launch`.
    assign real_build_nonraw = (phase == IDLE) && request.op == SEG_BUILD &&
        (!pe_mode || vm86_mode) &&
        (cmd_imm[8:4] inside {SEGBUILD_DATA, SEGBUILD_STACK,
                              SEGBUILD_JMP_FAR, SEGBUILD_CALL_FAR, SEGBUILD_RETF,
                              SEGBUILD_JMP_GATE_CS, SEGBUILD_CALL_GATE_CS});
    assign real_build_raw    = launch && request.op == SEG_BUILD &&
        (!pe_mode || vm86_mode) && (cmd_imm[8:4] == SEGBUILD_RAW) && (cmd_lseg != cmd_imm[3:0]);
    assign exec_active       = (launch && !real_build_raw) || (phase == EXECUTE_RAW && !uop_killed);
    // 33/41: execute directly on registered `request` (`memory_payload`) at `launch`
    // (taking EXECUTE_RAW only when real-mode SEGBUILD_RAW reads distinct src & dst via SINGLE_RW_PORT).
    assign file_source     = (real_build_nonraw || phase == EXECUTE_RAW) ? cmd_imm[3:0] : cmd_lseg;
    assign seg_fcs_we = launch &&
        request.op == SEG_WRITE_SELECTOR && cmd_lseg == LSEG_1 && cmd_imm == SEG_FLD_FP_FCS;
    assign seg_fds_we = launch &&
        request.op == SEG_WRITE_SELECTOR && cmd_lseg == LSEG_1 && cmd_imm == SEG_FLD_FP_FDS;
    assign seg_fp_dbase_we = launch &&
        request.op == SEG_WRITE_SELECTOR && cmd_lseg == LSEG_1 && cmd_imm == SEG_FLD_FP_DBASE;
    assign seg_fp_sel_data = request.data[15:0];
    assign seg_fp_dbase_data = request.data[31:0];

    logic [4:0] build_mode;
    logic [31:0] desc_high, desc_low, seg_field_value;
    segment_state_t read_rec;
    logic [63:0] exec_data;
    local_flags_t exec_lflags;

    // 33/83: decode segment command, descriptor build/query and readback payload.
    always_comb begin
        logic [15:0] src_sel;
        logic [31:0] d_base, d_limit;
        logic [15:0] d_access;
        logic [4:0]  s_type;
        logic [1:0]  rpl_v, dpl_v, target_cpl_v;
        logic        type_ok, priv_ok, q_ok, code_seg, conforming, readable;
        logic        ext_bit, task_committed, ts_fault_ctx;
        logic [7:0]  inv_vec;
        logic [15:0] sel_err, gate_err;

        src_sel        = 16'd0;
        d_base         = 32'd0;
        d_limit        = 32'd0;
        d_access       = 16'd0;
        s_type         = 5'd0;
        rpl_v          = 2'd0;
        dpl_v          = 2'd0;
        target_cpl_v   = 2'd0;
        type_ok        = 1'b0;
        priv_ok        = 1'b0;
        q_ok           = 1'b0;
        code_seg       = 1'b0;
        conforming     = 1'b0;
        readable       = 1'b0;
        ext_bit        = pe_mode && live_reg37[28];
        task_committed = pe_mode && (live_reg37[15:2] == 14'h0003) && !live_reg37[20];
        ts_fault_ctx   = task_committed || (pe_mode && (live_reg37[16] || live_reg37[22]));
        inv_vec        = ts_fault_ctx ? FAULT_TS : FAULT_GP;
        sel_err        = 16'd0;
        gate_err       = 16'd0;

        build_mode = cmd_imm[8:4];
        desc_high = request.data[31:0];
        desc_low  = request.data[63:32];
        seg_field_value = request.data[31:0];
        read_rec  = file_source_seg;

        file_command_valid = 1'b0;
        file_command = SEG_LEGACY_REAL;
        file_destination = cmd_imm[3:0];
        vm86_build = 1'b0;
        built_desc = '0;
        built_cpl  = eff_cpl;

        exec_data = {32'd0, request.data[31:0]};
        exec_lflags = '0;
        exec_count = '0;
        exec_fault = FAULT_NONE;
        exec_fault_error = 16'd0;
        query_next_we = 1'b0;
        query_next_valid = 1'b0;
        query_next_result = 32'd0;

        if (exec_active) begin
            case ((phase == EXECUTE_RAW) ? command_op_q : request.op)
                SEG_WRITE_SELECTOR: begin
                    file_destination = cmd_lseg;
                    file_command_valid = 1'b1;
                    case (cmd_imm)
                        SEG_FLD_SELECTOR: file_command = SEG_SELECTOR;
                        SEG_FLD_ACCESS_LO: begin
                            file_command = SEG_WRITE_ACCESS;
                            seg_field_value = {16'd0, request.data[23:8]};
                        end
                        SEG_FLD_INIT_SEL: file_command = SEG_INIT_SELECTOR;
                        SEG_FLD_ACCESS_DPL: file_command = SEG_WRITE_ACCESS;
                        SEG_FLD_LIMIT: file_command = SEG_WRITE_LIMIT;
                        SEG_FLD_BASE: file_command = SEG_WRITE_BASE;
                        SEG_FLD_FP_FCS, SEG_FLD_FP_FDS, SEG_FLD_FP_DBASE: begin
                            if (cmd_lseg == LSEG_1) file_command = SEG_WRITE_LINSEG;
                            else begin file_command_valid = 1'b0; exec_fault = FAULT_UNSUPPORTED; end
                        end
                        default: begin file_command_valid = 1'b0; exec_fault = FAULT_UNSUPPORTED; end
                    endcase
                end
                SEG_MOVE: begin
                    file_command_valid = 1'b1;
                    file_command = SEG_COPY;
                    file_destination = cmd_imm[3:0];
                    exec_data = {56'd0, file_source, file_destination};
                end
                SEG_BUILD: begin
                    src_sel  = (cmd_lseg == LSEG_2) ? desc_lookup_sel_q : file_source_seg.selector;
                    d_base   = {desc_high[31:24], desc_high[7:0], desc_low[31:16]};
                    d_limit  = desc_high[23] ? {desc_high[19:16], desc_low[15:0], 12'hfff}
                                             : {12'd0, desc_high[19:16], desc_low[15:0]};
                    // Preserve raw descriptor bits [23:8] in access[15:0].
                    d_access = desc_high[23:8];
                    built_desc = '{selector: src_sel, base: d_base, limit: d_limit, access: d_access};
                    s_type   = desc_high[12:8];
                    rpl_v    = src_sel[1:0];
                    dpl_v    = desc_high[14:13];
                    sel_err  = (src_sel & 16'hfffc) | {15'd0, ext_bit};
                    gate_err = (src_sel & 16'hfff8) | 16'h0002 | {15'd0, ext_bit};

                    if (build_mode inside {SEGBUILD_QUERY_LSL, SEGBUILD_QUERY_LAR, SEGBUILD_QUERY_VERR, SEGBUILD_QUERY_VERW}) begin
                        // Descriptor queries: LSL (0Fh), LAR (10h), VERR (11h), VERW (12h).
                        // E106: result is 0/OF=0 on accept or 16DDh/OF=1 on reject; Present bit is ignored.
                        if (build_mode == SEGBUILD_QUERY_VERR) begin
                            type_ok = s_type[4] && (!s_type[3] || s_type[1]);
                        end else if (build_mode == SEGBUILD_QUERY_VERW) begin
                            type_ok = s_type[4] && !s_type[3] && s_type[1];
                        end else if (build_mode == SEGBUILD_QUERY_LSL) begin
                            type_ok = s_type[4] || (!s_type[4] && (s_type[3:0] inside {
                                DESC_SYS_TSS16_AVAIL, DESC_SYS_LDT, DESC_SYS_TSS16_BUSY,
                                DESC_SYS_TSS32_AVAIL, DESC_SYS_TSS32_BUSY
                            }));
                        end else begin
                            type_ok = s_type[4] || (!s_type[4] && (s_type[3:0] inside {
                                DESC_SYS_TSS16_AVAIL, DESC_SYS_LDT, DESC_SYS_TSS16_BUSY,
                                DESC_SYS_CALL16, DESC_SYS_TASK_GATE,
                                DESC_SYS_TSS32_AVAIL, DESC_SYS_TSS32_BUSY, DESC_SYS_CALL32
                            }));
                        end
                        priv_ok = (s_type[4] && s_type[3] && s_type[2]) ||
                                  (dpl_v >= eff_cpl && dpl_v >= rpl_v);
                        q_ok = (src_sel[15:2] != 14'd0) && type_ok && priv_ok;
                        exec_data = q_ok ? 64'd0 : UIP_SEG_QUERY_FAIL;
                        exec_lflags = '{value: q_ok ? 6'h00 : 6'h20, valid: 6'h20};
                        query_next_we = 1'b1;
                        query_next_valid = q_ok && (build_mode inside {SEGBUILD_QUERY_LSL, SEGBUILD_QUERY_LAR});
                        query_next_result = (build_mode == SEGBUILD_QUERY_LSL) ? d_limit : (desc_high & 32'h00ff_ff00);
                        if (q_ok && (build_mode inside {SEGBUILD_QUERY_LSL, SEGBUILD_QUERY_LAR})) begin
                            file_command_valid = 1'b1;
                            file_command = SEG_BUILD_DESC;
                        end
                    end else if ((!pe_mode || vm86_mode) &&
                                 (build_mode inside {SEGBUILD_RAW, SEGBUILD_DATA, SEGBUILD_STACK,
                                                     SEGBUILD_JMP_FAR, SEGBUILD_CALL_FAR, SEGBUILD_RETF,
                                                     SEGBUILD_JMP_GATE_CS, SEGBUILD_CALL_GATE_CS})) begin
                        file_command_valid = 1'b1;
                        file_command = SEG_LEGACY_REAL;
                        seg_field_value = (build_mode == SEGBUILD_RAW) ?
                            {16'd0, (phase == EXECUTE_RAW) ? launch_src_sel_q : file_source_seg.selector} : desc_low;
                        vm86_build = vm86_mode;
                        if (build_mode != SEGBUILD_RAW) exec_data = 64'd0;
                        exec_count = '{valid: 1'b1, size: 2'd0, count: {1'b0, file_destination}};
                        exec_lflags = '{value: 6'h00, valid: 6'h3f};
                    end else if (pe_mode && !vm86_mode) begin
                        case (build_mode)
                            SEGBUILD_RAW: begin
                                // Raw descriptor install (LTR 00.TR, task 00.R2/SEG.3, SYSENTER 00.CS/SS).
                                if (file_destination == LSEG_2)
                                    built_desc.selector = src_sel & 16'hfffc;
                                file_command_valid = 1'b1;
                                file_command = SEG_BUILD_DESC;
                                built_cpl = (file_destination == LSEG_CS && cmd_lseg != LSEG_3) ?
                                    d_access[6:5] : eff_cpl;
                                exec_data = 64'd0;
                                exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                exec_count = '{valid: 1'b1, size: 2'd0, count: {1'b0, file_destination}};
                            end
                            SEGBUILD_DATA: begin
                                // Protected data segment load (ES/DS/FS/GS, including task post-commit).
                                if (src_sel[15:2] == 14'd0) begin
                                    built_desc = '{selector: src_sel, base: 32'd0, limit: 32'd0, access: 16'd0};
                                    file_command_valid = 1'b1;
                                    file_command = SEG_BUILD_DESC;
                                    exec_data = 64'd0;
                                    exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                end else begin
                                    code_seg   = s_type[3];
                                    conforming = code_seg && s_type[2];
                                    readable   = !code_seg || s_type[1];
                                    if (!s_type[4] || !readable || (!conforming && (eff_cpl > dpl_v || rpl_v > dpl_v))) begin
                                        exec_fault = inv_vec;
                                        exec_fault_error = sel_err;
                                    end else if (!desc_high[15]) begin
                                        exec_fault = FAULT_NP;
                                        exec_fault_error = sel_err;
                                    end else if (!desc_high[8]) begin
                                        exec_fault = FAULT_DESC_ASSIST;
                                    end else begin
                                        file_command_valid = 1'b1;
                                        file_command = SEG_BUILD_DESC;
                                        exec_data = 64'd0;
                                        exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                    end
                                end
                            end
                            SEGBUILD_STACK: begin
                                // Protected stack segment load (SS: MOV/POP SS, TSS ring SS0..2, outer return, task SS).
                                if (src_sel[15:2] == 14'd0) begin
                                    exec_fault = inv_vec;
                                    exec_fault_error = {15'd0, ext_bit};
                                end else if (!s_type[4] || s_type[3] || !s_type[1] ||
                                             rpl_v != eff_cpl || dpl_v != eff_cpl) begin
                                    exec_fault = inv_vec;
                                    exec_fault_error = sel_err;
                                end else if (!desc_high[15]) begin
                                    exec_fault = FAULT_SS;
                                    exec_fault_error = sel_err;
                                end else if (!desc_high[8]) begin
                                    exec_fault = FAULT_DESC_ASSIST;
                                end else begin
                                    file_command_valid = 1'b1;
                                    file_command = SEG_BUILD_DESC;
                                    exec_data = 64'd0;
                                    exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                    exec_count = '{valid: 1'b1, size: 2'd0, count: {1'b0, file_destination}};
                                end
                            end
                            SEGBUILD_JMP_FAR, SEGBUILD_CALL_FAR: begin
                                // Protected JMP FAR (03) / CALL FAR (04): direct code, call gate, task gate, or TSS.
                                if (src_sel[15:2] == 14'd0) begin
                                    exec_fault = FAULT_GP;
                                    exec_fault_error = 16'd0;
                                end else if (s_type[4] && s_type[3]) begin
                                    conforming = s_type[2];
                                    priv_ok = conforming ? (dpl_v <= eff_cpl) :
                                                           (rpl_v <= eff_cpl && dpl_v == eff_cpl);
                                    if (!priv_ok) begin
                                        exec_fault = FAULT_GP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else if (!desc_high[15]) begin
                                        exec_fault = FAULT_NP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else if (!desc_high[8]) begin
                                        exec_fault = FAULT_DESC_ASSIST;
                                    end else begin
                                        built_desc.selector = {src_sel[15:2], eff_cpl};
                                        built_cpl = eff_cpl;
                                        file_command_valid = 1'b1;
                                        file_command = SEG_BUILD_DESC;
                                        exec_data = 64'd0;
                                        exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                        exec_count = '{valid: 1'b1, size: 2'd0, count: {1'b0, file_destination}};
                                    end
                                end else if (!s_type[4] && (s_type[3:0] inside {DESC_SYS_CALL16, DESC_SYS_CALL32}) && desc_high[7:5] == 3'd0) begin
                                    // 16-bit (4h) or 32-bit (Ch) Call Gate.
                                    if (dpl_v < eff_cpl || dpl_v < rpl_v) begin
                                        exec_fault = FAULT_GP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else if (!desc_high[15]) begin
                                        exec_fault = FAULT_NP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else begin
                                        exec_data = (build_mode == SEGBUILD_CALL_FAR) ? UIP_SEG_CALL_GATE : UIP_SEG_JMP_GATE;
                                        exec_lflags = '{value: 6'h20, valid: 6'h3f};
                                    end
                                end else if (!s_type[4] && s_type[3:0] == DESC_SYS_TASK_GATE) begin
                                    // GDT/LDT Task Gate.
                                    if (dpl_v < eff_cpl || dpl_v < rpl_v) begin
                                        exec_fault = FAULT_GP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else if (!desc_high[15]) begin
                                        exec_fault = FAULT_NP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else begin
                                        exec_data = (build_mode == SEGBUILD_CALL_FAR) ? UIP_SEG_CALL_TASK_GATE : UIP_SEG_JMP_TASK_GATE;
                                        exec_lflags = '{value: 6'h20, valid: 6'h3f};
                                    end
                                end else if (!s_type[4] && (s_type[3:0] inside {DESC_SYS_TSS16_AVAIL, DESC_SYS_TSS32_AVAIL}) && !src_sel[2]) begin
                                    // GDT Available 16/32-bit TSS.
                                    if (dpl_v < eff_cpl || dpl_v < rpl_v) begin
                                        exec_fault = FAULT_GP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else if (!desc_high[15]) begin
                                        exec_fault = FAULT_NP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else begin
                                        exec_data = (build_mode == SEGBUILD_CALL_FAR) ? UIP_SEG_CALL_TSS : UIP_SEG_JMP_TSS;
                                        exec_lflags = '{value: 6'h20, valid: 6'h3f};
                                    end
                                end else begin
                                    exec_fault = FAULT_GP;
                                    exec_fault_error = src_sel & 16'hfffc;
                                end
                            end
                            SEGBUILD_RETF: begin
                                // Protected RETF / IRET CS build (same-privilege or outer-privilege 1A6C).
                                if (src_sel[15:2] == 14'd0) begin
                                    exec_fault = FAULT_GP;
                                    exec_fault_error = 16'd0;
                                end else if (!(s_type[4] && s_type[3]) || rpl_v < eff_cpl) begin
                                    exec_fault = FAULT_GP;
                                    exec_fault_error = src_sel & 16'hfffc;
                                end else begin
                                    conforming = s_type[2];
                                    priv_ok = conforming ? (dpl_v <= rpl_v) : (dpl_v == rpl_v);
                                    if (!priv_ok) begin
                                        exec_fault = FAULT_GP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else if (!desc_high[15]) begin
                                        exec_fault = FAULT_NP;
                                        exec_fault_error = src_sel & 16'hfffc;
                                    end else if (!desc_high[8]) begin
                                        exec_fault = FAULT_DESC_ASSIST;
                                    end else if (rpl_v == eff_cpl) begin
                                        built_desc.selector = {src_sel[15:2], eff_cpl};
                                        built_cpl = eff_cpl;
                                        file_command_valid = 1'b1;
                                        file_command = SEG_BUILD_DESC;
                                        exec_data = 64'd0;
                                        exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                        exec_count = '{valid: 1'b1, size: 2'd0, count: {1'b0, file_destination}};
                                    end else begin
                                        // Outer return (rpl_v > eff_cpl): stage target CS; 1A7C updates CR_CPL.
                                        built_desc.selector = {src_sel[15:2], rpl_v};
                                        built_cpl = eff_cpl;
                                        file_command_valid = 1'b1;
                                        file_command = SEG_BUILD_DESC;
                                        exec_data = UIP_SEG_OUTER_RET;
                                        exec_lflags = '{value: 6'h20, valid: 6'h3f};
                                        exec_count = '{valid: 1'b1, size: 2'd0, count: {1'b0, file_destination}};
                                    end
                                end
                            end
                            SEGBUILD_JMP_GATE_CS: begin
                                // JMP Call Gate target CS (19A5, !task_committed) or incoming task CS (1E0C, task_committed).
                                if (src_sel[15:2] == 14'd0) begin
                                    exec_fault = inv_vec;
                                    exec_fault_error = {15'd0, ext_bit};
                                end else if (!(s_type[4] && s_type[3])) begin
                                    exec_fault = inv_vec;
                                    exec_fault_error = sel_err;
                                end else begin
                                    conforming = s_type[2];
                                    priv_ok = (!task_committed || rpl_v == eff_cpl) &&
                                              (conforming ? (dpl_v <= eff_cpl) : (dpl_v == eff_cpl));
                                    if (!priv_ok) begin
                                        exec_fault = inv_vec;
                                        exec_fault_error = sel_err;
                                    end else if (!desc_high[15]) begin
                                        exec_fault = FAULT_NP;
                                        exec_fault_error = sel_err;
                                    end else if (!desc_high[8]) begin
                                        exec_fault = FAULT_DESC_ASSIST;
                                    end else begin
                                        built_desc.selector = {src_sel[15:2], eff_cpl};
                                        built_cpl = eff_cpl;
                                        file_command_valid = 1'b1;
                                        file_command = SEG_BUILD_DESC;
                                        exec_data = 64'd0;
                                        exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                        exec_count = '{valid: 1'b1, size: 2'd0, count: {1'b0, file_destination}};
                                    end
                                end
                            end
                            SEGBUILD_CALL_GATE_CS: begin
                                // CALL Call Gate / IDT Interrupt & Trap Gate target CS (1812).
                                if (src_sel[15:2] == 14'd0) begin
                                    exec_fault = FAULT_GP;
                                    exec_fault_error = {15'd0, ext_bit};
                                end else if (!(s_type[4] && s_type[3])) begin
                                    exec_fault = FAULT_GP;
                                    exec_fault_error = sel_err;
                                end else if (dpl_v > eff_cpl ||
                                             (committed_vm86 && (s_type[2] || dpl_v != 2'd0))) begin
                                    exec_fault = FAULT_GP;
                                    exec_fault_error = sel_err;
                                end else if (!desc_high[15]) begin
                                    exec_fault = FAULT_NP;
                                    exec_fault_error = sel_err;
                                end else if (!desc_high[8]) begin
                                    exec_fault = FAULT_DESC_ASSIST;
                                end else begin
                                    conforming   = s_type[2];
                                    target_cpl_v = conforming ? eff_cpl : dpl_v;
                                    built_desc.selector = {src_sel[15:2], target_cpl_v};
                                    built_cpl = eff_cpl;
                                    file_command_valid = 1'b1;
                                    file_command = SEG_BUILD_DESC;
                                    if (target_cpl_v == eff_cpl) begin
                                        exec_data = UIP_SEG_SAME_PRIV_GATE;
                                        exec_lflags = '{value: 6'h20, valid: 6'h3f};
                                    end else begin
                                        exec_data = 64'd0;
                                        exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                    end
                                    exec_count = '{valid: 1'b1, size: 2'd0, count: {1'b0, file_destination}};
                                end
                            end
                            SEGBUILD_TSS_BACKLINK: begin
                                // IRET NT=1 backlink busy 16/32-bit GDT TSS check & install into SEG.2 (3600).
                                if (src_sel[15:2] == 14'd0 || src_sel[2] || s_type[4] ||
                                    !(s_type[3:0] inside {DESC_SYS_TSS16_BUSY, DESC_SYS_TSS32_BUSY})) begin
                                    exec_fault = FAULT_TS;
                                    exec_fault_error = (src_sel[15:2] == 14'd0) ? 16'd0 : (src_sel & 16'hfffc);
                                end else if (!desc_high[15]) begin
                                    exec_fault = FAULT_NP;
                                    exec_fault_error = src_sel & 16'hfffc;
                                end else begin
                                    built_desc.selector = src_sel & 16'hfffc;
                                    file_command_valid = 1'b1;
                                    file_command = SEG_BUILD_DESC;
                                    exec_data = 64'd0;
                                    exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                end
                            end
                            SEGBUILD_TSS_AVAIL: begin
                                // Available 16/32-bit GDT TSS check (LTR 27F1 0B.R0; Task Gate 37D5 / busy RMW 35C1 0B.R2).
                                if (src_sel[15:2] == 14'd0 || src_sel[2] || s_type[4] ||
                                    !(s_type[3:0] inside {DESC_SYS_TSS16_AVAIL, DESC_SYS_TSS32_AVAIL})) begin
                                    exec_fault = FAULT_GP;
                                    exec_fault_error = (src_sel[15:2] == 14'd0) ? {15'd0, ext_bit} : sel_err;
                                end else if (!desc_high[15]) begin
                                    exec_fault = FAULT_NP;
                                    exec_fault_error = sel_err;
                                end else begin
                                    if (file_destination == LSEG_2) begin
                                        built_desc.selector = src_sel & 16'hfffc;
                                        file_command_valid = 1'b1;
                                        file_command = SEG_BUILD_DESC;
                                    end
                                    exec_data = 64'd0;
                                    exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                end
                            end
                            SEGBUILD_IDT_GATE: begin
                                // Protected IDT gate descriptor check (3439): Interrupt/Trap Gate vs Task Gate.
                                if (!s_type[4] && s_type[3:0] == DESC_SYS_TASK_GATE) begin
                                    if (!desc_high[15]) begin
                                        exec_fault = FAULT_NP;
                                        exec_fault_error = gate_err;
                                    end else begin
                                        exec_data = UIP_SEG_IDT_TASK_GATE;
                                        exec_lflags = '{value: 6'h20, valid: 6'h3f};
                                    end
                                end else if (!s_type[4] && (s_type[3:0] inside {DESC_SYS_INT16, DESC_SYS_TRAP16,
                                                                                DESC_SYS_INT32, DESC_SYS_TRAP32}) &&
                                             desc_high[7:5] == 3'd0) begin
                                    if (!desc_high[15]) begin
                                        exec_fault = FAULT_NP;
                                        exec_fault_error = gate_err;
                                    end else begin
                                        exec_data = 64'd0;
                                        exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                    end
                                end else begin
                                    exec_fault = FAULT_GP;
                                    exec_fault_error = gate_err;
                                end
                            end
                            SEGBUILD_LDTR: begin
                                // LLDT (27D8, !task_committed) or incoming task LDTR (1DC2, task_committed).
                                if (src_sel[15:2] == 14'd0 && !src_sel[2]) begin
                                    built_desc = '{selector: src_sel, base: 32'd0, limit: 32'd0, access: 16'd0};
                                    file_command_valid = 1'b1;
                                    file_command = SEG_BUILD_DESC;
                                    exec_data = 64'd0;
                                    exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                end else if (src_sel[2] || s_type[4] || s_type[3:0] != DESC_SYS_LDT) begin
                                    exec_fault = inv_vec;
                                    exec_fault_error = sel_err;
                                end else if (!desc_high[15]) begin
                                    exec_fault = task_committed ? FAULT_TS : FAULT_NP;
                                    exec_fault_error = sel_err;
                                end else begin
                                    file_command_valid = 1'b1;
                                    file_command = SEG_BUILD_DESC;
                                    exec_data = 64'd0;
                                    exec_lflags = '{value: 6'h00, valid: 6'h3f};
                                end
                            end
                            SEGBUILD_OUTER_DATA: begin
                                // Outer-return data-segment privilege check (IA-32 Vol. 2 IRET/RETF):
                                // directly nullify working ES/DS/FS/GS in place when DPL < eff_cpl
                                // (non-conforming) so outer-ring return needs zero U_JCC_T stops.
                                logic bad_seg;
                                bad_seg = 1'b0;
                                if (read_rec.access[7]) begin
                                    conforming = (read_rec.access[4:2] == 3'b111);
                                    bad_seg = !conforming && (read_rec.access[6:5] < eff_cpl);
                                end
                                if (bad_seg) begin
                                    built_desc = '{selector: 16'd0, base: 32'd0, limit: 32'd0, access: 16'd0};
                                    file_command_valid = 1'b1;
                                    file_command = SEG_BUILD_DESC;
                                end
                                exec_data = bad_seg ? UIP_SEG_OUTER_CLEAR : 64'd0;
                                exec_lflags = '{value: bad_seg ? 6'h20 : 6'h00, valid: 6'h3f};
                            end
                            default: exec_fault = FAULT_UNSUPPORTED;
                        endcase
                    end else begin
                        exec_fault = FAULT_UNSUPPORTED;
                    end
                end
                SEG_READ_FIELD: begin
                    case (cmd_imm)
                        SEG_FLD_SELECTOR: exec_data = (cmd_lseg == LSEG_2) ? {48'd0, desc_lookup_sel_q} : {48'd0, read_rec.selector};
                        SEG_FLD_ACCESS_LO, SEG_FLD_INIT_SEL: exec_data = (cmd_lseg == LSEG_2 && query_valid_q) ?
                            {32'd0, query_result_q} : {32'd0, 8'd0, read_rec.access, 8'd0};
                        SEG_FLD_LIMIT: exec_data = (cmd_lseg == LSEG_2 && query_valid_q) ?
                            {32'd0, query_result_q} : {32'd0, read_rec.limit};
                        SEG_FLD_BASE: exec_data = {32'd0, read_rec.base};
                        SEG_FLD_ACCESS_DPL: exec_data = {32'd0, 17'd0, read_rec.access[6:5], 13'd0};
                        SEG_FLD_FP_FCS: begin
                            if (cmd_lseg == LSEG_1) exec_data = {48'd0, fp_fcs};
                            else exec_fault = FAULT_UNSUPPORTED;
                        end
                        SEG_FLD_FP_FDS: begin
                            if (cmd_lseg == LSEG_1) exec_data = {48'd0, fp_fds};
                            else exec_fault = FAULT_UNSUPPORTED;
                        end
                        SEG_FLD_FP_DBASE: begin
                            if (cmd_lseg == LSEG_1) exec_data = {32'd0, fp_data_base};
                            else exec_fault = FAULT_UNSUPPORTED;
                        end
                        default: exec_fault = FAULT_UNSUPPORTED;
                    endcase
                end
                SEG_SYNC_CS_BASE: begin
                    exec_data = {32'd0, active_cs.base};
                end
                SEG_SYNC_SASZ: begin
                    exec_data = {63'd0, sync_sasz_stack32_n};
                end
                default: exec_fault = FAULT_UNSUPPORTED;
            endcase
            if (exec_fault != FAULT_NONE && !(exec_fault inside {FAULT_UNSUPPORTED, FAULT_ASSIST, FAULT_DESC_ASSIST}))
                exec_data = {48'd0, exec_fault_error};
        end

        result = '0;
        result.tag = active_tag_q;
        result.data = result_data_q;
        result.local_flags = result_lflags_q;
        result.count_packet = result_count_q;
        result.fault = result_fault_q;
    end

    segment_state #(
        .SINGLE_RW_PORT    (1'b1),
        .SAME_CYCLE_PUBLISH(1'b0)
    ) segment_file (
        .clk, .reset_n, .init_valid,
        .init_state         (initial_state),
        .start              (file_start),
        .retain_owner       (clear && assist_preserve),
        .discard            (killed && !(clear && assist_preserve)),
        .publish            (file_publish),
        .checkpoint_publish (checkpoint_publish && owns_commit && !killed),
        .command_valid      (file_command_valid),
        .command          (file_command),
        .source           (file_source),
        .destination      (file_destination),
        .p2_index         (p2_index),
        .p3_index         (p3_index),
        .field_value      (seg_field_value),
        .pe_mode          (pe_mode),
        .vm86_mode        (vm86_build),
        .built_desc       (built_desc),
        .built_cpl        (built_cpl),
        .cpl_write_valid  (cpl_write_valid),
        .cpl_write_value  (cpl_write_value),
        .p2_seg           (p2_seg),
        .p3_seg           (p3_seg),
        .source_seg       (file_source_seg),
        .committed_selectors (committed_selectors),
        .committed_cs     (committed_cs),
        .committed_ss_b   (committed_ss_b),
        .active_cs        (active_cs),
        .active_ss_b      (file_active_ss_b),
        .active_ldtr      (active_ldtr),
        .active_ldtr_usable (active_ldtr_usable),
        .committed,
        .committed_lseg,
        .active_lseg,
        .committed_cpl,
        .active_cpl,
        .cs_base_fast,
        .cs_base_p16_fast,
        .cs_base_ifu_rep,
        .cs_base_p16_ifu_rep,
        .changed          (file_changed),
        .code_changed     (file_code_changed),
        .publish_cs_base  (file_cs_base)
    );

    // 33->83/93 commands, retained SEG.2 selector, held WB and retirement release; 21 drained tag restart.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || killed) begin
            phase <= IDLE;
            owner_valid <= 0;
            owner_restarted_q <= 1'b0;
            complete <= 0;
            fault_pending_q <= 1'b0;
            sync_cs_base_pulse_q <= 1'b0;
            sync_sasz_pulse_q <= 1'b0;
            sync_sasz_stack32_q <= 1'b0;
            owner_tag <= 0;
            owner_macro <= 0;
            active_tag_q <= 0;
            active_macro_q <= 0;
            command_op_q <= 5'd0;
            command_addr_q <= 13'd0;
            result_data_q <= 0;
            result_lflags_q <= '0;
            result_count_q <= '0;
            result_fault_q <= 0;
            result_fault_error_q <= 16'd0;
            if (!reset_n || init_valid) begin
                desc_lookup_sel_q <= 16'd0;
                launch_src_sel_q  <= 16'd0;
            end
            query_valid_q <= 1'b0;
            query_result_q <= 32'd0;
        end else begin
            sync_cs_base_pulse_q <= 1'b0;
            sync_sasz_pulse_q    <= 1'b0;
            if (desc_lookup_sel_we) begin
                desc_lookup_sel_q <= desc_lookup_sel_in;
                query_valid_q <= 1'b0;
            end
            if (tag_restart) begin
                assert (phase == IDLE && !request_valid)
                else $fatal(1, "Segment tag restart before command drain");
                owner_tag <= 0;
                if (owner_valid) owner_restarted_q <= 1'b1;
            end
            if (uop_killed) begin
                phase <= IDLE;
                fault_pending_q <= 1'b0;
                active_tag_q <= 0;
                active_macro_q <= 0;
                result_data_q <= 0;
                result_lflags_q <= '0;
                result_count_q <= '0;
                result_fault_q <= 0;
                result_fault_error_q <= 16'd0;
                if (owner_valid && owner_tag > squash_cutoff) owner_tag <= squash_cutoff;
            end else if (launch) begin
                assert (is_agu_segment_op(request.kind, request.op) &&
                        (!owner_valid || request.tag > owner_tag))
                else $fatal(1, "Invalid or reordered AGU segment command");
                active_tag_q <= request.tag;
                active_macro_q <= request.macrotag;
                command_op_q <= request.op;
                command_addr_q <= request.address[12:0];
                if (real_build_raw) begin
                    if (is_segment_update(request.kind, request.op)) begin
                        if (!owner_valid) owner_restarted_q <= (request.macrotag > request.tag);
                        owner_valid <= 1'b1;
                        owner_tag <= request.tag;
                        owner_macro <= request.macrotag;
                    end else if (owner_valid) begin
                        owner_tag <= request.tag;
                    end
                    launch_src_sel_q <= file_source_seg.selector;
                    phase <= EXECUTE_RAW;
                end else begin
                    // Release uncommitted macro lock on 1639 A=0 assist so the injected
                    // assist macro can re-enter SEGBUILD with desc_lookup_sel_q intact.
                    if (exec_fault == FAULT_DESC_ASSIST && !file_changed) begin
                        owner_valid <= 1'b0;
                        owner_restarted_q <= 1'b0;
                        complete <= 1'b0;
                    end else if (is_segment_update(request.kind, request.op)) begin
                        if (!owner_valid) owner_restarted_q <= (request.macrotag > request.tag);
                        owner_valid <= 1'b1;
                        owner_tag <= request.tag;
                        owner_macro <= request.macrotag;
                    end else if (owner_valid) begin
                        owner_tag <= request.tag;
                    end
                    result_data_q <= exec_data;
                    result_lflags_q <= exec_lflags;
                    result_count_q <= exec_count;
                    result_fault_q <= exec_fault;
                    result_fault_error_q <= exec_fault_error;
                    if (exec_fault != FAULT_NONE) fault_pending_q <= 1'b1;
                    if (request.op == SEG_WRITE_SELECTOR && cmd_lseg == LSEG_2 && cmd_imm == SEG_FLD_SELECTOR)
                        desc_lookup_sel_q <= seg_field_value[15:0];
                    else if (request.op == SEG_MOVE && file_destination == LSEG_2)
                        desc_lookup_sel_q <= file_source_seg.selector;
                    else if (request.op == SEG_BUILD && file_command_valid &&
                             file_destination == LSEG_2 && !(build_mode inside {SEGBUILD_QUERY_LSL, SEGBUILD_QUERY_LAR}))
                        desc_lookup_sel_q <= built_desc.selector;
                    if (query_next_we) begin
                        query_valid_q <= query_next_valid;
                        query_result_q <= query_next_result;
                    end
                    sync_cs_base_pulse_q <= (request.op == SEG_SYNC_CS_BASE);
                    sync_sasz_pulse_q    <= (request.op == SEG_SYNC_SASZ);
                    if (request.op == SEG_SYNC_SASZ) sync_sasz_stack32_q <= sync_sasz_stack32_n;
                    phase <= RESULT;
                end
            end else if (phase == EXECUTE_RAW) begin
                result_data_q <= exec_data;
                result_lflags_q <= exec_lflags;
                result_count_q <= exec_count;
                result_fault_q <= exec_fault;
                result_fault_error_q <= exec_fault_error;
                if (exec_fault != FAULT_NONE) fault_pending_q <= 1'b1;
                phase <= RESULT;
            end else if (phase == RESULT && result_valid && result_grant) begin
                if (owner_valid && result_fault_q == FAULT_NONE) begin
                    complete <= complete ||
                        command_op_q inside {SEG_BUILD, SEG_MOVE} ||
                        (command_op_q == SEG_WRITE_SELECTOR &&
                         (command_addr_q[12:9] >= 4'd6 ||
                          (command_addr_q[12:9] == LSEG_1 && (command_addr_q[8:0] inside {SEG_FLD_FP_FCS, SEG_FLD_FP_FDS}))));
                end
                phase <= IDLE;
            end
            if (file_publish) begin
                assert (prepared || cpl_write_valid)
                else $fatal(1, "Uncompleted segment operation reached publication");
                owner_valid <= 0;
                owner_restarted_q <= 1'b0;
                complete <= 0;
                query_valid_q <= 1'b0;
            end
        end
    end
endmodule
