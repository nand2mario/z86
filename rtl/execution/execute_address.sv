// One memory uop owns this stage; no address-helper ROB entries.
// P6 structure: chapter 7 §7.2.2 / Fig. 7.4 stage 33, §7.6.2–7.6.3 / Fig. 7.14,
// US5751983 Fig. 4, US5721855 Fig. 24a (RS presents in 32, AGU latches in 33),
// US5517651 Fig. 6 (conditional GDT/LDT descriptor-table loads).
// One registered stage computes offset, segment rights/limit, #AC alignment, A20
// and extent checks together so the nonblocking hit pipeline is 33 → 42 → 43.
module execute_address
    import z86_pkg::*;
#(
    parameter bit ENABLE_DEVICE_MMIO = 0,
    parameter bit WB_CACHEABLE = 1,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000,
    parameter bit FAST_CLEAR_READY = 1'b0,
    parameter bit STA_ONLY = 1'b0
) (
    input  logic               clk,
    input  logic               reset_n,
    input  logic               clear,
    input  logic               squash_valid,
    input  uop_tag_t           squash_cutoff,
    input  logic               input_valid,
    output logic               input_ready,
    input  execution_payload_t input_payload,
    input  logic [15:0]        segment_selector,
    input  logic [31:0]        segment_base,
    input  logic [31:0]        segment_limit,
    input  logic [15:0]        segment_access,
    input  logic               ldtr_usable,
    input  logic               align_check,
    input  logic               df,
    input  logic               pe_mode,
    input  logic               paging_enable,
    input  logic               vm86_mode,
    input  logic               committed_vm86,
    input  logic [1:0]         active_cpl,
    input  logic [31:0]        live_reg37,
    input  logic               cr4_de,
    input  logic [31:0]        dr0,
    input  logic [31:0]        dr1,
    input  logic [31:0]        dr2,
    input  logic [31:0]        dr3,
    input  logic [31:0]        dr7,
    input  logic               a20_enable,
    input  logic               protect_uma,
    input  logic               device_mmio_enable,
    input  logic [31:0]        device_mmio_base,
    input  logic [31:0]        device_mmio_mask,
    output logic               valid,
    output logic               payload_valid_raw,
    output logic               drained,
    input  logic               consume,
    (* extract_reset = "no" *) output memory_execution_t payload,
    (* extract_reset = "no" *) output logic [15:0]       fault_error,
    output logic [3:0]         wp_hits,
    output logic               fp_dp_we,
    output logic               fp_dp_is_sta,
    output uop_tag_t           fp_dp_tag,
    output logic [31:0]        fp_dp_offset,
    output logic [31:0]        fp_dp_linear,
    output logic [15:0]        fp_dp_sel
);
    memory_execution_t next_payload;
    logic [15:0] fault_error_d;
    logic        wp_mem_en_d, wp_is_write_d, wp_io_en_d;
    logic [31:0] wp_addr_d;
    logic        wp_mem_en_q, wp_is_write_q, wp_io_en_q;
    (* extract_reset = "no" *) logic [31:0] wp_addr_q;
    logic        fp_dp_we_q, fp_dp_is_sta_q, fp_dp_sub8_q;
    // Keep fp_dp_tag_q unmerged from high-fanout payload.tag so x87 FDP capture
    // never inherits MOB/LB tag-compare routing fanout.
    (* extract_reset = "no", equivalent_register_removal = "no" *) uop_tag_t    fp_dp_tag_q;
    (* extract_reset = "no" *) logic [31:0] fp_dp_raw_off_q, fp_dp_raw_lin_q;
    (* extract_reset = "no" *) logic [15:0] fp_dp_sel_q;
    logic payload_valid;
    logic [31:0] sum, offset, linear, physical, following;
    logic [3:0] checked_extent, lseg;
    logic following_device, stack_segment, is_desc_sel_load, is_idt_sel_load, killed;

    assign killed = payload_valid && squash_valid && payload.tag > squash_cutoff;
    // Keep `clear` on `valid` so Stage-93 `rat_clear` never launches a squashed
    // segment_unit, io_engine, SMC probe, or PMH walk; only `input_ready` (gated by
    // `!rat_clear` in dispatch_read) and speculative `payload_valid_raw` omit `clear`.
    assign valid = payload_valid && !killed && !clear && reset_n;
    assign payload_valid_raw = payload_valid;
    assign drained = !payload_valid;
    assign input_ready = (!payload_valid || killed || consume) && (FAST_CLEAR_READY || !clear) && reset_n;

    // 33: form effective/linear/physical address, descriptor-table lookup, segment rights/limit and #AC check.
    kind_t eff_kind;
    assign eff_kind = STA_ONLY ? U_STA : input_payload.u.kind;

    // 33: combinational offset, segment rights/limit, #AC alignment, A20, MMIO/UMA, and DR0..DR3 watchpoints.
    always_comb begin
        logic [31:0] signed_displacement;
        logic [15:0] sel;
        logic is_null, ti_ldt, is_ldtr, table_ok;
        logic is_lea_op, is_cs_check, is_user_seg, is_write_op, is_read_op;
        logic seg_is_code, seg_writable, seg_readable, expand_down, unaligned;
        logic ext_bit, task_committed, ts_table_ctx, is_tss_seg, is_gate_dest_ss, is_sys_seg, active_vm86;
        logic [7:0] seg_fault_vec, table_fault_vec;
        logic [3:0] ext_m1;
        logic [1:0] next_size_pre;
        logic [11:0] idtr_pre_sum;
        logic       lim_lt_ext, lim_lt_7, ed_hi_fault, seg_lim_fault, idtr_wrap_fault, ac_fault;
        logic       sum_gt_lim_adj, sum_gt_seg_lim;
        logic [31:0] lim_adj, lim_adj_7;
        logic [7:0] pre_fault, post_fault;
        logic [15:0] pre_fault_err, lim_fault_err;
        paddr_cfg_t  paddr_cfg;
        paddr_attr_t phys_attr, follow_attr;

        lseg = decode_uop_lseg(input_payload.u.seg);
        idtr_pre_sum = 12'd0;
        sel = 16'd0;
        is_null = 1'b0;
        ti_ldt = 1'b0;
        is_ldtr = 1'b0;
        table_ok = 1'b0;
        is_lea_op = 1'b0;
        is_cs_check = 1'b0;
        is_user_seg = 1'b0;
        is_write_op = 1'b0;
        is_read_op = 1'b0;
        seg_is_code = 1'b0;
        seg_writable = 1'b0;
        seg_readable = 1'b0;
        expand_down = 1'b0;
        unaligned = 1'b0;
        ext_bit = pe_mode && live_reg37[28];
        task_committed = pe_mode && (live_reg37[15:2] == 14'h0003) && !live_reg37[20];
        ts_table_ctx = task_committed || (pe_mode && (live_reg37[16] || live_reg37[22]));
        is_tss_seg = pe_mode && (lseg inside {LSEG_TR, LSEG_2}) &&
            ((live_reg37[15:2] == 14'h0003) || live_reg37[16]);
        // Cross-CPL call-gate parameter copy (32CE/32F8) sets REG.37[19]=1, temporarily switches
        // CR_CPL to caller CPL for SEG_SS source reads, and writes the inner stack through SEG.2.
        // Paging U/S and #SS reporting for SEG.2 use the inner stack descriptor's DPL, not caller CPL.
        is_gate_dest_ss = pe_mode && (lseg == LSEG_2) && live_reg37[19];
        is_sys_seg = (lseg inside {LSEG_GDTR, LSEG_LDTR, LSEG_IDTR, LSEG_TR}) || is_tss_seg;
        // Ring-0 -> VM86 IRETD sets tentative EFLAGS.VM (24A6) before popping the outer Ring-0
        // stack frame (339E..33A8) and raising CR_CPL=3 (33B1); VM86 -> Ring-0 events clear
        // tentative VM immediately. Keep tentative vm86_mode for descriptor-load cancellation
        // (task switch 1DC6..1E0C), but gate segment checks & paging U/S on active_vm86 / active_cpl.
        active_vm86 = committed_vm86 && vm86_mode;
        seg_fault_vec = FAULT_NONE;
        table_fault_vec = ts_table_ctx ? FAULT_TS : FAULT_GP;
        ext_m1 = 4'd0;
        lim_lt_ext = 1'b0;
        lim_lt_7 = 1'b0;
        ed_hi_fault = 1'b0;
        seg_lim_fault = 1'b0;
        idtr_wrap_fault = 1'b0;
        ac_fault = 1'b0;
        lim_adj = 32'd0;
        lim_adj_7 = 32'd0;
        pre_fault = FAULT_NONE;
        post_fault = FAULT_NONE;
        pre_fault_err = 16'd0;
        lim_fault_err = 16'd0;
        next_size_pre = input_payload.u.size;
        if (eff_kind == U_LD) begin
            if (input_payload.u.op inside {LD_SX8, LD_ZX8}) next_size_pre = 2'd0;
            if (input_payload.u.op inside {LD_SX16, LD_ZX16}) next_size_pre = 2'd1;
        end
        sum_gt_lim_adj = 1'b0;
        sum_gt_seg_lim = 1'b0;

        is_idt_sel_load = eff_kind == U_LD && input_payload.u.size == 2'd3 &&
            lseg == LSEG_IDTR && input_payload.u.address.displacement == 32'd2;
        is_desc_sel_load = eff_kind == U_LD && input_payload.u.size == 2'd3 &&
            (lseg inside {LSEG_GDTR, LSEG_LDTR}) &&
            (input_payload.u.address.displacement inside {32'd2, 32'd3, 32'd4});
        signed_displacement = ((input_payload.u.counted ||
            (eff_kind == U_EA && input_payload.u.op == EA_STRIDE)) && df) ?
            -input_payload.u.address.displacement : input_payload.u.address.displacement;
        begin
            automatic logic [31:0] idx_term, csa_s, csa_c, lin_s, lin_c, lin_addr32, lin_addr16, desc_lin;
            automatic logic [32:0] sum33, lim_sum33, lim0_sum33;
            automatic logic [31:0] lim_s, lim_c_lo, lim0_s, lim0_c_lo;
            automatic logic        lim_c32, lim0_c32;
            automatic logic [16:0] sum17, l16_s, l16_c;
            automatic logic [17:0] l16_full;
            automatic logic [15:0] seg_hi_inc;
            automatic logic        seg16_cout;
            idx_term = (input_payload.u.counted ||
                        (eff_kind == U_CHECK_ADDR && input_payload.u.op == CHECK_CS_OFFSET) ||
                        (eff_kind == U_LD && input_payload.u.merge_mode != 2'd0 &&
                         input_payload.u.merge_from_b && !input_payload.u.merge_b_addr)) ? 32'd0 :
                       (input_payload.b[31:0] << input_payload.u.address.scale);
            csa_s  = input_payload.a[31:0] ^ idx_term ^ signed_displacement;
            csa_c  = ((input_payload.a[31:0] & idx_term) |
                      (input_payload.a[31:0] & signed_displacement) |
                      (idx_term & signed_displacement)) << 1;
            sum17  = {1'b0, csa_s[15:0]} + {1'b0, csa_c[15:0]};
            sum33  = {1'b0, csa_s} + {1'b0, csa_c};
            sum    = sum33[31:0];
            offset = (is_desc_sel_load || is_idt_sel_load) ? {16'd0, input_payload.a[15:3], 3'b000} :
                (input_payload.u.address.addr32 ? sum : {16'd0, sum[15:0]});
            // 33: parallel 3:2 CSAs compute both 32-bit `lin_addr32` and 16-bit `lin_addr16`
            // concurrently with `sum` (1 CARRY8 stage instead of 2 serial CARRY8 chains),
            // selecting pre-incremented `segment_base[31:16] + 1` via exact 1-LUT `seg16_cout`.
            lin_s      = segment_base ^ csa_s ^ csa_c;
            lin_c      = ((segment_base & csa_s) | (segment_base & csa_c) | (csa_s & csa_c)) << 1;
            lin_addr32 = lin_s + lin_c;
            l16_s      = {1'b0, segment_base[15:0]} ^ {1'b0, csa_s[15:0]} ^ {1'b0, csa_c[15:0]};
            l16_c      = (({1'b0, segment_base[15:0]} & {1'b0, csa_s[15:0]}) |
                          ({1'b0, segment_base[15:0]} & {1'b0, csa_c[15:0]}) |
                          ({1'b0, csa_s[15:0]} & {1'b0, csa_c[15:0]})) << 1;
            l16_full   = {1'b0, l16_s} + {1'b0, l16_c};
            seg16_cout = l16_full[17] || (l16_full[16] && !sum17[16]);
            seg_hi_inc = segment_base[31:16] + 16'd1;
            lin_addr16 = {seg16_cout ? seg_hi_inc : segment_base[31:16], l16_full[15:0]};
            desc_lin   = segment_base + {16'd0, input_payload.a[15:3], 3'b000};
            linear     = (is_desc_sel_load || is_idt_sel_load) ? desc_lin :
                         (input_payload.u.address.addr32 ? lin_addr32 : lin_addr16);
            // 33: parallel 3:2 CSA computes `(sum > lim_adj)` and `(sum > segment_limit)` concurrently
            // with `sum` (eliminates serial 2nd 32-bit CARRY8 chain: T5).
            // Exact identity: `(sum > L) == ((csa_s + csa_c + ~L)[32] ^ sum33[32])`.
            checked_extent = (eff_kind == U_CHECK_ADDR) ?
                ((input_payload.u.op inside {CHECK_CS_OFFSET, CHECK_WB_PROBE}) ? 4'd1 :
                 (input_payload.u.op inside {5'd4, 5'd6}) ? input_payload.u.op[3:0] :
                 (4'd1 << next_size_pre)) :
                (4'd1 << next_size_pre);
            ext_m1     = checked_extent - 4'd1;
            lim_lt_ext = segment_limit < {28'd0, ext_m1};
            lim_adj    = segment_limit - {28'd0, ext_m1};
            lim_s      = csa_s ^ csa_c ^ (~lim_adj);
            lim_c_lo   = ((csa_s & csa_c) | (csa_s & (~lim_adj)) | (csa_c & (~lim_adj))) << 1;
            lim_c32    = (csa_s[31] & csa_c[31]) | (csa_s[31] & (~lim_adj[31])) | (csa_c[31] & (~lim_adj[31]));
            lim_sum33  = {1'b0, lim_s} + {1'b0, lim_c_lo};
            sum_gt_lim_adj = lim_sum33[32] ^ lim_c32 ^ sum33[32];
            lim0_s     = csa_s ^ csa_c ^ (~segment_limit);
            lim0_c_lo  = ((csa_s & csa_c) | (csa_s & (~segment_limit)) | (csa_c & (~segment_limit))) << 1;
            lim0_c32   = (csa_s[31] & csa_c[31]) | (csa_s[31] & (~segment_limit[31])) | (csa_c[31] & (~segment_limit[31]));
            lim0_sum33 = {1'b0, lim0_s} + {1'b0, lim0_c_lo};
            sum_gt_seg_lim = lim0_sum33[32] ^ lim0_c32 ^ sum33[32];
        end
        stack_segment = (lseg == LSEG_SS) || is_gate_dest_ss;
        next_payload = '0;
        fault_error_d = 16'd0;
        wp_mem_en_d   = 1'b0;
        wp_is_write_d = 1'b0;
        wp_io_en_d    = 1'b0;
        wp_addr_d     = 32'd0;
        next_payload.kind = eff_kind;
        next_payload.size = input_payload.u.size;
        next_payload.counted = input_payload.u.counted;
        next_payload.alloc_line = input_payload.u.alloc_line;
        next_payload.cache_maint = input_payload.u.cache_maint;
        if (eff_kind == U_LD) begin
            if (input_payload.u.op inside {LD_SX8, LD_ZX8}) next_payload.size = 0;
            if (input_payload.u.op inside {LD_SX16, LD_ZX16}) next_payload.size = 1;
        end
        next_payload.op = input_payload.u.op;
        next_payload.sb_idx = input_payload.u.sb_idx;
        next_payload.tag = input_payload.tag;
        next_payload.macrotag = input_payload.macrotag;
        next_payload.address = (eff_kind == U_EA && input_payload.u.op inside {EA_OFFSET, EA_STRIDE}) ?
            offset : (eff_kind == U_STA && input_payload.u.cache_maint) ?
            input_payload.a[31:0] : a20(input_payload.a[31:0] + signed_displacement, a20_enable);
        if (is_agu_segment_op(eff_kind, input_payload.u.op)) begin
            next_payload.address = input_payload.u.address.displacement[SEG_COMMAND_VALID_BIT] ?
                {19'd0, input_payload.u.address.displacement[12:0]} : input_payload.b[31:0];
        end
        next_payload.data = eff_kind == U_SEG ?
            {input_payload.b[31:0], input_payload.a[31:0]} :
            is_desc_sel_load ?
                ((!pe_mode || (vm86_mode && input_payload.u.op != MEM_ATOMIC &&
                               input_payload.u.address.displacement != 32'd3)) ?
                    {48'd0, input_payload.a[15:0]} : 64'd0) :
            (eff_kind == U_LD && input_payload.u.merge_mode != 2'd0) ?
            {32'd0, input_payload.u.merge_from_b ? input_payload.b[31:0] : input_payload.a[31:0]} :
            {32'd0, input_payload.b[31:0]};
        next_payload.merge_mode = (eff_kind == U_LD) ? input_payload.u.merge_mode : 2'd0;
        next_payload.device = input_payload.device;
        physical = a20(linear, a20_enable);
        lim_lt_7   = segment_limit < 32'd7;
        lim_adj_7  = segment_limit - 32'd7;
        paddr_cfg = '{
            protect_uma:        protect_uma,
            enable_device_mmio: ENABLE_DEVICE_MMIO,
            device_mmio_enable: device_mmio_enable,
            device_mmio_base:   device_mmio_base,
            device_mmio_mask:   device_mmio_mask,
            cacheable_limit:    CACHEABLE_LIMIT,
            low_1mb_uc_mask:    16'd0
        };
        phys_attr = classify_paddr(physical, 1'b0, paddr_cfg);
        follow_attr = '0;
        following = 0;
        following_device = 0;

        if (input_payload.u.counted && input_payload.b[31:0] == 32'd0) begin
            next_payload.canceled = 1'b1;
            next_payload.device = 1'b0;
            next_payload.fault = FAULT_NONE;
        end else if (is_idt_sel_load) begin
            next_payload.address = paging_enable ? linear : physical;
            next_payload.device  = !paging_enable && phys_attr.mmio_strict;
            if (!pe_mode || input_payload.a[2:0] != 3'b000 || input_payload.a[31:11] != 21'd0) begin
                next_payload.fault = FAULT_UNSUPPORTED;
            end else if (lim_lt_7 || (offset > lim_adj_7)) begin
                next_payload.fault = FAULT_GP;
                fault_error_d = offset[15:0] | 16'h0002 | {15'd0, ext_bit};
            end else if (!paging_enable && next_payload.device) begin
                next_payload.fault = FAULT_UNSUPPORTED;
            end else if (paging_enable) begin
                next_payload.needs_translation = 1'b1;
                next_payload.user_mode = 1'b0;
            end
        // In protected mode, `XLOAD.LOCK.DSZ64` (`MEM_ATOMIC`, e.g. 1639 A=0 assist
        // invoked during a V86 -> Ring-0 gate/interrupt while architectural EFLAGS.VM
        // is still 1) and system-descriptor loads (`displacement == 3`) must always
        // read the GDT/LDT entry rather than passing through the V86 selector.
        end else if (is_desc_sel_load &&
                     (!pe_mode || (vm86_mode && input_payload.u.op != MEM_ATOMIC &&
                                   input_payload.u.address.displacement != 32'd3))) begin
            next_payload.canceled = 1'b1;
            next_payload.device = 1'b0;
            next_payload.fault = FAULT_NONE;
        end else if (is_desc_sel_load && pe_mode) begin
            sel = input_payload.a[15:0];
            is_null = (sel[15:2] == 14'd0);
            ti_ldt = sel[2];
            is_ldtr = (lseg == LSEG_LDTR) ||
                      (input_payload.u.address.displacement == 32'd4 && ti_ldt);
            table_ok = (!is_ldtr || ldtr_usable) && !lim_lt_7 && (offset <= lim_adj_7);
            next_payload.address = paging_enable ? linear : physical;
            next_payload.device  = !paging_enable && phys_attr.mmio_strict;
            if (input_payload.u.op == MEM_ATOMIC || input_payload.u.address.displacement == 32'd3) begin
                if (is_null || (ti_ldt != is_ldtr) || !table_ok) begin
                    next_payload.fault = table_fault_vec;
                    fault_error_d = is_null ? {15'd0, ext_bit} : ((sel & 16'hfffc) | {15'd0, ext_bit});
                end else if (!paging_enable && next_payload.device) begin
                    next_payload.fault = FAULT_UNSUPPORTED;
                end else if (paging_enable) begin
                    next_payload.needs_translation = 1'b1;
                    next_payload.user_mode = 1'b0;
                end
            end else if (is_null || (ti_ldt != is_ldtr) ||
                         (!table_ok && input_payload.b[31:0] == 32'd8)) begin
                next_payload.canceled = 1'b1;
                next_payload.device = 1'b0;
                next_payload.fault = FAULT_NONE;
            end else if (!table_ok) begin
                next_payload.fault = table_fault_vec;
                fault_error_d = (sel & 16'hfffc) | {15'd0, ext_bit};
            end else if (!paging_enable && next_payload.device) begin
                next_payload.fault = FAULT_UNSUPPORTED;
            end else if (paging_enable) begin
                next_payload.needs_translation = 1'b1;
                next_payload.user_mode = 1'b0;
            end
        end else if (input_payload.u.address.enabled) begin
            automatic logic is_set_fp_dp;
            is_set_fp_dp = eff_kind == U_CHECK_ADDR && input_payload.u.op == CHECK_SET_FP_DP;
            is_lea_op = eff_kind == U_CHECK_ADDR && input_payload.u.op == CHECK_LEA_LINEAR;
            is_cs_check = eff_kind == U_CHECK_ADDR && input_payload.u.op == CHECK_CS_OFFSET;
            is_user_seg = lseg inside {[LSEG_ES:LSEG_GS], LSEG_4, LSEG_5};
            seg_fault_vec = is_tss_seg ? FAULT_TS : (stack_segment ? FAULT_SS : FAULT_GP);
            is_write_op = (eff_kind == U_STA) ||
                (eff_kind == U_LD && (input_payload.u.op inside {LD_RMW, MEM_ATOMIC})) ||
                (eff_kind == U_CHECK_ADDR && input_payload.u.op == CHECK_WRITE_PROBE);
            is_read_op = (eff_kind == U_LD) ||
                (eff_kind == U_CHECK_ADDR &&
                 (input_payload.u.op inside {CHECK_READ_PROBE, CHECK_WB_PROBE}));
            seg_is_code  = segment_access[3];
            seg_writable = segment_access[4] && !seg_is_code && segment_access[1];
            seg_readable = segment_access[4] && (!seg_is_code || segment_access[1]);
            expand_down  = pe_mode && !active_vm86 && (is_user_seg || is_gate_dest_ss) && segment_access[7] &&
                segment_access[4] && (segment_access[3:2] == 2'b01);
            // Constant-bound expand-down upper-limit check: exact equivalent of
            // `({1'b0, offset} + 33'(checked_extent)) > (segment_access[14] ? 33'h1_0000_0000 : 33'h0_0001_0000)`
            // with 0 CARRY8s.
            ed_hi_fault  = segment_access[14] ?
                ((offset[31:4] == 28'hfff_ffff) && (({1'b0, offset[3:0]} + {1'b0, checked_extent}) > 5'd16)) :
                ((offset[31:16] != 16'd0) ||
                 ((offset[15:4] == 12'hfff) && (({1'b0, offset[3:0]} + {1'b0, checked_extent}) > 5'd16)));
            // Real-mode IDTR wrap check (only reached when `offset <= 32'h3fc`):
            // pre-subtract `2048 - segment_base[10:0] - checked_extent` off the late `offset` path.
            idtr_pre_sum = {1'b0, segment_base[10:0]} + {8'd0, checked_extent};
            idtr_wrap_fault = !pe_mode && (lseg == LSEG_IDTR) &&
                (segment_base[31:11] == 21'h1ff_fff) &&
                ((idtr_pre_sum > 12'd2048) || ({2'b00, offset[9:0]} > (12'd2048 - idtr_pre_sum)));
            unaligned    = (checked_extent == 4'd2 && linear[0] != 1'b0) ||
                           (checked_extent == 4'd4 && linear[1:0] != 2'b00) ||
                           (checked_extent == 4'd8 && linear[2:0] != 3'b000);

            next_payload.address = (paging_enable || is_lea_op || is_cs_check || is_set_fp_dp) ? linear : physical;
            next_payload.device  = !paging_enable && !is_set_fp_dp && phys_attr.mmio_strict;

            if (!(is_lea_op && lseg == LSEG_1) && !is_set_fp_dp) begin
                // Evaluate pre-limit faults, segment-limit check, and post-limit faults
                // in parallel so late `seg_lim_fault` only traverses 2 LUTs into `fault` (Cone 7).
                if (!pe_mode && lseg == LSEG_IDTR && (offset > 32'h3fc || offset[1:0] != 2'b00)) begin
                    pre_fault = FAULT_UNSUPPORTED;
                end else if (is_tss_seg && (segment_selector[15:2] == 14'd0 || !segment_access[7])) begin
                    pre_fault     = FAULT_TS;
                    pre_fault_err = {15'd0, ext_bit};
                end else if (!is_cs_check && pe_mode && !active_vm86 && is_user_seg && !segment_access[7]) begin
                    pre_fault = seg_fault_vec;
                end else if (!is_cs_check && !is_lea_op && pe_mode && !active_vm86 && is_user_seg &&
                             ((is_write_op && !seg_writable) || (is_read_op && !seg_readable))) begin
                    pre_fault = seg_fault_vec;
                end

                if (is_cs_check) begin
                    seg_lim_fault = expand_down ? ((offset <= segment_limit) || ed_hi_fault)
                                                : (input_payload.u.address.addr32 ? sum_gt_seg_lim : (offset > segment_limit));
                    lim_fault_err = is_tss_seg ?
                        ((segment_selector & 16'hfffc) | {15'd0, ext_bit}) :
                        {15'd0, (!task_committed && ext_bit)};
                end else if (lseg != LSEG_1) begin
                    seg_lim_fault = expand_down ? ((offset <= segment_limit) || ed_hi_fault)
                                                : (lim_lt_ext || (input_payload.u.address.addr32 ? sum_gt_lim_adj : (offset > lim_adj)));
                    if (is_tss_seg)
                        lim_fault_err = (segment_selector & 16'hfffc) | {15'd0, ext_bit};
                    else if (stack_segment && pe_mode && live_reg37[20] && live_reg37[15:0] != 16'h000c)
                        lim_fault_err = (segment_selector & 16'hfffc) | {15'd0, ext_bit};
                end

                ac_fault = !is_cs_check && !is_lea_op && align_check && is_user_seg && unaligned &&
                           (eff_kind inside {U_LD, U_STA, U_CHECK_ADDR}) &&
                           !(eff_kind == U_CHECK_ADDR && input_payload.u.op == CHECK_WB_PROBE);
                if (!is_cs_check) begin
                    if (idtr_wrap_fault) begin
                        post_fault = FAULT_UNSUPPORTED;
                    end else if (ac_fault) begin
                        post_fault = FAULT_AC;
                    end
                    if (!is_lea_op && !paging_enable) begin
                        // MMIO/VGA/UMA windows are >=64 KiB aligned and checked_extent <= 8,
                        // so comparing byte 0 against byte (checked_extent - 1) is exact.
                        if (checked_extent > 4'd1) begin
                            // UMA ROM [0xC0000, 0xFFFFF] is 256 KiB aligned and `ext_m1 <= 7`, so
                            // `following[31:18]` can only cross into/out of `14'h0003` across a 64 KiB
                            // wrap (`linear[15:3] == 13'h1fff && linear[2:0] + ext_m1 >= 8`), eliminating
                            // the post-`linear` 32-bit `last_linear` CARRY8 adder in hardware synthesis.
                            automatic logic cross64k, uma_cross, dev_cross;
                            cross64k  = (linear[15:3] == 13'h1fff) &&
                                        (({2'b00, linear[2:0]} + {1'b0, ext_m1}) >= 5'd8);
                            uma_cross = protect_uma && cross64k &&
                                        (physical[31:16] == 16'h000b || physical[31:16] == 16'h000f);
                            dev_cross = 1'b0;
                            if (ENABLE_DEVICE_MMIO) begin
                                // All MMIO/VGA apertures are >= 64 KiB aligned (`device_mmio_mask[15:0] == 0`),
                                // so byte (checked_extent-1) can only cross into/out of a device region on `cross64k`,
                                // shrinking the post-`linear` 32-bit adder to a 16-bit upper-half increment.
                                following = a20({linear[31:16] + 16'd1, 16'd0}, a20_enable);
                                follow_attr = classify_paddr(following, 1'b0, paddr_cfg);
                                following_device = follow_attr.mmio_strict;
                                dev_cross = cross64k && (next_payload.device != following_device);
                            end
                            if (post_fault == FAULT_NONE && (dev_cross || uma_cross))
                                post_fault = FAULT_UNSUPPORTED;
                        end
                        if (post_fault == FAULT_NONE && eff_kind == U_CHECK_ADDR &&
                            input_payload.u.op == CHECK_WB_PROBE &&
                            (!WB_CACHEABLE || !phys_attr.wb_cacheable ||
                             next_payload.device || (protect_uma && phys_attr.uma_rom)))
                            post_fault = FAULT_ASSIST;
                        else if (post_fault == FAULT_NONE &&
                            ((eff_kind == U_CHECK_ADDR && input_payload.u.op != CHECK_CS_OFFSET) ||
                             (eff_kind == U_LD && input_payload.u.op inside {LD_RMW, LD_RAM_ONLY, MEM_ATOMIC})) &&
                            next_payload.device) post_fault = FAULT_UNSUPPORTED;
                    end
                end

                if (pre_fault != FAULT_NONE) begin
                    next_payload.fault = pre_fault;
                    fault_error_d      = pre_fault_err;
                end else if (seg_lim_fault) begin
                    next_payload.fault = seg_fault_vec;
                    fault_error_d      = lim_fault_err;
                end else begin
                    next_payload.fault = post_fault;
                end

                // Decouple `user_mode` from `seg_lim_fault`/`post_fault` and evaluate
                // `needs_translation` directly from `!idtr_wrap_fault && !ac_fault` so
                // `!paging_enable` physical UMA/WB-probe checks never merge onto paged FFs.
                next_payload.user_mode = paging_enable && !is_lea_op && !is_cs_check && !is_sys_seg &&
                    (is_gate_dest_ss ? (segment_access[6:5] == 2'd3) : (active_vm86 || active_cpl == 2'd3));
                if (!is_lea_op && !is_cs_check && paging_enable &&
                    (pre_fault == FAULT_NONE) && !seg_lim_fault && !idtr_wrap_fault && !ac_fault) begin
                    next_payload.needs_translation = 1'b1;
                end
            end
        end
        // Stage 41 (`mob_xlate_port`) computes `req_address[31:3] + 1` directly from
        // registered `payload.address`, keeping a 29-bit CARRY8 off Stage-33 AGU.
        next_payload.next_qword = 29'd0;

        // 33: pre-decode DR0..DR3 watchpoint eligibility & base address (linear or I/O port);
        // the 4x 32-bit aligned-interval comparators run in Stage 41 from registered FFs,
        // cutting two cascaded 32-bit CARRY8 chains off Stage-33 AGU critical paths.
        if (!(input_payload.u.counted && input_payload.b[31:0] == 32'd0) &&
            !(live_reg37 == 32'd32 || live_reg37[31:28] == 4'hb)) begin
            if ((eff_kind == U_LD && !is_desc_sel_load && !is_idt_sel_load &&
                 (lseg inside {[LSEG_ES:LSEG_GS]})) ||
                (eff_kind == U_STA && !input_payload.u.op[4] &&
                 (lseg inside {[LSEG_ES:LSEG_GS]}))) begin
                wp_mem_en_d   = 1'b1;
                wp_is_write_d = (eff_kind == U_STA);
                wp_addr_d     = linear;
            end else if (eff_kind == U_IO && cr4_de) begin
                wp_io_en_d    = 1'b1;
                wp_addr_d     = {16'd0, input_payload.a[15:0]};
            end
        end
    end

    // 41: DR0..DR3 linear data & port I/O watchpoint evaluation (IA-32 Vol. 3 §15.2.5)
    // from Stage-33 registered `wp_addr_q`/`payload.size` using one shared 4-way interval comparator.
    always_comb begin : stage41_watchpoints
        logic [31:0] dr_arr[4];
        logic [3:0]  acc_bytes;
        logic [32:0] acc_end33;
        wp_hits   = 4'd0;
        dr_arr[0] = dr0;
        dr_arr[1] = dr1;
        dr_arr[2] = dr2;
        dr_arr[3] = dr3;
        acc_bytes = 4'd1 << payload.size;
        acc_end33 = {1'b0, wp_addr_q} + {29'd0, acc_bytes} - 33'd1;
        if (wp_mem_en_q || wp_io_en_q) begin
            for (int i = 0; i < 4; i++) begin
                automatic logic [1:0] rw_i, len_sel_i;
                automatic logic [31:0] wp_mask, wp_lo, wp_hi;
                automatic logic type_ok;
                rw_i      = dr7[16 + i*4 +: 2];
                len_sel_i = dr7[18 + i*4 +: 2];
                wp_mask   = (len_sel_i == 2'b01) ? 32'd1 : (len_sel_i == 2'b11) ? 32'd3 : 32'd0;
                wp_lo     = dr_arr[i] & ~wp_mask;
                wp_hi     = wp_lo | wp_mask;
                type_ok   = wp_mem_en_q ? (rw_i == 2'b11 || (rw_i == 2'b01 && wp_is_write_q))
                                        : (rw_i == 2'b10);
                if (len_sel_i != 2'b10 && type_ok) begin
                    if (((wp_addr_q <= wp_hi) && ({1'b0, wp_lo} <= acc_end33)) ||
                        (wp_mem_en_q && acc_end33[32] && (wp_lo <= {29'd0, acc_end33[2:0]})))
                        wp_hits[i] = 1'b1;
                end
            end
        end
    end

    // 41: adjust x87 FDP by -8 for high-half FSTP/FBSTP STA (`sub8`) off Stage-33 FFs
    // so Stage 33 never chains a 32-bit `- 8` subtractor after `segment_base + offset`.
    assign fp_dp_we     = fp_dp_we_q && !clear && !(squash_valid && fp_dp_tag_q > squash_cutoff);
    assign fp_dp_is_sta = fp_dp_is_sta_q;
    assign fp_dp_tag    = fp_dp_tag_q;
    assign fp_dp_offset = fp_dp_sub8_q ? (fp_dp_raw_off_q - 32'd8) : fp_dp_raw_off_q;
    assign fp_dp_linear = fp_dp_sub8_q ? (fp_dp_raw_lin_q - 32'd8) : fp_dp_raw_lin_q;
    assign fp_dp_sel    = fp_dp_sel_q;

    // 33->41: register AGU address, attributes, fault payload, watchpoint sideband, and x87 FDP capture pulse.
    // Keep late `clear` (`rat_clear`) and `!reset_n` off the ~450 data/payload FFs per AGU port;
    // clearing `payload_valid` and `fp_dp_we_q` alone suppresses downstream consumers.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            payload_valid <= 1'b0;
            wp_mem_en_q   <= 1'b0;
            wp_is_write_q <= 1'b0;
            wp_io_en_q    <= 1'b0;
            fp_dp_we_q    <= 1'b0;
            fp_dp_is_sta_q <= 1'b0;
            fp_dp_sub8_q  <= 1'b0;
        end else begin
            fp_dp_we_q <= 1'b0;
            if (input_ready) begin
                payload_valid <= input_valid && !(squash_valid && input_payload.tag > squash_cutoff);
                wp_mem_en_q   <= input_valid && wp_mem_en_d;
                wp_is_write_q <= wp_is_write_d;
                wp_io_en_q    <= input_valid && wp_io_en_d;
                fp_dp_is_sta_q <= input_valid && (input_payload.u.kind == U_STA);
                fp_dp_sub8_q   <= (input_payload.u.kind == U_STA && input_payload.u.aux.sta.fp_dp_sub8);
                if (input_valid &&
                    ((input_payload.u.high8 && (input_payload.u.kind inside {U_LD, U_STA})) ||
                     (input_payload.u.kind == U_CHECK_ADDR && input_payload.u.op == CHECK_SET_FP_DP)) &&
                    !(squash_valid && input_payload.tag > squash_cutoff))
                    fp_dp_we_q <= 1'b1;
            end
        end
        if (input_ready) begin
            payload         <= next_payload;
            fault_error     <= fault_error_d;
            wp_addr_q       <= wp_addr_d;
            fp_dp_tag_q     <= input_payload.tag;
            fp_dp_raw_off_q <= offset;
            fp_dp_raw_lin_q <= linear;
            fp_dp_sel_q     <= segment_selector;
        end
    end

`ifndef SYNTHESIS
    // 33 simulation check: parallel 4:2 CSA `linear` and carry-free `uma_cross` match exact 32-bit arithmetic.
    always_ff @(posedge clk) if (reset_n && !clear && input_valid && input_ready) begin
        assert (linear == (segment_base + offset))
            else $fatal(1, "AGU parallel 4:2 CSA linear diverged from segment_base + offset");
        if (input_payload.u.address.enabled && !paging_enable && (checked_extent > 4'd1)) begin
            automatic logic [31:0] ref_last_phys;
            automatic logic        ref_uma_cross, fast_cross64k, fast_uma_cross;
            ref_last_phys  = a20(linear + {28'd0, checked_extent - 4'd1}, a20_enable);
            ref_uma_cross  = protect_uma && (is_uma_rom(physical) != is_uma_rom(ref_last_phys));
            fast_cross64k  = (linear[15:3] == 13'h1fff) &&
                             (({2'b00, linear[2:0]} + {1'b0, checked_extent - 4'd1}) >= 5'd8);
            fast_uma_cross = protect_uma && fast_cross64k &&
                             (physical[31:16] == 16'h000b || physical[31:16] == 16'h000f);
            assert (fast_uma_cross == ref_uma_cross)
                else $fatal(1, "AGU carry-free uma_cross diverged from 32-bit last_linear check");
            if (ENABLE_DEVICE_MMIO) begin
                automatic logic ref_dev_cross, fast_dev_cross;
                automatic paddr_cfg_t sim_cfg;
                sim_cfg = '{protect_uma: protect_uma, enable_device_mmio: ENABLE_DEVICE_MMIO,
                            device_mmio_enable: device_mmio_enable, device_mmio_base: device_mmio_base,
                            device_mmio_mask: device_mmio_mask, cacheable_limit: CACHEABLE_LIMIT,
                            low_1mb_uc_mask: 16'd0};
                assert (!device_mmio_enable || device_mmio_mask[15:0] == 16'd0)
                    else $fatal(1, "AGU device_mmio_mask must be >=64 KiB aligned: %h", device_mmio_mask);
                ref_dev_cross  = classify_paddr(physical, 1'b0, sim_cfg).mmio_strict !=
                                 classify_paddr(ref_last_phys, 1'b0, sim_cfg).mmio_strict;
                fast_dev_cross = fast_cross64k &&
                                 (classify_paddr(physical, 1'b0, sim_cfg).mmio_strict !=
                                  classify_paddr(a20({linear[31:16] + 16'd1, 16'd0}, a20_enable), 1'b0, sim_cfg).mmio_strict);
                assert (fast_dev_cross == ref_dev_cross)
                    else $fatal(1, "AGU 64KiB dev_cross diverged from 32-bit last_linear check");
            end
        end
    end
`endif
endmodule
