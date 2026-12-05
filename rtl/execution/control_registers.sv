// Internal 9-bit CRBUS & MSR owner.
// Serves MOVEFROMCREG (032h) and MOVETOCREG (031h) for CR0/2/3/4, DR0..7,
// CR_SCP0..15 (160h..16Fh), 64-bit TSC (with coherent low->high read snapshot
// and WRMSR write), 40-bit PMC0/1, PERFEVTSEL0/1, MSRPLA_ADDR/DATA (188h/189h),
// STEPPING (18Ch = 0619h), CPL (101h), A20MASK (062h), status poll (022h),
// MTRRs, APIC_BASE, MCG_CAP/STATUS and DEBUGCTL.
module control_registers
    import z86_pkg::*;
#(
    parameter logic [63:0] RESET_TSC = 0
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        clear,
    input  logic        read_accept,
    input  logic [8:0]  read_index,
    input  logic        write_accept,
    input  logic [8:0]  write_index,
    input  logic [31:0] write_data,
    input  logic        cmd_1ce_accept,
    input  logic        sig_cc_accept,
    input  logic        inst_bp_accept,
    input  logic [3:0]  inst_bp_hits,
    input  logic        sasz_sync_consume,
    input  logic        hw_db_we,
    input  logic [15:0] hw_db_conditions,
    input  logic        hw_cr2_we,
    input  logic [31:0] hw_cr2_data,
    input  logic [31:0] cr0,
    input  logic [1:0]  cpl,
    input  logic        a20_enable,
    input  logic        single_step,
    input  logic [5:0]  pmc_inc0,
    input  logic [5:0]  pmc_inc1,
    output logic [31:0] perfevtsel0,
    output logic [31:0] perfevtsel1,
    output logic [31:0] read_data,
    output logic        read_supported,
    output logic        write_supported,
    output logic [31:0] cr2,
    output logic [31:0] cr3,
    output logic [31:0] cr4,
    output logic [31:0] dr0,
    output logic [31:0] dr1,
    output logic [31:0] dr2,
    output logic [31:0] dr3,
    output logic [31:0] dr6,
    output logic [31:0] dr7,
    output logic        debugctl_btf,
    output logic        altdr6_bt_armed,
    output logic        sasz_override_pending,
    output logic        sasz_override_stack32,
    output logic        itlb_cmd_armed,
    output logic        itlb_inv_valid,
    output logic [3:0]  itlb_inv_cmd,
    output logic        cache_maint_valid,
    output logic        cache_maint_wb,
    output logic        mtrr_wr_valid,
    output logic [8:0]  mtrr_wr_index,
    output logic [31:0] mtrr_wr_data,
    output logic        cr0_write_valid,
    output logic [31:0] cr0_write_data,
    // x87 CRBUS bridge (1D8h FCW, 1A3h FTW/occ, 1CAh FOP, 1CBh FDP cmd, 130h/134h FDP).
    input  logic [15:0] fp_fcw = 16'h037f,
    input  logic [15:0] fp_ftw = 16'hffff,
    input  logic [7:0]  fp_arch_occ = 8'd0,
    input  logic [10:0] fp_fop = 11'd0,
    input  logic [31:0] fp_fdp_linear = 32'd0,
    input  logic [31:0] fp_cfg_130 = 32'd0,
    input  logic        fp_dp_invalid = 1'b0,
    output logic        fp_fcw_we,
    output logic [15:0] fp_fcw_wdata,
    output logic        fp_1a3_we,
    output logic [15:0] fp_1a3_wdata,
    output logic        fp_1ca_we,
    output logic [10:0] fp_1ca_wdata,
    output logic        fp_1cb_we,
    output logic [31:0] fp_1cb_wdata,
    output logic        fp_130_we,
    output logic [31:0] fp_130_wdata,
    output logic        fp_134_we,
    output logic [31:0] fp_134_wdata
);
    localparam logic [31:0] DR6_FIXED_ONES = 32'hffff_0ff0;
    localparam logic [31:0] DR6_WRITE_MASK = 32'h0000_e00f;
    localparam logic [31:0] DR7_FIXED_ONES = 32'h0000_0400;
    localparam logic [31:0] DR7_WRITE_MASK = 32'hffff_2bff;
    localparam logic [31:0] CR4_VALID_MASK = 32'h0000_01df;

    logic [63:0] tsc;
    logic [31:0] high_snapshot;
    logic        snapshot_valid;

    logic [39:0] pmc[2];
    logic [31:0] perfevtsel_q[2];
    logic [9:0]  debugctl_q;
    logic [31:0] dr_q[4], dr6_q, dr7_q, altdr6_q;
    logic        altdr6_bt_armed_q, sasz_override_pending_q, sasz_override_stack32_q;
    logic        itlb_cmd_armed_q, itlb_inv_valid_q;
    logic [3:0]  itlb_cmd_q, itlb_inv_cmd_q;
    logic        cache_maint_valid_q, cache_maint_wb_q;
    logic        mtrr_wr_valid_q;
    logic [8:0]  mtrr_wr_index_q;
    logic [31:0] mtrr_wr_data_q;

    assign perfevtsel0 = perfevtsel_q[0];
    assign perfevtsel1 = perfevtsel_q[1];
    assign dr0 = dr_q[0];
    assign dr1 = dr_q[1];
    assign dr2 = dr_q[2];
    assign dr3 = dr_q[3];
    assign dr6 = dr6_q;
    assign dr7 = dr7_q;
    assign debugctl_btf = debugctl_q[1];
    assign altdr6_bt_armed = altdr6_bt_armed_q;
    assign sasz_override_pending = sasz_override_pending_q;
    assign sasz_override_stack32 = sasz_override_stack32_q;
    assign itlb_cmd_armed = itlb_cmd_armed_q;
    assign itlb_inv_valid = itlb_inv_valid_q;
    assign itlb_inv_cmd   = itlb_inv_cmd_q;
    assign cache_maint_valid = cache_maint_valid_q;
    assign cache_maint_wb    = cache_maint_wb_q;
    assign mtrr_wr_valid     = mtrr_wr_valid_q;
    assign mtrr_wr_index     = mtrr_wr_index_q;
    assign mtrr_wr_data      = mtrr_wr_data_q;

    // 1R1W distributed RAM for storage-only CRBUS registers (MTRRs, SCP0..15,
    // DR0..3/6/7, APIC_BASE, BIOS_SIGN, PERFEVTSEL0/1, FP_CW, ICECTL, etc.).
    // crbus_valid_q resets to zero so unwritten slots return architectural defaults.
    (* ram_style = "distributed" *) logic [31:0] crbus_ram[128];
    logic [127:0] crbus_valid_q;
    logic         ram_r_hit, ram_w_hit, ram_we;
    logic [6:0]   ram_r_slot, ram_w_slot;
    logic [31:0]  ram_r_default, ram_r_raw, ram_w_unused_def, ram_w_data;

    // MSRPLA translation state (188h query -> 189h descriptor / mask-byte reply).
    // Encode the 6 architectural 64-bit MSR write masks into a 3-bit ID (`msr_mask_id_q`)
    // instead of storing 64 FFs + a 64-to-8 byte barrel mux.
    logic        msr_query_posted_q, msr_query_replied_q, msr_query_write_q, msr_mask_query_q;
    logic [27:0] msr_query_index_q;
    logic [2:0]  msr_mask_byte_q, msr_mask_id_q;
    logic [31:0] msr_query_reply_q;

    // 33/83: map storage-only 9-bit CRBUS index to 128-entry LUTRAM slot, reset default and masked write value.
    function automatic void map_crbus_ram(
        input  logic [8:0]  idx,
        input  logic [31:0] wdata,
        output logic        hit,
        output logic [6:0]  slot,
        output logic [31:0] def_val,
        output logic [31:0] masked_wdata
    );
        hit = 1'b1;
        slot = 7'd0;
        def_val = 32'd0;
        masked_wdata = wdata;
        if (idx <= CREG_MTRR_PHYS_LAST) begin
            slot = {2'b00, idx[4:0]};
        end else if (idx >= CREG_MTRR_FIX16K_FIRST && idx <= CREG_MTRR_FIX16K_LAST) begin
            slot = 7'd32 + 7'(idx - CREG_MTRR_FIX16K_FIRST);
        end else if (idx >= CREG_MTRR_FIX4K_FIRST && idx <= CREG_MTRR_FIX4K_LAST) begin
            slot = 7'd36 + 7'(idx - CREG_MTRR_FIX4K_FIRST);
        end else if (idx >= CREG_SCP0 && idx <= CREG_SCP15) begin
            slot = 7'd52 + {3'd0, idx[3:0]};
        end else begin
            case (idx)
                CREG_EBL_POWERON:       slot = 7'd72;
                CREG_APIC_BASE_LOW:     begin slot = 7'd73; def_val = 32'hfee0_0900; end
                CREG_APIC_BASE_HIGH:    slot = 7'd74;
                CREG_A20MASK:           begin slot = 7'd76; def_val = 32'h0000_0020; end
                CREG_MTRR_FIX64K_LOW:   slot = 7'd77;
                CREG_MTRR_FIX64K_HIGH:  slot = 7'd78;
                CREG_MTRR_DEFTYPE_LOW:  slot = 7'd79;
                CREG_MTRR_DEFTYPE_HIGH: slot = 7'd80;
                CREG_BIOS_SIGN_LOW:     slot = 7'd81;
                CREG_BIOS_SIGN_HIGH:    slot = 7'd82;
                CREG_054:               slot = 7'd83;
                CREG_156:               begin slot = 7'd84; def_val = 32'h8000_0000; end
                CREG_MCG_STATUS:        begin slot = 7'd85; masked_wdata = wdata & 32'h7; end
                CREG_PERFEVTSEL0:       begin slot = 7'd87; masked_wdata = wdata & 32'hffdf_ffff; end
                CREG_PERFEVTSEL1:       begin slot = 7'd88; masked_wdata = wdata & 32'hff9f_ffff; end
                CREG_ICECTL:            slot = 7'd90;
                CREG_BKUPTMPDR6:        begin slot = 7'd91; def_val = DR6_FIXED_ONES; end
                default:                hit = 1'b0;
            endcase
        end
    endfunction

    // Architectural P6 MSR numbers indexed by MSRPLA (Intel SDM Vol. 4).
    localparam logic [11:0] MSR_P5_MC_ADDR          = 12'h000,
                            MSR_P5_MC_TYPE          = 12'h001,
                            MSR_IA32_TSC            = 12'h010,
                            MSR_IA32_APIC_BASE      = 12'h01b,
                            MSR_EBL_CR_POWERON      = 12'h02a,
                            MSR_IA32_BIOS_UPDT_TRIG = 12'h079,
                            MSR_IA32_BIOS_SIGN_ID   = 12'h08b,
                            MSR_PMC0                = 12'h0c1,
                            MSR_PMC1                = 12'h0c2,
                            MSR_IA32_MTRRCAP        = 12'h0fe,
                            MSR_IA32_MCG_CAP        = 12'h179,
                            MSR_IA32_MCG_STATUS     = 12'h17a,
                            MSR_IA32_MCG_CTL        = 12'h17b,
                            MSR_PERFEVTSEL0         = 12'h186,
                            MSR_PERFEVTSEL1         = 12'h187,
                            MSR_DEBUGCTLMSR         = 12'h1d9,
                            MSR_MTRR_PHYS_FIRST     = 12'h200,
                            MSR_MTRR_PHYS_LAST      = 12'h20f,
                            MSR_MTRR_FIX64K_00000   = 12'h250,
                            MSR_MTRR_FIX16K_80000   = 12'h258,
                            MSR_MTRR_FIX16K_A0000   = 12'h259,
                            MSR_MTRR_FIX4K_FIRST    = 12'h268,
                            MSR_MTRR_FIX4K_LAST     = 12'h26f,
                            MSR_IA32_MTRR_DEF_TYPE  = 12'h2ff,
                            MSR_MC_BANK_FIRST       = 12'h400,
                            MSR_MC_BANK_LAST        = 12'h413;
    localparam logic [31:0] MSRPLA_UNIMPLEMENTED    = 32'h0002_0000;

    // 33: combinational MSRPLA descriptor lookup for (index << 4) | (write << 3).
    function automatic void lookup_msrpla(
        input  logic [27:0] idx,
        input  logic        is_write,
        output logic [31:0] desc,
        output logic [2:0]  mask_id
    );
        logic [11:0] low12;
        low12   = idx[11:0];
        desc    = MSRPLA_UNIMPLEMENTED;
        mask_id = 3'd0;
        if (idx >= 28'h1000 && idx <= 28'h1007) begin
            case (idx[2:0])
                3'd0: desc = 32'h0004_43f0;
                3'd1: desc = 32'h0004_43ff;
                3'd2: desc = 32'h0004_43f0;
                3'd3: desc = 32'h0004_43ff;
                3'd4: desc = 32'h0005_79f0;
                3'd5: desc = 32'h0004_42ff;
                3'd6: desc = 32'h0005_77f0;
                default: desc = 32'h0004_40ff;
            endcase
        end else if (idx[27:12] == 16'd0) begin
            case (low12)
                MSR_P5_MC_ADDR, MSR_P5_MC_TYPE: desc = 32'h0004_0000;
                MSR_IA32_TSC:            desc = is_write ? 32'h0000_0000 : 32'h0015_60f0;
                MSR_IA32_APIC_BASE:      begin desc = 32'h0034_00ff; mask_id = 3'd1; end
                MSR_EBL_CR_POWERON:      desc = 32'h0004_0000;
                MSR_IA32_BIOS_UPDT_TRIG: desc = 32'h0000_00f8;
                MSR_IA32_BIOS_SIGN_ID:   desc = 32'h0014_00ff;
                MSR_PMC0:                desc = 32'h0014_00ff;
                MSR_PMC1:                desc = 32'h0014_00f8;
                MSR_IA32_MTRRCAP:        desc = is_write ? 32'h0000_0001 : 32'h0004_7a01;
                MSR_IA32_MCG_CAP:        desc = is_write ? 32'h0000_0000 : 32'h0004_0000;
                MSR_IA32_MCG_STATUS:     desc = 32'h0004_0001;
                MSR_IA32_MCG_CTL:        desc = 32'h0004_0000;
                MSR_PERFEVTSEL0:         desc = 32'h0004_00f0;
                MSR_PERFEVTSEL1:         desc = 32'h0004_00ff;
                MSR_DEBUGCTLMSR:         desc = 32'h0004_00ff;
                MSR_IA32_MTRR_DEF_TYPE: begin
                    desc    = is_write ? 32'h003d_00f8 : 32'h0005_ff08;
                    mask_id = 3'd2;
                end
                default: begin
                    if (low12 >= MSR_MTRR_PHYS_FIRST && low12 <= MSR_MTRR_PHYS_LAST) begin
                        desc    = low12[0] ? 32'h003c_00ff : 32'h003c_00f8;
                        mask_id = low12[0] ? 3'd3 : 3'd4;
                    end else if (low12 == MSR_MTRR_FIX64K_00000 ||
                                 (low12 >= MSR_MTRR_FIX16K_80000 && low12 <= MSR_MTRR_FIX16K_A0000) ||
                                 (low12 >= MSR_MTRR_FIX4K_FIRST && low12 <= MSR_MTRR_FIX4K_LAST)) begin
                        desc    = 32'h003c_00f8;
                        mask_id = 3'd5;
                    end else if (low12 >= MSR_MC_BANK_FIRST && low12 <= MSR_MC_BANK_LAST) begin
                        desc    = 32'h0004_0000;
                    end
                end
            endcase
        end
    endfunction

    // 33: decode 8-bit mask byte from 3-bit `msr_mask_id_q` + `msr_mask_byte_q`.
    function automatic logic [7:0] decode_msr_mask_byte(
        input logic [2:0] mask_id,
        input logic [2:0] byte_idx
    );
        logic [63:0] m64;
        case (mask_id)
            3'd1:    m64 = 64'hffff_fff0_0000_06ff;
            3'd2:    m64 = 64'hffff_ffff_ffff_f3f8;
            3'd3:    m64 = 64'hffff_fff0_0000_07ff;
            3'd4:    m64 = 64'hffff_fff0_0000_0ff8;
            3'd5:    m64 = 64'hf8f8_f8f8_f8f8_f8f8;
            default: m64 = 64'd0;
        endcase
        return m64[byte_idx * 8 +: 8];
    endfunction

    // 33: decode CRBUS read slot before asynchronous LUTRAM read.
    always_comb begin
        logic [31:0] r_unused_w;
        map_crbus_ram(read_index, 32'd0, ram_r_hit, ram_r_slot, ram_r_default, r_unused_w);
    end
    assign ram_r_raw = crbus_ram[ram_r_slot];

    // 33: select CRBUS read data and support status for MOVEFROMCREG.
    always_comb begin
        read_data = 32'd0;
        read_supported = 1'b1;
        if (ram_r_hit) begin
            read_data = crbus_valid_q[ram_r_slot] ? ram_r_raw : ram_r_default;
            if (read_index == CREG_A20MASK && !a20_enable)
                read_data = read_data & ~32'h0000_0020;
            if (read_index == CREG_BKUPTMPDR6 && (single_step || dr7_q[7:0] != 8'd0))
                read_data = read_data | 32'h0000_0004;
        end else begin
            case (read_index)
                CREG_022:               read_data = 32'h0000_0020; // System poll ready bit (bit 5)
                CREG_DR0:               read_data = dr_q[0];
                CREG_DR1:               read_data = dr_q[1];
                CREG_DR2:               read_data = dr_q[2];
                CREG_DR3:               read_data = dr_q[3];
                CREG_DR7:               read_data = dr7_q;
                CREG_04E, CREG_04F:     read_data = 32'd0;
                CREG_CR3:               read_data = cr3;
                CREG_CR0:               read_data = cr0;
                CREG_CPL:               read_data = {30'd0, cpl};
                CREG_105, CREG_106, CREG_109: read_data = 32'd0;
                CREG_CACHE_CONFIG:      read_data = (L2_KIB >= 512) ? 32'h0804_0c43 : 32'h0604_0a42;
                CREG_FP_CONFIG_130:     read_data = fp_cfg_130;
                CREG_FP_DP_134:         read_data = fp_fdp_linear;
                CREG_14F:               read_data = 32'd0;
                CREG_154, CREG_159, CREG_15B: read_data = 32'd0;
                CREG_CACHE_L2_SHIFT:    read_data = 32'd2;
                CREG_173, CREG_177:     read_data = 32'd0;
                CREG_MTRRCAP:           read_data = 32'h0000_0508;
                CREG_MCG_CAP:           read_data = 32'h0000_0105;
                CREG_CR2:               read_data = cr2;
                CREG_CR4:               read_data = cr4;
                CREG_DR6:               read_data = dr6_q;
                CREG_TSC_LOW:           read_data = tsc[31:0];
                CREG_TSC_HIGH: begin
                    read_data = high_snapshot;
                    read_supported = snapshot_valid;
                end
                CREG_PMC0_LOW:          read_data = pmc[0][31:0];
                CREG_PMC0_HIGH:         read_data = {{24{pmc[0][39]}}, pmc[0][39:32]};
                CREG_PMC1_LOW:          read_data = pmc[1][31:0];
                CREG_PMC1_HIGH:         read_data = {{24{pmc[1][39]}}, pmc[1][39:32]};
                CREG_MSRPLA_DATA: begin
                    read_supported = msr_query_posted_q;
                    if (msr_mask_query_q)
                        read_data = {24'd0, decode_msr_mask_byte(msr_mask_id_q, msr_mask_byte_q)};
                    else
                        read_data = msr_query_reply_q;
                end
                CREG_DEBUGCTL_SHIFTED:  read_data = {21'd0, debugctl_q, 1'b0};
                CREG_18B:               read_data = 32'd0;
                CREG_STEPPING:          read_data = 32'h0000_0619;
                CREG_FP_VALID_PHYS:     read_data = {24'd0, fp_arch_occ};
                CREG_1BE:               read_data = 32'd0;
                CREG_FP_OPCODE_1CA:     read_data = {16'd0, 5'h1f, fp_fop};
                CREG_FP_DP_CMD_1CB:     read_data = fp_dp_invalid ? 32'h0000_ff3f : 32'h0000_ff1f;
                CREG_1CD:               read_data = 32'd0;
                CREG_1CE:               read_data = altdr6_q;
                CREG_1CF:               read_data = 32'd0;
                CREG_1D2:               read_data = 32'd0;
                CREG_FP_CONTROL_WORD:   read_data = {16'd0, fp_fcw};
                CREG_DEBUGCTL:          read_data = {22'd0, debugctl_q};
                default:                read_supported = 1'b0;
            endcase
        end
    end

    // 33/83: decode CRBUS LUTRAM write port and validate MOVETOCREG selector.
    always_comb begin
        map_crbus_ram(write_index, write_data, ram_w_hit, ram_w_slot, ram_w_unused_def, ram_w_data);
        ram_we = reset_n && write_accept && ram_w_hit;
        write_supported = 1'b1;
        if (!ram_w_hit) begin
            case (write_index)
                CREG_DR0, CREG_DR1, CREG_DR2, CREG_DR3, CREG_DR6, CREG_DR7,
                CREG_022, CREG_04E, CREG_04F, CREG_CR3, CREG_CR0, CREG_CPL,
                CREG_105, CREG_106, CREG_109,
                CREG_14F, CREG_FP_CONFIG_130, CREG_FP_DP_134, CREG_IFU_CACHE_CMD, CREG_154, CREG_159, CREG_15B, CREG_173, CREG_177,
                CREG_CR2, CREG_CR4,
                CREG_TSC_LOW, CREG_TSC_HIGH,
                CREG_PMC0_LOW, CREG_PMC0_HIGH, CREG_PMC1_LOW, CREG_PMC1_HIGH,
                CREG_MSRPLA_ADDR, CREG_DEBUGCTL_SHIFTED, CREG_18B,
                CREG_FP_VALID_PHYS, CREG_1BE, CREG_FP_OPCODE_1CA, CREG_FP_DP_CMD_1CB,
                CREG_1CD, CREG_1CE, CREG_1CF, CREG_1D2, CREG_FP_CONTROL_WORD,
                CREG_DEBUGCTL:
                    write_supported = 1'b1;
                default:
                    write_supported = 1'b0;
            endcase
        end
    end

    assign cr0_write_valid = write_accept && write_index == CREG_CR0;
    assign cr0_write_data  = (write_data & 32'he005_003f) | 32'h0000_0010;
    assign fp_fcw_we       = write_accept && write_index == CREG_FP_CONTROL_WORD;
    assign fp_fcw_wdata    = write_data[15:0];
    assign fp_1a3_we       = write_accept && write_index == CREG_FP_VALID_PHYS;
    assign fp_1a3_wdata    = write_data[15:0];
    assign fp_1ca_we       = write_accept && write_index == CREG_FP_OPCODE_1CA;
    assign fp_1ca_wdata    = write_data[10:0];
    assign fp_1cb_we       = write_accept && write_index == CREG_FP_DP_CMD_1CB;
    assign fp_1cb_wdata    = write_data;
    assign fp_130_we       = write_accept && write_index == CREG_FP_CONFIG_130;
    assign fp_130_wdata    = write_data;
    assign fp_134_we       = write_accept && write_index == CREG_FP_DP_134;
    assign fp_134_wdata    = write_data;

    // 83: single-port synchronous write into CRBUS LUTRAM.
    always_ff @(posedge clk) begin
        if (ram_we)
            crbus_ram[ram_w_slot] <= ram_w_data;
    end

    // 83: commit CRBUS valid bitmap, TSC, PMCs, CR2/3/4 and MSRPLA state updates.
`ifdef Z86_SIM_ARCH_LOAD
    // Simulation-only CR2/CR3/CR4/DR6/DR7 load for z86_pc portable snapshots.
    int unsigned sim_cr_req = 0, sim_cr_ack = 0;
    wire         sim_cr_pending = sim_cr_req != sim_cr_ack;
    logic [31:0] sim_cr2 = 32'd0, sim_cr3 = 32'd0, sim_cr4 = 32'd0;
    logic [31:0] sim_dr6 = DR6_FIXED_ONES, sim_dr7 = DR7_FIXED_ONES;
    export "DPI-C" task z86_sim_cr_load;
    task z86_sim_cr_load(input int unsigned v_cr2, v_cr3, v_cr4, v_dr6, v_dr7);
        sim_cr2 = v_cr2;
        sim_cr3 = v_cr3;
        sim_cr4 = v_cr4;
        sim_dr6 = v_dr6;
        sim_dr7 = v_dr7;
        sim_cr_req++;
    endtask
`endif
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            tsc <= RESET_TSC;
            high_snapshot <= 32'd0;
            snapshot_valid <= 1'b0;
            pmc[0] <= 40'd0;
            pmc[1] <= 40'd0;
            perfevtsel_q[0] <= 32'd0;
            perfevtsel_q[1] <= 32'd0;
            crbus_valid_q <= 128'd0;
            debugctl_q <= 10'd0;
            dr_q[0] <= 32'd0;
            dr_q[1] <= 32'd0;
            dr_q[2] <= 32'd0;
            dr_q[3] <= 32'd0;
            dr6_q <= DR6_FIXED_ONES;
            dr7_q <= DR7_FIXED_ONES;
            altdr6_q <= 32'h0000_0ff0;
            altdr6_bt_armed_q <= 1'b0;
            sasz_override_pending_q <= 1'b0;
            sasz_override_stack32_q <= 1'b0;
            itlb_cmd_armed_q <= 1'b0;
            itlb_inv_valid_q <= 1'b0;
            itlb_cmd_q <= 4'd0;
            itlb_inv_cmd_q <= 4'd0;
            cache_maint_valid_q <= 1'b0;
            cache_maint_wb_q <= 1'b0;
            mtrr_wr_valid_q <= 1'b0;
            mtrr_wr_index_q <= 9'd0;
            mtrr_wr_data_q <= 32'd0;
            cr2 <= 32'd0;
            cr3 <= 32'd0;
            cr4 <= 32'd0;
            msr_query_posted_q <= 1'b0;
            msr_query_replied_q <= 1'b0;
            msr_query_write_q <= 1'b0;
            msr_mask_query_q <= 1'b0;
            msr_query_index_q <= 28'd0;
            msr_mask_byte_q <= 3'd0;
            msr_mask_id_q <= 3'd0;
            msr_query_reply_q <= 32'd0;
        end else begin
            if (write_accept && write_index == CREG_TSC_LOW)
                tsc[31:0] <= write_data;
            else if (write_accept && write_index == CREG_TSC_HIGH)
                tsc[63:32] <= write_data;
            else
                tsc <= tsc + 64'd1;

            if (sasz_sync_consume)
                sasz_override_pending_q <= 1'b0;
            itlb_inv_valid_q <= !clear && sig_cc_accept && itlb_cmd_armed_q;
            cache_maint_valid_q <= !clear && write_accept && (write_index == CREG_IFU_CACHE_CMD) &&
                                   (write_data[1:0] != 2'b00);
            if (!clear && write_accept && (write_index == CREG_IFU_CACHE_CMD) && (write_data[1:0] != 2'b00))
                cache_maint_wb_q <= write_data[1];
            begin
                logic is_mtrr_wr;
                is_mtrr_wr = !clear && write_accept && (
                    (write_index <= CREG_MTRR_PHYS_LAST) ||
                    (write_index == CREG_MTRR_FIX64K_LOW) || (write_index == CREG_MTRR_FIX64K_HIGH) ||
                    (write_index >= CREG_MTRR_FIX16K_FIRST && write_index <= CREG_MTRR_FIX16K_LAST) ||
                    (write_index >= CREG_MTRR_FIX4K_FIRST  && write_index <= CREG_MTRR_FIX4K_LAST)  ||
                    (write_index == CREG_MTRR_DEFTYPE_LOW) || (write_index == CREG_MTRR_DEFTYPE_HIGH));
                mtrr_wr_valid_q <= is_mtrr_wr;
                if (is_mtrr_wr) begin
                    mtrr_wr_index_q <= write_index;
                    mtrr_wr_data_q  <= write_data;
                end
            end
            if (sig_cc_accept && itlb_cmd_armed_q) begin
                itlb_cmd_armed_q <= 1'b0;
                itlb_inv_cmd_q   <= itlb_cmd_q;
            end

            if (clear) begin
                snapshot_valid <= 1'b0;
                sasz_override_pending_q <= 1'b0;
                itlb_cmd_armed_q <= 1'b0;
                msr_query_posted_q <= 1'b0;
                msr_query_replied_q <= 1'b0;
                msr_mask_query_q <= 1'b0;
            end else if (read_accept) begin
                if (read_index == CREG_TSC_LOW) begin
                    high_snapshot <= tsc[63:32];
                    snapshot_valid <= 1'b1;
                end else if (read_index == CREG_TSC_HIGH) begin
                    snapshot_valid <= 1'b0;
                end else if (read_index == CREG_MSRPLA_DATA && msr_query_posted_q) begin
                    if (msr_mask_query_q) msr_mask_query_q <= 1'b0;
                    else msr_query_replied_q <= 1'b1;
                end
            end

            if (!(write_accept && (write_index == CREG_PMC0_LOW || write_index == CREG_PMC0_HIGH)) &&
                pmc_inc0 != 6'd0)
                pmc[0] <= pmc[0] + {34'd0, pmc_inc0};
            if (!(write_accept && (write_index == CREG_PMC1_LOW || write_index == CREG_PMC1_HIGH)) &&
                pmc_inc1 != 6'd0)
                pmc[1] <= pmc[1] + {34'd0, pmc_inc1};

            if (cmd_1ce_accept) begin
                altdr6_q <= 32'h0000_0ff0;
                altdr6_bt_armed_q <= 1'b0;
            end else if (inst_bp_accept) begin
                altdr6_q <= altdr6_q | {28'd0, inst_bp_hits};
            end

            if (hw_db_we) begin
                dr6_q <= (dr6_q & 32'h0000_e000) | DR6_FIXED_ONES | {16'd0, hw_db_conditions};
                dr7_q <= dr7_q & ~32'h0000_2000;
                debugctl_q <= debugctl_q & ~10'h003;
                altdr6_bt_armed_q <= 1'b0;
            end else if (write_accept) begin
                if (write_index != CREG_MSRPLA_ADDR &&
                    ((ram_w_hit && (!msr_query_reply_q[20] || write_index[0])) ||
                     (write_index inside {CREG_DR0, CREG_DR1, CREG_DR2, CREG_DR3,
                                          CREG_DR6, CREG_DR7, CREG_DEBUGCTL,
                                          CREG_TSC_HIGH, CREG_PMC0_HIGH, CREG_PMC1_HIGH}))) begin
                    msr_query_posted_q  <= 1'b0;
                    msr_query_replied_q <= 1'b0;
                    msr_mask_query_q    <= 1'b0;
                end
                if (ram_w_hit) begin
                    crbus_valid_q[ram_w_slot] <= 1'b1;
                    if (write_index == CREG_PERFEVTSEL0)
                        perfevtsel_q[0] <= write_data & 32'hffdf_ffff;
                    if (write_index == CREG_PERFEVTSEL1)
                        perfevtsel_q[1] <= write_data & 32'hff9f_ffff;
                end else begin
                    case (write_index)
                        CREG_DR0:       dr_q[0] <= write_data;
                        CREG_DR1:       dr_q[1] <= write_data;
                        CREG_DR2:       dr_q[2] <= write_data;
                        CREG_DR3:       dr_q[3] <= write_data;
                        CREG_DR6:       dr6_q <= (write_data & DR6_WRITE_MASK) | DR6_FIXED_ONES;
                        CREG_DR7:       dr7_q <= (write_data & DR7_WRITE_MASK) | DR7_FIXED_ONES;
                        CREG_1CE: begin
                            altdr6_q <= write_data;
                            altdr6_bt_armed_q <= write_data[15];
                        end
                        CREG_109: begin
                            sasz_override_pending_q <= 1'b1;
                            sasz_override_stack32_q <= write_data[0];
                        end
                        CREG_154: begin
                            itlb_cmd_q <= write_data[3:0];
                            itlb_cmd_armed_q <= 1'b1;
                        end
                        CREG_CR3:       cr3 <= write_data & 32'hffff_f018;
                        CREG_CR2:       cr2 <= write_data;
                        CREG_CR4:       cr4 <= write_data & CR4_VALID_MASK;
                        CREG_PMC0_LOW: begin
                            pmc[0][31:0]  <= write_data;
                            pmc[0][39:32] <= {8{write_data[31]}};
                        end
                        CREG_PMC0_HIGH: pmc[0][39:32] <= write_data[7:0];
                        CREG_PMC1_LOW: begin
                            pmc[1][31:0]  <= write_data;
                            pmc[1][39:32] <= {8{write_data[31]}};
                        end
                        CREG_PMC1_HIGH: pmc[1][39:32] <= write_data[7:0];
                        CREG_MSRPLA_ADDR: begin
                            if (write_data[3] && msr_query_replied_q && msr_query_write_q &&
                                msr_query_reply_q[21] && write_data[31:4] == msr_query_index_q) begin
                                msr_mask_query_q <= 1'b1;
                                msr_mask_byte_q  <= write_data[2:0];
                                msr_query_posted_q <= 1'b1;
                            end else begin
                                logic [31:0] q_desc;
                                logic [2:0]  q_mask_id;
                                lookup_msrpla(write_data[31:4], write_data[3], q_desc, q_mask_id);
                                msr_query_index_q   <= write_data[31:4];
                                msr_query_write_q   <= write_data[3];
                                msr_query_reply_q   <= q_desc;
                                msr_mask_id_q       <= q_mask_id;
                                msr_mask_query_q    <= 1'b0;
                                msr_query_replied_q <= 1'b0;
                                msr_query_posted_q  <= 1'b1;
                            end
                        end
                        CREG_DEBUGCTL:  debugctl_q <= write_data[9:0];
                        default: ;
                    endcase
                end
            end
            if (hw_cr2_we)
                cr2 <= hw_cr2_data;
`ifdef Z86_SIM_ARCH_LOAD
            if (sim_cr_pending) begin
                cr2   <= sim_cr2;
                cr3   <= sim_cr3;
                cr4   <= sim_cr4 & CR4_VALID_MASK;
                dr6_q <= (sim_dr6 & DR6_WRITE_MASK) | DR6_FIXED_ONES;
                dr7_q <= (sim_dr7 & DR7_WRITE_MASK) | DR7_FIXED_ONES;
                sim_cr_ack <= sim_cr_req;
            end
`endif
        end
    end
endmodule
