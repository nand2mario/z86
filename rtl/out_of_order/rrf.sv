// Retirement Register File: committed logical values and instruction-boundary
// architectural snapshots. Only retirement writes this file; speculative producers
// write the ROB. WRITE_LANES ordered writes apply oldest-first; younger wins WAW.
// C7 §7.5.1.1, US5627985 Figs. 4/6 and US5721855 Fig. 16: retirement owns RRF;
// z86 retains private microcode values and an explicit architectural snapshot.
// Full-word temporary banks use FPGA LUTRAM with a latest-writer selector;
// partial GPR writes and architectural publication retain per-byte registers.
module rrf
    import z86_pkg::*;
#(
    parameter int READ_LANES = 1,
    parameter int WRITE_LANES = 1,
    parameter bit USE_WRITE_FP_SLOT = 1'b0
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        init_valid,
    input  logic [31:0] init_gpr[8],
    input  logic [31:0] init_flags,

    input  logic [5:0]    read_a[READ_LANES],
    input  logic [5:0]    read_b[READ_LANES],
    input  logic [31:0]   macro_pc[READ_LANES],
    input  logic [4:0]    macro_length[READ_LANES],
    output logic [63:0]   data_a[READ_LANES],
    output logic [63:0]   data_b[READ_LANES],
    output fp_hi22_t      data_a_fp[READ_LANES],
    output fp_hi22_t      data_b_fp[READ_LANES],
    output logic [31:0]   flags,
    output local_flags_t  local_flags_a[READ_LANES],
    output count_packet_t count_packet_a[READ_LANES],

    input  logic [WRITE_LANES-1:0] write_valid,
    input  logic [5:0]             write_register[WRITE_LANES],
    input  logic [2:0]             write_fp_slot[WRITE_LANES],
    input  logic [63:0]            write_data[WRITE_LANES],
    input  fp_hi22_t               write_fp_hi[WRITE_LANES],
    input  extraction_t            write_lane[WRITE_LANES],
    input  local_flags_t           write_local_flags[WRITE_LANES],
    input  count_packet_t          write_count_packet[WRITE_LANES],
    input  logic [3:0]             arch_fcc = 4'd0,
    input  logic [15:0]            arch_fsw = 16'd0,
    input  logic [31:0]            arch_fip = 32'd0,
    output logic [1:0]             fp_slot_class[8],

    input  logic [WRITE_LANES-1:0] flags_valid,
    input  logic [31:0]            flags_mask[WRITE_LANES],
    input  logic [31:0]            flags_data[WRITE_LANES],
    input  logic                   system_flags_write,
    output logic                   system_flags_written,

    input  logic        publish,
    input  logic        macro_end,
    input  logic        fl3_checkpoint,
    input  logic [1:0]  fl3_lane = 2'd0,
    input  macro_descriptor_t checkpoint_macro,
    input  logic        publish_older,
    input  logic        publish_older1 = 1'b0,
    input  logic        span_macro = 1'b0,
    input  logic        macro0_ends_at_lane1 = 1'b0,
    input  logic        discard,
    input  logic        assist_request,
    input  logic        fp_assist_seed = 1'b0,
    input  logic [31:0] fp_assist_r21_lo = 32'd0,
    input  logic [16:0] fp_assist_r21_exp17 = 17'd0,
    input  logic [63:0] fp_assist_r23_data = 64'd0,
    input  fp_hi22_t    fp_assist_r23_fp = '0,
    input  local_flags_t fp_assist_r23_lflags = '0,
    input  logic        fault_uip_valid,
    input  logic [15:0] fault_uip,
    input  logic        restore_repeat_flags,
    input  logic [31:0] repeat_flags,
    input  logic        native_event_seed,
    input  logic        native_event_pe_mode,
    input  logic [7:0]  native_event_vector,
    input  logic [31:0] native_event_saved_ip,
    input  logic        native_event_fault,
    input  logic [15:0] native_event_error,
    input  logic        native_event_has_error,
    input  logic        task_commit_edge,
    output logic        next_tf,
    output logic [31:0] current_ecx,
    output logic        tmp2_zf,
    output logic [7:0]  gpr_hi24_zero,
    output logic [7:0]  gpr_hi16_zero,
    output logic [3:0]  gpr_hi8_zero,
    output logic [31:0] rrf_working_gpr[8],
    output logic [31:0] architectural_gpr[8],
    output logic [31:0] architectural_flags,
    output logic [31:0] prefix_gpr[8],
    output logic [31:0] prefix_flags,
    output logic [31:0] prefix1_gpr[8],
    output logic [31:0] prefix1_flags
);
    logic [31:0] values_q[8], values_d[8];
`ifndef SYNTHESIS
    logic [31:0] lane0_values[8], lane1_values[8], prefix_values[8];
`endif
    logic [7:0]  gpr_hi24_zero_q, gpr_hi16_zero_q;
    logic [3:0]  gpr_hi8_zero_q;
    // 21H: pre-registered upper-zero flags and working values of committed GPRs for partial-reg elision.
    assign rrf_working_gpr = values_q;
    assign gpr_hi24_zero   = gpr_hi24_zero_q;
    assign gpr_hi16_zero   = gpr_hi16_zero_q;
    assign gpr_hi8_zero    = gpr_hi8_zero_q;
    local_flags_t gpr_local_flags_q[8], gpr_local_flags_d[8];
    logic [31:0] flags_q, flags_d, published_flags_d;
`ifndef SYNTHESIS
    logic [31:0] lane0_flags, lane1_flags, prefix_flags_d;
`endif
    logic [15:0] event_uip_q;
    localparam int TEMP_COUNT = NLOG - 8;
    localparam int TEMP_INDEX_BITS = $clog2(TEMP_COUNT);
    localparam int TEMP_WRITER_BITS = WRITE_LANES > 1 ? $clog2(WRITE_LANES) : 1;
    typedef struct packed {
        logic [63:0] data;
        local_flags_t local_flags;
        count_packet_t count_packet;
    } temporary_t;
    typedef struct packed {
        local_flags_t local_flags;
        count_packet_t count_packet;
    } temp_meta_t;
    logic [63:0] temp_a_data[READ_LANES][WRITE_LANES], temp_b_data[READ_LANES][WRITE_LANES];
    temp_meta_t  temp_a_meta[READ_LANES][WRITE_LANES];
    fp_hi22_t temp_a_fp[READ_LANES][WRITE_LANES], temp_b_fp[READ_LANES][WRITE_LANES];
    temporary_t tmp8_packet_q;
    logic [5:0] tmp2_lflags_q;
    logic [31:0] tmp4_low_q;
    logic assist_seed_tmpe, rf_written_one_q, rf_written_one_now;
    logic [TEMP_COUNT-1:0] temp_valid_q;
    logic [TEMP_WRITER_BITS-1:0] temp_writer_q[TEMP_COUNT];
    logic [1:0] fp_slot_class_q[8];
    assign fp_slot_class = fp_slot_class_q;
`ifndef SYNTHESIS
    // synthesis translate_off
    logic [63:0] sim_bank_data[WRITE_LANES][8];
    fp_hi22_t    sim_bank_fp[WRITE_LANES][8];
    logic [63:0] sim_fp_data[8];
    fp_hi22_t    sim_fp_hi[8];
    for (genvar fp_i = 0; fp_i < 8; fp_i++) begin : sim_fp_views
        assign sim_fp_data[fp_i] = temp_valid_q[24 + fp_i] ? sim_bank_data[temp_writer_q[24 + fp_i]][fp_i] : 64'd0;
        assign sim_fp_hi[fp_i]   = temp_valid_q[24 + fp_i] ? sim_bank_fp[temp_writer_q[24 + fp_i]][fp_i]   : '0;
    end
    // synthesis translate_on
`endif
    logic        event_seed_active_q, event_seed_fault_q, event_seed_pe_q;
    logic [7:0]  event_seed_vector_q;
    logic [31:0] event_seed_saved_ip_q, event_seed_tmp6_q, event_seed_flags_q;
    logic        fp_assist_active_q;
    logic [31:0] fp_assist_r21_lo_q;
    logic [16:0] fp_assist_r21_exp17_q;
    logic [63:0] fp_assist_r23_data_q;
    fp_hi22_t    fp_assist_r23_fp_q;
    local_flags_t fp_assist_r23_lflags_q;

    // 93: the supported fast-string assist supplies its saved TMP8 link to
    // TMPE explicitly. Reporting microaddresses never select state changes.
    assign assist_seed_tmpe = assist_request && !discard;

    // 93: private SystemFlags generation within one macro. E87's U2.00
    // snapshot is qualified before a write, including idempotent writes.
    // Checkpoints/assists retain the generation; EOM/discard ends its lifetime.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || discard || macro_end)
            system_flags_written <= 0;
        else if (system_flags_write)
            system_flags_written <= 1;
    end

    // 93: each retirement lane owns one physical write port. Full-packet
    // temporary writes replace both packets; TMP0..TMPB (8..19) and MACRO_LEN (24)
    // store 64-bit packets while 32-bit cells zero-extend above bit 31.
`ifdef Z86_SIM_ARCH_LOAD
    // Simulation-only x87 physical register load for z86_pc portable snapshots.
    int unsigned sim_fp_req = 0, sim_fp_ack = 0;
    wire         sim_fp_pending = sim_fp_req != sim_fp_ack;
    logic [7:0]  sim_fp_valid_v = 8'd0;
    logic [63:0] sim_fp_data_v[8] = '{default: 64'd0};
    fp_hi22_t    sim_fp_hi_v[8] = '{default: '0};
    export "DPI-C" task z86_sim_fp_reg_clear;
    task z86_sim_fp_reg_clear();
        sim_fp_valid_v = 8'd0;
    endtask
    export "DPI-C" task z86_sim_fp_reg_load;
    task z86_sim_fp_reg_load(input int unsigned phys_idx, valid_bit, sig_lo, sig_hi, sign_exp_16);
        logic [63:0] sig64;
        logic [14:0] e15;
        logic [16:0] e17;
        if (phys_idx < 8) begin
            sig64 = {sig_hi, sig_lo};
            e15   = sign_exp_16[14:0];
            e17   = (e15 == 15'd0) ? 17'd0 :
                    (e15 == 15'h7fff) ? 17'h1ffff :
                    (17'h0c000 + {2'd0, e15});
            sim_fp_valid_v[phys_idx[2:0]] = valid_bit[0];
            sim_fp_data_v[phys_idx[2:0]]  = {sig64[60:0], 3'b000};
            sim_fp_hi_v[phys_idx[2:0]]    = '{sign: sign_exp_16[15], exp17: e17, dtype: {1'b0, sig64[63:61]}};
        end
    endtask
    export "DPI-C" task z86_sim_fp_reg_commit;
    task z86_sim_fp_reg_commit();
        sim_fp_req++;
    endtask
`endif
    for (genvar writer = 0; writer < WRITE_LANES; writer++) begin : temporary_banks
        // Split 64-bit data (6 read ports: A+B) from 20-bit local_flags/count_packet
        // metadata (3 read ports: A only), saving 20b x 3 ports x 3 banks of LUTRAM.
        (* ram_style = "distributed" *) logic [63:0]                   words_data[TEMP_COUNT];
        (* ram_style = "distributed" *) logic [$bits(temp_meta_t)-1:0] words_meta[TEMP_COUNT];
        (* ram_style = "distributed" *) logic [$bits(fp_hi22_t)-1:0]   words_fp[TEMP_COUNT];
        logic bank_we;
        logic [TEMP_INDEX_BITS-1:0] bank_waddr;
        temporary_t bank_wdata;
        fp_hi22_t   bank_wfp;
        // 93: mux single write address and packet per lane so each bank infers RAM.
        // Keep FP slot remapping local to the temp/FP bank so fp_rat never enters GPR write decode.
        always_comb begin
            bank_we = 1'b0;
            bank_waddr = (USE_WRITE_FP_SLOT && is_fp_phys_reg(write_register[writer])) ?
                TEMP_INDEX_BITS'(6'(REG_FST0 - 6'd8) + {3'd0, write_fp_slot[writer]}) :
                TEMP_INDEX_BITS'(write_register[writer] - 6'd8);
            bank_wdata = temporary_t'{
                !is_packet_cell(write_register[writer]) ?
                    {32'd0, write_data[writer][31:0]} : write_data[writer],
                write_local_flags[writer],
                write_count_packet[writer]
            };
            bank_wfp = is_packet_cell(write_register[writer]) ? write_fp_hi[writer] : fp_hi22_t'('0);
            if (reset_n && !init_valid && !discard) begin
                if (assist_seed_tmpe && writer == 0) begin
                    bank_we = 1'b1;
                    bank_waddr = TEMP_INDEX_BITS'(6'd22 - 6'd8);
                    bank_wdata = temp_valid_q[TEMP_INDEX_BITS'(6'd16 - 6'd8)] ? tmp8_packet_q : '0;
                    bank_wfp = '0;
                end else if (write_valid[writer] &&
                    write_register[writer] >= 6'd8 && int'(write_register[writer]) < NLOG) begin
                    bank_we = 1'b1;
                end
            end
        end
        // 93: write retiring temporary/FP packet into this lane's LUTRAM bank.
        always_ff @(posedge clk) begin
`ifdef Z86_SIM_ARCH_LOAD
            if (writer == 0 && reset_n && init_valid && sim_fp_pending) begin
                for (int fp_i = 0; fp_i < 8; fp_i++) begin
                    words_data[24 + fp_i] <= sim_fp_data_v[fp_i];
                    words_meta[24 + fp_i] <= '0;
                    words_fp[24 + fp_i]   <= sim_fp_hi_v[fp_i];
                end
            end else
`endif
            if (bank_we) begin
                words_data[bank_waddr] <= bank_wdata.data;
                words_meta[bank_waddr] <= temp_meta_t'{bank_wdata.local_flags, bank_wdata.count_packet};
                words_fp[bank_waddr]   <= bank_wfp;
            end
        end
        for (genvar port_index = 0; port_index < READ_LANES; port_index++) begin : ports
            assign temp_a_data[port_index][writer] =
                words_data[TEMP_INDEX_BITS'(read_a[port_index] - 6'd8)];
            assign temp_b_data[port_index][writer] =
                words_data[TEMP_INDEX_BITS'(read_b[port_index] - 6'd8)];
            assign temp_a_meta[port_index][writer] =
                temp_meta_t'(words_meta[TEMP_INDEX_BITS'(read_a[port_index] - 6'd8)]);
            assign temp_a_fp[port_index][writer] =
                fp_hi22_t'(words_fp[TEMP_INDEX_BITS'(read_a[port_index] - 6'd8)]);
            assign temp_b_fp[port_index][writer] =
                fp_hi22_t'(words_fp[TEMP_INDEX_BITS'(read_b[port_index] - 6'd8)]);
        end
`ifndef SYNTHESIS
        // synthesis translate_off
        for (genvar fp_i = 0; fp_i < 8; fp_i++) begin : sim_fp_bank_out
            assign sim_bank_data[writer][fp_i] = words_data[24 + fp_i];
            assign sim_bank_fp[writer][fp_i]   = fp_hi22_t'(words_fp[24 + fp_i]);
        end
        // synthesis translate_on
`endif
    end

    logic [TEMP_COUNT-1:0] temp_valid_set, temp_valid_clr;
    logic [TEMP_WRITER_BITS-1:0] temp_writer_d[TEMP_COUNT];

    // 93: compute full-vector temporary validity masks and next writer bank
    // selectors in combinational logic (avoids mixing dynamic and constant bit
    // selects on `temp_valid_q` inside `always_ff`, which Vivado 2024.2 miscompiles
    // when WRITE_LANES == 1 by constant-folding cleared indices to 0).
    always_comb begin : temp_valid_next_masks
        logic [TEMP_INDEX_BITS-1:0] wr_tidx;
        logic [2:0] wr_fp_slot;
        temp_valid_set = '0;
        temp_valid_clr = '0;
        temp_writer_d  = temp_writer_q;
        wr_tidx        = '0;
        wr_fp_slot     = 3'd0;
        for (int lane = 0; lane < WRITE_LANES; lane++) begin
            if (write_valid[lane] && write_register[lane] >= 6'd8 &&
                int'(write_register[lane]) < NLOG) begin
                wr_fp_slot = USE_WRITE_FP_SLOT ? write_fp_slot[lane] : write_register[lane][2:0];
                wr_tidx = (USE_WRITE_FP_SLOT && is_fp_phys_reg(write_register[lane])) ?
                    TEMP_INDEX_BITS'(6'(REG_FST0 - 6'd8) + {3'd0, wr_fp_slot}) :
                    TEMP_INDEX_BITS'(write_register[lane] - 6'd8);
                temp_valid_set |= (TEMP_COUNT'(1) << wr_tidx);
                if (WRITE_LANES > 1)
                    temp_writer_d[wr_tidx] = TEMP_WRITER_BITS'(lane);
            end
        end
        if (assist_seed_tmpe) begin
            temp_valid_set[TEMP_INDEX_BITS'(6'd22 - 6'd8)] = 1'b1;
            temp_writer_d[TEMP_INDEX_BITS'(6'd22 - 6'd8)]  = '0;
        end
        if (macro_end) begin
            temp_valid_clr[TEMP_INDEX_BITS'(REG_MACRO_LEN - 6'd8)] = 1'b1;
            temp_valid_clr[TEMP_INDEX_BITS'(REG_MACRO_IP - 6'd8)]  = 1'b1;
            temp_valid_clr[TEMP_INDEX_BITS'(T2 - 6'd8)]            = 1'b1;
            temp_valid_clr[TEMP_INDEX_BITS'(T4 - 6'd8)]            = 1'b1;
        end
    end

    // 93: validity reset/discard gives zero temporary state without resetting
    // RAM. Architectural FP slots (32..39 -> temp indices 24..31) survive discard
    // and native_event_seed; only reset/init clears them.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            temp_valid_q <= '0;
            temp_writer_q <= '{default: '0};
            for (int fp_i = 0; fp_i < 8; fp_i++) fp_slot_class_q[fp_i] <= 2'b01;
            tmp2_lflags_q <= '0;
            tmp4_low_q <= '0;
            tmp8_packet_q <= '0;
            event_seed_active_q <= 1'b0;
            event_seed_fault_q <= 1'b0;
            event_seed_pe_q <= 1'b0;
            event_seed_vector_q <= 8'd0;
            event_seed_saved_ip_q <= 32'd0;
            event_seed_tmp6_q <= 32'd0;
            event_seed_flags_q <= 32'd0;
            fp_assist_active_q <= 1'b0;
            fp_assist_r21_lo_q <= 32'd0;
            fp_assist_r21_exp17_q <= 17'd0;
            fp_assist_r23_data_q <= 64'd0;
            fp_assist_r23_fp_q <= '0;
            fp_assist_r23_lflags_q <= '0;
`ifdef Z86_SIM_ARCH_LOAD
            if (reset_n && init_valid && sim_fp_pending) begin
                // All 8 physical x87 slots are loaded with raw snapshot payloads so
                // FNSAVE reproduces empty-slot contents identically to live execution.
                temp_valid_q[31:24] <= 8'hff;
                for (int fp_i = 0; fp_i < 8; fp_i++) begin
                    temp_writer_q[24 + fp_i] <= '0;
                    fp_slot_class_q[fp_i] <= sim_fp_valid_v[fp_i] ?
                        fp_class_from_packet(sim_fp_data_v[fp_i], sim_fp_hi_v[fp_i]) : 2'b01;
                end
                sim_fp_ack <= sim_fp_req;
            end
`endif
        end else if (discard) begin
            temp_valid_q[23:0] <= '0;
            for (int t = 0; t < 24; t++) temp_writer_q[t] <= '0;
            tmp2_lflags_q <= '0;
            tmp4_low_q <= '0;
            tmp8_packet_q <= '0;
            event_seed_active_q <= 1'b0;
            event_seed_fault_q <= 1'b0;
            event_seed_pe_q <= 1'b0;
            event_seed_vector_q <= 8'd0;
            event_seed_saved_ip_q <= 32'd0;
            event_seed_tmp6_q <= 32'd0;
            event_seed_flags_q <= 32'd0;
            fp_assist_active_q <= 1'b0;
        end else if (native_event_seed) begin
            temp_valid_q[23:0] <= '0;
            for (int t = 0; t < 24; t++) temp_writer_q[t] <= '0;
            tmp2_lflags_q <= '0;
            tmp4_low_q <= '0;
            tmp8_packet_q <= '0;
            event_seed_active_q <= 1'b1;
            fp_assist_active_q <= 1'b0;
            event_seed_fault_q <= native_event_fault;
            event_seed_pe_q <= native_event_pe_mode;
            event_seed_vector_q <= native_event_vector;
            event_seed_saved_ip_q <= native_event_saved_ip;
            event_seed_tmp6_q <= (native_event_pe_mode && native_event_has_error) ?
                {native_event_error, (native_event_vector == 8'd14 ? 16'h0020 : 16'h0010)} : 32'd0;
            event_seed_flags_q <= architectural_flags;
        end else if (fp_assist_seed) begin
            // Clear microcode temporary valid bits [23:0] (including REG_21/REG_23 left
            // dirty by prior flows such as VM86 #GP 37BC/37BD) while preserving ST0..ST7
            // in [31:24], so 0D55 reads the newly seeded REG_21/REG_23 assist packets.
            temp_valid_q[23:0] <= '0;
            for (int t = 0; t < 24; t++) temp_writer_q[t] <= '0;
            tmp2_lflags_q <= '0;
            tmp4_low_q <= '0;
            tmp8_packet_q <= '0;
            event_seed_active_q <= 1'b0;
            fp_assist_active_q    <= 1'b1;
            fp_assist_r21_lo_q    <= fp_assist_r21_lo;
            fp_assist_r21_exp17_q <= fp_assist_r21_exp17;
            fp_assist_r23_data_q  <= fp_assist_r23_data;
            fp_assist_r23_fp_q    <= fp_assist_r23_fp;
            fp_assist_r23_lflags_q <= fp_assist_r23_lflags;
        end else begin
            temp_valid_q  <= (temp_valid_q | temp_valid_set) & ~temp_valid_clr;
            temp_writer_q <= temp_writer_d;
            for (int lane = 0; lane < WRITE_LANES; lane++) begin
                if (write_valid[lane] && write_register[lane] >= 6'd8 &&
                    int'(write_register[lane]) < NLOG) begin
                    logic [2:0] wr_fp_slot;
                    wr_fp_slot = USE_WRITE_FP_SLOT ? write_fp_slot[lane] : write_register[lane][2:0];
                    assert ((is_packet_cell(write_register[lane]) ?
                             write_lane[lane].size inside {2'd1, 2'd2, 2'd3} :
                             write_lane[lane].size == 2'd2) && !write_lane[lane].high8)
                        else $fatal(1, "RRF temporary write must match temporary cell width");
                    if (is_fp_phys_reg(write_register[lane]))
                        fp_slot_class_q[wr_fp_slot] <=
                            fp_class_from_packet(write_data[lane], write_fp_hi[lane]);
                    if (write_register[lane] == 6'(T2))
                        tmp2_lflags_q <= write_local_flags[lane].value;
                    if (write_register[lane] == 6'(T4))
                        tmp4_low_q <= write_data[lane][31:0];
                    if (write_register[lane] == 6'd16)
                        tmp8_packet_q <= temporary_t'{write_data[lane], write_local_flags[lane], write_count_packet[lane]};
                end
            end
            if (macro_end) begin
                event_seed_active_q <= 1'b0;
                fp_assist_active_q  <= 1'b0;
            end
        end
    end

    // 93: capture reporting µIP on fault; survives discard so assist/event entry reads it.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid)
            event_uip_q <= 16'd0;
        else if (fault_uip_valid)
            event_uip_q <= fault_uip;
    end

    // 22H: shared helper for low-32b special/seed reads so 6 read ports use a flat
    // 32-bit case mux + narrow 2-source upper/FP mux instead of 6x 93-bit 16-branch chains.
    function automatic logic [31:0] read_special_lo(
        input logic [5:0]  addr,
        input logic [31:0] m_pc,
        input logic [4:0]  m_len
    );
        case (addr)
            REG_FCC:            return {28'd0, arch_fcc};
            REG_FSW:            return {16'd0, arch_fsw};
            6'(T2):             return event_seed_active_q ? {24'd0, event_seed_vector_q} : 32'd0;
            6'(T4):             return event_seed_active_q ? event_seed_saved_ip_q : 32'd0;
            6'd14:              return event_seed_active_q ? event_seed_tmp6_q : 32'd0;
            6'd17:              return event_seed_active_q ?
                                    (event_seed_pe_q ?
                                        (event_seed_flags_q | (event_seed_fault_q ? 32'h0001_0000 : 32'd0)) :
                                        (event_seed_fault_q ? 32'h0001_0000 : 32'd0)) : 32'd0;
            6'd18:              return (event_seed_active_q && event_seed_pe_q) ? event_seed_flags_q : 32'd0;
            REG_27:             return (event_seed_active_q && event_seed_pe_q) ? event_seed_saved_ip_q : 32'd0;
            REG_37:             return event_seed_active_q ? 32'hb000_0004 : 32'd0;
            REG_MACRO_LEN:      return {27'd0, m_len};
            REG_MACRO_IP:       return m_pc;
            REG_EVENT_UIP:      return {16'd0, event_uip_q};
            REG_21:             return fp_assist_active_q ? fp_assist_r21_lo_q : 32'd0;
            REG_23:             return fp_assist_active_q ? fp_assist_r23_data_q[31:0] : 32'd0;
            default:            return 32'd0;
        endcase
    endfunction

    // 22H: six asynchronous data reads; A also carries local predicates and count packets.
    for (genvar lane = 0; lane < READ_LANES; lane++) begin : reads
        logic [63:0] a_tdata, b_tdata;
        temp_meta_t  a_tmeta;
        fp_hi22_t    a_tfp, b_tfp;
        logic        a_is_gpr, b_is_gpr, a_arch_fp, b_arch_fp, a_use_temp, b_use_temp;
        logic [TEMP_INDEX_BITS-1:0] a_tidx, b_tidx;
        assign a_is_gpr   = read_a[lane] < 6'd8;
        assign b_is_gpr   = read_b[lane] < 6'd8;
        assign a_arch_fp  = (read_a[lane] == REG_FCC) || (read_a[lane] == REG_FSW) || (read_a[lane] == 6'(REG_FP_IP_STATE));
        assign b_arch_fp  = (read_b[lane] == REG_FCC) || (read_b[lane] == REG_FSW) || (read_b[lane] == 6'(REG_FP_IP_STATE));
        assign a_tidx     = TEMP_INDEX_BITS'(read_a[lane] - 6'd8);
        assign b_tidx     = TEMP_INDEX_BITS'(read_b[lane] - 6'd8);
        assign a_use_temp = !a_arch_fp && !a_is_gpr && int'(read_a[lane]) < NLOG && temp_valid_q[a_tidx];
        assign b_use_temp = !b_arch_fp && !b_is_gpr && int'(read_b[lane]) < NLOG && temp_valid_q[b_tidx];
        assign a_tdata    = temp_a_data[lane][temp_writer_q[a_tidx]];
        assign b_tdata    = temp_b_data[lane][temp_writer_q[b_tidx]];
        assign a_tmeta    = temp_a_meta[lane][temp_writer_q[a_tidx]];
        assign a_tfp      = temp_a_fp[lane][temp_writer_q[a_tidx]];
        assign b_tfp      = temp_b_fp[lane][temp_writer_q[b_tidx]];

        // 22H: mux GPR/temporary/FP LUTRAM vs compact 32-bit special/seed readout.
        always_comb begin
            logic [31:0] a_lo, a_hi, b_lo, b_hi;
            a_lo = read_special_lo(read_a[lane], macro_pc[lane], macro_length[lane]);
            b_lo = read_special_lo(read_b[lane], macro_pc[lane], macro_length[lane]);
            a_hi = (read_a[lane] == 6'(REG_FP_IP_STATE)) ? arch_fip :
                   (fp_assist_active_q && read_a[lane] == REG_23) ? fp_assist_r23_data_q[63:32] : 32'd0;
            b_hi = (read_b[lane] == 6'(REG_FP_IP_STATE)) ? arch_fip :
                   (fp_assist_active_q && read_b[lane] == REG_23) ? fp_assist_r23_data_q[63:32] : 32'd0;

            data_a[lane] = a_is_gpr   ? {32'd0, values_q[read_a[lane][2:0]]} :
                           a_use_temp ? a_tdata : {a_hi, a_lo};
            data_b[lane] = b_is_gpr   ? {32'd0, values_q[read_b[lane][2:0]]} :
                           b_use_temp ? b_tdata : {b_hi, b_lo};

            data_a_fp[lane] = a_use_temp ? a_tfp :
                              (!a_arch_fp && fp_assist_active_q && read_a[lane] == REG_21) ?
                                  '{sign: 1'b0, exp17: fp_assist_r21_exp17_q, dtype: 4'd0} :
                              (!a_arch_fp && fp_assist_active_q && read_a[lane] == REG_23) ?
                                  fp_assist_r23_fp_q : '0;
            data_b_fp[lane] = b_use_temp ? b_tfp :
                              (!b_arch_fp && fp_assist_active_q && read_b[lane] == REG_21) ?
                                  '{sign: 1'b0, exp17: fp_assist_r21_exp17_q, dtype: 4'd0} :
                              (!b_arch_fp && fp_assist_active_q && read_b[lane] == REG_23) ?
                                  fp_assist_r23_fp_q : '0;

            count_packet_a[lane] = a_use_temp ? a_tmeta.count_packet : '0;
            local_flags_a[lane]  = a_is_gpr   ? gpr_local_flags_q[read_a[lane][2:0]] :
                                   a_use_temp ? a_tmeta.local_flags :
                                   (!a_arch_fp && fp_assist_active_q && read_a[lane] == REG_21) ?
                                       '{value: 6'd0, valid: 6'h3f} :
                                   (!a_arch_fp && fp_assist_active_q && read_a[lane] == REG_23) ?
                                       fp_assist_r23_lflags_q : '0;
        end
    end

    assign flags = flags_q;
    assign next_tf = flags_d[8];
    assign current_ecx = values_q[1];

    logic [31:0] fl3_arch_gpr[8], fl3_arch_flags;
    assign tmp2_zf = temp_valid_q[TEMP_INDEX_BITS'(T2 - 8)] && tmp2_lflags_q[3];

    // 93: reconstruct per-element architectural GPR/flag snapshot at [Fl3] checkpoints,
    // supporting [Fl3] in any retirement lane 0..WRITE_LANES-1.
    always_comb begin : fl3_checkpoint_state
        logic [31:0] asz_mask, bytes_delta, elems_done, eff_tmp4_low;
        logic [5:0] eff_tmp2_lflags;
        logic eff_tmp2_valid, eff_tmp4_valid, t1_written, ecx_written;
        logic [1:0] elem_shift;
        fl3_arch_gpr = values_d;
        // Intel SDM Vol. 3A §17.3.1.1: EFLAGS.RF clears once the first REP
        // iteration completes; a mid-REP checkpoint must not keep RF=1.
        fl3_arch_flags = flags_d & ~32'h0001_0000;
        asz_mask = checkpoint_macro.addr32 ? 32'hffff_ffff : 32'h0000_ffff;
        elem_shift = checkpoint_macro.string_bytes == 3'd4 ? 2'd2 :
                     checkpoint_macro.string_bytes == 3'd2 ? 2'd1 : 2'd0;
        bytes_delta = 32'd0;
        elems_done = 32'd0;
        eff_tmp2_valid = temp_valid_q[TEMP_INDEX_BITS'(T2 - 8)];
        eff_tmp2_lflags = tmp2_lflags_q;
        eff_tmp4_valid = temp_valid_q[TEMP_INDEX_BITS'(T4 - 8)];
        eff_tmp4_low = tmp4_low_q;
        for (int lane = 0; lane < WRITE_LANES; lane++) begin
            if (write_valid[lane]) begin
                if (write_register[lane] == 6'(T2)) begin
                    eff_tmp2_valid = 1'b1;
                    eff_tmp2_lflags = write_local_flags[lane].value;
                end
                if (write_register[lane] == 6'(T4)) begin
                    eff_tmp4_valid = 1'b1;
                    eff_tmp4_low = write_data[lane][31:0];
                end
            end
        end
        t1_written = 1'b0;
        ecx_written = 1'b0;
        for (int lane = 0; lane < WRITE_LANES; lane++) begin
            if (2'(lane) == fl3_lane && write_valid[lane]) begin
                if (write_register[lane] == 6'(T1)) begin
                    t1_written = 1'b1;
                    bytes_delta = write_data[lane][31:0];
                end
                if (write_register[lane] == 6'd1)
                    ecx_written = 1'b1;
            end
        end
        if (checkpoint_macro.rep_compare != 2'd0) begin
            if (eff_tmp2_valid)
                fl3_arch_flags = ((flags_d & ~FM) | unpack_flags(eff_tmp2_lflags)) & ~32'h0001_0000;
        end else if (t1_written) begin
            elems_done = bytes_delta >> elem_shift;
            fl3_arch_gpr[1] = (values_d[1] & ~asz_mask) | ((values_d[1] - elems_done) & asz_mask);
            fl3_arch_gpr[7] = (values_d[7] & ~asz_mask) | ((values_d[7] + bytes_delta) & asz_mask);
            if (checkpoint_macro.string_source)
                fl3_arch_gpr[6] = (values_d[6] & ~asz_mask) | ((values_d[6] + bytes_delta) & asz_mask);
        end else if (ecx_written && eff_tmp4_valid) begin
            elems_done = (eff_tmp4_low - values_d[1]) & asz_mask;
            bytes_delta = elems_done << elem_shift;
            if (flags_d[10]) bytes_delta = -bytes_delta;
            fl3_arch_gpr[7] = (values_d[7] & ~asz_mask) | ((values_d[7] + bytes_delta) & asz_mask);
            if (checkpoint_macro.string_source)
                fl3_arch_gpr[6] = (values_d[6] & ~asz_mask) | ((values_d[6] + bytes_delta) & asz_mask);
        end
    end

    logic [3:0] write_bytes[WRITE_LANES];
    logic [31:0] aligned_data[WRITE_LANES];
    // 93: decode each retirement lane once, before the per-row write enables.
    for (genvar lane = 0; lane < WRITE_LANES; lane++) begin : write_decode
        // 93: align narrow GPR byte/word lanes for byte-enabled row writes.
        always_comb begin
            aligned_data[lane] = write_data[lane][31:0];
            case (write_lane[lane].size)
                0: begin
                    write_bytes[lane] = write_lane[lane].high8 ? 4'b0010 : 4'b0001;
                    if (write_lane[lane].high8)
                        aligned_data[lane][15:8] = write_data[lane][7:0];
                end
                1: write_bytes[lane] = 4'b0011;
                default: write_bytes[lane] = 4'b1111;
            endcase
        end
    end
    // 93: flat single-LUT6 4:1 byte muxes per GPR row/octet (replace 3 cascaded
    // 2:1 lane mux layers -> 1 LUT6 per bit instead of 3).
    for (genvar row = 0; row < 8; row++) begin : register_rows
        // 93: merge lane writes into GPR bytes and update GPR-attached local flags.
        always_comb begin
            logic [WRITE_LANES-1:0] hit;
            for (int lane = 0; lane < WRITE_LANES; lane++)
                hit[lane] = write_valid[lane] && (write_register[lane] == 6'(row));
            gpr_local_flags_d[row] = gpr_local_flags_q[row];
            for (int lane = 0; lane < WRITE_LANES; lane++)
                if (hit[lane]) gpr_local_flags_d[row] = write_local_flags[lane];
            for (int octet = 0; octet < 4; octet++) begin
                logic w0, w1, w2;
                logic [1:0] sel_d;
                w0 = hit[0] && write_bytes[0][octet];
                w1 = (WRITE_LANES > 1) && hit[(WRITE_LANES > 1) ? 1 : 0] && write_bytes[(WRITE_LANES > 1) ? 1 : 0][octet];
                w2 = (WRITE_LANES > 2) && hit[(WRITE_LANES > 2) ? 2 : 0] && write_bytes[(WRITE_LANES > 2) ? 2 : 0][octet];
                sel_d = w2 ? 2'd3 : w1 ? 2'd2 : w0 ? 2'd1 : 2'd0;
                case (sel_d)
                    2'd1:    values_d[row][octet*8 +: 8] = aligned_data[0][octet*8 +: 8];
                    2'd2:    values_d[row][octet*8 +: 8] = aligned_data[(WRITE_LANES > 1) ? 1 : 0][octet*8 +: 8];
                    2'd3:    values_d[row][octet*8 +: 8] = aligned_data[(WRITE_LANES > 2) ? 2 : 0][octet*8 +: 8];
                    default: values_d[row][octet*8 +: 8] = values_q[row][octet*8 +: 8];
                endcase
`ifndef SYNTHESIS
                lane0_values[row][octet*8 +: 8] = w0 ? aligned_data[0][octet*8 +: 8] :
                                                       values_q[row][octet*8 +: 8];
                lane1_values[row][octet*8 +: 8] = w1 ? aligned_data[(WRITE_LANES > 1) ? 1 : 0][octet*8 +: 8] :
                                                  w0 ? aligned_data[0][octet*8 +: 8] :
                                                       values_q[row][octet*8 +: 8];
`endif
            end
`ifndef SYNTHESIS
            prefix_values[row] = macro0_ends_at_lane1 ? lane1_values[row] : lane0_values[row];
`endif
        end
    end
    // 93: merge only the flags owned by each accepted lane, oldest first.
    always_comb begin : retirement_flags
        flags_d = flags_q;
`ifndef SYNTHESIS
        lane0_flags = flags_q;
        lane1_flags = flags_q;
`endif
        rf_written_one_now = 1'b0;
        for (int lane = 0; lane < WRITE_LANES; lane++) begin
            if (flags_valid[lane]) begin
                flags_d = (flags_d & ~flags_mask[lane]) | (flags_data[lane] & flags_mask[lane]);
                if (flags_mask[lane][16])
                    rf_written_one_now = flags_data[lane][16];
            end
`ifndef SYNTHESIS
            if (lane == 0) lane0_flags = flags_d;
            if (lane <= 1) lane1_flags = flags_d;
`endif
        end
`ifndef SYNTHESIS
        prefix_flags_d = (macro0_ends_at_lane1 ? lane1_flags : lane0_flags) & ~32'h0001_0000;
`endif
        published_flags_d = (((macro_end || fl3_checkpoint) && !(rf_written_one_q || rf_written_one_now)) || task_commit_edge) ?
            (flags_d & ~32'h0001_0000) : flags_d;
    end
`ifdef SYNTHESIS
    assign prefix_gpr    = '{default: 32'd0};
    assign prefix_flags  = 32'd0;
    assign prefix1_gpr   = '{default: 32'd0};
    assign prefix1_flags = 32'd0;
    logic unused_prefix_ctrl;
    assign unused_prefix_ctrl = ^{publish_older, publish_older1, span_macro, macro0_ends_at_lane1};
`endif

    // 93: private writes, publication and precise discard; reset/init wins.
    // Pre-register upper-zero predicates for committed GPRs alongside values_q so
    // Stage-21 partial-register elision reads 20 FFs directly instead of 24-bit zero trees.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            for (int index = 0; index < 8; index++) begin
                values_q[index]        <= init_valid ? init_gpr[index] : 32'b0;
                gpr_hi24_zero_q[index] <= !init_valid || (init_gpr[index][31:8]  == 24'd0);
                gpr_hi16_zero_q[index] <= !init_valid || (init_gpr[index][31:16] == 16'd0);
                if (index < 4) gpr_hi8_zero_q[index] <= !init_valid || (init_gpr[index][15:8] == 8'd0);
            end
            gpr_local_flags_q <= '{default: '0};
            flags_q <= init_valid ? init_flags : 32'd2;
            rf_written_one_q <= 1'b0;
            for (int index = 0; index < 8; index++) architectural_gpr[index] <= init_valid ? init_gpr[index] : 32'b0;
            architectural_flags <= init_valid ? init_flags : 32'd2;
`ifndef SYNTHESIS
            for (int index = 0; index < 8; index++) prefix_gpr[index] <= init_valid ? init_gpr[index] : 32'b0;
            prefix_flags <= init_valid ? init_flags : 32'd2;
            for (int index = 0; index < 8; index++) prefix1_gpr[index] <= init_valid ? init_gpr[index] : 32'b0;
            prefix1_flags <= init_valid ? init_flags : 32'd2;
`endif
        end else if (discard) begin
            // A long microprogram may have privately retired several chunks.
            // Fault recovery restores its last architectural boundary.
            for (int index = 0; index < 8; index++) begin
                values_q[index]        <= architectural_gpr[index];
                gpr_hi24_zero_q[index] <= (architectural_gpr[index][31:8]  == 24'd0);
                gpr_hi16_zero_q[index] <= (architectural_gpr[index][31:16] == 16'd0);
                if (index < 4) gpr_hi8_zero_q[index] <= (architectural_gpr[index][15:8] == 8'd0);
            end
            gpr_local_flags_q <= '{default: '0};
            flags_q <= restore_repeat_flags ? repeat_flags : architectural_flags;
            rf_written_one_q <= 1'b0;
            if (restore_repeat_flags) architectural_flags <= repeat_flags;
        end else if (native_event_seed) begin
            gpr_local_flags_q <= '{default: '0};
            rf_written_one_q <= 1'b0;
            if (native_event_pe_mode)
                flags_q <= architectural_flags & ~32'h0002_0000;
        end else begin
            values_q <= values_d;
            for (int index = 0; index < 8; index++) begin
                gpr_hi24_zero_q[index] <= (values_d[index][31:8]  == 24'd0);
                gpr_hi16_zero_q[index] <= (values_d[index][31:16] == 16'd0);
                if (index < 4) gpr_hi8_zero_q[index] <= (values_d[index][15:8] == 8'd0);
            end
            if (macro_end) begin
                for (int r = 0; r < 8; r++) begin
                    gpr_local_flags_q[r] <= '0;
                    if (span_macro) begin
                        for (int lane = 1; lane < WRITE_LANES; lane++) begin
                            if ((lane > 1 || !macro0_ends_at_lane1) && write_valid[lane] && write_register[lane] == 6'(r))
                                gpr_local_flags_q[r] <= write_local_flags[lane];
                        end
                    end
                end
            end else gpr_local_flags_q <= gpr_local_flags_d;
            flags_q <= publish ? published_flags_d : flags_d;
            if (macro_end || task_commit_edge) rf_written_one_q <= 1'b0;
            else if (rf_written_one_now) rf_written_one_q <= 1'b1;
            for (int lane = 0; lane < WRITE_LANES; lane++)
                if (write_valid[lane])
                    assert (int'(write_register[lane]) < NLOG &&
                            (write_register[lane] < 6'd8 ? write_lane[lane].size < 3 :
                             (is_packet_cell(write_register[lane]) ?
                              write_lane[lane].size inside {2'd1, 2'd2, 2'd3} :
                              write_lane[lane].size == 2'd2)) &&
                            (!write_lane[lane].high8 || (write_register[lane] < 6'd4 && write_lane[lane].size == 0)))
                    else $fatal(1, "RRF write outside logical register file");
            if (publish) begin
                if (fl3_checkpoint && !macro_end) begin
                    for (int index = 0; index < 8; index++) begin
                        architectural_gpr[index] <= fl3_arch_gpr[index];
`ifndef SYNTHESIS
                        prefix_gpr[index] <= fl3_arch_gpr[index];
                        prefix1_gpr[index] <= fl3_arch_gpr[index];
`endif
                    end
                    architectural_flags <= fl3_arch_flags;
`ifndef SYNTHESIS
                    prefix_flags <= fl3_arch_flags;
                    prefix1_flags <= fl3_arch_flags;
`endif
                end else begin
`ifndef SYNTHESIS
                    for (int index = 0; index < 8; index++)
                        architectural_gpr[index] <= span_macro ? prefix_values[index] : values_d[index];
                    architectural_flags <= span_macro ? prefix_flags_d : published_flags_d;
`else
                    for (int index = 0; index < 8; index++) architectural_gpr[index] <= values_d[index];
                    architectural_flags <= published_flags_d;
`endif
`ifndef SYNTHESIS
                    if (publish_older) begin
                        for (int index = 0; index < 8; index++) prefix_gpr[index] <= prefix_values[index];
                        prefix_flags <= prefix_flags_d;
                    end else begin
                        for (int index = 0; index < 8; index++) prefix_gpr[index] <= values_d[index];
                        prefix_flags <= published_flags_d;
                    end
                    if (publish_older1) begin
                        for (int index = 0; index < 8; index++) prefix1_gpr[index] <= lane1_values[index];
                        prefix1_flags <= lane1_flags & ~32'h0001_0000;
                    end else begin
                        for (int index = 0; index < 8; index++) prefix1_gpr[index] <= values_d[index];
                        prefix1_flags <= published_flags_d;
                    end
`endif
                end
            end
        end
`ifndef SYNTHESIS
        // Simulation check: pre-registered upper-zero flags strictly match values_q.
        if (reset_n && !init_valid) begin
            for (int r = 0; r < 8; r++) begin
                assert (gpr_hi24_zero_q[r] == (values_q[r][31:8]  == 24'd0) &&
                        gpr_hi16_zero_q[r] == (values_q[r][31:16] == 16'd0))
                    else $fatal(1, "RRF pre-registered gpr_hi24/16_zero_q[%0d] diverged from values_q", r);
                if (r < 4)
                    assert (gpr_hi8_zero_q[r] == (values_q[r][15:8] == 8'd0))
                        else $fatal(1, "RRF pre-registered gpr_hi8_zero_q[%0d] diverged from values_q", r);
            end
        end
`endif
    end
endmodule
