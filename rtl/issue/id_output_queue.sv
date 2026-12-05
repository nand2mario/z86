// ID output queue: US5721855 Fig. 8 block 860.
// P6 frontend stage 20, which C7 Fig. 7.4 draws directly beneath 16: the same
// clock, not a later one. "Exit ID queue" names the queue at the ID's exit, so
// 20 is when uops are written into it -- the stage-16L enqueue -- and 21, drawn
// beneath 17, is when they are read (C7 Figs. 7.4/7.10).
// Narrow uops follow US5673427 Fig. 12.
// Queue entries are logical operations: no ROB or memory resources are reserved.
// Rotate narrow selector controls, then select each bank's wide payload once.
module id_output_queue
    import z86_pkg::*;
    import z86_uop_pkg::*;
#(
    parameter int LANES = 1,
    parameter int DECODE_WIDTH = 3,
    parameter int DEPTH = 16
) (
    input  logic clk,
    input  logic reset_n,
    input  logic clear,

    input  logic            input_valid,
    output logic            input_ready,
    input  uop_t            input_uops[6],      // auop input, [0:3] from D0, [4] from D1, [5] from D2
    input  logic [5:0]      input_mask,         // validity of each input uop
    input  logic [5:0]      input_bad_mask,     // late row fault; replace payload at queue exit
    input  logic [2:0]      input_fault_count = 3'd0,
    input  logic            input_fault_close = 1'b1,
    input  logic [31:0]     input_feedback_token,
    // Atomic reservation from Cuop shape; rejection writes the same slots.
    input  logic [2:0]      input_slots,
    input  logic [5:0][1:0] input_flow,
    input  macro_info_t     input_info,
    input  macro_info_t     input_info1,
    input  macro_info_t     input_info2 = '0,
    input  logic            input_pair,
    input  logic            input_pair2 = 1'b0,

    // Branch control enters normally in stage 16. BAC completes prediction
    // metadata in stage 17, alongside queue exit, or stores it while stalled.
    input  logic            input_bac_pending,
    input  logic            input_bac_pending1,
    input  logic            input_bac_pending2 = 1'b0,
    // {lane_id[1:0], token[1:0]} of the BAC transaction each pending header awaits
    // (00 = D0, 01 = D1, 10 = D2).
    input  logic [3:0]      input_bac_tag,
    input  logic [3:0]      input_bac_tag1,
    input  logic [3:0]      input_bac_tag2 = 4'b1000,
    input  logic            bac_result_valid,
    input  logic            bac_result_present = 1'b0,
    input  logic            bac_result_secondary,
    input  bac_result_t     bac_result,

    output logic [LANES-1:0] valid,
    input  logic [LANES-1:0] consume,
    output uop_t             uop[LANES],
    output rat_predec_t      rat_predec[LANES],
    output logic [31:0]      feedback_token[LANES],
    output macro_info_t      info[LANES],
    output logic [LANES-1:0] first,
    output logic [LANES-1:0] last,
    output logic [$clog2(DEPTH):0] used
);
    /* verilator no_inline_module */
    localparam int PTR_BITS  = $clog2(DEPTH);
    localparam int USED_BITS = PTR_BITS + 1;
    // US5673427 Fig. 12 / US5581717 Fig. 5: separate the logical Auop control
    // queue from the Shadow Immediate Queue (SIMM), recombining Auop + SIMM
    // into Duop at stage-21 head readout. All register/literal selectors fit
    // in 6 bits (0..48 plus NONE=63). Keep all RAT/fRAT-hot selector, width,
    // flag, and predecoded immediate/FP bits in per-bank FFs (`row_rat_q`) so
    // Stage-21H RAT & fRAT bypass LUTRAM reads and the 6:1 `row_writer_q` mux.
    typedef struct packed {
        kind_t       kind;
        logic [4:0]  op;
        logic        a_imm;
        logic [5:0]  a_selector;
        logic [1:0]  a_size;
        logic        a_high8;
        logic        b_imm;
        logic [5:0]  b_selector;
        logic [1:0]  b_size;
        logic        b_high8;
        logic [5:0]  dest;
        logic [1:0]  size;
        logic        high8;
        logic        dest_size_override;
        logic [1:0]  dest_size;
        flag_mask_t  mask;
        logic        mask_is_eflags;
        logic        flags_read, flags_local;
        flag_mask_t  required_flags;
        logic        address_counted;
        rat_predec_t predec;
    } auop_rat_t;
    typedef struct packed {
        logic [3:0] seg;
        logic address_enabled, addr32, flow_fl3, alloc_line, cache_maint;
        logic [1:0] scale;
        logic displacement_payload;
        logic [15:0] uip;
    } auop_control_t;
    typedef struct packed {
        logic [31:0] immediate;
        logic immediate_rom;
    } simm_entry_t;
    typedef struct packed {
        logic [31:0] direct_target, predicted_target;
        logic        predicted_taken;
        logic [4:0]  rsb_used;
    } header_bac_t;
    // 16L write / 21H read: per-input-lane single-write-port distributed LUTRAM banks
    // (6 lanes for Auop control + SIMM, 3 banks for static headers, 4 banks for BAC headers).
    // Each decoder lane drives a single fanout-1 write port (eliminating the 8x6 write crossbar
    // and cross-boundary expand_lane cloning while preserving constant-zero pruning on D1/D2).
    localparam int AUOP_CTRL_BITS = $bits(auop_control_t);
    localparam int SIMM_BITS      = $bits(simm_entry_t);
    logic [DEPTH-1:0] row_bad_q, row_first_q, row_last_q, row_fault_last_q, bank_has_feedback_q;
    logic [2:0]       row_fault_count_q[DEPTH];
    logic [2:0]       row_writer_q[DEPTH];
    logic [1:0]       hdr_writer_q[DEPTH];
    logic [1:0]       bac_writer_q[DEPTH];
    (* extract_reset = "no" *) auop_rat_t row_rat_q[DEPTH];
    auop_rat_t        in_rat[6];
    auop_control_t    selected_u[LANES];
    simm_entry_t      selected_simm[LANES];

    localparam bit STORE_PREDEC = (LANES >= 2);
    function automatic auop_rat_t pack_auop_rat(input uop_t u);
        auop_rat_t r;
        logic is_ef;
        r = '0;
        is_ef = uop_mask_is_eflags(u.kind);
        r.kind               = u.kind;
        r.op                 = u.op;
        r.a_imm              = u.a.imm;
        r.a_selector         = u.a.selector[5:0];
        r.a_size             = u.a.size;
        r.a_high8            = u.a.high8;
        r.b_imm              = u.b.imm;
        r.b_selector         = u.b.selector[5:0];
        r.b_size             = u.b.size;
        r.b_high8            = u.b.high8;
        r.dest               = u.dest[5:0];
        r.size               = u.size;
        r.high8              = u.high8;
        r.dest_size_override = u.dest_size_override;
        r.dest_size          = u.dest_size;
        r.mask               = is_ef ? u.mask : u.aux.raw;
        r.mask_is_eflags     = is_ef;
        r.flags_read         = u.flags_read;
        r.flags_local        = u.flags_local;
        r.required_flags     = u.required_flags;
        r.address_counted    = u.address_counted;
        if (STORE_PREDEC) begin
            r.predec.int_dec = compute_rat_int_predec(u);
            r.predec.fp_dec  = decode_fp_rat_uop(u);
        end
        return r;
    endfunction

    function automatic auop_control_t pack_auop_control(input uop_t u);
        return '{
            seg: u.seg, address_enabled: u.address_enabled, addr32: u.addr32,
            flow_fl3: u.flow_fl3, alloc_line: u.alloc_line,
            cache_maint: u.cache_maint,
            scale: u.scale, displacement_payload: u.displacement_payload,
            uip: u.uip
        };
    endfunction

    function automatic simm_entry_t pack_simm(input uop_t u);
        return '{immediate: u.immediate, immediate_rom: u.immediate_rom};
    endfunction

    function automatic uop_t compose_duop(input auop_control_t c, input auop_rat_t r, input simm_entry_t s);
        return '{
            kind: r.kind,
            a: '{imm: r.a_imm, selector: {2'b00, r.a_selector}, size: r.a_size, high8: r.a_high8},
            b: '{imm: r.b_imm, selector: {2'b00, r.b_selector}, size: r.b_size, high8: r.b_high8},
            dest: {2'b00, r.dest}, size: r.size,
            dest_size_override: r.dest_size_override, dest_size: r.dest_size, op: r.op,
            mask: r.mask_is_eflags ? r.mask : 6'd0,
            aux: r.mask_is_eflags ? 6'd0 : r.mask,
            flags_read: r.flags_read, high8: r.high8,
            flags_local: r.flags_local, required_flags: r.required_flags,
            seg: c.seg, address_enabled: c.address_enabled, addr32: c.addr32,
            address_counted: r.address_counted, flow_fl3: c.flow_fl3, alloc_line: c.alloc_line,
            cache_maint: c.cache_maint,
            scale: c.scale, displacement_payload: c.displacement_payload,
            immediate: s.immediate, immediate_rom: s.immediate_rom,
            uip: c.uip
        };
    endfunction
    // Stage 16 -> 17 row fault: capture each bank's 1-bit `bad` directly on push
    // (fanout 8 instead of a late Stage-21 `fault_q && fault_banks_q` OR cone).
    logic [DEPTH-1:0] row_bad;
    assign row_bad = row_bad_q;
    // Only one MS stop may be resident. Capture the current token on every
    // write while none is resident: the stop's beat captures its own token
    // without decoding expanded Auops on the 32-bit register enable.
    logic [31:0] stop_token_q;
    logic feedback_resident, feedback_pop;
    logic [DEPTH-1:0] bank_live, bank_feedback;
    logic [5:0] fault_last;
    assign feedback_resident = |bank_feedback;
    // Only registered rows determine token ownership (1-bit per bank FF avoids reading LUTRAM).
    for (genvar bank = 0; bank < DEPTH; bank++) begin : feedback_owners
        assign bank_feedback[bank] = bank_live[bank] && !row_bad[bank] && bank_has_feedback_q[bank];
    end
    for (genvar lane = 0; lane < 4; lane++) begin : fault_endpoints
        if (lane == 3) assign fault_last[lane] = input_fault_close && input_mask[lane];
        else assign fault_last[lane] = input_fault_close && input_mask[lane] && !(|input_mask[3:lane + 1]);
    end
    assign fault_last[4] = 0; // Simple decoders never participate in a rejected full row.
    assign fault_last[5] = 0;
`ifndef SYNTHESIS
    logic feedback_push;
    // Stage 16: monitor the single-stop contract on an accepted batch.
    always_comb begin
        feedback_push = 0;
        for (int lane = 0; lane < 4; lane++)
            feedback_push |= input_mask[lane] && !input_bad_mask[lane] &&
                z86_pkg::has_ms_feedback(input_uops[lane].kind, input_uops[lane].op) &&
                !(input_uops[lane].kind == U_MICROBRANCH && input_uops[lane].address_counted);
    end
`endif
    // Split static macro_info by Stage-21 timing role:
    // - `header_hot_t` (30b): allocator-critical fields kept in 8 tiny per-bank FFs
    //   (zero LUTRAM/mux delay on head_q -> allocator -> RAT/MOB/macro_table).
    // - `header_cold_t` (58b): PC/FOP11/string metadata kept in 3 single-write-port LUTRAM banks.
    typedef struct packed {
        logic [4:0]  count, length, stores, loads;
        logic        serial, md, flags_state, branch, conditional, fault_prefix, streaming;
        logic        buffered_stores;
        logic [1:0]  x87_gate;
    } header_hot_t;
    typedef struct packed {
        logic [31:0] pc;
        logic [1:0]  rep_compare;
        logic [2:0]  string_bytes;
        logic        string_source, addr32;
        logic [1:0]  branch_type;
        logic [10:0] train_ghr, restore_ghr;
        logic [10:0] fop11;
    } header_cold_t;

    function automatic header_hot_t pack_header_hot(input z86_pkg::macro_info_t m);
        return '{
            count: m.count, length: m.length, stores: m.stores, loads: m.loads,
            serial: m.serial, md: m.md, flags_state: m.flags_state, branch: m.branch,
            conditional: m.conditional, fault_prefix: m.fault_prefix, streaming: m.streaming,
            buffered_stores: m.buffered_stores, x87_gate: m.x87_gate
        };
    endfunction

    function automatic header_cold_t pack_header_cold(input z86_pkg::macro_info_t m);
        return '{
            pc: m.pc, rep_compare: m.rep_compare, string_bytes: m.string_bytes,
            string_source: m.string_source, addr32: m.addr32,
            branch_type: m.branch_type, train_ghr: m.train_ghr, restore_ghr: m.restore_ghr,
            fop11: m.fop11
        };
    endfunction

    function automatic z86_pkg::macro_info_t unpack_header(
        input header_hot_t hh, input header_cold_t hc, input header_bac_t hb
    );
        z86_pkg::macro_info_t m;
        m = '0;
        m.pc               = hc.pc;
        m.direct_target    = hb.direct_target;
        m.predicted_target = hb.predicted_target;
        m.count            = hh.count;
        m.length           = hh.length;
        m.stores           = hh.stores;
        m.loads            = hh.loads;
        m.serial           = hh.serial;
        m.md               = hh.md;
        m.flags_state      = hh.flags_state;
        m.branch           = hh.branch;
        m.conditional      = hh.conditional;
        m.predicted_taken  = hb.predicted_taken;
        m.fault_prefix     = hh.fault_prefix;
        m.streaming        = hh.streaming;
        m.buffered_stores  = hh.buffered_stores;
        m.rep_compare      = hc.rep_compare;
        m.string_bytes     = hc.string_bytes;
        m.string_source    = hc.string_source;
        m.addr32           = hc.addr32;
        m.branch_type      = hc.branch_type;
        m.rsb_used         = hb.rsb_used;
        m.train_ghr        = hc.train_ghr;
        m.restore_ghr      = hc.restore_ghr;
        m.fop11            = hc.fop11;
        m.x87_gate         = hh.x87_gate;
        return m;
    endfunction

    localparam int HDR_COLD_BITS = $bits(header_cold_t);
    localparam int HDR_BAC_BITS  = $bits(header_bac_t);
    (* extract_reset = "no" *) header_hot_t header_hot_q[DEPTH];
    header_bac_t          bac_resolved_pkt;
    assign bac_resolved_pkt = '{
        direct_target:    bac_result.target,
        predicted_target: bac_result.prediction_target,
        predicted_taken:  bac_result.prediction_taken,
        rsb_used:         bac_result.rsb_used
    };
    logic [DEPTH-1:0] header_pending, header_complete, header_complete_present;
    logic [3:0] header_tag[DEPTH];
    logic [LANES-1:0] head_ready;
    (* max_fanout = 32 *) logic [PTR_BITS-1:0] head_q;
    logic [PTR_BITS-1:0] tail_q, next_tail;
    logic [2:0] incoming;
    logic push;
    logic [LANES-1:0] pop;
    logic [2:0] departing;
    logic [PTR_BITS-1:0] next_head, head_index[LANES];
    logic [DEPTH-1:0] bank_valid;
    logic [2:0] bank_source[DEPTH];
    logic [PTR_BITS-1:0] position[6];
    logic [1:0] lane_hdr_sel[6];
    logic [5:0] lane_has_feedback;
    logic [2:0] fault_count_in;
    logic       hdr_we[3];
    logic [PTR_BITS-1:0] hdr_waddr[3];
    logic       bac_comp_we;
    logic [PTR_BITS-1:0] bac_comp_idx;
    header_hot_t  in_hdr_hot[3];
    header_cold_t in_hdr_cold[3];
    header_bac_t  in_hdr_bac[3];

    assign fault_count_in = (input_fault_count != 3'd0) ? input_fault_count : 3'($countones(input_mask[3:0]));
    assign in_hdr_hot[0]  = pack_header_hot(input_info);
    assign in_hdr_hot[1]  = pack_header_hot(input_info1);
    assign in_hdr_hot[2]  = pack_header_hot(input_info2);
    assign in_hdr_cold[0] = pack_header_cold(input_info);
    assign in_hdr_cold[1] = pack_header_cold(input_info1);
    assign in_hdr_cold[2] = pack_header_cold(input_info2);
    assign in_hdr_bac[0] = '{
        direct_target:    input_info.direct_target,
        predicted_target: input_info.predicted_target,
        predicted_taken:  input_info.predicted_taken,
        rsb_used:         input_info.rsb_used
    };
    assign in_hdr_bac[1] = '{
        direct_target:    input_info1.direct_target,
        predicted_target: input_info1.predicted_target,
        predicted_taken:  input_info1.predicted_taken,
        rsb_used:         input_info1.rsb_used
    };
    assign in_hdr_bac[2] = '{
        direct_target:    input_info2.direct_target,
        predicted_target: input_info2.predicted_target,
        predicted_taken:  input_info2.predicted_taken,
        rsb_used:         input_info2.rsb_used
    };
    localparam int IN_LANES       = (LANES == 1 && DECODE_WIDTH == 1) ? 2 : (3 + DECODE_WIDTH);
    localparam bit RAT_HDR_IN_RAM = (LANES == 1);
    localparam int PREDEC_BITS    = $bits(rat_predec_t);
    localparam int RAT_RAM_BITS   = STORE_PREDEC ? $bits(auop_rat_t) : ($bits(auop_rat_t) - PREDEC_BITS);

    for (genvar fl = 0; fl < 6; fl++) begin : gen_lane_feedback
        assign lane_has_feedback[fl] = (fl < 4) &&
            z86_pkg::has_ms_feedback(input_uops[fl].kind, input_uops[fl].op) &&
            !(input_uops[fl].kind == U_MICROBRANCH && input_uops[fl].address_counted);
        // 16L: fold `input_bad_mask` into stored `in_rat` (eliminates late Stage-21 `sel_bad`
        // mux across `rat`/`fp_rat`). Note simple decoders D1/D2 (`fl >= 4`) can emit 1-uop
        // x87 instructions (FLD ST(i), FXCH, FADD/FMUL reg), so keep `decode_fp_rat_uop` on all lanes.
        assign in_rat[fl] = (fl < IN_LANES) ?
            (input_bad_mask[fl] ? pack_auop_rat(bad_uop(BAD_UNSUPPORTED))
                                : pack_auop_rat(input_uops[fl])) : '0;
    end

    // Stage 16 — compute per-lane FIFO write positions and header-bank write addresses.
    always_comb begin : pack_and_align_controls
        logic [5:0] starts;
        incoming    = 3'($countones(input_mask));
        bank_valid  = '0;
        bank_source = '{default: 3'd0};
        hdr_we      = '{default: 1'b0};
        hdr_waddr   = '{default: '0};
        for (int lane = 0; lane < 6; lane++)
            starts[lane] = input_mask[lane] && input_flow[lane][0];
        for (int lane = 0; lane < 6; lane++) begin
            logic [5:0] lower_mask;
            lower_mask = 6'((1 << lane) - 1);
            position[lane] = tail_q + PTR_BITS'($countones(input_mask & lower_mask));
            if (input_pair2 && starts[lane] && $countones(starts & lower_mask) == 2)
                lane_hdr_sel[lane] = 2'd2;
            else if (input_pair && starts[lane] && $countones(starts & lower_mask) == 1)
                lane_hdr_sel[lane] = 2'd1;
            else
                lane_hdr_sel[lane] = 2'd0;
            if (starts[lane]) begin
                hdr_we[lane_hdr_sel[lane]]    = 1'b1;
                hdr_waddr[lane_hdr_sel[lane]] = position[lane];
            end
        end
        for (int bank = 0; bank < DEPTH; bank++) begin
            for (int lane = 0; lane < 6; lane++) begin
                if (input_mask[lane] && position[lane] == PTR_BITS'(bank)) begin
                    bank_valid[bank] = 1'b1;
                    bank_source[bank] |= 3'(lane);
                end
            end
        end
        bac_comp_we  = |header_complete;
        bac_comp_idx = '0;
        for (int bank = 0; bank < DEPTH; bank++)
            if (header_complete[bank]) bac_comp_idx |= PTR_BITS'(bank);
        next_tail = tail_q + PTR_BITS'(incoming);
    end

    // 16L write / 21H read: IN_LANES (4..6) single-write-port per-lane Auop/SIMM LUTRAM banks.
    // On 1-wide profiles (`LANES == 1`), RAT/hot-header records stay in `rat_ram` / `h_ram`
    // LUTRAM (`-1,000` LUTs, since `RENAME_LANES == 1` has zero cross-lane RAT dependency chain);
    // on multi-lane profiles (`LANES >= 2`), keep per-bank FFs to save LUTRAM read + mux delay.
    auop_control_t head_u_bank[6][LANES];
    simm_entry_t   head_simm_bank[6][LANES];
    auop_rat_t     head_rat_bank[6][LANES];
    for (genvar lane = 0; lane < 6; lane++) begin : lane_uop_rams
        if (lane < IN_LANES) begin : gen_bank
            (* ram_style = "distributed" *) logic [AUOP_CTRL_BITS-1:0] ctrl_ram[DEPTH];
            (* ram_style = "distributed" *) logic [SIMM_BITS-1:0]      simm_ram[DEPTH];
            (* ram_style = "distributed" *) logic [RAT_RAM_BITS-1:0]   rat_ram[DEPTH];
`ifndef SYNTHESIS
            initial for (int i = 0; i < DEPTH; i++) begin
                ctrl_ram[i] = '0;
                simm_ram[i] = '0;
                rat_ram[i]  = '0;
            end
`endif
            // 16L: single fanout-1 write port per decoder lane (zero 8x6 write crossbar).
            // Omit late `!clear` on LUTRAM WE since `clear` resets `used` (`bank_live = 0`).
            always_ff @(posedge clk) begin : write_uop_ram
`ifndef SYNTHESIS
                if (!reset_n) begin
                    for (int i = 0; i < DEPTH; i++) begin
                        ctrl_ram[i] <= '0;
                        simm_ram[i] <= '0;
                        rat_ram[i]  <= '0;
                    end
                end else
`endif
                if (reset_n && push && input_mask[lane]) begin
                    ctrl_ram[position[lane]] <= input_bad_mask[lane] ?
                        pack_auop_control(bad_uop(BAD_UNSUPPORTED)) : pack_auop_control(input_uops[lane]);
                    simm_ram[position[lane]] <= input_bad_mask[lane] ?
                        pack_simm(bad_uop(BAD_UNSUPPORTED)) : pack_simm(input_uops[lane]);
                    if (RAT_HDR_IN_RAM)
                        rat_ram[position[lane]] <= in_rat[lane][$bits(auop_rat_t)-1 -: RAT_RAM_BITS];
                end
            end
            for (genvar h = 0; h < LANES; h++) begin : read_uop_ram
                assign head_u_bank[lane][h]    = auop_control_t'(ctrl_ram[head_index[h]]);
                assign head_simm_bank[lane][h] = simm_entry_t'(simm_ram[head_index[h]]);
                if (STORE_PREDEC) begin : gen_rat_with_predec
                    assign head_rat_bank[lane][h] = RAT_HDR_IN_RAM ? auop_rat_t'(rat_ram[head_index[h]]) : '0;
                end else begin : gen_rat_no_predec
                    assign head_rat_bank[lane][h] = RAT_HDR_IN_RAM ?
                        auop_rat_t'({rat_ram[head_index[h]], {PREDEC_BITS{1'b0}}}) : '0;
                end
            end
        end else begin : no_bank
            for (genvar h = 0; h < LANES; h++) begin : tie_uop_ram
                assign head_u_bank[lane][h]    = '0;
                assign head_simm_bank[lane][h] = '0;
                assign head_rat_bank[lane][h]  = '0;
            end
        end
    end

    // 16L/17 write / 21H read: DECODE_WIDTH cold-header LUTRAM banks + (DECODE_WIDTH+1) BAC-header LUTRAM banks.
    header_cold_t head_hdr_bank[3][LANES];
    header_hot_t  head_hot_bank[3][LANES];
    header_bac_t  head_bac_bank[4][LANES];
`ifndef SYNTHESIS
    header_hot_t headers[DEPTH];
    header_hot_t sim_hdr_bank[3][DEPTH];
    for (genvar sb = 0; sb < DEPTH; sb++) begin : sim_hdr_view
        assign headers[sb] = RAT_HDR_IN_RAM ?
            ((hdr_writer_q[sb] == 2'd2) ? sim_hdr_bank[2][sb] :
             (hdr_writer_q[sb] == 2'd1) ? sim_hdr_bank[1][sb] : sim_hdr_bank[0][sb]) :
            header_hot_q[sb];
    end
`endif
    for (genvar hb = 0; hb < 3; hb++) begin : hdr_rams
        if (hb < DECODE_WIDTH) begin : gen_hdr
            (* ram_style = "distributed" *) logic [HDR_COLD_BITS-1:0] s_ram[DEPTH];
            (* ram_style = "distributed" *) logic [$bits(header_hot_t)-1:0] h_ram[DEPTH];
            (* ram_style = "distributed" *) logic [HDR_BAC_BITS-1:0]  b_ram[DEPTH];
`ifndef SYNTHESIS
            initial for (int i = 0; i < DEPTH; i++) begin
                s_ram[i] = '0;
                h_ram[i] = '0;
                b_ram[i] = '0;
            end
`endif
            // 16L: single-write-port cold/hot/initial-BAC macro header bank for D0/D1/D2.
            always_ff @(posedge clk) begin : write_hdr_ram
                if (reset_n && push && hdr_we[hb]) begin
                    s_ram[hdr_waddr[hb]] <= in_hdr_cold[hb];
                    if (RAT_HDR_IN_RAM)
                        h_ram[hdr_waddr[hb]] <= in_hdr_hot[hb];
                    b_ram[hdr_waddr[hb]] <= in_hdr_bac[hb];
                end
            end
            for (genvar h = 0; h < LANES; h++) begin : read_hdr_ram
                assign head_hdr_bank[hb][h] = header_cold_t'(s_ram[head_index[h]]);
                assign head_hot_bank[hb][h] = RAT_HDR_IN_RAM ? header_hot_t'(h_ram[head_index[h]]) : '0;
                assign head_bac_bank[hb][h] = header_bac_t'(b_ram[head_index[h]]);
            end
`ifndef SYNTHESIS
            for (genvar sb = 0; sb < DEPTH; sb++) begin : sim_hot_mon
                assign sim_hdr_bank[hb][sb] = header_hot_t'(h_ram[sb]);
            end
`endif
        end else begin : no_hdr
            for (genvar h = 0; h < LANES; h++) begin : tie_hdr_ram
                assign head_hdr_bank[hb][h] = '0;
                assign head_hot_bank[hb][h] = '0;
                assign head_bac_bank[hb][h] = '0;
            end
`ifndef SYNTHESIS
            for (genvar sb = 0; sb < DEPTH; sb++) begin : tie_hot_mon
                assign sim_hdr_bank[hb][sb] = '0;
            end
`endif
        end
    end
    begin : bac_resolved_ram
        (* ram_style = "distributed" *) logic [HDR_BAC_BITS-1:0] res_ram[DEPTH];
`ifndef SYNTHESIS
        initial for (int i = 0; i < DEPTH; i++) res_ram[i] = '0;
`endif
        // 17: single-write-port LUTRAM bank for late BAC completion updates.
        always_ff @(posedge clk) begin : write_bac_res_ram
            if (reset_n && bac_comp_we)
                res_ram[bac_comp_idx] <= bac_resolved_pkt;
        end
        for (genvar h = 0; h < LANES; h++) begin : read_bac_res_ram
            assign head_bac_bank[3][h] = header_bac_t'(res_ram[head_index[h]]);
        end
    end
    // Use pre-edge credits. With DEPTH=16 (same RAM32M LUTRAM footprint as DEPTH=8),
    // steady 4-uop RMW pushes alongside 3-wide dequeue absorb 10+ consecutive RMWs
    // without alternating-cycle bubbles. Keep late `clear` off `input_ready`.
    assign input_ready = reset_n && input_slots != 0 &&
        used + USED_BITS'(input_slots) <= USED_BITS'(DEPTH);
    assign push = input_valid && input_ready;
    assign pop = valid & consume;
    assign departing = 3'($countones(pop));
    assign next_head = head_q + PTR_BITS'(departing);
    for (genvar lane = 0; lane < LANES; lane++) begin : heads
        logic sel_bad;
        logic [PTR_BITS-1:0] hi;
        assign head_index[lane] = head_q + PTR_BITS'(lane);
        assign hi = head_index[lane];
        assign sel_bad = row_bad_q[hi];
        // 21H: use pure registered bac_result_present (no late rat_clear/stream_clear
        // cancel cone); allocator already masks allowed with !rat_clear and macro_stop.
        assign head_ready[lane] = sel_bad ||
            !header_pending[hi] || header_complete_present[hi];
        assign valid[lane] = int'(used) > lane && (&head_ready[lane:0]);
        // 20/21: read per-lane Auop/SIMM (and RAT when LANES==1) LUTRAM banks and select latest writer.
        auop_rat_t selected_rat;
        always_comb begin
            if (IN_LANES <= 2) begin
                if (row_writer_q[hi][0]) begin
                    selected_u[lane]    = head_u_bank[1][lane];
                    selected_simm[lane] = head_simm_bank[1][lane];
                    selected_rat        = head_rat_bank[1][lane];
                end else begin
                    selected_u[lane]    = head_u_bank[0][lane];
                    selected_simm[lane] = head_simm_bank[0][lane];
                    selected_rat        = head_rat_bank[0][lane];
                end
            end else begin
                case (row_writer_q[hi])
                    3'd1:    begin selected_u[lane] = head_u_bank[1][lane]; selected_simm[lane] = head_simm_bank[1][lane]; selected_rat = head_rat_bank[1][lane]; end
                    3'd2:    begin selected_u[lane] = head_u_bank[2][lane]; selected_simm[lane] = head_simm_bank[2][lane]; selected_rat = head_rat_bank[2][lane]; end
                    3'd3:    begin selected_u[lane] = head_u_bank[3][lane]; selected_simm[lane] = head_simm_bank[3][lane]; selected_rat = head_rat_bank[3][lane]; end
                    3'd4:    begin selected_u[lane] = head_u_bank[4][lane]; selected_simm[lane] = head_simm_bank[4][lane]; selected_rat = head_rat_bank[4][lane]; end
                    3'd5:    begin selected_u[lane] = head_u_bank[5][lane]; selected_simm[lane] = head_simm_bank[5][lane]; selected_rat = head_rat_bank[5][lane]; end
                    default: begin selected_u[lane] = head_u_bank[0][lane]; selected_simm[lane] = head_simm_bank[0][lane]; selected_rat = head_rat_bank[0][lane]; end
                endcase
            end
        end
        assign uop[lane] = compose_duop(selected_u[lane], RAT_HDR_IN_RAM ? selected_rat : row_rat_q[hi], selected_simm[lane]);
        assign rat_predec[lane] = !STORE_PREDEC ?
            '{int_dec: '{guaranteed_fmask: 6'd0, default: 1'b0}, fp_dec: '0} :
            (RAT_HDR_IN_RAM ? selected_rat.predec : row_rat_q[hi].predec);
        assign feedback_token[lane] = stop_token_q;
        assign first[lane] = row_first_q[hi];
        assign last[lane] = sel_bad ? row_fault_last_q[hi] : row_last_q[hi];
        // Stage 21 — a registered row fault replaces the header presented to
        // ALLOC. No late stage-16 legality signal selects header data or CE.
        // When DECODE_WIDTH == 1, bypass `hdr_writer_q` completely (only bank 0 exists!).
        always_comb begin
            header_cold_t hc;
            header_hot_t  hh;
            header_bac_t  hb;
            if (DECODE_WIDTH == 1) begin
                hc = head_hdr_bank[0][lane];
                hh = head_hot_bank[0][lane];
            end else begin
                case (hdr_writer_q[hi])
                    2'd1:    begin hc = head_hdr_bank[1][lane]; hh = head_hot_bank[1][lane]; end
                    2'd2:    begin hc = head_hdr_bank[2][lane]; hh = head_hot_bank[2][lane]; end
                    default: begin hc = head_hdr_bank[0][lane]; hh = head_hot_bank[0][lane]; end
                endcase
            end
            if (header_complete_present[hi]) begin
                hb = bac_resolved_pkt;
            end else if (DECODE_WIDTH == 1) begin
                hb = (bac_writer_q[hi] == 2'd3) ? head_bac_bank[3][lane] : head_bac_bank[0][lane];
            end else begin
                case (bac_writer_q[hi])
                    2'd1:    hb = head_bac_bank[1][lane];
                    2'd2:    hb = head_bac_bank[2][lane];
                    2'd3:    hb = head_bac_bank[3][lane];
                    default: hb = head_bac_bank[0][lane];
                endcase
            end
            info[lane] = first[lane] ? unpack_header(RAT_HDR_IN_RAM ? hh : header_hot_q[hi], hc, hb) : '0;
            if (first[lane] && sel_bad) begin
                info[lane].count = 5'(row_fault_count_q[hi]);
                info[lane].loads = 0;
                info[lane].stores = 0;
                info[lane].md = 0;
                info[lane].flags_state = 0;
                info[lane].serial = 0;
                info[lane].branch = 0;
                info[lane].conditional = 0;
                info[lane].branch_type = 0;
                info[lane].direct_target = 0;
            end
        end
    end
    // Stage 21: only a departing, nonfaulting stop releases its token.
    always_comb begin
        feedback_pop = 0;
        for (int lane = 0; lane < LANES; lane++)
            feedback_pop |= pop[lane] && !row_bad_q[head_index[lane]] &&
                bank_has_feedback_q[head_index[lane]];
    end
    for (genvar bank = 0; bank < DEPTH; bank++) begin : banks
        logic [2:0] src;
        logic [1:0] hdr_sel;
        logic       w_first;
        // Each pending header names the BAC transaction it awaits, so several
        // branches may be in flight and two instances of one PC are distinct.
        assign header_complete_present[bank] = header_pending[bank] && !row_bad[bank] &&
            bac_result_present &&
            header_tag[bank] == {(bac_result_secondary ? (bac_result.lane2 ? 2'b10 : 2'b01) : 2'b00), bac_result.token};
        assign header_complete[bank] = header_pending[bank] && !row_bad[bank] && bac_result_valid &&
            header_tag[bank] == {(bac_result_secondary ? (bac_result.lane2 ? 2'b10 : 2'b01) : 2'b00), bac_result.token};
        assign src     = bank_source[bank];
        assign hdr_sel = lane_hdr_sel[src];
        assign w_first = input_flow[src][0];
        // 16L: free-slot payload capture gated solely by registered `!bank_live[bank]`
        // (zero reset_n/clear/input_valid/input_ready/bank_valid cones on ~650 FF CE/R pins in synthesis).
        always_ff @(posedge clk) begin : free_slot_rat_hdr_capture
`ifndef SYNTHESIS
            if (!reset_n) begin
                row_rat_q[bank]    <= '0;
                header_hot_q[bank] <= '0;
            end else
`endif
            if (!bank_live[bank] && !RAT_HDR_IN_RAM) begin
                row_rat_q[bank]    <= in_rat[src];
                header_hot_q[bank] <= (hdr_sel == 2'd2) ? in_hdr_hot[2] :
                                      (hdr_sel == 2'd1) ? in_hdr_hot[1] : in_hdr_hot[0];
            end
        end
        // 16L/17: small per-bank control and LUTRAM writer-selector registers.
        always_ff @(posedge clk) begin
            if (!reset_n) begin
                row_bad_q[bank]           <= 1'b0;
                row_first_q[bank]         <= 1'b0;
                row_last_q[bank]          <= 1'b0;
                row_fault_last_q[bank]    <= 1'b0;
                row_fault_count_q[bank]   <= 3'd0;
                row_writer_q[bank]        <= 3'd0;
                hdr_writer_q[bank]        <= 2'd0;
                bac_writer_q[bank]        <= 2'd0;
                bank_has_feedback_q[bank] <= 1'b0;
                header_pending[bank]      <= 1'b0;
                header_tag[bank]          <= 4'd0;
                bank_live[bank]           <= 1'b0;
            end else if (clear) begin
                header_pending[bank]      <= 1'b0;
                bank_live[bank]           <= 1'b0;
            end else begin
                for (int lane = 0; lane < LANES; lane++)
                    if (pop[lane] && head_index[lane] == PTR_BITS'(bank)) bank_live[bank] <= 1'b0;
                if (header_complete[bank]) begin
                    header_pending[bank] <= 1'b0;
                    bac_writer_q[bank]   <= 2'd3;
                end
                if (push && bank_valid[bank]) begin
`ifndef SYNTHESIS
                    assert (!bank_live[bank])
                        else $fatal(1, "Stream queue push overwrote live bank %0d", bank);
`endif
                    bank_live[bank]           <= 1'b1;
                    row_bad_q[bank]           <= input_bad_mask[src];
                    row_first_q[bank]         <= w_first;
                    row_last_q[bank]          <= input_flow[src][1];
                    row_fault_last_q[bank]    <= fault_last[src];
                    row_fault_count_q[bank]   <= fault_count_in;
                    row_writer_q[bank]        <= src;
                    bank_has_feedback_q[bank] <= lane_has_feedback[src];
                    if (w_first) begin
                        hdr_writer_q[bank] <= hdr_sel;
                        bac_writer_q[bank] <= hdr_sel;
                    end
                    header_pending[bank] <= w_first && ((hdr_sel == 2'd2) ?
                        input_bac_pending2 : (hdr_sel == 2'd1) ?
                        input_bac_pending1 : input_bac_pending);
                    header_tag[bank] <= (hdr_sel == 2'd2) ? input_bac_tag2 :
                        (hdr_sel == 2'd1) ? input_bac_tag1 : input_bac_tag;
                end
            end
        end
    end
    // Stage 16/21 edge: update queue occupancy and the shared stop token.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            stop_token_q <= 0;
            head_q <= 0;
            tail_q <= 0;
            used <= 0;
        end else begin
            if (push) begin
                if (!feedback_resident || feedback_pop)
                    stop_token_q <= input_feedback_token;
                assert (incoming != 0 && incoming <= input_slots)
                    else $fatal(1, "Stream queue payload exceeds reserved capacity");
                assert (incoming == input_slots)
                    else $fatal(1, "Stream queue reservation differs from written count");
                assert ((input_bad_mask & ~input_mask) == 0 && !input_bad_mask[4] && !input_bad_mask[5])
                    else $fatal(1, "Queue fault sideband must name full-decoder written lanes");
                assert ((!input_mask[4] ||
                    !z86_pkg::has_ms_feedback(input_uops[4].kind, input_uops[4].op)) &&
                    (!input_mask[5] ||
                    !z86_pkg::has_ms_feedback(input_uops[5].kind, input_uops[5].op)))
                    else $fatal(1, "Simple decoder cannot own MS feedback");
                for (int lane = 0; lane < 6; lane++) begin
                    assert (!input_mask[lane] || input_bad_mask[lane] ||
                        ((!input_uops[lane].a.imm ||
                          input_uops[lane].a.selector inside {LITERAL_ZERO, LITERAL_PAYLOAD}) &&
                         (!input_uops[lane].b.imm ||
                          input_uops[lane].b.selector inside {LITERAL_ZERO, LITERAL_PAYLOAD})))
                        else $fatal(1, "Invalid narrow-uop literal selector");
                    for (int other = 0; other < lane; other++)
                        assert (!(input_mask[lane] && input_mask[other] &&
                            !input_bad_mask[lane] && !input_bad_mask[other] &&
                            z86_pkg::has_ms_feedback(input_uops[lane].kind, input_uops[lane].op) &&
                            z86_pkg::has_ms_feedback(input_uops[other].kind, input_uops[other].op)))
                            else $fatal(1, "Two MS stops in one batch");
                end
`ifndef SYNTHESIS
                if (feedback_push) begin
                    assert (!feedback_resident || feedback_pop)
                        else $fatal(1, "Second MS stop overwrites queued token");
                end
`endif
            end
            if (push) tail_q <= next_tail;
            if (|pop) head_q <= next_head;
            used <= used + (push ? USED_BITS'(incoming) : USED_BITS'(0)) - USED_BITS'(departing);
            assert ((consume & ~valid) == '0 && ((consume + 1'b1) & consume) == '0)
            else $fatal(1, "Stream dequeue without a resident operation: used=%0d consume=%b valid=%b push=%b incoming=%0d",
                used, consume, valid, push, incoming);
            assert (used <= USED_BITS'(DEPTH))
            else $fatal(1, "Stream queue occupancy overflow");
            assert ($countones(bank_live) == int'(used))
                else $fatal(1, "Queue bank ownership disagrees with occupancy");
        end
    end
endmodule
