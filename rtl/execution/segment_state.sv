// 16-entry P6 LSeg file owner: US5517651 Figs. 5/6 and cols. 14-15; chapter 7 §7.5.1.1.
// Holds LSEG_0..LSEG_5 (0..5, with LSEG_1 = flat 4 GB LINSEG), GDTR (6), LDTR (7),
// ES..GS (8..13), IDTR (14) and TR (15), plus cached CS privilege level (CPL)
// preserved across CR0.PE 0->1 transitions (IA-32 Vol. 3 §9.9.1).
// Implements a 2-bank versioned 16x96 distributed LUTRAM (`bank0_ram` / `bank1_ram`
// selected per entry by `committed_bank_q` and `working_dirty_q`) serving four
// indexed read ports (`p2`, `p3`, `source`, `destination`) plus lightweight scalar
// shadows for CS, SS.B, LDTR.P and architectural selectors.
module segment_state
    import z86_pkg::*;
#(
    parameter bit SINGLE_RW_PORT    = 1'b0,
    parameter bit SAME_CYCLE_PUBLISH = 1'b1
) (
    input  logic             clk,
    input  logic             reset_n,
    input  logic             init_valid,
    input  segment_state_t   init_state[6],
    input  logic             start,
    input  logic             retain_owner,
    input  logic             discard,
    input  logic             publish,
    input  logic             checkpoint_publish,
    input  logic             command_valid,
    input  segment_command_t command,
    input  logic [3:0]       source,
    input  logic [3:0]       destination,
    input  logic [3:0]       p2_index = 4'd0,
    input  logic [3:0]       p3_index = 4'd0,
    input  logic [31:0]      field_value,
    input  logic             pe_mode,
    input  logic             vm86_mode,
    input  segment_state_t   built_desc,
    input  logic [1:0]       built_cpl,
    input  logic             cpl_write_valid,
    input  logic [1:0]       cpl_write_value,
    output segment_state_t   p2_seg,
    output segment_state_t   p3_seg,
    output segment_state_t   source_seg,
    output logic [15:0]      committed_selectors[6],
    output segment_state_t   committed_cs,
    output logic             committed_ss_b,
    output segment_state_t   active_cs,
    output logic             active_ss_b,
    output segment_state_t   active_ldtr,
    output logic             active_ldtr_usable,
    output segment_state_t   committed[6],
    output segment_state_t   committed_lseg[16],
    output segment_state_t   active_lseg[16],
    output logic [1:0]       committed_cpl,
    output logic [1:0]       active_cpl,
    output logic [31:0]      cs_base_fast,
    output logic [31:0]      cs_base_p16_fast,
    output logic [3:0][31:0] cs_base_ifu_rep,
    output logic [1:0][31:0] cs_base_p16_ifu_rep,
    output logic             changed,
    output logic             code_changed,
    output logic [31:0]      publish_cs_base
);
    localparam segment_state_t LINSEG_DEFAULT = '{
        selector: 16'h0000, base: 32'h0000_0000, limit: 32'hffff_ffff, access: 16'h4093
    };
    localparam segment_state_t TABLE_DEFAULT = '{
        selector: 16'h0000, base: 32'h0000_0000, limit: 32'h0000_ffff, access: 16'h0082
    };
    localparam segment_state_t TR_DEFAULT = '{
        selector: 16'h0000, base: 32'h0000_0000, limit: 32'h0000_ffff, access: 16'h008b
    };
    localparam segment_state_t CS_RESET_DEFAULT = '{
        selector: 16'hf000, base: 32'hffff_0000, limit: 32'h0000_ffff, access: 16'h009b
    };
    localparam segment_state_t DATA_RESET_DEFAULT = '{
        selector: 16'h0000, base: 32'h0000_0000, limit: 32'h0000_ffff, access: 16'h0093
    };

    (* ram_style = "distributed" *) logic [$bits(segment_state_t)-1:0] lseg_ram[32];
    logic [15:0]    committed_bank_q, bank0_valid_q, bank1_valid_q, working_dirty_q;
`ifdef SYNTHESIS
    segment_state_t init_state_q[6];
    assign init_state_q = '{DATA_RESET_DEFAULT, CS_RESET_DEFAULT, DATA_RESET_DEFAULT,
                            DATA_RESET_DEFAULT, DATA_RESET_DEFAULT, DATA_RESET_DEFAULT};
`else
    segment_state_t init_state_q[6];
`endif

    logic [15:0]    committed_sel_q[6], working_sel_q[6];
    segment_state_t committed_cs_q, working_cs_q;
    (* dont_touch = "true" *) logic [4:0][31:0] cs_base_rep_q;
    (* dont_touch = "true" *) logic [2:0][31:0] cs_base_p16_rep_q;
    logic           committed_ss_b_q, working_ss_b_q;
    segment_state_t committed_ldtr_q, working_ldtr_q;

    logic [1:0]     committed_cpl_q, working_cpl_q, working_cpl_base, next_cpl;
    logic           working_cpl_dirty_q, cpl_cmd_we;
    logic           active, dirty, cmd_we, retained_owner_q;

    logic           use_b1_p2, use_b1_p3, use_b1_src;
    segment_state_t ram_p2, ram_p3, ram_src;
    segment_state_t source_value, dest_base, dest_next, next_cs;

    function automatic segment_state_t default_desc(
        input logic [3:0]     idx,
        input segment_state_t init_st[6]
    );
        if (idx == LSEG_1) return LINSEG_DEFAULT;
        if (idx < 4'd4) return '0;
        if (idx inside {LSEG_GDTR, LSEG_LDTR, LSEG_IDTR}) return TABLE_DEFAULT;
        if (idx == LSEG_TR) return TR_DEFAULT;
`ifdef SYNTHESIS
        if (idx == LSEG_4 || idx == 4'd9) return CS_RESET_DEFAULT;
        if (idx == LSEG_5 || (idx >= 4'd8 && idx <= 4'd13)) return DATA_RESET_DEFAULT;
`else
        if (idx == LSEG_4) return init_st[SEG_CS];
        if (idx == LSEG_5) return init_st[2];
        if (idx >= 4'd8 && idx <= 4'd13) return init_st[3'(idx - 4'd8)];
`endif
        return '0;
    endfunction

    function automatic segment_state_t resolve_active_port(
        input logic [3:0]     idx,
        input segment_state_t ram_d,
        input logic           act,
        input logic [15:0]    dirty_m,
        input logic [15:0]    comm_b,
        input logic [15:0]    b0_v,
        input logic [15:0]    b1_v,
        input segment_state_t init_st[6]
    );
        logic cb, use_work, use_ram;
        segment_state_t res_d;
        cb       = comm_b[idx];
        use_work = act && dirty_m[idx];
        use_ram  = use_work || (idx >= 4'd4 && (cb ? b1_v[idx] : b0_v[idx]));
        res_d    = use_ram ? ram_d : default_desc(idx, init_st);
        if (idx == LSEG_1) begin
            return '{
                selector: use_work ? ram_d.selector : 16'h0000,
                base:     LINSEG_DEFAULT.base,
                limit:    LINSEG_DEFAULT.limit,
                access:   LINSEG_DEFAULT.access
            };
        end
        return res_d;
    endfunction

    // 33: unified 32x96 distributed LUTRAM ({bank, idx}) with asynchronous read ports
    // (`p2`, `source`, plus `p3` when !SHARED_AGU and `destination` when !SINGLE_RW_PORT).
    assign use_b1_p2  = committed_bank_q[p2_index] ^ (active && working_dirty_q[p2_index]);
    assign use_b1_p3  = committed_bank_q[p3_index] ^ (active && working_dirty_q[p3_index]);
    assign use_b1_src = committed_bank_q[source]   ^ (active && working_dirty_q[source]);
    assign ram_p2     = segment_state_t'(lseg_ram[{use_b1_p2, p2_index}]);
    assign ram_src    = segment_state_t'(lseg_ram[{use_b1_src, source}]);

    assign p2_seg     = resolve_active_port(p2_index, ram_p2, active, working_dirty_q, committed_bank_q, bank0_valid_q, bank1_valid_q, init_state_q);
    if (!SHARED_AGU) begin : gen_p3_seg_port
        assign ram_p3 = segment_state_t'(lseg_ram[{use_b1_p3, p3_index}]);
        assign p3_seg = resolve_active_port(p3_index, ram_p3, active, working_dirty_q, committed_bank_q, bank0_valid_q, bank1_valid_q, init_state_q);
    end else begin : no_p3_seg_port
        assign ram_p3 = '0;
        assign p3_seg = '0;
    end
    assign source_seg = resolve_active_port(source, ram_src, active, working_dirty_q, committed_bank_q, bank0_valid_q, bank1_valid_q, init_state_q);

    if (SINGLE_RW_PORT) begin : gen_shared_dst_port
        assign dest_base = source_seg;
    end else begin : gen_separate_dst_port
        logic use_b1_dst;
        segment_state_t ram_dst;
        assign use_b1_dst = committed_bank_q[destination] ^ (active && working_dirty_q[destination]);
        assign ram_dst    = segment_state_t'(lseg_ram[{use_b1_dst, destination}]);
        assign dest_base  = resolve_active_port(destination, ram_dst, active, working_dirty_q, committed_bank_q, bank0_valid_q, bank1_valid_q, init_state_q);
    end

    for (genvar s = 0; s < 6; s++) begin : sel_views
        assign committed_selectors[s] = committed_sel_q[s];
    end
    assign committed_cs       = committed_cs_q;
    assign committed_ss_b     = committed_ss_b_q;
    assign active_cs          = (active && working_dirty_q[LSEG_CS]) ? working_cs_q : committed_cs_q;
    assign active_ss_b        = (active && working_dirty_q[LSEG_SS]) ? working_ss_b_q : committed_ss_b_q;
    assign active_ldtr        = (active && working_dirty_q[LSEG_LDTR]) ? working_ldtr_q : committed_ldtr_q;
    assign active_ldtr_usable = active_ldtr.access[7];

    assign committed_cpl = !pe_mode ? 2'd0 : committed_cpl_q;
    assign active_cpl    = !pe_mode ? 2'd0 : ((active && working_cpl_dirty_q) ? working_cpl_q : committed_cpl_q);
    assign cs_base_fast        = cs_base_rep_q[4];
    assign cs_base_p16_fast    = cs_base_p16_rep_q[2];
    assign cs_base_ifu_rep     = cs_base_rep_q[3:0];
    assign cs_base_p16_ifu_rep = cs_base_p16_rep_q[1:0];

    // 33/93: evaluate one shared command mux on `source` and `destination` LUTRAM ports.
    // Compute `dest_next` unconditionally from `command` (keeping `cmd_we` strictly on
    // LUTRAM/FF write-enables and `cpl_cmd_we`) so late `rat_clear -> launch` never
    // traverses `dest_next -> lseg_ram/I`.
    always_comb begin : eval_command
        working_cpl_base = (start && !active) ? committed_cpl_q :
                           ((active && working_cpl_dirty_q) ? working_cpl_q : committed_cpl_q);
        source_value = source_seg;
        dest_next    = dest_base;
        next_cpl     = working_cpl_base;
        cpl_cmd_we   = 1'b0;
        cmd_we       = command_valid && (active || start) && !discard;
        case (command)
            SEG_SELECTOR: begin
                dest_next.selector = field_value[15:0];
                if (pe_mode && !vm86_mode &&
                    (destination inside {LSEG_ES, LSEG_SS, LSEG_DS, LSEG_FS, LSEG_GS}) &&
                    field_value[15:2] == 14'd0)
                    dest_next.access[7] = 1'b0;
            end
            SEG_INIT_SELECTOR: begin
                dest_next.selector = field_value[15:0];
                dest_next.base     = {12'd0, field_value[15:0], 4'd0};
                dest_next.limit    = 32'h0000_ffff;
            end
            SEG_WRITE_ACCESS: dest_next.access   = field_value[15:0];
            SEG_WRITE_LIMIT:  dest_next.limit    = field_value;
            SEG_WRITE_BASE:   dest_next.base     = field_value;
            SEG_WRITE_LINSEG: dest_next.selector = field_value[15:0];
            SEG_BUILD_REAL: begin
                dest_next.selector = source_value.selector;
                dest_next.base     = {12'd0, source_value.selector, 4'd0};
                if (vm86_mode) begin
                    dest_next.limit  = 32'h0000_ffff;
                    dest_next.access = 16'h00f3;
                end
                if (cmd_we && destination == LSEG_CS) begin
                    next_cpl   = vm86_mode ? 2'd3 : 2'd0;
                    cpl_cmd_we = 1'b1;
                end
            end
            SEG_BUILD_DESC: begin
                dest_next = built_desc;
                if (cmd_we && destination == LSEG_CS) begin
                    next_cpl   = built_cpl;
                    cpl_cmd_we = 1'b1;
                end
            end
            SEG_COPY: dest_next = source_value;
            SEG_LEGACY_REAL: begin
                dest_next.selector = field_value[15:0];
                dest_next.base     = {12'd0, field_value[15:0], 4'd0};
                if (vm86_mode) begin
                    dest_next.limit  = 32'h0000_ffff;
                    dest_next.access = 16'h00f3;
                end
                if (cmd_we && destination == LSEG_CS) begin
                    next_cpl   = vm86_mode ? 2'd3 : 2'd0;
                    cpl_cmd_we = 1'b1;
                end
            end
            default: ;
        endcase
        if (cpl_write_valid && !discard) begin
            next_cpl   = cpl_write_value;
            cpl_cmd_we = 1'b1;
        end
    end

    assign next_cs = (SAME_CYCLE_PUBLISH && cmd_we && destination == LSEG_CS) ? dest_next : active_cs;
    assign changed = SAME_CYCLE_PUBLISH ?
        (((active || start) && !discard &&
          (dirty || (command_valid && destination >= 4'd4) || working_cpl_dirty_q || cpl_cmd_we)) ||
         (cpl_write_valid && !discard)) :
        ((active && !discard && (dirty || working_cpl_dirty_q)) || (cpl_write_valid && !discard));
    // BTB tags are linear code addresses; CS descriptor or CPL change invalidates predictions.
    assign code_changed = SAME_CYCLE_PUBLISH ?
        (changed && (next_cs != committed_cs_q || next_cpl != committed_cpl_q)) :
        ((active && !discard && ((working_dirty_q[LSEG_CS] && working_cs_q != committed_cs_q) ||
                                 (working_cpl_dirty_q && working_cpl_q != committed_cpl_q))) ||
         (cpl_write_valid && !discard && (cpl_write_value != committed_cpl_q)));
    assign publish_cs_base = SAME_CYCLE_PUBLISH ?
        ((active || start) ? next_cs.base : committed_cs_q.base) :
        ((active && working_dirty_q[LSEG_CS]) ? working_cs_q.base : committed_cs_q.base);

    // 33: synchronous single-port write to LUTRAM bank 0 when bank 1 is committed (`committed_bank_q == 1`).
`ifdef Z86_SIM_ARCH_LOAD
    // Simulation-only protected-mode/VM86 descriptor & CPL load for z86_pc portable snapshots.
    int unsigned    sim_seg_req = 0, sim_seg_ack = 0;
    wire            sim_seg_pending = sim_seg_req != sim_seg_ack;
    logic [15:0]    sim_lseg_mask = 16'd0;
    segment_state_t sim_lseg_val[16] = '{default: '0};
    logic [1:0]     sim_cpl_val = 2'd0;
    export "DPI-C" task z86_sim_seg_clear;
    task z86_sim_seg_clear();
        sim_lseg_mask = 16'd0;
        sim_cpl_val = 2'd0;
    endtask
    export "DPI-C" task z86_sim_seg_load;
    task z86_sim_seg_load(input int unsigned idx, selector, base, limit, access);
        if (idx < 16) begin
            sim_lseg_mask[idx[3:0]] = 1'b1;
            sim_lseg_val[idx[3:0]] = '{selector: selector[15:0], base: base, limit: limit, access: access[15:0]};
            if (idx[3:0] == LSEG_CS) begin
                sim_lseg_mask[LSEG_4] = 1'b1;
                sim_lseg_val[LSEG_4]  = '{selector: selector[15:0], base: base, limit: limit, access: access[15:0]};
            end
            if (idx[3:0] == LSEG_SS) begin
                sim_lseg_mask[LSEG_5] = 1'b1;
                sim_lseg_val[LSEG_5]  = '{selector: selector[15:0], base: base, limit: limit, access: access[15:0]};
            end
        end
    endtask
    export "DPI-C" task z86_sim_cpl_commit;
    task z86_sim_cpl_commit(input int unsigned cpl_val);
        sim_cpl_val = cpl_val[1:0];
        sim_seg_req++;
    endtask
`endif
    // 33: synchronous single-port write to unified 32x96 LUTRAM (working bank = !committed_bank_q).
    always_ff @(posedge clk) begin
`ifdef Z86_SIM_ARCH_LOAD
        if (reset_n && init_valid && sim_seg_pending) begin
            for (int i = 0; i < 16; i++)
                if (sim_lseg_mask[i]) lseg_ram[{1'b0, 4'(i)}] <= sim_lseg_val[i];
        end else
`endif
        if (reset_n && !init_valid && cmd_we)
            lseg_ram[{!committed_bank_q[destination], destination}] <= dest_next;
    end

    // 33 working ownership, 93 bank-flip publication, CPL retention and scalar shadows.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
`ifndef SYNTHESIS
            init_state_q <= init_state;
`endif
            for (int s = 0; s < 6; s++) begin
                committed_sel_q[s] <= init_state[s].selector;
                working_sel_q[s]   <= init_state[s].selector;
            end
            committed_cs_q     <= init_state[SEG_CS];
            working_cs_q       <= init_state[SEG_CS];
            for (int r = 0; r < 5; r++) cs_base_rep_q[r]     <= init_state[SEG_CS].base;
            for (int r = 0; r < 3; r++) cs_base_p16_rep_q[r] <= init_state[SEG_CS].base + 32'd16;
            committed_ss_b_q   <= init_state[2].access[14];
            working_ss_b_q     <= init_state[2].access[14];
            committed_ldtr_q   <= TABLE_DEFAULT;
            working_ldtr_q     <= TABLE_DEFAULT;
            committed_bank_q   <= 16'd0;
            bank0_valid_q      <= 16'd0;
            bank1_valid_q      <= 16'd0;
            committed_cpl_q    <= 2'd0;
            working_cpl_q      <= 2'd0;
            working_cpl_dirty_q <= 1'b0;
            working_dirty_q    <= 16'd0;
            active             <= 1'b0;
            dirty              <= 1'b0;
            retained_owner_q   <= 1'b0;
`ifdef Z86_SIM_ARCH_LOAD
            if (reset_n && init_valid && sim_seg_pending) begin
                bank0_valid_q <= sim_lseg_mask;
                for (int s = 0; s < 6; s++) begin
                    if (sim_lseg_mask[8 + s]) begin
                        committed_sel_q[s] <= sim_lseg_val[8 + s].selector;
                        working_sel_q[s]   <= sim_lseg_val[8 + s].selector;
                    end
                end
                if (sim_lseg_mask[LSEG_CS]) begin
                    committed_cs_q <= sim_lseg_val[LSEG_CS];
                    working_cs_q   <= sim_lseg_val[LSEG_CS];
                    for (int r = 0; r < 5; r++) cs_base_rep_q[r]     <= sim_lseg_val[LSEG_CS].base;
                    for (int r = 0; r < 3; r++) cs_base_p16_rep_q[r] <= sim_lseg_val[LSEG_CS].base + 32'd16;
                end
                if (sim_lseg_mask[LSEG_SS]) begin
                    committed_ss_b_q <= sim_lseg_val[LSEG_SS].access[14];
                    working_ss_b_q   <= sim_lseg_val[LSEG_SS].access[14];
                end
                if (sim_lseg_mask[LSEG_LDTR]) begin
                    committed_ldtr_q <= sim_lseg_val[LSEG_LDTR];
                    working_ldtr_q   <= sim_lseg_val[LSEG_LDTR];
                end
                committed_cpl_q <= sim_cpl_val;
                working_cpl_q   <= sim_cpl_val;
                sim_seg_ack     <= sim_seg_req;
            end
`endif
        end else if (discard) begin
            working_dirty_q     <= 16'd0;
            working_cpl_dirty_q <= 1'b0;
            active              <= 1'b0;
            dirty               <= 1'b0;
            retained_owner_q    <= 1'b0;
        end else begin
            if (command_valid) begin
                assert (active || start) else $fatal(1, "Segment command has no private owner");
            end
            if (cmd_we) begin
                if (committed_bank_q[destination])
                    bank0_valid_q[destination] <= 1'b1;
                else
                    bank1_valid_q[destination] <= 1'b1;
                if (destination >= 4'd8 && destination <= 4'd13)
                    working_sel_q[3'(destination - 4'd8)] <= dest_next.selector;
                if (destination == LSEG_CS)
                    working_cs_q <= dest_next;
                if (destination == LSEG_SS)
                    working_ss_b_q <= dest_next.access[14];
                if (destination == LSEG_LDTR)
                    working_ldtr_q <= dest_next;
            end
            if (cpl_cmd_we && !publish) begin
                working_cpl_q <= next_cpl;
            end
            if (publish) begin
                assert (active || start || cpl_write_valid)
                else $fatal(1, "Segment publication has no private owner");
                active              <= 1'b0;
                dirty               <= 1'b0;
                working_cpl_dirty_q <= 1'b0;
                retained_owner_q    <= 1'b0;
            end
            if ((publish || checkpoint_publish) && changed) begin
`ifndef SYNTHESIS
                if (!SAME_CYCLE_PUBLISH)
                    assert (!cmd_we) else $fatal(1, "segment_state SAME_CYCLE_PUBLISH=0 saw publish && cmd_we");
`endif
                for (int i = 4; i < 16; i++) begin
                    if (working_dirty_q[i] || (SAME_CYCLE_PUBLISH && cmd_we && destination == 4'(i)))
                        committed_bank_q[i] <= ~committed_bank_q[i];
                end
                for (int s = 0; s < 6; s++) begin
                    if (SAME_CYCLE_PUBLISH && cmd_we && destination == 4'(8 + s))
                        committed_sel_q[s] <= dest_next.selector;
                    else if (working_dirty_q[8 + s])
                        committed_sel_q[s] <= working_sel_q[s];
                end
                if (SAME_CYCLE_PUBLISH && cmd_we && destination == LSEG_CS) begin
                    committed_cs_q <= dest_next;
                    for (int r = 0; r < 5; r++) cs_base_rep_q[r]     <= dest_next.base;
                    for (int r = 0; r < 3; r++) cs_base_p16_rep_q[r] <= dest_next.base + 32'd16;
                end else if (working_dirty_q[LSEG_CS]) begin
                    committed_cs_q <= working_cs_q;
                    for (int r = 0; r < 5; r++) cs_base_rep_q[r]     <= working_cs_q.base;
                    for (int r = 0; r < 3; r++) cs_base_p16_rep_q[r] <= working_cs_q.base + 32'd16;
                end
                if (SAME_CYCLE_PUBLISH && cmd_we && destination == LSEG_SS)
                    committed_ss_b_q <= dest_next.access[14];
                else if (working_dirty_q[LSEG_SS])
                    committed_ss_b_q <= working_ss_b_q;
                if (SAME_CYCLE_PUBLISH && cmd_we && destination == LSEG_LDTR)
                    committed_ldtr_q <= dest_next;
                else if (working_dirty_q[LSEG_LDTR])
                    committed_ldtr_q <= working_ldtr_q;
                if (SAME_CYCLE_PUBLISH ? cpl_cmd_we : (cpl_write_valid && !discard))
                    committed_cpl_q <= SAME_CYCLE_PUBLISH ? next_cpl : cpl_write_value;
                else if (working_cpl_dirty_q)
                    committed_cpl_q <= working_cpl_q;
            end

            if (start) begin
                assert (!active || publish || retained_owner_q)
                else $fatal(1, "Segment owner overwritten");
                active <= !publish || active;
                dirty  <= !publish && ((active && dirty) || (command_valid && destination >= 4'd4) || cpl_cmd_we);
                if (!publish) working_cpl_dirty_q <= (active && working_cpl_dirty_q) || cpl_cmd_we;
                retained_owner_q <= 1'b0;
            end else if (!publish) begin
                if ((command_valid && destination >= 4'd4) || cpl_cmd_we) begin
                    dirty <= 1'b1;
                    if (cpl_write_valid) active <= 1'b1;
                end
                if (cpl_cmd_we) working_cpl_dirty_q <= 1'b1;
                if (retain_owner && active) retained_owner_q <= 1'b1;
            end

            if (publish) begin
                working_dirty_q <= 16'd0;
            end else if (checkpoint_publish && changed) begin
                working_dirty_q <= {12'd0, (working_dirty_q[3:0] & ((start && !active) ? 4'h0 : 4'hf))} |
                    ((cmd_we && destination < 4'd4) ? (16'd1 << destination) : 16'd0);
            end else begin
                working_dirty_q <= (working_dirty_q & ((start && !active) ? 16'h0000 : 16'hffff)) |
                    (cmd_we ? (16'd1 << destination) : 16'd0);
            end
        end
    end

`ifdef SYNTHESIS
    assign committed      = '{default: '0};
    assign committed_lseg = '{default: '0};
    assign active_lseg    = '{default: '0};
`else
    // Simulation-only full-array reference model and cycle-by-cycle LUTRAM equivalence checks.
    segment_state_t ref_committed_q[4:15], ref_working_q[16], working[16];
    logic [15:0]    ref_dirty_q;

    for (genvar idx = 0; idx < 4; idx++) begin : sim_scratch_committed
        assign committed_lseg[idx] = (idx == int'(LSEG_1)) ? LINSEG_DEFAULT : '0;
    end
    for (genvar idx = 4; idx < 16; idx++) begin : sim_arch_committed
        assign committed_lseg[idx] = ref_committed_q[idx];
    end
    for (genvar s = 0; s < 6; s++) begin : sim_arch_seg
        assign committed[s] = committed_lseg[8 + s];
    end
    for (genvar idx = 0; idx < 4; idx++) begin : sim_scratch_active
        if (idx == int'(LSEG_1)) begin : sim_linseg
            assign active_lseg[idx] = '{
                selector: (active && ref_dirty_q[idx]) ? ref_working_q[idx].selector : 16'h0000,
                base:     LINSEG_DEFAULT.base,
                limit:    LINSEG_DEFAULT.limit,
                access:   LINSEG_DEFAULT.access
            };
        end else begin : sim_temp
            assign active_lseg[idx] = (active && ref_dirty_q[idx]) ? ref_working_q[idx] : '0;
        end
    end
    for (genvar idx = 4; idx < 16; idx++) begin : sim_arch_active
        assign active_lseg[idx] = (active && ref_dirty_q[idx]) ? ref_working_q[idx] : ref_committed_q[idx];
    end
    for (genvar idx = 0; idx < 16; idx++) begin : sim_working_view
        assign working[idx] = active_lseg[idx];
    end

    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            for (int i = 4; i < 16; i++) begin
                ref_committed_q[i] <= default_desc(4'(i), init_state);
            end
`ifdef Z86_SIM_ARCH_LOAD
            if (reset_n && init_valid && sim_seg_pending) begin
                for (int i = 4; i < 16; i++) begin
                    if (sim_lseg_mask[i])
                        ref_committed_q[i] <= sim_lseg_val[i];
                end
            end
`endif
            ref_dirty_q <= 16'd0;
        end else if (discard) begin
            ref_dirty_q <= 16'd0;
        end else begin
            assert (($isunknown(p2_index)    || p2_seg     == active_lseg[p2_index]) &&
                    ($isunknown(p3_index)    || p3_seg     == active_lseg[p3_index]) &&
                    ($isunknown(source)      || source_seg == active_lseg[source]) &&
                    ($isunknown(destination) || (SINGLE_RW_PORT && (!cmd_we || (command inside {SEG_BUILD_DESC, SEG_COPY}))) ||
                     dest_base == active_lseg[destination]))
                else $fatal(1, "LUTRAM segment_state port diverged from reference LSeg");
            assert (committed_cs == committed[SEG_CS] && active_cs == active_lseg[LSEG_CS] &&
                    committed_ss_b == committed[2].access[14] && active_ss_b == active_lseg[LSEG_SS].access[14] &&
                    active_ldtr == active_lseg[LSEG_LDTR] &&
                    active_ldtr_usable == active_lseg[LSEG_LDTR].access[7])
                else $fatal(1, "Scalar segment_state shadow diverged from reference LSeg");
            for (int s = 0; s < 6; s++) begin
                assert (committed_selectors[s] == committed[s].selector)
                    else $fatal(1, "Scalar segment selector diverged from reference LSeg");
            end
            if (cmd_we)
                ref_working_q[destination] <= dest_next;
            if ((publish || checkpoint_publish) && changed) begin
                for (int i = 4; i < 16; i++) begin
                    if (cmd_we && destination == 4'(i))
                        ref_committed_q[i] <= dest_next;
                    else if (ref_dirty_q[i])
                        ref_committed_q[i] <= ref_working_q[i];
                end
            end
            if (publish)
                ref_dirty_q <= 16'd0;
            else
                ref_dirty_q <= (ref_dirty_q & ((start && !active) ? 16'h0000 : 16'hffff)) |
                    (cmd_we ? (16'd1 << destination) : 16'd0);
        end
    end
`endif
endmodule
