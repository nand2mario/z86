// Select the youngest preceding store independently for each missing byte (1..8 bytes).
// This block has no transport side effects; the LB captures its result.
// US5588126 Figs. 6–9 separates conflict, eligibility and youngest selection.
// z86 permits byte merging across stores; one-hot winner reductions avoid
// synthesizing a second priority chain after the age comparison.
// Store-only facts arrive precomputed (v14 M2): each store's +1/+2 words,
// registered at STA capture, and relative store age from SB queue positions.
// Shared Stage-40/41 store-side mod-8 physical byte-bank alignment (US5588126 Figs. 5-9),
// evaluated once across all SB entries and consumed by both arrival and retry forwarding.
module store_forward_align
    import z86_pkg::*;
#(
    parameter int STORES = 8,
    parameter bit PREALIGNED_DATA = 1'b0
) (
    input  logic        a20_enable,
    input  logic [31:0] store_address[STORES],
    input  logic [28:0] store_next_qword[STORES],
    input  logic [63:0]       store_data[STORES],
    input  logic [1:0]        store_size[STORES],
    output logic [28:0]       store_qword0[STORES],
    output logic [28:0]       store_qword1[STORES],
    output logic [7:0][7:0]   store_bank_byte[STORES],
    output logic [7:0]        store_bank_valid[STORES]
);
    // 40/41: align each store once into 8 physical addr[2:0] byte banks and
    // two aligned 8-byte physical QWORD tags (`q0`, `q0 + 1` from registered `next_qword`).
    // When `PREALIGNED_DATA=1`, `store_data` is already mod-8 bank-aligned in `store_queue`.
    always_comb begin : align_banks
        logic [3:0] store_bytes;
        logic [2:0] s_off;
        logic [31:0] phys_q0, phys_q1;
        for (int row = 0; row < STORES; row++) begin
            store_bytes = 4'd1 << store_size[row];
            phys_q0 = a20({store_address[row][31:3], 3'b000}, a20_enable);
            phys_q1 = a20({store_next_qword[row], 3'b000}, a20_enable);
            store_qword0[row] = phys_q0[31:3];
            store_qword1[row] = phys_q1[31:3];
            for (int bank = 0; bank < 8; bank++) begin
                s_off = 3'(bank) - store_address[row][2:0];
                store_bank_valid[row][bank] = {1'b0, s_off} < store_bytes;
                store_bank_byte[row][bank] = PREALIGNED_DATA ?
                    store_data[row][bank * 8 +: 8] :
                    store_data[row][s_off * 8 +: 8];
            end
        end
    end
endmodule

// Stage-40/41 bank-aligned store-to-load forwarding checker consuming shared `store_forward_align` outputs.
// Any <=8-byte load or store touches at most two aligned 8-byte QWORDs (`q0`, `q1`), so each store
// performs four 29-bit QWORD comparisons once and selects `{eq00, eq01, eq10, eq11}` per byte bank.
module load_forward_prealigned
    import z86_pkg::*;
#(
    parameter int STORES       = 8,
    parameter bit USE_HEAD_AGE = 1'b0,
    parameter int IDX_BITS     = $clog2(STORES)
) (
    input  logic              a20_enable,
    input  logic              protect_uma,
    input  uop_tag_t          load_tag,
    input  logic [31:0]       load_address,
    input  logic [28:0]       load_next_qword,
    input  logic              load_has_next_qword,
    input  logic [63:0]       load_data,
    input  logic [1:0]        load_size,
    input  logic [7:0]        load_have,
    input  logic [STORES-1:0] store_valid,
    input  logic [STORES-1:0] address_ready,
    input  logic [STORES-1:0] data_ready,
    input  logic [STORES-1:0] store_fence,
    input  uop_tag_t          store_tag[STORES],
    input  logic [31:0]       store_address[STORES],
    input  logic [28:0]       store_next_qword[STORES],
    input  logic [STORES-1:0] store_newer[STORES],
    input  logic [IDX_BITS-1:0] store_head,
    input  logic [28:0]       store_qword0[STORES],
    input  logic [28:0]       store_qword1[STORES],
    input  logic [7:0][7:0]   store_bank_byte[STORES],
    input  logic [7:0]        store_bank_valid[STORES],
    output logic              blocked,
    output logic [7:0]        forwarded_have,
    output logic [63:0]       forwarded_data
);
    logic unused_blocks;
    assign unused_blocks = ^store_next_qword[0][0] ^ (^store_head) ^ (^store_newer[0]);
    logic unknown_address;
    logic [STORES-1:0] address_match[8], winners[8];
    logic [STORES-1:0] missing_data[8];
    logic [STORES-1:0] store_elig, eq00, eq01, eq10, eq11;
    logic [7:0] bank_byte[8];
    logic [7:0] bank_hit;
    logic [28:0] load_q0, load_q1;

    // 40/41: 2-LUT-level 29-bit equality avoids inferring 4-stage CARRY8 chains
    // behind `paged_direct_q -> load_q1` on the MOB-to-DCU forwarding path.
    function automatic logic eq29_no_carry(input logic [28:0] a, input logic [28:0] b);
        logic [9:0] eq_s;
        eq_s[0] = (a[2:0]   == b[2:0]);
        eq_s[1] = (a[5:3]   == b[5:3]);
        eq_s[2] = (a[8:6]   == b[8:6]);
        eq_s[3] = (a[11:9]  == b[11:9]);
        eq_s[4] = (a[14:12] == b[14:12]);
        eq_s[5] = (a[17:15] == b[17:15]);
        eq_s[6] = (a[20:18] == b[20:18]);
        eq_s[7] = (a[23:21] == b[23:21]);
        eq_s[8] = (a[26:24] == b[26:24]);
        eq_s[9] = (a[28:27] == b[28:27]);
        return (&eq_s[4:0]) && (&eq_s[9:5]);
    endfunction

    // 40/41: form load aligned-QWORD physical tags (`q0`, `q1`) and per-store comparisons once.
    always_comb begin : match_blocks
        logic [31:0] l_phys0, l_phys1;
        l_phys0 = a20({load_address[31:3], 3'b000}, a20_enable);
        l_phys1 = a20({load_has_next_qword ? load_next_qword : (load_address[31:3] + 29'd1), 3'b000}, a20_enable);
        load_q0 = l_phys0[31:3];
        load_q1 = l_phys1[31:3];
        for (int row = 0; row < STORES; row++) begin
            store_elig[row] = store_valid[row] && store_tag[row] < load_tag &&
                address_ready[row] && !store_fence[row] &&
                !(protect_uma && store_address[row][31:18] == 14'h0003);
            eq00[row] = eq29_no_carry(load_q0, store_qword0[row]);
            eq01[row] = eq29_no_carry(load_q0, store_qword1[row]);
            eq10[row] = eq29_no_carry(load_q1, store_qword0[row]);
            eq11[row] = eq29_no_carry(load_q1, store_qword1[row]);
        end
    end

    // 40/41: youngest-store selection per physical mod-8 bank, then rotate back to load lanes.
    // When `USE_HEAD_AGE=1`, split circular SB indices into wrapped (`row < store_head`,
    // strictly younger) and unwrapped (`row >= store_head`) segments and run a 3-level
    // parallel 4-bit nibble MSB encoder (zero serial ripple chain) so byte selection
    // maps to one MUXF8 per bit without an 8x12x12 age matrix.
    always_comb begin : forward_bytes
        logic [2:0] l_lane, m_bank;
        logic l_needed, l_wrap, s_wrap, q_match;
        logic [15:0] wrap_mask, dr_pad;
        m_bank = 3'd0;
        unknown_address = 1'b0;
        wrap_mask = 16'd0;
        dr_pad    = 16'd0;
        for (int row = 0; row < STORES; row++) begin
            if (store_valid[row] && store_tag[row] < load_tag &&
                (!address_ready[row] || store_fence[row]))
                unknown_address = 1'b1;
            wrap_mask[row] = (row < int'(store_head));
            dr_pad[row]    = data_ready[row];
        end
        blocked = unknown_address;
        bank_hit = 8'd0;
        for (int bank = 0; bank < 8; bank++) begin
            l_lane = 3'(bank) - load_address[2:0];
            l_needed = ({1'b0, l_lane} < (4'd1 << load_size)) && !load_have[l_lane];
            l_wrap = 3'(bank) < load_address[2:0];
            address_match[bank] = '0;
            for (int row = 0; row < STORES; row++) begin
                s_wrap = 3'(bank) < store_address[row][2:0];
                q_match = l_wrap ? (s_wrap ? eq11[row] : eq10[row]) : (s_wrap ? eq01[row] : eq00[row]);
                if (l_needed && store_elig[row] && store_bank_valid[row][bank] && q_match)
                    address_match[bank][row] = 1'b1;
            end
            if (USE_HEAD_AGE) begin
                logic [15:0]     am_pad, wm_pad;
                logic [3:0]      any_a, any_w, dr_a, dr_w;
                logic [3:0][1:0] msb_a, msb_w;
                logic [1:0]      win_nib, win_lsb;
                logic            use_w, win_found, win_dr;
                logic [IDX_BITS-1:0] win_idx;
                am_pad = 16'd0;
                am_pad[STORES-1:0] = address_match[bank];
                wm_pad = am_pad & wrap_mask;
                // Level 1 (parallel across 4-bit nibbles): MSB index & data_ready per nibble.
                for (int g = 0; g < 4; g++) begin
                    logic [3:0] an, wn, dn;
                    an = am_pad[g*4 +: 4];
                    wn = wm_pad[g*4 +: 4];
                    dn = dr_pad[g*4 +: 4];
                    any_a[g] = |an;
                    any_w[g] = |wn;
                    msb_a[g] = an[3] ? 2'd3 : an[2] ? 2'd2 : an[1] ? 2'd1 : 2'd0;
                    msb_w[g] = wn[3] ? 2'd3 : wn[2] ? 2'd2 : wn[1] ? 2'd1 : 2'd0;
                    dr_a[g]  = an[3] ? dn[3] : an[2] ? dn[2] : an[1] ? dn[1] : dn[0];
                    dr_w[g]  = wn[3] ? dn[3] : wn[2] ? dn[2] : wn[1] ? dn[1] : dn[0];
                end
                // Level 2: select highest matching wrapped nibble, else highest unwrapped nibble.
                use_w     = |any_w;
                win_found = |any_a;
                if (use_w)
                    win_nib = any_w[3] ? 2'd3 : any_w[2] ? 2'd2 : any_w[1] ? 2'd1 : 2'd0;
                else
                    win_nib = any_a[3] ? 2'd3 : any_a[2] ? 2'd2 : any_a[1] ? 2'd1 : 2'd0;
                // Level 3: combine nibble index + local MSB and select winning data_ready.
                case (win_nib)
                    2'd3: begin
                        win_lsb = use_w ? msb_w[3] : msb_a[3];
                        win_dr  = use_w ? dr_w[3]  : dr_a[3];
                    end
                    2'd2: begin
                        win_lsb = use_w ? msb_w[2] : msb_a[2];
                        win_dr  = use_w ? dr_w[2]  : dr_a[2];
                    end
                    2'd1: begin
                        win_lsb = use_w ? msb_w[1] : msb_a[1];
                        win_dr  = use_w ? dr_w[1]  : dr_a[1];
                    end
                    default: begin
                        win_lsb = use_w ? msb_w[0] : msb_a[0];
                        win_dr  = use_w ? dr_w[0]  : dr_a[0];
                    end
                endcase
                win_idx            = IDX_BITS'({win_nib, win_lsb});
                winners[bank]      = '0;
                missing_data[bank] = '0;
                bank_byte[bank]    = store_bank_byte[win_idx][bank];
                if (!unknown_address) begin
                    blocked |= win_found && !win_dr;
                    bank_hit[bank] = win_found && win_dr;
                end
            end else begin
                // Parallel age comparisons, rather than a serial selected-tag chain.
                winners[bank] = address_match[bank];
                for (int row = 0; row < STORES; row++)
                    for (int newer = 0; newer < STORES; newer++)
                        if (address_match[bank][newer] && store_newer[row][newer]) winners[bank][row] = 1'b0;
                bank_byte[bank] = 8'd0;
                missing_data[bank] = winners[bank] & ~data_ready;
                for (int row = 0; row < STORES; row++)
                    bank_byte[bank] |= {8{winners[bank][row] && data_ready[row]}} & store_bank_byte[row][bank];
                if (!unknown_address) begin
                    blocked |= |missing_data[bank];
                    bank_hit[bank] = |(winners[bank] & data_ready);
                end
            end
        end
        forwarded_have = load_have;
        forwarded_data = load_data;
        if (!unknown_address) begin
            for (int lane = 0; lane < 8; lane++) begin
                m_bank = load_address[2:0] + 3'(lane);
                if (bank_hit[m_bank]) begin
                    forwarded_have[lane] = 1'b1;
                    forwarded_data[lane * 8 +: 8] = bank_byte[m_bank];
                end
            end
        end
    end
`ifndef SYNTHESIS
    // Simulation check: SB position order agrees with store tag order and parallel
    // nibble MSB encoder matches serial head-relative scan for every bank.
    always_comb begin
        int unsigned r_dist, o_dist, s_sum;
        logic ref_found, ref_dr;
        logic [IDX_BITS-1:0] ref_idx, s_idx;
        r_dist = 0;
        o_dist = 0;
        s_sum  = 0;
        ref_found = 1'b0;
        ref_dr    = 1'b0;
        ref_idx   = '0;
        s_idx     = '0;
        for (int row = 0; row < STORES; row++)
            if (store_valid[row]) begin
                for (int other = 0; other < STORES; other++)
                    if (store_valid[other] && other != row && (store_tag[other] != 0 || store_tag[row] != 0)) begin
                        if (USE_HEAD_AGE) begin
                            r_dist = (row >= int'(store_head)) ? (row - int'(store_head)) : (row + STORES - int'(store_head));
                            o_dist = (other >= int'(store_head)) ? (other - int'(store_head)) : (other + STORES - int'(store_head));
                            assert ((o_dist > r_dist) == (store_tag[other] > store_tag[row]))
                                else $fatal(1, "SB head-relative order disagrees with store tag order");
                        end else begin
                            assert (store_newer[row][other] == (store_tag[other] > store_tag[row]))
                                else $fatal(1, "SB position order disagrees with store tag order");
                        end
                    end
            end
        if (USE_HEAD_AGE && !unknown_address) begin
            for (int bank = 0; bank < 8; bank++) begin
                ref_found = 1'b0;
                ref_idx   = '0;
                for (int off = 0; off < STORES; off++) begin
                    s_sum = int'(store_head) + off;
                    s_idx = IDX_BITS'(s_sum >= STORES ? s_sum - STORES : s_sum);
                    if (address_match[bank][s_idx]) begin
                        ref_found = 1'b1;
                        ref_idx   = s_idx;
                    end
                end
                ref_dr = data_ready[ref_idx];
                assert (bank_hit[bank] == (ref_found && ref_dr))
                    else $fatal(1, "load_forward parallel nibble bank_hit mismatch");
                if (ref_found && ref_dr)
                    assert (bank_byte[bank] == store_bank_byte[ref_idx][bank])
                        else $fatal(1, "load_forward parallel nibble bank_byte mismatch");
            end
        end
    end
`endif
endmodule

module load_forward
    import z86_pkg::*;
#(
    parameter int STORES = 8
) (
    input  logic              a20_enable,
    input  logic              protect_uma,
    input  uop_tag_t          load_tag,
    input  logic [31:0]       load_address,
    input  logic [63:0]       load_data,
    input  logic [1:0]        load_size,
    input  logic [7:0]        load_have,
    input  logic [STORES-1:0] store_valid,
    input  logic [STORES-1:0] address_ready,
    input  logic [STORES-1:0] data_ready,
    input  logic [STORES-1:0] store_fence,
    input  uop_tag_t          store_tag[STORES],
    input  logic [31:0]       store_address[STORES],
    input  logic [29:0]       store_next_block[STORES],
    input  logic [29:0]       store_third_block[STORES],
    input  logic [STORES-1:0] store_newer[STORES],
    input  logic [63:0]       store_data[STORES],
    input  logic [1:0]        store_size[STORES],
    output logic              blocked,
    output logic [7:0]        forwarded_have,
    output logic [63:0]       forwarded_data
);
    logic [28:0]      store_next_qword[STORES];
    logic [28:0]      store_qword0[STORES];
    logic [28:0]      store_qword1[STORES];
    logic [7:0][7:0]  store_bank_byte[STORES];
    logic [7:0]       store_bank_valid[STORES];
    for (genvar r = 0; r < STORES; r++) begin : derive_next_qword
        assign store_next_qword[r] = store_address[r][2] ?
            store_next_block[r][29:1] : store_third_block[r][29:1];
    end
`ifndef SYNTHESIS
    always_comb
        for (int row = 0; row < STORES; row++)
            if (store_valid[row] && address_ready[row] && !store_fence[row])
                assert (store_next_block[row] == store_address[row][31:2] + 30'd1 &&
                        store_third_block[row] == store_address[row][31:2] + 30'd2)
                    else $fatal(1, "Store +1/+2 word blocks disagree with its address");
`endif
    store_forward_align #(.STORES(STORES)) aligner (
        .a20_enable,
        .store_address,
        .store_next_qword,
        .store_data,
        .store_size,
        .store_qword0,
        .store_qword1,
        .store_bank_byte,
        .store_bank_valid
    );
    load_forward_prealigned #(.STORES(STORES)) checker_inst (
        .a20_enable,
        .protect_uma,
        .load_tag,
        .load_address,
        .load_next_qword    (29'd0),
        .load_has_next_qword(1'b0),
        .load_data,
        .load_size,
        .load_have,
        .store_valid,
        .address_ready,
        .data_ready,
        .store_fence,
        .store_tag,
        .store_address,
        .store_next_qword,
        .store_newer,
        .store_head         ('0),
        .store_qword0,
        .store_qword1,
        .store_bank_byte,
        .store_bank_valid,
        .blocked,
        .forwarded_have,
        .forwarded_data
    );
endmodule
