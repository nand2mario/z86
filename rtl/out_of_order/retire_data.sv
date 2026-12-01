// Depth-3 ROB retirement reader with held result payloads.
// Shen & Lipasti §7.5.1.1 / US5721855 Fig. 16: ROB read precedes RRF write.
// Start on successful preflight of a bounded macro or streamed chunk;
// context qualification and first-result capture share the stage-92 edge.
// Each clock may accept a 0/1/2/3 ordered prefix and refill up to three rows
// (including up to two younger prefetched rows for 1+1+1, 2+1, and 1+2).
module retire_data
    import z86_pkg::*;
(
    input  logic                clk,
    input  logic                reset_n,
    input  logic                clear,
    input  logic                start_valid,
    output logic                start_ready,
    output logic                fault_ready,
    input  uop_tag_t            start_tag,
    input  logic [5:0]          start_slot = 6'd0,
    input  uop_tag_t            start_macro,
    input  logic [4:0]          start_count,
    output uop_tag_t            read_tag0,
    output uop_tag_t            read_tag1,
    output uop_tag_t            read_tag2,
    output logic                read_enable0,
    output logic                read_enable1,
    output logic                read_enable2,
    input  rob_entry_t          read_entry0,
    input  rob_entry_t          read_entry1,
    input  rob_entry_t          read_entry2,
    output logic [2:0]          payload_valid,
    input  logic [2:0]          payload_ready,
    output retirement_payload_t payload0,
    output retirement_payload_t payload1,
    output retirement_payload_t payload2,
    output logic [5:0]          payload_slot0,
    output logic [5:0]          payload_slot1,
    output logic [5:0]          payload_slot2,
    input  logic                prefetch_valid,
    input  logic [1:0]          prefetch_count = 2'd0,
    input  uop_tag_t            prefetch_tag,
    input  uop_tag_t            prefetch_macro,
    input  uop_tag_t            prefetch1_macro = '0,
    output logic                walk_active,
    output uop_tag_t            walk_next_tag,
    output logic [5:0]          walk_next_slot,
    output logic                pending
);
    z86_pkg::uop_tag_t macro_tag_q;
    z86_pkg::uop_tag_t next_tag_q;
    logic [5:0] next_slot_q;
    logic [4:0] remaining_q;
    logic [2:0] valid_q;
    retirement_payload_t slot_q[3];
    logic [5:0] slot_rob_q[3];
    uop_tag_t   slot_tag_q[3];
    uop_tag_t   slot_macro_q[3];

    logic [2:0] accept;
    logic [1:0] total_valid, total_accept, kept_count;
    logic [4:0] available;
    logic [4:0] address_count;
    logic [1:0] fill_count, pf_offered, pf_take, total_read;
    z86_pkg::uop_tag_t fill_base;
    logic starting;

    function automatic retirement_payload_t capture(input rob_entry_t entry);
        retirement_payload_t p;
        p.u = entry.u;
        p.tag = entry.tag;
        p.macrotag = entry.macrotag;
        p.data = entry.data;
        p.fp_hi = entry.fp_hi;
        p.flags = entry.flags;
        p.flag_mask = entry.flag_mask;
        p.local_flags = entry.local_flags;
        p.count_packet = entry.count_packet;
        p.irq_shadow = entry.irq_shadow;
        p.suppressed = entry.suppressed;
        return p;
    endfunction

    function automatic logic entry_matches(input rob_entry_t entry, input uop_tag_t tag,
                                           input uop_tag_t expected_macro);
        return entry.valid && entry.done && entry.fault == 0 &&
            entry.macrotag == expected_macro && entry.tag == tag;
    endfunction

    assign payload_valid = valid_q;
    assign payload0 = slot_q[0];
    assign payload1 = slot_q[1];
    assign payload2 = slot_q[2];
    assign payload_slot0 = slot_rob_q[0];
    assign payload_slot1 = slot_rob_q[1];
    assign payload_slot2 = slot_rob_q[2];
    assign walk_active = remaining_q != 0;
    assign walk_next_tag = next_tag_q;
    assign walk_next_slot = next_slot_q;
    assign pending = remaining_q != 0 || |valid_q;

    // 93: fault inspection requires no active retirement payload consumption.
    assign fault_ready = remaining_q == 0 &&
        (!valid_q[0] || slot_q[0].macrotag != macro_tag_q) &&
        (!valid_q[1] || slot_q[1].macrotag != macro_tag_q) &&
        (!valid_q[2] || slot_q[2].macrotag != macro_tag_q);

    // Prefetch leftovers belong to younger macros and may be dropped on start.
    assign start_ready = remaining_q == 0 &&
        (!valid_q[0] || payload_ready[0] || slot_q[0].macrotag != macro_tag_q) &&
        (!valid_q[1] || payload_ready[1] || slot_q[1].macrotag != macro_tag_q) &&
        (!valid_q[2] || payload_ready[2] || slot_q[2].macrotag != macro_tag_q);
    assign starting = start_valid && start_ready;

    assign accept[0] = valid_q[0] && payload_ready[0];
    assign accept[1] = accept[0] && valid_q[1] && payload_ready[1];
    assign accept[2] = accept[1] && valid_q[2] && payload_ready[2];

    assign total_valid  = 2'(valid_q[0]) + 2'(valid_q[1]) + 2'(valid_q[2]);
    assign total_accept = accept[2] ? 2'd3 : accept[1] ? 2'd2 : accept[0] ? 2'd1 : 2'd0;
    assign kept_count   = starting ? 2'd0 : (total_valid - total_accept);

    assign available = starting ? start_count : remaining_q;
    // 92: prepare consecutive addresses from active cursor or next command independently of late ready.
    assign fill_base = remaining_q == 0 ? start_tag : next_tag_q;
    assign address_count = remaining_q == 0 ? start_count : remaining_q;
    assign pf_offered = prefetch_valid ? (prefetch_count == 2'd0 ? 2'd1 : prefetch_count) : 2'd0;

    // 92: determine ordered refill count and up to (RETIRE_LANES-1) younger prefetched rows.
    always_comb begin
        logic [1:0] free, walk, pf_room;
        free = 2'(RETIRE_LANES) - kept_count;
        walk = available < 5'(free) ? 2'(available) : free;
        if (!starting && remaining_q == 0) walk = 0;
        fill_count = walk;
        pf_room = free - walk;
        pf_take = (starting || remaining_q != 0) ?
            (pf_offered < pf_room ? pf_offered : pf_room) : 2'd0;
        total_read = walk + pf_take;
    end

    // 92: whenever `pf_take > 0`, `prefetch_tag == fill_base + address_count`, so
    // ports 0..2 always address consecutive tags `fill_base + 0..2` without waiting
    // on late `start_valid -> prefetch_tag`.
    assign read_tag0 = fill_base;
    assign read_tag1 = fill_base + 16'd1;
    assign read_tag2 = fill_base + 16'd2;
    assign read_enable0 = total_read >= 2'd1;
    assign read_enable1 = (RETIRE_LANES >= 2) && (total_read >= 2'd2);
    assign read_enable2 = (RETIRE_LANES >= 3) && (total_read >= 2'd3);

    // 92: compute compact next-slot muxes explicitly (4:1 per slot instead of dynamic write++ loop)
    // and keep reset/clear off the 3x200-bit payload FFs (`valid_q` gates all slot reads).
    // Preserve active cap*_c nets so Vivado does not clone result_buffer's 3-bank ROB read muxes
    // 3x across slot_q[0..2]; gate unused lanes < RETIRE_LANES so result_buffer prunes dead ports.
    logic [2:0]          next_valid_c, slot_we_c;
    retirement_payload_t cap0_c, cap1_c, cap2_c;
    generate
        if (RETIRE_LANES >= 2) begin : gen_cap0_kept
            (* keep = "true" *) retirement_payload_t cap0_kept;
            assign cap0_kept = capture(read_entry0);
            assign cap0_c    = cap0_kept;
        end else begin : gen_cap0_direct
            assign cap0_c    = capture(read_entry0);
        end
        if (RETIRE_LANES >= 2) begin : gen_cap1
            (* keep = "true" *) retirement_payload_t cap1_kept;
            assign cap1_kept = capture(read_entry1);
            assign cap1_c    = cap1_kept;
        end else begin : no_cap1
            assign cap1_c    = '0;
        end
        if (RETIRE_LANES >= 3) begin : gen_cap2
            (* keep = "true" *) retirement_payload_t cap2_kept;
            assign cap2_kept = capture(read_entry2);
            assign cap2_c    = cap2_kept;
        end else begin : no_cap2
            assign cap2_c    = '0;
        end
    endgenerate
    retirement_payload_t next_slot_c[3];
    logic [5:0]          fill_base_slot_c, rslot0_c, rslot1_c, rslot2_c;
    logic [5:0]          next_slot_rob_c[3];
    uop_tag_t            next_slot_tag_c[3], next_slot_macro_c[3];
    uop_tag_t            rmacro0_c, rmacro1_c, rmacro2_c;
    logic [1:0]          next_total_c;
    assign fill_base_slot_c = remaining_q == 0 ? start_slot : next_slot_q;
    assign rslot0_c = fill_base_slot_c;
    assign rslot1_c = (RETIRE_LANES >= 2) ? rob_add_wrap(fill_base_slot_c, 6'd1) : 6'd0;
    assign rslot2_c = (RETIRE_LANES >= 3) ? rob_add_wrap(fill_base_slot_c, 6'd2) : 6'd0;
    // 92: resolve next-cycle slot ROB indices, tags, and macro tags for both
    // async FF capture (`SYNC_COMMIT_BRAM=0`) and Stage-92L sync BRAM addressing (`SYNC_COMMIT_BRAM=1`).
    always_comb begin : compact_next_slots
        uop_tag_t eff_macro, pf1_macro_eff_c;
        eff_macro       = starting ? start_macro : macro_tag_q;
        pf1_macro_eff_c = (prefetch1_macro != 0) ? prefetch1_macro : prefetch_macro;
        rmacro0_c = (2'd0 < fill_count) ? eff_macro : prefetch_macro;
        rmacro1_c = (RETIRE_LANES >= 2) ? ((2'd1 < fill_count) ? eff_macro : (2'd1 == fill_count ? prefetch_macro : pf1_macro_eff_c)) : '0;
        rmacro2_c = (RETIRE_LANES >= 3) ? ((2'd2 < fill_count) ? eff_macro : (2'd2 == fill_count ? prefetch_macro : pf1_macro_eff_c)) : '0;
        next_total_c = kept_count + total_read;
        next_valid_c = {(RETIRE_LANES >= 3) && (next_total_c >= 2'd3),
                        (RETIRE_LANES >= 2) && (next_total_c >= 2'd2),
                        next_total_c >= 2'd1};
        // Slot 0: kept[0] when kept_count >= 1, else read_entry0.
        if (kept_count != 2'd0) begin
            next_slot_c[0]       = (RETIRE_LANES >= 2 && total_accept == 2'd1) ? slot_q[1]       :
                                   (RETIRE_LANES >= 3 && total_accept == 2'd2) ? slot_q[2]       : slot_q[0];
            next_slot_rob_c[0]   = (RETIRE_LANES >= 2 && total_accept == 2'd1) ? slot_rob_q[1]   :
                                   (RETIRE_LANES >= 3 && total_accept == 2'd2) ? slot_rob_q[2]   : slot_rob_q[0];
            next_slot_tag_c[0]   = (RETIRE_LANES >= 2 && total_accept == 2'd1) ? slot_tag_q[1]   :
                                   (RETIRE_LANES >= 3 && total_accept == 2'd2) ? slot_tag_q[2]   : slot_tag_q[0];
            next_slot_macro_c[0] = (RETIRE_LANES >= 2 && total_accept == 2'd1) ? slot_macro_q[1] :
                                   (RETIRE_LANES >= 3 && total_accept == 2'd2) ? slot_macro_q[2] : slot_macro_q[0];
        end else begin
            next_slot_c[0]       = cap0_c;
            next_slot_rob_c[0]   = rslot0_c;
            next_slot_tag_c[0]   = read_tag0;
            next_slot_macro_c[0] = rmacro0_c;
        end
        // Slot 1: kept[1] when kept_count >= 2, cap0 when kept_count == 1, else cap1.
        if (RETIRE_LANES < 2) begin
            next_slot_c[1]       = '0;
            next_slot_rob_c[1]   = 6'd0;
            next_slot_tag_c[1]   = '0;
            next_slot_macro_c[1] = '0;
        end else if (kept_count >= 2'd2) begin
            next_slot_c[1]       = (RETIRE_LANES >= 3 && total_accept == 2'd1) ? slot_q[2]       : slot_q[1];
            next_slot_rob_c[1]   = (RETIRE_LANES >= 3 && total_accept == 2'd1) ? slot_rob_q[2]   : slot_rob_q[1];
            next_slot_tag_c[1]   = (RETIRE_LANES >= 3 && total_accept == 2'd1) ? slot_tag_q[2]   : slot_tag_q[1];
            next_slot_macro_c[1] = (RETIRE_LANES >= 3 && total_accept == 2'd1) ? slot_macro_q[2] : slot_macro_q[1];
        end else if (kept_count == 2'd1) begin
            next_slot_c[1]       = cap0_c;
            next_slot_rob_c[1]   = rslot0_c;
            next_slot_tag_c[1]   = read_tag0;
            next_slot_macro_c[1] = rmacro0_c;
        end else begin
            next_slot_c[1]       = cap1_c;
            next_slot_rob_c[1]   = rslot1_c;
            next_slot_tag_c[1]   = read_tag1;
            next_slot_macro_c[1] = rmacro1_c;
        end
        // Slot 2: kept[2] (hold) when kept_count == 3, cap0/cap1/cap2 for kept_count == 2/1/0.
        if (RETIRE_LANES < 3) begin
            next_slot_c[2]       = '0;
            next_slot_rob_c[2]   = 6'd0;
            next_slot_tag_c[2]   = '0;
            next_slot_macro_c[2] = '0;
        end else case (kept_count)
            2'd2: begin
                next_slot_c[2]       = cap0_c;
                next_slot_rob_c[2]   = rslot0_c;
                next_slot_tag_c[2]   = read_tag0;
                next_slot_macro_c[2] = rmacro0_c;
            end
            2'd1: begin
                next_slot_c[2]       = cap1_c;
                next_slot_rob_c[2]   = rslot1_c;
                next_slot_tag_c[2]   = read_tag1;
                next_slot_macro_c[2] = rmacro1_c;
            end
            2'd0: begin
                next_slot_c[2]       = cap2_c;
                next_slot_rob_c[2]   = rslot2_c;
                next_slot_tag_c[2]   = read_tag2;
                next_slot_macro_c[2] = rmacro2_c;
            end
            default: begin
                next_slot_c[2]       = slot_q[2];
                next_slot_rob_c[2]   = slot_rob_q[2];
                next_slot_tag_c[2]   = slot_tag_q[2];
                next_slot_macro_c[2] = slot_macro_q[2];
            end
        endcase
        slot_we_c[0] = next_valid_c[0] && (starting || total_accept != 2'd0 || !valid_q[0]);
        slot_we_c[1] = (RETIRE_LANES >= 2) && next_valid_c[1] && (starting || total_accept != 2'd0 || !valid_q[1]);
        slot_we_c[2] = (RETIRE_LANES >= 3) && next_valid_c[2] && (starting || total_accept != 2'd0 || !valid_q[2]);
    end

    // 92 capture / 93 consumption: advance control pointers and valid mask on clock edge.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            macro_tag_q <= 0;
            remaining_q <= 0;
            next_tag_q <= 0;
            next_slot_q <= 6'd0;
            valid_q <= 0;
        end else begin
            automatic logic [4:0] next_remaining;
            automatic uop_tag_t next_next;
            automatic uop_tag_t next_macro;
            automatic uop_tag_t pf1_macro_eff;

            assert (!(payload_ready[1] && !payload_ready[0]) &&
                    !(payload_ready[2] && !payload_ready[1]))
            else $fatal(1, "Retirement data accept must be an ordered prefix");
            if (start_valid)
                assert (start_ready && start_count != 0 && start_count <= 16)
                else $fatal(1, "Invalid or overlapping retirement read command");

            next_macro = starting ? start_macro : macro_tag_q;
            next_remaining = starting ? start_count : remaining_q;
            next_next = starting ? start_tag : next_tag_q;
            pf1_macro_eff = prefetch1_macro != 0 ? prefetch1_macro : prefetch_macro;

            for (int port = 0; port < 3; port++) begin
                automatic logic en;
                automatic uop_tag_t rtag;
                automatic rob_entry_t rentry;
                en = port == 0 ? read_enable0 : port == 1 ? read_enable1 : read_enable2;
                rtag = port == 0 ? read_tag0 : port == 1 ? read_tag1 : read_tag2;
                rentry = port == 0 ? read_entry0 : port == 1 ? read_entry1 : read_entry2;
                if (en) begin
                    if (2'(port) < fill_count) begin
                        assert (entry_matches(rentry, rtag, next_macro))
                        else $fatal(1, "Retirement read%0d lost its completed ROB owner", port);
                        next_next = rtag + 16'd1;
                        next_remaining = next_remaining - 5'd1;
                    end else if (2'(port) == fill_count) begin
                        assert (rtag == prefetch_tag && entry_matches(rentry, prefetch_tag, prefetch_macro))
                        else $fatal(1, "Retirement prefetch0 lost its completed ROB owner");
                    end else begin
                        assert (rtag == (prefetch_tag + 16'd1) &&
                                entry_matches(rentry, prefetch_tag + 16'd1, pf1_macro_eff))
                        else $fatal(1, "Retirement prefetch1 lost its completed ROB owner");
                    end
                end
            end

            macro_tag_q <= next_macro;
            remaining_q <= next_remaining;
            next_tag_q <= next_next;
            if (starting || remaining_q != 0)
                next_slot_q <= rob_add_wrap(starting ? start_slot : next_slot_q, {4'd0, fill_count});
            valid_q <= next_valid_c;
        end
    end

    // 92: resetless CE-gated retirement payload registers (prune lanes >= RETIRE_LANES).
    for (genvar k = 0; k < 3; k++) begin : gen_payload_slots
        if (k < RETIRE_LANES) begin : active_slot
            always_ff @(posedge clk) begin : register_payload_slots
                if (reset_n && !clear && slot_we_c[k]) slot_q[k] <= next_slot_c[k];
            end
            always_ff @(posedge clk) begin : register_payload_rob_slots
                if (!reset_n) begin
                    slot_rob_q[k]   <= 6'd0;
                    slot_tag_q[k]   <= '0;
                    slot_macro_q[k] <= '0;
                end else if (!clear && slot_we_c[k]) begin
                    slot_rob_q[k]   <= next_slot_rob_c[k];
                    slot_tag_q[k]   <= next_slot_tag_c[k];
                    slot_macro_q[k] <= next_slot_macro_c[k];
                end
            end
        end else begin : unused_slot
            assign slot_q[k]       = '0;
            assign slot_rob_q[k]   = 6'd0;
            assign slot_tag_q[k]   = '0;
            assign slot_macro_q[k] = '0;
        end
    end
endmodule
