// Speculative load lifetimes. External request ownership remains in transport.
module load_buffer
    import z86_pkg::*;
    import z86_memory_pkg::*;
#(
    parameter int LOADS             = NL,
    parameter int DATA_BYTES        = 4,
    parameter bit ZERO_LATENCY_RESP = 1,
    parameter bit USE_INDEXED_RESP  = 0,
    parameter bit USE_DATA_RAM      = 0,
    parameter bit OMIT_RETRY_DATA   = 1'b0,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000,
    parameter int INDEX_BITS        = $clog2(LOADS),
    parameter int COUNT_BITS        = $clog2(LOADS + 1)
) (
    input  logic                  clk,
    input  logic                  reset_n,
    input  logic                  clear,
    input  logic                  a20_enable,
    input  logic                  reserve_valid,
    input  logic [COUNT_BITS-1:0] reserve_count,
    input  uop_tag_t              reserve_tags[LOADS],
    output logic                  reserve_ready,
    input  logic                  address_valid,
    input  uop_tag_t              address_tag,
    input  uop_tag_t              address_macrotag,
    input  logic [31:0]           address_value,
    input  logic [31:0]           direct_address_value = 32'd0,
    input  logic [28:0]           address_next_qword,
    input  logic                  address_has_next_qword,
    input  logic [1:0]            address_size,
    input  logic                  address_device,
    input  logic                  address_sign_extend,
    input  logic [2:0]            address_fp_mode = 3'd0,
    input  logic                  address_canceled,
    input  logic                  address_set_cf,
    input  logic                  address_counted,
    input  logic                  address_checked,
    input  logic [63:0]           address_data,
    input  logic [7:0]            address_have,
    input  logic                  forward_valid,
    input  logic [INDEX_BITS-1:0] forward_index,
    input  uop_tag_t              forward_tag,
    input  logic [63:0]           forward_data,
    input  logic [7:0]            forward_have,
    input  logic                  forward_checked,
    input  logic                  accept_valid,
    input  logic [INDEX_BITS-1:0] accept_index,
    input  uop_tag_t              accept_tag,
    input  logic [31:0]           accept_address,
    input  logic                  accept_wide = 1'b0,
    input  logic                  response_valid,
    input  logic [31:0]           response_tag,
    input  logic [INDEX_BITS-1:0] response_slot_fast,
    input  logic [2:0][INDEX_BITS-1:0] response_slot_rep,
    input  logic [DATA_BYTES*8-1:0] response_data,
    output logic                  response_complete,
    output logic [INDEX_BITS-1:0] response_index,
    output writeback_t            response_candidate,
    input  logic                  publish_valid,
    input  logic [INDEX_BITS-1:0] publish_index,
    input  uop_tag_t              publish_tag,
    input  logic                  retire_valid,
    input  uop_tag_t              retire_tag,
    input  logic [4:0]            retire_uops,
    input  logic [INDEX_BITS-1:0] comp_read_idx = '0,
    input  logic [INDEX_BITS-1:0] retry_read_idx = '0,
    output logic [63:0]           comp_read_data,
    output logic [63:0]           retry_read_data,
    output load_entry_t           entries[LOADS],
    output logic [LOADS-1:0]      wait_complete_out,
    output logic [COUNT_BITS-1:0] used,
    output logic [INDEX_BITS-1:0] head      // Oldest row: loads age in position order.
);
    localparam int RESP_IDX_BITS = DATA_BYTES > 4 ? 3 : 2;
    // Split LB state by write role so Stage-42 `accepting` (high-fanout timing cone)
    // only updates the 22-bit dynamic status/fragment struct and never touches the
    // 16-bit tag or 86-bit address/control metadata written at Stage 21 / Stage 41.
    typedef struct packed {
        uop_tag_t    macrotag;
        logic [31:0] address;
        logic [28:0] next_qword;
        logic [1:0]  size;
        logic        device;
        logic        sign_extend;
        logic [2:0]  fp_mode;
        logic        clear_flags;
        logic        cancel_cf;
        logic        q0_cache_on;
        logic        q0_cache_off;
        logic        q1_cache_on;
        logic        q1_cache_off;
    } lb_meta_t;
    typedef struct packed {
        load_phase_t phase;
        logic        forward_checked;
        logic [7:0]  have;
        logic [7:0]  fragment_lanes;
        logic        fragment_bit20;
        logic        fragment_wide;
    } lb_dyn_t;
    uop_tag_t    tag_q[LOADS];
    lb_meta_t    meta_q[LOADS];
    lb_dyn_t     dyn_q[LOADS], dyn_d[LOADS];
    logic [63:0] entries_data_q[LOADS], data_d[LOADS];
    logic [LOADS-1:0] data_we;
    logic [LOADS-1:0] wait_complete_on_q, wait_complete_off_q;
    logic [INDEX_BITS-1:0] tail;
    logic [COUNT_BITS-1:0] release_count;
    logic [LOADS-1:0] releasing, address_match, accepting, publishing, forward_data_we;
    logic [LOADS-1:0] responding, completing;
    logic [LOADS-1:0] waiting, wait_completing, row_wait_tag_hit, row_wait_will_complete;
    (* keep = "true" *) logic any_row_wait_will_complete;
    logic [LOADS-1:0] row_ret_in32;
    logic [4:0]       row_ret_off5[LOADS];
    load_entry_t address_entry[LOADS];
    logic [63:0] merged_data[LOADS];
    logic [7:0]  merged_have[LOADS];
    logic reserving;
    logic [28:0] arr_next_qword;
    (* keep = "true" *) logic [63:0] arr_data;
    (* keep = "true" *) logic [63:0] forward_data_k;
    (* keep = "true" *) logic [63:0] shared_wait_data_k;
    assign forward_data_k     = forward_data;
    logic arr_q0_cache_on, arr_q0_cache_off, arr_q1_cache_on, arr_q1_cache_off;

    // Shared single-instance Stage-42 accept address/lane matcher (accept_index hits at most one row).
    logic [31:0] shared_accept_addr_base;
    logic [28:0] shared_accept_next_qw;
    logic [7:0]  shared_accepted_lanes;
    logic        shared_accept_wait_on, shared_accept_wait_off;
    logic [63:0] shared_accept_merged_data;
    logic [7:0]  shared_accept_merged_have;
    logic        shared_accept_completing;

    // Shared single-instance Stage-81 LB_WAIT response merge (at most one row matches response_tag).
    logic [INDEX_BITS-1:0] resp_wait_index;
    load_entry_t resp_wait_entry;
    logic [63:0] shared_wait_data;
    logic [7:0]  shared_wait_have;
    assign shared_wait_data_k = shared_wait_data;

    function automatic logic [7:0] byte_mask(input logic [1:0] size);
        case (size)
            0: return 8'h01;
            1: return 8'h03;
            2: return 8'h0f;
            default: return 8'hff;
        endcase
    endfunction

    assign reserve_ready = reserve_count <= COUNT_BITS'(LOADS) - used;
    assign reserving = reserve_valid && reserve_ready && !clear;
    // Stage 41/42: compute second physical QWORD, cacheable QWORD flags, and counted-cancel zeroing once at module scope.
    assign arr_next_qword = address_has_next_qword ? address_next_qword : (address_value[31:3] + 29'd1);
    assign arr_data = (address_canceled && address_counted) ? 64'd0 : address_data;
    assign arr_q0_cache_on  = l2_cacheable(a20({address_value[31:3], 3'b000}, 1'b1), CACHEABLE_LIMIT);
    assign arr_q0_cache_off = l2_cacheable(a20({address_value[31:3], 3'b000}, 1'b0), CACHEABLE_LIMIT);
    assign arr_q1_cache_on  = l2_cacheable(a20({arr_next_qword, 3'b000}, 1'b1), CACHEABLE_LIMIT);
    assign arr_q1_cache_off = l2_cacheable(a20({arr_next_qword, 3'b000}, 1'b0), CACHEABLE_LIMIT);

    // 41/42: 3 single-write-port 16x64 distributed LUTRAM banks (`arr`, `fwd`, `wait`)
    // when USE_DATA_RAM=1 (replaces 1,024 data FFs + 1,689 LUTs of 16x 3:1 write muxes).
    logic [63:0] resp_wait_data_ram;
    generate
        if (USE_DATA_RAM) begin : data_lutram_banks
            (* ram_style = "distributed" *) logic [63:0] arr_ram [LOADS];
            (* ram_style = "distributed" *) logic [63:0] fwd_ram [LOADS];
            (* ram_style = "distributed" *) logic [63:0] wait_ram[LOADS];
            logic [1:0] data_bank_q[LOADS];
            logic [INDEX_BITS-1:0] arr_idx;
            logic arr_we, fwd_we, wait_we;
`ifndef SYNTHESIS
            initial for (int i = 0; i < LOADS; i++) begin
                arr_ram[i]  = 64'd0;
                fwd_ram[i]  = 64'd0;
                wait_ram[i] = 64'd0;
            end
`endif
            // 41/42: encode unique arriving slot index and single-port write enables.
            always_comb begin : lb_ram_ctrl
                arr_idx = '0;
                for (int r = 0; r < LOADS; r++)
                    if (address_match[r]) arr_idx |= INDEX_BITS'(r);
                arr_we  = address_valid && (|address_match) && (address_canceled || address_checked);
                fwd_we  = |forward_data_we;
                wait_we = |waiting;
            end
            // 41/42: single-write-port LUTRAM writes and 2-bit per-row bank selector.
            always_ff @(posedge clk) begin : lb_ram_write
                if (!reset_n) begin
                    for (int r = 0; r < LOADS; r++) data_bank_q[r] <= 2'd0;
                end else begin
                    if (arr_we) begin
                        arr_ram[arr_idx]     <= arr_data;
                        data_bank_q[arr_idx] <= 2'd0;
                    end
                    if (fwd_we) begin
                        fwd_ram[forward_index]     <= forward_data_k;
                        data_bank_q[forward_index] <= 2'd1;
                    end
                    if (wait_we) begin
                        wait_ram[resp_wait_index]     <= shared_wait_data_k;
                        data_bank_q[resp_wait_index]  <= 2'd2;
                    end
                end
            end
            wire [INDEX_BITS-1:0] resp_ram_idx = USE_INDEXED_RESP ? response_slot_rep[0] : resp_wait_index;
            assign resp_wait_data_ram = (data_bank_q[resp_ram_idx] == 2'd1) ? fwd_ram[resp_ram_idx] :
                                        (data_bank_q[resp_ram_idx] == 2'd2) ? wait_ram[resp_ram_idx] :
                                        arr_ram[resp_ram_idx];
            assign comp_read_data     = (data_bank_q[comp_read_idx] == 2'd1) ? fwd_ram[comp_read_idx] :
                                        (data_bank_q[comp_read_idx] == 2'd2) ? wait_ram[comp_read_idx] :
                                        arr_ram[comp_read_idx];
            assign retry_read_data    = OMIT_RETRY_DATA ? 64'd0 :
                                        ((data_bank_q[retry_read_idx] == 2'd1) ? fwd_ram[retry_read_idx] :
                                         (data_bank_q[retry_read_idx] == 2'd2) ? wait_ram[retry_read_idx] :
                                         arr_ram[retry_read_idx]);
        end else begin : data_ff_direct
            logic unused_ff_direct;
            assign unused_ff_direct   = ^{forward_index, response_slot_rep[0], retry_read_idx};
            assign resp_wait_data_ram = entries_data_q[resp_wait_index];
            assign comp_read_data     = entries_data_q[comp_read_idx];
            assign retry_read_data    = OMIT_RETRY_DATA ? 64'd0 : entries_data_q[retry_read_idx];
        end
    endgenerate

    // 41/42: assemble public LB view from split tag/meta/dyn FFs and dedicated data FFs.
    for (genvar r = 0; r < LOADS; r++) begin : build_entries
        assign wait_complete_out[r] = (dyn_q[r].phase == LB_WAIT) &&
            (a20_enable ? wait_complete_on_q[r] : wait_complete_off_q[r]);
        always_comb begin : combine_entry
            entries[r] = '0;
            entries[r].phase           = dyn_q[r].phase;
            entries[r].forward_checked = dyn_q[r].forward_checked;
            entries[r].have            = dyn_q[r].have;
            entries[r].fragment_lanes  = dyn_q[r].fragment_lanes;
            entries[r].fragment_bit20  = dyn_q[r].fragment_bit20;
            entries[r].fragment_wide   = dyn_q[r].fragment_wide;
            entries[r].tag             = tag_q[r];
            entries[r].macrotag        = meta_q[r].macrotag;
            entries[r].address         = meta_q[r].address;
            entries[r].next_qword      = meta_q[r].next_qword;
            entries[r].size            = meta_q[r].size;
            entries[r].device          = meta_q[r].device;
            entries[r].sign_extend     = meta_q[r].sign_extend;
            entries[r].fp_mode         = meta_q[r].fp_mode;
            entries[r].clear_flags     = meta_q[r].clear_flags;
            entries[r].cancel_cf       = meta_q[r].cancel_cf;
            entries[r].q0_cacheable    = a20_enable ? meta_q[r].q0_cache_on : meta_q[r].q0_cache_off;
            entries[r].q1_cacheable    = a20_enable ? meta_q[r].q1_cache_on : meta_q[r].q1_cache_off;
`ifdef SYNTHESIS
            entries[r].data            = USE_DATA_RAM ? 64'd0 : entries_data_q[r];
`else
            entries[r].data            = entries_data_q[r];
`endif
        end
    end

    // 93: precompute registered-tag retirement offsets (`retire_tag` is registered `start_tag_q`
    // and 5-bit `retire_uops` spans `0..31`) ahead of late `retire_valid`/`retire_uops` arrival.
    always_comb begin : precompute_release_offsets
        for (int row = 0; row < LOADS; row++) begin
            uop_tag_t delta;
            delta = entries[row].tag - retire_tag;
            row_ret_in32[row] = (entries[row].phase != LB_FREE) && (delta[15:5] == 11'd0);
            row_ret_off5[row] = delta[4:0];
        end
    end

    // 93: select released prefix rows and sum via a single 2-level 16-bit LUT6 popcount.
    always_comb begin : release_prefix
        release_count = '0;
        for (int row = 0; row < LOADS; row++) begin
            releasing[row] = retire_valid && row_ret_in32[row] &&
                (row_ret_off5[row] < retire_uops);
            release_count += COUNT_BITS'(releasing[row]);
        end
    end

    // C7 §7.6.2: data returns to the core while LB status is updated in
    // parallel. When USE_INDEXED_RESP=1, dedicated low-fanout `response_slot_fast`
    // directly indexes only phase/tag/wait_complete (~20 loads vs ~1,000 on `response_tag[19:16]`).
    wire resp_is_load = USE_INDEXED_RESP ? (response_tag[31:29] == 3'b001) : 1'b1;
    wire [INDEX_BITS-1:0] resp_slot = response_tag[16 +: INDEX_BITS];
    wire resp_slot_wait_complete = a20_enable ? wait_complete_on_q[response_slot_fast] : wait_complete_off_q[response_slot_fast];
    assign any_row_wait_will_complete = USE_INDEXED_RESP ?
        (resp_is_load && (entries[response_slot_fast].phase == LB_WAIT) &&
         (entries[response_slot_fast].tag == response_tag[15:0]) && resp_slot_wait_complete) :
        (|row_wait_will_complete);
    assign response_complete = response_valid && any_row_wait_will_complete;

    // 81: compute waiting response slot index separately from data-RAM readout.
    always_comb begin : resp_wait_idx_enc
        if (USE_INDEXED_RESP) begin
            resp_wait_index = response_slot_rep[1];
        end else begin
            resp_wait_index = '0;
            for (int row = 0; row < LOADS; row++)
                if (row_wait_tag_hit[row]) resp_wait_index |= INDEX_BITS'(row);
        end
    end
    // 81/82: select the unique LB_WAIT row matching `response_tag` and run a single 64-bit byte merge.
    always_comb begin : shared_wait_merge
        logic [7:0] w_req;
        logic [2:0] w_log_bit20;
        logic [3:0] w_off;
        logic [RESP_IDX_BITS-1:0] w_byte_idx;
        resp_wait_entry = entries[resp_wait_index];
        w_req = byte_mask(resp_wait_entry.size);
        w_log_bit20[0] = resp_wait_entry.address[20];
        w_log_bit20[1] = resp_wait_entry.address[2] ? resp_wait_entry.next_qword[17] : resp_wait_entry.address[20];
        w_log_bit20[2] = resp_wait_entry.next_qword[17];
        shared_wait_data = USE_DATA_RAM ? resp_wait_data_ram : resp_wait_entry.data;
        shared_wait_have = resp_wait_entry.have;
        w_off = 4'd0;
        w_byte_idx = '0;
        for (int lane = 0; lane < 8; lane++) begin
            w_off = {2'b00, resp_wait_entry.address[1:0]} + 4'(lane);
            if (w_req[lane] && !resp_wait_entry.have[lane] &&
                resp_wait_entry.fragment_lanes[lane] &&
                (a20_enable && w_log_bit20[w_off[3:2]]) == resp_wait_entry.fragment_bit20) begin
                w_byte_idx = RESP_IDX_BITS'({(DATA_BYTES == 8) && resp_wait_entry.fragment_wide &&
                    (resp_wait_entry.address[2] ^ w_off[2]), w_off[1:0]});
                shared_wait_data[lane*8+:8] = response_data[w_byte_idx*8+:8];
                shared_wait_have[lane] = 1'b1;
            end
        end
    end

    // 81/82: format WB candidate from the single shared `wait_merge` result.
    // Drive `.tag` directly from registered `response_tag` and compute `.data`
    // off the tag-compare cone when USE_INDEXED_RESP=1 for 3-cycle load-to-AGU timing.
    always_comb begin : response_bypass
        response_index = USE_INDEXED_RESP ? response_slot_rep[2] : (any_row_wait_will_complete ? resp_wait_index : '0);
        response_candidate = '0;
        response_candidate.tag = uop_tag_t'(response_tag);
        case (resp_wait_entry.size)
            0: response_candidate.data = {32'd0, {24{resp_wait_entry.sign_extend && shared_wait_data[7]}}, shared_wait_data[7:0]};
            1: response_candidate.data = {32'd0, {16{resp_wait_entry.sign_extend && shared_wait_data[15]}}, shared_wait_data[15:0]};
            2: response_candidate.data = {32'd0, shared_wait_data[31:0]};
            default: response_candidate.data = shared_wait_data;
        endcase
        if (any_row_wait_will_complete) begin
            if (resp_wait_entry.clear_flags)
                response_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
            else if (resp_wait_entry.cancel_cf)
                response_candidate.local_flags = '{value: 6'h01, valid: 6'h01};
            else if (resp_wait_entry.size == 2'd3)
                response_candidate.local_flags = '{value: 6'h00, valid: 6'h01};
        end else if (!USE_INDEXED_RESP) begin
            response_candidate.data = 64'd0;
        end
    end

    // 42: single shared accept matcher and LB_WAIT precomputation indexed by `accept_index`.
    // A <=8-byte load spans at most 2 consecutive QWORDs (distinct in bit 3) or 3 consecutive
    // DWORDs (distinct in bits [3:2]), so 2-bit low-address matching identifies the accepted
    // fragment with zero 28-bit CARRY8 comparators (cross-checked by full 28-bit sim assert).
    // Bypass `address_entry[accept_index]` via registered `a_row.phase == LB_RESERVED` for
    // address/next_qword/size/have so late `address_valid` never drives a 16:1 MUXF8 into
    // `wait_complete_{on,off}_q`.
    always_comb begin : shared_accept_match
        load_entry_t a_row;
        logic [1:0]  a_size;
        logic [7:0]  a_req, pre_have, cov_on, cov_off;
        logic        qw0_eq, qw1_eq, d2_same, d2_opp, a_resp_wide;
        logic [2:0]  block_m, a_log_bit20, a_phys_bit20;
        logic [3:0]  a_off;
        logic [RESP_IDX_BITS-1:0] a_byte_idx;
        a_row        = entries[accept_index];
        a_size       = (a_row.phase == LB_RESERVED) ? address_size : a_row.size;
        a_req        = byte_mask(a_size);
        a_resp_wide  = (DATA_BYTES == 8) && accept_wide;
        shared_accept_addr_base = (a_row.phase == LB_RESERVED) ? direct_address_value : a_row.address;
        shared_accept_next_qw   = (a_row.phase == LB_RESERVED) ? arr_next_qword : a_row.next_qword;
        qw0_eq  = shared_accept_addr_base[3] == accept_address[3];
        qw1_eq  = ~qw0_eq;
        d2_same = a_resp_wide || (shared_accept_addr_base[2] == accept_address[2]);
        d2_opp  = a_resp_wide || (shared_accept_addr_base[2] != accept_address[2]);
        block_m[0] = qw0_eq && d2_same;
        block_m[1] = (shared_accept_addr_base[2] ? qw1_eq : qw0_eq) && d2_opp;
        block_m[2] = qw1_eq && d2_same;
        a_log_bit20[0] = shared_accept_addr_base[20];
        a_log_bit20[1] = shared_accept_addr_base[2] ? shared_accept_next_qw[17] : shared_accept_addr_base[20];
        a_log_bit20[2] = shared_accept_next_qw[17];
        a_phys_bit20[0] = a20_enable && a_log_bit20[0];
        a_phys_bit20[1] = a20_enable && a_log_bit20[1];
        a_phys_bit20[2] = a20_enable && a_log_bit20[2];
        shared_accept_merged_data = ZERO_LATENCY_RESP ? address_entry[accept_index].data : 64'd0;
        shared_accept_merged_have = ZERO_LATENCY_RESP ? address_entry[accept_index].have : 8'd0;
        pre_have = forward_data_we[accept_index] ? forward_have :
                   (a_row.phase == LB_RESERVED) ? (address_checked ? address_have : 8'd0) : a_row.have;
        a_off = 4'd0;
        a_byte_idx = '0;
        for (int lane = 0; lane < 8; lane++) begin
            a_off = {2'b00, shared_accept_addr_base[1:0]} + 4'(lane);
            shared_accepted_lanes[lane] = block_m[a_off[3:2]];
            if (ZERO_LATENCY_RESP && a_req[lane] && !address_entry[accept_index].have[lane] &&
                shared_accepted_lanes[lane] && a_phys_bit20[a_off[3:2]] == accept_address[20]) begin
                a_byte_idx = RESP_IDX_BITS'({a_resp_wide &&
                    (shared_accept_addr_base[2] ^ a_off[2]), a_off[1:0]});
                shared_accept_merged_data[lane*8+:8] = response_data[a_byte_idx*8+:8];
                shared_accept_merged_have[lane] = 1'b1;
            end
            cov_on[lane]  = pre_have[lane] ||
                (shared_accepted_lanes[lane] && a_log_bit20[a_off[3:2]] == accept_address[20]);
            cov_off[lane] = pre_have[lane] ||
                (shared_accepted_lanes[lane] && !accept_address[20]);
        end
        shared_accept_completing = ZERO_LATENCY_RESP && ((shared_accept_merged_have & a_req) == a_req);
        shared_accept_wait_on    = (cov_on  & a_req) == a_req;
        shared_accept_wait_off   = (cov_off & a_req) == a_req;
    end

    function automatic logic [INDEX_BITS-1:0] lb_add_wrap(
        input logic [INDEX_BITS-1:0] base_idx,
        input int unsigned delta
    );
        int unsigned sum;
        sum = int'(base_idx) + delta;
        return INDEX_BITS'(sum >= LOADS ? sum - LOADS : sum);
    endfunction
    function automatic logic [INDEX_BITS-1:0] lb_sub_wrap(
        input logic [INDEX_BITS-1:0] idx,
        input logic [INDEX_BITS-1:0] base_idx
    );
        return idx >= base_idx ? (idx - base_idx) :
            INDEX_BITS'(int'(idx) + LOADS - int'(base_idx));
    endfunction

    for (genvar row = 0; row < LOADS; row++) begin : rows
        logic [INDEX_BITS-1:0] allocation_lane;
        logic [7:0] required_bytes;
        logic accept_row_ready, accept_responding, reserving_row, addr_capture_row;
        (* keep = "true" *) logic address_data_we;
        assign allocation_lane = lb_sub_wrap(INDEX_BITS'(row), tail);
        assign reserving_row = reserving && COUNT_BITS'(allocation_lane) < reserve_count;
        assign required_bytes = byte_mask(address_entry[row].size);
        assign address_match[row] = entries[row].phase == LB_RESERVED && entries[row].tag == address_tag;
        assign addr_capture_row = address_valid && address_match[row];
        // MOB guarantees accept_valid only targets forward-checked rows; keep forward_checked
        // off the Stage-42 accept_row_ready cone and verify the contract in simulation below.
        assign accept_row_ready = accept_index == INDEX_BITS'(row) && address_entry[row].phase == LB_READY &&
            entries[row].tag == accept_tag;
        assign accepting[row] = accept_valid && accept_row_ready;
        assign publishing[row] = publish_valid && publish_index == INDEX_BITS'(row) &&
            (entries[row].phase == LB_COMPLETE || wait_completing[row]) && entries[row].tag == publish_tag;

        wire row_tag_match = USE_INDEXED_RESP ?
            (resp_is_load && (INDEX_BITS'(row) == resp_slot) && (entries[row].tag == response_tag[15:0])) :
            (32'(entries[row].tag) == response_tag);
        assign row_wait_tag_hit[row] = entries[row].phase == LB_WAIT && row_tag_match;
        assign row_wait_will_complete[row] = row_wait_tag_hit[row] &&
            (a20_enable ? wait_complete_on_q[row] : wait_complete_off_q[row]);
        assign waiting[row] = response_valid && row_wait_tag_hit[row];
        assign wait_completing[row] = response_valid && row_wait_will_complete[row];

        assign address_data_we = address_valid && address_match[row] && (address_canceled || address_checked);
        assign forward_data_we[row] = forward_valid && forward_index == INDEX_BITS'(row) &&
            entries[row].phase == LB_READY && entries[row].tag == forward_tag;

        // Stage 41: capture AGU address, LOAD.NZ cancellation, and optional same-cycle store-forward result.
        // Gate the 64-bit `arr_data` mux through single-bit `address_data_we` (`keep`) so
        // `address_canceled`, `address_counted`, and `address_checked` do not fan out 1,024 ways.
        always_comb begin : address_capture
            address_entry[row] = entries[row];
            if (address_valid && address_match[row]) begin
                address_entry[row].macrotag = address_macrotag;
                address_entry[row].address = address_value;
                address_entry[row].next_qword = arr_next_qword;
                address_entry[row].size = address_size;
                address_entry[row].device = address_canceled ? 1'b0 : address_device;
                address_entry[row].sign_extend = address_sign_extend;
                address_entry[row].fp_mode = address_fp_mode;
                address_entry[row].clear_flags = address_counted;
                address_entry[row].cancel_cf = (address_canceled && !address_counted) || address_set_cf;
                address_entry[row].phase = LB_READY;
                if (address_canceled) begin
                    address_entry[row].forward_checked = 1;
                    address_entry[row].have = 8'hff;
                    address_entry[row].phase = LB_COMPLETE;
                end else if (address_checked) begin
                    address_entry[row].forward_checked = 1;
                    address_entry[row].have = address_have;
                    if ((address_have & byte_mask(address_size)) == byte_mask(address_size))
                        address_entry[row].phase = LB_COMPLETE;
                end
            end
            address_entry[row].data = address_data_we ? arr_data : entries[row].data;
        end
        assign accept_responding = ZERO_LATENCY_RESP && response_valid && row_tag_match;

`ifndef SYNTHESIS
        // Simulation-only reference check verifying precomputed wait flags, registered-response contract, and shared wait merge.
        if (!ZERO_LATENCY_RESP) begin : check_registered_resp
            always_ff @(posedge clk) if (reset_n && !clear && accepting[row]) begin
                assert (!(response_valid && row_tag_match))
                    else $fatal(1, "LB zero-latency same-edge response arrived with ZERO_LATENCY_RESP=0");
                assert (!waiting[row])
                    else $fatal(1, "LB row simultaneously accepting and waiting with ZERO_LATENCY_RESP=0");
            end
        end
        if (USE_INDEXED_RESP) begin : check_indexed_resp
            always_ff @(posedge clk) if (reset_n && !clear && response_valid && resp_is_load &&
                                         entries[row].phase == LB_WAIT && entries[row].tag == response_tag[15:0]) begin
                assert (INDEX_BITS'(row) == resp_slot)
                    else $fatal(1, "LB indexed response slot %0d diverged from waiting row %0d", resp_slot, row);
            end
        end
        logic [7:0] response_lanes;
        logic response_bit20, response_wide;
        logic [2:0] sim_phys_bit20;
        assign response_lanes = accepting[row] ? shared_accepted_lanes : entries[row].fragment_lanes;
        assign response_bit20 = accepting[row] ? accept_address[20] : entries[row].fragment_bit20;
        assign response_wide = (DATA_BYTES == 8) && (accepting[row] ? accept_wide : entries[row].fragment_wide);
        assign sim_phys_bit20[0] = a20_enable && address_entry[row].address[20];
        assign sim_phys_bit20[1] = a20_enable && (address_entry[row].address[2] ? address_entry[row].next_qword[17] : address_entry[row].address[20]);
        assign sim_phys_bit20[2] = a20_enable && address_entry[row].next_qword[17];
        always_ff @(posedge clk) if (reset_n && !clear && accepting[row]) begin
            logic ref_qw0, ref_qw1;
            assert (address_entry[row].forward_checked || (forward_data_we[row] && forward_checked))
                else $fatal(1, "LB accept fired before forward_checked");
            ref_qw0 = {address_entry[row].address[31:21], address_entry[row].address[19:3]} ==
                      {accept_address[31:21], accept_address[19:3]};
            ref_qw1 = {address_entry[row].next_qword[28:18], address_entry[row].next_qword[16:0]} ==
                      {accept_address[31:21], accept_address[19:3]};
            assert (shared_accept_addr_base == address_entry[row].address &&
                    shared_accept_next_qw == address_entry[row].next_qword &&
                    ((entries[row].phase == LB_RESERVED ? address_size : entries[row].size) == address_entry[row].size) &&
                    ((entries[row].phase == LB_RESERVED ? (address_checked ? address_have : 8'd0) : entries[row].have) == address_entry[row].have) &&
                    (ref_qw0 || ref_qw1))
                else $fatal(1, "LB direct accept address shortcut diverged from address_entry");
        end
        always_ff @(posedge clk) if (reset_n && !clear && entries[row].phase == LB_WAIT) begin
            logic [7:0] ref_req, ref_on, ref_off;
            logic [2:0] ref_b20;
            logic [3:0] ref_off4;
            ref_req = byte_mask(entries[row].size);
            ref_b20[0] = entries[row].address[20];
            ref_b20[1] = entries[row].address[2] ? entries[row].next_qword[17] : entries[row].address[20];
            ref_b20[2] = entries[row].next_qword[17];
            for (int lane = 0; lane < 8; lane++) begin
                ref_off4 = {2'b00, entries[row].address[1:0]} + 4'(lane);
                ref_on[lane]  = entries[row].have[lane] || (entries[row].fragment_lanes[lane] && ref_b20[ref_off4[3:2]] == entries[row].fragment_bit20);
                ref_off[lane] = entries[row].have[lane] || (entries[row].fragment_lanes[lane] && !entries[row].fragment_bit20);
            end
            assert (wait_complete_on_q[row]  == ((ref_on  & ref_req) == ref_req) &&
                    wait_complete_off_q[row] == ((ref_off & ref_req) == ref_req))
                else $fatal(1, "LB precomputed wait_complete_q diverged from LB_WAIT state");
        end
        assign responding[row] = response_valid && row_tag_match &&
            (entries[row].phase == LB_WAIT || accepting[row]);
        assign completing[row] = responding[row] && (merged_have[row] & required_bytes) == required_bytes;
        // Simulation reference merge across both LB_WAIT and same-edge accept cases.
        always_comb begin : response_merge
            logic [3:0] sim_off;
            logic [RESP_IDX_BITS-1:0] merge_byte_idx;
            sim_off = 4'd0;
            merge_byte_idx = '0;
            merged_data[row] = address_entry[row].data;
            merged_have[row] = address_entry[row].have;
            for (int lane = 0; lane < 8; lane++) begin
                sim_off = {2'b00, address_entry[row].address[1:0]} + 4'(lane);
                if (required_bytes[lane] && !address_entry[row].have[lane] &&
                    response_lanes[lane] && sim_phys_bit20[sim_off[3:2]] == response_bit20) begin
                    merge_byte_idx = RESP_IDX_BITS'({response_wide &&
                        (address_entry[row].address[2] ^ sim_off[2]), sim_off[1:0]});
                    merged_data[row][lane*8+:8] = response_data[merge_byte_idx*8+:8];
                    merged_have[row][lane] = 1;
                end
            end
        end
`else
        assign responding[row] = 1'b0;
        assign completing[row] = 1'b0;
        assign merged_data[row] = 64'd0;
        assign merged_have[row] = 8'd0;
`endif

        // Stage 41/42: update 22-bit dynamic LB status/fragment state (`tag_q` and `meta_q` stay off `accepting`).
        always_comb begin : update_entry
            lb_dyn_t non_accept_dyn, accept_dyn;
            non_accept_dyn = '{
                phase:           address_entry[row].phase,
                forward_checked: address_entry[row].forward_checked,
                have:            address_entry[row].have,
                fragment_lanes:  dyn_q[row].fragment_lanes,
                fragment_bit20:  dyn_q[row].fragment_bit20,
                fragment_wide:   dyn_q[row].fragment_wide
            };
            if (forward_data_we[row]) begin
                non_accept_dyn.have = forward_have;
                non_accept_dyn.forward_checked = forward_checked;
                if (forward_checked && (forward_have & required_bytes) == required_bytes)
                    non_accept_dyn.phase = LB_COMPLETE;
            end
            accept_dyn = non_accept_dyn;
            accept_dyn.fragment_lanes = shared_accepted_lanes;
            accept_dyn.fragment_bit20 = accept_address[20];
            accept_dyn.fragment_wide  = (DATA_BYTES == 8) && accept_wide;
            if (accept_responding) begin
                accept_dyn.have  = shared_accept_merged_have;
                accept_dyn.phase = shared_accept_completing ? LB_COMPLETE : LB_READY;
            end else begin
                accept_dyn.phase = LB_WAIT;
            end

            if (waiting[row]) begin
                non_accept_dyn.have  = shared_wait_have;
                non_accept_dyn.phase = wait_completing[row] ? LB_COMPLETE : LB_READY;
            end
            if (publishing[row]) non_accept_dyn.phase = LB_PUBLISHED;
            if (releasing[row])  non_accept_dyn.phase = LB_FREE;
            if (reserving_row) begin
                non_accept_dyn.phase           = LB_RESERVED;
                non_accept_dyn.forward_checked = 1'b0;
                non_accept_dyn.have            = 8'd0;
            end
            dyn_d[row] = accepting[row] ? accept_dyn : non_accept_dyn;
            if (clear) dyn_d[row].phase = LB_FREE;
        end

        // Stage 41/42: update 64-bit LB data payload independently of Stage-21 reservation,
        // Stage-83 publication, Stage-93 retirement, and speculative clear. When
        // ZERO_LATENCY_RESP == 0 (all MOB instances), `accepting` and `waiting` are
        // mutually exclusive and `accept_responding` is identically 0, keeping `accepting`
        // (and Stage-41/42 store-forwarding -> direct_valid) off `entries_data_q/CE`.
        always_comb begin : update_data
            logic [63:0] non_accept_data;
            non_accept_data = address_entry[row].data;
            if (forward_data_we[row]) non_accept_data = forward_data_k;
            if (waiting[row]) non_accept_data = shared_wait_data_k;
            if (ZERO_LATENCY_RESP) begin
                data_d[row] = (accepting[row] && accept_responding) ?
                    shared_accept_merged_data : non_accept_data;
                data_we[row] = address_data_we || forward_data_we[row] ||
                    (accepting[row] ? accept_responding : waiting[row]);
            end else begin
                data_d[row]  = non_accept_data;
                data_we[row] = address_data_we || forward_data_we[row] || waiting[row];
            end
        end

        // Stage 21/41/42/93: register 22-bit dynamic LB status and precomputed wait flags.
        always_ff @(posedge clk) begin : register_dyn_status
            if (!reset_n) begin
                dyn_q[row]               <= '0;
                wait_complete_on_q[row]  <= 1'b0;
                wait_complete_off_q[row] <= 1'b0;
            end else begin
                dyn_q[row] <= dyn_d[row];
                if (accepting[row]) begin
                    wait_complete_on_q[row]  <= shared_accept_wait_on;
                    wait_complete_off_q[row] <= shared_accept_wait_off;
                end
            end
        end

        // Stage 21: capture 16-bit LB tag solely on row reservation.
        always_ff @(posedge clk) begin : register_tag
            if (!reset_n) tag_q[row] <= '0;
            else if (reserving_row) tag_q[row] <= reserve_tags[allocation_lane];
        end

        // Stage 41: capture 86-bit LB address/control metadata solely on AGU arrival
        // (keeps late Stage-21 `reserving_row` off 1,376 metadata FF reset pins; fields
        // are never read while `phase == LB_RESERVED` and are overwritten completely here).
        always_ff @(posedge clk) begin : register_meta
            if (!reset_n) begin
                meta_q[row] <= '0;
            end else if (addr_capture_row) begin
                meta_q[row] <= '{
                    macrotag:    address_macrotag,
                    address:     address_value,
                    next_qword:  arr_next_qword,
                    size:        address_size,
                    device:      address_canceled ? 1'b0 : address_device,
                    sign_extend: address_sign_extend,
                    fp_mode:     address_fp_mode,
                    clear_flags:  address_counted,
                    cancel_cf:    (address_canceled && !address_counted) || address_set_cf,
                    q0_cache_on:  arr_q0_cache_on,
                    q0_cache_off: arr_q0_cache_off,
                    q1_cache_on:  arr_q1_cache_on,
                    q1_cache_off: arr_q1_cache_off
                };
            end
        end

        // Stage 41/42: register 64-bit LB row data payload (omitted in synthesis when USE_DATA_RAM=1).
`ifdef SYNTHESIS
        if (!USE_DATA_RAM) begin : ff_row_data
            always_ff @(posedge clk)
                if (!reset_n) entries_data_q[row] <= 64'd0;
                else if (data_we[row]) entries_data_q[row] <= data_d[row];
        end else begin : ram_row_data_stub
            assign entries_data_q[row] = 64'd0;
        end
`else
        always_ff @(posedge clk)
            if (!reset_n) entries_data_q[row] <= 64'd0;
            else if (data_we[row]) entries_data_q[row] <= data_d[row];
`endif
    end

    // Stage 21/93: advance circular LB head, tail, and occupancy count.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            head <= 0;
            tail <= 0;
            used <= 0;
        end else begin
            head <= lb_add_wrap(head, int'(release_count));
            if (reserving) tail <= lb_add_wrap(tail, int'(reserve_count));
            used <= used - release_count + (reserving ? reserve_count : COUNT_BITS'(0));
        end
    end
    initial
        assert (LOADS >= 2 && LOADS <= 16)
        else $fatal(1, "Load buffer capacity must be in 2..16");
    // Simulation-only LB ownership and merge equivalence checks.
    always @(posedge clk)
        if (reset_n && !clear) begin : invariants
            int occupied, ref_rel_cnt;
            occupied = 0;
            ref_rel_cnt = 0;
            assert (!reserve_valid || reserve_ready)
            else $fatal(1, "Load reservation lacks credit");
            assert (!address_valid || |address_match)
            else $fatal(1, "Load address lacks reserved owner");
            assert (!publish_valid || |publishing)
            else $fatal(1, "Load publication lacks completed owner");
            for (int row = 0; row < LOADS; row++) begin
                logic ref_rel;
                ref_rel = retire_valid && entries[row].phase != LB_FREE &&
                    entries[row].tag >= retire_tag &&
                    entries[row].tag < retire_tag + uop_tag_t'(retire_uops);
                assert (releasing[row] == ref_rel)
                else $fatal(1, "Precomputed LB release disagreed with tag range");
                if (ref_rel) ref_rel_cnt++;
                if (entries[row].phase != LB_FREE) occupied++;
                if (reserving && COUNT_BITS'(lb_sub_wrap(INDEX_BITS'(row), tail)) < reserve_count)
                    assert (!data_we[row])
                    else $fatal(1, "Stage-21 LB reservation collided with a live data write");
                // The registered return assembly must agree with the general
                // merge for every entry it is allowed to publish. Only the
                // same-edge accept case may differ, and there the general merge
                // writes the entry while this one stays silent.
                if (entries[row].phase == LB_WAIT)
                    assert (wait_completing[row] == completing[row] &&
                            (!responding[row] || (shared_wait_data == merged_data[row] &&
                                                  shared_wait_have == merged_have[row])))
                    else $fatal(1, "Registered return assembly disagrees with the load merge");
                if (releasing[row]) begin
                    assert (entries[row].phase == LB_PUBLISHED)
                    else $fatal(1, "Retired load was not published");
                    assert (COUNT_BITS'(lb_sub_wrap(INDEX_BITS'(row), head)) < release_count)
                    else $fatal(1, "Load retirement is not an ordered prefix");
                end
                for (int other = row + 1; other < LOADS; other++)
                assert (entries[row].phase == LB_FREE || entries[other].phase == LB_FREE ||
                        entries[row].tag != entries[other].tag)
                else $fatal(1, "Duplicate load identity");
            end
            assert (int'(release_count) == ref_rel_cnt)
            else $fatal(1, "Precomputed LB release_count disagreed with released rows");
            assert (occupied == int'(used) && used <= COUNT_BITS'(LOADS))
            else $fatal(1, "Load occupancy mismatch");
            if (USE_DATA_RAM) begin
                assert (!ZERO_LATENCY_RESP)
                    else $fatal(1, "LB USE_DATA_RAM requires ZERO_LATENCY_RESP=0");
                if (entries[comp_read_idx].phase == LB_COMPLETE)
                    assert (comp_read_data === entries_data_q[comp_read_idx])
                        else $fatal(1, "LB USE_DATA_RAM comp_read_data mismatch idx=%0d got=%h ref=%h",
                                    comp_read_idx, comp_read_data, entries_data_q[comp_read_idx]);
                if (!OMIT_RETRY_DATA && entries[retry_read_idx].phase == LB_READY && (|entries[retry_read_idx].have))
                    assert (retry_read_data === entries_data_q[retry_read_idx])
                        else $fatal(1, "LB USE_DATA_RAM retry_read_data mismatch idx=%0d got=%h ref=%h",
                                    retry_read_idx, retry_read_data, entries_data_q[retry_read_idx]);
                if (response_valid && entries[resp_wait_index].phase == LB_WAIT && (|entries[resp_wait_index].have))
                    assert (resp_wait_data_ram === entries_data_q[resp_wait_index])
                        else $fatal(1, "LB USE_DATA_RAM resp_wait_data mismatch idx=%0d got=%h ref=%h",
                                    resp_wait_index, resp_wait_data_ram, entries_data_q[resp_wait_index]);
            end
        end
endmodule
