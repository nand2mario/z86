// Ordered store owner: allocate at tail, commit in order, drain only the head.
// STA and STD can arrive independently. Senior entries survive speculative clear.
// US5751983 Figs. 6–7 / US5778245 Fig. 2B: STA/STD identify one allocated store
// via rolling 4-bit store_id; paired I/O and MOB_FENCE entries share the FIFO.
module store_queue
    import z86_pkg::*;
    import z86_memory_pkg::*;
#(
    parameter int STORES          = NST,
    parameter int DATA_BYTES      = 4,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000,
    parameter bit PIPELINE_STORES = 1'b0,
    parameter bit USE_RAW_DATA_VALID = 1'b0,
    parameter bit SINGLE_ROTATOR  = 1'b0,
    parameter int INDEX_BITS      = $clog2(STORES),
    parameter int COUNT_BITS      = $clog2(STORES + 1),
    parameter int ACCEPT_BITS     = DATA_BYTES > 4 ? 4 : 3
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        clear,
    input  logic        restart_identity,
    input  logic        a20_enable,
    input  logic        protect_uma,
    input  logic        reserve_valid,
    output logic        reserve_ready,
    input  uop_tag_t    reserve_tag,
    input  uop_tag_t    reserve_macro,
    input  logic [1:0]  reserve_size,
    input  logic [4:0]  reserve_id,
    input  logic        address_valid,
    input  logic        data_valid,
    input  logic        address_valid_raw  = 1'b0,
    input  logic        data_valid_raw     = 1'b0,
    input  logic        data_canceled = 1'b0,
    input  uop_tag_t    address_tag,
    input  uop_tag_t    address_macro,
    input  uop_tag_t    data_macro,
    input  logic [4:0]  address_id,
    input  logic [4:0]  data_id,
    input  logic [1:0]  address_size,
    input  logic        address_fence,
    input  logic        address_cache_maint,
    input  logic        address_canceled,
    input  logic        address_alloc,
    input  logic [31:0] address_value,
    input  logic [28:0] address_next_qword,
    input  logic        address_has_next_qword,
    input  logic [63:0] data_value,
    input  logic        address_device,
    input  logic        commit_valid,
    input  uop_tag_t    commit_macro,
    // A REP element boundary promotes only its own older stores; later
    // elements' stores of the same macro stay speculative (chapter 7 §7.6.3).
    input  logic        commit_bounded,
    input  uop_tag_t    commit_bound,
    input  logic        commit_range = 1'b0,
    input  logic        retire_valid,
    input  uop_tag_t    retire_tag,
    input  logic [4:0]  retire_uops,
    input  logic        spill_request,
    input  uop_tag_t    spill_macro,
    input  logic        memory_drained,
    input  logic        accept_valid,
    input  uop_tag_t    accept_tag,
    input  logic [ACCEPT_BITS-1:0] accept_bytes,
    input  logic        response_valid,
    input  logic [31:0] response_tag,
    input  logic        discard,
    // Serialized scalar I/O owns one non-senior head slot. The separate IO
    // transaction owner releases it only after retaining every acknowledgement.
    input  logic                  output_complete,
    input  uop_tag_t              output_macro,
    output store_entry_t          entries[STORES],
    output logic [COUNT_BITS-1:0] used,
    output logic [COUNT_BITS-1:0] senior_count,
    output logic [INDEX_BITS-1:0] head,
    output logic [INDEX_BITS-1:0] issue_index,
    output logic [3:0]            commit_store_id_next,
    output logic [3:0]            commit_store_id_out,
    output logic                  fragment_valid,
    output logic                  fragment_discard,
    output logic                  fragment_device,
    output logic                  fragment_wide,
    output logic                  fragment_alloc,
    output uop_tag_t              fragment_tag,
    output logic [31:0]           fragment_address,
    output logic [DATA_BYTES*8-1:0] fragment_data,
    output logic [DATA_BYTES-1:0] fragment_be,
    output logic                  dtlb_maint_valid,
    output logic                  dtlb_maint_all,
    output logic [31:0]           dtlb_maint_linear,
    // Self-modifying-code snoop (US5721855 Fig. 4 / US5434987): STA probes L1I
    // tags + recent fetch lines; SAB set match stalls overlapping I-fetches.
    input  logic                  smc_enable = 1'b0,
    input  logic                  smc_resp_valid = 1'b0,
    input  logic                  smc_resp_hit = 1'b0,
    input  logic [INDEX_BITS-1:0] smc_resp_idx = '0,
    input  uop_tag_t              smc_resp_macro = '0,
    input  logic                  smc_resp_last = 1'b0,
    output logic                  smc_block_pair,
    output logic                  smc_senior_wait,
    output logic                  smc_senior_hit,
    output sb_sab_t               sb_sab,
    output logic                  sta_rot_busy
);
    function automatic logic [INDEX_BITS-1:0] sb_add_wrap(
        input logic [INDEX_BITS-1:0] base_idx,
        input int unsigned delta
    );
        int unsigned sum;
        sum = int'(base_idx) + delta;
        return INDEX_BITS'(sum >= STORES ? sum - STORES : sum);
    endfunction
    function automatic logic [INDEX_BITS-1:0] sb_sub_wrap(
        input logic [INDEX_BITS-1:0] idx,
        input logic [INDEX_BITS-1:0] base_idx
    );
        return idx >= base_idx ? (idx - base_idx) :
            INDEX_BITS'(int'(idx) + STORES - int'(base_idx));
    endfunction

    store_entry_t entries_d[STORES], head_entry, issue_entry;
    logic [INDEX_BITS-1:0] tail, commit_cursor, issue_cursor, head_d, tail_d, commit_cursor_d, issue_cursor_d;
    logic [COUNT_BITS-1:0] senior_used, issued_count, used_d, senior_used_d, issued_count_d;
    logic [STORES-1:0] resp_done, resp_done_d;
    logic [3:0] commit_store_id, commit_store_id_d;
    logic [3:0] pending_bytes, pending_bytes_d, response_bytes;
    logic reserving, committing, spill_committing, accepting, accept_pipelined, responding, popping;
    logic resp_is_store_idx, responding_head, responding_pipe, resp_done_pop, popping_pipe, popping_head;
    logic [INDEX_BITS-1:0] resp_idx;
    logic issue_single_frag, issue_can_pipeline;
    logic fence_senior_popping, fence_retire_popping, canceled_senior_popping, canceled_retire_popping, output_releasing;
    logic [3:0] response_progress;
    logic [3:0] total_bytes, issue_total_bytes;
    logic [COUNT_BITS-1:0] commit_count;
    logic [STORES-1:0] commit_rows;
    logic [31:0] linear;
    logic qword_mode;
    logic [3:0] source_byte[DATA_BYTES];

    // 41/42: select SB head and issue entries safely across non-power-of-2 STORES.
    // When !PIPELINE_STORES, issue_cursor == head identically so issue_entry aliases head_entry.
    always_comb begin : select_head_entry
        head_entry  = '0;
        issue_entry = '0;
        for (int s = 0; s < STORES; s++) begin
            if (head == INDEX_BITS'(s)) head_entry = entries[s];
            if (PIPELINE_STORES && issue_cursor == INDEX_BITS'(s)) issue_entry = entries[s];
        end
        if (!PIPELINE_STORES) issue_entry = head_entry;
    end
    assign issue_index  = issue_cursor;
    assign senior_count = senior_used;
    assign reserve_ready = used < COUNT_BITS'(STORES);
    assign reserving = reserve_valid && reserve_ready && !clear;
    // Stage 93: a successful macro (or multi-macro group) promotes its complete consecutive
    // store group on the same publication edge. Evaluate 1-bit eligibility per physical row
    // before rotating by `commit_cursor`, use direct `<=` vs `<` (ROB tags never reach 16'hffff),
    // compute the leading-ones prefix in parallel, and gate with `commit_valid` at the end so
    // `committing` and `commit_rows` never traverse a serial 12-row increment chain.
    (* keep = "true" *) logic [28:0] addr_next_qword;
    assign addr_next_qword = address_value[31:3] + 29'd1;
    logic [STORES-1:0] row_commit_elig, elig_rot, prefix_raw;
    // Stage 93: evaluate per-row eligibility, rotate by commit_cursor, and compute
    // a balanced 2-level quad-tree leading-ones prefix before gating with late commit_valid
    // (avoiding a 10-LUT serial `&elig_rot[s:0]` ripple chain into `commit_store_id_next`/`senior`).
    for (genvar s = 0; s < STORES; s++) begin : commit_elig_gen
        assign row_commit_elig[s] = entries[s].valid && !entries[s].senior &&
            (commit_range || entries[s].macrotag == commit_macro) &&
            (!(commit_range || commit_bounded) ||
             (commit_range ? (entries[s].tag <= commit_bound) : (entries[s].tag < commit_bound)));
        assign elig_rot[s] = row_commit_elig[sb_add_wrap(commit_cursor, s)];
    end
    localparam int COMMIT_QUADS = (STORES + 3) / 4;
    (* keep = "true" *) logic [COMMIT_QUADS-1:0] commit_quad_all;
    for (genvar q = 0; q < COMMIT_QUADS; q++) begin : commit_quad_gen
        localparam int QLO = q * 4;
        localparam int QHI = ((q * 4 + 3) < STORES) ? (q * 4 + 3) : (STORES - 1);
        assign commit_quad_all[q] = &elig_rot[QHI:QLO];
    end
    for (genvar s = 0; s < STORES; s++) begin : commit_prefix_gen
        localparam int Q = s / 4;
        localparam int QLO = Q * 4;
        if (Q == 0) begin : q0
            assign prefix_raw[s] = &elig_rot[s:0];
        end else begin : qn
            assign prefix_raw[s] = (&commit_quad_all[Q-1:0]) && (&elig_rot[s:QLO]);
        end
        // Direct inverse-index lookup avoids a 12-stage variable-index scatter chain.
        assign commit_rows[s] = commit_valid && prefix_raw[sb_sub_wrap(INDEX_BITS'(s), commit_cursor)];
    end
    always_comb begin : commit_prefix_calc
        logic [COUNT_BITS-1:0] count_raw;
        count_raw = '0;
        for (int offset = 0; offset < STORES; offset++) begin
            logic last_one;
            last_one = prefix_raw[offset] && ((offset == STORES - 1) || !prefix_raw[offset + 1]);
            count_raw |= {COUNT_BITS{last_one}} & COUNT_BITS'(offset + 1);
        end
        commit_count = commit_valid ? count_raw : '0;
    end
    logic has_retired_fence;
    // Stage 93: a ROB-retired MOB_FENCE commands older ROB-retired stores ahead of it to drain.
    always_comb begin : detect_retired_fence
        has_retired_fence = 1'b0;
        for (int s = 0; s < STORES; s++) begin
            if (entries[s].valid && !entries[s].senior && entries[s].fence &&
                entries[s].ar && entries[s].dr && entries[s].std_retired && entries[s].sta_retired)
                has_retired_fence = 1'b1;
        end
    end
    assign committing = commit_valid && elig_rot[0];
    // Stage 93 (E242): when a >NST-store streaming instruction (e.g. ENTER L>=8)
    // stalls at full SB capacity, a ROB-retired MOB_FENCE waits behind older
    // retired stores (e.g. TSS save before locked GDT busy-bit RMW), or a retired
    // CACHE_MAINT fence reaches head mid-flow, promote the oldest ROB-retired
    // head entry to senior so it drains or fires DTLB maintenance from senior state.
    assign spill_committing = !committing && !clear && senior_used == 0 && commit_cursor == head &&
        head_entry.valid && !head_entry.senior && !head_entry.canceled &&
        head_entry.ar && head_entry.dr && head_entry.std_retired && head_entry.sta_retired &&
        (head_entry.cache_maint ||
         (!head_entry.fence &&
          ((spill_request && used == COUNT_BITS'(STORES) && head_entry.macrotag == spill_macro) ||
           has_retired_fence)));
    assign accepting = accept_valid && fragment_valid && accept_tag == issue_entry.tag;
    assign accept_pipelined = accepting && issue_can_pipeline;
    assign resp_is_store_idx = response_valid && (response_tag[31:30] == 2'b01);
    assign resp_idx = INDEX_BITS'(response_tag[16 +: INDEX_BITS]);
    assign responding_head = (issued_count == '0) && !accept_pipelined && response_valid &&
        head_entry.valid && head_entry.senior && !head_entry.fence && !head_entry.canceled &&
        (head_entry.pending || accepting) &&
        (resp_is_store_idx ? (resp_idx == head) : (response_tag == 32'(head_entry.tag)));
    assign responding_pipe = PIPELINE_STORES && resp_is_store_idx && (issued_count != '0 || accept_pipelined) &&
        (int'(resp_idx) < STORES) &&
        entries[resp_idx].valid && entries[resp_idx].senior && !entries[resp_idx].fence && !entries[resp_idx].canceled &&
        (entries[resp_idx].pending || (accept_pipelined && resp_idx == issue_cursor));
    assign responding = responding_head || responding_pipe;
    assign response_bytes = head_entry.pending ? pending_bytes : 4'(accept_bytes);
    assign response_progress = head_entry.progress + response_bytes;
    assign total_bytes = (head_entry.fence || head_entry.canceled) ? 4'd0 : (4'd1 << head_entry.size);
    assign issue_total_bytes = (issue_entry.fence || issue_entry.canceled) ? 4'd0 : (4'd1 << issue_entry.size);
    assign fence_senior_popping = head_entry.valid && head_entry.senior && head_entry.fence &&
        head_entry.ar && head_entry.dr && memory_drained;
    assign fence_retire_popping = !clear && !committing && used != 0 && senior_used == 0 && commit_cursor == head &&
        head_entry.valid && !head_entry.senior && head_entry.fence && !head_entry.cache_maint &&
        head_entry.ar && head_entry.dr && head_entry.std_retired && head_entry.sta_retired && memory_drained;
    assign canceled_senior_popping = head_entry.valid && head_entry.senior && head_entry.canceled &&
        head_entry.ar && head_entry.dr;
    assign canceled_retire_popping = !clear && !committing && used != 0 && senior_used == 0 && commit_cursor == head &&
        head_entry.valid && !head_entry.senior && head_entry.canceled &&
        head_entry.ar && head_entry.dr && head_entry.std_retired && head_entry.sta_retired;
    assign output_releasing = output_complete && used != 0 && senior_used == 0 && commit_cursor == head &&
        head_entry.valid && !head_entry.senior && head_entry.macrotag == output_macro &&
        head_entry.dr && !head_entry.ar && !head_entry.pending;
    assign resp_done_pop = (issued_count != '0) && resp_done[head];
    assign popping_pipe = resp_done_pop || (responding_pipe && resp_idx == head);
    assign popping_head = (responding_head && response_progress == total_bytes) ||
        (discard && fragment_valid && !accepting && issued_count == '0);
    assign popping = popping_pipe || popping_head;

    // Stage 42: all fragment inputs are registered queue state. `entries[row].data`
    // is pre-aligned mod-8 on STA/STD capture, so physical byte `lane` (qword mode)
    // or `{linear[2], lane[1:0]}` (32-bit mode) reads directly without a barrel rotator.
    // Cacheable stores use 64-bit aligned-qword presentation when DATA_BYTES == 8;
    // uncached/device stores stay 32-bit DWORDs. When PIPELINE_STORES=1, single-fragment
    // non-device senior stores stream out of issue_cursor at 1/cycle while head pops in order.
    always_comb begin : fragment
        logic [3:0] prog_q_off;
        prog_q_off = {1'b0, issue_entry.address[2:0]} + issue_entry.progress;
        linear = a20(prog_q_off[3] ?
            {issue_entry.next_qword, prog_q_off[2:0]} :
            {issue_entry.address[31:3], prog_q_off[2:0]}, a20_enable);
        fragment_tag = issue_entry.tag;
        fragment_device = issue_entry.device;
        fragment_discard = protect_uma && linear[31:18] == 14'h0003;
        qword_mode = (DATA_BYTES == 8) && !issue_entry.device && !fragment_discard &&
            l2_cacheable(linear, CACHEABLE_LIMIT);
        issue_single_frag = (issue_entry.progress == 4'd0) &&
            (qword_mode ? ({1'b0, linear[2:0]} + issue_total_bytes <= 4'd8)
                        : ({2'b00, linear[1:0]} + issue_total_bytes <= 4'd4));
        issue_can_pipeline = PIPELINE_STORES && issue_single_frag &&
            !issue_entry.device && !fragment_discard;
        fragment_valid = (issued_count < senior_used) &&
            issue_entry.valid && issue_entry.senior && !issue_entry.fence && !issue_entry.canceled &&
            issue_entry.ar && issue_entry.dr && issue_entry.smc_checked &&
            !issue_entry.pending && !resp_done[issue_cursor] &&
            (issued_count == '0 || issue_can_pipeline);
        fragment_wide = qword_mode;
        fragment_alloc = qword_mode && issue_entry.alloc_line;
        fragment_address = qword_mode ? (linear & 32'hffff_fff8) : (linear & 32'hffff_fffc);
        fragment_data = '0;
        fragment_be = '0;
        source_byte = '{default: 4'd0};
        if (qword_mode) begin
            for (int lane = 0; lane < DATA_BYTES; lane++) begin
                source_byte[lane] = 4'(lane) + issue_entry.progress - {1'b0, linear[2:0]};
                if (lane >= int'(linear[2:0]) && source_byte[lane] < issue_total_bytes) begin
                    fragment_be[lane] = 1'b1;
                    fragment_data[lane*8+:8] = issue_entry.data[lane*8+:8];
                end
            end
        end else begin
            for (int lane = 0; lane < 4; lane++) begin
                source_byte[lane] = 4'(lane) + issue_entry.progress - {2'b00, linear[1:0]};
                if (lane >= int'(linear[1:0]) && source_byte[lane] < issue_total_bytes) begin
                    fragment_be[lane] = 1'b1;
                    fragment_data[lane*8+:8] = linear[2] ?
                        issue_entry.data[(lane + 4)*8+:8] :
                        issue_entry.data[lane*8+:8];
                end
            end
        end
    end

    // Stage 93: fire ordered DTLB maintenance from senior head state once older stores drain.
    // Drive linear page address directly from registered head state to keep DTLB LUTRAM reads fast.
    always_comb begin : dtlb_maint_decode
        dtlb_maint_valid  = 1'b0;
        dtlb_maint_all    = 1'b0;
        dtlb_maint_linear = {head_entry.address[31:12], 12'd0};
        if (fence_senior_popping && head_entry.cache_maint) begin
            if (head_entry.address == 32'd4) begin
                dtlb_maint_valid = 1'b1;
                dtlb_maint_all   = 1'b1;
            end else if (head_entry.address[2:0] == 3'd5) begin
                dtlb_maint_valid = 1'b1;
                dtlb_maint_all   = 1'b0;
            end
        end
    end

    // Stages 21/4x/93: reservation, operand arrival and senior-store ownership.
    // Evaluate raw STA/STD match vectors outside `queue_state` so `sta_rot_busy`
    // has zero false combinational sensitivity to `data_valid`.
    logic [STORES-1:0] addr_hit_vec, sta_data_rot_vec, sta_data_rot_fast_vec, sta_rot_raw_vec;
    logic [STORES-1:0] data_hit_vec, data_write_fast_vec, data_match_raw_vec;
    logic [STORES-1:0] row_addr_match_vec;
    logic              eff_addr_raw_in, eff_data_raw_in;
    logic              addr_tag_retiring;
    uop_tag_t          addr_ret_delta, retire_end_tag;
    assign eff_addr_raw_in   = USE_RAW_DATA_VALID ? address_valid_raw : address_valid;
    assign eff_data_raw_in   = USE_RAW_DATA_VALID ? data_valid_raw    : data_valid;
    assign retire_end_tag    = retire_tag + uop_tag_t'(retire_uops);
    assign addr_ret_delta    = address_tag - retire_tag;
    assign addr_tag_retiring = retire_valid && (addr_ret_delta[15:5] == 11'd0) && (addr_ret_delta[4:0] < retire_uops);
    for (genvar r = 0; r < STORES; r++) begin : raw_match_vecs
        assign row_addr_match_vec[r]    = entries[r].valid && !entries[r].senior &&
            entries[r].macrotag == address_macro && entries[r].store_id[3:0] == address_id[3:0];
        assign data_match_raw_vec[r]    = entries[r].valid && !entries[r].senior &&
            entries[r].macrotag == data_macro && entries[r].store_id[3:0] == data_id[3:0];
        assign sta_rot_raw_vec[r]       = eff_addr_raw_in && row_addr_match_vec[r] && !entries[r].ar &&
            !address_canceled && !address_fence;
        assign sta_data_rot_fast_vec[r] = sta_rot_raw_vec[r] && entries[r].dr;
        assign data_write_fast_vec[r]   = eff_data_raw_in && data_match_raw_vec[r] && !entries[r].dr;
    end

    always_comb begin : queue_state
        head_d = head;
        tail_d = tail;
        commit_cursor_d = commit_cursor;
        issue_cursor_d = issue_cursor;
        used_d = used;
        senior_used_d = senior_used;
        issued_count_d = issued_count;
        resp_done_d = resp_done;
        pending_bytes_d = pending_bytes;
        commit_store_id_d = commit_store_id;
        addr_hit_vec = '0;
        sta_data_rot_vec = '0;
        data_hit_vec = '0;
        if (reserving) begin
            tail_d = sb_add_wrap(tail, 1);
            used_d = used_d + 1'b1;
            resp_done_d[tail] = 1'b0;
        end
        if (committing) begin
            commit_cursor_d = sb_add_wrap(commit_cursor, int'(commit_count));
            senior_used_d = senior_used + commit_count;
            commit_store_id_d = commit_store_id_d + 4'(commit_count);
        end else if (spill_committing) begin
            commit_cursor_d = sb_add_wrap(commit_cursor, 1);
            senior_used_d = senior_used + 1'b1;
            commit_store_id_d = commit_store_id_d + 4'd1;
        end
        if (accepting && !issue_can_pipeline) pending_bytes_d = 4'(accept_bytes);
        if (responding_head) pending_bytes_d = 0;
        if (accept_pipelined) begin
            issue_cursor_d = sb_add_wrap(issue_cursor, 1);
            issued_count_d = issued_count_d + 1'b1;
        end
        if (responding_pipe && resp_idx != head) begin
            resp_done_d[resp_idx] = 1'b1;
        end
        if (popping_pipe) begin
            head_d = sb_add_wrap(head, 1);
            used_d = used_d - 1'b1;
            senior_used_d = senior_used_d - 1'b1;
            issued_count_d = issued_count_d - 1'b1;
            resp_done_d[head] = 1'b0;
        end else if (popping_head || fence_senior_popping || canceled_senior_popping) begin
            head_d = sb_add_wrap(head, 1);
            issue_cursor_d = sb_add_wrap(head, 1);
            used_d = used_d - 1'b1;
            senior_used_d = senior_used_d - 1'b1;
        end
        if (output_releasing || fence_retire_popping || canceled_retire_popping) begin
            head_d = sb_add_wrap(head, 1);
            issue_cursor_d = sb_add_wrap(head, 1);
            commit_cursor_d = sb_add_wrap(commit_cursor, 1);
            used_d = used_d - 1'b1;
            commit_store_id_d = commit_store_id_d + 4'd1;
        end
        // The committed prefix is bounded by its own cursor. Recovery does not
        // search tags or cancel an already-presented senior-store transaction.
        if (clear) begin
            tail_d = commit_cursor_d;
            used_d = senior_used_d;
        end
        for (int row = 0; row < STORES; row++) begin
            logic row_addr_match, row_addr_hit, row_data_hit;
            entries_d[row] = entries[row];
            row_addr_match = row_addr_match_vec[row];
            row_addr_hit = address_valid && row_addr_match;
            row_data_hit = data_valid && data_match_raw_vec[row];
            addr_hit_vec[row] = row_addr_hit && (!address_canceled && (!address_fence || address_cache_maint));
            sta_data_rot_vec[row] = row_addr_hit && !address_canceled && !address_fence;
            data_hit_vec[row] = row_data_hit;
            if (row_addr_hit) begin
                entries_d[row].ar = 1;
                entries_d[row].sta_tag = address_tag;
                entries_d[row].fence = address_fence;
                entries_d[row].cache_maint = address_fence && address_cache_maint && !address_canceled;
                entries_d[row].canceled = entries[row].canceled || address_canceled;
                entries_d[row].alloc_line = address_alloc && !address_fence && !address_canceled;
                entries_d[row].smc_checked = !smc_enable || address_fence || address_canceled || entries[row].canceled;
                entries_d[row].smc_hit = 1'b0;
                if (!address_fence && !address_canceled) begin
                    entries_d[row].size = address_size;
                    entries_d[row].device = address_device;
                end
            end
            if (smc_resp_valid && entries[row].valid && entries[row].ar && !entries[row].smc_checked &&
                entries[row].macrotag == smc_resp_macro && INDEX_BITS'(row) == smc_resp_idx) begin
                entries_d[row].smc_hit = entries[row].smc_hit || smc_resp_hit;
                if (smc_resp_last) entries_d[row].smc_checked = 1'b1;
            end
            if (row_data_hit) begin
                entries_d[row].dr = 1;
                if (data_canceled) begin
                    entries_d[row].canceled = 1'b1;
                    entries_d[row].smc_checked = 1'b1;
                end
            end
            if (retire_valid && entries[row].valid) begin
                // Non-senior unretired rows always satisfy `tag >= retire_tag` within an epoch,
                // so a single shared `retire_end_tag` compare replaces 24x 16-bit subtractors.
                if (!entries[row].senior && !entries[row].std_retired && entries[row].tag < retire_end_tag)
                    entries_d[row].std_retired = 1;
                if ((!entries[row].senior && !entries[row].sta_retired && entries[row].ar &&
                     entries[row].sta_tag < retire_end_tag) ||
                    (address_valid && entries[row].macrotag == address_macro &&
                     entries[row].store_id[3:0] == address_id[3:0] && addr_tag_retiring))
                    entries_d[row].sta_retired = 1;
            end
            if (commit_rows[row] || (spill_committing && head == INDEX_BITS'(row)))
                entries_d[row].senior = 1;
            if (restart_identity && entries[row].valid) begin
                entries_d[row].tag = 0;
                entries_d[row].sta_tag = 0;
            end
            if (accepting && issue_cursor == INDEX_BITS'(row)) entries_d[row].pending = 1;
            if (responding_head && head == INDEX_BITS'(row)) begin
                entries_d[row].progress = response_progress;
                entries_d[row].pending = 0;
            end
            if (responding_pipe && resp_idx == INDEX_BITS'(row)) begin
                entries_d[row].pending = 0;
            end
            if ((popping || fence_senior_popping || canceled_senior_popping ||
                 fence_retire_popping || canceled_retire_popping || output_releasing) && head == INDEX_BITS'(row)) begin
                // Reset row lifecycle flags on pop so Stage-21 `reserving`
                // (`output_queue -> rat -> alloc -> sb_reserve`) never drives them.
                entries_d[row].valid       = 0;
                entries_d[row].ar          = 0;
                entries_d[row].dr          = 0;
                entries_d[row].fence       = 0;
                entries_d[row].cache_maint = 0;
                entries_d[row].canceled    = 0;
                entries_d[row].alloc_line  = 0;
                entries_d[row].senior      = 0;
                entries_d[row].pending     = 0;
                entries_d[row].std_retired = 0;
                entries_d[row].sta_retired = 0;
                entries_d[row].smc_hit     = 0;
                entries_d[row].progress    = 0;
            end
            if (reserving && tail == INDEX_BITS'(row)) begin
                // Stage 21 allocates ownership only; idle slots already have all
                // lifecycle flags cleared by reset/pop/clear.
                entries_d[row].smc_checked = !smc_enable;
                entries_d[row].valid       = 1;
                entries_d[row].tag         = reserve_tag;
                entries_d[row].macrotag    = reserve_macro;
                entries_d[row].size        = reserve_size;
                entries_d[row].store_id    = {1'b0, reserve_id[3:0]};
            end
            if (clear && !entries_d[row].senior) begin
                entries_d[row].valid       = 0;
                entries_d[row].ar          = 0;
                entries_d[row].dr          = 0;
                entries_d[row].fence       = 0;
                entries_d[row].cache_maint = 0;
                entries_d[row].canceled    = 0;
                entries_d[row].alloc_line  = 0;
                entries_d[row].pending     = 0;
                entries_d[row].std_retired = 0;
                entries_d[row].sta_retired = 0;
                entries_d[row].smc_hit     = 0;
                entries_d[row].progress    = 0;
            end
        end
    end
    assign commit_store_id_next = commit_store_id_d;
    assign commit_store_id_out  = commit_store_id;

    // Stages 21/4x/93: commit queue cursors and occupancy together.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            head <= 0;
            tail <= 0;
            commit_cursor <= 0;
            issue_cursor <= 0;
            used <= 0;
            senior_used <= 0;
            issued_count <= 0;
            resp_done <= '0;
            pending_bytes <= 0;
            commit_store_id <= 0;
        end else begin
`ifndef SYNTHESIS
            assert (!(commit_valid && commit_range && commit_bound == 16'hffff))
                else $fatal(1, "store_queue commit_bound reached 16'hffff");
`endif
            head <= head_d;
            tail <= tail_d;
            commit_cursor <= commit_cursor_d;
            issue_cursor <= issue_cursor_d;
            used <= used_d;
            senior_used <= senior_used_d;
            issued_count <= issued_count_d;
            resp_done <= resp_done_d;
            pending_bytes <= pending_bytes_d;
            commit_store_id <= commit_store_id_d;
        end
    end
    // Stages 21/4x/93: register all row fields directly in one `always_ff` (zero
    // delta-cycle skew vs `head`), keeping wide payload fields resetless and CE-only.
    // Pre-align store data mod-8 on STA/STD capture using 2 shared 64b rotators
    // (eliminating 12 per-row STLF rotators + 1 head fragment rotator); entries with
    // `dr && !ar` (including paired scalar IO OUT) stay raw until STA arrives.
    logic [28:0] sta_next_qword;
    assign sta_next_qword = address_has_next_qword ? address_next_qword : addr_next_qword;
    function automatic logic [63:0] rotl_bytes8(input logic [63:0] val, input logic [2:0] amt);
        logic [63:0] out;
        for (int bank = 0; bank < 8; bank++) begin
            logic [2:0] src_b;
            src_b = 3'(bank) - amt;
            out[bank*8 +: 8] = val[src_b*8 +: 8];
        end
        return out;
    endfunction
    (* keep = "true" *) logic [63:0] std_aligned_data;
    (* keep = "true" *) logic [63:0] sta_aligned_data;
    assign sta_rot_busy = SINGLE_ROTATOR && (|sta_data_rot_fast_vec);
    // Stage 41: compute shared mod-8 rotated store data via parallel one-hot OR-reduction
    // (avoiding a 12-stage serial priority chain across `sta_raw_data`/`std_rot_amt`, Z150 #4)
    // and share one 64b rotator when `SINGLE_ROTATOR` is enabled.
    always_comb begin : prealign_store_data
        logic [2:0]  std_rot_amt, shared_rot_amt;
        logic [63:0] sta_raw_data, shared_rot_in, shared_rot_out;
        std_rot_amt  = 3'd0;
        sta_raw_data = 64'd0;
        for (int s = 0; s < STORES; s++) begin
            if (data_match_raw_vec[s]) begin
                if (sta_rot_raw_vec[s])
                    std_rot_amt |= address_value[2:0];
                else if (entries[s].ar && !entries[s].fence && !entries[s].canceled)
                    std_rot_amt |= entries[s].address[2:0];
            end
            if (sta_rot_raw_vec[s]) sta_raw_data |= entries[s].data;
        end
        if (SINGLE_ROTATOR) begin
            shared_rot_in    = sta_rot_busy ? sta_raw_data : data_value;
            shared_rot_amt   = sta_rot_busy ? address_value[2:0] : std_rot_amt;
            shared_rot_out   = rotl_bytes8(shared_rot_in, shared_rot_amt);
            std_aligned_data = shared_rot_out;
            sta_aligned_data = shared_rot_out;
        end else begin
            shared_rot_in    = 64'd0;
            shared_rot_amt   = 3'd0;
            shared_rot_out   = 64'd0;
            std_aligned_data = rotl_bytes8(data_value, std_rot_amt);
            sta_aligned_data = rotl_bytes8(sta_raw_data, address_value[2:0]);
        end
    end
    for (genvar row = 0; row < STORES; row++) begin : rows
        (* extract_reset = "no" *) store_entry_t row_q;
        assign entries[row] = row_q;
        // Stages 21/4x/93: reset only row lifecycle bits; keep tags, addresses and 64b data resetless (#99).
        always_ff @(posedge clk) begin
            if (!reset_n) begin
                row_q.valid       <= 1'b0;
                row_q.ar          <= 1'b0;
                row_q.dr          <= 1'b0;
                row_q.fence       <= 1'b0;
                row_q.cache_maint <= 1'b0;
                row_q.canceled    <= 1'b0;
                row_q.alloc_line  <= 1'b0;
                row_q.senior      <= 1'b0;
                row_q.pending     <= 1'b0;
                row_q.std_retired <= 1'b0;
                row_q.sta_retired <= 1'b0;
                row_q.smc_checked <= 1'b1;
                row_q.smc_hit     <= 1'b0;
                row_q.progress    <= 4'd0;
            end else begin
                row_q.valid       <= entries_d[row].valid;
                row_q.ar          <= entries_d[row].ar;
                row_q.dr          <= entries_d[row].dr;
                row_q.fence       <= entries_d[row].fence;
                row_q.cache_maint <= entries_d[row].cache_maint;
                row_q.canceled    <= entries_d[row].canceled;
                row_q.alloc_line  <= entries_d[row].alloc_line;
                row_q.senior      <= entries_d[row].senior;
                row_q.pending     <= entries_d[row].pending;
                row_q.std_retired <= entries_d[row].std_retired;
                row_q.sta_retired <= entries_d[row].sta_retired;
                row_q.smc_checked <= entries_d[row].smc_checked;
                row_q.smc_hit     <= entries_d[row].smc_hit;
                row_q.device      <= entries_d[row].device;
                row_q.size        <= entries_d[row].size;
                row_q.progress    <= entries_d[row].progress;
                row_q.store_id    <= entries_d[row].store_id;
                row_q.tag         <= entries_d[row].tag;
                row_q.sta_tag     <= entries_d[row].sta_tag;
                row_q.macrotag    <= entries_d[row].macrotag;
                if (addr_hit_vec[row]) begin
                    row_q.address <= address_value;
                    if (!address_fence) row_q.next_qword <= sta_next_qword;
                end
                if (data_write_fast_vec[row] || sta_data_rot_fast_vec[row]) begin
                    row_q.data <= entries[row].dr ? sta_aligned_data : std_aligned_data;
                end
`ifndef SYNTHESIS
                assert (!(data_hit_vec[row] && entries[row].dr))
                    else $fatal(1, "store_queue duplicate STD arrival on row %0d", row);
                assert (!(sta_data_rot_vec[row] && entries[row].ar))
                    else $fatal(1, "store_queue duplicate STA arrival on row %0d", row);
                assert (!(data_hit_vec[row] && !data_write_fast_vec[row]))
                    else $fatal(1, "store_queue data_write_fast_vec missed live STD on row %0d", row);
                assert (!(sta_data_rot_vec[row] && entries[row].dr && !sta_data_rot_fast_vec[row]))
                    else $fatal(1, "store_queue sta_data_rot_fast_vec missed live STA rotate on row %0d", row);
                assert (!(!clear && data_hit_vec[row] && sta_data_rot_vec[row] && !sta_rot_raw_vec[row]))
                    else $fatal(1, "store_queue sta_rot_raw_vec missed live STA on STD row %0d", row);
                assert (!(clear && (data_hit_vec[row] || sta_data_rot_vec[row]) && entries_d[row].senior))
                    else $fatal(1, "store_queue promoted row %0d to senior on same clear edge as STA/STD arrival", row);
                assert (!(reserving && tail == INDEX_BITS'(row) &&
                          (entries[row].valid || entries[row].ar || entries[row].dr ||
                           entries[row].fence || entries[row].cache_maint || entries[row].canceled ||
                           entries[row].alloc_line || entries[row].senior || entries[row].pending ||
                           entries[row].std_retired || entries[row].sta_retired || entries[row].smc_hit ||
                           entries[row].progress != 4'd0)))
                    else $fatal(1, "store_queue reserved dirty row %0d", row);
`endif
            end
        end
    end
    // Stages 11/93 (US5434987 / US5721855 Fig. 4): register next-cycle SMC flags
    // via parallel bit-vector reductions decoupled from `accepting`/`direct_valid`
    // (breaks AGU -> load_forward -> direct_valid -> smc_status_regs timing cone),
    // and export exact 28-bit physical line SAB descriptors for L1I filtering.
    logic [STORES-1:0] smc_bp_d_vec, smc_sw_d_vec, smc_sh_d_vec;
    sb_sab_t           sb_sab_d, sb_sab_q;
    logic smc_block_pair_q, smc_senior_wait_q, smc_senior_hit_q;
    always_comb begin : smc_and_sab_check
        sb_sab_d = '0;
        for (int row = 0; row < STORES; row++) begin
            logic [4:0] end_byte;
            logic       crosses_16b;
            logic       row_head_done, d_valid_no_accept, d_eligible, senior_eligible, q_eligible;
            row_head_done = (head == INDEX_BITS'(row)) &&
                (resp_done_pop ||
                 (resp_is_store_idx && issued_count != '0 && resp_idx == head &&
                  entries[head].valid && entries[head].senior && entries[head].pending) ||
                 (responding_head && response_progress == total_bytes) ||
                 fence_senior_popping || canceled_senior_popping ||
                 fence_retire_popping || canceled_retire_popping || output_releasing);
            d_valid_no_accept = entries[row].valid && !row_head_done && !(clear && !entries_d[row].senior);
            // Stage 41/93: evaluate next-cycle SMC status strictly from resident/arriving STA rows
            // (a newly-reserved Stage-21 slot always has ar=0), keeping `output_queue -> alloc ->
            // reserving` completely off `smc_block_pair_q`.
            begin
                logic row_ar_n, row_fence_n, row_canc_n, row_smc_chk_n, row_smc_hit_n;
                logic row_addr_match;
                row_addr_match = addr_hit_vec[row];
                row_ar_n      = row_addr_match ? 1'b1 : entries[row].ar;
                row_fence_n   = row_addr_match ? address_fence : entries[row].fence;
                row_canc_n    = (row_addr_match ? (entries[row].canceled || address_canceled) : entries[row].canceled) ||
                                (data_hit_vec[row] && data_canceled);
                row_smc_chk_n = row_addr_match ? (!smc_enable || address_fence || address_canceled || entries[row].canceled) :
                                entries[row].smc_checked;
                row_smc_hit_n = row_addr_match ? 1'b0 : entries[row].smc_hit;
                if (smc_resp_valid && entries[row].valid && entries[row].ar && !entries[row].smc_checked &&
                    entries[row].macrotag == smc_resp_macro && INDEX_BITS'(row) == smc_resp_idx) begin
                    row_smc_hit_n = row_smc_hit_n || smc_resp_hit;
                    if (smc_resp_last) row_smc_chk_n = 1'b1;
                end
                if (data_hit_vec[row] && data_canceled) row_smc_chk_n = 1'b1;
                d_eligible = smc_enable && d_valid_no_accept && row_ar_n && !row_fence_n && !row_canc_n;
                // Stage 93: senior promotion only occurs after STA already registered `ar`/`canceled`;
                // using registered `entries[row]` bits severs u_xlate_p1 -> smc_senior_hit_q.
                senior_eligible = smc_enable && d_valid_no_accept && entries[row].ar &&
                    !entries[row].fence && !entries[row].canceled;
                smc_bp_d_vec[row] = d_eligible && (!row_smc_chk_n || row_smc_hit_n);
                smc_sw_d_vec[row] = senior_eligible && entries_d[row].senior && !row_smc_chk_n;
                smc_sh_d_vec[row] = senior_eligible && entries_d[row].senior && row_smc_hit_n;
            end

            q_eligible = smc_enable && entries[row].valid && entries[row].ar &&
                !entries[row].fence && !entries[row].canceled;
            end_byte    = {1'b0, entries[row].address[3:0]} + (5'd1 << entries[row].size);
            crosses_16b = end_byte > 5'd16;
            if (row < NST && q_eligible) begin
                sb_sab_d[row].valid       = 1'b1;
                sb_sab_d[row].crosses_16b = crosses_16b;
                sb_sab_d[row].line0       = entries[row].address[31:4];
            end
        end
    end
    // 93/11: registered SMC status outputs to core/ROB and one-way SAB descriptors to L1I.
    always_ff @(posedge clk) begin : smc_status_regs
        if (!reset_n) begin
            smc_block_pair_q  <= 1'b0;
            smc_senior_wait_q <= 1'b0;
            smc_senior_hit_q  <= 1'b0;
            sb_sab_q          <= '0;
        end else begin
            smc_block_pair_q  <= |smc_bp_d_vec;
            smc_senior_wait_q <= |smc_sw_d_vec;
            smc_senior_hit_q  <= |smc_sh_d_vec;
            sb_sab_q          <= sb_sab_d;
        end
    end
    assign smc_block_pair  = smc_block_pair_q;
    assign smc_senior_wait = smc_senior_wait_q;
    assign smc_senior_hit  = smc_senior_hit_q;
    assign sb_sab          = sb_sab_q;

    initial
        assert (STORES >= 2 && STORES <= 16 && (DATA_BYTES == 4 || DATA_BYTES == 8))
        else $fatal(1, "Store queue capacity/width out of range");
    // Simulation-only queue and operand invariants.
    always @(posedge clk)
        if (reset_n) begin
            assert (!reserve_valid || reserve_ready)
            else $fatal(1, "Store allocation lacks credit");
            assert (!accept_valid || accepting)
            else $fatal(1, "Store request lacks live head owner");
            assert (!accepting || accept_bytes != 0)
            else $fatal(1, "Empty store fragment");
            assert (!responding_head || response_progress <= total_bytes)
            else $fatal(1, "Store response exceeds size");
            assert (issued_count <= senior_used && sb_add_wrap(head, int'(issued_count)) == issue_cursor)
            else $fatal(1, "Store issue cursor invariant violated");
            assert (!((fence_senior_popping || canceled_senior_popping || fence_retire_popping ||
                       canceled_retire_popping || output_releasing || discard) && issued_count != '0))
            else $fatal(1, "Non-pipelined head pop while pipelined stores are outstanding");
            assert (!discard || fragment_valid && fragment_discard && !accepting)
            else $fatal(1, "Invalid store discard");
            assert (!output_complete || (output_releasing && !clear && !commit_valid))
            else $fatal(1, "Scalar I/O completion lacks its paired head slot");
            assert (senior_used <= used && used <= COUNT_BITS'(STORES))
            else $fatal(1, "Invalid store occupancy");
            for (int row = 0; row < STORES; row++) begin
                if (retire_valid && entries[row].valid && !entries[row].senior) begin
                    uop_tag_t ref_std_d, ref_sta_d;
                    ref_std_d = entries[row].tag - retire_tag;
                    ref_sta_d = entries[row].sta_tag - retire_tag;
                    if (!entries[row].std_retired)
                        assert ((entries[row].tag < retire_end_tag) ==
                                (ref_std_d[15:5] == 11'd0 && ref_std_d[4:0] < retire_uops))
                        else $fatal(1, "Store std_retired shortcut diverged from tag delta");
                    if (!entries[row].sta_retired && entries[row].ar)
                        assert ((entries[row].sta_tag < retire_end_tag) ==
                                (ref_sta_d[15:5] == 11'd0 && ref_sta_d[4:0] < retire_uops))
                        else $fatal(1, "Store sta_retired shortcut diverged from sta_tag delta");
                end
                if (commit_rows[row] || (spill_committing && head == INDEX_BITS'(row)))
                    assert (entries[row].ar && entries[row].dr)
                    else $fatal(1, "Publishing a store without both operands");
                if (reserving && !((popping || fence_senior_popping || canceled_senior_popping ||
                                    fence_retire_popping || canceled_retire_popping || output_releasing) && head == INDEX_BITS'(row)))
                    assert (!entries[row].valid || entries[row].macrotag != reserve_macro ||
                            entries[row].store_id[3:0] != reserve_id[3:0])
                    else $fatal(1, "Duplicate live store identity");
            end
        end
endmodule
