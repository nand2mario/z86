// Non-blocking 4-way set-associative L2 cache (v16 M4; 4-way + early beat
// drain in v24 M4): US5721855 Fig. 1 L2 cache 156 behind the BBL 108
// (bus/bbl.sv), pipelined and non-blocking as P6's (Gwennap 1995: "pipelined
// and nonblocking", 3-clock latency; Fig. 33 overlaps successive L2 accesses).
// Authentic Pentium Pro 619 geometry: 256 KiB, 4-way set-associative, 64-byte
// lines (1024 sets x 4 ways), tree-PLRU replacement, write-back and
// write-allocate, byte-masked 16-byte word requests with a requester tag.
//
// UltraScale+ RAM mapping (256 KiB, WAYS=4):
//   - 4 parallel tag BRAMs (1024 x 18b = 1 RAMB18 each = 2 RAMB36 total)
//   - 4 parallel data URAMs (4096 x 128b = 2 URAM288 each = 8 URAM288 total,
//     same URAM count as 1-way 256 KiB with zero 4-deep URAM cascade)
//   - 1 tree-PLRU BRAM (1024 x 3b = 1 RAMB18, 0 LUTs)
//
// Stage A takes a request and reads all 4 ways' tags, data words and the set's
// PLRU bits; stage B decides the next clock:
//   - a read hit answers the next clock (even when another way in the same set
//     has a pending miss); a write hit patches the hit way's word and marks it
//     dirty;
//   - a miss allocates one of MSHRS miss buffers, which owns the set until
//     its line is installed: an invalid way (else the tree-PLRU victim) has its
//     tag invalidated, a dirty victim is copied out and written back, and the
//     line is read over AXI;
//   - a request for a line with a pending miss joins it: a read waits for its
//     16-byte beat (early restart answers as soon as that beat arrives rather
//     than waiting for all four beats), and a write merges into the miss buffer
//     under a byte mask, so later fill beats cannot overwrite it; per-line
//     order holds without a global one;
//   - a request that cannot proceed now (its set owned by another line's
//     miss, no free buffer, a port taken) returns to the front of a two-entry
//     retry buffer, and stage A reissues it before anything younger.
// Writes to the arrays in the clock a sample is read are forwarded to the
// deciding stage, so it always sees current tags, data and PLRU state. A miss
// buffer's line is installed (four words, then its tag) when all four beats
// arrive; waiting reads answer as soon as their beat arrives; the buffer frees
// once installed and drained. A read for an evicted line waits for that line's
// writeback response before issuing. Flush writes back every dirty line across
// all ways and invalidates the array; it starts when the cache is idle.
module l2_cache
    import z86_pkg::plru4_update;
    import z86_pkg::plru4_victim;
#(
    parameter integer SIZE_KIB     = 512,
    parameter integer WAYS         = 4,
    parameter integer MSHRS        = 4,
    parameter integer TAG_W        = 4,
    parameter integer WAITERS      = 4,
    parameter bit     PREFETCH     = 1'b1,
    parameter bit     INSTALL_BRAM = 1'b0,
    parameter integer SET_BITS     = $clog2(SIZE_KIB*1024/(64*WAYS))
) (
    input  logic               clk,
    input  logic               reset_n,
    input  logic               request_valid,
    output logic               request_ready,
    input  logic               request_write,
    input  logic [31:0]        request_address,
    input  logic [127:0]       request_data,
    input  logic [15:0]        request_mask,
    input  logic [TAG_W-1:0]   request_tag,
    output logic               response_valid,
    output logic [127:0]       response_data,
    output logic [TAG_W-1:0]   response_tag,
    output logic               writes_pending,  // an accepted write not yet performed
    input  logic               flush,
    input  logic               flush_no_wb,
    input  logic               cr0_cd,
    output logic               flush_done,
    output logic               idle,
    output logic               error,
    output logic [31:0]        hit_count,       // stage-B hits
    output logic [31:0]        miss_count,      // miss-buffer allocations
    output logic               ev_hit,
    output logic               ev_miss,
    output logic               read_valid,
    input  logic               read_ready,
    output logic [31:0]        read_address,
    output logic [1:0]         read_owner,
    input  logic               beat_valid,
    input  logic [1:0]         beat_owner,
    input  logic [1:0]         beat_index,
    input  logic [127:0]       beat_data,
    input  logic               beat_error,
    output logic               writeback_valid,
    input  logic               writeback_ready,
    output logic [31:0]        writeback_address,
    output logic [511:0]       writeback_line,
    input  logic               writeback_done,
    input  logic               writeback_error
);
    localparam integer TAG_BITS = 26 - SET_BITS;
    localparam integer WAY_BITS = (WAYS > 1) ? $clog2(WAYS) : 1;
    typedef logic [SET_BITS-1:0] set_t;
    typedef logic [WAY_BITS-1:0] way_t;
    typedef struct packed {
        logic dirty, valid;
        logic [TAG_BITS-1:0] tag;
    } tag_entry_t;
    typedef struct packed {
        logic prefetch;
        logic write;
        logic [31:0] address;
        logic [127:0] data;
        logic [15:0] mask;
        logic [TAG_W-1:0] tag;
    } request_t;

    function automatic set_t set_of(input logic [31:0] a);
        return a[SET_BITS+5:6];
    endfunction
    function automatic logic [127:0] merge(input logic [127:0] base, input logic [127:0] data,
                                           input logic [15:0] mask);
        for (int b = 0; b < 16; b++) if (mask[b]) base[b*8+:8] = data[b*8+:8];
        return base;
    endfunction
    // Tree-PLRU (4-way) / exact 1-bit LRU (2-way).
    function automatic logic [2:0] plru_update(input logic [2:0] p, input way_t w);
        return (WAYS == 1) ? p : plru4_update(p, 2'(w), WAYS == 2);
    endfunction
    function automatic way_t plru_victim(input logic [2:0] p);
        return (WAYS == 1) ? way_t'(0) : way_t'(plru4_victim(p, WAYS == 2));
    endfunction

    // Arrays: per-way tag {dirty, valid, tag} and 16-byte data words, plus
    // per-set 3-bit tree-PLRU state.
    logic [WAYS-1:0] tag_we, data_we;
    logic tag_re, data_re, plru_we, plru_re;
    set_t tag_wa, tag_ra, plru_wa, plru_ra;
    tag_entry_t tag_wd;
    tag_entry_t tag_q [WAYS];
    logic [SET_BITS+1:0] data_wa, data_ra;
    logic [127:0] data_wd;
    logic [127:0] data_q [WAYS];
    logic [2:0] plru_wd, plru_q;

    generate
        for (genvar w = 0; w < WAYS; w++) begin : way
            sdp_ram #(.WIDTH(TAG_BITS + 2), .ADDR_BITS(SET_BITS), .STYLE("block")) tag_ram (
                .clk, .write_enable(tag_we[w]), .write_address(tag_wa), .write_data(tag_wd),
                .read_enable(tag_re), .read_address(tag_ra), .read_data(tag_q[w]));
            sdp_ram #(.WIDTH(128), .ADDR_BITS(SET_BITS + 2), .STYLE("ultra")) data_ram (
                .clk, .write_enable(data_we[w]), .write_address(data_wa), .write_data(data_wd),
                .read_enable(data_re), .read_address(data_ra), .read_data(data_q[w]));
        end
    endgenerate
    sdp_ram #(.WIDTH(3), .ADDR_BITS(SET_BITS), .STYLE("block")) plru_ram (
        .clk, .write_enable(plru_we), .write_address(plru_wa), .write_data(plru_wd),
        .read_enable(plru_re), .read_address(plru_ra), .read_data(plru_q));

    // Miss buffers.
    typedef enum logic [1:0] {M_FILL, M_FILLED, M_INSTALL, M_DRAIN} miss_t;
    logic m_valid [MSHRS];
    miss_t m_state [MSHRS];
    logic [25:0] m_line [MSHRS];
    way_t m_way [MSHRS];
    logic [15:0] m_written [MSHRS][4];
    // Line storage, indexed {buffer, word}, no reset: m_written names the
    // bytes taken from write_data, all others come from the fill.
    (* ram_style = "distributed" *) logic [127:0] fill_data [MSHRS*4];
    (* ram_style = "distributed" *) logic [127:0] write_data [MSHRS*4];
    logic [3:0] install_index, drain_index;
    logic [127:0] install_line_word, drain_line_word;
    logic [3:0] m_beat_got [MSHRS];
    logic m_issued [MSHRS], m_evicting [MSHRS], m_installed [MSHRS], m_no_alloc [MSHRS];
    logic m_waiter [MSHRS][WAITERS];
    logic [TAG_W-1:0] m_waiter_tag [MSHRS][WAITERS];
    logic [1:0] m_waiter_word [MSHRS][WAITERS];

    // Stage registers, retry buffer, eviction, install, flush, scrub.
    logic b_valid;
    (* extract_reset = "no" *) request_t b_req;
    (* extract_reset = "no" *) request_t retry [2];
    logic [1:0] retry_count;
    logic scrubbing;
    set_t scrub_set;
    logic evict_active, wb_busy, wb_sent;
    logic evict_copy_valid;
    logic [1:0] evict_copy_word;
    logic [1:0] evict_word;
    way_t evict_way, evict_copy_way;
    logic [25:0] evict_line, wb_line;
    (* extract_reset = "no" *) logic [511:0] evict_buffer;
    logic install_active;
    logic [1:0] install_m, install_word;
    typedef enum logic [2:0] {F_IDLE, F_READ, F_CHECK, F_EVICT, F_WAIT, F_NEXT} flush_t;
    flush_t fstate;
    set_t flush_set;
    way_t flush_way;
    logic flush_seen;
    // Forwarding: the array writes of the previous clock.
    logic [WAYS-1:0] tag_fw_we, data_fw_we;
    set_t tag_fw_set;
    tag_entry_t tag_fw;
    logic [SET_BITS+1:0] data_fw_addr;
    (* extract_reset = "no" *) logic [127:0] data_fw;
    logic plru_fw_valid;
    set_t plru_fw_set;
    logic [2:0] plru_fw;
    set_t evict_copy_set;
    logic idle_for_flush;

    // Hardware 8-entry page-bounded stride / next-line L2 prefetcher (Pentium M style).
    // Stays strictly inside the triggering 4 KiB physical page so prefetches never cross
    // into MMIO or unmapped regions, and only injects when >= 2 MSHRs are free and BBL is idle.
    localparam int PF_ENTRIES = 8;
    logic [PF_ENTRIES-1:0] pf_tbl_valid_q;
    logic [19:0]           pf_tbl_page_q[PF_ENTRIES];
    logic [5:0]            pf_tbl_off_q[PF_ENTRIES];
    logic signed [6:0]     pf_tbl_stride_q[PF_ENTRIES];
    logic [1:0]            pf_tbl_conf_q[PF_ENTRIES];
    logic [2:0]            pf_tbl_repl_q;
    logic                  pf_req_valid_q;
    logic [31:0]           pf_req_addr_q;

    // L2 Stage B: view of all 4 ways, PLRU state, and MSHR matches.
    set_t b_set;
    tag_entry_t b_tag [WAYS];
    logic [127:0] b_word [WAYS];
    logic [2:0] b_plru;
    logic [WAYS-1:0] way_hit;
    logic any_way_hit;
    way_t hit_way, victim_way;
    tag_entry_t victim_tag;
    logic victim_dirty;
    logic [MSHRS-1:0] line_match, set_match;
    logic any_line, any_set_other, any_free;
    logic [1:0] line_m, free_m;
    logic [2:0] free_mshr_count;
    logic b_hit, b_retry, b_read_hit, b_write_hit, b_join_read, b_join_write, b_allocate, b_no_alloc;
    logic waiter_free;
    logic [$clog2(WAITERS)-1:0] waiter_slot;
    always_comb begin
        b_set = set_of(b_req.address);
        b_plru = (plru_fw_valid && plru_fw_set == b_set) ? plru_fw : plru_q;
        any_way_hit = 0;
        hit_way = way_t'(0);
        for (int w = 0; w < WAYS; w++) begin
            b_tag[w] = (tag_fw_we[w] && tag_fw_set == b_set) ? tag_fw : tag_q[w];
            b_word[w] = (data_fw_we[w] && data_fw_addr == {b_set, b_req.address[5:4]}) ? data_fw : data_q[w];
            way_hit[w] = b_tag[w].valid && b_tag[w].tag == b_req.address[31:SET_BITS+6];
            if (way_hit[w]) begin
                any_way_hit = 1;
                hit_way = way_t'(w);
            end
        end
        // Victim selection: prefer lowest invalid way, else tree-PLRU victim.
        victim_way = plru_victim(b_plru);
        for (int w = WAYS - 1; w >= 0; w--)
            if (!b_tag[w].valid) victim_way = way_t'(w);
        victim_tag = b_tag[victim_way];
        victim_dirty = victim_tag.valid && victim_tag.dirty;

        any_line = 0; any_set_other = 0; any_free = 0; line_m = 0; free_m = 0; free_mshr_count = 3'd0;
        for (int k = MSHRS - 1; k >= 0; k--) begin
            line_match[k] = m_valid[k] && m_line[k] == b_req.address[31:6];
            set_match[k] = m_valid[k] && m_line[k][SET_BITS-1:0] == b_set;
            if (line_match[k]) begin any_line = 1; line_m = 2'(k); end
            if (set_match[k] && !line_match[k]) any_set_other = 1;
            if (!m_valid[k]) begin
                any_free = 1;
                free_m = 2'(k);
                free_mshr_count = free_mshr_count + 3'd1;
            end
        end
        waiter_free = 0; waiter_slot = 0;
        for (int w = WAITERS - 1; w >= 0; w--)
            if (!m_waiter[line_m][w]) begin waiter_free = 1; waiter_slot = $clog2(WAITERS)'(w); end
        // Non-blocking hit-under-miss: a hit to another resident way in a set
        // with an active miss proceeds immediately without waiting on the miss.
        // Prefetch probes never emit responses, never evict dirty victims, and never enter retry[].
        b_hit = !any_line && any_way_hit;
        b_read_hit = b_valid && b_hit && !b_req.write && !b_req.prefetch;
        // A write hit needs the data port (an install owns it) and, for a
        // clean line, the tag port (an install's last word owns it).
        b_write_hit = b_valid && b_hit && b_req.write && !install_active;
        b_join_read = b_valid && any_line && !b_req.write && !b_req.prefetch && m_state[line_m] != M_DRAIN && waiter_free;
        b_join_write = b_valid && any_line && b_req.write && m_state[line_m] == M_FILL;
        // A miss needs a free buffer, no other active miss in the same set,
        // the tag port, and the eviction engine for a dirty victim.
        // Under CR0.CD=1 (`b_no_alloc`), misses skip tag/PLRU/victim eviction and never install in L2.
        b_no_alloc = cr0_cd && !b_req.prefetch;
        b_allocate = b_valid && !any_line && !any_set_other && !b_hit && any_free &&
                     !(install_active && install_word == 3) &&
                     !(!b_no_alloc && victim_dirty && (evict_active || wb_busy || b_req.prefetch ||
                                                       (install_active && m_no_alloc[install_m])));
        b_retry = b_valid && !b_req.prefetch && !b_read_hit && !b_write_hit &&
                  !b_join_read && !b_join_write && !b_allocate;
    end

    // L2 Stage A: the next sample: eviction engine first, then retry buffer,
    // then a new demand request, else an idle-bus hardware prefetch.
    wire flush_active = fstate != F_IDLE;
    wire a_from_retry = !evict_active && !flush_active && !scrubbing && retry_count != 0 && !b_retry;
    assign request_ready = reset_n && !scrubbing && !evict_active && !flush_active && !flush_seen &&
                           !(flush && !flush_seen) && retry_count == 0 && !b_retry;
    wire a_new = request_valid && request_ready;
    wire a_from_pf = PREFETCH && !cr0_cd && pf_req_valid_q && !request_valid && request_ready &&
                     !wb_busy && (free_mshr_count >= 3'd2);
    wire a_take = a_from_retry || a_new || a_from_pf;
    wire request_t a_next = a_from_retry ? retry[0] :
                            a_new        ? '{1'b0, request_write, request_address, request_data,
                                             request_mask, request_tag} :
                                           '{1'b1, 1'b0, pf_req_addr_q, 128'd0, 16'd0, {TAG_W{1'b0}}};

    // L2 Response / Early-Beat Drain: a read hit first, else any waiting read
    // whose 16-byte beat has already landed in fill_data.
    logic drain_found;
    logic [1:0] drain_m;
    logic [$clog2(WAITERS)-1:0] drain_w;
    always_comb begin
        drain_found = 0; drain_m = 0; drain_w = 0;
        for (int k = MSHRS - 1; k >= 0; k--)
            if (m_valid[k])
                for (int w = WAITERS - 1; w >= 0; w--)
                    if (m_waiter[k][w] && m_beat_got[k][m_waiter_word[k][w]]) begin
                        drain_found = 1; drain_m = 2'(k); drain_w = $clog2(WAITERS)'(w);
                    end
    end
    wire drain = drain_found && !b_read_hit;

    // L2 Install arbiter: one filled buffer at a time whose victim copy is done
    // (a dirty CR0.CD no-alloc MSHR waits for evict_buffer/WB idle to stream straight to AXI).
    logic install_found;
    logic [1:0] install_pick;
    always_comb begin
        install_found = 0; install_pick = 0;
        for (int k = MSHRS - 1; k >= 0; k--)
            if (m_valid[k] && m_state[k] == M_FILLED && !m_evicting[k] &&
                (!m_no_alloc[k] || (!wb_busy && !evict_active && !evict_copy_valid))) begin
                install_found = 1; install_pick = 2'(k);
            end
    end

    // Install and drain read the miss buffers' line storage. When INSTALL_BRAM=1 (KV260),
    // both the sequential M_FILLED->M_INSTALL reader and early-beat waiter drain use
    // dedicated 16x128b block-RAM mirrors (`8` RAMB36s total, zero read-during-write
    // collisions), eliminating all `fill_data` and `write_data` LUTRAMs (`-664` LUTMs).
    logic [127:0]     fill_inst_word, write_inst_word, fill_drain_word, write_drain_word;
    logic             drain_r_valid_q;
    logic [TAG_W-1:0] drain_r_tag_q;
    logic [15:0]      drain_r_wmask_q;
`ifndef SYNTHESIS
    logic [127:0]     drain_r_ref_q;
`endif
    wire [15:0] mshr_wr_mask = (b_join_write || (b_allocate && b_req.write)) ? b_req.mask : 16'd0;
    wire [3:0]  mshr_wr_addr = {b_join_write ? line_m : free_m, b_req.address[5:4]};
    assign install_index = {install_m, install_word};
    assign drain_index   = {drain_m, m_waiter_word[drain_m][drain_w]};
    wire drain_wr_collide = (|mshr_wr_mask) && (mshr_wr_addr == drain_index);
    wire drain_emit       = INSTALL_BRAM ? (drain_r_valid_q && !b_read_hit) : drain;
    wire drain_take       = INSTALL_BRAM ?
                            ((!drain_r_valid_q || drain_emit) && drain_found && !drain_wr_collide) :
                            drain;
    generate
        if (INSTALL_BRAM) begin : gen_install_bram
            wire       next_install_re  = reset_n && ((install_active && install_word != 2'd3) ||
                                                      (!install_active && install_found));
            wire [3:0] next_install_idx = install_active ? {install_m, install_word + 2'd1} :
                                                           {install_pick, 2'd0};
            wire       drain_bram_re    = reset_n && drain_take;
            sdp_ram #(.WIDTH(128), .ADDR_BITS(4), .STYLE("block")) fill_inst_bram (
                .clk, .write_enable(beat_valid), .write_address({beat_owner, beat_index}),
                .write_data(beat_data), .read_enable(next_install_re),
                .read_address(next_install_idx), .read_data(fill_inst_word));
            sdp_ram_be #(.BYTES(16), .ADDR_BITS(4), .STYLE("block")) write_inst_bram (
                .clk, .write_enable(mshr_wr_mask), .write_address(mshr_wr_addr),
                .write_data(b_req.data), .read_enable(next_install_re),
                .read_address(next_install_idx), .read_data(write_inst_word));
            sdp_ram #(.WIDTH(128), .ADDR_BITS(4), .STYLE("block")) fill_drain_bram (
                .clk, .write_enable(beat_valid), .write_address({beat_owner, beat_index}),
                .write_data(beat_data), .read_enable(drain_bram_re),
                .read_address(drain_index), .read_data(fill_drain_word));
            sdp_ram_be #(.BYTES(16), .ADDR_BITS(4), .STYLE("block")) write_drain_bram (
                .clk, .write_enable(mshr_wr_mask), .write_address(mshr_wr_addr),
                .write_data(b_req.data), .read_enable(drain_bram_re),
                .read_address(drain_index), .read_data(write_drain_word));
`ifndef SYNTHESIS
            // Simulation-only LUTRAM shadow for bit-exact equivalence checking on INSTALL_BRAM=1.
            always_ff @(posedge clk) begin : sim_mshr_data_shadow
                if (|mshr_wr_mask)
                    for (int b = 0; b < 16; b++)
                        if (mshr_wr_mask[b])
                            write_data[mshr_wr_addr][b*8+:8] <= b_req.data[b*8+:8];
                if (beat_valid) fill_data[{beat_owner, beat_index}] <= beat_data;
            end
`endif
        end else begin : gen_install_lutram
            assign fill_inst_word   = fill_data[install_index];
            assign write_inst_word  = write_data[install_index];
            assign fill_drain_word  = fill_data[drain_index];
            assign write_drain_word = write_data[drain_index];
            // L2 Stage B + Fill transport: one writer each to write_data and fill_data.
            always_ff @(posedge clk) begin : mshr_lutram_wr
                if (|mshr_wr_mask)
                    for (int b = 0; b < 16; b++)
                        if (mshr_wr_mask[b])
                            write_data[mshr_wr_addr][b*8+:8] <= b_req.data[b*8+:8];
                if (beat_valid) fill_data[{beat_owner, beat_index}] <= beat_data;
            end
        end
    endgenerate

    assign install_line_word = merge(fill_inst_word, write_inst_word,
                                     m_written[install_m][install_word]);
    assign drain_line_word   = merge(fill_drain_word, write_drain_word,
                                     INSTALL_BRAM ? drain_r_wmask_q :
                                                    m_written[drain_m][m_waiter_word[drain_m][drain_w]]);

    // L2 Fill issue: lowest buffer not yet issued whose line has no writeback
    // in flight.
    logic issue_found;
    logic [1:0] issue_m;
    always_comb begin
        issue_found = 0; issue_m = 0;
        for (int k = MSHRS - 1; k >= 0; k--)
            if (m_valid[k] && !m_issued[k] && !(wb_busy && wb_line == m_line[k])) begin
                issue_found = 1; issue_m = 2'(k);
            end
    end
    assign read_valid = issue_found && !scrubbing;
    assign read_address = {m_line[issue_m], 6'b0};
    assign read_owner = issue_m;

    // L2 Array ports (Stage A reads, Stage B / scrub / install / flush writes).
    always_comb begin
        tag_re = 0; tag_ra = 0; data_re = 0; data_ra = 0; plru_re = 0; plru_ra = 0;
        if (evict_active) begin
            data_re = 1; data_ra = {evict_line[SET_BITS-1:0], evict_word};
        end else if (fstate == F_READ) begin
            tag_re = 1; tag_ra = flush_set;
        end else if (a_take) begin
            tag_re = 1; tag_ra = set_of(a_next.address);
            data_re = 1; data_ra = {set_of(a_next.address), a_next.address[5:4]};
            plru_re = 1; plru_ra = set_of(a_next.address);
        end
        tag_we = 0; tag_wa = 0; tag_wd = 0;
        data_we = 0; data_wa = 0; data_wd = 0;
        plru_we = 0; plru_wa = 0; plru_wd = 0;
        if (scrubbing) begin
            tag_we = {WAYS{1'b1}}; tag_wa = scrub_set;
            plru_we = 1'b1; plru_wa = scrub_set; plru_wd = 3'b000;
        end else begin
            if (install_active && !m_no_alloc[install_m]) begin
                data_we[m_way[install_m]] = 1'b1;
                data_wa = {m_line[install_m][SET_BITS-1:0], install_word};
                data_wd = install_line_word;
                if (install_word == 3) begin
                    tag_we[m_way[install_m]] = 1'b1;
                    tag_wa = m_line[install_m][SET_BITS-1:0];
                    tag_wd = '{dirty: |{m_written[install_m][0], m_written[install_m][1],
                                        m_written[install_m][2], m_written[install_m][3]},
                               valid: 1, tag: m_line[install_m][25:SET_BITS]};
                end
            end
            if (b_read_hit) begin
                plru_we = 1'b1; plru_wa = b_set; plru_wd = plru_update(b_plru, hit_way);
            end
            if (b_write_hit) begin
                data_we[hit_way] = 1'b1; data_wa = {b_set, b_req.address[5:4]};
                data_wd = merge(b_word[hit_way], b_req.data, b_req.mask);
                plru_we = 1'b1; plru_wa = b_set; plru_wd = plru_update(b_plru, hit_way);
                if (!b_tag[hit_way].dirty) begin
                    tag_we[hit_way] = 1'b1; tag_wa = b_set;
                    tag_wd = '{dirty: 1, valid: 1, tag: b_tag[hit_way].tag};
                end
            end
            if (b_allocate && !b_no_alloc) begin
                tag_we[victim_way] = 1'b1; tag_wa = b_set; tag_wd = 0;
                plru_we = 1'b1; plru_wa = b_set; plru_wd = plru_update(b_plru, victim_way);
            end
            if (fstate == F_CHECK && (flush_no_wb || !(tag_q[flush_way].valid && tag_q[flush_way].dirty))) begin
                tag_we[flush_way] = 1'b1; tag_wa = flush_set; tag_wd = 0;
            end
            if (fstate == F_WAIT && writeback_done) begin
                tag_we[flush_way] = 1'b1; tag_wa = flush_set; tag_wd = 0;
            end
            if (fstate == F_NEXT && flush_way == way_t'(WAYS - 1)) begin
                plru_we = 1'b1; plru_wa = flush_set; plru_wd = 3'b000;
            end
        end
    end
    wire b_hit_needs_tag = b_write_hit && !b_tag[hit_way].dirty;

    // The last victim word lands in evict_buffer the clock after its read.
    assign writeback_valid = wb_busy && !evict_active && !evict_copy_valid && !wb_sent;
    assign writeback_address = {wb_line, 6'b0};
    assign writeback_line = evict_buffer;
    assign writes_pending = (b_valid && b_req.write) ||
                            (retry_count > 0 && retry[0].write) || (retry_count > 1 && retry[1].write);
    // L2 MSHR active reduction.
    logic any_miss;
    always_comb begin
        any_miss = 0;
        for (int k = 0; k < MSHRS; k++) any_miss |= m_valid[k];
    end
    assign idle = !scrubbing && !b_valid && retry_count == 0 && !any_miss && !drain_r_valid_q &&
                  !evict_active && !wb_busy && !flush_active && !install_active &&
                  !(flush && !flush_seen);

    // L2 Datapath payload FFs (resetless in synthesis to cut control sets & 512b mux LUTs).
    // `evict_copy_valid` and `install_active && m_no_alloc[install_m]` are strictly mutually
    // exclusive, sharing one 128-bit write mux and 2-bit word decoder into `evict_buffer`.
    wire         evict_buf_we    = evict_copy_valid || (install_active && m_no_alloc[install_m]);
    wire [1:0]   evict_buf_word  = evict_copy_valid ? evict_copy_word : install_word;
    wire [127:0] evict_buf_wdata = evict_copy_valid ? data_q[evict_copy_way] : install_line_word;
    always_ff @(posedge clk) begin : l2_datapath_ff
`ifndef SYNTHESIS
        if (!reset_n) begin
            b_req        <= '0;
            retry[0]     <= '0;
            retry[1]     <= '0;
            evict_buffer <= '0;
            data_fw      <= '0;
        end else
`endif
        begin
            data_fw <= data_wd;
            b_req   <= a_next;
            if (b_retry) begin
                retry[0] <= b_req;
                retry[1] <= retry[0];
            end else if (a_from_retry) begin
                retry[0] <= retry[1];
            end
            if (evict_buf_we)
                evict_buffer[evict_buf_word*128 +: 128] <= evict_buf_wdata;
        end
    end

    // L2 Control (Stage A/B, retry, miss buffers, eviction, install, flush, scrub).
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            b_valid <= 0;
            retry_count <= 0;
            scrubbing <= 1; scrub_set <= 0;
            evict_active <= 0; evict_word <= 0; evict_way <= 0; evict_line <= 0;
            wb_busy <= 0; wb_sent <= 0; wb_line <= 0;
            install_active <= 0; install_m <= 0; install_word <= 0;
            drain_r_valid_q <= 1'b0; drain_r_tag_q <= '0; drain_r_wmask_q <= 16'd0;
`ifndef SYNTHESIS
            drain_r_ref_q <= 128'd0;
`endif
            fstate <= F_IDLE; flush_set <= 0; flush_way <= 0; flush_seen <= 0; flush_done <= 0;
            tag_fw_we <= 0; data_fw_we <= 0; tag_fw_set <= 0; tag_fw <= 0;
            data_fw_addr <= 0;
            plru_fw_valid <= 0; plru_fw_set <= 0; plru_fw <= 0;
            response_valid <= 0; response_data <= 0; response_tag <= 0; error <= 0;
            hit_count <= 0; miss_count <= 0;
            ev_hit <= 1'b0; ev_miss <= 1'b0;
            pf_tbl_valid_q <= '0;
            pf_tbl_repl_q  <= 3'd0;
            pf_req_valid_q <= 1'b0;
            pf_req_addr_q  <= 32'd0;
            for (int e = 0; e < PF_ENTRIES; e++) begin
                pf_tbl_page_q[e]   <= 20'd0;
                pf_tbl_off_q[e]    <= 6'd0;
                pf_tbl_stride_q[e] <= 7'sd1;
                pf_tbl_conf_q[e]   <= 2'd0;
            end
            for (int k = 0; k < MSHRS; k++) begin
                m_valid[k] <= 0; m_state[k] <= M_FILL; m_line[k] <= 0; m_way[k] <= 0;
                m_beat_got[k] <= 0; m_issued[k] <= 0; m_evicting[k] <= 0; m_installed[k] <= 0; m_no_alloc[k] <= 0;
                for (int w = 0; w < 4; w++) m_written[k][w] <= 0;
                for (int w = 0; w < WAITERS; w++) begin
                    m_waiter[k][w] <= 0; m_waiter_tag[k][w] <= 0; m_waiter_word[k][w] <= 0;
                end
            end
        end else begin
            response_valid <= 0;
            flush_done <= 0;
            // Reset scrub of every set across all ways and PLRU.
            if (scrubbing) begin
                scrub_set <= scrub_set + 1'b1;
                if (&scrub_set) scrubbing <= 0;
            end
            // Forward this clock's array writes to next clock's stage B.
            tag_fw_we <= tag_we; tag_fw_set <= tag_wa; tag_fw <= tag_wd;
            data_fw_we <= data_we; data_fw_addr <= data_wa;
            plru_fw_valid <= plru_we; plru_fw_set <= plru_wa; plru_fw <= plru_wd;
            // A -> B. A retrying request goes back to the front (no take
            // happens in the clock B retries).
            b_valid <= a_take;
            if (b_retry) begin
                retry_count <= retry_count + 1'b1;
            end else if (a_from_retry) begin
                retry_count <= retry_count - 1'b1;
            end
            // B: answer, patch, join or allocate.
            ev_hit  <= b_read_hit || b_write_hit;
            ev_miss <= b_allocate && !b_req.prefetch;
            if (b_read_hit || b_write_hit) hit_count <= hit_count + 1'b1;
            if (b_allocate && !b_req.prefetch) miss_count <= miss_count + 1'b1;
            if (a_from_pf || flush || cr0_cd) pf_req_valid_q <= 1'b0;
            if (flush) pf_tbl_valid_q <= '0;
            if (PREFETCH && !cr0_cd && b_allocate && !b_req.write && !b_req.prefetch && !flush) begin
                logic        pf_hit;
                logic [2:0]  pf_idx;
                logic [5:0]  cur_off;
                logic signed [6:0] delta_s, next_off_s;
                pf_hit  = 1'b0;
                pf_idx  = pf_tbl_repl_q;
                cur_off = b_req.address[11:6];
                for (int e = PF_ENTRIES - 1; e >= 0; e--)
                    if (!pf_tbl_valid_q[e]) pf_idx = 3'(e);
                for (int e = 0; e < PF_ENTRIES; e++)
                    if (pf_tbl_valid_q[e] && pf_tbl_page_q[e] == b_req.address[31:12]) begin
                        pf_hit = 1'b1;
                        pf_idx = 3'(e);
                    end
                if (pf_hit) begin
                    delta_s = signed'({1'b0, cur_off}) - signed'({1'b0, pf_tbl_off_q[pf_idx]});
                    pf_tbl_off_q[pf_idx] <= cur_off;
                    if (delta_s != 7'sd0 && delta_s == pf_tbl_stride_q[pf_idx]) begin
                        if (pf_tbl_conf_q[pf_idx] < 2'd2)
                            pf_tbl_conf_q[pf_idx] <= pf_tbl_conf_q[pf_idx] + 2'd1;
                        next_off_s = signed'({1'b0, cur_off}) + delta_s;
                        if (next_off_s >= 7'sd0 && next_off_s < 7'sd64) begin
                            pf_req_valid_q <= 1'b1;
                            pf_req_addr_q  <= {b_req.address[31:12], next_off_s[5:0], 6'd0};
                        end
                    end else begin
                        pf_tbl_stride_q[pf_idx] <= (delta_s != 7'sd0) ? delta_s : 7'sd1;
                        pf_tbl_conf_q[pf_idx]   <= 2'd0;
                    end
                end else begin
                    pf_tbl_valid_q[pf_idx]  <= 1'b1;
                    pf_tbl_page_q[pf_idx]   <= b_req.address[31:12];
                    pf_tbl_off_q[pf_idx]    <= cur_off;
                    pf_tbl_stride_q[pf_idx] <= 7'sd1;
                    pf_tbl_conf_q[pf_idx]   <= 2'd0;
                    pf_tbl_repl_q           <= pf_idx + 3'd1;
                end
            end
            if (b_read_hit) begin
                response_valid <= 1; response_data <= b_word[hit_way]; response_tag <= b_req.tag;
            end
            if (b_join_read) begin
                m_waiter[line_m][waiter_slot] <= 1;
                m_waiter_tag[line_m][waiter_slot] <= b_req.tag;
                m_waiter_word[line_m][waiter_slot] <= b_req.address[5:4];
            end
            if (b_join_write) begin
                m_written[line_m][b_req.address[5:4]] <= m_written[line_m][b_req.address[5:4]] | b_req.mask;
            end
            if (b_allocate) begin
                m_valid[free_m] <= 1; m_state[free_m] <= M_FILL; m_line[free_m] <= b_req.address[31:6];
                m_way[free_m] <= victim_way;
                m_beat_got[free_m] <= 4'b0000; m_issued[free_m] <= 0; m_installed[free_m] <= 0;
                m_no_alloc[free_m] <= b_no_alloc;
                m_evicting[free_m] <= !b_no_alloc && victim_dirty;
                for (int w = 0; w < 4; w++) m_written[free_m][w] <= 0;
                for (int w = 0; w < WAITERS; w++) m_waiter[free_m][w] <= 0;
                if (b_req.write) begin
                    m_written[free_m][b_req.address[5:4]] <= b_req.mask;
                end else if (!b_req.prefetch) begin
                    m_waiter[free_m][0] <= 1;
                    m_waiter_tag[free_m][0] <= b_req.tag;
                    m_waiter_word[free_m][0] <= b_req.address[5:4];
                end
                if (!b_no_alloc && victim_dirty) begin
                    evict_active <= 1; evict_word <= 0; evict_way <= victim_way;
                    evict_line <= {victim_tag.tag, b_set};
                end
            end
            // Eviction: copy the victim's four words (each read lands the
            // next clock), then write it back.
            if (evict_active) begin
                evict_word <= evict_word + 1'b1;
                if (evict_word == 3) begin
                    evict_active <= 0;
                    wb_busy <= 1; wb_sent <= 0; wb_line <= evict_line;
                end
            end
            if (evict_copy_valid && evict_copy_word == 3)
                for (int k = 0; k < MSHRS; k++)
                    if (m_valid[k] && m_evicting[k] && m_line[k][SET_BITS-1:0] == evict_copy_set &&
                        m_way[k] == evict_copy_way)
                        m_evicting[k] <= 0;
            if (writeback_valid && writeback_ready) wb_sent <= 1;
            if (writeback_done && wb_busy) begin
                wb_busy <= 0;
                if (writeback_error) error <= 1;
            end
            // Fill requests and beats.
            if (read_valid && read_ready) m_issued[issue_m] <= 1;
            if (beat_valid) begin
                logic beat_has_wr;
                beat_has_wr = |{m_written[beat_owner][0], m_written[beat_owner][1],
                                m_written[beat_owner][2], m_written[beat_owner][3]} ||
                              (b_join_write && line_m == beat_owner);
                m_beat_got[beat_owner][beat_index] <= 1'b1;
                if (beat_error) error <= 1;
                if (beat_index == 3) begin
                    if (m_no_alloc[beat_owner] && !beat_has_wr) begin
                        m_installed[beat_owner] <= 1'b1;
                        m_state[beat_owner]     <= M_DRAIN;
                    end else begin
                        m_state[beat_owner] <= M_FILLED;
                    end
                end
            end
            // Install: four words, then the tag (dirty if a write merged), or stream
            // dirty CR0.CD no-alloc MSHRs straight into evict_buffer -> AXI writeback.
            if (install_active) begin
                install_word <= install_word + 1'b1;
                if (install_word == 3) begin
                    install_active <= 0;
                    m_installed[install_m] <= 1;
                    m_state[install_m] <= M_DRAIN;
                    if (m_no_alloc[install_m]) begin
                        wb_busy <= 1'b1;
                        wb_sent <= 1'b0;
                        wb_line <= m_line[install_m];
                    end
                end
            end else if (install_found) begin
                install_active <= 1; install_m <= install_pick; install_word <= 0;
                m_state[install_pick] <= M_INSTALL;
            end
            // Waiting reads answer as soon as their beat has landed.
            if (INSTALL_BRAM) begin
                if (drain_emit) begin
                    response_valid  <= 1'b1;
                    response_data   <= drain_line_word;
                    response_tag    <= drain_r_tag_q;
                    drain_r_valid_q <= 1'b0;
                end
                if (drain_take) begin
                    drain_r_valid_q <= 1'b1;
                    drain_r_tag_q   <= m_waiter_tag[drain_m][drain_w];
                    drain_r_wmask_q <= m_written[drain_m][m_waiter_word[drain_m][drain_w]];
                    m_waiter[drain_m][drain_w] <= 0;
`ifndef SYNTHESIS
                    drain_r_ref_q   <= merge(fill_data[drain_index], write_data[drain_index],
                                             m_written[drain_m][m_waiter_word[drain_m][drain_w]]);
`endif
                end
            end else if (drain) begin
                response_valid <= 1;
                response_data <= drain_line_word;
                response_tag <= m_waiter_tag[drain_m][drain_w];
                m_waiter[drain_m][drain_w] <= 0;
            end
            // A buffer frees once installed and drained.
            for (int k = 0; k < MSHRS; k++) begin
                logic waiting;
                waiting = 0;
                for (int w = 0; w < WAITERS; w++)
                    waiting |= m_waiter[k][w] && !(drain_take && drain_m == 2'(k) && drain_w == $clog2(WAITERS)'(w));
                if (m_valid[k] && m_installed[k] && !waiting) m_valid[k] <= 0;
            end
            // Flush: walk all sets and ways once idle, writing back dirty lines unless flush_no_wb (INVD).
            if (flush && !flush_seen && !flush_active && idle_for_flush) begin
                flush_seen <= 1; fstate <= F_READ; flush_set <= 0; flush_way <= 0;
                pf_tbl_valid_q <= '0;
            end
            if (!flush) flush_seen <= 0;
            case (fstate)
                F_READ: fstate <= F_CHECK;
                F_CHECK: if (!flush_no_wb && tag_q[flush_way].valid && tag_q[flush_way].dirty) begin
                    evict_active <= 1; evict_word <= 0; evict_way <= flush_way;
                    evict_line <= {tag_q[flush_way].tag, flush_set};
                    fstate <= F_EVICT;
                end else fstate <= F_NEXT;
                F_EVICT: if (wb_busy) fstate <= F_WAIT;
                F_WAIT: if (writeback_done) fstate <= F_NEXT;
                F_NEXT: begin
                    if (&flush_set && flush_way == way_t'(WAYS - 1)) begin
                        fstate <= F_IDLE; flush_done <= 1;
                    end else if (flush_way == way_t'(WAYS - 1)) begin
                        flush_way <= 0; flush_set <= flush_set + 1'b1; fstate <= F_READ;
                    end else begin
                        flush_way <= flush_way + 1'b1; fstate <= F_READ;
                    end
                end
                default: ;
            endcase
        end
    end
    // L2 Eviction copy pipeline: victim word lands one clock after its read.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            evict_copy_valid <= 0; evict_copy_word <= 0; evict_copy_set <= 0; evict_copy_way <= 0;
        end else begin
            evict_copy_valid <= evict_active;
            evict_copy_word <= evict_word;
            evict_copy_set <= evict_line[SET_BITS-1:0];
            evict_copy_way <= evict_way;
        end
    end
    assign idle_for_flush = !scrubbing && !b_valid && retry_count == 0 && !any_miss && !drain_r_valid_q &&
                            !evict_active && !wb_busy && !install_active;

`ifndef SYNTHESIS
    // Simulation checks: unique way hit, one response per clock, beats only
    // for issued buffers, retry buffer bound, one tag/data writer per clock,
    // and writeback line held until its response.
    always_ff @(posedge clk) if (reset_n && !scrubbing) begin
        assert (!b_valid || $countones(way_hit) <= 1) else $fatal(1, "L2: duplicate tag across ways");
        assert (!(b_read_hit && b_hit_needs_tag)) else $fatal(1, "L2: impossible stage-B combination");
        assert (!beat_valid || (m_valid[beat_owner] && m_issued[beat_owner] && m_state[beat_owner] == M_FILL))
        else $fatal(1, "L2: fill beat for an idle miss buffer");
        assert (!(b_allocate && install_active && install_word == 3)) else $fatal(1, "L2: two tag writers");
        assert (!(b_write_hit && install_active)) else $fatal(1, "L2: two data writers");
        assert (!(evict_active && b_allocate && !b_no_alloc && victim_dirty))
        else $fatal(1, "L2: second eviction while one copies");
        assert (!(b_retry && retry_count == 2)) else $fatal(1, "L2: retry buffer overflow");
        assert (!(evict_copy_valid && wb_busy && wb_sent)) else $fatal(1, "L2: victim changed during its writeback");
        assert (!install_active || !INSTALL_BRAM ||
                install_line_word == merge(fill_data[install_index], write_data[install_index],
                                           m_written[install_m][install_word]))
            else $fatal(1, "L2: INSTALL_BRAM word diverged from reference MSHR storage");
        assert (!INSTALL_BRAM || !drain_emit || drain_line_word == drain_r_ref_q)
            else $fatal(1, "L2: INSTALL_BRAM drain word diverged from reference MSHR storage");
        assert (!INSTALL_BRAM || !(drain_take && ((|mshr_wr_mask && mshr_wr_addr == drain_index) ||
                                                  (beat_valid && {beat_owner, beat_index} == drain_index))))
            else $fatal(1, "L2: INSTALL_BRAM drain read collided with MSHR write");
    end
`endif
`ifdef Z86_SIM_L2_PROBE
    // Simulation only (z86_pc/sim/guest_memory.cpp): a coherent read for the
    // host when the L2 is idle, which must see dirty lines that DDR does not
    // hold yet.
    generate
        if (WAYS >= 4) begin : gen_probe_hi
            function automatic bit probe_hi(input logic [SET_BITS-1:0] s,
                                            input logic [SET_BITS+1:0] da,
                                            input logic [TAG_BITS-1:0] tg,
                                            input logic [1:0] wsel,
                                            output int unsigned word);
                tag_entry_t t2, t3;
                word = 32'd0;
                t2 = way[2].tag_ram.block.storage[s];
                if (t2.valid && t2.tag == tg) begin
                    word = way[2].data_ram.ultra.storage[da][wsel*32+:32];
                    return 1'b1;
                end
                t3 = way[3].tag_ram.block.storage[s];
                if (t3.valid && t3.tag == tg) begin
                    word = way[3].data_ram.ultra.storage[da][wsel*32+:32];
                    return 1'b1;
                end
                return 1'b0;
            endfunction
        end else begin : gen_probe_hi
            function automatic bit probe_hi(input logic [SET_BITS-1:0] s,
                                            input logic [SET_BITS+1:0] da,
                                            input logic [TAG_BITS-1:0] tg,
                                            input logic [1:0] wsel,
                                            output int unsigned word);
                word = 32'd0;
                return 1'b0;
            endfunction
        end
    endgenerate
    export "DPI-C" function z86_l2_probe;
    function bit z86_l2_probe(input int unsigned probe_address, output int unsigned word);
        tag_entry_t t0, t1;
        logic [SET_BITS-1:0] s;
        logic [SET_BITS+1:0] da;
        logic [TAG_BITS-1:0] tg;
        word = 32'd0;
        if (scrubbing) return 1'b0;
        s  = probe_address[SET_BITS+5:6];
        da = probe_address[SET_BITS+5:4];
        tg = probe_address[31:SET_BITS+6];
        t0 = way[0].tag_ram.block.storage[s];
        if (t0.valid && t0.tag == tg) begin
            word = way[0].data_ram.ultra.storage[da][probe_address[3:2]*32+:32];
            return 1'b1;
        end
        if (WAYS >= 2) begin
            t1 = way[1].tag_ram.block.storage[s];
            if (t1.valid && t1.tag == tg) begin
                word = way[1].data_ram.ultra.storage[da][probe_address[3:2]*32+:32];
                return 1'b1;
            end
        end
        return gen_probe_hi.probe_hi(s, da, tg, probe_address[3:2], word);
    endfunction
`endif
endmodule
