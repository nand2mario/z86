// Backside bus logic: US5721855 Fig. 1 BBL 108 with the L2 cache 156, after
// Fig. 33's request → L2 access → data return sequence, whose L2 accesses
// overlap. The L2 and its transport live inside the CPU's bus cluster
// (doc/specification/cache.md, v16): requests come from the EBL (tagged
// cacheable CPU traffic, several outstanding) and from the coherent port (the
// platform's DMA and auxiliary masters, P6's external snoop 3120 → BBL path),
// alternating when both wait. The non-blocking L2 (memory/l2_cache.sv)
// answers out of order by tag over pipelined AXI line reads
// (bus/axi_lines.sv); uncached coherent accesses use one AXI beat
// (bus/axi_scalar.sv) while the L2's transport is idle. z86 deviations: no
// backside bus, the arrays are on chip; no MESI, only valid/dirty.
//
// Memory reset: the BBL runs on the memory domain's reset, not the CPU's, so
// dirty L2 data survives a CPU reset. A CPU reset advances the request epoch
// carried in every CPU tag; answers to an earlier epoch are dropped. The
// platform flushes the L2 with cache_invalidate (and by changing memory_base)
// before reading DDR itself.
module bbl
    import z86_pkg::*;
#(
    parameter integer      L2_SIZE_KIB       = L2_KIB,
    parameter bit          L2_PREFETCH       = PREFETCH_EN,
    parameter logic [31:0] CACHEABLE_LIMIT   = 32'h0800_0000,
    parameter bit          REPORT_CPU_WRITES = 0
) (
    input  logic         clk,
    input  logic         reset_n,           // memory-domain reset
    input  logic         cpu_reset_n,       // the CPU's, for the request epoch
    input  logic [39:0]  memory_base,
    input  logic         cache_invalidate,
    output logic         cache_ready,
    // CPU requests from the EBL: cacheable only, one 16-byte word each, tagged
    // {channel, slot[3:0]}; reads answer by tag, writes are posted.
    input  logic         cpu_valid,
    output logic         cpu_ready,
    input  logic         cpu_write,
    input  logic [31:0]  cpu_address,
    input  logic [127:0] cpu_data,          // in its lanes of the 16-byte word
    input  logic [15:0]  cpu_mask,
    input  logic [4:0]   cpu_tag,
    output logic         cpu_response_valid,
    output logic [127:0] cpu_response_data,
    output logic [4:0]   cpu_response_tag,
    output logic         cpu_idle,          // every accepted write performed
    // L1D coherent clean/invalidate and dirty-flush coordination (v19 M4).
    output logic         d_clean_req_valid,
    output logic [31:0]  d_clean_req_addr,
    output logic         d_clean_req_inv,
    input  logic         d_clean_busy = 1'b0,
    output logic         d_flush_req,
    input  logic         d_dirty_drained = 1'b1,
    // CPU WBINVD/INVD maintenance handshake (M5.5 / F3) and CR0.CD no-fill control (M5.6 / F4).
    input  logic         cpu_flush_req,
    input  logic         cpu_flush_no_wb,
    output logic         cpu_flush_done,
    input  logic         cr0_cd,
    // Coherent port: the platform's memory masters, one read at a time,
    // through a one-entry holding register: coherent_available promises
    // that a request presented next clock is accepted (the aux window's
    // producer depends on it). Cacheability is decided here by the CPU's own
    // memory-type function.
    output logic         coherent_available,
    input  logic         coherent_valid,
    output logic         coherent_ready,
    input  logic         coherent_write,
    input  logic [31:0]  coherent_address,  // guest byte address, aligned to size
    input  logic [2:0]   coherent_size,     // uncached AXI size: 2, 3 or 4
    input  logic [127:0] coherent_data,
    input  logic [15:0]  coherent_mask,
    output logic         coherent_response_valid,
    output logic [127:0] coherent_response_data,
    // L1 invalidation: a cacheable write was accepted, from the CPU (the
    // I-cache's self-modifying-code snoop) or a platform master (both L1s).
    output logic         snoop_valid,
    output logic         snoop_coherent,
    output logic [31:0]  snoop_address,
    output logic         idle,
    output logic [8:0]   debug_state,
    output logic [31:0]  cache_hits, cache_misses, cache_fill_beats,
    output logic         ev_l2_hit, ev_l2_miss,
    output logic [31:0]  read_beat_count, response_error_count,
    output logic [0:0]   m_axi_awid,
    output logic [39:0]  m_axi_awaddr,
    output logic [7:0]   m_axi_awlen,
    output logic [2:0]   m_axi_awsize,
    output logic [1:0]   m_axi_awburst,
    output logic         m_axi_awlock,
    output logic [3:0]   m_axi_awcache,
    output logic [2:0]   m_axi_awprot,
    output logic [3:0]   m_axi_awqos,
    output logic         m_axi_awvalid,
    input  logic         m_axi_awready,
    output logic [127:0] m_axi_wdata,
    output logic [15:0]  m_axi_wstrb,
    output logic         m_axi_wlast,
    output logic         m_axi_wvalid,
    input  logic         m_axi_wready,
    input  logic [0:0]   m_axi_bid,
    input  logic [1:0]   m_axi_bresp,
    input  logic         m_axi_bvalid,
    output logic         m_axi_bready,
    output logic [0:0]   m_axi_arid,
    output logic [39:0]  m_axi_araddr,
    output logic [7:0]   m_axi_arlen,
    output logic [2:0]   m_axi_arsize,
    output logic [1:0]   m_axi_arburst,
    output logic         m_axi_arlock,
    output logic [3:0]   m_axi_arcache,
    output logic [2:0]   m_axi_arprot,
    output logic [3:0]   m_axi_arqos,
    output logic         m_axi_arvalid,
    input  logic         m_axi_arready,
    input  logic [0:0]   m_axi_rid,
    input  logic [127:0] m_axi_rdata,
    input  logic [1:0]   m_axi_rresp,
    input  logic         m_axi_rlast,
    input  logic         m_axi_rvalid,
    output logic         m_axi_rready
);
    // L2 tag: {coherent, epoch[1:0], CPU channel and 4-bit slot}.
    localparam integer TAG_W = 8;
    logic [39:0] active_base;
    logic [1:0] epoch;
    logic cpu_was_running, bypass_active, coherent_read_pending, turn;
    logic flush_inflight, invalidation_done;
    logic l2_ready, l2_response, l2_writes, l2_flush_done, l2_idle, l2_error, transport_idle;
    logic [127:0] l2_data;
    logic [TAG_W-1:0] l2_tag;
    logic scalar_ready, scalar_response, scalar_error, scalar_idle;
    logic [127:0] scalar_data;
    // Coherent holding register.
    logic ch_valid, ch_write, ch_clean_ok_q, ch_cached_q;
    logic [31:0] ch_address;
    logic [2:0] ch_size;
    logic [127:0] ch_data;
    logic [15:0] ch_mask;

    // 1-entry CPU request skid + 1-cycle registered snoop output (severs L2 tag_ram
    // BRAM b_retry -> l2_ready -> cpu_ready / snoop_valid -> EBL / DCU / MOB / PMH).
    logic         cpu_skid_valid_q, cpu_skid_write_q;
    logic [1:0]   cpu_skid_epoch_q;
    (* extract_reset = "no" *) logic [31:0]  cpu_skid_addr_q;
    (* extract_reset = "no" *) logic [127:0] cpu_skid_data_q;
    (* extract_reset = "no" *) logic [15:0]  cpu_skid_mask_q;
    (* extract_reset = "no" *) logic [4:0]   cpu_skid_tag_q;
    logic         snoop_valid_q, snoop_coherent_q;
    (* extract_reset = "no" *) logic [31:0]  snoop_address_q;

    // L1D dirty lines drain into L2 first before L2 flushes on invalidation or base change.
    logic d_flush_req_q, cpu_flush_done_q;
    wire sys_flush_needed = (cache_invalidate && !invalidation_done) || memory_base != active_base;
    wire cpu_flush_needed = cpu_flush_req && !cpu_flush_done_q;
    wire flush_needed     = sys_flush_needed || cpu_flush_needed;
    wire l2_flush_no_wb   = cpu_flush_needed && cpu_flush_no_wb && !sys_flush_needed;
    assign d_flush_req    = d_flush_req_q;
    assign cpu_flush_done = cpu_flush_done_q;
    // A held coherent request, skid entry, and any dirty L1D writebacks drain first before L2 flush.
    wire flush_request = flush_needed && !d_flush_req_q && d_dirty_drained && !flush_inflight &&
                         !bypass_active && !ch_valid && !cpu_skid_valid_q;
    wire coherent_cached = ch_cached_q;
    assign d_clean_req_valid = ch_valid && coherent_cached && !flush_inflight && !bypass_active;
    assign d_clean_req_addr  = ch_address;
    assign d_clean_req_inv   = ch_write;
    // An uncached coherent access owns AXI alone: the L2 and its transport idle.
    wire bypass_ready = l2_idle && transport_idle && scalar_ready && !bypass_active;
    // Use registered `!ch_clean_ok_q` instead of combinational `d_clean_busy` so L1D clean
    // probes never loop through `open -> l2_valid -> snoop_valid -> L1D -> MOB` (41 levels).
    wire open = (!flush_needed && !flush_inflight && !cache_invalidate && !bypass_active) ||
                ((d_flush_req || (d_clean_req_valid && !ch_clean_ok_q)) && !bypass_active &&
                 !(cpu_was_running && !cpu_reset_n));
    wire block_cpu_for_ch = ch_valid && !(d_clean_req_valid && !ch_clean_ok_q);
    wire cpu_accept_open  = open && !block_cpu_for_ch;
    assign coherent_available = !ch_valid && !coherent_read_pending && !cache_invalidate;
    assign coherent_ready = coherent_valid && coherent_available;

    // Fig. 33 pipestage 52: the next L2 request. When a cached coherent request
    // hits a dirty L1D line, d_clean_busy holds select_coherent low while open
    // lets the EBL write L1D's dirty sublines into L2 first.
    logic coherent_eligible, select_coherent, l2_valid, l2_write, l2_take;
    logic [31:0] l2_address;
    logic [127:0] l2_wdata;
    logic [15:0] l2_mask;
    logic [TAG_W-1:0] l2_req_tag;
    // Stage 52: arbitrate coherent port vs EBL CPU requests (skid first, else 0-cycle cut-through) into L2.
    always_comb begin
        coherent_eligible = ch_valid && !flush_inflight && !bypass_active && !cpu_skid_valid_q &&
                            (coherent_cached ? ch_clean_ok_q : bypass_ready);
        select_coherent = coherent_eligible;
        l2_valid   = select_coherent ? coherent_cached :
                     (cpu_skid_valid_q ? open : (cpu_accept_open && cpu_valid));
        l2_write   = select_coherent ? ch_write    : (cpu_skid_valid_q ? cpu_skid_write_q : cpu_write);
        l2_address = select_coherent ? ch_address  : (cpu_skid_valid_q ? cpu_skid_addr_q  : cpu_address);
        l2_wdata   = select_coherent ? ch_data     : (cpu_skid_valid_q ? cpu_skid_data_q  : cpu_data);
        l2_mask    = select_coherent ? ch_mask     : (cpu_skid_valid_q ? cpu_skid_mask_q  : cpu_mask);
        l2_req_tag = select_coherent ? {1'b1, 2'b00, 5'd0} :
                     {1'b0, (cpu_skid_valid_q ? cpu_skid_epoch_q : epoch),
                            (cpu_skid_valid_q ? cpu_skid_tag_q   : cpu_tag)};
    end
    wire bypass_request = select_coherent && !coherent_cached;
    assign l2_take   = l2_valid && l2_ready;
    assign cpu_ready = !cpu_skid_valid_q && cpu_accept_open;
    wire ch_take = select_coherent && (coherent_cached ? l2_take : bypass_request);
    // Stage 54: register L2 read answers returning to EBL/L1I/L1D (+1 cycle on L1
    // misses only, severing cross-die L2 -> BBL -> EBL -> DCU/L1I -> MOB paths);
    // re-qualify epoch and cpu_reset_n at output so warm CPU resets drop stale beats immediately.
    logic         cpu_resp_valid_q;
    logic [1:0]   cpu_resp_epoch_q;
    (* extract_reset = "no" *) logic [127:0] cpu_resp_data_q;
    (* extract_reset = "no" *) logic [4:0]   cpu_resp_tag_q;
    always_ff @(posedge clk) begin : cpu_resp_pipe_ff
        if (!reset_n) begin
            cpu_resp_valid_q <= 1'b0;
            cpu_resp_epoch_q <= 2'd0;
        end else begin
            cpu_resp_valid_q <= l2_response && !l2_tag[7] && l2_tag[6:5] == epoch &&
                                (cpu_reset_n || d_flush_req);
            cpu_resp_epoch_q <= l2_tag[6:5];
        end
        cpu_resp_data_q <= l2_data;
        cpu_resp_tag_q  <= l2_tag[4:0];
    end
    assign cpu_response_valid = cpu_resp_valid_q && (cpu_resp_epoch_q == epoch) &&
                                (cpu_reset_n || d_flush_req);
    assign cpu_response_data  = cpu_resp_data_q;
    assign cpu_response_tag   = cpu_resp_tag_q;
    assign coherent_response_valid = (l2_response && l2_tag[7]) || scalar_response;
    assign coherent_response_data = scalar_response ? scalar_data : l2_data;
    assign cpu_idle = !l2_writes && !(cpu_skid_valid_q && cpu_skid_write_q);
    assign snoop_valid = snoop_valid_q;
    assign snoop_coherent = snoop_coherent_q;
    assign snoop_address = snoop_address_q;
    assign idle = l2_idle && !cpu_skid_valid_q && !snoop_valid_q && !cpu_resp_valid_q &&
                  transport_idle && scalar_idle && !bypass_active &&
                  d_dirty_drained && !flush_needed && !flush_inflight &&
                  !coherent_read_pending && !ch_valid;
    assign debug_state = {scalar_idle, transport_idle, l2_idle, invalidation_done,
                          flush_inflight, d_flush_req_q, d_clean_busy, ch_valid, bypass_active};
    assign cache_ready = l2_ready;

    logic read_valid, read_ready, beat_valid, beat_error;
    logic [31:0] read_address, writeback_address;
    logic [1:0] read_owner, beat_owner, beat_index;
    logic [127:0] beat_data;
    logic [511:0] writeback_line;
    logic writeback_valid, writeback_ready, writeback_done, writeback_error;
    logic [31:0] l2_hit_count, l2_miss_count;
    l2_cache #(.SIZE_KIB(L2_SIZE_KIB), .WAYS(z86_pkg::L2_WAYS), .MSHRS(z86_pkg::L2_MSHRS),
               .TAG_W(TAG_W), .WAITERS(z86_pkg::L2_WAITERS), .PREFETCH(L2_PREFETCH),
               .INSTALL_BRAM(z86_pkg::L2_INSTALL_BRAM)) cache (
        .clk, .reset_n,
        .request_valid(l2_valid), .request_ready(l2_ready),
        .request_write(l2_write), .request_address(l2_address), .request_data(l2_wdata),
        .request_mask(l2_mask), .request_tag(l2_req_tag),
        .response_valid(l2_response), .response_data(l2_data), .response_tag(l2_tag),
        .writes_pending(l2_writes),
        // Stage 52: drive L2 flush from registered `flush_inflight` so L1D
        // `d_dirty_drained -> flush_request` never loops combinationally through
        // `l2_ready -> snoop_valid -> L1D -> MOB` (37 levels).
        .flush(flush_inflight), .flush_no_wb(l2_flush_no_wb), .cr0_cd(cr0_cd), .flush_done(l2_flush_done), .idle(l2_idle), .error(l2_error),
        .hit_count(l2_hit_count), .miss_count(l2_miss_count),
        .ev_hit(ev_l2_hit), .ev_miss(ev_l2_miss),
        .read_valid, .read_ready, .read_address, .read_owner,
        .beat_valid, .beat_owner, .beat_index, .beat_data, .beat_error,
        .writeback_valid, .writeback_ready, .writeback_address, .writeback_line,
        .writeback_done, .writeback_error
    );
    assign cache_hits = l2_hit_count;
    assign cache_misses = l2_miss_count;

    // Stage 52/54: update CPU skid buffer and 1-cycle registered snoop output.
    always_ff @(posedge clk) begin : cpu_skid_and_snoop_ff
        if (!reset_n) begin
            cpu_skid_valid_q <= 1'b0;
            cpu_skid_write_q <= 1'b0;
            cpu_skid_epoch_q <= 2'd0;
            snoop_valid_q    <= 1'b0;
            snoop_coherent_q <= 1'b0;
        end else begin
            snoop_valid_q    <= l2_take && l2_write;
            snoop_coherent_q <= select_coherent;
            if (cpu_skid_valid_q) begin
                if ((!select_coherent && l2_take) || (cpu_was_running && !cpu_reset_n && !cpu_skid_write_q))
                    cpu_skid_valid_q <= 1'b0;
            end else if (cpu_valid && cpu_ready && !l2_take) begin
                cpu_skid_valid_q <= !(cpu_was_running && !cpu_reset_n && !cpu_write);
                cpu_skid_write_q <= cpu_write;
                cpu_skid_epoch_q <= (cpu_was_running && !cpu_reset_n) ? (epoch + 2'd1) : epoch;
            end
        end
        if (l2_take && l2_write)
            snoop_address_q <= l2_address;
        if (!cpu_skid_valid_q && cpu_valid && cpu_ready && !l2_take) begin
            cpu_skid_addr_q <= cpu_address;
            cpu_skid_data_q <= cpu_data;
            cpu_skid_mask_q <= cpu_mask;
            cpu_skid_tag_q  <= cpu_tag;
        end
    end

    // Non-pipelined control: the epoch, coherent read ownership, the
    // arbitration turn, the uncached owner, flush completion and counters.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            active_base <= 0; epoch <= 0; cpu_was_running <= 0; bypass_active <= 0;
            coherent_read_pending <= 0; turn <= 0;
            ch_valid <= 0; ch_write <= 0; ch_clean_ok_q <= 0; ch_cached_q <= 0;
            ch_address <= 0; ch_size <= 0; ch_data <= 0; ch_mask <= 0;
            flush_inflight <= 0; invalidation_done <= 0; d_flush_req_q <= 0; cpu_flush_done_q <= 0;
            read_beat_count <= 0; response_error_count <= 0; cache_fill_beats <= 0;
        end else begin
            cpu_was_running <= cpu_reset_n;
            d_flush_req_q   <= sys_flush_needed && !flush_inflight && !ch_valid && !d_dirty_drained;
            if (cpu_was_running && !cpu_reset_n) epoch <= epoch + 2'd1;
            if (!cache_invalidate) invalidation_done <= 0;
            if (!cpu_flush_req) cpu_flush_done_q <= 0;
            if (flush_request) flush_inflight <= 1;
            if (l2_flush_done) begin
                active_base <= memory_base; flush_inflight <= 0;
                invalidation_done <= cache_invalidate;
                if (cpu_flush_req) cpu_flush_done_q <= 1;
            end
            if (l2_take || bypass_request) turn <= !select_coherent;
            if (ch_valid && coherent_cached && !flush_inflight && !bypass_active && !d_clean_busy && !cpu_skid_valid_q)
                ch_clean_ok_q <= 1;
            else if (!ch_valid || d_clean_busy || flush_inflight || bypass_active || cpu_skid_valid_q)
                ch_clean_ok_q <= 0;
            if (ch_take) begin
                ch_valid <= 0;
                ch_clean_ok_q <= 0;
            end
            if (coherent_ready) begin
                ch_valid <= 1; ch_write <= coherent_write; ch_address <= coherent_address;
                ch_cached_q <= l2_cacheable(coherent_address, CACHEABLE_LIMIT);
                ch_clean_ok_q <= 0;
                ch_size <= coherent_size; ch_data <= coherent_data; ch_mask <= coherent_mask;
                if (!coherent_write) coherent_read_pending <= 1;
            end
            if (coherent_response_valid) coherent_read_pending <= 0;
            if (bypass_request) bypass_active <= 1;
            if (bypass_active && scalar_idle && !bypass_request) bypass_active <= 0;
            if (m_axi_rvalid && m_axi_rready) begin
                read_beat_count <= read_beat_count + 1'b1;
                if (!bypass_active) cache_fill_beats <= cache_fill_beats + 1'b1;
            end
            if ((m_axi_bvalid && m_axi_bready && m_axi_bresp != 0) ||
                (m_axi_rvalid && m_axi_rready && m_axi_rresp != 0))
                response_error_count <= response_error_count + 1'b1;
        end
    end

    // AXI: the uncached path owns the master while bypass_active, otherwise
    // the L2 line transport. Both use ID 0, INCR bursts and normal
    // non-cacheable bufferable attributes; ID 0 keeps the line reads in order.
    logic [39:0] s_araddr, s_awaddr, l_araddr, l_awaddr;
    logic [7:0] l_arlen, l_awlen;
    logic [2:0] s_arsize, s_awsize, l_arsize, l_awsize;
    logic [1:0] l_arburst, l_awburst;
    logic s_arvalid, s_awvalid, s_rready, s_bready, s_wvalid;
    logic l_arvalid, l_awvalid, l_rready, l_bready, l_wvalid, l_wlast;
    logic [127:0] s_wdata, l_wdata;
    logic [15:0] s_wstrb, l_wstrb;
    axi_scalar scalar (
        .clk, .reset_n, .memory_base(active_base),
        .request_valid(bypass_request), .request_ready(scalar_ready),
        .request_write(ch_write), .request_address(ch_address),
        .request_size(ch_size), .request_data(ch_data), .request_mask(ch_mask),
        .response_valid(scalar_response), .response_data(scalar_data),
        .response_error(scalar_error), .idle(scalar_idle),
        .araddr(s_araddr), .awaddr(s_awaddr), .arsize(s_arsize), .awsize(s_awsize),
        .arvalid(s_arvalid), .awvalid(s_awvalid),
        .arready(m_axi_arready && bypass_active), .awready(m_axi_awready && bypass_active),
        .rdata(m_axi_rdata), .rresp(m_axi_rresp), .bresp(m_axi_bresp),
        .rvalid(m_axi_rvalid && bypass_active), .rlast(m_axi_rlast),
        .bvalid(m_axi_bvalid && bypass_active),
        .rready(s_rready), .bready(s_bready),
        .wdata(s_wdata), .wstrb(s_wstrb), .wvalid(s_wvalid),
        .wready(m_axi_wready && bypass_active)
    );
    axi_lines transport (
        .clk, .reset_n, .memory_base(active_base), .idle(transport_idle),
        .read_valid, .read_ready, .read_address, .read_owner,
        .beat_valid, .beat_owner, .beat_index, .beat_data, .beat_error,
        .writeback_valid, .writeback_ready, .writeback_address, .writeback_line,
        .writeback_done, .writeback_error,
        .araddr(l_araddr), .awaddr(l_awaddr), .arlen(l_arlen), .awlen(l_awlen),
        .arsize(l_arsize), .awsize(l_awsize), .arburst(l_arburst), .awburst(l_awburst),
        .arvalid(l_arvalid), .awvalid(l_awvalid),
        .arready(m_axi_arready && !bypass_active), .awready(m_axi_awready && !bypass_active),
        .rdata(m_axi_rdata), .rresp(m_axi_rresp), .bresp(m_axi_bresp),
        .rvalid(m_axi_rvalid && !bypass_active), .rlast(m_axi_rlast),
        .bvalid(m_axi_bvalid && !bypass_active),
        .rready(l_rready), .bready(l_bready),
        .wdata(l_wdata), .wstrb(l_wstrb), .wvalid(l_wvalid), .wlast(l_wlast),
        .wready(m_axi_wready && !bypass_active)
    );
    assign m_axi_awid = '0;
    assign m_axi_arid = '0;
    assign m_axi_awlock = 0;
    assign m_axi_arlock = 0;
    assign m_axi_awcache = 4'b0011;
    assign m_axi_arcache = 4'b0011;
    assign m_axi_awprot = '0;
    assign m_axi_arprot = '0;
    assign m_axi_awqos = '0;
    assign m_axi_arqos = '0;
    assign m_axi_awaddr = bypass_active ? s_awaddr : l_awaddr;
    assign m_axi_awlen = bypass_active ? 8'd0 : l_awlen;
    assign m_axi_awsize = bypass_active ? s_awsize : l_awsize;
    assign m_axi_awburst = bypass_active ? 2'b01 : l_awburst;
    assign m_axi_awvalid = bypass_active ? s_awvalid : l_awvalid;
    assign m_axi_wdata = bypass_active ? s_wdata : l_wdata;
    assign m_axi_wstrb = bypass_active ? s_wstrb : l_wstrb;
    assign m_axi_wlast = bypass_active ? 1'b1 : l_wlast;
    assign m_axi_wvalid = bypass_active ? s_wvalid : l_wvalid;
    assign m_axi_bready = bypass_active ? s_bready : l_bready;
    assign m_axi_araddr = bypass_active ? s_araddr : l_araddr;
    assign m_axi_arlen = bypass_active ? 8'd0 : l_arlen;
    assign m_axi_arsize = bypass_active ? s_arsize : l_arsize;
    assign m_axi_arburst = bypass_active ? 2'b01 : l_arburst;
    assign m_axi_arvalid = bypass_active ? s_arvalid : l_arvalid;
    assign m_axi_rready = bypass_active ? s_rready : l_rready;

`ifndef SYNTHESIS
`ifdef Z86_SIM_L2_WRITE_TRACE
    // Simulation only: report each CPU write as the L2 accepts it when running
    // without l1_dcache's direct CPU store trace (e.g. Z86_UNCACHED + Z86_L2).
    import "DPI-C" function void z86_l2_cpu_write(input int unsigned address,
                                                  input int unsigned data, input int unsigned be);
    always_ff @(posedge clk)
        if (REPORT_CPU_WRITES && reset_n && cpu_valid && cpu_ready && cpu_write)
            for (int lane = 0; lane < 4; lane++)
                if (|cpu_mask[lane*4+:4])
                    z86_l2_cpu_write({cpu_address[31:4], 4'(lane * 4)}, cpu_data[lane*32+:32],
                                     32'(cpu_mask[lane*4+:4]));
`endif
    // Simulation check: an uncached coherent access never overlaps L2 traffic.
    always_ff @(posedge clk) if (reset_n)
        assert (!(bypass_active && (l2_take || !transport_idle)))
        else $fatal(1, "BBL: uncached access overlapped the L2's AXI traffic");
`endif
endmodule
