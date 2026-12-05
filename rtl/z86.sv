// z86 top level. The v16 L1 caches (fetch/l1_icache.sv, memory/l1_dcache.sv)
// are the default; Z86_UNCACHED selects the uncached transport instead, and
// Z86_IDEAL_DCACHE the behavioral always-hit CPI experiment. Z86_L2 adds the v16 bus cluster's BBL and L2 (doc/specification/cache.md):
// cacheable requests stay inside the CPU and reach memory through its AXI4
// master; the platform's memory masters use the coherent port.
module z86
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter        PROTECT_UMA_ROM    = 0,
    parameter        DCACHE_SET_BITS    = 7,
    parameter        ICACHE_SET_BITS    = 8,
    parameter        ENABLE_X87         = 0,
    parameter        ENABLE_DEVICE_MMIO = 0,
    parameter [31:0] DEVICE_MMIO_MASK   = 32'hff00_0000,
    parameter [15:0] LOW_1MB_UC_MASK    = 16'h0c00,
    parameter [ 6:0] CLOCK_RATE_MHZ     = 7'd85,
    parameter [31:0] ROB_TAG_LIMIT      = UOP_TAG_LIMIT,
    parameter [31:0] FETCH_EPOCH_LIMIT  = 32'h0fffffff,
    parameter integer L2_SIZE_KIB       = L2_KIB,
    parameter [31:0] CACHEABLE_LIMIT    = 32'h0800_0000
) (
    input  logic clk,
    input  logic reset_n,

    // External bus and system interface.
    input  logic         device_mmio_enable,
    input  logic [31:0]  device_mmio_base,
    output logic [31:2]  addr,
    output logic [3:0]   be,
    output logic [7:0]   burstcount,
    output logic         line_read,
    input  logic [31:0]  din,
    input  logic [127:0] line_din,
    output logic [31:0]  dout,
    output logic         valid,
    input  logic         ready,
    output logic         write,
    output logic         io,
    input  logic         resp_valid,
    input  logic         line_resp_valid,
    input  logic         intr,
    input  logic         nmi,
    output logic         inta,
    input  logic [31:0]  snoop_addr,
    input  logic         snoop_valid,
    input  logic         a20_enable,
    input  logic [1:0]   cpu_speed_sel,
    input  logic         single_step,
    input  logic         diagnostic_events,
    output logic         event_delivered,
    output logic [7:0]   event_vector,
    output logic [15:0]  dbg_CS,
    output logic [31:0]  dbg_EIP,
    output logic [31:0]  dbg_CS_base,
    output logic         dbg_pe,
    output logic         dbg_vm,
    output logic [31:0]  dbg_x87_state,
    output logic         triple_fault_reset,

    // v16 bus cluster (Z86_L2): memory-domain reset and L2 control, the
    // coherent port for platform masters, L2 counters and the AXI4 master.
    // Without Z86_L2 the inputs are ignored and the outputs are idle.
    input  logic         memory_reset_n,
    input  logic [39:0]  memory_base,
    input  logic         cache_invalidate,
    output logic         cache_ready,
    output logic         memory_idle,
    output logic         coherent_available,
    input  logic         coherent_valid,
    output logic         coherent_ready,
    input  logic         coherent_write,
    input  logic [31:0]  coherent_address,
    input  logic [2:0]   coherent_size,
    input  logic [127:0] coherent_data,
    input  logic [15:0]  coherent_mask,
    output logic         coherent_response_valid,
    output logic [127:0] coherent_response_data,
    output logic [31:0]  l2_hits,
    output logic [31:0]  l2_misses,
    output logic [31:0]  l2_fill_beats,
    output logic [31:0]  l2_read_beats,
    output logic [31:0]  l2_errors,
    output logic [23:0]  bus_debug,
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
    output logic         m_axi_rready,

    // Verification access; the z86_top wrapper ties off fixture inputs.
    input  logic        init_valid,
    input  logic [31:0] init_ip,
    input  logic [31:0] init_gpr[8],
    input  logic [31:0] init_flags,
    input  logic [31:0] init_cr0,
    output logic [31:0] cr0,
    input  logic [15:0] init_seg[6],
    input  logic        predict_enable,
    output logic [31:0] gpr[8],
    output logic [31:0] eflags,
    output logic [15:0] segments[6],
    output logic        halted,
    output logic        faulted,
    output logic [7:0]  fault_vector,
    output logic        retire_valid,
    output logic        retire_valid1,
    output logic        retire_valid2,
    output logic        checkpoint_valid,
    output logic        checkpoint_continue,
    output logic [5:0]  checkpoint_elements,
    output logic [31:0] retire_pc,
    output logic [31:0] retire_next,
    output logic [31:0] retire_pc1,
    output logic [31:0] retire_next1,
    output logic [31:0] retire_pc2,
    output logic [31:0] retire_next2,
    output logic [31:0] prefix_gpr[8],
    output logic [31:0] prefix_flags,
    output logic [31:0] prefix1_gpr[8],
    output logic [31:0] prefix1_flags,
    output logic [31:0] cycles,
    output logic [31:0] retired,
    output logic [31:0] uops_retired,
    output logic [31:0] recoveries,
    output logic [31:0] cache_hits[2],
    output logic [31:0] cache_misses[2],
    output logic [31:0] cache_merges[2],
    output logic [31:0] dcache_writebacks,
    output logic [31:0] dcache_alloc_coalesced,
    output logic [1:0]  cpu_write_valid,
    output logic [31:0] cpu_write_addr[2],
    output logic [31:0] cpu_write_data[2],
    output logic [3:0]  cpu_write_be[2],
    output logic        cpu_write_io,
    output logic        cpu_write_walker,
    output logic        wb_device_write,

    // Completion trace: one event per accepted result/status lane (WB0..2, STA, STD).
    output logic [COMPLETE_LANES-1:0] complete_valid,
    output logic [31:0]               complete_tag[COMPLETE_LANES],
    output logic [31:0]               complete_pc[COMPLETE_LANES],
    output logic [5:0]                complete_kind[COMPLETE_LANES],
    output logic [COMPLETE_LANES-1:0] overlap_load,
    output logic [COMPLETE_LANES-1:0] overlap_divide,

    // Read-only hardware debug inspection port (z86_pc BUFGCE debugger).
    input  logic [4:0]                dbg_sel = 5'd0,
    output logic [31:0]               dbg_data,
    output logic [15:0]               dbg_ms_uip,
    output logic                      dbg_fetch_valid,
    output logic [31:0]               dbg_fetch_pc
);

    // Instruction/data paths, elastic translation, and shared BIU channels.
    icache_fetch_req_t  i_bus_req;
    icache_fetch_resp_t i_bus_resp;
    dcu_req_t           d_bus_req;
    dcu_resp_t          d_bus_resp;
    dcu_sideband_req_t  d_side_req;
    dcu_sideband_resp_t d_side_resp;
    smc_probe_t         smc_probe;
    smc_resp_t          smc_resp;
    // Flat aliases preserved for platform/benchmark observers (perf.sv, bench.sv).
    wire         i_req_valid  = i_bus_req.valid;
    logic        i_req_ready;
    logic        i_resp_ready;
    wire         d_req_valid  = d_bus_req.valid;
    wire         d_req_write  = d_bus_req.write;
    wire         d_req_bypass = d_bus_req.bypass;
    wire         d_req_io     = d_bus_req.io;
    logic        d_req_ready;
    logic        d_resp_ready;
    logic [127:0] d_resp_data_128;
    assign d_bus_resp.data = d_resp_data_128[63:0];
    logic [1:0] bus_req_valid;
    logic [1:0] bus_req_ready;
    logic [1:0] bus_req_write;
    logic [1:0] bus_req_line;
    logic [1:0] bus_req_io;
    logic [1:0] bus_req_bypass;
    logic [1:0] bus_resp_valid;
    logic [31:0] bus_req_addr[2];
    logic [31:0] bus_req_data[2];
    logic [127:0] bus_req_wline[2];
    logic [3:0] bus_req_be[2];
    logic [127:0] bus_resp_data[2];
    logic [3:0] bus_req_id[2], bus_resp_id[2];
    logic [1:0] bus_req_posted;
    logic bus_idle;
    logic event_ack_valid, event_ack_ready, event_ack_response;
    logic [7:0] event_ack_vector;
`ifdef Z86_L2
    localparam bit L2 = 1;
`else
    localparam bit L2 = 0;
`endif
`ifdef Z86_UNCACHED
    localparam bit USE_WIDE_DCU     = 1'b0;
    localparam bit USE_WB_CACHEABLE = 1'b0;
`else
    localparam bit USE_WIDE_DCU     = 1'b1;
    localparam bit USE_WB_CACHEABLE = 1'b1;
`endif
    localparam bit BBL_TRACE_WRITES = 1'b0;
    logic bbl_valid, bbl_ready, bbl_write, bbl_response_valid, bbl_idle, bbl_memory_idle;
    logic [31:0] bbl_address;
    logic [127:0] bbl_data, bbl_response_data;
    logic [4:0] bbl_tag, bbl_response_tag;
    logic [15:0] bbl_mask;
    logic bbl_snoop_valid, bbl_snoop_coherent, ebl_write_snoop_valid, ebl_bq_writes_pending;
    logic [31:0] bbl_snoop_address, ebl_write_snoop_address;
    logic bbl_d_clean_req_valid, bbl_d_clean_req_inv, bbl_d_flush_req;
    logic [31:0] bbl_d_clean_req_addr;
    logic d_clean_req_valid, d_clean_req_inv, d_clean_busy;
    logic [31:0] d_clean_req_addr;
    logic d_flush_req, d_flush_inv, d_dirty_empty;
    logic d_cpu_store_snoop_valid;
    logic [31:0] d_cpu_store_snoop_addr;
    logic i_mem_valid, i_mem_ready, ifu_wait_dcu;
    logic i_snoop_valid, i_snoop_flush, d_snoop_valid;
    logic d_outbound_empty, writes_drained_q;
    logic [3:0] dcu_debug_state;
    logic [4:0] ebl_debug_state;
    logic [8:0] bbl_debug_state;
    logic [31:0] i_snoop_address, d_snoop_address;

    // L1I/L1D coherence: with write-back L1D, L1I snoops CPU stores at Stage 43
    // plus platform coherent/external writes, and IFU code misses clean any
    // matching dirty L1D line before EBL fetches it.
    wire ebl_write_snoop = ebl_write_snoop_valid && l2_cacheable(ebl_write_snoop_address, CACHEABLE_LIMIT);
`ifdef Z86_UNCACHED
    assign i_snoop_flush   = !L2 && snoop_valid && ebl_write_snoop;
    assign i_snoop_valid   = L2 ? bbl_snoop_valid : (snoop_valid || ebl_write_snoop);
    assign i_snoop_address = L2 ? bbl_snoop_address : (snoop_valid ? snoop_addr : ebl_write_snoop_address);
`elsif Z86_IDEAL_DCACHE
    assign i_snoop_flush   = !L2 && snoop_valid && ebl_write_snoop;
    assign i_snoop_valid   = L2 ? bbl_snoop_valid : (snoop_valid || ebl_write_snoop);
    assign i_snoop_address = L2 ? bbl_snoop_address : (snoop_valid ? snoop_addr : ebl_write_snoop_address);
`else
    wire ext_i_snoop = L2 ? (bbl_snoop_valid && bbl_snoop_coherent) : snoop_valid;
    wire [31:0] ext_i_snoop_addr = L2 ? bbl_snoop_address : snoop_addr;
    assign i_snoop_flush   = d_cpu_store_snoop_valid && ext_i_snoop;
    assign i_snoop_valid   = d_cpu_store_snoop_valid || ext_i_snoop;
    assign i_snoop_address = d_cpu_store_snoop_valid ? d_cpu_store_snoop_addr : ext_i_snoop_addr;
`endif
    assign d_snoop_valid   = L2 ? (bbl_snoop_valid && bbl_snoop_coherent) : snoop_valid;
    assign d_snoop_address = L2 ? bbl_snoop_address : snoop_addr;

    assign d_clean_req_valid = (L2 && bbl_d_clean_req_valid) ||
                               (i_mem_valid && l2_cacheable(bus_req_addr[0], CACHEABLE_LIMIT));
    assign d_clean_req_addr  = (L2 && bbl_d_clean_req_valid) ? bbl_d_clean_req_addr : bus_req_addr[0];
    assign d_clean_req_inv   = (L2 && bbl_d_clean_req_valid) ? bbl_d_clean_req_inv  : 1'b0;
    assign ifu_wait_dcu      = i_mem_valid && l2_cacheable(bus_req_addr[0], CACHEABLE_LIMIT) &&
                               ((L2 && bbl_d_clean_req_valid) || d_clean_busy || ebl_bq_writes_pending);
    assign bus_req_valid[0]  = i_mem_valid && !ifu_wait_dcu;
    assign i_mem_ready       = bus_req_ready[0] && !ifu_wait_dcu;
    assign bus_req_wline[0]  = 128'd0;

    logic mob_senior_drained;
    sb_sab_t sb_sab;
    logic dcu_store_valid, d_store_busy, i_snoop_busy, smc_flush_recent;
    logic cpu_cache_maint_valid, cpu_cache_maint_wb, cpu_cache_maint_busy;
    logic bbl_cpu_flush_done;
    logic [27:0] dcu_store_set;
    logic icache_ev_hit, icache_ev_miss;
    logic dcache_ev_hit, dcache_ev_miss, dcache_ev_wb, dcache_ev_coal;
    logic l2_ev_hit, l2_ev_miss;
    logic [31:0] perf_fast_rep_chunks, perf_scalar_rep_elems;

    // Non-pipelined control: CPU WBINVD (wb=1) / INVD (wb=0) hardware cache-maintenance FSM.
    // WBINVD drains dirty L1D -> invalidates L1I/L1D -> flushes/invalidates L2 -> waits for bus idle.
    // INVD waits for L1D/EBL quiet -> invalidates L1I/L1D (no WB) -> invalidates L2 (no WB) -> waits for bus idle.
    typedef enum logic [2:0] {
        CM_IDLE, CM_DRAIN_L1, CM_WAIT_QUIET, CM_INV_L1, CM_FLUSH_L2, CM_WAIT_BUS
    } cpu_cm_state_t;
    cpu_cm_state_t cpu_cm_state_q;
    logic          cpu_cm_wb_q;
    wire cpu_cm_l1_quiet = mob_senior_drained && d_outbound_empty && !ebl_bq_writes_pending && !d_store_busy;
    always_ff @(posedge clk) begin : cpu_cache_maint_fsm
        if (!reset_n) begin
            cpu_cm_state_q <= CM_IDLE;
            cpu_cm_wb_q    <= 1'b0;
        end else begin
            case (cpu_cm_state_q)
                CM_IDLE: begin
                    if (cpu_cache_maint_valid) begin
                        cpu_cm_wb_q    <= cpu_cache_maint_wb;
                        cpu_cm_state_q <= cpu_cache_maint_wb ? CM_DRAIN_L1 : CM_WAIT_QUIET;
                    end
                end
                CM_DRAIN_L1: begin
                    if (cpu_cm_l1_quiet && d_dirty_empty)
                        cpu_cm_state_q <= CM_INV_L1;
                end
                CM_WAIT_QUIET: begin
                    if (cpu_cm_l1_quiet)
                        cpu_cm_state_q <= CM_INV_L1;
                end
                CM_INV_L1: begin
                    cpu_cm_state_q <= L2 ? CM_FLUSH_L2 : CM_WAIT_BUS;
                end
                CM_FLUSH_L2: begin
                    if (bbl_cpu_flush_done)
                        cpu_cm_state_q <= CM_WAIT_BUS;
                end
                CM_WAIT_BUS: begin
                    if (bus_idle && bbl_idle)
                        cpu_cm_state_q <= CM_IDLE;
                end
                default: cpu_cm_state_q <= CM_IDLE;
            endcase
        end
    end
    assign cpu_cache_maint_busy = (cpu_cm_state_q != CM_IDLE);
    wire   cpu_l1_inv_all       = (cpu_cm_state_q == CM_INV_L1);

    // Non-pipelined control: register post-termination dirty-cache sweep trigger
    // so mob_senior_drained never feeds back combinationally into dcu.req_ready.
    logic term_flush_q;
    always_ff @(posedge clk) begin
        if (!reset_n) term_flush_q <= 1'b0;
        else          term_flush_q <= (halted || faulted || triple_fault_reset) && mob_senior_drained;
    end
    wire term_flush_pending = (halted || faulted || triple_fault_reset) && !term_flush_q;
    assign d_flush_inv = (L2 ? bbl_d_flush_req : cache_invalidate) || (cpu_cm_state_q == CM_DRAIN_L1);
    assign d_flush_req = d_flush_inv || term_flush_q;

    assign burstcount = 1;
    assign line_read = 0;
    assign dbg_pe = 0;
    assign dbg_vm = 0;
    assign dbg_x87_state = 0;
    assign dbg_CS = segments[1];

    wire _unused_line_resp = line_resp_valid;
`ifndef SYNTHESIS
    always @(posedge clk)
        if (reset_n) begin
            assert (!line_resp_valid)
            else $fatal(1, "Scalar BIU cannot own line response");
        end
    assert property (@(posedge clk) disable iff (!reset_n) $past(
        reset_n
    ) |-> $stable(
        {device_mmio_enable, device_mmio_base}
    ))
    else $fatal(1, "Change physical address configuration only during reset");
    // PC A20 controllers update during serialized OUT. Allocation has drained
    // older data work; serial retirement redirects IFU and discards prefetched
    // bytes under the old mapping. Arbitrary asynchronous remapping is excluded.
    logic [1:0] io_write_hist_q;
    // Simulation-only history: track two prior cycles of serialized I/O writes for staged A20 checks.
    always_ff @(posedge clk) begin
        if (!reset_n) io_write_hist_q <= 2'b00;
        else          io_write_hist_q <= {io_write_hist_q[0], valid && io && write};
    end
    assert property (@(posedge clk) disable iff (!reset_n) $past(reset_n) |->
        ($stable(a20_enable) || (valid && io && write) || (|io_write_hist_q)))
    else $fatal(1, "A20 changes require reset or a serialized I/O write");
    assert property (@(posedge clk) disable iff (!reset_n) init_valid |-> !$past(reset_n))
    else $fatal(1, "Load fixtures only on the first edge after coordinated reset");
    assert property (
        @(posedge clk) disable iff (!reset_n || init_valid) i_bus_req.valid && !i_req_ready |=> i_bus_req.valid && $stable(
        {i_bus_req.addr, i_bus_req.id, i_bus_req.bypass}
    ));
    assert property (
        @(posedge clk) disable iff (!reset_n || init_valid) d_bus_req.valid && !d_req_ready |=> d_bus_req.valid && $stable(
        {d_bus_req.addr, d_bus_req.id, d_bus_req.data, d_bus_req.be, d_bus_req.write, d_bus_req.bypass, d_bus_req.io, d_bus_req.wide, d_bus_req.alloc}
    ));
`endif

    (* max_fanout = 32 *) logic a20_enable_q = 1'b1;
    (* max_fanout = 32 *) logic single_step_q = 1'b0;
    // Non-pipelined input staging: capture platform A20 and single-step straps on every clock (including during reset).
    always_ff @(posedge clk) begin
        a20_enable_q  <= a20_enable;
        single_step_q <= single_step;
    end

    // cpu_speed_sel and CLOCK_RATE_MHZ are retained for legacy platform interface compatibility.
    // The CPU advances on every clock; v02 implements no speed throttling.
    core #(
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .LOW_1MB_UC_MASK  (LOW_1MB_UC_MASK),
        .WIDE_DCU         (USE_WIDE_DCU),
        .WB_CACHEABLE     (USE_WB_CACHEABLE),
        .CACHEABLE_LIMIT  (CACHEABLE_LIMIT),
        .ROB_TAG_LIMIT    (ROB_TAG_LIMIT),
        .FETCH_EPOCH_LIMIT(FETCH_EPOCH_LIMIT),
        .HAS_I_PREDECODE  (1)
    ) cpu (
        .clk               (clk),
        .reset_n           (reset_n),
        .a20_enable        (a20_enable_q),
        .predict_enable    (predict_enable),
        .single_step       (single_step_q),
        .device_mmio_enable(device_mmio_enable && ENABLE_DEVICE_MMIO),
        .device_mmio_base  (device_mmio_base),
        .device_mmio_mask  (DEVICE_MMIO_MASK),
        .protect_uma       (1'(PROTECT_UMA_ROM)),
        .writes_drained    (writes_drained_q),
        .i_req             (i_bus_req),
        .i_ready           (i_req_ready),
        .i_resp            (i_bus_resp),
        .i_resp_ready      (i_resp_ready),
        .d_req             (d_bus_req),
        .d_ready           (d_req_ready),
        .d_side_req        (d_side_req),
        .d_side_resp       (d_side_resp),
        .d_resp            (d_bus_resp),
        .d_resp_ready      (d_resp_ready),
        .committed_ip      (dbg_EIP),
        .cs_base           (dbg_CS_base),
        .gpr               (gpr),
        .eflags            (eflags),
        .segments          (segments),
        .halted            (halted),
        .faulted           (faulted),
        .fault_vector      (fault_vector),
        .retire_valid      (retire_valid),
        .retire_valid1     (retire_valid1),
        .retire_valid2     (retire_valid2),
        .retire_pc         (retire_pc),
        .retire_next       (retire_next),
        .retire_pc1        (retire_pc1),
        .retire_next1      (retire_next1),
        .retire_pc2        (retire_pc2),
        .retire_next2      (retire_next2),
        .prefix_gpr        (prefix_gpr),
        .prefix_flags      (prefix_flags),
        .prefix1_gpr       (prefix1_gpr),
        .prefix1_flags     (prefix1_flags),
        .cycles            (cycles),
        .retired           (retired),
        .uops_retired      (uops_retired),
        .recoveries        (recoveries),
        .complete_valid    (complete_valid),
        .complete_tag      (complete_tag),
        .complete_pc       (complete_pc),
        .complete_kind     (complete_kind),
        .overlap_load      (overlap_load),
        .overlap_divide    (overlap_divide),
        .init_valid        (init_valid),
        .init_ip           (init_ip),
        .init_gpr          (init_gpr),
        .init_flags        (init_flags),
        .init_cr0          (init_cr0),
        .cr0               (cr0),
        .init_seg          (init_seg),
        .checkpoint_valid,
        .checkpoint_continue,
        .checkpoint_elements,
        .diagnostic_events,
        .intr,
        .nmi,
        .triple_fault_reset,
        .event_delivered,
        .event_vector,
        .event_ack_valid,
        .event_ack_ready,
        .event_ack_response,
        .event_ack_vector,
        .mob_senior_drained,
        .icache_hit_pulse    (icache_ev_hit),
        .icache_miss_pulse   (icache_ev_miss),
        .dcache_hit_pulse    (dcache_ev_hit),
        .dcache_miss_pulse   (dcache_ev_miss),
        .dcache_wb_pulse     (dcache_ev_wb),
        .dcache_coal_pulse   (dcache_ev_coal),
        .l2_hit_pulse        (l2_ev_hit),
        .l2_miss_pulse       (l2_ev_miss),
        .perf_fast_rep_chunks,
        .perf_scalar_rep_elems,
        .smc_enable          (1'b1),
        .smc_probe           (smc_probe),
        .smc_resp            (smc_resp),
        .sb_sab,
        .i_snoop_busy,
        .cache_maint_valid   (cpu_cache_maint_valid),
        .cache_maint_wb      (cpu_cache_maint_wb),
        .cache_maint_busy    (cpu_cache_maint_busy),
        .smc_flush_recent,
        .ferr_n              (),
        .dbg_sel             (dbg_sel),
        .dbg_data            (dbg_data),
        .dbg_ms_uip          (dbg_ms_uip),
        .dbg_fetch_valid     (dbg_fetch_valid),
        .dbg_fetch_pc        (dbg_fetch_pc)
    );

    icache #(
        .SIZE_KIB       (L1I_KIB),
        .CACHEABLE_LIMIT(CACHEABLE_LIMIT)
    ) icache (
        .clk             (clk),
        .reset_n         (reset_n),
        .lookup_valid    (i_bus_req.lookup_valid),
        .lookup_linear   (i_bus_req.lookup_linear),
        .lookup_id       (i_bus_req.lookup_id),
        .req_valid       (i_bus_req.valid),
        .req_ready       (i_req_ready),
        .req_addr        (i_bus_req.addr),
        .req_id          (i_bus_req.id),
        .req_bypass      (i_bus_req.bypass),
        .cr0_cd          (cr0[30]),
        .resp_valid      (i_bus_resp.valid),
        .resp_ready      (i_resp_ready),
        .resp_id         (i_bus_resp.id),
        .resp_data       (i_bus_resp.data),
        .resp_pre        (i_bus_resp.pre),
        .resp_marks      (i_bus_resp.marks),
        .mark_wb         (i_bus_req.mark_wb),
        .invalidate_all  (init_valid || i_snoop_flush || cpu_l1_inv_all),
        .invalidate_valid(i_snoop_valid),
        .invalidate_addr (i_snoop_address),
        .mem_valid       (i_mem_valid),
        .mem_ready       (i_mem_ready),
        .mem_addr        (bus_req_addr[0]),
        .mem_data        (bus_req_data[0]),
        .mem_be          (bus_req_be[0]),
        .mem_write       (bus_req_write[0]),
        .mem_line        (bus_req_line[0]),
        .mem_io          (bus_req_io[0]),
        .mem_bypass      (bus_req_bypass[0]),
        .mem_resp_valid  (bus_resp_valid[0]),
        .mem_resp_data   (bus_resp_data[0]),
        .hits            (cache_hits[0]),
        .misses          (cache_misses[0]),
        .merges          (cache_merges[0]),
        .ev_hit          (icache_ev_hit),
        .ev_miss         (icache_ev_miss),
        .smc_probe_valid (smc_probe.valid),
        .smc_probe_addr  (smc_probe.addr),
        .smc_probe_idx   (smc_probe.idx),
        .smc_probe_macro (smc_probe.macrotag),
        .smc_probe_last  (smc_probe.last),
        .smc_resp_valid  (smc_resp.valid),
        .smc_resp_hit    (smc_resp.hit),
        .smc_resp_idx    (smc_resp.idx),
        .smc_resp_macro  (smc_resp.macrotag),
        .smc_resp_last   (smc_resp.last),
        .snoop_busy      (i_snoop_busy),
        .sb_sab,
        .dcu_store_valid,
        .dcu_store_set,
        .flush_recent    (smc_flush_recent)
    );
    // Non-pipelined reset ownership: preserve L1D valid/dirty arrays across
    // warm CPU resets (INIT# / 8042 pulse) unless cache_invalidate or cold power-on.
    logic ever_released_q = 1'b0;
    always_ff @(posedge clk) begin
        if (cache_invalidate) ever_released_q <= 1'b0;
        else if (reset_n)     ever_released_q <= 1'b1;
    end
    wire dcu_cold_reset_n = L2 ? memory_reset_n :
                            ((ever_released_q && !cache_invalidate) ? 1'b1 : reset_n);
    wire ebl_reset_n      = L2 ? memory_reset_n : reset_n;

    // US5721855 Fig. 1 DCU 148: 8 KiB, 2-way, 32-byte write-back VIPT l1_dcache
    // (or cache_bypass / cache_mock for Z86_UNCACHED / Z86_IDEAL_DCACHE).
`ifdef Z86_IDEAL_DCACHE
    logic unused_d_vipt;
    assign unused_d_vipt = (^d_side_req) ^ d_bus_req.alloc;
    assign d_side_resp = '{
        resp_slot_fast: d_bus_resp.id[19:16],
        resp_slot_rep:  {4{d_bus_resp.id[19:16]}},
        default:        '0
    };
    assign {dcache_ev_hit, dcache_ev_miss, dcache_ev_wb, dcache_ev_coal} = 4'd0;
    cache_mock #(
        .LINE(0),
        .DATA_BYTES(8)
    ) dcu (
        .clk             (clk),
        .reset_n         (reset_n),
        .req_valid       (d_bus_req.valid),
        .req_ready       (d_req_ready),
        .req_addr        (d_bus_req.addr),
        .req_id          (d_bus_req.id),
        .req_wide        (d_bus_req.wide),
        .req_data        (d_bus_req.data),
        .req_be          (d_bus_req.be),
        .req_write       (d_bus_req.write),
        .req_bypass      (d_bus_req.bypass),
        .req_io          (d_bus_req.io),
        .resp_valid      (d_bus_resp.valid),
        .resp_ready      (d_resp_ready),
        .resp_id         (d_bus_resp.id),
        .resp_data       (d_resp_data_128),
        .invalidate_all  (init_valid || cpu_l1_inv_all),
        .invalidate_valid(d_snoop_valid),
        .invalidate_addr (d_snoop_address),
        .mem_valid       (bus_req_valid[1]),
        .mem_ready       (bus_req_ready[1]),
        .mem_addr        (bus_req_addr[1]),
        .mem_data        (bus_req_data[1]),
        .mem_be          (bus_req_be[1]),
        .mem_write       (bus_req_write[1]),
        .mem_line        (bus_req_line[1]),
        .mem_io          (bus_req_io[1]),
        .mem_posted      (bus_req_posted[1]),
        .mem_resp_valid  (bus_resp_valid[1]),
        .mem_resp_data   (bus_resp_data[1]),
        .hits            (cache_hits[1]),
        .misses          (cache_misses[1]),
        .merges          (cache_merges[1])
    );
`elsif Z86_UNCACHED
    logic unused_d_vipt;
    assign unused_d_vipt = (^d_side_req) ^ d_bus_req.wide ^ d_bus_req.alloc ^
                           (^d_bus_req.data[63:32]) ^ (^d_bus_req.be[7:4]);
    assign d_side_resp = '{
        resp_slot_fast: d_bus_resp.id[19:16],
        resp_slot_rep:  {4{d_bus_resp.id[19:16]}},
        default:        '0
    };
    assign {dcache_ev_hit, dcache_ev_miss, dcache_ev_wb, dcache_ev_coal} = 4'd0;
    cache_bypass #(
        .LINE(0)
    ) dcu (
        .clk             (clk),
        .reset_n         (reset_n),
        .req_valid       (d_bus_req.valid),
        .req_ready       (d_req_ready),
        .req_addr        (d_bus_req.addr),
        .req_id          (d_bus_req.id),
        .req_data        (d_bus_req.data[31:0]),
        .req_be          (d_bus_req.be[3:0]),
        .req_write       (d_bus_req.write),
        .req_bypass      (d_bus_req.bypass),
        .req_io          (d_bus_req.io),
        .resp_valid      (d_bus_resp.valid),
        .resp_ready      (d_resp_ready),
        .resp_id         (d_bus_resp.id),
        .resp_data       (d_resp_data_128),
        .invalidate_all  (init_valid || cpu_l1_inv_all),
        .invalidate_valid(d_snoop_valid),
        .invalidate_addr (d_snoop_address),
        .mem_valid       (bus_req_valid[1]),
        .mem_ready       (bus_req_ready[1]),
        .mem_addr        (bus_req_addr[1]),
        .mem_data        (bus_req_data[1]),
        .mem_be          (bus_req_be[1]),
        .mem_write       (bus_req_write[1]),
        .mem_line        (bus_req_line[1]),
        .mem_io          (bus_req_io[1]),
        .mem_posted      (bus_req_posted[1]),
        .mem_resp_valid  (bus_resp_valid[1]),
        .mem_resp_data   (bus_resp_data[1]),
        .hits            (cache_hits[1]),
        .misses          (cache_misses[1]),
        .merges          (cache_merges[1])
    );
`else
    l1_dcache #(
        .L2             (L2),
        .SIZE_KIB       (L1D_KIB),
        .CACHEABLE_LIMIT(CACHEABLE_LIMIT),
        .QUALIFIED_WRITE(1)
    ) dcu (
        .clk                  (clk),
        .reset_n              (dcu_cold_reset_n),
        .cpu_reset_n          (reset_n),
        .req_valid            (d_bus_req.valid),
        .req_ready            (d_req_ready),
        .req_addr             (d_bus_req.addr),
        .req_id               (d_bus_req.id),
        .req_wide             (d_bus_req.wide),
        .req_alloc            (d_bus_req.alloc),
        .req_data             (d_bus_req.data),
        .req_be               (d_bus_req.be),
        .req_write            (d_bus_req.write),
        .req_bypass           (d_bus_req.bypass),
        .req_io               (d_bus_req.io),
        .cr0_cd               (cr0[30]),
        .vipt_probe_valid     (d_side_req.vipt_probe_valid),
        .vipt_probe_set       (d_side_req.vipt_probe_set),
        .vipt_probe_bank      (d_side_req.vipt_probe_bank),
        .req_lb_idx           (d_side_req.req_lb_idx),
        .vipt_wake_hint       (d_side_req.vipt_wake_hint),
        .vipt_wake_addr       (d_side_req.vipt_wake_addr),
        .vipt_wake_id         (d_side_req.vipt_wake_id),
        .st_req_valid         (d_side_req.st_req_valid),
        .st_req_ready         (d_side_resp.st_req_ready),
        .st_req_addr          (d_side_req.st_req_addr),
        .st_req_data          (d_side_req.st_req_data),
        .st_req_be            (d_side_req.st_req_be),
        .st_req_wide          (d_side_req.st_req_wide),
        .st_req_rev_dword     (d_side_req.st_req_rev_dword),
        .d_held_valid         (d_side_req.held_valid),
        .d_held_write         (d_side_req.held_write),
        .d_held_addr          (d_side_req.held_addr),
        .hit_wake_valid       (d_side_resp.hit_wake_valid),
        .hit_wake_vipt        (d_side_resp.hit_wake_vipt),
        .hit_wake_id          (d_side_resp.hit_wake_id),
        .hit_wake_idx         (d_side_resp.hit_wake_idx),
        .vipt_fast_hit_out    (d_side_resp.vipt_fast_hit),
        .vipt_fast_data32_out (d_side_resp.vipt_fast_data32),
        .resp_valid           (d_bus_resp.valid),
        .resp_ready           (d_resp_ready),
        .resp_id              (d_bus_resp.id),
        .resp_data            (d_resp_data_128),
        .resp_slot_fast       (d_side_resp.resp_slot_fast),
        .resp_slot_rep        (d_side_resp.resp_slot_rep),
        .invalidate_all       (init_valid || cpu_l1_inv_all),
        .invalidate_valid     (d_snoop_valid),
        .invalidate_addr      (d_snoop_address),
        .clean_req_valid      (d_clean_req_valid),
        .clean_req_addr       (d_clean_req_addr),
        .clean_req_inv        (d_clean_req_inv),
        .clean_busy           (d_clean_busy),
        .flush_req            (d_flush_req),
        .flush_invalidate     (d_flush_inv),
        .dirty_empty          (d_dirty_empty),
        .cpu_store_snoop_valid(d_cpu_store_snoop_valid),
        .cpu_store_snoop_addr (d_cpu_store_snoop_addr),
        .cpu_write_valid      (cpu_write_valid),
        .cpu_write_addr       (cpu_write_addr),
        .cpu_write_data       (cpu_write_data),
        .cpu_write_be         (cpu_write_be),
        .cpu_write_io         (cpu_write_io),
        .cpu_write_walker     (cpu_write_walker),
        .mem_valid            (bus_req_valid[1]),
        .mem_ready            (bus_req_ready[1]),
        .mem_addr             (bus_req_addr[1]),
        .mem_data             (bus_req_data[1]),
        .mem_wline            (bus_req_wline[1]),
        .mem_be               (bus_req_be[1]),
        .mem_write            (bus_req_write[1]),
        .mem_line             (bus_req_line[1]),
        .mem_io               (bus_req_io[1]),
        .mem_bypass           (bus_req_bypass[1]),
        .mem_posted           (bus_req_posted[1]),
        .mem_resp_valid       (bus_resp_valid[1]),
        .mem_resp_data        (bus_resp_data[1]),
        .hits                 (cache_hits[1]),
        .misses               (cache_misses[1]),
        .merges               (cache_merges[1]),
        .writebacks           (dcache_writebacks),
        .alloc_coalesced      (dcache_alloc_coalesced),
        .ev_hit               (dcache_ev_hit),
        .ev_miss              (dcache_ev_miss),
        .ev_writeback         (dcache_ev_wb),
        .ev_alloc_coalesced   (dcache_ev_coal),
        .outbound_empty       (d_outbound_empty),
        .store_pipe_busy      (d_store_busy),
        .dcu_store_valid      (dcu_store_valid),
        .dcu_store_set        (dcu_store_set),
        .debug_state          (dcu_debug_state),
        .mem_id               (bus_req_id[1]),
        .mem_resp_id          (bus_resp_id[1])
    );
`define Z86_DCU_OUTBOUND
`endif
    ebl #(
        .L2(L2),
        .CACHEABLE_LIMIT(CACHEABLE_LIMIT)
    ) bus (
        .clk              (clk),
        .reset_n          (ebl_reset_n),
        .cpu_reset_n      (reset_n),
        .cache_invalidate (cache_invalidate),
        .req_valid        (bus_req_valid),
        .req_ready        (bus_req_ready),
        .req_addr         (bus_req_addr),
        .req_data         (bus_req_data),
        .req_wline        (bus_req_wline),
        .req_be           (bus_req_be),
        .req_write        (bus_req_write),
        .req_line         (bus_req_line),
        .req_io           (bus_req_io),
        .req_bypass       (bus_req_bypass),
        .req_id           (bus_req_id),
        .req_posted       (bus_req_posted),
        .done_id          (bus_resp_id),
        .ack_valid        (event_ack_valid),
        .ack_ready        (event_ack_ready),
        .ack_response     (event_ack_response),
        .ack_vector       (event_ack_vector),
        .inta,
        .done             (bus_resp_valid),
        .result           (bus_resp_data),
        .addr             (addr),
        .dout             (dout),
        .be               (be),
        .valid            (valid),
        .write            (write),
        .io               (io),
        .wb_device_write  (wb_device_write),
        .ready            (ready),
        .resp_valid       (resp_valid),
        .din              (din),
        .idle             (bus_idle),
        .bbl_valid,
        .bbl_ready,
        .bbl_write,
        .bbl_address,
        .bbl_data,
        .bbl_mask,
        .bbl_tag,
        .bbl_response_valid,
        .bbl_response_data,
        .bbl_response_tag,
        .bbl_idle,
        .bq_writes_pending(ebl_bq_writes_pending),
        .write_snoop_valid(ebl_write_snoop_valid),
        .write_snoop_address(ebl_write_snoop_address),
        .debug_state      (ebl_debug_state)
    );
`ifndef Z86_DCU_OUTBOUND
    // The uncached transport and the mock own one request at a time.
    assign d_outbound_empty        = 1'b1;
    assign d_store_busy            = 1'b0;
    assign dcu_store_valid         = 1'b0;
    assign dcu_store_set           = 28'd0;
    assign dcu_debug_state         = 4'd0;
    assign d_dirty_empty           = 1'b1;
    assign d_clean_busy            = 1'b0;
    assign d_cpu_store_snoop_valid = 1'b0;
    assign d_cpu_store_snoop_addr  = 32'd0;
    assign dcache_writebacks       = 32'd0;
    assign dcache_alloc_coalesced  = 32'd0;
    assign bus_req_id[1]           = 4'd0;
    assign bus_req_wline[1]        = 128'd0;
    assign bus_req_bypass[1]       = d_bus_req.bypass;
`ifdef Z86_IDEAL_DCACHE
    wire mock_wr_go = reset_n && d_bus_req.valid && d_req_ready && d_bus_req.write;
    wire mock_rev_dw = d_bus_req.wide && (d_bus_req.id[31:30] == 2'b01) && d_bus_req.id[20];
    assign cpu_write_valid[0] = mock_wr_go && (mock_rev_dw ? (|d_bus_req.be[7:4]) : (|d_bus_req.be[3:0]));
    assign cpu_write_valid[1] = mock_wr_go && d_bus_req.wide && (mock_rev_dw ? (|d_bus_req.be[3:0]) : (|d_bus_req.be[7:4]));
    assign cpu_write_addr[0]  = d_bus_req.wide ? {d_bus_req.addr[31:3], mock_rev_dw, 2'b00} : {d_bus_req.addr[31:2], 2'b00};
    assign cpu_write_addr[1]  = {d_bus_req.addr[31:3], !mock_rev_dw, 2'b00};
    assign cpu_write_data[0]  = mock_rev_dw ? d_bus_req.data[63:32] : d_bus_req.data[31:0];
    assign cpu_write_data[1]  = mock_rev_dw ? d_bus_req.data[31:0]  : d_bus_req.data[63:32];
    assign cpu_write_be[0]    = mock_rev_dw ? d_bus_req.be[7:4]     : d_bus_req.be[3:0];
    assign cpu_write_be[1]    = mock_rev_dw ? d_bus_req.be[3:0]     : d_bus_req.be[7:4];
    assign cpu_write_io       = d_bus_req.io;
    assign cpu_write_walker   = d_bus_req.id[31];
`else
    assign cpu_write_valid[0]      = reset_n && bus_req_valid[1] && bus_req_ready[1] && bus_req_write[1];
    assign cpu_write_valid[1]      = 1'b0;
    assign cpu_write_addr[0]       = bus_req_addr[1];
    assign cpu_write_addr[1]       = 32'd0;
    assign cpu_write_data[0]       = bus_req_data[1];
    assign cpu_write_data[1]       = 32'd0;
    assign cpu_write_be[0]         = bus_req_be[1];
    assign cpu_write_be[1]         = 4'd0;
    assign cpu_write_io            = bus_req_io[1];
    assign cpu_write_walker        = d_bus_req.id[31];
`endif
`endif
    assign bus_req_id[0] = 4'd0;
`undef Z86_DCU_OUTBOUND
    // Non-pipelined control: register the serialization write drain.
    // Note: cacheable CPU writes stay coherent inside write-back L1D (with
    // immediate Stage-43 L1I snoop and targeted IFU/BBL dirty-line clean), so
    // serializing instructions only wait for outbound UC/WB/EBL/BBL queues.
    always_ff @(posedge clk)
        writes_drained_q <= reset_n && !(d_req_valid && d_req_write) && d_outbound_empty && !d_store_busy &&
            bus_idle && !(|bus_req_valid) && bbl_idle && !i_snoop_busy;
    // US5721855 Fig. 1 BBL 108 and L2 156 in the bus cluster (v16 M1 / v19 M4).
    generate
        if (L2) begin : backside
            bbl #(
                .L2_SIZE_KIB      (L2_SIZE_KIB),
                .CACHEABLE_LIMIT  (CACHEABLE_LIMIT),
                .REPORT_CPU_WRITES(BBL_TRACE_WRITES)
            ) bbl (
                .clk,
                .reset_n          (memory_reset_n),
                .cpu_reset_n      (reset_n),
                .memory_base,
                .cache_invalidate,
                .cache_ready,
                .cpu_valid        (bbl_valid),
                .cpu_ready        (bbl_ready),
                .cpu_write        (bbl_write),
                .cpu_address      (bbl_address),
                .cpu_data         (bbl_data),
                .cpu_mask         (bbl_mask),
                .cpu_tag          (bbl_tag),
                .cpu_response_valid(bbl_response_valid),
                .cpu_response_data(bbl_response_data),
                .cpu_response_tag (bbl_response_tag),
                .cpu_idle         (bbl_idle),
                .d_clean_req_valid(bbl_d_clean_req_valid),
                .d_clean_req_addr (bbl_d_clean_req_addr),
                .d_clean_req_inv  (bbl_d_clean_req_inv),
                .d_clean_busy     (d_clean_busy || ebl_bq_writes_pending),
                .d_flush_req      (bbl_d_flush_req),
                .d_dirty_drained  (d_dirty_empty && d_outbound_empty && !ebl_bq_writes_pending),
                .cpu_flush_req    (cpu_cm_state_q == CM_FLUSH_L2),
                .cpu_flush_no_wb  (!cpu_cm_wb_q),
                .cpu_flush_done   (bbl_cpu_flush_done),
                .cr0_cd           (cr0[30]),
                .coherent_available,
                .coherent_valid,
                .coherent_ready,
                .coherent_write,
                .coherent_address,
                .coherent_size,
                .coherent_data,
                .coherent_mask,
                .coherent_response_valid,
                .coherent_response_data,
                .snoop_valid      (bbl_snoop_valid),
                .snoop_coherent   (bbl_snoop_coherent),
                .snoop_address    (bbl_snoop_address),
                .idle             (bbl_memory_idle),
                .debug_state      (bbl_debug_state),
                .cache_hits       (l2_hits),
                .cache_misses     (l2_misses),
                .cache_fill_beats (l2_fill_beats),
                .ev_l2_hit        (l2_ev_hit),
                .ev_l2_miss       (l2_ev_miss),
                .read_beat_count  (l2_read_beats),
                .response_error_count(l2_errors),
                .m_axi_awid, .m_axi_awaddr, .m_axi_awlen, .m_axi_awsize, .m_axi_awburst,
                .m_axi_awlock, .m_axi_awcache, .m_axi_awprot, .m_axi_awqos, .m_axi_awvalid,
                .m_axi_awready, .m_axi_wdata, .m_axi_wstrb, .m_axi_wlast, .m_axi_wvalid,
                .m_axi_wready, .m_axi_bid, .m_axi_bresp, .m_axi_bvalid, .m_axi_bready,
                .m_axi_arid, .m_axi_araddr, .m_axi_arlen, .m_axi_arsize, .m_axi_arburst,
                .m_axi_arlock, .m_axi_arcache, .m_axi_arprot, .m_axi_arqos, .m_axi_arvalid,
                .m_axi_arready, .m_axi_rid, .m_axi_rdata, .m_axi_rresp, .m_axi_rlast,
                .m_axi_rvalid, .m_axi_rready
            );
            assign memory_idle = !term_flush_pending && mob_senior_drained && bbl_memory_idle && d_dirty_empty && d_outbound_empty && bus_idle;
        end else begin : no_backside
            assign bbl_ready             = 1'b0;
            assign bbl_response_valid    = 1'b0;
            assign bbl_response_data     = 128'd0;
            assign bbl_response_tag      = 5'd0;
            assign bbl_idle              = 1'b1;
            assign bbl_memory_idle       = 1'b1;
            assign bbl_debug_state       = 9'd0;
            assign bbl_snoop_valid       = 1'b0;
            assign bbl_snoop_coherent    = 1'b0;
            assign bbl_snoop_address     = 32'd0;
            assign bbl_d_clean_req_valid = 1'b0;
            assign bbl_d_clean_req_addr  = 32'd0;
            assign bbl_d_clean_req_inv   = 1'b0;
            assign bbl_d_flush_req       = 1'b0;
            assign bbl_cpu_flush_done    = 1'b0;
            assign cache_ready           = 1'b1;
            assign memory_idle           = !term_flush_pending && mob_senior_drained && d_dirty_empty && d_outbound_empty && bus_idle;
            assign coherent_available    = 1'b0;
            assign coherent_ready        = 1'b0;
            assign coherent_response_valid = 1'b0;
            assign coherent_response_data  = 128'd0;
            assign {l2_hits, l2_misses, l2_fill_beats, l2_read_beats, l2_errors} = '0;
            assign {l2_ev_hit, l2_ev_miss} = 2'd0;
            assign {m_axi_awid, m_axi_awaddr, m_axi_awlen, m_axi_awsize, m_axi_awburst,
                    m_axi_awlock, m_axi_awcache, m_axi_awprot, m_axi_awqos, m_axi_awvalid,
                    m_axi_wdata, m_axi_wstrb, m_axi_wlast, m_axi_wvalid, m_axi_bready,
                    m_axi_arid, m_axi_araddr, m_axi_arlen, m_axi_arsize, m_axi_arburst,
                    m_axi_arlock, m_axi_arcache, m_axi_arprot, m_axi_arqos, m_axi_arvalid,
                    m_axi_rready} = '0;
        end
    endgenerate
    // Non-pipelined diagnostic status: register bus/cache/L2 idle and stall flags for platform telemetry.
    always_ff @(posedge clk) begin
        bus_debug <= {
            dcu_debug_state,
            bbl_debug_state,
            ebl_debug_state,
            term_flush_pending,
            mob_senior_drained,
            bbl_memory_idle,
            bus_idle,
            d_outbound_empty,
            d_dirty_empty
        };
    end
endmodule
