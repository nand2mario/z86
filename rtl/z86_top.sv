// Native hardware/platform top-level wrapper around z86 (ties off verification ports).
module z86_top
#(
    parameter PROTECT_UMA_ROM = 0,
    parameter DCACHE_SET_BITS = 7,   // dcache size: 7 = 8KB, 8 = 16KB
    parameter ICACHE_SET_BITS = 7,   // icache size: 7 = 8KB, 8 = 16KB
    parameter ENABLE_X87 = 0,
    parameter ENABLE_DEVICE_MMIO = 0,
    parameter [31:0] DEVICE_MMIO_MASK = 32'hff00_0000,
    parameter [6:0] CLOCK_RATE_MHZ = 7'd85,
    // v16 bus cluster & v23 low-1MB UC map (see z86.sv, doc/specification/interface.md).
    parameter integer L2_SIZE_KIB = z86_pkg::L2_KIB,
    parameter [31:0] CACHEABLE_LIMIT = 32'h0800_0000,
    parameter [15:0] LOW_1MB_UC_MASK = 16'h0c00
)
(
    input             clk,
    input             reset_n,
    input             device_mmio_enable,
    input      [31:0] device_mmio_base,

    // 32-bit bus interface (ready/valid handshake)
    output     [31:2]                                                  addr,        // Physical address [31:2]
    output      [3:0]                                                  be,          // Byte enables
    output      [7:0]                                                  burstcount,  // Burst length in DWORDs
    output             line_read,   // Request is one complete cache   line
    input      [31:0]                                                  din,         // Data input
    input      [127:0]                                                 line_din,    // Complete aligned cache-line response
    output     [31:0]                                                  dout,        // Data output
    output                                                             valid,       // Request valid (held until ready)
    input              ready,       // Handshake: transfer on valid && ready
    output                                                             write,       // 1=write, 0=read (stable while valid)
    output                                                             io,          // I/O vs memory (1=I/O, 0=memory)
    input                                                              resp_valid,  // Read data valid (1-cycle pulse)
    input                                                              line_resp_valid, // line_din valid (1-cycle pulse)

    // Interrupts
    input              intr,        // Maskable interrupt request
    input              nmi,         // Non-maskable       interrupt
    output             inta,        // Interrupt          acknowledge

    // External memory writers can invalidate matching L1 lines.
    input      [31:0] snoop_addr,
    input             snoop_valid,

    input              a20_enable,  // A20 gate input

    // Compatibility input: v02 executes every clock and ignores this selection.
    input       [1:0] cpu_speed_sel,

    // Debug/test control
    input single_step, // Halt after each instruction (for single-step tests)

    output     [15:0] dbg_CS,
    output     [31:0] dbg_EIP,
    output     [31:0] dbg_CS_base,
    output            dbg_pe,
    output            dbg_vm,
    output     [31:0] dbg_x87_state,

    // Read-only hardware debug inspection and retirement tap (z86_pc BUFGCE debugger).
    input logic [4:0] dbg_sel = 5'd0,
    output     [31:0] dbg_data,
    output      [2:0] dbg_retire_valid,
    output     [31:0] dbg_retire_pc0,
    output     [31:0] dbg_retire_pc1,
    output     [31:0] dbg_retire_pc2,
    output            dbg_event_valid,
    output      [7:0] dbg_event_vector,
    output            dbg_halted,
    output            dbg_faulted,
    output     [15:0] dbg_ms_uip,
    output            dbg_fetch_valid,
    output     [31:0] dbg_fetch_pc,

    // A fault while delivering #DF shuts down the 386 and requests reset.
    output reg triple_fault_reset,

    // z86 bus cluster (Z86_L2): memory-domain reset and L2 control, the coherent
    // port for platform masters, L2 counters and the AXI4 master to board memory.
    input             memory_reset_n,
    input      [39:0] memory_base,
    input             cache_invalidate,
    output            cache_ready,
    output            memory_idle,
    output            coherent_available,
    input             coherent_valid,
    output            coherent_ready,
    input             coherent_write,
    input      [31:0] coherent_address,
    input       [2:0] coherent_size,
    input     [127:0] coherent_data,
    input      [15:0] coherent_mask,
    output            coherent_response_valid,
    output    [127:0] coherent_response_data,
    output     [31:0] l2_hits,
    output     [31:0] l2_misses,
    output     [31:0] l2_fill_beats,
    output     [31:0] l2_read_beats,
    output     [31:0] l2_errors,
    output     [23:0] bus_debug,
    output      [0:0] m_axi_awid,
    output     [39:0] m_axi_awaddr,
    output      [7:0] m_axi_awlen,
    output      [2:0] m_axi_awsize,
    output      [1:0] m_axi_awburst,
    output            m_axi_awlock,
    output      [3:0] m_axi_awcache,
    output      [2:0] m_axi_awprot,
    output      [3:0] m_axi_awqos,
    output            m_axi_awvalid,
    input             m_axi_awready,
    output    [127:0] m_axi_wdata,
    output     [15:0] m_axi_wstrb,
    output            m_axi_wlast,
    output            m_axi_wvalid,
    input             m_axi_wready,
    input       [0:0] m_axi_bid,
    input       [1:0] m_axi_bresp,
    input             m_axi_bvalid,
    output            m_axi_bready,
    output      [0:0] m_axi_arid,
    output     [39:0] m_axi_araddr,
    output      [7:0] m_axi_arlen,
    output      [2:0] m_axi_arsize,
    output      [1:0] m_axi_arburst,
    output            m_axi_arlock,
    output      [3:0] m_axi_arcache,
    output      [2:0] m_axi_arprot,
    output      [3:0] m_axi_arqos,
    output            m_axi_arvalid,
    input             m_axi_arready,
    input       [0:0] m_axi_rid,
    input     [127:0] m_axi_rdata,
    input       [1:0] m_axi_rresp,
    input             m_axi_rlast,
    input             m_axi_rvalid,
    output            m_axi_rready
);
    wire [31:0] zero_gpr [8] = '{default:32'b0};
    wire [15:0] zero_seg [6] = '{default:16'b0};
    wire        cpu_event_delivered;
    wire  [7:0] cpu_event_vector;
    wire  [7:0] cpu_fault_vector;
    assign dbg_event_valid  = cpu_event_delivered || dbg_faulted;
    assign dbg_event_vector = cpu_event_delivered ? cpu_event_vector : cpu_fault_vector;
    (* max_fanout = 24 *) logic a20_enable_q = 1'b1;

    // Non-pipelined input staging: register top-level A20 gate input (serialized OUT allows 1-clock staging).
    always_ff @(posedge clk) begin
        a20_enable_q <= a20_enable;
    end

`ifdef Z86_SIM_ARCH_LOAD
    // Simulation-only architectural load, non-pipelined control for
    // z86_pc portable snapshots: the platform simulator writes real-mode
    // state through z86's verification init port while the CPU is held in
    // reset; z86 applies it on the first clock with reset_n high, as the
    // corpus harness does. Hardware builds tie the port off.
    // The task only counts requests and the clock only counts applications,
    // so the load stays valid through the first edge with reset_n high.
    int unsigned sim_init_requests = 0, sim_init_applied = 0;
    wire         sim_init_valid = sim_init_requests != sim_init_applied;
    logic [31:0] sim_init_ip = 0, sim_init_flags = 0, sim_init_cr0 = 32'h60000010;
    logic [31:0] sim_init_gpr [8] = '{default:32'b0};
    logic [15:0] sim_init_seg [6] = '{default:16'b0};
    export "DPI-C" task z86_sim_arch_load;
    task z86_sim_arch_load(input int unsigned ip, flags, cr0,
                           input int unsigned eax, ecx, edx, ebx, esp, ebp, esi, edi,
                           input int unsigned es, cs, ss, ds, fs, gs);
        sim_init_ip = ip;
        sim_init_flags = flags;
        sim_init_cr0 = cr0;
        sim_init_gpr = '{eax, ecx, edx, ebx, esp, ebp, esi, edi};
        sim_init_seg = '{16'(es), 16'(cs), 16'(ss), 16'(ds), 16'(fs), 16'(gs)};
        sim_init_requests++;
    endtask
    // Reset release: the load has been applied.
    always @(posedge clk) if (reset_n) sim_init_applied <= sim_init_requests;
`endif

    z86 #(
        .PROTECT_UMA_ROM(PROTECT_UMA_ROM),
        .DCACHE_SET_BITS(DCACHE_SET_BITS),
        .ICACHE_SET_BITS(ICACHE_SET_BITS),
        .ENABLE_X87(ENABLE_X87),
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .DEVICE_MMIO_MASK(DEVICE_MMIO_MASK),
        .LOW_1MB_UC_MASK(LOW_1MB_UC_MASK),
        .CLOCK_RATE_MHZ(CLOCK_RATE_MHZ),
        .L2_SIZE_KIB(L2_SIZE_KIB),
        .CACHEABLE_LIMIT(CACHEABLE_LIMIT)
    ) cpu (
        .clk(clk),
        .reset_n(reset_n),
        .device_mmio_enable(device_mmio_enable),
        .device_mmio_base(device_mmio_base),
        .addr(addr),
        .be(be),
        .burstcount(burstcount),
        .line_read(line_read),
        .din(din),
        .line_din(line_din),
        .dout(dout),
        .valid(valid),
        .ready(ready),
        .write(write),
        .io(io),
        .resp_valid(resp_valid),
        .line_resp_valid(line_resp_valid),
        .intr(intr),
        .nmi(nmi),
        .inta(inta),
        .snoop_addr(snoop_addr),
        .snoop_valid(snoop_valid),
        .a20_enable(a20_enable_q),
        .cpu_speed_sel(cpu_speed_sel),
        .single_step(single_step),
        .dbg_CS(dbg_CS),
        .dbg_EIP(dbg_EIP),
        .dbg_CS_base(dbg_CS_base),
        .dbg_pe(dbg_pe),
        .dbg_vm(dbg_vm),
        .dbg_x87_state(dbg_x87_state),
        .triple_fault_reset(triple_fault_reset),
        .memory_reset_n, .memory_base, .cache_invalidate, .cache_ready, .memory_idle,
        .coherent_available, .coherent_valid, .coherent_ready, .coherent_write,
        .coherent_address, .coherent_size, .coherent_data, .coherent_mask,
        .coherent_response_valid, .coherent_response_data,
        .l2_hits, .l2_misses, .l2_fill_beats, .l2_read_beats, .l2_errors, .bus_debug,
        .m_axi_awid, .m_axi_awaddr, .m_axi_awlen, .m_axi_awsize, .m_axi_awburst,
        .m_axi_awlock, .m_axi_awcache, .m_axi_awprot, .m_axi_awqos, .m_axi_awvalid,
        .m_axi_awready, .m_axi_wdata, .m_axi_wstrb, .m_axi_wlast, .m_axi_wvalid,
        .m_axi_wready, .m_axi_bid, .m_axi_bresp, .m_axi_bvalid, .m_axi_bready,
        .m_axi_arid, .m_axi_araddr, .m_axi_arlen, .m_axi_arsize, .m_axi_arburst,
        .m_axi_arlock, .m_axi_arcache, .m_axi_arprot, .m_axi_arqos, .m_axi_arvalid,
        .m_axi_arready, .m_axi_rid, .m_axi_rdata, .m_axi_rresp, .m_axi_rlast,
        .m_axi_rvalid, .m_axi_rready,
`ifdef Z86_SIM_ARCH_LOAD
        .init_valid(sim_init_valid),
        .init_ip(sim_init_ip),
        .init_gpr(sim_init_gpr),
        .init_flags(sim_init_flags),
        .init_cr0(sim_init_cr0),
        .init_seg(sim_init_seg),
`else
        .init_valid(1'b0),
        .init_ip(32'b0),
        .init_gpr(zero_gpr),
        .init_flags(32'b0),
        .init_cr0(32'h60000010),
        .init_seg(zero_seg),
`endif
        .diagnostic_events(1'b0), .event_delivered(cpu_event_delivered), .event_vector(cpu_event_vector),
        .checkpoint_valid(), .checkpoint_continue(), .checkpoint_elements(),
        .cr0(),
        .predict_enable(1'b1),
        .complete_valid(),
        .complete_tag(),
        .complete_pc(),
        .complete_kind(),
        .overlap_load(),
        .overlap_divide(),
        .gpr(),
        .eflags(),
        .segments(),
        .halted(dbg_halted),
        .faulted(dbg_faulted),
        .fault_vector(cpu_fault_vector),
        .retire_valid(dbg_retire_valid[0]),
        .retire_valid1(dbg_retire_valid[1]),
        .retire_valid2(dbg_retire_valid[2]),
        .retire_pc(dbg_retire_pc0),
        .retire_next(),
        .retire_pc1(dbg_retire_pc1),
        .retire_next1(),
        .retire_pc2(dbg_retire_pc2),
        .retire_next2(),
        .prefix_gpr(),
        .prefix_flags(),
        .prefix1_gpr(),
        .prefix1_flags(),
        .cycles(),
        .retired(),
        .uops_retired(),
        .recoveries(),
        .cache_hits(),
        .cache_misses(),
        .cache_merges(),
        .dcache_writebacks(),
        .dcache_alloc_coalesced(),
        .cpu_write_valid(),
        .cpu_write_addr(),
        .cpu_write_data(),
        .cpu_write_be(),
        .cpu_write_io(),
        .cpu_write_walker(),
        .wb_device_write(),
        .dbg_sel(dbg_sel),
        .dbg_data(dbg_data),
        .dbg_ms_uip(dbg_ms_uip),
        .dbg_fetch_valid(dbg_fetch_valid),
        .dbg_fetch_pc(dbg_fetch_pc)
    );
endmodule
