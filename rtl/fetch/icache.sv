// VIPT boundary: C7 §7.3.1/Fig. 7.6, US5721855 Fig. 5.
// Stage 11 indexes with untranslated page-offset bits. Stage 12 commits
// that lookup with its physical address; hit data is available in stage 13.
// The storage is the v16 L1 instruction cache (l1_icache.sv); Z86_UNCACHED
// selects the uncached transport instead, and the ideal-hit CPI experiment
// (Z86_IDEAL_DCACHE) the behavioral mock.
module icache
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter int          SIZE_KIB        = L1I_KIB,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000
) (
    input  logic         clk,
    input  logic         reset_n,

    input  logic         lookup_valid,  // Pulse: array read, no miss ownership yet.
    input  logic [31:0]  lookup_linear,
    input  logic [31:0]  lookup_id,
    input  logic         req_valid,     // Stage-12 commit; hold until req_ready.
    output logic         req_ready,
    input  logic [31:0]  req_addr,      // Physical address of that same lookup.
    input  logic [31:0]  req_id,
    input  logic         req_bypass,
    input  logic         cr0_cd,
    output logic         resp_valid,
    input  logic         resp_ready,
    output logic [31:0]  resp_id,
    output logic [127:0] resp_data,
    output ild_byte_pre_t [15:0] resp_pre,
    output icache_mark_line_t    resp_marks,
    input  icache_mark_wb_t      mark_wb,

    input  logic         invalidate_all,
    input  logic         invalidate_valid,
    input  logic [31:0]  invalidate_addr,
    output logic         mem_valid,
    input  logic         mem_ready,
    output logic [31:0]  mem_addr,
    output logic [31:0]  mem_data,
    output logic [3:0]   mem_be,
    output logic         mem_write,
    output logic         mem_line,
    output logic         mem_io,
    output logic         mem_bypass,
    input  logic         mem_resp_valid,
    input  logic [127:0] mem_resp_data,
    output logic [31:0]  hits,
    output logic [31:0]  misses,
    output logic [31:0]  merges,
    output logic         ev_hit,
    output logic         ev_miss,
    // Self-modifying-code snoop (US5721855 Fig. 4 snoop 455 / US5434987).
    input  logic                  smc_probe_valid = 1'b0,
    input  logic [31:0]           smc_probe_addr  = 32'd0,
    input  logic [$clog2(NST)-1:0] smc_probe_idx  = '0,
    input  uop_tag_t              smc_probe_macro = '0,
    input  logic                  smc_probe_last  = 1'b0,
    output logic                  smc_resp_valid,
    output logic                  smc_resp_hit,
    output logic [$clog2(NST)-1:0] smc_resp_idx,
    output uop_tag_t              smc_resp_macro,
    output logic                  smc_resp_last,
    output logic                  snoop_busy,
    input  sb_sab_t               sb_sab          = '0,
    input  logic                  dcu_store_valid = 1'b0,
    input  logic [27:0]           dcu_store_set   = 28'd0,
    input  logic                  flush_recent = 1'b0
);
    logic lookup_pending_q;
    logic [31:0] lookup_id_q;
    logic [11:4] lookup_index_q;
    logic [7:0]  recent_valid_q;
    logic [31:4] recent_line_q [8];
    logic [2:0]  recent_ptr_q;
    logic        smc_s2_valid_q, smc_s2_recent_hit_q, smc_s2_last_q;
    logic [31:4] smc_s2_line_q;
    logic [$clog2(NST)-1:0] smc_s2_idx_q;
    uop_tag_t    smc_s2_macro_q;
    logic        smc_l1_hit, smc_t1_recent_hit, smc_t2_recent_hit;
    logic        storage_req_ready;
    sb_sab_t      sb_sab_bypass_q;
    logic         dcu_store_valid_bypass_q;
    logic [27:0]  dcu_store_set_bypass_q;
    wire          sab_conflict_bypass = req_valid && (sb_sab_match(sb_sab_bypass_q, req_addr[31:4]) ||
        (dcu_store_valid_bypass_q && (dcu_store_set_bypass_q == req_addr[31:4])));

    // Stages 11/12/SMC: match probed physical lines against recently fetched
    // physical lines (covering uncached fetches and lines still in ISB/IFBR/ID).
    always_comb begin : smc_recent_match
        smc_t1_recent_hit = req_valid && (req_addr[31:4] == smc_probe_addr[31:4]);
        smc_t2_recent_hit = req_valid && (req_addr[31:4] == smc_s2_line_q);
        for (int k = 0; k < 8; k++) begin
            if (recent_valid_q[k] && recent_line_q[k] == smc_probe_addr[31:4])
                smc_t1_recent_hit = 1'b1;
            if (recent_valid_q[k] && recent_line_q[k] == smc_s2_line_q)
                smc_t2_recent_hit = 1'b1;
        end
    end

    // Stages 11/12 + SMC probe pipeline: track stage-11 lookup invariants,
    // recently fetched physical lines, and the 2-stage SMC response to MOB.
    // Never drop in-flight SMC probes on invalidate_all (i_snoop_flush).
    always_ff @(posedge clk) begin : icache_ctrl_and_smc
        if (!reset_n) begin
            lookup_pending_q         <= 1'b0;
            recent_valid_q           <= 8'd0;
            recent_ptr_q             <= 3'd0;
            sb_sab_bypass_q          <= '0;
            dcu_store_valid_bypass_q <= 1'b0;
            dcu_store_set_bypass_q   <= 28'd0;
            smc_s2_valid_q           <= 1'b0;
            smc_s2_recent_hit_q      <= 1'b0;
            smc_s2_last_q            <= 1'b0;
            smc_s2_line_q            <= '0;
            smc_s2_idx_q             <= '0;
            smc_s2_macro_q           <= '0;
            smc_resp_valid           <= 1'b0;
            smc_resp_hit             <= 1'b0;
            smc_resp_idx             <= '0;
            smc_resp_macro           <= '0;
            smc_resp_last            <= 1'b0;
        end else begin
            if (invalidate_all) begin
                recent_valid_q <= 8'd0;
                recent_ptr_q   <= 3'd0;
                if (!req_valid) lookup_pending_q <= 1'b0;
            end else begin
                if (req_valid && req_ready) begin
                    logic recent_exists;
                    recent_exists = 1'b0;
                    for (int k = 0; k < 8; k++)
                        if (recent_valid_q[k] && recent_line_q[k] == req_addr[31:4])
                            recent_exists = 1'b1;
                    lookup_pending_q <= 1'b0;
                    if (!recent_exists) begin
                        recent_valid_q[recent_ptr_q] <= 1'b1;
                        recent_line_q[recent_ptr_q]  <= req_addr[31:4];
                        recent_ptr_q                 <= recent_ptr_q + 3'd1;
                    end
                end
                if (flush_recent) begin
                    recent_valid_q <= 8'd0;
                    recent_ptr_q   <= 3'd0;
                end
                if (lookup_valid) begin
                    lookup_pending_q <= 1'b1;
                    lookup_id_q      <= lookup_id;
                    lookup_index_q   <= lookup_linear[11:4];
                end
            end
            sb_sab_bypass_q          <= sb_sab;
            dcu_store_valid_bypass_q <= dcu_store_valid;
            dcu_store_set_bypass_q   <= dcu_store_set;
            smc_s2_valid_q           <= smc_probe_valid;
            smc_s2_recent_hit_q      <= smc_probe_valid && (smc_t1_recent_hit || invalidate_all);
            smc_s2_last_q            <= smc_probe_last;
            smc_s2_line_q            <= smc_probe_addr[31:4];
            smc_s2_idx_q             <= smc_probe_idx;
            smc_s2_macro_q           <= smc_probe_macro;
            smc_resp_valid           <= smc_s2_valid_q;
            smc_resp_hit             <= smc_s2_valid_q && (smc_s2_recent_hit_q || smc_t2_recent_hit || smc_l1_hit || invalidate_all);
            smc_resp_idx             <= smc_s2_idx_q;
            smc_resp_macro           <= smc_s2_macro_q;
            smc_resp_last            <= smc_s2_last_q;
            if (req_valid && !invalidate_all) begin
                assert (lookup_pending_q && req_id == lookup_id_q && req_addr[11:4] == lookup_index_q)
                else $fatal(1, "I-cache commit does not match stage-11 lookup");
            end
            assert (!(lookup_valid && req_valid && !req_ready))
            else $fatal(1, "I-cache lookup overwrote a stalled stage-12 commit");
        end
    end
`ifdef Z86_IDEAL_DCACHE
    assign smc_l1_hit = 1'b0;
    assign snoop_busy = invalidate_valid;
    assign req_ready  = storage_req_ready && !sab_conflict_bypass;
    cache_mock #(.LINE(1), .HIT_DELAY(0), .VIPT(1)) storage (
        .lookup_valid,
        .lookup_linear,
`elsif Z86_UNCACHED
    assign smc_l1_hit = 1'b0;
    assign snoop_busy = invalidate_valid;
    assign req_ready  = storage_req_ready && !sab_conflict_bypass;
    cache_bypass #(.LINE(1)) storage (
`else
    assign req_ready = storage_req_ready;
    l1_icache #(.SIZE_KIB(SIZE_KIB), .CACHEABLE_LIMIT(CACHEABLE_LIMIT)) storage (
        .lookup_valid,
        .lookup_linear,
        .smc_probe_valid,
        .smc_probe_addr,
        .smc_l1_hit,
        .snoop_busy,
        .sb_sab,
        .dcu_store_valid,
        .dcu_store_set,
`define Z86_L1_ICACHE
`endif
        .clk,
        .reset_n,
`ifdef Z86_L1_ICACHE
        .req_valid,
`else
        .req_valid(req_valid && !sab_conflict_bypass),
`endif
        .req_ready(storage_req_ready),
        .req_addr,
        .req_id,
`ifdef Z86_L1_ICACHE
        .req_bypass,
        .cr0_cd,
`else
        .req_write(1'b0),
        .req_bypass(req_bypass),
        .req_io(1'b0),
        .req_data(32'd0),
        .req_be(4'hf),
`endif
        .resp_valid,
        .resp_ready,
        .resp_id,
        .resp_data,
`ifdef Z86_L1_ICACHE
        .resp_pre,
        .resp_marks,
        .mark_wb,
`endif
        .invalidate_all,
        .invalidate_valid,
        .invalidate_addr,
        .mem_valid,
        .mem_ready,
        .mem_addr,
        .mem_data,
        .mem_be,
        .mem_write,
        .mem_line,
        .mem_io,
`ifdef Z86_L1_ICACHE
        .mem_bypass,
`else
        .mem_posted(1'b0),                  // the I-cache never writes
`endif
        .mem_resp_valid,
        .mem_resp_data,
        .hits,
        .misses,
        .merges
`ifdef Z86_L1_ICACHE
        , .ev_hit
        , .ev_miss
`endif
    );
`ifndef Z86_L1_ICACHE
    logic unused_cr0_cd;
    assign unused_cr0_cd = cr0_cd;
    assign mem_bypass = req_bypass;
    assign resp_pre   = ild_predecode_line(resp_data);
    assign resp_marks = '0;
    assign ev_hit     = 1'b0;
    assign ev_miss    = 1'b0;
`endif
`undef Z86_L1_ICACHE
endmodule
