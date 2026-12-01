// MOB single-port DTLB/PMH translation and 2-page split controller (Stage 41/42).
// Instantiated twice in mob.sv: Port 0 (load / address check) and Port 1 (STA).
// Owns split-page step state, latched 1-cycle PMH #PF / speculative-replay
// responses, and physical MMIO/PCD/low-1MB-UC/UMA attribute classification.
module mob_xlate_port
    import z86_pkg::*;
#(
    parameter bit          ENABLE_DEVICE_MMIO = 1'b0,
    parameter logic [15:0] LOW_1MB_UC_MASK    = 16'h0c00,
    parameter bit          IS_STA_PORT        = 1'b0
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        init_valid,
    input  logic        rat_clear,
    input  logic        dtlb_maint_valid,
    input  logic        protect_uma,
    input  logic        device_mmio_enable,
    input  logic [31:0] device_mmio_base,
    input  logic [31:0] device_mmio_mask,

    // Port execution payload & consumption
    input  logic        execute_valid,
    input  logic        execute_valid_raw,
    input  logic        exec_fault,
    input  logic        exec_fault_raw,
    input  logic        canceled,
    input  logic        needs_translation,
    input  logic        older_cache_maint,
    input  logic        consume,
    input  uop_tag_t    req_tag,
    input  logic [31:0] req_address,
    input  logic [28:0] req_next_qword,
    input  logic        req_device,
    input  logic        req_user_mode,
    input  logic [3:0]  req_extent,
    input  logic        req_is_write,
    input  logic        req_is_dirty,
    input  logic        check_mmio_disallow,
    input  logic        nonspec,

    // DTLB interface
    output logic        dtlb_req_valid,
    output logic [31:0] dtlb_req_linear,
    input  logic        dtlb_resp_hit,
    input  logic        dtlb_resp_miss,
    input  logic        dtlb_resp_fault,
    input  logic [31:0] dtlb_resp_paddr,
    input  logic [15:0] dtlb_resp_pf_error,
    input  logic        dtlb_resp_pcd,

    // PMH interface
    output logic        pmh_req_valid,
    output logic [31:0] pmh_req_linear,
    output logic        pmh_req_write,
    output logic        pmh_req_dirty,
    output logic        pmh_req_user,
    output logic        pmh_req_nonspec,
    output logic        pmh_req_abort,
    input  logic        pmh_resp_valid,
    input  logic        pmh_resp_fault,
    input  logic [15:0] pmh_resp_pf_error,
    input  logic        pmh_spec_defer,

    // Resolved translation outputs
    output logic        ready,
    output logic        ready_raw,
    output logic        has_pf,
    output logic        has_replay,
    output logic        attr_bad,
    output logic [15:0] pf_err,
    output logic [31:0] pf_cr2,
    output logic [31:0] resolved_addr,
    output logic [28:0] resolved_next_qword,
    output logic        resolved_dev
);
    function automatic logic is_low_1mb_uc(input logic [31:0] phys);
        return (phys[31:20] == 12'd0) && LOW_1MB_UC_MASK[phys[19:16]];
    endfunction

    logic        xlate_active, crosses_page, on_page1;
    logic        pf_latched, pf_now, replay_latched, replay_now;
    logic        step_advance, xlate_done;
    logic [31:0] cur_phys;
    logic        cur_mmio, cur_dev, cur_uma;

    logic        page1_step_q, dev0_q, mmio0_q, uma0_q, latched_pf_q, latched_replay_q;
    uop_tag_t    step_tag_q, latched_pf_tag_q, latched_replay_tag_q;
    logic [31:0] phys0_q, page1_linear_q, latched_pf_cr2_q;
    logic [15:0] latched_pf_err_q;

    // 41: drive read-only `dtlb_req_valid` purely from `needs_translation` so DTLB LUTRAM
    // tag/perm lookup evaluates in parallel with `execute_valid_raw` and `older_cache_maint`;
    // `xlate_active && !pf_latched && !replay_latched` qualifies all Stage-41/42 consumers.
    always_comb begin : xlate_req_setup
        xlate_active   = reset_n && !init_valid && execute_valid_raw &&
            !exec_fault_raw && !canceled && needs_translation && !older_cache_maint;
        crosses_page   = (req_address[11:3] == 9'h1ff) &&
            (({1'b0, req_address[2:0]} + req_extent) > 4'd8);
        on_page1       = page1_step_q;
        dtlb_req_linear = page1_step_q ? page1_linear_q : req_address;
        pf_latched     = latched_pf_q && (latched_pf_tag_q == req_tag);
        replay_latched = latched_replay_q && (latched_replay_tag_q == req_tag);
        dtlb_req_valid = reset_n && !init_valid && needs_translation;
    end

    // 41/42: evaluate DTLB/PMH responses, physical MMIO/UMA attribute checks, and PMH miss requests.
    always_comb begin : xlate_resp_eval
        pf_now       = xlate_active && !pf_latched && !replay_latched &&
            (dtlb_resp_fault || (pmh_resp_valid && pmh_resp_fault));
        has_pf       = xlate_active && (pf_latched || pf_now);
        replay_now   = xlate_active && !pf_latched && !pf_now && !replay_latched &&
            dtlb_resp_miss && !nonspec && pmh_spec_defer;
        has_replay   = xlate_active && (replay_latched || replay_now);
        pf_err       = pf_latched ? latched_pf_err_q :
            (dtlb_resp_fault ? dtlb_resp_pf_error : pmh_resp_pf_error);
        pf_cr2       = pf_latched ? latched_pf_cr2_q : dtlb_req_linear;
        step_advance = xlate_active && !pf_latched && !replay_latched && dtlb_resp_hit &&
            !on_page1 && crosses_page;
        xlate_done   = xlate_active && !pf_latched && !replay_latched && dtlb_resp_hit &&
            (on_page1 || !crosses_page);
        ready_raw    = (!needs_translation || exec_fault_raw || canceled) ?
            1'b1 : (xlate_done || has_pf || has_replay);
        ready        = exec_fault ? 1'b1 : ready_raw;

        cur_phys = dtlb_resp_paddr;
        cur_mmio = (ENABLE_DEVICE_MMIO && cur_phys[31:17] == 15'h5) ||
            (ENABLE_DEVICE_MMIO && device_mmio_enable &&
             ((cur_phys & device_mmio_mask) == (device_mmio_base & device_mmio_mask)));
        cur_dev  = cur_mmio || dtlb_resp_pcd || is_low_1mb_uc(cur_phys);
        cur_uma  = (cur_phys[31:18] == 14'h0003);

        // Low 12 page-offset bits are translation-invariant; pass `req_address[11:0]` directly
        // so `store_queue`'s 64-bit byte rotators never depend on DTLB/on_page1 muxes.
        resolved_addr = {
            needs_translation ? (on_page1 ? phys0_q[31:12] : cur_phys[31:12]) : req_address[31:12],
            req_address[11:0]
        };
        resolved_next_qword = (needs_translation && !canceled) ?
            (on_page1 ? cur_phys[31:3] : {cur_phys[31:12], req_address[11:3] + 9'd1}) :
            req_next_qword;
        resolved_dev = needs_translation ?
            (on_page1 ? dev0_q : cur_dev) :
            (req_device || is_low_1mb_uc(req_address));

        if (IS_STA_PORT) begin
            attr_bad = xlate_done && on_page1 &&
                ((dev0_q != cur_dev) || (protect_uma && (uma0_q != cur_uma)));
        end else begin
            attr_bad = xlate_done && (
                (on_page1 && ((dev0_q != cur_dev) || (protect_uma && (uma0_q != cur_uma)))) ||
                (check_mmio_disallow && (on_page1 ? mmio0_q : cur_mmio)));
        end

        pmh_req_valid   = !rat_clear && execute_valid && !exec_fault && xlate_active && !pf_latched && !replay_latched && dtlb_resp_miss &&
            !(pmh_resp_valid && pmh_resp_fault);
        pmh_req_linear  = dtlb_req_linear;
        pmh_req_write   = IS_STA_PORT ? 1'b1 : req_is_write;
        pmh_req_dirty   = IS_STA_PORT ? 1'b1 : req_is_dirty;
        pmh_req_user    = req_user_mode;
        pmh_req_nonspec = nonspec;
        pmh_req_abort   = !xlate_active || !execute_valid || exec_fault || rat_clear || init_valid;
    end

    // 41/42: latch first-page translation across 2-page splits and retain 1-cycle PMH #PF/replay responses.
    always_ff @(posedge clk) begin : xlate_split_state
        if (!reset_n || init_valid || rat_clear || dtlb_maint_valid) begin
            page1_step_q     <= 1'b0;
            step_tag_q       <= '0;
            phys0_q          <= 32'd0;
            page1_linear_q   <= 32'd0;
            dev0_q           <= 1'b0;
            mmio0_q          <= 1'b0;
            uma0_q           <= 1'b0;
            latched_pf_q     <= 1'b0;
            latched_pf_tag_q <= '0;
            latched_pf_err_q <= 16'd0;
            latched_pf_cr2_q <= 32'd0;
            latched_replay_q     <= 1'b0;
            latched_replay_tag_q <= '0;
        end else begin
`ifndef SYNTHESIS
            if (page1_step_q && xlate_active)
                assert (step_tag_q == req_tag)
                    else $fatal(1, "MOB page1_step_q survived tag change");
`endif
            if (consume || !xlate_active) begin
                page1_step_q     <= 1'b0;
                latched_pf_q     <= 1'b0;
                latched_replay_q <= 1'b0;
            end else begin
                if (step_advance) begin
                    page1_step_q   <= 1'b1;
                    step_tag_q     <= req_tag;
                    phys0_q        <= cur_phys;
                    page1_linear_q <= {req_address[31:12] + 20'd1, 12'd0};
                    dev0_q         <= cur_dev;
                    mmio0_q        <= cur_mmio;
                    uma0_q         <= cur_uma;
                end
                if (pf_now) begin
                    latched_pf_q     <= 1'b1;
                    latched_pf_tag_q <= req_tag;
                    latched_pf_err_q <= pf_err;
                    latched_pf_cr2_q <= dtlb_req_linear;
                end
                if (replay_now) begin
                    latched_replay_q     <= 1'b1;
                    latched_replay_tag_q <= req_tag;
                end
            end
        end
    end
endmodule
