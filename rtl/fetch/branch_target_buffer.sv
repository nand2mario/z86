// Branch target buffer: US5721855 Fig. 1 BTB 124, organised as Fig. 6.
// BTB cache 610 (with its pattern tables, comparators, prediction control and
// target/return muxes) predicts from the stage-12 fetch-block address and
// returns its result at stage 13 (C7 §§7.3.1–7.3.2). The branch IP table
// 630 holds each in-flight branch's NLIP and RSB pointer from allocation to
// resolution, which supplies the BTB write control 622 when the JEU trains it
// (US5574871 Figs. 5, 11).
// z86 deviations: the return register/mux (642/646) reads BAC's return stack
// (rsb_valid/rsb_tos) instead of a BTB-local register, because BAC owns the
// RSB per Figs. 11a–11b. BIT dispatch reads serve the integer port at
// stage 32 rather than a separate BTB write pipeline.
//
// Signal map: BTB cache 610 → cache (btb_cache); BIT 630 → branch_ip_table;
// "Prediction Info to IFU" → lookup_result; "Branch Info" → predictor_*;
// "NLIP" → dispatch_nlip.
module branch_target_buffer
    import z86_pkg::*;
#(
    parameter int LANES     = RENAME_LANES,
    parameter int SET_BITS  = BTB_SET_BITS,
    parameter bit SYNC_READ = 1,
    parameter bit GSHARE_EN = z86_pkg::GSHARE_EN
) (
    input  logic               clk,
    input  logic               reset_n,
    input  logic               init_valid,

    // Stage 11 pre-lookup / Stage 12 lookup (IFU) and stage 13 prediction result.
    input  logic               predictor_clear,
    input  logic               predict_enable,
    input  logic [31:0]        lookup_next_pc = 32'd0,
    input  logic [10:0]        lookup_ghr = 11'd0,
    input  logic [31:0]        lookup_pc,
    output btb_block_t         lookup_result,

    // JEU training and BAC return stack.
    input  logic               predictor_train,
    input  logic               predictor_conditional,
    input  logic [1:0]         predictor_type,
    input  logic               predictor_taken,
    input  logic               predictor_mispredict = 1'b0,
    input  logic [31:0]        predictor_pc,
    input  logic [10:0]        predictor_ghr = 11'd0,
    input  logic [31:0]        predictor_target,
    input  logic               return_pin_valid,
    input  logic [31:0]        return_pin_pc,

    // Branch IP table 630: 21L install, 32 dispatch read, 83 resolution.
    input  logic               rat_clear,
    input  logic [5:0]         rob_bias,
    input  logic               install_use_tail,
    input  logic [5:0]         install_tail,
    input  logic [LANES-1:0]   install_valid,
    input  uop_tag_t           install_tag[LANES],
    input  logic [31:0]        install_nlip[LANES],
    input  logic [4:0]         install_rsb_used[LANES],
    input  logic [10:0]        install_train_ghr[LANES],
    input  logic [10:0]        install_restore_ghr[LANES],
    input  uop_tag_t           dispatch_tag,
    output logic               dispatch_valid,
    output logic [31:0]        dispatch_nlip,
    output logic [4:0]         dispatch_rsb_used,
    output logic [10:0]        dispatch_train_ghr,
    output logic [10:0]        dispatch_restore_ghr,
    input  logic               resolve_valid,
    input  uop_tag_t           resolve_tag
);
    // Fig. 6 BTB cache 610: stage-11/12 BRAM lookup (2048 entries + 8K gshare), stage-13 result, JEU training.
    btb_cache #(.SET_BITS(SET_BITS), .SYNC_READ(SYNC_READ), .GSHARE_EN(GSHARE_EN)) cache (
        .clk,
        .reset_n,
        .clear            (predictor_clear),
        .enable           (predict_enable),
        .lookup_next_pc,
        .lookup_ghr,
        .lookup_pc,
        .lookup_result,
        .train            (predictor_train),
        .conditional      (predictor_conditional),
        .train_type       (predictor_type),
        .actual_taken     (predictor_taken),
        .actual_mispredict(predictor_mispredict),
        .train_pc         (predictor_pc),
        .train_ghr        (predictor_ghr),
        .actual_target    (predictor_target),
        .rsb_valid        (return_pin_valid),
        .rsb_tos          (return_pin_pc)
    );
    // Fig. 6 branch IP table 630.
    branch_ip_table #(.LANES(LANES)) branch_ip_table (
        .clk,
        .reset_n           (reset_n && !init_valid),
        .clear             (rat_clear),
        .bias              (rob_bias),
        .install_use_tail  (install_use_tail),
        .install_tail      (install_tail),
        .install_valid,
        .install_tag,
        .install_nlip,
        .install_rsb_used,
        .install_train_ghr,
        .install_restore_ghr,
        .dispatch_tag,
        .dispatch_valid,
        .dispatch_nlip,
        .dispatch_rsb_used,
        .dispatch_train_ghr,
        .dispatch_restore_ghr,
        .resolve_valid,
        .resolve_tag
    );
endmodule
