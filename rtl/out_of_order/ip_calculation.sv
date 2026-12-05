// ROB IP calculation: US5721855 Fig. 16 block 1630, stage 93.
// Advances committed_ip across 1, 2, or 3 retired macros per clock
// (Shen & Lipasti §7.2.3; US5463745 Figs. 9–10).
module ip_calculation
    import z86_pkg::*;
#(
    parameter bit ENABLE_LEGACY_619 = 1'b0
) (
    input  logic                clk,
    input  logic                reset_n,
    input  logic                init_valid,
    input  logic [31:0]         init_ip,

    // Retiring contexts and payloads from retirement control 1620.
    input  macro_descriptor_t   context_macro,
    input  macro_descriptor_t   queued_macro,
    input  macro_descriptor_t   queued1_macro = '0,
    input  retirement_payload_t payload0,
    input  retirement_payload_t payload1,
    input  retirement_payload_t payload2 = '0,
    input  retirement_payload_t last_payload,
    input  logic                accept0,
    input  logic                pair_macro,
    input  logic                triple_macro = 1'b0,
    input  logic                macro0_ends_at_lane1 = 1'b0,
    input  logic                target_write,
    input  logic                retire_accept,
    input  logic                retire_publish,
    input  logic                context_start,

    // Event state: a retirement during an event handler is not traced.
    input  logic                event_running,
    input  logic                event_software,
    input  logic                fault_event = 1'b0,
    input  logic                post_commit_active = 1'b0,
    input  logic                task_commit_edge,
    input  logic [31:0]         incoming_task_eip,
    input  logic                post_e7_edge,
    input  logic [31:0]         post_e7_eip,

    output logic [31:0]         committed_ip,
    output logic [31:0]         fault_checkpoint_ip,
    output logic [31:0]         next_ip,
    output logic                retire_valid,
    output logic                retire_valid1,
    output logic                retire_valid2,
    output logic [31:0]         retire_pc,
    output logic [31:0]         retire_next,
    output logic [31:0]         retire_pc1,
    output logic [31:0]         retire_next1,
    output logic [31:0]         retire_pc2,
    output logic [31:0]         retire_next2,
    output logic [31:0]         retired
);
    logic [31:0] branch_target_q, fallthrough_ip, older_next_ip, macro1_next_ip, macro2_next_ip;
    logic [31:0] checkpoint_ip_q;
    logic set_ip0, loadmar0, advance_repeat_ip, target_valid_q, checkpoint_ip_valid_q;
    retirement_payload_t macro1_branch_payload;

    // 93: next IP of macro 0, macro 1 (when paired), and macro 2 (when tripled).
    // Pre-sum macro lengths so all 32-bit CARRY8 adders run in parallel from registered
    // bases (`committed_ip`, `branch_target_q`, `payload0.data`), avoiding 3 serial 32b adders.
    logic [5:0] len01_sum, len12_sum;
    logic [6:0] len012_sum;
    logic [31:0] ft01_ip, ft012_ip, bt1_ip, bt12_ip, p0_1_ip, p0_12_ip, p1_2_ip;
    logic use_branch0_ip, macro1_is_br;
    assign len01_sum  = 6'(context_macro.length) + 6'(queued_macro.length);
    assign len12_sum  = 6'(queued_macro.length) + 6'(queued1_macro.length);
    assign len012_sum = 7'(len01_sum) + 7'(queued1_macro.length);
    assign set_ip0 = accept0 && (payload0.u.kind == U_BR ||
        (payload0.u.kind == U_SYSTEM && payload0.u.op == SYSTEM_SET_NEXT_IP));
    assign loadmar0 = ENABLE_LEGACY_619 && accept0 &&
        payload0.u.kind == U_SYSTEM && payload0.u.op == SYSTEM_LOADMAR;
    assign advance_repeat_ip = loadmar0 && target_valid_q && branch_target_q == committed_ip;
    assign fallthrough_ip = committed_ip + 32'(context_macro.length);
    assign use_branch0_ip = !advance_repeat_ip && (context_macro.branch || set_ip0 || target_valid_q);
    assign older_next_ip = use_branch0_ip ? (set_ip0 ? payload0.data[31:0] : branch_target_q) : fallthrough_ip;

    assign macro1_branch_payload = macro0_ends_at_lane1 ? payload2 : payload1;
    assign macro1_is_br = (queued_macro.count == 5'd1 && macro1_branch_payload.u.kind == U_BR);
    assign ft01_ip  = (RETIRE_LANES >= 2) ? (committed_ip + 32'(len01_sum)) : 32'd0;
    assign bt1_ip   = (RETIRE_LANES >= 2) ? (branch_target_q + 32'(queued_macro.length)) : 32'd0;
    assign p0_1_ip  = (RETIRE_LANES >= 2) ? (payload0.data[31:0] + 32'(queued_macro.length)) : 32'd0;
    assign ft012_ip = (RETIRE_LANES >= 3) ? (committed_ip + 32'(len012_sum)) : 32'd0;
    assign bt12_ip  = (RETIRE_LANES >= 3) ? (branch_target_q + 32'(len12_sum)) : 32'd0;
    assign p0_12_ip = (RETIRE_LANES >= 3) ? (payload0.data[31:0] + 32'(len12_sum)) : 32'd0;
    assign p1_2_ip  = (RETIRE_LANES >= 3) ? (macro1_branch_payload.data[31:0] + 32'(queued1_macro.length)) : 32'd0;
    assign macro1_next_ip = (RETIRE_LANES < 2) ? older_next_ip :
        macro1_is_br ? macro1_branch_payload.data[31:0] :
        (use_branch0_ip ? (set_ip0 ? p0_1_ip : bt1_ip) : ft01_ip);
    assign macro2_next_ip = (RETIRE_LANES < 3) ? macro1_next_ip :
        (payload2.u.kind == U_BR) ? payload2.data[31:0] :
        macro1_is_br ? p1_2_ip :
        (use_branch0_ip ? (set_ip0 ? p0_12_ip : bt12_ip) : ft012_ip);
    assign next_ip = triple_macro ? macro2_next_ip : pair_macro ? macro1_next_ip : older_next_ip;
    assign fault_checkpoint_ip = post_e7_edge ? post_e7_eip :
        task_commit_edge ? incoming_task_eip :
        (post_commit_active && checkpoint_ip_valid_q) ? checkpoint_ip_q : committed_ip;

    // 93: committed IP, branch-target latch and up to three retirement trace boundaries.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            branch_target_q <= 0;
            target_valid_q <= 0;
            checkpoint_ip_q <= 0;
            checkpoint_ip_valid_q <= 0;
            committed_ip <= init_valid ? init_ip : 32'hfff0;
            retire_valid <= 0;
            retire_valid1 <= 0;
            retire_valid2 <= 0;
            retire_pc <= 0;
            retire_next <= 0;
            retire_pc1 <= 0;
            retire_next1 <= 0;
            retire_pc2 <= 0;
            retire_next2 <= 0;
            retired <= 0;
        end else begin
            retire_valid <= 0;
            retire_valid1 <= 0;
            retire_valid2 <= 0;
            if (retire_accept && target_write) begin
                branch_target_q <= last_payload.data[31:0];
                target_valid_q <= 1;
            end else if (retire_accept && advance_repeat_ip) begin
                branch_target_q <= fallthrough_ip;
            end
            if (post_e7_edge) begin
                checkpoint_ip_q <= post_e7_eip;
                checkpoint_ip_valid_q <= 1'b1;
            end else if (task_commit_edge) begin
                checkpoint_ip_q <= incoming_task_eip;
                checkpoint_ip_valid_q <= 1'b1;
            end
            if (retire_publish) begin
                automatic logic trace_en;
                trace_en = !event_running || event_software;
                target_valid_q <= 0;
                checkpoint_ip_valid_q <= 0;
                committed_ip <= next_ip;
                retire_pc <= committed_ip;
                retire_next <= older_next_ip;
                retire_valid <= trace_en;
                retire_pc1 <= older_next_ip;
                retire_next1 <= macro1_next_ip;
                retire_valid1 <= pair_macro && trace_en;
                retire_pc2 <= macro1_next_ip;
                retire_next2 <= macro2_next_ip;
                retire_valid2 <= triple_macro && trace_en;
                retired <= retired + (trace_en ? (triple_macro ? 32'd3 : pair_macro ? 32'd2 : 32'd1) : 32'd0);
            end else if (fault_event && (post_commit_active || post_e7_edge || task_commit_edge)) begin
                committed_ip <= fault_checkpoint_ip;
                checkpoint_ip_valid_q <= 0;
            end
            if (context_start) begin
                branch_target_q <= 0;
                target_valid_q <= 0;
                checkpoint_ip_valid_q <= 0;
            end
        end
    end
endmodule
