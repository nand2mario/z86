// Execution reports one resolved branch per clock. Redirects cross a register
// before reaching recovery/admission control, alongside the result WB register.
// The receiver must check live ownership and arbitrate against older events.
// Shen & Lipasti §7.3.3.2 and US5721855 JEU description: compare the
// execution result with prediction; architectural EIP still waits for ROB retirement.
module branch_resolution
    import z86_pkg::*;
(
    input  logic        clk,
    input  logic        reset_n,
    input  logic        clear,
    input  logic        resolved_valid,
    input  uop_tag_t    resolved_tag,
    input  uop_tag_t    resolved_last_tag,
    input  logic [31:0] resolved_target,
    input  logic [31:0] predicted_target,
    output logic        redirect_valid,
    output uop_tag_t    redirect_tag,
    output uop_tag_t    redirect_last_tag,
    output logic [31:0] redirect_target
);
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            redirect_valid <= 0;
            redirect_tag <= 0;
            redirect_last_tag <= 0;
            redirect_target <= 0;
        end else begin
            redirect_valid <= resolved_valid && resolved_target != predicted_target;
            if (resolved_valid) begin
                redirect_tag <= resolved_tag;
                redirect_last_tag <= resolved_last_tag;
                redirect_target <= resolved_target;
            end
        end
    end
endmodule
