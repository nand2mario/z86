// Stage 31→32 token for one scheduled operation. Its RS entry retains operand
// storage until the execution payload accepts it; the full tag guards reuse.
// Release can consume or cancel the token. Refill on that edge keeps throughput
// at one token per clock when the receiver accepts continuously.
module dispatch_token
    import z86_pkg::*;
#(
    parameter int INDEX_BITS = 3,
    parameter int CTRL_BITS  = 2
) (
    input  logic                  clk,
    input  logic                  reset_n,
    input  logic                  clear,
    input  logic                  selected_valid,
    input  logic [INDEX_BITS-1:0] selected_index,
    input  uop_tag_t              selected_tag,
    input  logic [CTRL_BITS-1:0]  selected_ctrl = '0,
    output logic                  selected_ready,
    input  logic                  release_token,
    output logic                  token_valid,
    output logic [INDEX_BITS-1:0] token_index,
    output uop_tag_t              token_tag,
    output logic [CTRL_BITS-1:0]  token_ctrl
);
    assign selected_ready = !token_valid || release_token;

    // 31L -> 32H: capture scheduled RS row index, identity and immutable control-bank selector.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            token_valid <= 0;
            token_index <= 0;
            token_tag <= 0;
            token_ctrl <= '0;
        end else if (selected_ready) begin
            token_valid <= selected_valid;
            if (selected_valid) begin
                token_index <= selected_index;
                token_tag <= selected_tag;
                token_ctrl <= selected_ctrl;
            end
        end
    end
endmodule
