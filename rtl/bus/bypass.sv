// Synthesizable uncached transport. One owned request per I/D channel.
// Invalidation is a no-op: no line data is retained after its response.
// Authored simplification of the cache boundary in Shen & Lipasti §7.6.2:
// one owner per channel, with consume/refill overlap on the response edge.
module cache_bypass #(
    parameter bit LINE = 0
) (
    input  logic         clk,
    input  logic         reset_n,
    input  logic         req_valid,
    output logic         req_ready,
    input  logic [31:0]  req_addr,
    input  logic [31:0]  req_id,
    input  logic         req_write,
    input  logic         req_bypass,
    input  logic         req_io,
    input  logic [31:0]  req_data,
    input  logic [3:0]   req_be,
    output logic         resp_valid,
    input  logic         resp_ready,
    output logic [31:0]  resp_id,
    output logic [127:0] resp_data,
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
    input  logic         mem_posted,      // an accepted write completes now (v16 BBL route)
    input  logic         mem_resp_valid,
    input  logic [127:0] mem_resp_data,
    output logic [31:0]  hits,
    output logic [31:0]  misses,
    output logic [31:0]  merges
);
    typedef enum logic [1:0] {
        IDLE,
        SEND,
        WAIT_RESPONSE,
        RETURN_RESPONSE
    } phase_t;
    phase_t phase;
    assign req_ready = (phase == IDLE || (phase == RETURN_RESPONSE && resp_ready)) &&
        !invalidate_all && !invalidate_valid;
    assign mem_valid = phase == SEND;
    assign resp_valid = phase == RETURN_RESPONSE;
    assign hits = 0;
    assign merges = 0;
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            phase <= IDLE;
            mem_addr <= 0;
            mem_data <= 0;
            mem_be <= 0;
            mem_write <= 0;
            mem_line <= 0;
            mem_io <= 0;
            resp_id <= 0;
            resp_data <= 0;
            misses <= 0;
        end else begin
            case (phase)
                IDLE: ;
                SEND:
                if (mem_ready) begin
                    if (mem_write && mem_posted) begin
                        resp_data <= 0;
                        phase <= RETURN_RESPONSE;
                    end else if (mem_resp_valid) begin
                        resp_data <= mem_resp_data;
                        phase <= RETURN_RESPONSE;
                    end else phase <= WAIT_RESPONSE;
                end
                WAIT_RESPONSE:
                if (mem_resp_valid) begin
                    resp_data <= mem_resp_data;
                    phase <= RETURN_RESPONSE;
                end
                RETURN_RESPONSE: if (resp_ready) phase <= IDLE;
            endcase
            // The old response's ID/data remain visible through this edge.
            // Replacement owns the registers only after acceptance; a held
            // response still blocks admission, including its request sidebands.
            if (req_valid && req_ready) begin
                phase <= SEND;
                mem_addr <= req_addr;
                mem_data <= req_data;
                mem_be <= req_be;
                mem_write <= req_write;
                mem_io <= req_io;
                mem_line <= LINE && !req_write && !req_bypass;
                resp_id <= req_id;
                misses <= misses + 1;
            end
        end
    end
endmodule
