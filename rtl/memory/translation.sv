// Paging-disabled, elastic tagged translation. Instantiate once per I/D path.
// Not instantiated by the CPU: the DTLB (US5721855 Fig. 28's feed to 2810) is
// absent, and z86.sv passes the MOB's physical address straight to the DCU
// stand-in. tb_control keeps this module's A20/backpressure contract.
module translation (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        flush,
    input  logic        a20_enable,
    input  logic        req_valid,
    output logic        req_ready,
    input  logic [31:0] linear_addr,
    input  logic [31:0] req_id,
    input  logic [1:0]  access_kind,
    output logic        resp_valid,
    input  logic        resp_ready,
    output logic [31:0] physical_addr,
    output logic [31:0] resp_id,
    output logic [1:0]  resp_access
);
    assign req_ready = !resp_valid || resp_ready;
    always_ff @(posedge clk) begin
        if (!reset_n || flush) resp_valid <= 0;
        else if (req_ready) begin
            resp_valid <= req_valid;
            if (req_valid) begin
                physical_addr <= z86_pkg::a20(linear_addr, a20_enable);
                resp_id <= req_id;
                resp_access <= access_kind;
            end
        end
    end
endmodule
