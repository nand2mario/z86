// Trace bookkeeping, separate from CPU functional state.
// Shen & Lipasti §§7.4.1.3, 7.5 distinguish writeback from retirement.
// These counters observe accepted ROB writes, not architectural publication.
module backend_observation
    import z86_pkg::*;
(
    input  logic clk,
    input  logic reset_n,
    input  logic recovery_accept,

    input  logic [COMPLETE_LANES-1:0] wb_accepted,
    input  uop_tag_t                  wb_tag[COMPLETE_LANES],
    input  logic [5:0]                wb_kind[COMPLETE_LANES],
    input  logic [COMPLETE_LANES-1:0] macro_valid,
    input  logic [31:0]               macro_pc[COMPLETE_LANES],
    input  logic [COMPLETE_LANES-1:0] older_load,
    input  logic [COMPLETE_LANES-1:0] older_divide,

    output logic [31:0]               cycles,
    output logic [31:0]               recoveries,
    output logic [COMPLETE_LANES-1:0] complete_valid,
    output logic [31:0]               complete_tag[COMPLETE_LANES],
    output logic [5:0]                complete_kind[COMPLETE_LANES],
    output logic [31:0]               complete_pc[COMPLETE_LANES],
    output logic [COMPLETE_LANES-1:0] overlap_load,
    output logic [COMPLETE_LANES-1:0] overlap_divide
);
    // 83: capture accepted full-WB and STA/STD completion trace events.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            cycles <= 0;
            recoveries <= 0;
            complete_valid <= 0;
            complete_tag <= '{default: 0};
            complete_kind <= '{default: 0};
            complete_pc <= '{default: 0};
            overlap_load <= 0;
            overlap_divide <= 0;
        end else begin
            cycles <= cycles + 1;
            if (recovery_accept) recoveries <= recoveries + 1;
            complete_valid <= wb_accepted;
            overlap_load <= wb_accepted & older_load;
            overlap_divide <= wb_accepted & older_divide;
            for (int lane = 0; lane < z86_pkg::COMPLETE_LANES; lane++) begin
                if (wb_accepted[lane]) begin
                    complete_tag[lane] <= 32'(wb_tag[lane]);
                    complete_kind[lane] <= wb_kind[lane];
                    if (macro_valid[lane]) complete_pc[lane] <= macro_pc[lane];
                end
            end
        end
    end
endmodule
