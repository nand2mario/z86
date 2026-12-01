// P6 branch IP table: US5574871 Fig. 5 and Fig. 11.
// The allocator writes the branch uop's pDst, linear fall-through (NLIP), and
// speculative return-stack pointer. Stage-32 RS dispatch reads the same pDst.
// Full tags reject stale owners when a physical ROB row is reused. This
// real-mode core retains an epoch in the tag; P6's exact BIT circuit is unknown.
module branch_ip_table
    import z86_pkg::*;
#(
    parameter int LANES = RENAME_LANES
) (
    input  logic               clk,
    input  logic               reset_n,
    input  logic               clear,
    input  logic [5:0]         bias,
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
    typedef struct packed {
        logic valid;
        uop_tag_t tag;
    } control_t;
    typedef struct packed {
        logic [31:0] nlip;
        logic [4:0]  rsb_used;
        logic [10:0] train_ghr;
        logic [10:0] restore_ghr;
    } payload_t;
    localparam int WRITER_BITS = LANES > 1 ? $clog2(LANES) : 1;
    control_t entries[NR];
    logic [WRITER_BITS-1:0] payload_writer[NR];
    payload_t bank_read[LANES], selected_payload;
    logic [5:0] dispatch_index, resolve_index;
    logic [LANES-1:0] pending_valid;
    uop_tag_t pending_tag[LANES];
    logic [31:0] pending_nlip[LANES];
    logic [4:0] pending_rsb_used[LANES];
    logic [10:0] pending_train_ghr[LANES];
    logic [10:0] pending_restore_ghr[LANES];
    logic [5:0] pending_index[LANES];

    // 21L -> 22: acceptance captures validity; payload and physical address
    // capture independently of the late RAT/ALLOC grant. RS source capture
    // and scheduling precede the stage-32 BIT consumer (US5574871 Fig. 5).
    always_ff @(posedge clk) begin
        if (!reset_n || clear) pending_valid <= '0;
        else pending_valid <= install_valid;
        for (int lane = 0; lane < LANES; lane++) begin
            pending_tag[lane] <= install_tag[lane];
            pending_nlip[lane] <= install_nlip[lane];
            pending_rsb_used[lane] <= install_rsb_used[lane];
            pending_train_ghr[lane] <= install_train_ghr[lane];
            pending_restore_ghr[lane] <= install_restore_ghr[lane];
            pending_index[lane] <= install_use_tail ?
                rob_add_wrap(install_tail, 6'(lane)) : rob_slot(install_tag[lane], bias);
        end
    end

    // 22 write / 32 read: immutable NLIP, RSB occupancy, and GHR checkpoints live in LUTRAM banks.
    for (genvar lane = 0; lane < LANES; lane++) begin : payload_banks
        (* ram_style = "distributed" *) logic [$bits(payload_t)-1:0] words[NR];
        // 22: one synchronous write port per allocation lane.
        always_ff @(posedge clk) begin
            if (reset_n && !clear && pending_valid[lane])
                words[pending_index[lane][ROB_IDX_BITS-1:0]] <= payload_t'{
                    pending_nlip[lane], pending_rsb_used[lane],
                    pending_train_ghr[lane], pending_restore_ghr[lane]
                };
        end
        assign bank_read[lane] = payload_t'(words[dispatch_index[ROB_IDX_BITS-1:0]]);
    end

    assign dispatch_index = rob_slot(dispatch_tag, bias);
    assign resolve_index = rob_slot(resolve_tag, bias);
    assign selected_payload = (LANES == 1) ? bank_read[0] : bank_read[payload_writer[dispatch_index[ROB_IDX_BITS-1:0]]];
    assign dispatch_valid = entries[dispatch_index[ROB_IDX_BITS-1:0]].valid &&
        entries[dispatch_index[ROB_IDX_BITS-1:0]].tag == dispatch_tag;
    assign dispatch_nlip = dispatch_valid ? selected_payload.nlip : 32'd0;
    assign dispatch_rsb_used = dispatch_valid ? selected_payload.rsb_used : 5'd0;
    assign dispatch_train_ghr = dispatch_valid ? selected_payload.train_ghr : 11'd0;
    assign dispatch_restore_ghr = dispatch_valid ? selected_payload.restore_ghr : 11'd0;

    for (genvar row = 0; row < NR; row++) begin : rows
        // 22: install the prior accepted branch; clear cancels pending writes.
        // A matching resolution wins over that delayed install, since its
        // logical owner was already accepted on the preceding edge.
        always_ff @(posedge clk) begin
            if (!reset_n || clear) begin
                entries[row].valid <= 0;
            end else begin
                if (resolve_valid && resolve_index == 6'(row) &&
                        entries[row].valid &&
                        entries[row].tag == resolve_tag)
                    entries[row].valid <= 0;
                for (int lane = 0; lane < LANES; lane++) begin
                    if (pending_valid[lane] && pending_index[lane] == 6'(row)) begin
                        entries[row].valid <= !(resolve_valid && resolve_tag == pending_tag[lane]);
                        entries[row].tag <= pending_tag[lane];
                        payload_writer[row] <= WRITER_BITS'(lane);
                    end
                end
            end
        end
    end

`ifndef SYNTHESIS
    // 21L: simultaneous allocations must retain distinct physical owners.
    always_ff @(posedge clk) if (reset_n && !clear) begin
        for (int lane = 0; lane < LANES; lane++) begin
            if (install_valid[lane]) begin
                if (install_use_tail)
                    assert (rob_add_wrap(install_tail, 6'(lane)) == rob_slot(install_tag[lane], bias))
                        else $fatal(1, "BIT install_tail+lane diverged from rob_slot");
                for (int older = 0; older < lane; older++)
                    assert (!install_valid[older] ||
                            rob_slot(install_tag[lane], bias) != rob_slot(install_tag[older], bias))
                        else $fatal(1, "Two branches allocated one BIT row");
            end
        end
    end
`endif
endmodule
