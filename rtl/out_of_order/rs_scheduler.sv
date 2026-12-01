// RS micro-op scheduler: US5721855 Fig. 14 block 1440, Fig. 15 stage 31L.
// Entry ready info from 1430 plus a per-interface priority pointer select one
// row per interface. US5519864 Figs. 5-6: saturating age, registered group
// priority (the pointer), then circular ready selection. FPGA adaptation:
// rising edges, NS entries, PORTS independent schedulers. Producer
// identities are not scheduling ages.
//
// Signal map: "Entry Ready Info" → eligible[port]; interface binding →
// age_poll[port]; "Priority Pointer" → priority_start[port] (registered group
// priority); selected row → valid/index[port].
module rs_scheduler #(
    parameter int ENTRIES    = 16,
    parameter int PORTS      = 2,
    parameter int GROUP_SIZE = 4,
    parameter int INDEX_BITS = ENTRIES > 1 ? $clog2(ENTRIES) : 1,
    parameter logic [PORTS-1:0] PORT_ACTIVE_MASK = '1
) (
    input  logic                  clk,
    input  logic                  reset_n,
    input  logic                  clear,
    input  logic [ENTRIES-1:0]    resident,
    input  logic [ENTRIES-1:0]    allocate,
    input  logic [ENTRIES-1:0]    age_poll[PORTS],
    input  logic [ENTRIES-1:0]    eligible[PORTS],
    output logic [PORTS-1:0]      valid,
    output logic [INDEX_BITS-1:0] index[PORTS],
    output logic [INDEX_BITS-1:0] priority_start[PORTS]
);
    localparam int GROUPS = ENTRIES / GROUP_SIZE;
    logic [3:0] age[ENTRIES];
    logic [INDEX_BITS-1:0] priority_next[PORTS];

    initial begin
        assert (ENTRIES >= GROUP_SIZE && ENTRIES % GROUP_SIZE == 0)
        else $fatal(1, "RS groups must contain GROUP_SIZE entries");
    end

    // Age changes only on admission, not elapsed clocks. New occupants start
    // at zero; all other resident entries increment once, saturating at eight.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            for (int i = 0; i < ENTRIES; i++) age[i] <= 0;
            for (int p = 0; p < PORTS; p++) priority_start[p] <= 0;
        end else begin
            for (int i = 0; i < ENTRIES; i++) begin
                if (allocate[i] || !resident[i]) age[i] <= 0;
                else if ((|allocate) && age[i] < 4'd8) age[i] <= age[i] + 4'd1;
            end
            for (int p = 0; p < PORTS; p++) priority_start[p] <= priority_next[p];
        end
    end

    for (genvar p = 0; p < PORTS; p++) begin : port_select
        if (!PORT_ACTIVE_MASK[p]) begin : inactive_port
            assign priority_next[p] = '0;
            assign index[p]         = '0;
            assign valid[p]         = 1'b0;
        end else begin : active_port
        logic [8:0] age_present;
        logic [3:0] oldest_age;
        logic [GROUPS-1:0] oldest_group;
        logic [ENTRIES-1:0] ordered_ready, first_ready, winner;

        // Poll independently of operand readiness. This work ends at a
        // priority register, rather than feeding a tag comparator/data mux.
        always_comb begin
            age_present = 0;
            for (int i = 0; i < ENTRIES; i++) if (resident[i] && age_poll[p][i]) age_present[age[i]] = 1;
            oldest_age = 0;
            for (int a = 0; a <= 8; a++) if (age_present[a]) oldest_age = 4'(a);
            oldest_group = 0;
            for (int i = 0; i < ENTRIES; i++)
            if (resident[i] && age_poll[p][i] && age[i] == oldest_age) oldest_group[i/GROUP_SIZE] = 1;
            priority_next[p] = 0;
            // Equal oldest ages choose the lowest group boundary.
            for (int g = GROUPS - 1; g >= 0; g--) if (oldest_group[g]) priority_next[p] = INDEX_BITS'(g * GROUP_SIZE);
        end

        // Parallel group rotations and prefix reductions implement the scan;
        // no clock-per-entry scan and no serial winning-tag feedback.
        always_comb begin
            ordered_ready = 0;
            for (int g = 0; g < GROUPS; g++) begin
                if (priority_start[p] == INDEX_BITS'(g * GROUP_SIZE)) begin
                    for (int i = 0; i < ENTRIES; i++) ordered_ready[i] = eligible[p][(i+g*GROUP_SIZE)%ENTRIES];
                end
            end
        end
        always_comb begin
            winner = 0;
            for (int g = 0; g < GROUPS; g++) begin
                if (priority_start[p] == INDEX_BITS'(g * GROUP_SIZE)) begin
                    for (int i = 0; i < ENTRIES; i++) winner[(i+g*GROUP_SIZE)%ENTRIES] = first_ready[i];
                end
            end
            index[p] = 0;
            for (int i = 0; i < ENTRIES; i++) index[p] |= INDEX_BITS'(i) & {INDEX_BITS{winner[i]}};
        end
        // 31L: CARRY8 two's-complement LSB isolator selects first ready entry in ~0.15 ns.
        assign first_ready = ordered_ready & (~ordered_ready + ENTRIES'(1));
        assign valid[p] = |eligible[p];
        end
    end
endmodule
