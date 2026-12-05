// RS CAM logic and bypass: US5721855 Fig. 14 blocks 1420 and 1450.
// Each stored PSrc compares against the writeback PDsts ("WB Tag") and the
// early integer grant (the figure's "Internal Pdst"); a match both
// write-enables the source's data column in the RS buffer 1410 and feeds
// ready-bit generation 1430. US5546597 Fig. 4 keeps these name CAMs apart
// from the captured values. Fig. 15: WB data enters the buffer at 83L.
// z86: three sources per row (A, B, flags) rather than the figure's two;
// only accepted, fault-free completions and the granted integer result match,
// so no speculative load-hit wakeup (and no cancellation) exists.
//
// Signal map: "WB Tag" x stored PSrc → wb_match_{a,b,f}[row][lane];
// "Internal Pdst" x PSrc → early_match_{a,b,f}[row]. Names installed on a
// producer's broadcast edge need no match here: the 22H ROB read returns that
// value (rs_buffer, Fig. 15).
module rs_cam
    import z86_pkg::*;
#(
    parameter int ENTRIES          = NS,
    parameter int EARLY_SOURCES    = 1,
    parameter int WB_EARLY_SOURCES = EARLY_SOURCES,
    parameter bit EARLY_FAULT_FREE = 1'b0,
    parameter bit NARROW_TAG_CAM   = 1'b0
) (
    // Resident names (1410).
    input  rs_entry_t             resident[ENTRIES],

    // "WB Tag": accepted writeback only. "Internal Pdst": granted integer
    // results (stage 33) and stage-32 EU-bypass wakeup tokens (US6101597).
    input  logic [WB_LANES-1:0]      wb_valid,
    input  writeback_t               wb_payload[WB_LANES],
    input  logic [EARLY_SOURCES-1:0] early_valid,
    input  writeback_t               early_payload[EARLY_SOURCES],

    // Per-source match lines. A line does not depend on the source's ready bit;
    // consumers give a held value priority.
    output logic [WB_LANES-1:0]   wb_match_a[ENTRIES],
    output logic [WB_LANES-1:0]   wb_match_b[ENTRIES],
    output logic [WB_LANES-1:0]   wb_match_f[ENTRIES],
    output logic [ENTRIES-1:0]    early_match_a,
    output logic [ENTRIES-1:0]    early_match_b,
    output logic [ENTRIES-1:0]    early_match_f,
    output logic [ENTRIES-1:0]    wb_early_match_a,
    output logic [ENTRIES-1:0]    wb_early_match_b,
    output logic [ENTRIES-1:0]    wb_early_match_f,
    output logic [ENTRIES-1:0]    ld_early_match_a,
    output logic [ENTRIES-1:0]    ld_early_match_b,
    output logic [ENTRIES-1:0]    ld_early_match_f,
    output logic [WB_LANES-1:0]   wb_early_lane_a[ENTRIES],
    output logic [WB_LANES-1:0]   wb_early_lane_b[ENTRIES]
);
    // 83L/31H: resident source CAMs against every WB lane and early wakeup source.
    // When NARROW_TAG_CAM is set, live producer/consumer tags satisfy |Q - P| < 2*NR,
    // so non-zero check + 5-bit (NR<=16), 6-bit (NR<=32), or 7-bit (NR<=64) compare matches 16-bit equality.
    localparam int CAM_TAG_BITS = (NR <= 16) ? 5 : (NR <= 32) ? 6 : 7;
    // Cap fanout of per-lane WB valid && fault==0 qualifier (previously reached fo=227 / 1.09 ns).
    (* max_fanout = 24 *) logic [WB_LANES-1:0] wb_ok_lane;
    for (genvar lane = 0; lane < WB_LANES; lane++) begin : gen_wb_ok
        assign wb_ok_lane[lane] = wb_valid[lane] && wb_payload[lane].fault == 0;
    end
    for (genvar row = 0; row < ENTRIES; row++) begin : resident_cam
        logic [EARLY_SOURCES-1:0] row_early_a, row_early_b, row_early_f;
        logic a_nz, b_nz, f_nz;
`ifdef Z86_HW_PATH
        assign a_nz = NARROW_TAG_CAM ? resident[row].a.tag[CAM_TAG_BITS] : (|resident[row].a.tag);
        assign b_nz = NARROW_TAG_CAM ? resident[row].b.tag[CAM_TAG_BITS] : (|resident[row].b.tag);
        assign f_nz = NARROW_TAG_CAM ? resident[row].f.tag[CAM_TAG_BITS] : (|resident[row].f.tag);
`else
        assign a_nz = |resident[row].a.tag;
        assign b_nz = |resident[row].b.tag;
        assign f_nz = |resident[row].f.tag;
`endif
        for (genvar lane = 0; lane < WB_LANES; lane++) begin : wb_lanes
            assign wb_match_a[row][lane] = wb_ok_lane[lane] && (NARROW_TAG_CAM ?
                (a_nz && resident[row].a.tag[CAM_TAG_BITS-1:0] == wb_payload[lane].tag[CAM_TAG_BITS-1:0]) :
                (resident[row].a.tag == wb_payload[lane].tag));
            assign wb_match_b[row][lane] = wb_ok_lane[lane] && (NARROW_TAG_CAM ?
                (b_nz && resident[row].b.tag[CAM_TAG_BITS-1:0] == wb_payload[lane].tag[CAM_TAG_BITS-1:0]) :
                (resident[row].b.tag == wb_payload[lane].tag));
            assign wb_match_f[row][lane] = wb_ok_lane[lane] && (NARROW_TAG_CAM ?
                (f_nz && resident[row].f.tag[CAM_TAG_BITS-1:0] == wb_payload[lane].tag[CAM_TAG_BITS-1:0]) :
                (resident[row].f.tag == wb_payload[lane].tag));
        end
        for (genvar src = 0; src < EARLY_SOURCES; src++) begin : early_lanes
            logic early_ok;
            assign early_ok = early_valid[src] && (EARLY_FAULT_FREE || early_payload[src].fault == 0);
            assign row_early_a[src] = early_ok && (NARROW_TAG_CAM ?
                (a_nz && resident[row].a.tag[CAM_TAG_BITS-1:0] == early_payload[src].tag[CAM_TAG_BITS-1:0]) :
                (resident[row].a.tag == early_payload[src].tag));
            assign row_early_b[src] = early_ok && (NARROW_TAG_CAM ?
                (b_nz && resident[row].b.tag[CAM_TAG_BITS-1:0] == early_payload[src].tag[CAM_TAG_BITS-1:0]) :
                (resident[row].b.tag == early_payload[src].tag));
            // Source 7 (`load_spec_wake`) is an aligned 32-bit integer load and never produces flags.
            assign row_early_f[src] = (src == 7) ? 1'b0 : (early_ok && (NARROW_TAG_CAM ?
                (f_nz && resident[row].f.tag[CAM_TAG_BITS-1:0] == early_payload[src].tag[CAM_TAG_BITS-1:0]) :
                (resident[row].f.tag == early_payload[src].tag)));
        end
        assign early_match_a[row] = |row_early_a;
        assign early_match_b[row] = |row_early_b;
        assign early_match_f[row] = |row_early_f;
        assign wb_early_match_a[row] = |row_early_a[WB_EARLY_SOURCES-1:0];
        assign wb_early_match_b[row] = |row_early_b[WB_EARLY_SOURCES-1:0];
        assign wb_early_match_f[row] = |row_early_f[WB_EARLY_SOURCES-1:0];
        if (EARLY_SOURCES > 5) begin : ld_early_src
            assign ld_early_match_a[row] = row_early_a[5];
            assign ld_early_match_b[row] = row_early_b[5];
            assign ld_early_match_f[row] = row_early_f[5];
        end else begin : no_ld_early_src
            assign ld_early_match_a[row] = 1'b0;
            assign ld_early_match_b[row] = 1'b0;
            assign ld_early_match_f[row] = 1'b0;
        end
        for (genvar lane = 0; lane < WB_LANES; lane++) begin : wb_early_lanes
            if (WB_LANES == 2) begin : dedicated_2lane
                // dedicated_p6_2lane routes {early0, early1} to WB lane 0 and early2 (WB_LOAD) to WB lane 1.
                assign wb_early_lane_a[row][lane] = (lane == 0) ? (row_early_a[0] | row_early_a[1]) : row_early_a[2];
                assign wb_early_lane_b[row][lane] = (lane == 0) ? (row_early_b[0] | row_early_b[1]) : row_early_b[2];
            end else if (lane < WB_EARLY_SOURCES) begin : active_lane
                assign wb_early_lane_a[row][lane] = row_early_a[lane];
                assign wb_early_lane_b[row][lane] = row_early_b[lane];
            end else begin : inactive_lane
                assign wb_early_lane_a[row][lane] = 1'b0;
                assign wb_early_lane_b[row][lane] = 1'b0;
            end
        end
`ifndef Z86_HW_PATH
        // Simulation-only proof: narrow 7-bit CAM matches full 16-bit equality for every live non-zero source.
        // Evaluate narrow and full compares on the same inputs to avoid delta-cycle skew in 4-state xsim.
        always_comb if (NARROW_TAG_CAM && resident[row].valid) begin
            for (int lane = 0; lane < WB_LANES; lane++) begin
                if (wb_valid[lane] && wb_payload[lane].fault == 0 && (|wb_payload[lane].tag)) begin
                    if (!resident[row].a.ready && a_nz)
                        assert ((resident[row].a.tag[CAM_TAG_BITS-1:0] == wb_payload[lane].tag[CAM_TAG_BITS-1:0]) ==
                                (resident[row].a.tag == wb_payload[lane].tag))
                            else $fatal(1, "RS narrow CAM diverged from 16-bit WB A match");
                    if (!resident[row].b.ready && b_nz)
                        assert ((resident[row].b.tag[CAM_TAG_BITS-1:0] == wb_payload[lane].tag[CAM_TAG_BITS-1:0]) ==
                                (resident[row].b.tag == wb_payload[lane].tag))
                            else $fatal(1, "RS narrow CAM diverged from 16-bit WB B match");
                    if (!resident[row].f.ready && f_nz)
                        assert ((resident[row].f.tag[CAM_TAG_BITS-1:0] == wb_payload[lane].tag[CAM_TAG_BITS-1:0]) ==
                                (resident[row].f.tag == wb_payload[lane].tag))
                            else $fatal(1, "RS narrow CAM diverged from 16-bit WB F match");
                end
            end
            for (int src = 0; src < EARLY_SOURCES; src++) begin
                if (early_valid[src] && (EARLY_FAULT_FREE || early_payload[src].fault == 0) &&
                        (|early_payload[src].tag)) begin
                    if (!resident[row].a.ready && a_nz)
                        assert ((resident[row].a.tag[CAM_TAG_BITS-1:0] == early_payload[src].tag[CAM_TAG_BITS-1:0]) ==
                                (resident[row].a.tag == early_payload[src].tag))
                            else $fatal(1, "RS narrow CAM diverged from 16-bit early A match");
                    if (!resident[row].b.ready && b_nz)
                        assert ((resident[row].b.tag[CAM_TAG_BITS-1:0] == early_payload[src].tag[CAM_TAG_BITS-1:0]) ==
                                (resident[row].b.tag == early_payload[src].tag))
                            else $fatal(1, "RS narrow CAM diverged from 16-bit early B match");
                    if (!resident[row].f.ready && f_nz)
                        assert ((resident[row].f.tag[CAM_TAG_BITS-1:0] == early_payload[src].tag[CAM_TAG_BITS-1:0]) ==
                                (resident[row].f.tag == early_payload[src].tag))
                            else $fatal(1, "RS narrow CAM diverged from 16-bit early F match");
                end
            end
        end
`endif
    end
endmodule
