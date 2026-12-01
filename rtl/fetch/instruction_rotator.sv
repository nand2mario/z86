// The 16-byte rotator (C7 Fig. 7.6 stage 14, US5630083 Fig. 8): select the
// covering blocks once, then align a contiguous byte window so byte 0 is the
// next unconsumed instruction. Logical 16-byte chunks keep IP wrap distinct
// from physical/A20 wrap. Each chunk can straddle two physical blocks when
// CS base is not 16-byte aligned. The caller owns the block storage, so the
// window may start in either physical half of the 32-byte buffer.
module instruction_rotator
    import z86_pkg::*;
#(
    parameter int SLOTS = 4,
    parameter int BYTE_BITS = 8,
    parameter int WINDOW_BYTES = 16,
    parameter bit USE_PRE_RESOLVED = 1'b0,
    parameter bit ALL_LINES_FULL16 = 1'b0,
    parameter int SLOT_BITS = (SLOTS > 1) ? $clog2(SLOTS) : 1
) (
    input  logic [31:0]                           pc,
    input  logic [31:0]                           cs_base,
    input  logic                                  code32,
    input  logic                                  a20_enable,
    input  logic [SLOTS-1:0]                      buffer_valid,
    input  logic [31:0]                           buffer_address[SLOTS],
    input  logic [16 * BYTE_BITS - 1:0]           buffer_data[SLOTS],
    input  logic [4:0]                            buffer_count[SLOTS] = '{default: 5'd16},
    input  logic [3:0]                            pre_shift_amt = 4'd0,
    input  logic                                  pre_wrap16 = 1'b0,
    input  logic                                  pre_low_carry = 1'b0,
    input  logic [3:0]                            pre_hits = 4'd0,
    input  logic [4 * SLOT_BITS - 1:0]            pre_idxs = '0,
    output logic [WINDOW_BYTES * BYTE_BITS - 1:0] bytes_out,
    output logic [$clog2(WINDOW_BYTES + 1) - 1:0] available
);
    localparam int CHUNKS = WINDOW_BYTES / 16 + 1;
    localparam int BUFFER_BYTES = CHUNKS * 16;
    logic [BUFFER_BYTES * BYTE_BITS - 1:0] logical_data, aligned_data;
    logic [BUFFER_BYTES - 1:0] logical_valid, aligned_valid;
    logic [WINDOW_BYTES - 1:0] prefix_valid;

    // 14: select up to two covering physical blocks into a 32-byte window and
    // perform a single barrel shift by `linear_head[3:0]`, preserving unaligned
    // `cs_base` and 16-bit 64K IP-wrap semantics in one rotator stage.
    logic [31:0] linear_head;
    logic [3:0]  shift_amt;
    logic        hit_h0, hit_h1, hit_w0, hit_w1;
    logic        wrap16, low_carry;
    logic [32 * BYTE_BITS - 1:0] combined_data;
    logic [31:0] combined_valid;

    // 14: resolve the 4 covering block slot indices first (or consume pre-resolved
    // indices from IFBR parallel PC matchers when `USE_PRE_RESOLVED=1`), select
    // per-byte slot indices for 16-bit wrap, and perform only TWO 3:1 data muxes.
    always_comb begin : select_blocks
        logic [31:0] addr_h0, addr_h1, addr_w0, addr_w1;
        logic [SLOT_BITS-1:0] idx_h0, idx_h1, idx_w0, idx_w1;
        logic [15:0] row_mask[SLOTS];
        logic [16 * BYTE_BITS - 1:0] lo_data, hi_data;
        logic [15:0] lo_val, hi_val;
        logic [4:0] low_sum;

        linear_head = 32'd0;
        addr_h0 = 32'd0; addr_h1 = 32'd0;
        addr_w0 = 32'd0; addr_w1 = 32'd0;
        low_sum = 5'd0;
        for (int row = 0; row < SLOTS; row++)
            row_mask[row] = ALL_LINES_FULL16 ? 16'hffff : (16'hffff >> (5'd16 - buffer_count[row]));

        if (USE_PRE_RESOLVED) begin
            shift_amt = pre_shift_amt;
            wrap16    = pre_wrap16;
            low_carry = pre_low_carry;
            hit_h0    = pre_hits[0];
            hit_h1    = pre_hits[1];
            hit_w0    = pre_hits[2];
            hit_w1    = pre_hits[3];
            idx_h0    = pre_idxs[0 * SLOT_BITS +: SLOT_BITS];
            idx_h1    = pre_idxs[1 * SLOT_BITS +: SLOT_BITS];
            idx_w0    = pre_idxs[2 * SLOT_BITS +: SLOT_BITS];
            idx_w1    = pre_idxs[3 * SLOT_BITS +: SLOT_BITS];
        end else begin
            linear_head = cs_base + (code32 ? pc : {16'd0, pc[15:0]});
            shift_amt   = linear_head[3:0];
            low_sum     = {1'b0, cs_base[3:0]} + {1'b0, pc[3:0]};
            low_carry   = low_sum[4];
            wrap16      = !code32 && (pc[15:4] == 12'hfff);

            addr_h0 = a20({linear_head[31:4], 4'b0000}, a20_enable);
            addr_h1 = a20({linear_head[31:4] + 28'd1, 4'b0000}, a20_enable);
            addr_w0 = a20({cs_base[31:4], 4'b0000}, a20_enable);
            addr_w1 = a20({cs_base[31:4] + 28'd1, 4'b0000}, a20_enable);

            hit_h0 = 1'b0; idx_h0 = '0;
            hit_h1 = 1'b0; idx_h1 = '0;
            hit_w0 = 1'b0; idx_w0 = '0;
            hit_w1 = 1'b0; idx_w1 = '0;
            for (int row = 0; row < SLOTS; row++) begin
                if (buffer_valid[row]) begin
                    if (buffer_address[row][31:4] == addr_h0[31:4]) begin
                        hit_h0 = 1'b1; idx_h0 = SLOT_BITS'(row);
                    end
                    if (buffer_address[row][31:4] == addr_h1[31:4]) begin
                        hit_h1 = 1'b1; idx_h1 = SLOT_BITS'(row);
                    end
                    if (buffer_address[row][31:4] == addr_w0[31:4]) begin
                        hit_w0 = 1'b1; idx_w0 = SLOT_BITS'(row);
                    end
                    if (buffer_address[row][31:4] == addr_w1[31:4]) begin
                        hit_w1 = 1'b1; idx_w1 = SLOT_BITS'(row);
                    end
                end
            end
        end

        for (int b = 0; b < 16; b++) begin
            logic                 lo_hit_b, hi_hit_b, ge_base;
            logic [SLOT_BITS-1:0] lo_idx_b, hi_idx_b;
            ge_base  = (4'(b) >= cs_base[3:0]);
            lo_hit_b = (wrap16 && low_carry && ge_base) ? hit_w0 : hit_h0;
            lo_idx_b = (wrap16 && low_carry && ge_base) ? idx_w0 : idx_h0;
            hi_hit_b = (wrap16 && low_carry) ? hit_w1 : ((wrap16 && ge_base) ? hit_w0 : hit_h1);
            hi_idx_b = (wrap16 && low_carry) ? idx_w1 : ((wrap16 && ge_base) ? idx_w0 : idx_h1);
            lo_val[b] = lo_hit_b && row_mask[lo_idx_b][b];
            hi_val[b] = hi_hit_b && row_mask[hi_idx_b][b];
            lo_data[b * BYTE_BITS +: BYTE_BITS] = buffer_data[lo_idx_b][b * BYTE_BITS +: BYTE_BITS];
            hi_data[b * BYTE_BITS +: BYTE_BITS] = buffer_data[hi_idx_b][b * BYTE_BITS +: BYTE_BITS];
        end

        combined_data  = {hi_data, lo_data};
        combined_valid = {hi_val, lo_val};
    end
    assign logical_data  = combined_data;
    assign logical_valid = combined_valid;
    assign aligned_data  = combined_data >> (shift_amt * BYTE_BITS);
    if (ALL_LINES_FULL16 && WINDOW_BYTES == 16) begin : fast_full16_avail
        // 14: when every valid ISB line has full 16-byte count, compute `available`
        // directly from the 4 block-hit bits and 4-bit shift/PC remainders in 2 LUTs
        // instead of an 8-LUT 32b valid barrel-shift + 16b prefix AND + thermometer chain.
        assign aligned_valid = '0;
        always_comb begin : compute_full16_available
            logic [4:0] rem_shift, rem_pc;
            rem_shift = 5'd16 - {1'b0, shift_amt};
            rem_pc    = 5'd16 - {1'b0, pc[3:0]};
            if (!hit_h0) begin
                available = 5'd0;
            end else if (!wrap16) begin
                available = hit_h1 ? 5'd16 : rem_shift;
            end else if (!low_carry) begin
                if ((cs_base[3:0] != 4'd0) && !hit_h1)
                    available = rem_shift;
                else if (!hit_w0)
                    available = rem_pc;
                else
                    available = 5'd16;
            end else begin
                if (!hit_w0)
                    available = rem_pc;
                else if (!hit_w1)
                    available = rem_shift;
                else
                    available = 5'd16;
            end
        end
        for (genvar byte_index = 0; byte_index < WINDOW_BYTES; byte_index++) begin : output_bytes_full16
            assign prefix_valid[byte_index] = (5'(byte_index) < available);
            assign bytes_out[byte_index * BYTE_BITS +: BYTE_BITS] = prefix_valid[byte_index] ?
                aligned_data[byte_index * BYTE_BITS +: BYTE_BITS] : '0;
        end
    end else begin : generic_valid_avail
        assign aligned_valid = combined_valid >> shift_amt;
        for (genvar byte_index = 0; byte_index < WINDOW_BYTES; byte_index++) begin : output_bytes
            assign prefix_valid[byte_index] = &aligned_valid[byte_index:0];
            assign bytes_out[byte_index * BYTE_BITS +: BYTE_BITS] = prefix_valid[byte_index] ?
                aligned_data[byte_index * BYTE_BITS +: BYTE_BITS] : '0;
        end
        if (WINDOW_BYTES == 16) begin : fast_thermometer_count
            // 14: `prefix_valid[15:0]` is a monotonic thermometer mask (`p[0] >= ... >= p[15]`),
            // so its contiguous count decodes in 2 LUT levels instead of a 16-stage priority chain.
            always_comb begin : count_thermometer
                logic [15:0] p;
                logic [7:0] odd_edges;
                p = prefix_valid;
                for (int k = 0; k < 8; k++) odd_edges[k] = p[2*k] ^ p[2*k + 1];
                available[4] = p[15];
                available[3] = !p[15] && p[7];
                available[2] = !p[15] && (p[7] ? p[11] : p[3]);
                available[1] = !p[15] && (p[7] ? (p[11] ? p[13] : p[9]) : (p[3] ? p[5] : p[1]));
                available[0] = (|odd_edges[3:0]) || (|odd_edges[7:4]);
            end
        end else begin : generic_count
            // 14: generic contiguous byte count for non-16-byte parameterizations.
            always_comb begin : count_contiguous
                available = 0;
                for (int byte_index = 0; byte_index < WINDOW_BYTES; byte_index++)
                    if (prefix_valid[byte_index]) available = $clog2(WINDOW_BYTES + 1)'(byte_index + 1);
            end
        end
    end
endmodule
