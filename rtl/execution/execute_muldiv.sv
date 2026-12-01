// Integer mul/div execution unit and request-owned 64-bit packet formatting.
// Shen & Lipasti §7.4.1 / Fig. 7.14; US5574942 Fig. 3: independent
// multi-cycle unit behind an EU port. Dead responses drain by full ROB
// identity without consuming the writeback lane.
//
// Pipelined 4-DSP48E2 integer multiplier (`U_MUL`, 1/clk throughput, 3-cycle
// dependent latency via MREG -> combinational 64-bit sum -> WB Stage 83L) runs
// decoupled from the iterative `U_DIV` divider (`muldiv #(.ENABLE_MUL(0))`).
module execute_muldiv
    import z86_pkg::*;
(
    input  logic               clk,
    input  logic               reset_n,
    input  logic               execute_valid,
    input  execution_payload_t payload,
    output logic               execute_ready,
    output logic               request_valid,
    output logic               arithmetic_ready,
    output logic               response_valid,
    output uop_tag_t           response_tag,
    input  logic               response_live,
    input  logic               grant,
    output writeback_t         candidate,
    output logic               early_wake_valid,
    output uop_tag_t           early_wake_tag,
    output logic               drained
);
    logic is_mul, is_div, div_req_valid, div_req_ready, div_resp_valid;
    logic div_resp_ready, div_fault, div_overflow;
    logic out_ready, mul_pipe_en, mul_req_valid;
    logic [1:0] request_size, div_size_q;
    logic [31:0] upper, div_lo, div_hi;
    uop_tag_t div_resp_tag;
    logic div_signed_q;
    logic [4:0] div_mode_q;
    logic [5:0] div_mask_q;

    // 1-stage pipelined 4x17x17 DSP48E2 multiplier (M1 MREG -> comb sum -> WB).
    logic        m1_valid_q;
    uop_tag_t    m1_tag_q;
    logic [1:0]  m1_size_q;
    logic        m1_signed_q;
    logic [4:0]  m1_mode_q;
    logic [5:0]  m1_mask_q;
    (* use_dsp = "yes" *) logic signed [33:0] m1_p0_q, m1_p1_q, m1_p2_q, m1_p3_q;

    assign is_mul = (payload.u.kind == U_MUL);
    assign is_div = (payload.u.kind == U_DIV);
    assign out_ready = !response_live || grant;
    assign div_resp_ready = out_ready;
    assign mul_pipe_en = !m1_valid_q || (!div_resp_valid && out_ready);

    assign arithmetic_ready = div_req_ready;
    assign drained = div_req_ready && !div_resp_valid && !m1_valid_q;
    // 33: 1-cycle-early speculative wakeup for pipelined 1-stage U_MUL (pure registered inputs).
    assign early_wake_valid = execute_valid && is_mul;
    assign early_wake_tag   = payload.tag;

    // 33: gate mul/div acceptance independently (pipelined U_MUL vs iterative U_DIV).
    always_comb begin
        if (is_div)      execute_ready = div_req_ready;
        else if (is_mul) execute_ready = mul_pipe_en;
        else             execute_ready = 1'b1;
    end

    assign request_valid = execute_valid && execute_ready && (is_mul || is_div);
    assign div_req_valid = execute_valid && div_req_ready && is_div;
    assign mul_req_valid = execute_valid && mul_pipe_en && is_mul;
    assign request_size = is_mul && md_mode(payload.u.op) == MUL_WIDE ? 2'd0 : payload.u.size;
    assign upper = is_div && md_mode(payload.u.op) == DIV_PACKET ?
        (payload.u.size == 0 ? {24'd0, payload.a[15:8]} :
         payload.u.size == 1 ? {16'd0, payload.a[31:16]} : payload.a[63:32]) :
        is_div && md_mode(payload.u.op) == DIV_BYTE ? {24'd0, payload.a[15:8]} : 32'd0;

    muldiv #(.ENABLE_MUL(1'b0)) arithmetic (
        .clk,
        .reset_n,
        .req_valid(div_req_valid),
        .req_ready(div_req_ready),
        .divide(1'b1),
        .is_signed(payload.u.op[1]),
        .size(request_size),
        .a(payload.a[31:0]),
        .b(payload.b[31:0]),
        .upper,
        .tag(payload.tag),
        .resp_valid(div_resp_valid),
        .resp_ready(div_resp_ready),
        .lo(div_lo),
        .hi(div_hi),
        .resp_tag(div_resp_tag),
        .fault(div_fault),
        .overflow(div_overflow)
    );

    // 33: capture divider request metadata across iterative DIV7 execution.
    always_ff @(posedge clk) begin : div_meta_reg
        if (!reset_n) begin
            div_signed_q <= 1'b0;
            div_size_q   <= 2'd0;
            div_mode_q   <= 5'd0;
            div_mask_q   <= 6'd0;
        end else if (div_req_valid) begin
            div_signed_q <= payload.u.op[1];
            div_size_q   <= request_size;
            div_mode_q   <= md_mode(payload.u.op);
            div_mask_q   <= payload.u.mask;
        end
    end

    // 33 (M1): 4 parallel 17x17 signed DSP48E2 partial products, 1/clk pipelined.
    logic signed [16:0] mul_alo_s, mul_blo_s, mul_ahi_s, mul_bhi_s;
    logic signed [33:0] mul_p0_d, mul_p1_d, mul_p2_d, mul_p3_d;
    always_comb begin : mul_stage1_prep
        logic [31:0] a32, b32;
        logic sgn;
        a32 = payload.a[31:0];
        b32 = payload.b[31:0];
        sgn = payload.u.op[1];
        mul_alo_s = (request_size == 2'd0) ? (sgn ? {{9{a32[7]}}, a32[7:0]} : {9'd0, a32[7:0]}) :
                    (request_size == 2'd1) ? (sgn ? {a32[15], a32[15:0]} : {1'b0, a32[15:0]}) :
                                             {1'b0, a32[15:0]};
        mul_blo_s = (request_size == 2'd0) ? (sgn ? {{9{b32[7]}}, b32[7:0]} : {9'd0, b32[7:0]}) :
                    (request_size == 2'd1) ? (sgn ? {b32[15], b32[15:0]} : {1'b0, b32[15:0]}) :
                                             {1'b0, b32[15:0]};
        mul_ahi_s = sgn ? {a32[31], a32[31:16]} : {1'b0, a32[31:16]};
        mul_bhi_s = sgn ? {b32[31], b32[31:16]} : {1'b0, b32[31:16]};
        mul_p0_d  = mul_alo_s * mul_blo_s;
        mul_p1_d  = mul_alo_s * mul_bhi_s;
        mul_p2_d  = mul_ahi_s * mul_blo_s;
        mul_p3_d  = mul_ahi_s * mul_bhi_s;
    end

    // 33 -> 82: register DSP48E2 MREG partial products and multiply metadata.
    always_ff @(posedge clk) begin : mul_stage1_reg
        if (!reset_n) begin
            m1_valid_q  <= 1'b0;
            m1_tag_q    <= '0;
            m1_size_q   <= 2'd0;
            m1_signed_q <= 1'b0;
            m1_mode_q   <= 5'd0;
            m1_mask_q   <= 6'd0;
            m1_p0_q     <= 34'sd0;
            m1_p1_q     <= 34'sd0;
            m1_p2_q     <= 34'sd0;
            m1_p3_q     <= 34'sd0;
        end else if (mul_pipe_en) begin
            m1_valid_q <= mul_req_valid;
            if (mul_req_valid) begin
                m1_tag_q    <= payload.tag;
                m1_size_q   <= request_size;
                m1_signed_q <= payload.u.op[1];
                m1_mode_q   <= md_mode(payload.u.op);
                m1_mask_q   <= payload.u.mask;
                m1_p0_q     <= mul_p0_d;
                m1_p1_q     <= mul_p1_d;
                m1_p2_q     <= mul_p2_d;
                m1_p3_q     <= mul_p3_d;
            end
        end
    end

    // 82/83: sum DSP48E2 partial products and arbitrate divider > multiplier onto WB.
    assign response_valid = div_resp_valid || m1_valid_q;
    assign response_tag   = div_resp_valid ? div_resp_tag : m1_tag_q;

    always_comb begin : muldiv_wb_format
        logic [63:0] mul_acc;
        logic [31:0] mul_lo, mul_hi;
        logic        mul_ovf;
        mul_acc = {32'd0, m1_p0_q[31:0]} +
                  {{14{m1_p1_q[33]}}, m1_p1_q, 16'b0} +
                  {{14{m1_p2_q[33]}}, m1_p2_q, 16'b0} +
                  {m1_p3_q[31:0], 32'b0};
        case (m1_size_q)
            2'd0: begin
                mul_lo = {24'd0, m1_p0_q[7:0]};
                mul_hi = {24'd0, m1_p0_q[15:8]};
            end
            2'd1: begin
                mul_lo = {16'd0, m1_p0_q[15:0]};
                mul_hi = {16'd0, m1_p0_q[31:16]};
            end
            default: begin
                mul_lo = mul_acc[31:0];
                mul_hi = mul_acc[63:32];
            end
        endcase
        mul_ovf = mul_hi != (m1_signed_q && mul_lo[m1_size_q == 2'd0 ? 7 : m1_size_q == 2'd1 ? 15 : 31] ?
                             sizemask(m1_size_q) : 32'd0);

        candidate = '0;
        if (div_resp_valid) begin
            candidate.tag = div_resp_tag;
            if (div_mode_q == DIV_PACKET) begin
                candidate.data = {div_hi, div_lo};
                candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
            end else if (div_mode_q == DIV_PACKED) begin
                candidate.data = {48'd0, div_hi[7:0], div_lo[7:0]};
            end else begin
                candidate.data = {32'd0, div_lo};
            end
            candidate.flags = div_overflow ? 32'h801 : 32'd0;
            candidate.flag_mask = div_mask_q;
            candidate.fault = div_fault ? 8'd1 : 8'd0;
        end else begin
            candidate.tag = m1_tag_q;
            if (m1_mode_q == MUL_PACKET) begin
                case (m1_size_q)
                    2'd0: candidate.data = m1_signed_q ? {{48{mul_hi[7]}}, mul_hi[7:0], mul_lo[7:0]} :
                                                         {48'd0, mul_hi[7:0], mul_lo[7:0]};
                    2'd1: candidate.data = m1_signed_q ? {{32{mul_hi[15]}}, mul_hi[15:0], mul_lo[15:0]} :
                                                         {32'd0, mul_hi[15:0], mul_lo[15:0]};
                    default: candidate.data = {mul_hi, mul_lo};
                endcase
                candidate.local_flags = '{value: mul_ovf ? 6'h21 : 6'h00, valid: 6'h21};
            end else if (m1_mode_q == MUL_WIDE) begin
                candidate.data = {48'd0, mul_hi[7:0], mul_lo[7:0]};
            end else begin
                candidate.data = {32'd0, mul_lo};
            end
            candidate.flags = mul_ovf ? 32'h801 : 32'd0;
            candidate.flag_mask = m1_mask_q;
            candidate.fault = 8'd0;
        end
    end
endmodule
