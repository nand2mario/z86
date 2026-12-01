// ROB committed non-renamed state, stage 93.
// Shen & Lipasti §7.5.1.1 separates ROB-renamed results from serialized state
// that only retirement changes. This owner publishes z86's non-renamed state
// at an instruction boundary: CR0 (staged privately until the macro
// publishes), the interrupt and debug shadows, the BTB invalidation after a CS
// change, and the segment unit's legacy far-branch publication. It is beside
// US5721855 Fig. 16's blocks, not one of them; the RRF 137 holds renamed
// architectural registers.
// Registers follow retire_commit's edge qualifiers in the original order.
module committed_state
    import z86_pkg::*;
(
    input  logic                clk,
    input  logic                reset_n,
    input  logic                init_valid,
    input  logic [31:0]         init_cr0,

    // Retiring µops and edge qualifiers from retirement control 1620.
    input  retirement_payload_t payload0,
    input  retirement_payload_t payload1,
    input  retirement_payload_t payload2 = '0,
    input  retirement_payload_t last_payload,
    input  macro_descriptor_t   context_macro,
    input  logic                accept0,
    input  logic                accept1,
    input  logic                accept2 = 1'b0,
    input  logic                same_macro1 = 1'b0,
    input  logic                same_macro2 = 1'b0,
    input  logic                pair_macro,
    input  logic                retire_accept,
    input  logic                retire_publish,
    input  logic                context_start,
    input  logic                discard,
    input  logic                native_event_seed,
    input  logic [31:0]         native_event_saved_ip,
    input  logic [31:0]         committed_ip,
    input  logic [31:0]         segment_cs_base,

    // Segment unit and far-branch owner (simulation checks).
    input  logic                segment_prepared,
    input  logic                segment_owned,
    input  uop_tag_t            segment_prepared_tag,
    input  uop_tag_t            segment_prepared_macro,
    input  logic                segment_code_changed,
    input  logic                far_branch_valid,
    input  uop_tag_t            far_branch_tag,
    input  logic                cr0_write_valid,
    input  logic [31:0]         cr0_write_data,

    output logic [31:0]         cr0,
    output logic [31:0]         active_cr0,
    output logic                interrupt_shadow,
    output logic                debug_shadow,
    output logic                debug_shadow_requested,
    output logic                debug_shadow_result,
    output logic                btb_clear,
    output logic                segment_legacy_valid,
    output uop_tag_t            segment_legacy_tag,
    output uop_tag_t            segment_legacy_macro,
    output logic                checkpoint_publish,
    output logic                checkpoint_publish_raw,
    output uop_tag_t            checkpoint_publish_tag,
    output logic                atomic_store_publish,
    output uop_tag_t            atomic_store_tag,
    output logic                task_commit_edge,
    output logic                post_e7_edge,
    output logic [31:0]         post_e7_eip,
    output logic                sig_e7_retired,
    output control_protocol_t   control_protocol
);
    logic [31:0] private_cr0, cr0_d, private_cr0_d;
    (* max_fanout = 32 *) logic [31:0] active_cr0_q;
    logic cr0_written, cr0_written_d, shadow_requested, shadow_result, segment_result;
    logic task_commit_hit, post_e7_hit, atomic_store_hit;
    uop_tag_t task_commit_tag, post_e7_tag;
    logic [31:0] post_e7_eip_d;
    control_protocol_t protocol_q, protocol_d;
    retire_t u0;

    logic unused_context_start;
    assign unused_context_start = context_start;
    assign u0 = payload0.u;
    assign segment_result = accept0 && is_segment_update(u0.kind, u0.op);
    assign segment_legacy_valid = accept0 && u0.kind == U_BR && u0.op inside {BR_FAR, BR_IRET, BR_INTERRUPT};
    assign segment_legacy_tag = payload0.tag;
    assign segment_legacy_macro = payload0.macrotag;
    assign shadow_result = accept0 && ((u0.kind == U_SEG && u0.op == SEG_SS_SHADOW) ||
        (u0.kind == U_FLAGS && u0.op == FLAGS_STAGE_IRQ && payload0.irq_shadow) ||
        (u0.kind == U_SYSTEM && u0.op == SYSTEM_WRITE_CREG && payload0.irq_shadow));
    assign debug_shadow_result = accept0 && ((u0.kind == U_SEG && u0.op == SEG_SS_SHADOW) ||
        (u0.kind == U_SYSTEM && u0.op == SYSTEM_WRITE_CREG && payload0.irq_shadow && payload0.data[3:0] == 4'd8));
    assign active_cr0 = active_cr0_q;
    assign control_protocol = protocol_q;
    assign task_commit_edge = retire_accept && !retire_publish && task_commit_hit;
    assign post_e7_edge = retire_accept && !retire_publish && post_e7_hit;
    assign post_e7_eip = post_e7_eip_d;
    assign sig_e7_retired = retire_accept && post_e7_hit;
    assign checkpoint_publish_raw = task_commit_hit || post_e7_hit || protocol_q.task_committed;
    assign checkpoint_publish = retire_accept && !retire_publish && checkpoint_publish_raw;
    assign checkpoint_publish_tag = post_e7_hit ? post_e7_tag :
        task_commit_hit ? task_commit_tag : last_payload.tag;
    assign atomic_store_publish = retire_accept && !retire_publish && atomic_store_hit;

    // 93: evaluate checkpoint/atomic hit predicates in parallel across the three
    // retirement lanes using only a 1-bit task-open carry instead of chaining
    // 32-bit `protocol_d.reg37_value` through `next_control_protocol`.
    // Keep lane_en off accept0/inst_bp_fault (consumers qualify with retire_accept).
    always_comb begin : fast_checkpoint_hits
        logic [2:0] lane_en, l_reg37_wr, l_reg37_open, l_bit_r37_clr20, l_post_e7, l_atomic, l_clears_r37;
        logic open0, open1, open2;
        logic [2:0] l_task_hit;
        retirement_payload_t pl[3];
        pl[0] = payload0;
        pl[1] = payload1;
        pl[2] = payload2;
        lane_en[0] = 1'b1;
        lane_en[1] = same_macro1;
        lane_en[2] = same_macro2;
        for (int i = 0; i < 3; i++) begin
            logic r37_open_i, data_b20_i, r37_magic_i, cp_v_i;
            logic [1:0] cp_sz_i;
            r37_open_i  = (pl[i].data[15:2] == 14'h0003) && pl[i].data[20];
            data_b20_i  = pl[i].data[20];
            r37_magic_i = (pl[i].data[31:0] inside {32'h8000_0005, 32'h8004_0004, 32'ha000_0004, 32'hb000_0004});
            cp_v_i      = pl[i].count_packet.valid;
            cp_sz_i     = pl[i].count_packet.size;
            l_reg37_wr[i]      = lane_en[i] && (pl[i].u.dest == REG_37);
            l_reg37_open[i]    = r37_open_i;
            l_bit_r37_clr20[i] = lane_en[i] && (pl[i].u.kind == U_BIT) &&
                (pl[i].u.dest == REG_37) && !data_b20_i;
            l_post_e7[i]       = lane_en[i] && (pl[i].u.kind == U_SYSTEM) &&
                (pl[i].u.op == SYSTEM_SIGEVENT) && cp_v_i && (cp_sz_i == 2'd1);
            l_atomic[i]        = lane_en[i] && (pl[i].u.kind == U_STA) &&
                (pl[i].u.op == MEM_ATOMIC) && pl[i].u.lane.high8;
            l_clears_r37[i]    = lane_en[i] && (
                (pl[i].u.kind == U_MOV && pl[i].u.op == MOV_CONTROL_REG37 && r37_magic_i) ||
                (pl[i].u.kind == U_SYSTEM && pl[i].u.op == SYSTEM_SIGEVENT &&
                 cp_v_i && !(cp_sz_i inside {2'd1, 2'd2})));
        end
        // Mirror protocol_d.reg37_value resets on REG37 open and non-size-1/2 SIGEVENT.
        open0 = (protocol_q.reg37_value[15:2] == 14'h0003) && protocol_q.reg37_value[20];
        open1 = l_reg37_wr[0] ? l_reg37_open[0] : (l_clears_r37[0] ? 1'b0 : open0);
        open2 = l_reg37_wr[1] ? l_reg37_open[1] : (l_clears_r37[1] ? 1'b0 : open1);
        l_task_hit = l_bit_r37_clr20 & {open2, open1, open0};
        task_commit_hit  = |l_task_hit;
        task_commit_tag  = l_task_hit[2] ? payload2.tag : l_task_hit[1] ? payload1.tag : payload0.tag;
        post_e7_hit      = |l_post_e7;
        post_e7_tag      = l_post_e7[2] ? payload2.tag : l_post_e7[1] ? payload1.tag : payload0.tag;
        post_e7_eip_d    = l_post_e7[2] ? payload2.data[31:0] :
                           l_post_e7[1] ? payload1.data[31:0] :
                           l_post_e7[0] ? payload0.data[31:0] : 32'd0;
        atomic_store_hit = |l_atomic;
        atomic_store_tag = l_atomic[2] ? payload2.tag : l_atomic[1] ? payload1.tag : payload0.tag;
    end

    // 93: advance producer-tracked REG.37, CRBUS event/return, task commit and #231 completion state
    // (pruning simulation-only protocol assertion fields in hardware synthesis).
    always_comb begin : next_control_protocol
        protocol_d = protocol_q;
        for (int lane = 0; lane < 3; lane++) begin
            retirement_payload_t p;
            retire_t u;
            logic lane_valid;
            p = lane == 0 ? payload0 : lane == 1 ? payload1 : payload2;
            u = p.u;
            lane_valid = lane == 0 ? accept0 :
                lane == 1 ? ((RETIRE_LANES >= 2) && accept1 && (same_macro1 || !pair_macro)) :
                ((RETIRE_LANES >= 3) && accept2 && same_macro2);
            if (lane_valid) begin
                if (u.kind == U_MOV && u.op == MOV_CONTROL_REG37) begin
                    if (p.data[31:0] inside {32'h8000_0005, 32'h8004_0004, 32'ha000_0004, 32'hb000_0004}) begin
                        protocol_d = '0;
                        protocol_d.reg37_phase = REG37_OPEN;
                        protocol_d.reg37_input = p.data[31:0];
`ifndef SYNTHESIS
                        protocol_d.expected_saved_ip = (p.data[31:0] == 32'ha000_0004) ?
                            (committed_ip + 32'(context_macro.length)) : committed_ip;
`endif
                    end else if (u.lane.size == 2'd2 && p.data[31:0] == 32'h0000_00ff &&
                                 protocol_d.reg37_phase == REG37_OPEN) begin
                        protocol_d.reg37_phase = REG37_CLOSED;
                    end
                end else if (u.kind == U_BIT && u.dest == REG_37) begin
                    if (protocol_d.reg37_phase == REG37_OPEN)
                        protocol_d.reg37_bit30 = 1'b1;
                    if (protocol_d.reg37_value[15:2] == 14'h0003 &&
                        protocol_d.reg37_value[20] && !p.data[20]) begin
                        protocol_d.task_committed = 1'b1;
                    end
`ifndef SYNTHESIS
                end else if (u.kind == U_MOV && u.op == MOV_EVENT_RETURN_IP) begin
                    protocol_d.event_return_recorded = 1'b1;
                end else if (u.kind == U_SYSTEM && u.op == SYSTEM_COMMAND_CREG) begin
                    protocol_d.event_alt_requested = 1'b1;
                end else if (u.kind == U_SYSTEM && u.op == SYSTEM_WRITE_CREG && p.count_packet.valid) begin
                    if (p.data[31:0] == 32'd32) protocol_d.fault_entry_requested = 1'b1;
                    else if (p.data[31:0] == 32'd1) protocol_d.event_completion_requested = 1'b1;
                    else if (p.data[31:0] == 32'd4) protocol_d.iret_entry_requested = 1'b1;
                end else if (u.kind == U_SEG) begin
                    if (u.op == SEG_WRITE_SELECTOR) begin
                        protocol_d.cs_selector_ready = 1'b1;
                        protocol_d.working_cs_ready = 1'b0;
                        protocol_d.cs_base_ready = 1'b0;
                        protocol_d.cs_checked = 1'b0;
                        protocol_d.far_ip_ready = 1'b0;
                        protocol_d.cs_copied_r4 = 1'b0;
                    end else if (u.op == SEG_BUILD && p.count_packet.valid &&
                                 p.count_packet.count[3:0] == LSEG_CS) begin
                        protocol_d.working_cs_ready = 1'b1;
                    end else if (u.op == SEG_SYNC_CS_BASE) begin
                        protocol_d.cs_base_ready = 1'b1;
                    end else if (u.op == SEG_MOVE) begin
                        if (p.data[7:0] == {LSEG_CS, LSEG_4}) protocol_d.cs_copied_r4 = 1'b1;
                        if (p.data[7:0] == {LSEG_SS, LSEG_5}) protocol_d.ss_copied_r5 = 1'b1;
                    end
                end else if (u.kind == U_CHECK_ADDR && u.op == 5'd1 && protocol_d.reg37_phase != REG37_IDLE) begin
                    protocol_d.cs_checked = 1'b1;
                    protocol_d.far_target = p.data[31:0] - segment_cs_base;
                end else if (u.kind == U_SYSTEM && u.op == SYSTEM_SET_NEXT_IP &&
                             protocol_d.reg37_phase != REG37_IDLE) begin
                    protocol_d.far_ip_ready = 1'b1;
                end else if (u.kind == U_STA && u.op == 5'd0 && protocol_d.reg37_phase == REG37_OPEN &&
                             (protocol_d.reg37_input inside {32'ha000_0004, 32'hb000_0004})) begin
                    protocol_d.event_frame_stores = protocol_d.event_frame_stores == 2'd3 ?
                        2'd3 : (protocol_d.event_frame_stores + 2'd1);
`endif
                end else if (u.kind == U_STA && u.op == MEM_ATOMIC && u.lane.high8) begin
                    // Handled in fast_checkpoint_hits.
                end else if (u.kind == U_SYSTEM && u.op == SYSTEM_SIGEVENT && p.count_packet.valid) begin
                    if (p.count_packet.size == 2'd2) begin
                        protocol_d.incoming_task_eip = p.data[31:0];
                    end else if (p.count_packet.size == 2'd1) begin
                        automatic logic keep_task_commit;
                        automatic logic [31:0] keep_task_eip, keep_reg37;
                        keep_task_commit = protocol_d.task_committed;
                        keep_task_eip = protocol_d.incoming_task_eip;
                        keep_reg37 = protocol_d.reg37_value;
                        protocol_d = '0;
                        protocol_d.task_committed = keep_task_commit;
                        protocol_d.post_e7_committed = 1'b1;
                        protocol_d.incoming_task_eip = keep_task_eip;
                        protocol_d.reg37_value = keep_reg37;
                    end else begin
                        protocol_d = '0;
                    end
                end
                if (u.dest == REG_37) begin
                    protocol_d.reg37_value = p.data[31:0];
                end
`ifndef SYNTHESIS
                if (u.dest == REG_MACRO_LEN) begin
                    protocol_d.macro_len_written = 1'b1;
                    protocol_d.macro_len_packet = p.data;
                end
`endif
            end
        end
    end

    // 93: compute next committed/staged CR0 so `active_cr0_q` registers directly without a read mux.
    always_comb begin : next_cr0_state
        cr0_d         = cr0;
        private_cr0_d = private_cr0;
        cr0_written_d = cr0_written;
        if (discard)
            cr0_written_d = 1'b0;
        if (cr0_write_valid && !discard) begin
            private_cr0_d = cr0_write_data;
            cr0_written_d = 1'b1;
        end
        if (retire_accept) begin
            if (u0.kind == U_SYSTEM && u0.op == SYSTEM_STAGE_CR0) begin
                private_cr0_d = payload0.data[31:0];
                cr0_written_d = 1'b1;
            end
            if (retire_publish) begin
                if (last_payload.u.kind == U_SYSTEM && last_payload.u.op == SYSTEM_STAGE_CR0)
                    cr0_d = last_payload.data[31:0];
                else if (cr0_write_valid)
                    cr0_d = cr0_write_data;
                else if (cr0_written)
                    cr0_d = private_cr0;
                cr0_written_d = 1'b0;
            end else if (task_commit_hit || post_e7_hit || protocol_q.task_committed) begin
                if (cr0_write_valid) begin
                    cr0_d         = cr0_write_data;
                    cr0_written_d = 1'b0;
                end else if (cr0_written) begin
                    cr0_d         = private_cr0;
                    cr0_written_d = 1'b0;
                end
            end
        end
    end

    // 93: stage CR0, shadows and control protocol per instruction; publish at its boundary.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            cr0 <= init_valid ? init_cr0 : 32'h60000010;
            private_cr0 <= 0;
            cr0_written <= 0;
            active_cr0_q <= init_valid ? init_cr0 : 32'h60000010;
            interrupt_shadow <= 0;
            shadow_requested <= 0;
            debug_shadow <= 0;
            debug_shadow_requested <= 0;
            btb_clear <= 1;
            protocol_q <= '0;
        end else begin
            assert (active_cr0_q == (cr0_written ? private_cr0 : cr0))
                else $fatal(1, "Registered active_cr0_q diverged from staged/committed CR0");
            btb_clear <= 0;
            cr0 <= cr0_d;
            private_cr0 <= private_cr0_d;
            cr0_written <= cr0_written_d;
            active_cr0_q <= cr0_written_d ? private_cr0_d : cr0_d;
            if (discard) begin
                protocol_q <= '0;
                shadow_requested <= 0;
                debug_shadow_requested <= 0;
            end else if (native_event_seed) begin
                protocol_q <= '0;
                protocol_q.reg37_phase <= REG37_OPEN;
                protocol_q.reg37_input <= 32'hb000_0004;
                protocol_q.reg37_value <= 32'hb000_0004;
                protocol_q.expected_saved_ip <= native_event_saved_ip;
            end
            if (retire_accept) begin
                protocol_q <= retire_publish ? '0 : protocol_d;
                if (shadow_result) shadow_requested <= 1;
                if (debug_shadow_result) debug_shadow_requested <= 1;
                if (segment_result) begin
                    assert ((segment_owned || segment_prepared) && segment_prepared_tag >= payload0.tag &&
                            segment_prepared_macro == context_macro.tag)
                    else $fatal(1, "Segment retirement lost its AGU owner");
                end
                if (segment_legacy_valid)
                    assert (far_branch_valid && far_branch_tag == payload0.tag)
                    else $fatal(1, "Far branch retirement lost its selector owner");
                if (retire_publish) begin
                    interrupt_shadow <= shadow_requested || shadow_result;
                    debug_shadow <= debug_shadow_requested || debug_shadow_result;
                    shadow_requested <= 0;
                    debug_shadow_requested <= 0;
                    if (segment_code_changed) btb_clear <= 1;
                end else if (task_commit_hit || post_e7_hit || protocol_q.task_committed) begin
                    interrupt_shadow <= 0;
                    debug_shadow <= 0;
                    shadow_requested <= 0;
                    debug_shadow_requested <= 0;
                    if (segment_code_changed) btb_clear <= 1;
                end
            end
        end
    end
endmodule
