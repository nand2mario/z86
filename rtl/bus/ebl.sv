// External bus logic: US5721855 Fig. 1 EBL 106, organised as Fig. 31.
// Signal map: external bus request queue 3160 -> request selection from the
// IFU (req_*[0]) and DCU (req_*[1]) channels and, as P6's transaction
// scheduler for the EBL and BBL, routing by memory type; protocol control
// 3140 and micro request sequencer 3150 -> device-bus request/line-beat
// sequencing and ordered 8-entry posted UC/VGA write queue; interrupt
// acknowledge -> ack_*/inta.
//
// With L2 (Z86_L2, doc/specification/cache.md), cacheable 16-byte fills and
// writebacks go to the BBL 108 through a 4-entry queue, tagged {channel, slot};
// non-I/O uncached scalar writes (VGA A0000-BFFFFh, MMIO) post into an 8-entry
// ordered FIFO (uc_wq) after older BBL writes drain, and drain strictly in
// order onto the scalar bus ahead of younger uncached reads, I/O, or INTA.
module ebl
    import z86_pkg::*;
#(
    parameter bit          L2              = 0,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000
) (
    input  logic         clk,
    input  logic         reset_n,
    input  logic         cpu_reset_n,
    input  logic         cache_invalidate = 1'b0,
    input  logic         ack_valid,
    output logic         ack_ready,
    output logic         ack_response,
    output logic [7:0]   ack_vector,
    output logic         inta,
    input  logic [1:0]   req_valid,
    output logic [1:0]   req_ready,
    input  logic [31:0]  req_addr[2],
    input  logic [31:0]  req_data[2],
    input  logic [127:0] req_wline[2],
    input  logic [3:0]   req_be[2],
    input  logic [1:0]   req_write,
    input  logic [1:0]   req_line,
    input  logic [1:0]   req_io,
    input  logic [1:0]   req_bypass,
    input  logic [3:0]   req_id[2],
    output logic [1:0]   req_posted,        // accepted write completes now (BBL or posted UC FIFO)
    output logic [1:0]   done,
    output logic [3:0]   done_id[2],
    output logic [127:0] result[2],
    output logic [31:2]  addr,
    output logic [31:0]  dout,
    output logic [3:0]   be,
    output logic         valid,
    output logic         write,
    output logic         io,
    output logic         wb_device_write,   // 1 when device bus is draining a cache line writeback
    input  logic         ready,
    input  logic         resp_valid,
    input  logic [31:0]  din,
    output logic         idle,
    // BBL 108 request port (L2 only): one 16-byte word, read or byte-masked
    // write, tagged {channel, slot[3:0]}; reads answer by tag.
    output logic         bbl_valid,
    input  logic         bbl_ready,
    output logic         bbl_write,
    output logic [31:0]  bbl_address,
    output logic [127:0] bbl_data,
    output logic [15:0]  bbl_mask,
    output logic [4:0]   bbl_tag,
    input  logic         bbl_response_valid,
    input  logic [127:0] bbl_response_data,
    input  logic [4:0]   bbl_response_tag,
    input  logic         bbl_idle,
    output logic         bq_writes_pending,
    // A CPU scalar memory write accepted by the device bus (I-cache snoop when
    // running Z86_UNCACHED without L2).
    output logic         write_snoop_valid,
    output logic [31:0]  write_snoop_address,
    output logic [4:0]   debug_state
);
    // Device sequencer: one request, its channel and slot (or uc_active posted drain).
    logic active, uc_active, waiting, owner, turn;
    logic [3:0] owner_id;
    logic acknowledge, ack_second, ack_gap;
    logic [31:0] base, wd;
    logic [3:0]  lanes;
    logic wr, portio, line;
    logic [1:0] beat;
    logic [127:0] buffer;

    // 4-entry BBL queue: absorbs back-to-back 16B subline fill/writeback pairs.
    typedef struct packed {
        logic         channel;
        logic [3:0]   id;
        logic         write, line;
        logic [31:0]  address;
        logic [127:0] data;
        logic [15:0]  mask;
    } bbl_entry_t;
    (* ram_style = "distributed" *) logic [$bits(bbl_entry_t)-1:0] bq_ram [0:3];
    logic [3:0] bq_valid_q, bq_write_q;
    logic [2:0] bq_count;
    logic [1:0] bq_head, bq_tail;
    bbl_entry_t bq_head_entry, bq_wdata;
    logic       bq_we;

    // 8-entry ordered Posted UC/VGA Write FIFO (non-I/O uncached scalar writes).
    // Consecutive VGA aperture (A0000-BFFFFh) writes to disjoint byte lanes of
    // the same aligned dword merge into the live tail entry via a 1-entry FF
    // shadow (Tetrium WCOMB idiom), keeping MMIO unmerged and keeping the merge
    // comparator off the `req_ready` stall network.
    typedef struct packed {
        logic [31:2] addr;
        logic [31:0] data;
        logic [3:0]  be;
    } uc_write_t;
    (* ram_style = "distributed" *) logic [$bits(uc_write_t)-1:0] uc_ram [0:7];
    logic [3:0] uc_count;
    logic [2:0] uc_head, uc_tail, uc_wr_idx;
    uc_write_t  uc_last_q, uc_head_entry, uc_wdata;
    logic       uc_last_vga_q, uc_we, uc_req_is_vga, uc_merge_now;

    // BBL read line flag and DWORD lane, by channel and 4-bit slot (32x3b LUTRAM).
    (* ram_style = "distributed" *) logic [2:0] read_meta_ram [0:31];
    logic [2:0] read_meta_resp;
    logic       read_meta_we;
    logic       cpu_reset_d, dev_stale_q;
    // 1-entry holding register when a device-bus completion coincides with a
    // BBL completion on the same channel (e.g., coherent clean Q_FILL + device read).
    logic         dev_pend_valid_q, dev_pend_owner_q;
    logic [3:0]   dev_pend_id_q;
    logic [127:0] dev_pend_result_q;

    initial begin
        for (int i = 0; i < 4; i++)  bq_ram[i]        = '0;
        for (int i = 0; i < 8; i++)  uc_ram[i]        = '0;
        for (int i = 0; i < 32; i++) read_meta_ram[i] = '0;
    end

    // External bus request queue 3160: route by memory type and select one channel.
    logic [1:0] to_bbl, to_uc_fifo, eligible;
    logic pick, picked;
    wire l2_writes_drained = !L2 || (bbl_idle && bq_count == 3'd0);
    wire warm_cpu_drop = cpu_reset_d && !cpu_reset_n;

    assign bq_head_entry  = bbl_entry_t'(bq_ram[bq_head]);
    assign uc_head_entry  = uc_write_t'(uc_ram[uc_head]);
    assign read_meta_resp = read_meta_ram[bbl_response_tag[4:0]];

    // Non-pipelined bus scheduler: arbitrate IFU/DCU requests across BBL, UC FIFO, and device bus.
    always_comb begin : schedule_bus_requests
        logic        uc_pop_now, uc_tail_live;
        logic [31:0] merged_data;
        logic [3:0]  merged_be;

        bq_writes_pending = |(bq_valid_q & bq_write_q);
        for (int c = 0; c < 2; c++) begin
            to_bbl[c]     = L2 && !req_io[c] && !req_bypass[c] && l2_cacheable(req_addr[c], CACHEABLE_LIMIT);
            to_uc_fifo[c] = !to_bbl[c] && req_write[c] && !req_line[c] && !req_io[c];
            if (to_bbl[c]) begin
                eligible[c] = req_valid[c] && !warm_cpu_drop && (bq_count < 3'd4);
            end else if (to_uc_fifo[c]) begin
                eligible[c] = req_valid[c] && cpu_reset_n && (uc_count < 4'd8) && l2_writes_drained;
            end else begin
                eligible[c] = req_valid[c] && cpu_reset_n && !active && !dev_pend_valid_q &&
                              (uc_count == 4'd0) && !ack_valid && l2_writes_drained;
            end
        end
        picked = |eligible;
        pick   = eligible[turn] ? turn : !turn;
        req_ready = 2'b00;
        if (picked) req_ready[pick] = 1'b1;
        req_posted = (to_bbl & req_write) | to_uc_fifo;
        ack_ready  = cpu_reset_n && !active && !dev_pend_valid_q && (uc_count == 4'd0) && l2_writes_drained;

        addr            = base[31:2] + 30'(beat);
        dout            = (wr && line) ? buffer[beat*32 +: 32] : wd;
        be              = lanes;
        write           = wr;
        io              = portio;
        valid           = (cpu_reset_n || (uc_active && !cache_invalidate)) && active && !waiting && !ack_gap;
        wb_device_write = valid && wr && line;
        inta            = valid && acknowledge;
        idle            = !active && !dev_pend_valid_q && (bq_count == 3'd0) && (uc_count == 4'd0);
        debug_state     = {bq_count != 3'd0, uc_count != 4'd0, waiting, uc_active, active};

        bbl_valid   = (bq_count != 3'd0) && bq_valid_q[bq_head] && !warm_cpu_drop;
        bbl_write   = bq_head_entry.write;
        bbl_address = bq_head_entry.address;
        bbl_data    = bq_head_entry.data;
        bbl_mask    = bq_head_entry.mask;
        bbl_tag     = {bq_head_entry.channel, bq_head_entry.id};

        write_snoop_valid   = valid && ready && wr && !portio && !line;
        write_snoop_address = {base[31:2], 2'b0};

        // Single-write-port LUTRAM write controls for `bq_ram`, `read_meta_ram`, and `uc_ram`.
        bq_we        = reset_n && !warm_cpu_drop && picked && to_bbl[pick];
        read_meta_we = bq_we && !req_write[pick];
        bq_wdata     = '{
            channel: pick,
            id:      req_id[pick],
            write:   req_write[pick],
            line:    req_line[pick],
            address: req_line[pick] ? {req_addr[pick][31:4], 4'b0} : {req_addr[pick][31:2], 2'b0},
            data:    (req_write[pick] && req_line[pick]) ? req_wline[pick] : {4{req_data[pick]}},
            mask:    req_write[pick] ? (req_line[pick] ? 16'hffff :
                     (16'(req_be[pick]) << {req_addr[pick][3:2], 2'b0})) : 16'h0
        };

        uc_we         = reset_n && !warm_cpu_drop && picked && !to_bbl[pick] && to_uc_fifo[pick];
        uc_req_is_vga = (req_addr[pick][31:17] == 15'h0005); // 0x000A0000..0x000BFFFF
        uc_pop_now    = (valid && ready && wr && (!line || beat == 2'd3) && uc_count != 4'd0) ||
                        (!active && uc_count != 4'd0 && (cpu_reset_n || !cache_invalidate));
        uc_tail_live  = (uc_count >= 4'd2) || (uc_count == 4'd1 && !uc_pop_now);
        uc_merge_now  = uc_tail_live && uc_last_vga_q && uc_req_is_vga &&
                        (req_addr[pick][31:2] == uc_last_q.addr) &&
                        ((uc_last_q.be & req_be[pick]) == 4'b0000);
        merged_data   = uc_last_q.data;
        for (int b = 0; b < 4; b++) begin
            if (req_be[pick][b])
                merged_data[b*8 +: 8] = req_data[pick][b*8 +: 8];
        end
        merged_be = uc_last_q.be | req_be[pick];
        uc_wr_idx = uc_merge_now ? (uc_tail - 3'd1) : uc_tail;
        uc_wdata  = '{
            addr: uc_merge_now ? uc_last_q.addr : req_addr[pick][31:2],
            data: uc_merge_now ? merged_data    : req_data[pick],
            be:   uc_merge_now ? merged_be      : req_be[pick]
        };
    end

    // Non-pipelined LUTRAM storage: resetless single-write-port arrays so Vivado infers RAM32M16/RAM32X1D.
    always_ff @(posedge clk) begin : ebl_lutram_wr
        if (bq_we)        bq_ram[bq_tail]                       <= bq_wdata;
        if (uc_we)        uc_ram[uc_wr_idx]                     <= uc_wdata;
        if (read_meta_we) read_meta_ram[{pick, req_id[pick]}]   <= {req_line[pick], req_addr[pick][3:2]};
    end

    // Non-pipelined control: BBL queue, posted UC write FIFO, device-bus beats, INTA, completions.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            active <= 1'b0; uc_active <= 1'b0; waiting <= 1'b0; owner <= 1'b0;
            owner_id <= 4'd0; turn <= 1'b0;
            base <= 32'd0; wd <= 32'd0; lanes <= 4'd0; wr <= 1'b0; portio <= 1'b0; line <= 1'b0;
            beat <= 2'd0; buffer <= 128'd0;
            acknowledge <= 1'b0; ack_second <= 1'b0; ack_gap <= 1'b0;
            ack_response <= 1'b0; ack_vector <= 8'd0;
            cpu_reset_d <= 1'b0;
            dev_stale_q <= 1'b0;
            dev_pend_valid_q <= 1'b0; dev_pend_owner_q <= 1'b0;
            dev_pend_id_q <= 4'd0; dev_pend_result_q <= 128'd0;
            bq_valid_q <= 4'b0; bq_write_q <= 4'b0;
            bq_count <= 3'd0; bq_head <= 2'd0; bq_tail <= 2'd0;
            uc_count <= 4'd0; uc_head <= 3'd0; uc_tail <= 3'd0;
            uc_last_q <= '0; uc_last_vga_q <= 1'b0;
            done <= 2'b00;
            for (int c = 0; c < 2; c++) begin
                done_id[c] <= 4'd0;
                result[c]  <= 128'd0;
            end
        end else begin
            logic [2:0] next_bq_count;
            logic [3:0] next_uc_count;
            logic       device_started;
            next_bq_count  = bq_count;
            next_uc_count  = uc_count;
            device_started = 1'b0;
            done         <= 2'b00;
            ack_response <= 1'b0;
            cpu_reset_d  <= cpu_reset_n;
            if (ack_gap) ack_gap <= 1'b0;

            if (!cpu_reset_n && (cache_invalidate || !uc_active)) begin
                active       <= 1'b0;
                waiting      <= 1'b0;
                acknowledge  <= 1'b0;
                ack_second   <= 1'b0;
                ack_gap      <= 1'b0;
                ack_response <= 1'b0;
            end
            if (!cpu_reset_n) begin
                dev_pend_valid_q <= 1'b0;
            end
            if (!cpu_reset_n && cache_invalidate) begin
                uc_active     <= 1'b0;
                uc_head       <= 3'd0;
                uc_tail       <= 3'd0;
                uc_last_vga_q <= 1'b0;
                next_uc_count = 4'd0;
            end

            if (warm_cpu_drop) begin
                // Drop queued reads in-place via the 4-bit valid bitmap instead of a 4x4 183-bit crossbar.
                bq_valid_q <= bq_valid_q & bq_write_q;
            end else begin
                // Accept selected IFU/DCU request.
                if (picked) begin
                    turn <= !pick;
                    if (to_bbl[pick]) begin
                        bq_valid_q[bq_tail] <= 1'b1;
                        bq_write_q[bq_tail] <= req_write[pick];
                        bq_tail       <= bq_tail + 2'd1;
                        next_bq_count = next_bq_count + 3'd1;
                    end else if (to_uc_fifo[pick]) begin
                        uc_last_q <= uc_wdata;
                        if (!uc_merge_now) begin
                            uc_last_vga_q <= uc_req_is_vga;
                            uc_tail       <= uc_tail + 3'd1;
                            next_uc_count = next_uc_count + 4'd1;
                        end
                    end else begin
                        device_started = 1'b1;
                        dev_stale_q <= 1'b0;
                        acknowledge <= 1'b0;
                        uc_active   <= 1'b0;
                        active      <= 1'b1;
                        waiting     <= 1'b0;
                        owner       <= pick;
                        owner_id    <= req_id[pick];
                        beat        <= 2'd0;
                        buffer      <= (req_write[pick] && req_line[pick]) ? req_wline[pick] : 128'd0;
                        base        <= req_line[pick] ? {req_addr[pick][31:4], 4'b0} : req_addr[pick];
                        wd          <= req_data[pick];
                        lanes       <= req_line[pick] ? 4'hf : req_be[pick];
                        wr          <= req_write[pick];
                        line        <= req_line[pick];
                        portio      <= req_io[pick];
                    end
                end

                // INTA only fires when cpu_reset_n && !active && uc_count == 0 && !device_started.
                if (ack_valid && ack_ready) begin
                    device_started = 1'b1;
                    dev_stale_q <= 1'b0;
                    active      <= 1'b1;
                    uc_active   <= 1'b0;
                    acknowledge <= 1'b1;
                    waiting     <= 1'b0;
                    base        <= 32'd4;
                    ack_second  <= 1'b0;
                    wd          <= 32'd0;
                    lanes       <= 4'h1;
                    wr          <= 1'b0;
                    line        <= 1'b0;
                    portio      <= 1'b1;
                    beat        <= 2'd0;
                end

                if ((bq_count != 3'd0 && !bq_valid_q[bq_head]) || (bbl_valid && bbl_ready)) begin
                    bq_valid_q[bq_head] <= 1'b0;
                    bq_write_q[bq_head] <= 1'b0;
                    bq_head       <= bq_head + 2'd1;
                    next_bq_count = next_bq_count - 3'd1;
                end
                bq_count <= next_bq_count;
            end

            // BBL read answers by {channel, slot[3:0]}.
            if (bbl_response_valid) begin
                logic       ch;
                logic [3:0] sl;
                ch = bbl_response_tag[4];
                sl = bbl_response_tag[3:0];
                done[ch]    <= 1'b1;
                done_id[ch] <= sl;
                result[ch]  <= read_meta_resp[2] ? bbl_response_data :
                               128'(bbl_response_data >> {read_meta_resp[1:0], 5'b0});
            end

            // Deliver any held device-bus completion once its channel is free of a BBL answer.
            if (cpu_reset_n && dev_pend_valid_q &&
                !(bbl_response_valid && bbl_response_tag[4] == dev_pend_owner_q)) begin
                done[dev_pend_owner_q]    <= 1'b1;
                done_id[dev_pend_owner_q] <= dev_pend_id_q;
                result[dev_pend_owner_q]  <= dev_pend_result_q;
                dev_pend_valid_q          <= 1'b0;
            end

            // Device-bus beat completion and next posted UC FIFO pop.
            if (valid && ready) begin
                if (wr) begin
                    if (!line || beat == 2'd3) begin
                        if (!uc_active && !dev_stale_q && cpu_reset_n) begin
                            if (bbl_response_valid && bbl_response_tag[4] == owner) begin
                                dev_pend_valid_q  <= 1'b1;
                                dev_pend_owner_q  <= owner;
                                dev_pend_id_q     <= owner_id;
                                dev_pend_result_q <= 128'd0;
                            end else begin
                                done[owner]    <= 1'b1;
                                done_id[owner] <= owner_id;
                                result[owner]  <= 128'd0;
                            end
                        end
                        dev_stale_q <= 1'b0;
                        if (uc_count != 4'd0) begin
                            active      <= 1'b1;
                            uc_active   <= 1'b1;
                            acknowledge <= 1'b0;
                            waiting     <= 1'b0;
                            base        <= {uc_head_entry.addr, 2'b00};
                            wd          <= uc_head_entry.data;
                            lanes       <= uc_head_entry.be;
                            wr          <= 1'b1;
                            line        <= 1'b0;
                            portio      <= 1'b0;
                            beat        <= 2'd0;
                            uc_head       <= uc_head + 3'd1;
                            next_uc_count = next_uc_count - 4'd1;
                        end else begin
                            active    <= 1'b0;
                            uc_active <= 1'b0;
                        end
                    end else begin
                        beat <= beat + 2'd1;
                    end
                end else begin
                    waiting <= 1'b1;
                end
            end else if (!active && !device_started && uc_count != 4'd0 &&
                         (cpu_reset_n || !cache_invalidate)) begin
                // Start draining oldest posted UC write onto the idle device bus.
                active      <= 1'b1;
                uc_active   <= 1'b1;
                dev_stale_q <= 1'b0;
                acknowledge <= 1'b0;
                waiting     <= 1'b0;
                base        <= {uc_head_entry.addr, 2'b00};
                wd          <= uc_head_entry.data;
                lanes       <= uc_head_entry.be;
                wr          <= 1'b1;
                line        <= 1'b0;
                portio      <= 1'b0;
                beat        <= 2'd0;
                uc_head       <= uc_head + 3'd1;
                next_uc_count = next_uc_count - 4'd1;
            end
            uc_count <= next_uc_count;

            if (cpu_reset_n && resp_valid) begin
                assert (active && !wr && (waiting || (valid && ready)))
                    else $fatal(1, "Unowned BIU response");
                buffer[beat*32 +: 32] <= din;
                waiting <= 1'b0;
                if (acknowledge && !ack_second) begin
                    base       <= 32'd0;
                    ack_second <= 1'b1;
                    ack_gap    <= 1'b1;
                end else if (!line || beat == 2'd3) begin
                    logic [127:0] read_result;
                    read_result = buffer;
                    read_result[beat*32 +: 32] = din;
                    active      <= 1'b0;
                    dev_stale_q <= 1'b0;
                    if (!dev_stale_q && cpu_reset_n) begin
                        if (acknowledge) begin
                            ack_response <= 1'b1;
                            ack_vector   <= din[7:0];
                        end else if (bbl_response_valid && bbl_response_tag[4] == owner) begin
                            dev_pend_valid_q  <= 1'b1;
                            dev_pend_owner_q  <= owner;
                            dev_pend_id_q     <= owner_id;
                            dev_pend_result_q <= read_result;
                        end else begin
                            done[owner]    <= 1'b1;
                            done_id[owner] <= owner_id;
                            result[owner]  <= read_result;
                        end
                    end
                end else begin
                    beat <= beat + 2'd1;
                end
            end
        end
    end

`ifndef SYNTHESIS
    // Simulation check: device completion holding register is never overwritten while full.
    always_ff @(posedge clk) if (reset_n && cpu_reset_n)
        assert (!(dev_pend_valid_q &&
                 ((valid && ready && wr && !uc_active && (!line || beat == 2'd3)) ||
                  (resp_valid && !acknowledge && (!line || beat == 2'd3)))))
            else $fatal(1, "EBL: device completion arrived while holding register was occupied");
`endif
endmodule
