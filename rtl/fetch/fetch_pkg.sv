// IFU-private records (US5721855 Fig. 4): ISB halves and state, next-IP
// selection, ILD carry/selection/mark handoff, and the fetch line helpers.
// Shared identities, BTB results and instruction marks stay in z86_pkg.
package z86_fetch_pkg;
    import z86_pkg::*;

    // IFU byte storage, line identity and ILD mark handoff.

    localparam int FETCH_LINES = z86_pkg::FETCH_HALVES;

    typedef struct packed {
        logic valid, target, target_next, lookahead2;
        logic [31:0] pc;
    } fetch_select_t;

    typedef struct packed {
        logic valid, pending, page_fault;
        logic [3:0] pf_error;
        logic [31:0] base, id;
        logic [4:0] count; // Contiguous valid bytes beginning at base; zero while pending.
        logic [127:0] data;
        ild_byte_pre_t [15:0] pre;
        instruction_byte_mark_t [15:0] marks;
        btb_block_t prediction;
        logic [1:0] mark_epoch;
        logic marks_self_only;
        logic marks_from_zero;
    } fetch_line_t;

    typedef struct packed {
        fetch_line_t [FETCH_LINES-1:0] lines;
        logic [31:0] pc, epoch;
        logic held;
        logic [31:0] address, id;
        int outstanding;
        logic target_valid, target_deferred;
        logic [31:0] target_pc, target_raw_lin, target_next_pc, target_next_raw_lin;
        logic [31:0] mark_pc, mark_raw_lin, mark_next_raw_lin;
        logic [1:0] mark_epoch;
        logic [4:0] target_epoch;
        logic target_mark_attempted;
        logic target_next_rescan;
    } fetch_state_t;

    // IFU line helpers shared by pointer logic 440, next-IP 450 and the ISB
    // 410: the physical 16-byte block holding an IP offset (64K wrap when
    // !code32 before the segment base, full 32-bit EIP when code32, A20 after
    // it), and the offset of the next block along from an offset.
    function automatic logic [31:0] fetch_offset_mask(input logic [31:0] offset,
                                                      input logic code32);
        return code32 ? offset : {16'd0, offset[15:0]};
    endfunction
    function automatic logic [31:0] fetch_line_of(input logic [31:0] offset,
                                                  input logic [31:0] base,
                                                  input logic enable_a20,
                                                  input logic code32);
        return a20(base + fetch_offset_mask(offset, code32), enable_a20) & 32'hfffffff0;
    endfunction
    function automatic logic [31:0] fetch_successor_block_pc(input logic [31:0] offset,
                                                             input logic [31:0] base,
                                                             input logic code32);
        logic [3:0] linear_low4;
        logic [31:0] next_off;
        linear_low4 = base[3:0] + offset[3:0];
        next_off = offset + 32'd16 - {28'd0, linear_low4};
        return fetch_offset_mask(next_off, code32);
    endfunction

    // US5758116 Figs. 3B/12: carry state between four-cell SCC iterations
    // and between blocks. z86 predecodes each start's full prefix grammar;
    // move carries its pending length and begun carries opcode positioning.
    // The retained sticky/run namespace permits a later streaming-prefix
    // implementation. A diagnosed opcode may still owe its END next chunk.
    //
    // `pc` is the cursor this state belongs to. It can point inside an
    // instruction, so a pass must never run from that cursor without it: any
    // other cursor discards the state and starts a fresh instruction.
    typedef struct packed {
        logic valid;
        logic [31:0] pc;
        logic [15:0] move;
        logic sticky_p66, sticky_p67;
        logic [3:0] run;
        logic begun;
        logic stop; // Finish a diagnosed opcode's pending END, then stop scanning.
    } fetch_ild_carry_t;

    // One registered four-byte chunk, masked into a resident 16-byte half.
    // block_pc names the sequential cursor it advances, or the original
    // speculative target. Target restart clears old grammar once; done yields
    // after a completed landing instruction, a terminal diagnostic or a stall.
    typedef struct packed {
        logic valid, target;
        logic restart, done, rescan; // First/final chunk of a speculative grammar scan.
        logic has_block_marks;
        logic [FETCH_LINES-1:0] block_sel;
        logic [31:0] block_id;
        logic [31:0] block_pc;
        logic [4:0]  target_epoch;
        logic [15:0] block_mask;
        instruction_byte_mark_t [15:0] marks;
        logic [5:0] marked_bytes;
    } fetch_mark_result_t;

    // Selection captures this identity/context together with the scanner's
    // byte payload. CS-base/A20/half lookup precede the payload register;
    // live identities qualify publication after the four-cell marking cone.

    // `block_pc` is the cursor value the pass began at. It travels with the
    // pass because the cursor can be moved while one is in flight, and a
    // result must never advance a cursor it did not start from.
    typedef struct packed {
        logic valid, target;
        logic [FETCH_LINES-1:0] block_sel, carry_sel;
        logic [31:0] block_id, carry_id;
        logic [31:0] block_pc;
        logic [4:0]  target_epoch;
        logic [3:0] start_offset;
        fetch_ild_carry_t carry_in;
    } fetch_mark_select_t;
endpackage
