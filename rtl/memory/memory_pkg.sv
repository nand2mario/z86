// MOB-private records (US5721855 Figs. 1, 25; US5751983 Fig. 6): load
// buffer and store queue entries, load dispatch payload, and the MOB → DCU
// transport request with its owner. Shared identities and the execution
// and writeback records stay in z86_pkg.
package z86_memory_pkg;
    import z86_pkg::*;

    // Transport identity outlives speculative LB ownership. Index selects a
    // local owner, while the full tag authorizes its response/acceptance update.
    typedef enum logic [1:0] {
        MEMORY_LOAD,
        MEMORY_STORE,
        MEMORY_IO
    } memory_owner_t;
    typedef struct packed {
        uop_tag_t tag;
        logic [31:0] address;
        logic [63:0] data;
        logic [7:0] be;
        logic write, bypass, io, wide, alloc_line;
        memory_owner_t owner;
        logic [$clog2(NL)-1:0] index;
    } memory_request_t;
    // MOB selection captures the operand payload before dependence checks.
    typedef struct packed {
        uop_tag_t tag;
        logic [31:0] address;
        logic [28:0] next_qword;
        logic [63:0] data;
        logic [7:0] have;
        logic [1:0] size;
        logic device, forward_checked;
    } load_dispatch_t;
    typedef enum logic [2:0] {
        LB_FREE,
        LB_RESERVED,
        LB_READY,
        LB_WAIT,
        LB_COMPLETE,
        LB_PUBLISHED
    } load_phase_t;
    typedef struct packed {
        load_phase_t phase;
        uop_tag_t macrotag;
        logic forward_checked;
        uop_tag_t tag;
        logic [31:0] address;
        logic [28:0] next_qword;
        logic [63:0] data;
        logic [7:0] have;
        logic [1:0] size;
        // Byte membership of the accepted DWORD/QWORD; only A20 may alter the
        // resident address before response, so retain that physical bit too.
        logic [7:0] fragment_lanes;
        logic fragment_bit20, fragment_wide;
        logic device, sign_extend, clear_flags, cancel_cf;
        logic q0_cacheable, q1_cacheable;
        logic [2:0] fp_mode; // 0=int, 1=REAL32, 2=REAL64, 3=SINT16, 4=SEXPT16, 5=RAW32, 6=RAW64, 7=MANT64
    } load_entry_t;
    typedef struct packed {
        logic valid, ar, dr, senior, pending, fence, cache_maint, canceled, alloc_line, std_retired, sta_retired;
        logic smc_checked, smc_hit;
        uop_tag_t tag, sta_tag, macrotag;
        logic [31:0] address;
        logic [63:0] data;
        logic [28:0] next_qword;  // physical second aligned QWORD, registered at STA capture.
        logic [4:0] store_id;
        logic [1:0] size;
        logic [3:0] progress;
        logic device;
    } store_entry_t;
endpackage
