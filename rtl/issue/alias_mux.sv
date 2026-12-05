// ID alias mux: US5721855 Fig. 8 block 875 (US5559974 output alias muxes 590).
// Native 619 Cuop -> logical Auop: MAR/UAR output alias muxes for operation,
// size (OPSZ/ASZ/SASZ), register names, lanes, literals and address fields.
// US5559974 Figs. 3/5/7; rename/source capture follows in separate stages
// (Shen & Lipasti §7.3.4 and §7.5.1.1, US5627985 Fig. 2).
module alias_mux
    import z86_pkg::*;
    import z86_uop_pkg::*;
    import z86_microcode_image_pkg::*;
    import z86_uop_alias_pkg::*;
`ifdef Z86_CHECK_NATIVE_DECODE
    import z86_uop_decode_pkg::*;
`endif
    import z86_uop_predecode_pkg::*;
#(
    parameter bit SIMPLE_ONLY = 0,
    parameter bit XLAT_LANE3_ONLY = 0,
    parameter bit CHECK_FIELDS = 1,
    parameter bit PREDECODE_OPERATION = 0
)
(
    input  macro_alias_t      aliases,
    // Shared combinational readout of the full decoder's raw UAR registers.
    input  micro_alias_view_t micro_aliases,
    input  logic [71:0]       word,
    input  logic [71:0]       word_predecode = 72'd0,
    input  logic              row_error,
    input  logic              row_first,
    input  logic              row_last,
    input  logic              row_continue,
    output logic              supported,
    output auop_t             packet,

    // Local MS feedback and UAR capture. Never stored with each issued Auop.
    output logic              fields_supported,
    output cuop_sequence_t    sequencing,
    output logic [1:0]        loop_command,
    output logic              uar_load,
    output logic [1:0]        uar_lane,
    output micro_alias_t      uar_donor
);
    // Stage 16: expand native 72-bit 619 Cuop fields with MAR/UAR context.
    // Consume the pure-word-content cuop_predecode_t BRAM output instead of
    // synthesizing the 168-opcode family tree (raw_expand is sim-only under Z86_CHECK_NATIVE_DECODE).
`ifdef Z86_CHECK_NATIVE_DECODE
    if (PREDECODE_OPERATION && !CHECK_FIELDS) begin : predecoded_expand
        always_comb begin : expand_native619_pre
            cuop_expand_predecoded(word, word_predecode, SIMPLE_ONLY, XLAT_LANE3_ONLY,
                aliases, micro_aliases,
                row_error, row_first, row_last, row_continue,
                fields_supported, supported, packet, sequencing,
                loop_command, uar_load, uar_lane, uar_donor);
        end
    end else begin : raw_expand
        always_comb begin : expand_native619
            cuop_expand_native_cfg(word, SIMPLE_ONLY, XLAT_LANE3_ONLY, CHECK_FIELDS,
                aliases, micro_aliases,
                row_error, row_first, row_last, row_continue,
                fields_supported, supported, packet, sequencing,
                loop_command, uar_load, uar_lane, uar_donor);
        end
    end
`else
    always_comb begin : expand_native619_pre
        cuop_expand_predecoded(word, word_predecode, SIMPLE_ONLY, XLAT_LANE3_ONLY,
            aliases, micro_aliases,
            row_error, row_first, row_last, row_continue,
            fields_supported, supported, packet, sequencing,
            loop_command, uar_load, uar_lane, uar_donor);
    end
`endif
endmodule
