// Issue-cluster umbrella package re-exporting alias and predecode packages.
// Shen & Lipasti §7.3.1 / US5721855 Fig. 10-12.
package z86_issue_pkg;
    import z86_uop_pkg::*;
    import z86_uop_alias_pkg::*;
    import z86_uop_predecode_pkg::*;
    export z86_uop_pkg::*;
    export z86_uop_alias_pkg::*;
    export z86_uop_predecode_pkg::*;
endpackage
