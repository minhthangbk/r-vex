// tb_wide_s2.v: round r33 final verify 5a gate 2 F1 (BUG-463): the slot-2 guards of the wide memory ops on the core.
// tb_ldd / tb_ldq / tb_ldo / tb_k3a test their misaligned and I/O-page rows in slot 3; these rows put the same op in
// slot 2 (the ldd_mis2 / ldq_mis2 / ldo_mis2 destination terms, ldd_io2 / ldq_io2 / ldo_io2, and the misal2 PIU term).
// Bare core (dut0, internal dmem), one op per packet, slot 2:
//   D1 ldd misaligned (r8 = 0x102): both destinations 0, PIU MISALIGN + 1                      (LDD-03)
//   D2 ldd ea + 4 in the PIU window (r8 = 0xFDFC): both destinations kept                       (LDD-04)
//   Q1 ldq misaligned (r8 = 0x102): all four destinations 0, MISALIGN + 1                       (LQ-03)
//   Q2 ldq word 3 in the PIU window (r8 = 0xFDF4): all four destinations kept                    (LQ-04)
//   O1 ldo misaligned (r8 = 0x102): all eight destinations 0, MISALIGN + 1                      (LO-03)
//   O2 ldo word 7 only in the PIU window (r8 = 0xFDE4): all eight destinations kept              (LO-04)
//   A1 the aligned ldd / ldq / ldo of 0x100 in slot 2 read the words (the rows above are not vacuous)
// Mutants (mutate.py): LD-M23 / M25 (D1), LD-M24 (D2), LQ-M20 / M22 (Q1), LQ-M21 (Q2), LO-M22 / M24 (O1), LO-M23 (O2).
`timescale 1ns/1ps
`include "rvex_defs.vh"

module tb_wide_s2;
    reg clk = 0, reset = 1, start = 0;
    reg [255:0] i0 = 0;
    wire done0, d_req0, d_we0, d_word0, ireq0;
    wire [31:0] cyc0, d_addr0, d_wdata0;
    wire [11:0] ia0;
    integer pass = 0, fail = 0, k;
    reg [31:0] mc;
    localparam [31:0] PRE = 32'hDEADBEEF;
    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(0)) dut0(
        .clk(clk), .reset(reset), .start(start), .done(done0), .cycles(cyc0),
        .d_req(d_req0), .d_we(d_we0), .d_addr(d_addr0), .d_wdata(d_wdata0), .d_word(d_word0), .d_rdata(32'h0),
        .d_ready(1'b1), .stall_cycles(), .i_req(ireq0), .i_addr(ia0), .i_rdata(i0), .i_ready(1'b1), .istall_cycles());
    always #5 clk = ~clk;

    function [31:0] ldd; input [5:0] d1, d2, a; input [6:0] off; begin   // ldd.md LDD-01 (E2), off in bytes
        ldd = {`MEM_LDD, off[6:5], d1, a, d2, off[4:2], 2'b00}; end endfunction
    function [31:0] ldq; input [5:0] pa, pb, a; input integer off; reg [6:0] o; begin   // ldq.md LQ-01 (P2)
        o = off / 4;
        ldq = {`MEM_LDQ, o[6:5], pa[5:1], o[4], a, pb[5:1], o[3], o[2:0], 2'b00}; end endfunction
    function [31:0] ldo; input [5:0] qa, qb, a; input integer off; reg [8:0] o; begin   // ldo.md LO-01
        o = off / 4;
        ldo = {`MEM_LDO, o[8:7], qa[5:2], o[6:5], a, qb[5:2], o[4:0], 2'b00}; end endfunction
    function [255:0] s2; input [31:0] s; begin s2 = {160'd0, s, 64'd0}; end endfunction   // the op in slot 2 only
    task chk; input [511:0] name; input [63:0] got, expected; begin
        if (got === expected) begin pass = pass + 1; $display("PASS %0s got=%08x", name, got); end
        else begin fail = fail + 1; $display("FAIL %0s got=%08x expected=%08x", name, got, expected); end
    end endtask
    task cyc; begin @(posedge clk); #1; end endtask
    task pre; begin for (k = 24; k < 48; k = k + 1) dut0.gr[k] = PRE; mc = dut0.u_piu.misalign; end endtask
    task run; input [31:0] base; input [31:0] op; begin dut0.gr[8] = base; i0 = s2(op); cyc; i0 = 0; cyc; end endtask

    initial begin
        repeat (2) @(posedge clk);
        reset = 0; start = 1; #1;
        i0 = 256'd0; cyc;
        for (k = 0; k < 16; k = k + 1) dut0.dmem[(16'h100 >> 2) + k] = 32'h01010101 * (k + 1);
        for (k = 0; k < 8; k = k + 1) dut0.dmem[(16'hFDE4 >> 2) + k] = 32'h5A5A0000 + k;
        // D1 / D2
        pre; run(32'h102, ldd(24, 25, 8, 0));
        chk("D1 slot 2 ldd misaligned: dst1 = 0", dut0.gr[24], 32'd0);
        chk("D1 slot 2 ldd misaligned: dst2 = 0", dut0.gr[25], 32'd0);
        chk("D1 slot 2 ldd misaligned: PIU MISALIGN + 1", dut0.u_piu.misalign, mc + 1);
        pre; run(32'hFDFC, ldd(24, 25, 8, 0));
        chk("D2 slot 2 ldd ea + 4 in the I/O page: dst1 kept", dut0.gr[24], PRE);
        chk("D2 slot 2 ldd ea + 4 in the I/O page: dst2 kept", dut0.gr[25], PRE);
        chk("D2 slot 2 ldd I/O page: MISALIGN unchanged", dut0.u_piu.misalign, mc);
        // Q1 / Q2
        pre; run(32'h102, ldq(32, 34, 8, 0));
        for (k = 32; k < 36; k = k + 1) chk("Q1 slot 2 ldq misaligned: destination 0", dut0.gr[k], 32'd0);
        chk("Q1 slot 2 ldq misaligned: PIU MISALIGN + 1", dut0.u_piu.misalign, mc + 1);
        pre; run(32'hFDF4, ldq(32, 34, 8, 0));
        for (k = 32; k < 36; k = k + 1) chk("Q2 slot 2 ldq word 3 in the I/O page: destination kept", dut0.gr[k], PRE);
        // O1 / O2
        pre; run(32'h102, ldo(40, 44, 8, 0));
        for (k = 40; k < 48; k = k + 1) chk("O1 slot 2 ldo misaligned: destination 0", dut0.gr[k], 32'd0);
        chk("O1 slot 2 ldo misaligned: PIU MISALIGN + 1", dut0.u_piu.misalign, mc + 1);
        pre; run(32'hFDE4, ldo(40, 44, 8, 0));
        for (k = 40; k < 48; k = k + 1) chk("O2 slot 2 ldo word 7 in the I/O page: destination kept", dut0.gr[k], PRE);
        // A1: the aligned twins read the words
        pre; run(32'h100, ldd(24, 25, 8, 0));
        chk("A1 slot 2 ldd aligned: dst1 = word 0", dut0.gr[24], 32'h01010101);
        chk("A1 slot 2 ldd aligned: dst2 = word 1", dut0.gr[25], 32'h02020202);
        pre; run(32'h100, ldq(32, 34, 8, 0));
        for (k = 0; k < 4; k = k + 1) chk("A1 slot 2 ldq aligned: word k", dut0.gr[32 + k], 32'h01010101 * (k + 1));
        pre; run(32'h100, ldo(40, 44, 8, 0));
        for (k = 0; k < 8; k = k + 1) chk("A1 slot 2 ldo aligned: word k", dut0.gr[40 + k], 32'h01010101 * (k + 1));
        chk("A1 aligned ops: MISALIGN unchanged", dut0.u_piu.misalign, mc);
        $display("WIDE_S2: %0d passed, %0d failed", pass, fail);
        $display("RESULT: WIDE_S2 %s", fail == 0 ? "PASSED" : "FAILED");
        $finish;
    end
endmodule
