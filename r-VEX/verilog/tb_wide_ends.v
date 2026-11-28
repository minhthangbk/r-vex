// tb_wide_ends.v: round r33 final verify 5a gate 3 F3 / F4 (BUG-473, BUG-474), bare core, per slot (2 and 3).
// T rows (F3): the other end of the I/O-page guard of each wide op. Every slot-2 row of tb_wide_s2 (D2 / Q2 / O2) and
// tb_k3a B4s puts the LAST word in the PIU window (0xFDFC / 0xFDF4 / 0xFDE4); these put only the FIRST words in the
// hw_sem page and the last ones past 64 KB (the 512-byte I/O run ends at 0xFFFF, so this is the only shape where word 0
// is I/O and the last word is not):
//   TD ldd 0xFFFC (word 0 hw_sem, word 1 = 0x10000): destinations kept               (LDD-04)
//   TQ ldq 0xFFF8 (words 0, 1 hw_sem, 2, 3 past 64 KB): destinations kept           (LQ-04)
//   TO ldo 0xFFE8 (words 0..5 hw_sem, 6, 7 past 64 KB): destinations kept            (LO-04)
//   TS stq 0xFFF8: no dmem word written (dmem[0x3FFE], [0x3FFF], [0], [1] unchanged)  (SQS-04)
// W rows (F4): PIU-23 LDBYTES / STBYTES of every width, one op per packet at 0x100: ldw / stw 4, ldh / ldhu / sth 2,
//   ldb / ldbu / stb 1, ldd 8, ldq / stq 16, ldo 32, pft 0 (tb_k3b M rows check ldo, stq, ldb, sth only).
// T rows from the 5a bench (claude-5a, /tmp/fv33g3/tb/tb_wide_ends.v); W rows added by Claude.
// Mutants (mutate.py, tb_wide_ends): LQ-M24 (slot-2 ldq / stq I/O test of word 3 only), LD-M28 / M29 (slot-2 / slot-3
// ldd of word 1 only), LO-M26 (slot-2 ldo of word 7 only); PIU-M33..M40 (one per mbytes case arm).
`timescale 1ns/1ps
`include "rvex_defs.vh"
module tb_wide_ends;
    reg clk = 0, reset = 1, start = 0;
    reg [255:0] ipk = 0;
    wire done, d_req, d_we, d_word, ireq;
    wire [31:0] cyc_o, d_addr, d_wdata;
    wire [11:0] ia;
    integer pass = 0, fail = 0, k, s;
    localparam [31:0] PRE = 32'hDEADBEEF, MW = 32'h77AA77AA;
    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(0)) dut(
        .clk(clk), .reset(reset), .start(start), .done(done), .cycles(cyc_o),
        .d_req(d_req), .d_we(d_we), .d_addr(d_addr), .d_wdata(d_wdata), .d_word(d_word), .d_rdata(32'h0),
        .d_ready(1'b1), .stall_cycles(), .i_req(ireq), .i_addr(ia), .i_rdata(ipk), .i_ready(1'b1), .istall_cycles());
    always #5 clk = ~clk;
    function [31:0] stq; input [5:0] pa, pb, b; input integer off; reg [6:0] o; begin o = off / 4;
        stq = {`MEM_STQ, o[6:5], pa[5:1], o[4], b, pb[5:1], o[3], o[2:0], 2'b00}; end endfunction
    function [31:0] ldd; input [5:0] d1, d2, a; input [6:0] off; begin
        ldd = {`MEM_LDD, off[6:5], d1, a, d2, off[4:2], 2'b00}; end endfunction
    function [31:0] ldq; input [5:0] pa, pb, a; input integer off; reg [6:0] o; begin o = off / 4;
        ldq = {`MEM_LDQ, o[6:5], pa[5:1], o[4], a, pb[5:1], o[3], o[2:0], 2'b00}; end endfunction
    function [31:0] ldo; input [5:0] qa, qb, a; input integer off; reg [8:0] o; begin o = off / 4;
        ldo = {`MEM_LDO, o[8:7], qa[5:2], o[6:5], a, qb[5:2], o[4:0], 2'b00}; end endfunction
    function [31:0] mem0; input [6:0] op; input [5:0] d, b; begin mem0 = {op, `NO_IMM, d, b, 9'd0, 2'b00}; end endfunction
    function [255:0] at; input integer sl; input [31:0] syl; begin at = {224'd0, syl} << (32 * sl); end endfunction
    task chk; input [511:0] name; input [63:0] got, expected; begin
        if (got === expected) pass = pass + 1;
        else begin fail = fail + 1; $display("FAIL slot %0d %0s got=%08x expected=%08x", s, name, got, expected); end
    end endtask
    task cyc; begin @(posedge clk); #1; end endtask
    task pre; begin for (k = 24; k < 48; k = k + 1) dut.gr[k] = PRE;
        dut.gr[10] = 32'hA0A0A0A0; dut.gr[11] = 32'hA1A1A1A1; dut.gr[12] = 32'hB0B0B0B0; dut.gr[13] = 32'hB1B1B1B1;
        for (k = 0; k < 4; k = k + 1) dut.dmem[k] = MW;
        for (k = 16'h3FF8; k < 16'h4000; k = k + 1) dut.dmem[k] = MW; end endtask
    reg [31:0] cl, cs;
    task wrow; input [255:0] name; input [255:0] p; input [31:0] lb, sb; begin
        pre; cl = dut.u_piu.ldbytes; cs = dut.u_piu.stbytes; run(32'h100, p);
        chk({"W ", name, ": LDBYTES"}, dut.u_piu.ldbytes - cl, lb);
        chk({"W ", name, ": STBYTES"}, dut.u_piu.stbytes - cs, sb); end endtask
    task run; input [31:0] base; input [255:0] p; begin dut.gr[8] = base; ipk = p; cyc; ipk = 0; cyc; end endtask
    initial begin
        repeat (2) @(posedge clk);
        reset = 0; start = 1; #1;
        ipk = 256'd0; cyc;
        for (s = 2; s <= 3; s = s + 1) begin
            pre; run(32'hFFFC, at(s, ldd(24, 25, 8, 0)));
            chk("TD ldd 0xFFFC: dst1 kept", dut.gr[24], PRE); chk("TD ldd 0xFFFC: dst2 kept", dut.gr[25], PRE);
            pre; run(32'hFFF8, at(s, ldq(32, 34, 8, 0)));
            for (k = 32; k < 36; k = k + 1) chk("TQ ldq 0xFFF8: destination kept", dut.gr[k], PRE);
            pre; run(32'hFFE8, at(s, ldo(40, 44, 8, 0)));
            for (k = 40; k < 48; k = k + 1) chk("TO ldo 0xFFE8: destination kept", dut.gr[k], PRE);
            pre; run(32'hFFF8, at(s, stq(10, 12, 8, 0)));
            chk("TS stq 0xFFF8: dmem[0x3FFE] kept", dut.dmem[16'h3FFE], MW);
            chk("TS stq 0xFFF8: dmem[0x3FFF] kept", dut.dmem[16'h3FFF], MW);
            chk("TS stq 0xFFF8: dmem[0] kept", dut.dmem[0], MW);
            chk("TS stq 0xFFF8: dmem[1] kept", dut.dmem[1], MW);
            wrow("ldw", at(s, mem0(`MEM_LDW, 6'd26, 6'd8)), 4, 0);
            wrow("stw", at(s, mem0(`MEM_STW, 6'd10, 6'd8)), 0, 4);
            wrow("ldh", at(s, mem0(`MEM_LDH, 6'd26, 6'd8)), 2, 0);
            wrow("ldhu", at(s, mem0(`MEM_LDHU, 6'd26, 6'd8)), 2, 0);
            wrow("sth", at(s, mem0(`MEM_STH, 6'd10, 6'd8)), 0, 2);
            wrow("ldb", at(s, mem0(`MEM_LDB, 6'd26, 6'd8)), 1, 0);
            wrow("ldbu", at(s, mem0(`MEM_LDBU, 6'd26, 6'd8)), 1, 0);
            wrow("stb", at(s, mem0(`MEM_STB, 6'd10, 6'd8)), 0, 1);
            wrow("pft", at(s, mem0(`MEM_PFT, 6'd0, 6'd8)), 0, 0);
            wrow("ldd", at(s, ldd(24, 25, 8, 0)), 8, 0);
            wrow("ldq", at(s, ldq(32, 34, 8, 0)), 16, 0);
            wrow("stq", at(s, stq(10, 12, 8, 0)), 0, 16);
            wrow("ldo", at(s, ldo(40, 44, 8, 0)), 32, 0);
        end
        $display("WIDE_ENDS: %0d passed, %0d failed", pass, fail);
        $display("RESULT: WIDE_ENDS %s", fail == 0 ? "PASSED" : "FAILED");
        $finish;
    end
endmodule
