// tb_k3b.v: round r33 K3b (reviews/contracts/cmpy.md CX-01..05, reviews/contracts/pk16.md PK-01..04, PK-06) on the
// bare core; expected values from a Python model of the contract formulas (toolchain/sim/k3b_ref.py), not from the RTL.
//   C rows  cmpy15 / cmpyc15 / cmpyr15 (0x0F imm type 11 sub 0..2) in slots 4..7: six (W, Q) pairs incl. -32768 x -32768
//   R rows  0x0F imm type 11 sub 3 / 7 and 0x42 imm type 10 / 11 write nothing; slots 0..3 never run the cmpy family
//   P rows  add2 / sub2 / hadd2 / hsub2 / packhh / packll / packhl / packlh (0x42 imm type 00) in every slot 0..7
//   F row   FP-14: a pending fadd r9 holds the next packet's hadd2 that reads it as rB (pk16.md PK-01)
//   M rows  piu.md PIU-23 (BUG-426): LDBYTES / STBYTES: ldo slot 2 + stq slot 3 add 32 / 16, sth slot 2 + ldb slot 3 add 1 / 2
// Mutants (mutate.py): CX-M1 conjugate sign, CX-M2 no rounding, CX-M3 hi / lo swapped, CX-M5 cmpyc15 = cmpy15, CX-M6 sub 3
// executes, PK-M1 hadd2 without the 17th bit, PK-M2 packhl halves swapped, PK-M3 slot 5 without the family, PK-M4 add2
// carry into the high half, PK-M6 imm type 10 executes, PIU-M23 stq counted as 4 bytes.
`timescale 1ns/1ps
`include "rvex_defs.vh"

module tb_k3b;
    reg clk = 0, reset = 1, start = 0;
    reg [255:0] i0 = 0;
    wire done0, d_req0, d_we0, d_word0, ireq0;
    wire [31:0] cyc0, d_addr0, d_wdata0;
    wire [11:0] ia0;
    integer pass = 0, fail = 0, k;
    reg [31:0] pc0;
    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(0)) dut0(
        .clk(clk), .reset(reset), .start(start), .done(done0), .cycles(cyc0),
        .d_req(d_req0), .d_we(d_we0), .d_addr(d_addr0), .d_wdata(d_wdata0), .d_word(d_word0), .d_rdata(32'h0),
        .d_ready(1'b1), .stall_cycles(), .i_req(ireq0), .i_addr(ia0), .i_rdata(i0), .i_ready(1'b1), .istall_cycles());
    always #5 clk = ~clk;

    function [31:0] op3; input [6:0] op; input [1:0] imt; input [5:0] d, a, b; input [2:0] sub; begin
        op3 = {op, imt, d, a, b, sub, 2'b00}; end endfunction
    function [31:0] rr; input [6:0] op; input [5:0] d, a, b; begin rr = {op, 2'b00, d, a, b, 5'b0}; end endfunction
    function [255:0] pk; input [31:0] s7, s6, s5, s4, s3, s2, s1, s0; begin pk = {s7, s6, s5, s4, s3, s2, s1, s0}; end endfunction
    // memory forms at offset 0: ldo (quads [22:19] / [10:7]), stq (pairs [22:18] / [10:6]), ldb / sth (rD or data [22:17])
    function [31:0] ldo0; input [5:0] qa, qb, b; begin ldo0 = {`MEM_LDO, 2'b00, qa[5:2], 2'b00, b, qb[5:2], 5'b0, 2'b00}; end endfunction
    function [31:0] stq0; input [5:0] pa, pb, b; begin stq0 = {`MEM_STQ, 2'b00, pa[5:1], 1'b0, b, pb[5:1], 1'b0, 3'b0, 2'b00}; end endfunction
    function [31:0] mem0; input [6:0] op; input [5:0] d, b; begin mem0 = {op, `NO_IMM, d, b, 9'd0, 2'b00}; end endfunction
    task chk; input [511:0] name; input [63:0] got, expected; begin
        if (got === expected) begin pass = pass + 1; $display("PASS %0s got=%08x", name, got); end
        else begin fail = fail + 1; $display("FAIL %0s got=%08x expected=%08x", name, got, expected); end
    end endtask
    task cyc; begin @(posedge clk); #1; end endtask
    reg [11:0] pcw;
    task hold0; integer w; begin pcw = ia0; w = 0;
        while (ia0 == pcw && w < 12) begin cyc; w = w + 1; end
        // Codex R62-04 class (RR-11): a packet that never commits is a TIMEOUT, not a later value failure
        if (ia0 == pcw) begin fail = fail + 1; $display("TIMEOUT tb_k3b: the packet at %0d never committed (hold0)", pcw); end end endtask
    task mark; begin for (k = 20; k < 32; k = k + 1) dut0.gr[k] = 32'hCAFE0000 + k; end endtask

    initial begin
        repeat (2) @(posedge clk);
        reset = 0; start = 1; #1;
        i0 = 256'd0; cyc;
        // C0 W = 7fff0000, Q = 0fa0f060
        mark; dut0.gr[8] = 32'h7fff0000; dut0.gr[9] = 32'h0fa0f060;
        i0 = pk(op3(`SQ_SIMD4, 2'b11, 6'd23, 6'd8, 6'd9, 3'd0), op3(`SQ_SIMD4, 2'b11, 6'd22, 6'd8, 6'd9, 3'd2), op3(`SQ_SIMD4, 2'b11, 6'd21, 6'd8, 6'd9, 3'd1), op3(`SQ_SIMD4, 2'b11, 6'd20, 6'd8, 6'd9, 3'd0), 0, 0, 0, 0); cyc; i0 = 0; cyc;
        chk("C0 cmpy15 slot 4", dut0.gr[20], 32'h0f9ff060);
        chk("C0 cmpyc15 slot 5", dut0.gr[21], 32'h0f9f0f9f);
        chk("C0 cmpyr15 slot 6", dut0.gr[22], 32'h0fa0f060);
        chk("C0 cmpy15 slot 7", dut0.gr[23], 32'h0f9ff060);
        // C1 W = 5a82a57e, Q = f0601234
        mark; dut0.gr[8] = 32'h5a82a57e; dut0.gr[9] = 32'hf0601234;
        i0 = pk(op3(`SQ_SIMD4, 2'b11, 6'd23, 6'd8, 6'd9, 3'd0), op3(`SQ_SIMD4, 2'b11, 6'd22, 6'd8, 6'd9, 3'd2), op3(`SQ_SIMD4, 2'b11, 6'd21, 6'd8, 6'd9, 3'd1), op3(`SQ_SIMD4, 2'b11, 6'd20, 6'd8, 6'd9, 3'd0), 0, 0, 0, 0); cyc; i0 = 0; cyc;
        chk("C1 cmpy15 slot 4", dut0.gr[20], 32'h01d217eb);
        chk("C1 cmpyc15 slot 5", dut0.gr[21], 32'he814fe2d);
        chk("C1 cmpyr15 slot 6", dut0.gr[22], 32'h01d317eb);
        chk("C1 cmpy15 slot 7", dut0.gr[23], 32'h01d217eb);
        // C2 W = 80008000, Q = 80008000
        mark; dut0.gr[8] = 32'h80008000; dut0.gr[9] = 32'h80008000;
        i0 = pk(op3(`SQ_SIMD4, 2'b11, 6'd23, 6'd8, 6'd9, 3'd0), op3(`SQ_SIMD4, 2'b11, 6'd22, 6'd8, 6'd9, 3'd2), op3(`SQ_SIMD4, 2'b11, 6'd21, 6'd8, 6'd9, 3'd1), op3(`SQ_SIMD4, 2'b11, 6'd20, 6'd8, 6'd9, 3'd0), 0, 0, 0, 0); cyc; i0 = 0; cyc;
        chk("C2 cmpy15 slot 4", dut0.gr[20], 32'h00000000);
        chk("C2 cmpyc15 slot 5", dut0.gr[21], 32'h00000000);
        chk("C2 cmpyr15 slot 6", dut0.gr[22], 32'h00000000);
        chk("C2 cmpy15 slot 7", dut0.gr[23], 32'h00000000);
        // C3 W = 7fff7fff, Q = 80007fff
        mark; dut0.gr[8] = 32'h7fff7fff; dut0.gr[9] = 32'h80007fff;
        i0 = pk(op3(`SQ_SIMD4, 2'b11, 6'd23, 6'd8, 6'd9, 3'd0), op3(`SQ_SIMD4, 2'b11, 6'd22, 6'd8, 6'd9, 3'd2), op3(`SQ_SIMD4, 2'b11, 6'd21, 6'd8, 6'd9, 3'd1), op3(`SQ_SIMD4, 2'b11, 6'd20, 6'd8, 6'd9, 3'd0), 0, 0, 0, 0); cyc; i0 = 0; cyc;
        chk("C3 cmpy15 slot 4", dut0.gr[20], 32'h0002ffff);
        chk("C3 cmpyc15 slot 5", dut0.gr[21], 32'hffff0002);
        chk("C3 cmpyr15 slot 6", dut0.gr[22], 32'h0003ffff);
        chk("C3 cmpy15 slot 7", dut0.gr[23], 32'h0002ffff);
        // C4 W = 00010001, Q = ffffffff
        mark; dut0.gr[8] = 32'h00010001; dut0.gr[9] = 32'hffffffff;
        i0 = pk(op3(`SQ_SIMD4, 2'b11, 6'd23, 6'd8, 6'd9, 3'd0), op3(`SQ_SIMD4, 2'b11, 6'd22, 6'd8, 6'd9, 3'd2), op3(`SQ_SIMD4, 2'b11, 6'd21, 6'd8, 6'd9, 3'd1), op3(`SQ_SIMD4, 2'b11, 6'd20, 6'd8, 6'd9, 3'd0), 0, 0, 0, 0); cyc; i0 = 0; cyc;
        chk("C4 cmpy15 slot 4", dut0.gr[20], 32'h0000ffff);
        chk("C4 cmpyc15 slot 5", dut0.gr[21], 32'hffff0000);
        chk("C4 cmpyr15 slot 6", dut0.gr[22], 32'h00000000);
        chk("C4 cmpy15 slot 7", dut0.gr[23], 32'h0000ffff);
        // C5 W = 30fbcf05, Q = 7fff8001
        mark; dut0.gr[8] = 32'h30fbcf05; dut0.gr[9] = 32'h7fff8001;
        i0 = pk(op3(`SQ_SIMD4, 2'b11, 6'd23, 6'd8, 6'd9, 3'd0), op3(`SQ_SIMD4, 2'b11, 6'd22, 6'd8, 6'd9, 3'd2), op3(`SQ_SIMD4, 2'b11, 6'd21, 6'd8, 6'd9, 3'd1), op3(`SQ_SIMD4, 2'b11, 6'd20, 6'd8, 6'd9, 3'd0), 0, 0, 0, 0); cyc; i0 = 0; cyc;
        chk("C5 cmpy15 slot 4", dut0.gr[20], 32'h00009e0a);
        chk("C5 cmpyc15 slot 5", dut0.gr[21], 32'h61f50000);
        chk("C5 cmpyr15 slot 6", dut0.gr[22], 32'h00009e0b);
        chk("C5 cmpy15 slot 7", dut0.gr[23], 32'h00009e0a);
        // R rows
        mark; dut0.gr[8] = 32'h7FFF0000; dut0.gr[9] = 32'h0FA0F060;
        i0 = pk(op3(`SQ_SIMD4, 2'b11, 6'd23, 6'd8, 6'd9, 3'd7), op3(`SQ_SIMD4, 2'b11, 6'd22, 6'd8, 6'd9, 3'd3),
                op3(`ALU_ASRPK, 2'b11, 6'd21, 6'd8, 6'd9, 3'd0), op3(`ALU_ASRPK, 2'b10, 6'd20, 6'd8, 6'd9, 3'd0),
                op3(`SQ_SIMD4, 2'b11, 6'd27, 6'd8, 6'd9, 3'd0), op3(`SQ_SIMD4, 2'b11, 6'd26, 6'd8, 6'd9, 3'd0),
                op3(`SQ_SIMD4, 2'b11, 6'd25, 6'd8, 6'd9, 3'd0), op3(`SQ_SIMD4, 2'b11, 6'd24, 6'd8, 6'd9, 3'd0)); cyc; i0 = 0; cyc;
        chk("R cmpy family sub 7 writes nothing (slot 7)", dut0.gr[23], 32'hCAFE0017);
        chk("R cmpy family sub 3 writes nothing (slot 6)", dut0.gr[22], 32'hCAFE0016);
        chk("R 0x42 imm type 11 writes nothing (slot 5)", dut0.gr[21], 32'hCAFE0015);
        chk("R 0x42 imm type 10 writes nothing (slot 4)", dut0.gr[20], 32'hCAFE0014);
        for (k = 0; k < 4; k = k + 1) chk("R cmpy15 in slot 0..3 writes nothing", dut0.gr[24 + k], 32'hCAFE0018 + k);
        // P0 A = 7fff8000, B = 00018000: the eight sub-ops in slots 0..7 (sub k in slot k), then rotated by 4
        mark; dut0.gr[8] = 32'h7fff8000; dut0.gr[9] = 32'h00018000;
        i0 = pk(op3(`ALU_ASRPK, 2'b00, 6'd27, 6'd8, 6'd9, 3'd7), op3(`ALU_ASRPK, 2'b00, 6'd26, 6'd8, 6'd9, 3'd6), op3(`ALU_ASRPK, 2'b00, 6'd25, 6'd8, 6'd9, 3'd5), op3(`ALU_ASRPK, 2'b00, 6'd24, 6'd8, 6'd9, 3'd4), op3(`ALU_ASRPK, 2'b00, 6'd23, 6'd8, 6'd9, 3'd3), op3(`ALU_ASRPK, 2'b00, 6'd22, 6'd8, 6'd9, 3'd2), op3(`ALU_ASRPK, 2'b00, 6'd21, 6'd8, 6'd9, 3'd1), op3(`ALU_ASRPK, 2'b00, 6'd20, 6'd8, 6'd9, 3'd0)); cyc; i0 = 0; cyc;
        chk("P0 sub 0 slot 0", dut0.gr[20], 32'h80000000);
        chk("P0 sub 1 slot 1", dut0.gr[21], 32'h7ffe0000);
        chk("P0 sub 2 slot 2", dut0.gr[22], 32'h40008000);
        chk("P0 sub 3 slot 3", dut0.gr[23], 32'h3fff0000);
        chk("P0 sub 4 slot 4", dut0.gr[24], 32'h7fff0001);
        chk("P0 sub 5 slot 5", dut0.gr[25], 32'h80008000);
        chk("P0 sub 6 slot 6", dut0.gr[26], 32'h7fff8000);
        chk("P0 sub 7 slot 7", dut0.gr[27], 32'h80000001);
        mark; dut0.gr[8] = 32'h7fff8000; dut0.gr[9] = 32'h00018000;
        i0 = pk(op3(`ALU_ASRPK, 2'b00, 6'd27, 6'd8, 6'd9, 3'd3), op3(`ALU_ASRPK, 2'b00, 6'd26, 6'd8, 6'd9, 3'd2), op3(`ALU_ASRPK, 2'b00, 6'd25, 6'd8, 6'd9, 3'd1), op3(`ALU_ASRPK, 2'b00, 6'd24, 6'd8, 6'd9, 3'd0), op3(`ALU_ASRPK, 2'b00, 6'd23, 6'd8, 6'd9, 3'd7), op3(`ALU_ASRPK, 2'b00, 6'd22, 6'd8, 6'd9, 3'd6), op3(`ALU_ASRPK, 2'b00, 6'd21, 6'd8, 6'd9, 3'd5), op3(`ALU_ASRPK, 2'b00, 6'd20, 6'd8, 6'd9, 3'd4)); cyc; i0 = 0; cyc;
        chk("P0 sub 4 slot 0", dut0.gr[20], 32'h7fff0001);
        chk("P0 sub 5 slot 1", dut0.gr[21], 32'h80008000);
        chk("P0 sub 6 slot 2", dut0.gr[22], 32'h7fff8000);
        chk("P0 sub 7 slot 3", dut0.gr[23], 32'h80000001);
        chk("P0 sub 0 slot 4", dut0.gr[24], 32'h80000000);
        chk("P0 sub 1 slot 5", dut0.gr[25], 32'h7ffe0000);
        chk("P0 sub 2 slot 6", dut0.gr[26], 32'h40008000);
        chk("P0 sub 3 slot 7", dut0.gr[27], 32'h3fff0000);
        // P1 A = 12345678, B = 9abcdef0: the eight sub-ops in slots 0..7 (sub k in slot k), then rotated by 4
        mark; dut0.gr[8] = 32'h12345678; dut0.gr[9] = 32'h9abcdef0;
        i0 = pk(op3(`ALU_ASRPK, 2'b00, 6'd27, 6'd8, 6'd9, 3'd7), op3(`ALU_ASRPK, 2'b00, 6'd26, 6'd8, 6'd9, 3'd6), op3(`ALU_ASRPK, 2'b00, 6'd25, 6'd8, 6'd9, 3'd5), op3(`ALU_ASRPK, 2'b00, 6'd24, 6'd8, 6'd9, 3'd4), op3(`ALU_ASRPK, 2'b00, 6'd23, 6'd8, 6'd9, 3'd3), op3(`ALU_ASRPK, 2'b00, 6'd22, 6'd8, 6'd9, 3'd2), op3(`ALU_ASRPK, 2'b00, 6'd21, 6'd8, 6'd9, 3'd1), op3(`ALU_ASRPK, 2'b00, 6'd20, 6'd8, 6'd9, 3'd0)); cyc; i0 = 0; cyc;
        chk("P1 sub 0 slot 0", dut0.gr[20], 32'hacf03568);
        chk("P1 sub 1 slot 1", dut0.gr[21], 32'h77787788);
        chk("P1 sub 2 slot 2", dut0.gr[22], 32'hd6781ab4);
        chk("P1 sub 3 slot 3", dut0.gr[23], 32'h3bbc3bc4);
        chk("P1 sub 4 slot 4", dut0.gr[24], 32'h12349abc);
        chk("P1 sub 5 slot 5", dut0.gr[25], 32'h5678def0);
        chk("P1 sub 6 slot 6", dut0.gr[26], 32'h1234def0);
        chk("P1 sub 7 slot 7", dut0.gr[27], 32'h56789abc);
        mark; dut0.gr[8] = 32'h12345678; dut0.gr[9] = 32'h9abcdef0;
        i0 = pk(op3(`ALU_ASRPK, 2'b00, 6'd27, 6'd8, 6'd9, 3'd3), op3(`ALU_ASRPK, 2'b00, 6'd26, 6'd8, 6'd9, 3'd2), op3(`ALU_ASRPK, 2'b00, 6'd25, 6'd8, 6'd9, 3'd1), op3(`ALU_ASRPK, 2'b00, 6'd24, 6'd8, 6'd9, 3'd0), op3(`ALU_ASRPK, 2'b00, 6'd23, 6'd8, 6'd9, 3'd7), op3(`ALU_ASRPK, 2'b00, 6'd22, 6'd8, 6'd9, 3'd6), op3(`ALU_ASRPK, 2'b00, 6'd21, 6'd8, 6'd9, 3'd5), op3(`ALU_ASRPK, 2'b00, 6'd20, 6'd8, 6'd9, 3'd4)); cyc; i0 = 0; cyc;
        chk("P1 sub 4 slot 0", dut0.gr[20], 32'h12349abc);
        chk("P1 sub 5 slot 1", dut0.gr[21], 32'h5678def0);
        chk("P1 sub 6 slot 2", dut0.gr[22], 32'h1234def0);
        chk("P1 sub 7 slot 3", dut0.gr[23], 32'h56789abc);
        chk("P1 sub 0 slot 4", dut0.gr[24], 32'hacf03568);
        chk("P1 sub 1 slot 5", dut0.gr[25], 32'h77787788);
        chk("P1 sub 2 slot 6", dut0.gr[26], 32'hd6781ab4);
        chk("P1 sub 3 slot 7", dut0.gr[27], 32'h3bbc3bc4);
        // P2 A = 80008000, B = 80008000: the eight sub-ops in slots 0..7 (sub k in slot k), then rotated by 4
        mark; dut0.gr[8] = 32'h80008000; dut0.gr[9] = 32'h80008000;
        i0 = pk(op3(`ALU_ASRPK, 2'b00, 6'd27, 6'd8, 6'd9, 3'd7), op3(`ALU_ASRPK, 2'b00, 6'd26, 6'd8, 6'd9, 3'd6), op3(`ALU_ASRPK, 2'b00, 6'd25, 6'd8, 6'd9, 3'd5), op3(`ALU_ASRPK, 2'b00, 6'd24, 6'd8, 6'd9, 3'd4), op3(`ALU_ASRPK, 2'b00, 6'd23, 6'd8, 6'd9, 3'd3), op3(`ALU_ASRPK, 2'b00, 6'd22, 6'd8, 6'd9, 3'd2), op3(`ALU_ASRPK, 2'b00, 6'd21, 6'd8, 6'd9, 3'd1), op3(`ALU_ASRPK, 2'b00, 6'd20, 6'd8, 6'd9, 3'd0)); cyc; i0 = 0; cyc;
        chk("P2 sub 0 slot 0", dut0.gr[20], 32'h00000000);
        chk("P2 sub 1 slot 1", dut0.gr[21], 32'h00000000);
        chk("P2 sub 2 slot 2", dut0.gr[22], 32'h80008000);
        chk("P2 sub 3 slot 3", dut0.gr[23], 32'h00000000);
        chk("P2 sub 4 slot 4", dut0.gr[24], 32'h80008000);
        chk("P2 sub 5 slot 5", dut0.gr[25], 32'h80008000);
        chk("P2 sub 6 slot 6", dut0.gr[26], 32'h80008000);
        chk("P2 sub 7 slot 7", dut0.gr[27], 32'h80008000);
        mark; dut0.gr[8] = 32'h80008000; dut0.gr[9] = 32'h80008000;
        i0 = pk(op3(`ALU_ASRPK, 2'b00, 6'd27, 6'd8, 6'd9, 3'd3), op3(`ALU_ASRPK, 2'b00, 6'd26, 6'd8, 6'd9, 3'd2), op3(`ALU_ASRPK, 2'b00, 6'd25, 6'd8, 6'd9, 3'd1), op3(`ALU_ASRPK, 2'b00, 6'd24, 6'd8, 6'd9, 3'd0), op3(`ALU_ASRPK, 2'b00, 6'd23, 6'd8, 6'd9, 3'd7), op3(`ALU_ASRPK, 2'b00, 6'd22, 6'd8, 6'd9, 3'd6), op3(`ALU_ASRPK, 2'b00, 6'd21, 6'd8, 6'd9, 3'd5), op3(`ALU_ASRPK, 2'b00, 6'd20, 6'd8, 6'd9, 3'd4)); cyc; i0 = 0; cyc;
        chk("P2 sub 4 slot 0", dut0.gr[20], 32'h80008000);
        chk("P2 sub 5 slot 1", dut0.gr[21], 32'h80008000);
        chk("P2 sub 6 slot 2", dut0.gr[22], 32'h80008000);
        chk("P2 sub 7 slot 3", dut0.gr[23], 32'h80008000);
        chk("P2 sub 0 slot 4", dut0.gr[24], 32'h00000000);
        chk("P2 sub 1 slot 5", dut0.gr[25], 32'h00000000);
        chk("P2 sub 2 slot 6", dut0.gr[26], 32'h80008000);
        chk("P2 sub 3 slot 7", dut0.gr[27], 32'h00000000);
        // P3 A = ffff0001, B = 0001ffff: the eight sub-ops in slots 0..7 (sub k in slot k), then rotated by 4
        mark; dut0.gr[8] = 32'hffff0001; dut0.gr[9] = 32'h0001ffff;
        i0 = pk(op3(`ALU_ASRPK, 2'b00, 6'd27, 6'd8, 6'd9, 3'd7), op3(`ALU_ASRPK, 2'b00, 6'd26, 6'd8, 6'd9, 3'd6), op3(`ALU_ASRPK, 2'b00, 6'd25, 6'd8, 6'd9, 3'd5), op3(`ALU_ASRPK, 2'b00, 6'd24, 6'd8, 6'd9, 3'd4), op3(`ALU_ASRPK, 2'b00, 6'd23, 6'd8, 6'd9, 3'd3), op3(`ALU_ASRPK, 2'b00, 6'd22, 6'd8, 6'd9, 3'd2), op3(`ALU_ASRPK, 2'b00, 6'd21, 6'd8, 6'd9, 3'd1), op3(`ALU_ASRPK, 2'b00, 6'd20, 6'd8, 6'd9, 3'd0)); cyc; i0 = 0; cyc;
        chk("P3 sub 0 slot 0", dut0.gr[20], 32'h00000000);
        chk("P3 sub 1 slot 1", dut0.gr[21], 32'hfffe0002);
        chk("P3 sub 2 slot 2", dut0.gr[22], 32'h00000000);
        chk("P3 sub 3 slot 3", dut0.gr[23], 32'hffff0001);
        chk("P3 sub 4 slot 4", dut0.gr[24], 32'hffff0001);
        chk("P3 sub 5 slot 5", dut0.gr[25], 32'h0001ffff);
        chk("P3 sub 6 slot 6", dut0.gr[26], 32'hffffffff);
        chk("P3 sub 7 slot 7", dut0.gr[27], 32'h00010001);
        mark; dut0.gr[8] = 32'hffff0001; dut0.gr[9] = 32'h0001ffff;
        i0 = pk(op3(`ALU_ASRPK, 2'b00, 6'd27, 6'd8, 6'd9, 3'd3), op3(`ALU_ASRPK, 2'b00, 6'd26, 6'd8, 6'd9, 3'd2), op3(`ALU_ASRPK, 2'b00, 6'd25, 6'd8, 6'd9, 3'd1), op3(`ALU_ASRPK, 2'b00, 6'd24, 6'd8, 6'd9, 3'd0), op3(`ALU_ASRPK, 2'b00, 6'd23, 6'd8, 6'd9, 3'd7), op3(`ALU_ASRPK, 2'b00, 6'd22, 6'd8, 6'd9, 3'd6), op3(`ALU_ASRPK, 2'b00, 6'd21, 6'd8, 6'd9, 3'd5), op3(`ALU_ASRPK, 2'b00, 6'd20, 6'd8, 6'd9, 3'd4)); cyc; i0 = 0; cyc;
        chk("P3 sub 4 slot 0", dut0.gr[20], 32'hffff0001);
        chk("P3 sub 5 slot 1", dut0.gr[21], 32'h0001ffff);
        chk("P3 sub 6 slot 2", dut0.gr[22], 32'hffffffff);
        chk("P3 sub 7 slot 3", dut0.gr[23], 32'h00010001);
        chk("P3 sub 0 slot 4", dut0.gr[24], 32'h00000000);
        chk("P3 sub 1 slot 5", dut0.gr[25], 32'hfffe0002);
        chk("P3 sub 2 slot 6", dut0.gr[26], 32'h00000000);
        chk("P3 sub 3 slot 7", dut0.gr[27], 32'hffff0001);
        // F row: a pending fadd r9 holds the hadd2 that reads r9 as rB
        mark; dut0.gr[4] = 32'h3FC00000; dut0.gr[5] = 32'h40100000; dut0.gr[8] = 32'h00020004;
        i0 = pk(0, 0, 0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 0, 0, 0, 0); cyc;
        pc0 = dut0.u_piu.fpstall;
        i0 = pk(0, 0, 0, 0, 0, 0, 0, op3(`ALU_ASRPK, 2'b00, 6'd20, 6'd8, 6'd9, 3'd2)); hold0; i0 = 0; repeat (2) cyc;
        chk("F hadd2 with rB = r9 held by a pending r9", dut0.u_piu.fpstall, pc0 + 1);
        chk("F hadd2 reads the FP result (3.75)", dut0.gr[20], 32'h20390002);
        // M rows: PIU-23 byte counters (dmem words 16.. as scratch, r8 = 64)
        dut0.gr[8] = 32'd64; pc0 = dut0.u_piu.ldbytes; k = dut0.u_piu.stbytes;
        i0 = pk(0, 0, 0, 0, stq0(6'd10, 6'd12, 6'd8), ldo0(6'd36, 6'd40, 6'd8), 0, 0); cyc; i0 = 0; cyc;
        chk("M PIU-23 ldo adds 32 load bytes", dut0.u_piu.ldbytes - pc0, 32);
        chk("M PIU-23 stq adds 16 store bytes", dut0.u_piu.stbytes - k, 16);
        pc0 = dut0.u_piu.ldbytes; k = dut0.u_piu.stbytes;
        i0 = pk(0, 0, 0, 0, mem0(`MEM_LDB, 6'd30, 6'd8), mem0(`MEM_STH, 6'd11, 6'd8), 0, 0); cyc; i0 = 0; cyc;
        chk("M PIU-23 ldb adds 1 load byte", dut0.u_piu.ldbytes - pc0, 1);
        chk("M PIU-23 sth adds 2 store bytes", dut0.u_piu.stbytes - k, 2);
        $display("K3B: %0d passed, %0d failed", pass, fail);
        $display("RESULT: K3B %s", fail == 0 ? "PASSED" : "FAILED");
        $finish;
    end
endmodule
