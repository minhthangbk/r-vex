// tb_k3a.v: round r33 K3a (reviews/contracts/stq.md SQS-01..06, reviews/contracts/asrpk.md AP-01..05) on the core.
// Bare core (dut0, internal dmem):
//   B1 stq slot 3 0[r8 = 16] <- r10:r11, r12:r13: words 4..7, word 8 untouched     (SQS-02)
//   B2 stq slot 2 -16[r8 = 48] <- r12:r13, r10:r11: words 8..11, pair A first        (SQS-01 offset, slot 2)
//   B3 stq misaligned (r8 = 18): nothing written, PIU MISALIGN + 1, PIU ST + 1       (SQS-03, SQS-07)
//   B4 stq word 3 in the I/O page (r8 = 0xFDF4): nothing written                     (SQS-04)
//   B3s / B4s the B3 / B4 stq in slot 2 (r33 5a gate 2 F1, BUG-463: the slot-2 guards stq_ok2 and the misal2 term)
//   B5 stq slot 3 of words 4..7 beside ldw slot 2 of word 5: the load reads the old word (SQS-05, MEM2-03)
//   B6 asrpk r8:r9 >> 15 in every slot 0..7                                          (AP-02, AP-03)
//   B7 asrpk >> 0 / >> 31: each half truncated, arithmetic                           (AP-02)
//   B8 asrpk odd rA, mode 01, imm type 10: nothing written (imm type 00: pk16.md)     (AP-04, PK-06)
//   B9 FP-14: fadd r8 / fadd r9 pending -> the next packet's asrpk of r8:r9 is held one cycle and reads the result;
//      fadd r10 pending -> not held                                                   (AP-05)
//   B10 FP-14: fadd r11 pending -> the next packet's stq with pair A r10:r11 is held one cycle (SQS-08)
// EXT core (dut1, the D port):
//   E1 stq slot 3: four write accesses, words 0..3 in order, d_word set, data r10..r13 (SQS-06)
//   E2 stq slot 2 + ldw slot 3 of its word 1: the load is presented first (SQS-05 / MEM2-04 order)
// Mutants (mutate.py): SQS-M1 pairs swapped (B1), SQS-M2 misaligned writes (B3), SQS-M3 load sees the new word (B5),
// SQS-M5 PIU ST not counted (B3), SQS-M6 interlock without the stq fields (B10), SQS-M8 EXT order (E1), AP-M1 halves
// swapped (B6), AP-M2 logical shift (B7), AP-M3 shift u5 - 1 (B6), AP-M4 rA + 1 not read (B6), AP-M5 reserved mode
// writes (B8), AP-M6 fhit without the pair term (B9), SQS-M17 / M19 slot-2 misaligned writes / not counted (B3s),
// SQS-M18 slot 2 writes the I/O page (B4s).
`timescale 1ns/1ps
`include "rvex_defs.vh"

module tb_k3a;
    reg clk = 0, reset = 1, start = 0;
    reg [255:0] i0 = 0, i1 = 0;
    wire done0, done1, d_req1, d_we1, d_word1, d_req0, d_we0, d_word0, ireq0, ireq1;
    wire [31:0] cyc0, cyc1, d_addr1, d_wdata1, d_addr0, d_wdata0;
    wire [11:0] ia0, ia1;
    integer pass = 0, fail = 0, k;
    reg [31:0] pc0;
    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(0)) dut0(
        .clk(clk), .reset(reset), .start(start), .done(done0), .cycles(cyc0),
        .d_req(d_req0), .d_we(d_we0), .d_addr(d_addr0), .d_wdata(d_wdata0), .d_word(d_word0), .d_rdata(32'h0),
        .d_ready(1'b1), .stall_cycles(), .i_req(ireq0), .i_addr(ia0), .i_rdata(i0), .i_ready(1'b1), .istall_cycles());
    // EXT core: record the D-port accesses (address, data, write, word)
    reg [31:0] ea [0:15]; reg [31:0] ed [0:15]; reg ew [0:15]; reg eword [0:15]; integer ne = 0;
    always @(posedge clk) if (d_req1 && ne < 16) begin ea[ne] = d_addr1; ed[ne] = d_wdata1; ew[ne] = d_we1; eword[ne] = d_word1; ne = ne + 1; end
    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(1)) dut1(
        .clk(clk), .reset(reset), .start(start), .done(done1), .cycles(cyc1),
        .d_req(d_req1), .d_we(d_we1), .d_addr(d_addr1), .d_wdata(d_wdata1), .d_word(d_word1), .d_rdata(32'h5A5A5A5A),
        .d_ready(1'b1), .stall_cycles(), .i_req(ireq1), .i_addr(ia1), .i_rdata(i1), .i_ready(1'b1), .istall_cycles());
    always #5 clk = ~clk;

    function [31:0] rr; input [6:0] op; input [5:0] d, a, b; begin rr = {op, 2'b00, d, a, b, 5'b0}; end endfunction
    function [31:0] ldw; input [5:0] d, b; input [8:0] off; begin ldw = {`MEM_LDW, `NO_IMM, d, b, off, 2'b0}; end endfunction
    // stq / ldq P2 template: offset / 4 = {[24:23], [17], [5], [4:2]} (signed)
    function [31:0] stq; input [5:0] pa, pb, b; input integer off; reg [6:0] o; begin o = off / 4;
        stq = {`MEM_STQ, o[6:5], pa[5:1], o[4], b, pb[5:1], o[3], o[2:0], 2'b00}; end endfunction
    function [31:0] asrpk; input [5:0] d, a; input [4:0] u; input [1:0] mode, imt; begin
        asrpk = {`ALU_ASRPK, imt, d, a, 2'b00, mode, u, 2'b00}; end endfunction
    function [255:0] pk; input [31:0] s7, s6, s5, s4, s3, s2, s1, s0; begin pk = {s7, s6, s5, s4, s3, s2, s1, s0}; end endfunction
    task chk; input [511:0] name; input [63:0] got, expected; begin
        if (got === expected) begin pass = pass + 1; $display("PASS %0s got=%08x", name, got); end
        else begin fail = fail + 1; $display("FAIL %0s got=%08x expected=%08x", name, got, expected); end
    end endtask
    task cyc; begin @(posedge clk); #1; end endtask
    reg [11:0] pcw;
    task hold0; integer w; begin pcw = ia0; w = 0;
        while (ia0 == pcw && w < 12) begin cyc; w = w + 1; end
        // Codex R62-04 class (RR-11): a packet that never commits is a TIMEOUT, not a later value failure
        if (ia0 == pcw) begin fail = fail + 1; $display("TIMEOUT tb_k3a: the packet at %0d never committed (hold0)", pcw); end end endtask
    reg [11:0] pcw1;
    task hold1; integer w; begin pcw1 = ia1; w = 0;
        while (ia1 == pcw1 && w < 20) begin cyc; w = w + 1; end
        // Codex R62-04 class (RR-11): a packet that never commits is a TIMEOUT, not a later value failure
        if (ia1 == pcw1) begin fail = fail + 1; $display("TIMEOUT tb_k3a: the packet at %0d never committed (hold1)", pcw1); end end endtask
    task regs; begin   // r8..r13 of both cores
        dut0.gr[10] = 32'hA0A0A0A0; dut0.gr[11] = 32'hA1A1A1A1; dut0.gr[12] = 32'hB0B0B0B0; dut0.gr[13] = 32'hB1B1B1B1;
        dut1.gr[10] = 32'hA0A0A0A0; dut1.gr[11] = 32'hA1A1A1A1; dut1.gr[12] = 32'hB0B0B0B0; dut1.gr[13] = 32'hB1B1B1B1;
    end endtask
    task clr; begin for (k = 0; k < 16; k = k + 1) dut0.dmem[k] = 32'h11111111 * k; end endtask

    initial begin
        repeat (2) @(posedge clk);
        reset = 0; start = 1; #1;
        i0 = 256'd0; i1 = 256'd0; cyc;
        regs; clr;
        // B1
        dut0.gr[8] = 16;
        i0 = pk(0, 0, 0, 0, stq(10, 12, 8, 0), 0, 0, 0); cyc; i0 = 0; cyc;
        chk("B1 stq word 4 = r10", dut0.dmem[4], 32'hA0A0A0A0);
        chk("B1 stq word 5 = r11", dut0.dmem[5], 32'hA1A1A1A1);
        chk("B1 stq word 6 = r12", dut0.dmem[6], 32'hB0B0B0B0);
        chk("B1 stq word 7 = r13", dut0.dmem[7], 32'hB1B1B1B1);
        chk("B1 word 8 untouched", dut0.dmem[8], 32'h88888888);
        // B2
        clr; dut0.gr[8] = 48;
        i0 = pk(0, 0, 0, 0, 0, stq(12, 10, 8, -16), 0, 0); cyc; i0 = 0; cyc;
        chk("B2 slot 2 offset -16: word 8 = r12", dut0.dmem[8], 32'hB0B0B0B0);
        chk("B2 word 9 = r13", dut0.dmem[9], 32'hB1B1B1B1);
        chk("B2 word 10 = r10", dut0.dmem[10], 32'hA0A0A0A0);
        chk("B2 word 11 = r11", dut0.dmem[11], 32'hA1A1A1A1);
        chk("B2 word 7 untouched", dut0.dmem[7], 32'h77777777);
        // B3
        clr; dut0.gr[8] = 18; pc0 = dut0.u_piu.misalign; k = dut0.u_piu.st;
        i0 = pk(0, 0, 0, 0, stq(10, 12, 8, 0), 0, 0, 0); cyc; i0 = 0; cyc;
        chk("B3 misaligned: word 4 untouched", dut0.dmem[4], 32'h44444444);
        chk("B3 misaligned: word 5 untouched", dut0.dmem[5], 32'h55555555);
        chk("B3 PIU MISALIGN + 1", dut0.u_piu.misalign, pc0 + 1);
        chk("B3 PIU ST + 1", dut0.u_piu.st, k + 1);
        // B4
        clr; dut0.gr[8] = 32'hFDF4; for (k = 0; k < 4; k = k + 1) dut0.dmem[(16'hFDF4 >> 2) + k] = 32'hD0D0D0D0;
        i0 = pk(0, 0, 0, 0, stq(10, 12, 8, 0), 0, 0, 0); cyc; i0 = 0; cyc;
        chk("B4 I/O page: word 0xFDF4 untouched", dut0.dmem[16'hFDF4 >> 2], 32'hD0D0D0D0);
        chk("B4 I/O page: word 0xFDF8 untouched", dut0.dmem[(16'hFDF4 >> 2) + 1], 32'hD0D0D0D0);
        // B3s: B3 in slot 2
        clr; dut0.gr[8] = 18; pc0 = dut0.u_piu.misalign; k = dut0.u_piu.st;
        i0 = pk(0, 0, 0, 0, 0, stq(10, 12, 8, 0), 0, 0); cyc; i0 = 0; cyc;
        chk("B3s slot 2 misaligned: word 4 untouched", dut0.dmem[4], 32'h44444444);
        chk("B3s slot 2 misaligned: word 5 untouched", dut0.dmem[5], 32'h55555555);
        chk("B3s slot 2 PIU MISALIGN + 1", dut0.u_piu.misalign, pc0 + 1);
        chk("B3s slot 2 PIU ST + 1", dut0.u_piu.st, k + 1);
        // B4s: B4 in slot 2
        clr; dut0.gr[8] = 32'hFDF4; for (k = 0; k < 4; k = k + 1) dut0.dmem[(16'hFDF4 >> 2) + k] = 32'hD0D0D0D0;
        i0 = pk(0, 0, 0, 0, 0, stq(10, 12, 8, 0), 0, 0); cyc; i0 = 0; cyc;
        chk("B4s slot 2 I/O page: word 0xFDF4 untouched", dut0.dmem[16'hFDF4 >> 2], 32'hD0D0D0D0);
        chk("B4s slot 2 I/O page: word 0xFDF8 untouched", dut0.dmem[(16'hFDF4 >> 2) + 1], 32'hD0D0D0D0);
        // B5
        clr; dut0.gr[8] = 16; dut0.gr[20] = 0;
        i0 = pk(0, 0, 0, 0, stq(10, 12, 8, 0), ldw(20, 0, 20), 0, 0); cyc; i0 = 0; cyc;
        chk("B5 ldw of word 5 beside the stq reads the old word", dut0.gr[20], 32'h55555555);
        chk("B5 stq wrote word 5", dut0.dmem[5], 32'hA1A1A1A1);
        // B6 asrpk >> 15 in every slot
        dut0.gr[8] = 32'h3FFF8000; dut0.gr[9] = 32'hC0004000;
        i0 = pk(asrpk(27, 8, 15, 0, 1), asrpk(26, 8, 15, 0, 1), asrpk(25, 8, 15, 0, 1), asrpk(24, 8, 15, 0, 1),
                asrpk(23, 8, 15, 0, 1), asrpk(22, 8, 15, 0, 1), asrpk(21, 8, 15, 0, 1), asrpk(20, 8, 15, 0, 1)); cyc; i0 = 0; cyc;
        for (k = 0; k < 8; k = k + 1) chk("B6 asrpk r8:r9 >> 15 (slot k)", dut0.gr[20 + k], 32'h7FFF8000);
        // B7
        dut0.gr[8] = 32'h12345678; dut0.gr[9] = 32'h9ABCDEF0; dut0.gr[14] = 32'h80000000; dut0.gr[15] = 32'h7FFFFFFF;
        i0 = pk(0, 0, 0, 0, 0, 0, asrpk(21, 14, 31, 0, 1), asrpk(20, 8, 0, 0, 1)); cyc; i0 = 0; cyc;
        chk("B7 asrpk >> 0 truncates each half", dut0.gr[20], 32'h5678DEF0);
        chk("B7 asrpk >> 31 arithmetic", dut0.gr[21], 32'hFFFF0000);
        // B8
        dut0.gr[20] = 32'hCAFE0001; dut0.gr[21] = 32'hCAFE0002; dut0.gr[22] = 32'hCAFE0003;
        i0 = pk(0, 0, 0, 0, 0, asrpk(22, 8, 15, 0, 2), asrpk(21, 8, 15, 1, 1), asrpk(20, 9, 15, 0, 1)); cyc; i0 = 0; cyc;
        chk("B8 asrpk odd rA writes nothing", dut0.gr[20], 32'hCAFE0001);
        chk("B8 asrpk mode 01 writes nothing", dut0.gr[21], 32'hCAFE0002);
        chk("B8 asrpk imm type 10 writes nothing", dut0.gr[22], 32'hCAFE0003);
        // B9 FP-14 by pair
        dut0.gr[4] = 32'h3FC00000; dut0.gr[5] = 32'h40100000; dut0.gr[9] = 32'h00010000;
        i0 = pk(0, 0, 0, rr(`FPU_FADD, 6'd8, 6'd4, 6'd5), 0, 0, 0, 0); cyc;
        pc0 = dut0.u_piu.fpstall;
        i0 = pk(0, 0, 0, 0, 0, 0, 0, asrpk(20, 8, 16, 0, 1)); hold0; i0 = 0; repeat (2) cyc;
        chk("B9 asrpk of r8:r9 held by a pending r8", dut0.u_piu.fpstall, pc0 + 1);
        chk("B9 asrpk reads the FP result (3.75 >> 16)", dut0.gr[20], 32'h40700001);
        i0 = pk(0, 0, 0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 0, 0, 0, 0); cyc;
        pc0 = dut0.u_piu.fpstall;
        i0 = pk(0, 0, 0, 0, 0, 0, 0, asrpk(20, 8, 16, 0, 1)); hold0; i0 = 0; repeat (2) cyc;
        chk("B9 asrpk of r8:r9 held by a pending r9 (rA + 1)", dut0.u_piu.fpstall, pc0 + 1);
        i0 = pk(0, 0, 0, rr(`FPU_FADD, 6'd10, 6'd4, 6'd5), 0, 0, 0, 0); cyc;
        pc0 = dut0.u_piu.fpstall;
        i0 = pk(0, 0, 0, 0, 0, 0, 0, asrpk(20, 8, 16, 0, 1)); hold0; i0 = 0; repeat (2) cyc;
        chk("B9 asrpk of r8:r9 not held by a pending r10", dut0.u_piu.fpstall, pc0);
        // B10 FP-14: stq data pair
        regs; clr; dut0.gr[8] = 16;
        i0 = pk(0, 0, 0, rr(`FPU_FADD, 6'd11, 6'd4, 6'd5), 0, 0, 0, 0); cyc;
        pc0 = dut0.u_piu.fpstall;
        i0 = pk(0, 0, 0, 0, stq(10, 12, 8, 0), 0, 0, 0); hold0; i0 = 0; repeat (2) cyc;
        chk("B10 stq with pair A r10:r11 held by a pending r11", dut0.u_piu.fpstall, pc0 + 1);
        chk("B10 stq stores the FP result", dut0.dmem[5], 32'h40700000);
        // E1 EXT: four write accesses in word order
        dut1.gr[8] = 16; ne = 0;
        i1 = pk(0, 0, 0, 0, stq(10, 12, 8, 0), 0, 0, 0); hold1; i1 = 0; cyc; cyc;
        chk("E1 EXT stq: 4 accesses", ne, 4);
        for (k = 0; k < 4; k = k + 1) begin
            chk("E1 EXT stq access k address", ea[k], 32'd16 + 4 * k);
            chk("E1 EXT stq access k is a word write", {ew[k], eword[k]}, 2'b11);
        end
        chk("E1 EXT stq data word 0 = r10", ed[0], 32'hA0A0A0A0);
        chk("E1 EXT stq data word 1 = r11", ed[1], 32'hA1A1A1A1);
        chk("E1 EXT stq data word 2 = r12", ed[2], 32'hB0B0B0B0);
        chk("E1 EXT stq data word 3 = r13", ed[3], 32'hB1B1B1B1);
        // E2 EXT: stq slot 2 + ldw slot 3 of its word 1: the load goes first
        ne = 0; dut1.gr[20] = 0;
        i1 = pk(0, 0, 0, 0, ldw(20, 8, 4), stq(10, 12, 8, 0), 0, 0); hold1; i1 = 0; cyc; cyc;
        chk("E2 EXT: 5 accesses", ne, 5);
        chk("E2 EXT: the load first (a read)", {ew[0], ea[0]}, {1'b0, 32'd20});
        chk("E2 EXT: then the stq word 0 write", {ew[1], ea[1]}, {1'b1, 32'd16});
        chk("E2 EXT: the load reads the port word", dut1.gr[20], 32'h5A5A5A5A);
        $display("K3A: %0d passed, %0d failed", pass, fail);
        $display("RESULT: K3A %s", fail == 0 ? "PASSED" : "FAILED");
        $finish;
    end
endmodule
