// tb_hwloop.v: round r34 K4a, the hardware loop (reviews/contracts/hwloop.md HL-01..03, HL-06, HL-08, HL-09).
// Every row is a small program run on two cores from the same image:
//   dut0 bare (internal imem / dmem, no stall): GRs, data words, exact cycles and PIU counters;
//   dut1 EXT_IMEM + EXT_DMEM with pseudo-random i_ready / d_ready (and, in H18, the END packet held 3 fetch cycles and
//        2 data cycles every time it is fetched): the same GRs and data words (HL-09: a held packet changes no state).
//   H1  count 1, 2, 3 on a 3-packet body, the count from rC = syl[22:17]; CTRL + 1, BRT + 0, HWLOOP + N - 1   (HL-01/02/06)
//   H3  count 4100 (2-packet body): 4100 iterations, cycles 8205                                            (HL-02)
//   H4  LC = 0 runs the body once                                                                          (HL-02)
//   H5  a 1-packet body, count 7                                                                          (HL-02)
//   H6  END packet with stw + ldw + add, count 4: one store per iteration, the load reads the old word       (HL-02, HL-09)
//   H7  after a count-2 loop, a br loop passes LE three more times: no loop-back                           (HL-03)
//   H8  a slot-0 brf out of the body, then a goto to LE: the loop is over                                   (HL-03)
//   H8b the same with slot-1 gotos (out of the body and back to LE)                                         (HL-03)
//   H9  xnop 2 in the END packet, count 3: 3 iterations, cycles 12                                          (HL-02)
//   H10 a taken goto in the END packet: the target wins, HWLOOP + 0, BRT + 1                                (HL-03/06)
//   H11 a br not taken in the body keeps the loop                                                           (HL-03)
//   H13 a LOOP inside an active body replaces the outer loop                                                (HL-08)
//   H14 a LOOP in the END packet: no loop-back, the new loop runs                                           (HL-08)
//   H15 loops back to back                                                                                  (HL-08)
//   H16 a slot-1 loop is inert (CTRL + 1); in slots 3 / 5 it is an undefined op that writes nothing           (HL-01)
//   H17 FP-14: a pending fadd to rC holds the LOOP one cycle and LC is the FP result; a pending fadd to the GR
//       that the END field's bits [10:5] name holds nothing                                                (HL-01)
//   H18 the END packet held by the I and D ports on every fetch: count 4 still runs 4 times                (HL-09)
//   H19 a LOOP with imm type 01 / 11 runs as with 00 (syl[24:23] is not decoded, as for every control op)  (HL-01)
// Mutants (mutate.py): HL-M1 (H1), HL-M2 (timeout), HL-M3 (H1), HL-M4 (H8), HL-M5 (timeout), HL-M6 (H18, dut1),
// HL-M7 (H6 dut1: the MEMSEQ hold of the END packet), HL-M8 (H1), HL-M9 (H1 PIU), HL-M10 (H17b), HL-M11 (H17a),
// HL-M12 (H13), HL-M14 (H8b), HL-M15 (H9), HL-M16 (H1), HL-M30 (H19).
`timescale 1ns/1ps
`include "rvex_defs.vh"

module tb_hwloop;
    reg clk = 0, reset = 1, start = 0;
    always #5 clk = ~clk;
    integer pass = 0, fail = 0, k, w;

    reg [255:0] prog [0:4095];
    reg [255:0] tmp;
    // ---- dut0: bare core ----
    wire done0; wire [31:0] cyc0;
    rvex_core dut0(.clk(clk), .reset(reset), .start(start), .done(done0), .cycles(cyc0),
        .d_req(), .d_we(), .d_addr(), .d_wdata(), .d_word(), .d_rdata(32'h0), .d_ready(1'b1),
        .d2_req(), .d2_we(), .d2_addr(), .d2_wdata(), .d2_rdata(32'h0), .d2_hit(1'b0), .stall_cycles(),
        .i_req(), .i_addr(), .i_rdata(256'h0), .i_ready(1'b1), .istall_cycles());
    // ---- dut1: EXT I and D ports with stalls ----
    wire done1, d_req1, d_we1, d_word1, i_req1; wire [31:0] cyc1, d_addr1, d_wdata1; wire [11:0] ia1;
    reg  [31:0] dm1 [0:4095];
    reg  [15:0] lf = 16'hACE1;
    reg  [11:0] hold_pc = 12'hFFF;
    integer hc = 0, dc = 0;
    wire hold_i = i_req1 && ia1 == hold_pc && hc < 3;
    wire hold_d = d_req1 && ia1 == hold_pc && dc < 2;
    wire ir1 = !hold_i && lf[1:0] != 2'b00;
    wire dr1 = !hold_d && lf[3:2] != 2'b00;
    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(1)) dut1(.clk(clk), .reset(reset), .start(start), .done(done1), .cycles(cyc1),
        .d_req(d_req1), .d_we(d_we1), .d_addr(d_addr1), .d_wdata(d_wdata1), .d_word(d_word1), .d_rdata(dm1[d_addr1[13:2]]),
        .d_ready(dr1), .d2_req(), .d2_we(), .d2_addr(), .d2_wdata(), .d2_rdata(32'h0), .d2_hit(1'b0), .stall_cycles(),
        .i_req(i_req1), .i_addr(ia1), .i_rdata(prog[ia1]), .i_ready(ir1), .istall_cycles());
    always @(posedge clk) begin
        lf <= {lf[14:0], lf[15] ^ lf[13] ^ lf[12] ^ lf[10]};
        if (d_req1 && d_we1 && dr1) dm1[d_addr1[13:2]] <= d_wdata1;
        hc <= (i_req1 && ia1 == hold_pc) ? (hold_i ? hc + 1 : hc) : 0;
        dc <= (ia1 == hold_pc) ? (hold_d ? dc + 1 : dc) : 0;
    end

    // ---- encoders (rvex_defs.vh; s2hex.py layout) ----
    function [31:0] addi; input [5:0] d, a; input [8:0] i; begin addi = {`ALU_ADD, 2'b01, d, a, i, 2'b00}; end endfunction
    function [31:0] add; input [5:0] d, a, b; begin add = {`ALU_ADD, 2'b00, d, a, b, 5'b0}; end endfunction
    function [31:0] shli; input [5:0] d, a; input [8:0] i; begin shli = {`ALU_SHL, 2'b01, d, a, i, 2'b00}; end endfunction
    function [31:0] ctl; input [6:0] op; input [11:0] off; input [5:0] dst; input [2:0] bi; begin
        ctl = {op, 2'b00, dst, off, bi, 2'b00}; end endfunction
    function [31:0] loopi; input [5:0] c; input [11:0] e; begin loopi = ctl(`CTRL_LOOP, e, c, 3'd0); end endfunction
    function [31:0] cmplti; input [2:0] b; input [5:0] a; input [8:0] i; begin   // BRIMM compare (cmpbr.md)
        cmplti = {`ALU_CMPLT, 2'b11, 3'b000, b, a, i, 2'b00}; end endfunction
    function [31:0] ldw; input [5:0] d, b; input [8:0] off; begin ldw = {`MEM_LDW, 2'b00, d, b, off, 2'b00}; end endfunction
    function [31:0] stw; input [5:0] b; input [8:0] off; input [5:0] s; begin stw = {`MEM_STW, 2'b00, s, b, off, 2'b00}; end endfunction
    function [31:0] fadd; input [5:0] d, a, b; begin fadd = {`FPU_FADD, 2'b00, d, a, b, 5'b0}; end endfunction
    task P; input integer p, slot; input [31:0] syl; begin tmp = prog[p]; tmp[32 * slot +: 32] = syl; prog[p] = tmp; end endtask
    task STOPAT; input integer p; begin P(p, 0, {`OP_STOP, 25'd0}); end endtask
    task clear; begin for (k = 0; k < 64; k = k + 1) prog[k] = 256'd0; hold_pc = 12'hFFF; end endtask

    task chk; input [511:0] name; input [63:0] got, expected; begin
        if (got === expected) begin pass = pass + 1; $display("PASS %0s got=%0d", name, got); end
        else begin fail = fail + 1; $display("FAIL %0s got=%0d expected=%0d", name, got, expected); end
    end endtask
    // both cores: GR r on dut0 and dut1
    task chk2; input [511:0] name; input [5:0] r; input [31:0] expected; begin
        chk({name, " (bare)"}, dut0.gr[r], expected);
        chk({name, " (EXT, stalls)"}, dut1.gr[r], expected);
    end endtask
    // run the image on both cores until both reach STOP (TIMEOUT otherwise)
    task go; input integer lim; begin
        reset = 1; start = 0; repeat (2) @(posedge clk); #1;
        for (k = 0; k < 4096; k = k + 1) dut0.imem[k] = prog[k];
        for (k = 0; k < 64; k = k + 1) begin dut0.dmem[k] = 32'h100 + k; dm1[k] = 32'h100 + k; end
        reset = 0; start = 1;
        w = 0;
        while (!(done0 === 1'b1 && done1 === 1'b1) && w < lim) begin @(posedge clk); w = w + 1; end
        #1;
        if (done0 !== 1'b1 || done1 !== 1'b1) begin
            fail = fail + 1; $display("TIMEOUT tb_hwloop: done0=%0d done1=%0d after %0d cycles (a loop that never ends)", done0, done1, w);
        end
    end endtask

    integer n;
    initial begin
        for (k = 0; k < 4096; k = k + 1) begin prog[k] = 256'd0; dm1[k] = 32'd0; end
        // H1 / H2: counts 1, 2, 3 on the body p2..p4; rC = r5 (syl[16:11] of END 4 names r0)
        for (n = 1; n <= 3; n = n + 1) begin
            clear;
            P(0, 0, addi(5, 0, n)); P(0, 1, addi(9, 0, 7));
            P(1, 0, loopi(5, 4));
            P(2, 0, addi(10, 10, 1)); P(3, 2, addi(11, 11, 1)); P(4, 1, addi(12, 12, 1));
            STOPAT(5);
            go(2000);
            chk2("H1 count N: r10 = N", 10, n); chk2("H1 count N: r11 = N", 11, n); chk2("H1 count N: r12 = N (END packet)", 12, n);
            chk("H1 cycles 3N + 3", cyc0, 3 * n + 3);
            chk("H1 PIU CTRL = 1 (the loop op)", dut0.u_piu.ctl, 1);
            chk("H1 PIU BRT = 0 (a loop-back is no branch)", dut0.u_piu.brt, 0);
            chk("H1 PIU HWLOOP = N - 1 (bare)", dut0.u_piu.hwloop, n - 1);
            chk("H1 PIU HWLOOP = N - 1 (EXT)", dut1.u_piu.hwloop, n - 1);
        end
        // H3: count 4100
        clear;
        P(0, 0, addi(5, 0, 1)); P(1, 0, shli(5, 5, 12)); P(2, 0, addi(5, 5, 4));
        P(3, 0, loopi(5, 5)); P(4, 0, addi(10, 10, 1)); P(5, 1, addi(11, 11, 1)); STOPAT(6);
        go(200000);
        chk2("H3 count 4100: r10", 10, 4100); chk2("H3 count 4100: r11", 11, 4100);
        chk("H3 cycles 8205", cyc0, 8205); chk("H3 PIU HWLOOP 4099", dut0.u_piu.hwloop, 4099);
        // H4: LC = 0
        clear; P(1, 0, loopi(5, 2)); P(2, 0, addi(10, 10, 1)); STOPAT(3);
        go(2000);
        chk2("H4 LC = 0 runs the body once", 10, 1); chk("H4 cycles 4", cyc0, 4); chk("H4 PIU HWLOOP 0", dut0.u_piu.hwloop, 0);
        // H5: 1-packet body, count 7
        clear; P(0, 0, addi(5, 0, 7)); P(1, 0, loopi(5, 2)); P(2, 0, addi(10, 10, 1)); STOPAT(3);
        go(2000);
        chk2("H5 1-packet body count 7", 10, 7); chk("H5 cycles 10", cyc0, 10); chk("H5 PIU HWLOOP 6", dut0.u_piu.hwloop, 6);
        // H6: END packet with stw / ldw / add, count 4 (words 16..19 at byte 64)
        clear;
        P(0, 0, addi(5, 0, 4)); P(0, 1, addi(20, 0, 64));
        P(1, 0, loopi(5, 3));
        P(2, 0, addi(21, 21, 1));
        P(3, 3, stw(20, 0, 21)); P(3, 2, ldw(24, 20, 0)); P(3, 0, addi(20, 20, 4)); P(3, 1, add(25, 25, 24));
        STOPAT(4);
        go(4000);
        for (k = 0; k < 4; k = k + 1) begin
            chk("H6 stored word (bare)", dut0.dmem[16 + k], k + 1);
            chk("H6 stored word (EXT)", dm1[16 + k], k + 1);
        end
        chk("H6 word 20 untouched (bare)", dut0.dmem[20], 32'h114); chk("H6 word 20 untouched (EXT)", dm1[20], 32'h114);
        chk2("H6 ldw beside the stw reads the old word", 24, 32'h113);
        chk2("H6 r25 = sum of the old words of iterations 1..3", 25, 32'h333);
        chk2("H6 r20 = 64 + 16", 20, 80);
        chk("H6 cycles 11", cyc0, 11);
        // H7: after a count-2 loop on p2..p3, a br loop (p4 / p5) passes LE three more times
        clear;
        P(0, 0, addi(5, 0, 2)); P(1, 0, loopi(5, 3)); P(2, 0, addi(10, 10, 1)); P(3, 1, addi(11, 11, 1));
        P(4, 1, cmplti(1, 13, 3)); P(4, 2, addi(13, 13, 1)); P(5, 0, ctl(`CTRL_BR, 2, 0, 1)); STOPAT(6);
        go(4000);
        chk2("H7 r10 = 2 + 3 (no loop-back after the exit)", 10, 5); chk2("H7 r11 = 5", 11, 5);
        // H8: slot-0 brf (b0 = 0: taken) out of a count-5 body, then a goto to LE (p4)
        clear;
        P(0, 0, addi(5, 0, 5)); P(1, 0, loopi(5, 4)); P(2, 0, addi(10, 10, 1)); P(3, 0, ctl(`CTRL_BRF, 6, 0, 0));
        P(4, 1, addi(11, 11, 1)); STOPAT(5); P(6, 0, ctl(`CTRL_GOTO, 4, 0, 0)); P(6, 1, addi(12, 12, 1));
        go(4000);
        chk2("H8 a taken slot-0 branch ends the loop: r10 = 1", 10, 1); chk2("H8 r11 = 1", 11, 1); chk2("H8 r12 = 1", 12, 1);
        // H8b: the same with a slot-1 goto (slot 0: br on b0 = 0, not taken)
        clear;
        P(0, 0, addi(5, 0, 5)); P(1, 0, loopi(5, 4)); P(2, 0, addi(10, 10, 1));
        P(3, 0, ctl(`CTRL_BR, 5, 0, 0)); P(3, 1, ctl(`CTRL_GOTO, 6, 0, 0));
        P(4, 1, addi(11, 11, 1)); STOPAT(5); P(6, 0, ctl(`CTRL_BR, 5, 0, 0)); P(6, 1, ctl(`CTRL_GOTO, 4, 0, 0));
        P(6, 2, addi(12, 12, 1));   // the way back to LE is a slot-1 goto too (a slot-0 one would end the loop itself)
        go(4000);
        chk2("H8b a taken slot-1 goto ends the loop: r10 = 1", 10, 1); chk2("H8b r12 = 1", 12, 1);
        // H9: xnop 2 in the END packet, count 3
        clear; P(0, 0, addi(5, 0, 3)); P(1, 0, loopi(5, 2)); P(2, 0, ctl(`CTRL_XNOP, 2, 0, 0)); P(2, 1, addi(10, 10, 1)); STOPAT(3);
        go(2000);
        chk2("H9 xnop in the END packet: 3 iterations", 10, 3); chk("H9 cycles 12", cyc0, 12);
        // H10: a taken goto in the END packet
        clear;
        P(0, 0, addi(5, 0, 3)); P(1, 0, loopi(5, 3)); P(2, 0, addi(10, 10, 1));
        P(3, 0, ctl(`CTRL_GOTO, 5, 0, 0)); P(3, 1, addi(11, 11, 1)); P(4, 0, addi(12, 12, 1)); STOPAT(5);
        go(2000);
        chk2("H10 goto in the END packet wins: r10 = 1", 10, 1); chk2("H10 r11 = 1", 11, 1); chk2("H10 p4 skipped: r12 = 0", 12, 0);
        chk("H10 PIU HWLOOP 0", dut0.u_piu.hwloop, 0); chk("H10 PIU BRT 1", dut0.u_piu.brt, 1); chk("H10 PIU CTRL 2", dut0.u_piu.ctl, 2);
        // H11: a br not taken (b0 = 0) in the body keeps the loop
        clear;
        P(0, 0, addi(5, 0, 3)); P(1, 0, loopi(5, 3)); P(2, 0, ctl(`CTRL_BR, 5, 0, 0)); P(2, 1, addi(10, 10, 1));
        P(3, 1, addi(11, 11, 1)); STOPAT(4); P(5, 0, addi(12, 0, 99)); STOPAT(6);
        go(2000);
        chk2("H11 not-taken br keeps the loop: r10 = 3", 10, 3); chk2("H11 r11 = 3", 11, 3); chk2("H11 r12 = 0", 12, 0);
        // H13: outer count 3 (body p2..p4), inner count 2 (body p3) loaded inside it
        clear;
        P(0, 0, addi(5, 0, 3)); P(0, 1, addi(6, 0, 2)); P(1, 0, loopi(5, 4)); P(2, 0, loopi(6, 3));
        P(3, 0, addi(10, 10, 1)); P(4, 0, addi(11, 11, 1)); STOPAT(5);
        go(2000);
        chk2("H13 the inner loop runs 2", 10, 2); chk2("H13 the outer loop is replaced: its body once", 11, 1);
        // H14: a LOOP in the END packet of a count-3 loop
        clear;
        P(0, 0, addi(5, 0, 3)); P(0, 1, addi(6, 0, 2)); P(1, 0, loopi(5, 3)); P(2, 0, addi(10, 10, 1));
        P(3, 0, loopi(6, 4)); P(3, 1, addi(11, 11, 1)); P(4, 1, addi(12, 12, 1)); STOPAT(5);
        go(2000);
        chk2("H14 no loop-back at an END packet with a LOOP: r10 = 1", 10, 1); chk2("H14 r11 = 1", 11, 1);
        chk2("H14 the new loop runs 2", 12, 2);
        // H15: back to back
        clear;
        P(0, 0, addi(5, 0, 2)); P(0, 1, addi(6, 0, 3)); P(1, 0, loopi(5, 2)); P(2, 0, addi(10, 10, 1));
        P(3, 0, loopi(6, 4)); P(4, 0, addi(11, 11, 1)); STOPAT(5);
        go(2000);
        chk2("H15 first loop 2", 10, 2); chk2("H15 second loop 3", 11, 3);
        // H16: a loop in slot 1 is inert
        clear;
        P(0, 0, addi(5, 0, 3)); P(0, 2, addi(13, 0, 5)); P(0, 3, addi(14, 0, 6));
        P(1, 1, loopi(5, 3)); P(1, 3, loopi(13, 3)); P(1, 5, loopi(14, 3));   // slots 3 / 5: an undefined op there
        P(2, 0, addi(10, 10, 1)); P(3, 0, addi(11, 11, 1)); STOPAT(4);
        go(2000);
        chk2("H16 slot-1 loop inert: r10 = 1", 10, 1); chk2("H16 r11 = 1", 11, 1); chk("H16 PIU CTRL 1", dut0.u_piu.ctl, 1);
        chk2("H16 a loop in slot 3 writes nothing (its rC field r13)", 13, 5); chk2("H16 a loop in slot 5 writes nothing (r14)", 14, 6);
        // H17a: fadd r5 = 0.0 + 0.0 pending -> the LOOP of r5 (= 3 before) waits one cycle and reads 0: body once
        clear;
        P(0, 0, addi(5, 0, 3)); P(1, 4, fadd(5, 0, 0)); P(2, 0, loopi(5, 3)); P(3, 0, addi(10, 10, 1)); STOPAT(4);
        go(2000);
        chk2("H17a LC is the pending FP result (0): body once", 10, 1);
        chk("H17a FPSTALL 1", dut0.u_piu.fpstall, 1); chk("H17a cycles 6", cyc0, 6);
        // H17b: fadd r2 pending; the LOOP's END 2 has syl[10:5] = 2 (no register): not held
        clear;
        P(0, 4, fadd(2, 0, 0)); P(1, 0, loopi(5, 2)); P(2, 0, addi(10, 10, 1)); STOPAT(3);
        go(2000);
        chk2("H17b body once", 10, 1); chk("H17b FPSTALL 0", dut0.u_piu.fpstall, 0); chk("H17b cycles 4", cyc0, 4);
        // H18: the END packet (p3: stw + ldw) held 3 fetch cycles and 2 data cycles on every fetch (dut1), count 4
        clear;
        P(0, 0, addi(5, 0, 4)); P(0, 1, addi(20, 0, 64)); P(1, 0, loopi(5, 3)); P(2, 0, addi(10, 10, 1));
        P(3, 3, stw(20, 0, 10)); P(3, 2, ldw(24, 20, 4)); P(3, 0, addi(20, 20, 4)); STOPAT(4);
        hold_pc = 12'd3;
        go(4000);
        chk2("H18 held END packet: 4 iterations", 10, 4); chk2("H18 r20 = 80", 20, 80);
        chk("H18 the last stored word (EXT)", dm1[19], 4); chk("H18 HWLOOP 3 (EXT)", dut1.u_piu.hwloop, 3);
        chk("H18 the END packet was held (EXT ISTALL >= 12)", dut1.u_piu.istall >= 12, 1);

        // H19 (r34 Codex R63-01, hwloop.md Interface): the control unit does not decode syl[24:23] (goto / call / br /
        // return neither), so a LOOP with imm type 01 or 11 loads the loop state as with 00
        for (n = 1; n <= 3; n = n + 2) begin
            clear;
            P(0, 0, addi(5, 0, 4)); P(1, 0, loopi(5, 2) | (n << 23)); P(2, 0, addi(10, 10, 1)); STOPAT(3);
            go(2000);
            chk2("H19 LOOP imm type 01 / 11 runs as 00: count 4", 10, 4); chk("H19 PIU HWLOOP 3", dut0.u_piu.hwloop, 3);
        end

        $display("TB_HWLOOP: %0d passed, %0d failed", pass, fail);
        if (fail == 0) $display("RESULT: HWLOOP PASSED"); else $display("RESULT: HWLOOP FAILED");
        $finish;
    end
endmodule
