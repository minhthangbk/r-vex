// tb_fpu_pipe.v (round r31 B4, reviews/contracts/fpu.md FP-13 / FP-14 / FP-15, piu.md PIU-21): the pipelined FPUs of
// slots 4-7 through rvex_core, packets driven one per cycle on the external I-port.
//   T1 FP-13: four FP ops in slots 4-7 commit in their first cycle (no hold, FPSTALL 0); their results land at the
//      next edge (not at the commit), the NOP packet after them is not held
//   T2 FP-14 RAW: an FP result read by the next packet's slot-0 add: one held cycle (FPSTALL + 1), the add reads the
//      new value
//   T3 FP-14 WAW: the next packet writes the FP destination: the later write wins
//   T4 FP-14 pair: the FP op writes r25, the next packet's dot4 reads the pair r24:r25: held, the dot4 reads it
//   T5 an independent packet after an FP op is not held
//   T6 FP-08: FPU codes in slots 1-2 write nothing; T7 FP-14: a store after an FP op is presented once with the result;
//   T8 FP-14: a reader that waits on the fetch is not an FP interlock; T9 FP-17: same-packet FP / ALU WAW, highest slot
//   wins; T10 MEM base under a D-stall; T11 ldd second destination; T12 ldq pair destination; T13 return reads LR;
//   T14 an FP op before STOP; T15 BR-only writes (BRIMM compare, mtb) keep a pending FP write (BUG-399); T17 a scalar
//   0x0F FP op matches by exact field, a pair form by pair (Codex R59-02); T18 the scalar rD of dot8 / dot4, a reserved
//   FP form and the ldq base match exactly (Codex R60-01); T19 the ldo base and quad B (r32 5a F2); T20 one
//   row per remaining fhit term (dot8 quad A, ldq pair B, dot4 rD / pair B, FP pair rD / rB); drain with
//   TIMEOUT and idle ports
// Mutants (mutate.py): FP-M12 (T6), FP-M15 (T7), FP-M16 (T8), FP-M13 (stage register loads on the held cycle only: T1 results wrong), FP-M14 (no
// interlock: T2 / T4 read the old values), FP-M16 (pair halves not matched: T4), FP-M17 (FPSTALL not counted).
`timescale 1ns/1ps
`include "rvex_defs.vh"

module tb_fpu_pipe;
    reg clk = 0, reset = 1, start = 0;
    reg [255:0] i_rdata = 0;
    wire done, d_req, d_we, d_word, i_req;
    wire [31:0] cycles, d_addr, d_wdata;
    wire [11:0] i_addr;
    integer pass = 0, fail = 0;
    reg [11:0] pc0;
    reg i_ready = 1, d_ready = 1;
    integer nld = 0, bad_addr = 0, k;
    reg [31:0] want_addr = 32'hFFFFFFFF;
    always @(posedge clk) if (d_req && !d_we) begin nld = nld + 1; if (d_addr !== want_addr) bad_addr = bad_addr + 1; end
    integer nst = 0;
    reg [31:0] st_data = 0;
    always @(posedge clk) if (d_req && d_we) begin nst = nst + 1; st_data = d_wdata; end   // T7: every store presented
    reg rec = 0;
    reg [31:0] first_a = 32'hFFFFFFFF;
    always @(posedge clk) if (rec && d_req && !d_we && first_a == 32'hFFFFFFFF) first_a = d_addr;   // T19: ldo word 0

    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(1)) dut(
        .clk(clk), .reset(reset), .start(start), .done(done), .cycles(cycles),
        .d_req(d_req), .d_we(d_we), .d_addr(d_addr), .d_wdata(d_wdata), .d_word(d_word), .d_rdata(32'h11111111),
        .d_ready(d_ready), .stall_cycles(), .i_req(i_req), .i_addr(i_addr), .i_rdata(i_rdata), .i_ready(i_ready),
        .istall_cycles());
    always #5 clk = ~clk;

    function [31:0] rr; input [6:0] op; input [5:0] d, a, b; begin rr = {op, 2'b00, d, a, b, 5'b0}; end endfunction
    function [31:0] ri; input [6:0] op; input [5:0] d, a; input [8:0] im; begin ri = {op, 2'b01, d, a, im, 2'b00}; end endfunction
    function [31:0] ldw; input [5:0] d, b; begin ldw = {`MEM_LDW, `NO_IMM, d, b, 9'd0, 2'b0}; end endfunction
    function [31:0] ldd; input [5:0] d1, d2, b; begin ldd = {`MEM_LDD, 2'b00, d1, b, d2, 3'b000, 2'b0}; end endfunction
    function [31:0] ldq; input [5:0] pa, pb, a; begin ldq = {`MEM_LDQ, 2'b00, pa[5:1], 1'b0, a, pb[5:1], 1'b0, 3'b000, 2'b00}; end endfunction
    function [31:0] ldo; input [5:0] qa, qb, a; begin ldo = {`MEM_LDO, 2'b00, qa[5:2], 2'b00, a, qb[5:2], 5'd0, 2'b00}; end endfunction
    function [31:0] fadd2; input [5:0] d, a, b; begin fadd2 = {`SQ_SIMD4, 2'b01, d, a, b, 3'd3, 2'b00}; end endfunction
    function [255:0] pk; input [31:0] s7, s6, s5, s4, s3, s2, s1, s0; begin pk = {s7, s6, s5, s4, s3, s2, s1, s0}; end endfunction
    task chk; input [511:0] name; input [63:0] got, expected; begin
        if (got === expected) begin pass = pass + 1; $display("PASS %0s got=%08x", name, got); end
        else begin fail = fail + 1; $display("FAIL %0s got=%08x expected=%08x", name, got, expected); end
    end endtask
    task cyc; begin @(posedge clk); #1; end endtask
    reg [11:0] pcw;
    reg [11:0] tgt;   // T22 goto target
    task hold; integer w; begin pcw = i_addr; w = 0;   // keep driving the packet until the PC moves (max 12 cycles)
        while (i_addr == pcw && w < 12) begin cyc; w = w + 1; end
        if (i_addr == pcw) $display("TIMEOUT tb_fpu_pipe: the packet at %0d never committed", pcw); end endtask

    initial begin
        repeat (2) @(posedge clk);
        reset = 0; start = 1; #1;
        i_rdata = 256'd0; cyc;
        dut.gr[4] = 32'h3FC00000; dut.gr[5] = 32'h40100000;                     // 1.5, 2.25
        dut.gr[24] = 32'h00010001; dut.gr[25] = 32'h0; dut.gr[26] = 32'h00010001; dut.gr[27] = 32'h00010001;
        // T1: fadd r10 = 3.75 (slot 4), fmul r11 = 3.375 (5), fsub r12 = 0.75 (6), fadd r13 = 3.0 (7)
        i_rdata = pk(rr(`FPU_FADD, 6'd13, 6'd4, 6'd4), rr(`FPU_FSUB, 6'd12, 6'd5, 6'd4), rr(`FPU_FMUL, 6'd11, 6'd4, 6'd5),
                     rr(`FPU_FADD, 6'd10, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0);
        pc0 = i_addr; cyc;
        chk("FP-13 the FP packet commits in its first cycle (PC moves on)", i_addr, pc0 + 12'd1);
        chk("FP-13 no hold: FPSTALL 0", dut.u_piu.fpstall, 0);
        chk("FP-13 the result is not written at the commit", dut.gr[10], 32'h0);
        i_rdata = 256'd0; cyc;                                                    // NOP: fields 0, not held
        chk("FP-13 slot 4 fadd lands at the next edge", dut.gr[10], 32'h40700000);
        chk("FP-13 slot 5 fmul", dut.gr[11], 32'h40580000);
        chk("FP-13 slot 6 fsub", dut.gr[12], 32'h3F400000);
        chk("FP-13 slot 7 fadd", dut.gr[13], 32'h40400000);
        chk("FP-13 the NOP packet after it is not held", dut.u_piu.fpstall, 0);
        // T2 RAW: fadd r14 = 3.75 (slot 4), then add r15 = r14 + r0 (slot 0)
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd14, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, rr(`ALU_ADD, 6'd15, 6'd14, 6'd0)); cyc;
        chk("FP-14 RAW: the reader is held one cycle (FPSTALL 1)", dut.u_piu.fpstall, 1);
        cyc;
        chk("FP-14 RAW: the reader sees the FP result", dut.gr[15], 32'h40700000);
        // T3 WAW: fmul r16 = 3.375 (slot 5), then add r16 = r0 + 5 (slot 0): the later write wins
        i_rdata = pk(32'd0, 32'd0, rr(`FPU_FMUL, 6'd16, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ri(`ALU_ADD, 6'd16, 6'd0, 9'd5)); cyc; cyc;
        chk("FP-14 WAW: the later write of the FP destination wins", dut.gr[16], 32'd5);
        // T4 pair: fadd r25 = 3.75 (slot 6), then dot4 r30 = r24:r25 . r26:r27 (slot 4): 1 + 1 + 0x4070 + 0
        i_rdata = pk(32'd0, rr(`FPU_FADD, 6'd25, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`SQ_SIMD4, 6'd30, 6'd24, 6'd26), 32'd0, 32'd0, 32'd0, 32'd0); cyc; cyc;
        chk("FP-14 pair: the dot4 reads the FP result through the odd half", dut.gr[30], 32'd16498);
        // T5 independent: fsub r31 = 0.75 (slot 7), then add r32 = r4 + r0 (slot 0): no hold
        i_rdata = pk(rr(`FPU_FSUB, 6'd31, 6'd5, 6'd4), 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, rr(`ALU_ADD, 6'd32, 6'd4, 6'd0)); cyc;
        chk("FP-14 an independent packet is not held", dut.u_piu.fpstall, pc0);
        chk("FP-14 the independent add", dut.gr[32], 32'h3FC00000);
        chk("FP-13 slot 7 fsub of T5", dut.gr[31], 32'h3F400000);
        chk("PIU-20 FLOP counts the FP ops of slots 4-7", dut.u_piu.flop, 8);
        chk("PIU-21 FPSTALL counts the two interlocked readers and the pair", dut.u_piu.fpstall, 3);
        // T6 FP-08: FPU codes in slots 1 and 2 (no FPU there) write nothing
        dut.gr[18] = 32'h12345678; dut.gr[19] = 32'h9ABCDEF0;                    // a write of 0 must show
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, rr(`FPU_FMUL, 6'd19, 6'd4, 6'd5), rr(`FPU_FADD, 6'd18, 6'd4, 6'd5), 32'd0); cyc;
        i_rdata = 256'd0; cyc; cyc;
        chk("FP-08 an FPU code in slot 1 writes nothing", dut.gr[18], 32'h12345678);
        chk("FP-08 an FPU code in slot 2 writes nothing", dut.gr[19], 32'h9ABCDEF0);
        // T7 FP-14: fadd r17 = 3.75 (slot 5), then stw r17 -> [r0 + 0] (slot 3): the store is presented once, after
        // the interlock, with the FP result (no memory access in the held cycle)
        i_rdata = pk(32'd0, 32'd0, rr(`FPU_FADD, 6'd17, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        nst = 0;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, {`MEM_STW, `NO_IMM, 6'd17, 6'd0, 9'd0, 2'b0}, 32'd0, 32'd0, 32'd0); cyc; cyc;
        i_rdata = 256'd0; cyc;
        chk("FP-14 the store after an FP op is presented once", nst, 1);
        chk("FP-14 the store writes the FP result", st_data, 32'h40700000);
        // T8 FP-14: fsub r20 = 0.75 (slot 4); the next packet (add r21 = r20 + r0) is still being fetched (i_ready 0)
        // while r20 is pending: a fetch stall, not an FP interlock (FPSTALL unchanged), then it issues at once
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FSUB, 6'd20, 6'd5, 6'd4), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, rr(`ALU_ADD, 6'd21, 6'd20, 6'd0)); i_ready = 0; cyc;
        chk("FP-14 a fetch-stalled reader is not counted as an FP interlock", dut.u_piu.fpstall, pc0);
        i_ready = 1; cyc;
        i_rdata = 256'd0; cyc;
        chk("FP-14 the fetch-stalled reader then reads the FP result", dut.gr[21], 32'h3F400000);
        chk("FP-14 no FP interlock after the fetch stall", dut.u_piu.fpstall, pc0);
        // T9 FP-17 (Codex batch 2 F6): one packet writes a GR from an FP op and an ALU op: the highest slot wins
        i_rdata = pk(ri(`ALU_ADD, 6'd22, 6'd0, 9'd7), 32'd0, 32'd0, rr(`FPU_FADD, 6'd22, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        i_rdata = 256'd0; cyc; cyc;
        chk("FP-17 FP slot 4 and ALU slot 7 write r22: slot 7 wins", dut.gr[22], 32'd7);
        i_rdata = pk(rr(`FPU_FADD, 6'd23, 6'd4, 6'd5), 32'd0, 32'd0, ri(`ALU_ADD, 6'd23, 6'd0, 9'd7), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        i_rdata = 256'd0; cyc; cyc;
        chk("FP-17 ALU slot 4 and FP slot 7 write r23: slot 7 (FP) wins", dut.gr[23], 32'h40700000);
        // T10 FP-14 MEM base under a D-stall: fadd r46 = 3.75, then ldw r47 = 0[r46] (slot 2) with d_ready low 2
        // cycles: one interlock cycle, every presented address is the FP result
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd46, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall; nld = 0; bad_addr = 0; want_addr = 32'h40700000;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldw(6'd47, 6'd46), 32'd0, 32'd0); d_ready = 0; cyc; cyc; cyc;
        d_ready = 1; cyc; i_rdata = 256'd0; cyc;
        chk("FP-14 MEM base reader under a D-stall: one interlock cycle", dut.u_piu.fpstall, pc0 + 1);
        chk("FP-14 MEM base reader: every load address is the FP result", bad_addr, 0);
        chk("FP-14 MEM base reader: the load was presented", nld > 0, 1'b1);
        chk("FP-14 MEM base reader: the load completes", dut.gr[47], 32'h11111111);
        want_addr = 32'd0;
        // T11 FP-14 ldd second destination: fsub r45 = 0.75, then ldd r44, r45 = 0[r0]: held, the later write wins
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FSUB, 6'd45, 6'd5, 6'd4), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldd(6'd44, 6'd45, 6'd0), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (4) cyc;
        chk("FP-14 ldd second destination: one interlock cycle", dut.u_piu.fpstall, pc0 + 1);
        chk("FP-14 ldd second destination: the load's write is last", dut.gr[45], 32'h11111111);
        // T12 FP-14 ldq destination pair: fmul r41 = 3.375, then ldq r40:r41, r42:r43 = 0[r0]: held (pair match)
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FMUL, 6'd41, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldq(6'd40, 6'd42, 6'd0), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (6) cyc;
        chk("FP-14 ldq pair destination (odd half): one interlock cycle", dut.u_piu.fpstall, pc0 + 1);
        chk("FP-14 ldq pair destination: the load's write is last", dut.gr[41], 32'h11111111);
        // T13 FP-14 slot-0 control reads LR: fadd r63 = 3.75 (0x40700000), then return: held, PC = r63[11:0] = 0
        dut.gr[1] = 32'h00008000;
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd63, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        dut.gr[63] = 32'h00000123;   // the value a return without the interlock would jump to (the FP write lands next)
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, {`CTRL_RETURN, 2'b00, 6'd0, 12'd0, 5'd0}); cyc; cyc;
        chk("FP-14 return reads the FP result in LR: one interlock cycle", dut.u_piu.fpstall, pc0 + 1);
        chk("FP-14 return jumps to the FP result", i_addr, 12'h000);
        // T15 FP-17 (r32 BUG-399): a BR-only write of a higher slot never drops a pending FP write, though its dst field
        // [22:17] equals the FP destination: a BRIMM compare (BR index syl[19:17] = 1, dst field 9) and an mtb (dst field 10)
        dut.gr[9] = 32'd0; dut.gr[10] = 32'd0;
        i_rdata = pk({`ALU_CMPLT, 2'b11, 6'd9, 6'd4, 9'd7, 2'b00}, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5),
                     32'd0, 32'd0, 32'd0, 32'd0); cyc;
        i_rdata = pk(32'd0, {`ALU_MTB, 2'b00, 6'd10, 6'd4, 6'd0, 3'd2, 2'b00}, rr(`FPU_FADD, 6'd10, 6'd4, 6'd5), 32'd0,
                     32'd0, 32'd0, 32'd0, 32'd0); cyc;
        i_rdata = 256'd0; repeat (3) cyc;
        chk("FP-17 BRIMM compare in slot 7 keeps the slot-4 FP write", dut.gr[9], 32'h40700000);
        chk("FP-17 an mtb in slot 6 does not drop the slot-5 FP write", dut.gr[10], 32'h40700000);
        // T16 FP-14 / LO-05 (r32): fmul r35 (element 3 of quad 32..35), then ldo r32..r35, r36..r39 = 0[r0]: held (quad
        // match), the load's write is last
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FMUL, 6'd35, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldo(6'd32, 6'd36, 6'd0), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (10) cyc;
        chk("LO-05 ldo quad destination (element 3): one interlock cycle", dut.u_piu.fpstall, pc0 + 1);
        chk("LO-05 ldo quad destination: the load's write is last", dut.gr[35], 32'h11111111);
        // T17 FP-14 (r32 Codex R59-02): a scalar 0x0F FP op (fmadd, imm type 01 sub-op 0) matches by exact field: with r9
        // pending, fmadd r8 = r8 + r4 * r5 is not held (r8 is r9's pair sibling); fmadd r8 = r8 + r9 * r5 is held (the
        // nearest invalid form); a pair form fadd2 r12:r13 = r8:r9 + r4:r5 is held (it reads r9 as a pair half)
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b01, 6'd8, 6'd4, 6'd5, 3'd0, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; cyc;
        chk("FP-14 R59-02 scalar fmadd naming r8 is not held by a pending r9", dut.u_piu.fpstall, pc0);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b01, 6'd8, 6'd9, 6'd5, 3'd0, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; cyc;
        chk("FP-14 R59-02 scalar fmadd reading r9 is held one cycle", dut.u_piu.fpstall, pc0 + 1);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b01, 6'd12, 6'd8, 6'd4, 3'd3, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("FP-14 R59-02 pair fadd2 reading r8:r9 is held one cycle", dut.u_piu.fpstall, pc0 + 1);
        // T18 FP-14 (r32 Codex R60-01): each field by its own width. With r9 pending (fadd r9, slot 4), in slot 4:
        // a) dot8 r8 = q4 . q12 (scalar rD): not held; b) dot8 r9 = q4 . q12: held (nearest invalid);
        // c) dot4 r8 = r4:r5 . r6:r7 (scalar rD): not held; d) a reserved FP form (imm type 11 sub-op 0, fields 8, 4, 6):
        // not held. With r3 pending, in slot 2: e) ldq r40:r41, r42:r43 = 0[r2] (scalar base): not held;
        // f) ldq r40:r41, r42:r43 = 0[r3]: held (nearest invalid)
        dut.gr[2] = 32'd0; dut.gr[3] = 32'd0;
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b10, 6'd8, 6'd4, 6'd12, 3'd0, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; cyc;
        chk("FP-14 R60-01 dot8 r8 (scalar rD) is not held by a pending r9", dut.u_piu.fpstall, pc0);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b10, 6'd9, 6'd4, 6'd12, 3'd0, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; cyc;
        chk("FP-14 R60-01 dot8 r9 (the pending GR) is held one cycle", dut.u_piu.fpstall, pc0 + 1);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b00, 6'd8, 6'd4, 6'd6, 3'd0, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; cyc;
        chk("FP-14 R60-01 dot4 r8 (scalar rD) is not held by a pending r9", dut.u_piu.fpstall, pc0);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b11, 6'd8, 6'd4, 6'd6, 3'd0, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; cyc;
        chk("FP-14 R60-01 reserved FP form (imm 11 sub 0) not held by r9", dut.u_piu.fpstall, pc0);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd3, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldq(6'd40, 6'd42, 6'd2), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (6) cyc;
        chk("FP-14 R60-01 ldq base r2 (scalar) is not held by a pending r3", dut.u_piu.fpstall, pc0);
        dut.gr[3] = 32'd0;
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd3, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldq(6'd40, 6'd42, 6'd3), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (6) cyc;
        chk("FP-14 R60-01 ldq base r3 (the pending GR) is held one cycle", dut.u_piu.fpstall, pc0 + 1);
        // T19 LO-05 / FP-14 / FP-21 (r32 final verify 5a F2): the base and both quads of an ldo. V1 fadd r3, then
        // ldo q32, q36 = 0[r3]: held one cycle, word 0 address = the FP result; V2 fadd r37 (element 1 of quad B), then
        // ldo q40, q36 = 0[r0]: held, the load's write is last; V3 fadd2 r8:r9 (hi lane r9 = 3.25), then ldo q32, q36 =
        // 0[r9]: held, address = the hi lane; V4 fadd r3, ldo base r2 (r3's pair sibling): not held (LO-M17 / LO-M18)
        dut.gr[6] = 32'h3F800000; dut.gr[7] = 32'h3F800000; dut.gr[3] = 32'h00000100;
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd3, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall; rec = 1; first_a = 32'hFFFFFFFF;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldo(6'd32, 6'd36, 6'd3), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; rec = 0; repeat (10) cyc;
        chk("LO-05 T19 ldo base pending (r3): one interlock cycle", dut.u_piu.fpstall, pc0 + 1);
        chk("LO-05 T19 ldo base pending (r3): word 0 address = FP result", first_a, 32'h40700000);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd37, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldo(6'd40, 6'd36, 6'd0), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (10) cyc;
        chk("LO-05 T19 ldo quad B element pending (r37): one cycle", dut.u_piu.fpstall, pc0 + 1);
        chk("LO-05 T19 ldo quad B: the load's write is last", dut.gr[37], 32'h11111111);
        dut.gr[9] = 32'h00000200;
        i_rdata = pk(32'd0, 32'd0, 32'd0, fadd2(6'd8, 6'd4, 6'd6), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall; rec = 1; first_a = 32'hFFFFFFFF;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldo(6'd32, 6'd36, 6'd9), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; rec = 0; repeat (10) cyc;
        chk("FP-21 T19 pending hi half r9 = ldo base: one cycle", dut.u_piu.fpstall, pc0 + 1);
        chk("FP-21 T19 ldo base = the hi lane", first_a, 32'h40500000);
        dut.gr[2] = 32'h00000300;
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd3, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldo(6'd32, 6'd36, 6'd2), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (10) cyc;
        chk("FP-14 T19 ldo base r2 (scalar) is not held by a pending r3", dut.u_piu.fpstall, pc0);
        // T20 FP-14 (r32 5a F2 class sweep): one row per fhit term that no bench held before: a pending scalar FP write
        // (fadd, slot 4) named only by that field: dot8 quad A, ldq pair B destination, dot4 rD, dot4 pair B, FP pair rD,
        // FP pair rB; each packet is held one cycle (FP-M57..FP-M62)
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd6, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b10, 6'd20, 6'd4, 6'd12, 3'd0, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("FP-14 T20 dot8 quad A element pending (r6 in r4..r7): one cycle", dut.u_piu.fpstall, pc0 + 1);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd43, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, ldq(6'd40, 6'd42, 6'd0), 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (6) cyc;
        chk("FP-14 T20 ldq pair B destination pending (r43): one cycle", dut.u_piu.fpstall, pc0 + 1);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd8, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b00, 6'd8, 6'd4, 6'd6, 3'd0, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("FP-14 T20 dot4 rD pending (r8): one cycle", dut.u_piu.fpstall, pc0 + 1);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd7, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b00, 6'd20, 6'd4, 6'd6, 3'd0, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("FP-14 T20 dot4 pair B half pending (r7): one cycle", dut.u_piu.fpstall, pc0 + 1);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd13, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, fadd2(6'd12, 6'd4, 6'd6), 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("FP-14 T20 FP pair rD half pending (r13): one cycle", dut.u_piu.fpstall, pc0 + 1);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd7, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, fadd2(6'd20, 6'd4, 6'd6), 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("FP-14 T20 FP pair rB half pending (r7): one cycle", dut.u_piu.fpstall, pc0 + 1);
        // T21 FP-14 (r33 K0d term sweep, mutate.py --terms): the forms that match exactly although a pair field names the
        // pending register's pair (r9 pending; field 8 = pair 4): a) ALU add r20 = r8 + r4, register form (imm type 00) in
        // slot 4: not held (FP-M64: sq without the 0x0F opcode test); b) ALU add r20 = r8 + 12, imm type 01, s[4:2] = 3'd3
        // in slot 4: not held (FP-M65: fp without the opcode test); c) undefined FP form imm type 11 sub-op 7, rD 8: not
        // held (FP-M63: sub-op 7 taken as defined)
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`ALU_ADD, 6'd20, 6'd8, 6'd4), 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("FP-14 T21 ALU add reading r8 (imm type 00, slot 4) is not held by a pending r9", dut.u_piu.fpstall, pc0);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, ri(`ALU_ADD, 6'd20, 6'd8, 9'd12), 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("FP-14 T21 ALU add r8 + imm (imm type 01, slot 4) is not held by a pending r9", dut.u_piu.fpstall, pc0);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd9, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`SQ_SIMD4, 2'b11, 6'd8, 6'd4, 6'd6, 3'd7, 2'b00}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("FP-14 T21 undefined FP form (imm 11 sub 7, rD r8) is not held by a pending r9", dut.u_piu.fpstall, pc0);
        // T22 FP-14 (r33 K2, BUG-436): an immediate or offset field is no register field. With r8 pending (fadd r8, slot 4):
        // a) add r20 = r4 + 64 (imm type 01, syl[10:5] = 8) in slot 4, b) ldw r21 = 64[r0] (offset syl[10:5] = 8) in slot 2,
        // c) goto T (T[5:0] = 8: syl[10:5] = 8) in slot 0 are not held (FP-M67 / FP-M68 / FP-M69); controls, each held one
        // cycle: d) add r20 = r8 + 0 (rA), e) stw 0[r0] = r8 (data rD), f) ldw r21 = 0[r8] (base)
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd8, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, ri(`ALU_ADD, 6'd20, 6'd4, 9'd64), 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("T22a add r4+64 (imm names r8): not held", dut.u_piu.fpstall, pc0);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd8, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, {`MEM_LDW, `NO_IMM, 6'd21, 6'd0, 9'd64, 2'b0}, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("T22b ldw 64[r0] (offset names r8): not held", dut.u_piu.fpstall, pc0);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd8, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        tgt = {i_addr[11:6] + 6'd1, 6'd8};
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, {`CTRL_GOTO, 2'b00, 6'd0, tgt, 3'd0, 2'b0}); hold;
        chk("T22c goto lands on its target", i_addr, tgt);
        i_rdata = 256'd0; repeat (2) cyc;
        chk("T22c goto (offset names r8): not held", dut.u_piu.fpstall, pc0);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd8, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, ri(`ALU_ADD, 6'd20, 6'd8, 9'd0), 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("T22d add r8+0 (rA of imm form): held 1", dut.u_piu.fpstall, pc0 + 1);
        chk("T22d the imm form reads the FP result", dut.gr[20], 32'h40700000);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd8, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, {`MEM_STW, `NO_IMM, 6'd8, 6'd0, 9'd0, 2'b0}, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("T22e stw 0[r0] = r8 (store data): held 1", dut.u_piu.fpstall, pc0 + 1);
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd8, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, 32'd0, 32'd0, {`MEM_LDW, `NO_IMM, 6'd21, 6'd8, 9'd0, 2'b0}, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("T22f ldw 0[r8] (base): held 1", dut.u_piu.fpstall, pc0 + 1);
        // T22 g) (r33 K3a, pfuzz v13 seed 42): xor r20 = r4, r8 with imm type 11 (not a BRIMM compare: op2sel reads
        // the register syl[10:5]) is held by a pending r8 (FP-M71)
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd8, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        pc0 = dut.u_piu.fpstall;
        i_rdata = pk(32'd0, 32'd0, 32'd0, {`ALU_XOR, 2'b11, 6'd20, 6'd4, 6'd8, 5'b0}, 32'd0, 32'd0, 32'd0, 32'd0); hold;
        i_rdata = 256'd0; repeat (2) cyc;
        chk("T22g xor imt 11 reading r8: held 1", dut.u_piu.fpstall, pc0 + 1);
        // T14 FP-13 an FP op right before STOP still writes its result
        i_rdata = pk(32'd0, 32'd0, 32'd0, rr(`FPU_FADD, 6'd48, 6'd4, 6'd5), 32'd0, 32'd0, 32'd0, 32'd0); cyc;
        i_rdata = {224'd0, `OP_STOP, 25'd0};
        k = 0;
        while (!done && k < 20) begin @(posedge clk); k = k + 1; end
        #1;
        if (!done) $display("TIMEOUT tb_fpu_pipe: no STOP after 20 cycles");
        chk("drain: STOP ends the core", done, 1'b1);
        chk("FP-13 the FP op before STOP wrote its result", dut.gr[48], 32'h40700000);
        repeat (2) @(posedge clk); #1;
        chk("drain: no fetch after STOP", i_req, 1'b0);
        chk("drain: no data access after STOP", d_req, 1'b0);
        $display("FPU PIPE: %0d passed, %0d failed", pass, fail);
        $display("RESULT: FPU PIPE %s", fail == 0 ? "PASSED" : "FAILED");
        $finish;
    end
endmodule
