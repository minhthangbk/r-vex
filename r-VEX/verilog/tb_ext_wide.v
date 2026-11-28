// tb_ext_wide.v: round r33 final verify 5a gate 3 F1 / F2 (BUG-471, BUG-472): the EXT_DMEM (D-port) copies of the
// wide memory op guards (x2a / x3a, n2 / n3 of rvex_core.v), per slot (2 and 3), on a single-port EXT core (DUAL = 0)
// and on a DUAL_D core whose port 2 always hits (DUAL = 1: the port-2 stq arms d2_we / d2_wdata). tb_k3a / tb_wide_s2
// test the bare-core guard wires; these rows test that a bad wide op never reaches the port. Bench of the 5a (claude-5a,
// /tmp/fv33g3/tb/tb_ext_wide.v), taken unchanged except this header.
// Build: run_sim_all.sh tb_ext_wide (-DDUAL=0) and tb_ext_wide_dual (-DDUAL=1).
// Rows (each in slot 2 and in slot 3):
//   SM  stq misaligned (0x102): no D access, MISALIGN + 1, ST + 1, STBYTES + 16         (SQS-03, SQS-07, PIU-23)
//   SI  stq word 3 in the PIU window (0xFDF4) / hw_sem page (0xFFF0): no D access         (SQS-04)
//   SA  stq aligned (0x100): four word writes 0x100..0x10C = A0 A1 B0 B1 in order, d_word  (SQS-02, SQS-06)
//   LM  ldd / ldq / ldo misaligned: no D access, destinations 0, LD + 1, LDBYTES + width (LDD-03, LQ-03, LO-03, PIU-23)
//   LI  ldd 0xFDFC / ldq 0xFDF4 / ldo 0xFDE4: no D access, destinations kept               (LDD-04, LQ-04, LO-04)
//   LA  aligned ldd / ldq / ldo (0x100): 2 / 4 / 8 reads in order, destinations = port words
//   FS  FP-14: fadd r11 (slot 4), then stq pair A r10:r11 in slot s: one FPSTALL, the D write of word 1 = the FP sum;
//       fadd r13 then stq: pair B high half; fadd r12 then stq: pair B low half (SQS-08)
//   FQ  FP-14: fmul r33, then ldq r32:r33, r34:r35 in slot s: one FPSTALL, the load's word is last (LQ-05)
//   FO  FP-14: fmul r43 / r46, then ldo r40..r43, r44..r47 in slot s: one FPSTALL, the load's word is last (LO-05)
//   DRAIN no D request 8 cycles after the last row
// Mutants (mutate.py, tb_ext_wide): SQS-M20 / M21 (x2a / x3a a bad stq reaches the port), LD-M26 / M27, LQ-M23 / M25,
// LO-M25 / M27 (x2a / x3a a bad ldd / ldq / ldo reads the port), SQS-M26 (port-1 slot-2 stq words swapped);
// tb_ext_wide_dual: SQS-M22..M25 (port-2 stq words / write enable).
`timescale 1ns/1ps
`include "rvex_defs.vh"
`ifndef DUAL
`define DUAL 0
`endif
module tb_ext_wide;
    reg clk = 0, reset = 1, start = 0;
    reg [255:0] ipk = 0;
    wire done, d_req, d_we, d_word, d2_req, d2_we, ireq;
    wire [31:0] cyc_o, d_addr, d_wdata, d2_addr, d2_wdata;
    wire [11:0] ia;
    integer pass = 0, fail = 0, k, s;
    reg [31:0] la [0:31]; reg [31:0] ld_ [0:31]; reg lw [0:31]; reg lword [0:31]; integer ne = 0;
    reg [31:0] mc, cst, cld, cldb, cstb, cfp;
    localparam [31:0] PRE = 32'hDEADBEEF;
    function [31:0] port; input [31:0] a; begin port = {16'hC0DE, a[15:0]}; end endfunction
    // every accepted access of both ports, port 1 first within a cycle (the MEM2-10 order)
    always @(posedge clk) if (!reset) begin
        if (d_req && ne < 32) begin la[ne] = d_addr; ld_[ne] = d_wdata; lw[ne] = d_we; lword[ne] = d_word; ne = ne + 1; end
        if (`DUAL && d2_req && ne < 32) begin la[ne] = d2_addr; ld_[ne] = d2_wdata; lw[ne] = d2_we; lword[ne] = 1'b1; ne = ne + 1; end
    end
    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(1), .DUAL_D(`DUAL)) dut(
        .clk(clk), .reset(reset), .start(start), .done(done), .cycles(cyc_o),
        .d_req(d_req), .d_we(d_we), .d_addr(d_addr), .d_wdata(d_wdata), .d_word(d_word), .d_rdata(port(d_addr)),
        .d_ready(1'b1), .d2_req(d2_req), .d2_we(d2_we), .d2_addr(d2_addr), .d2_wdata(d2_wdata),
        .d2_rdata(port(d2_addr)), .d2_hit(1'b1), .stall_cycles(),
        .i_req(ireq), .i_addr(ia), .i_rdata(ipk), .i_ready(1'b1), .istall_cycles());
    always #5 clk = ~clk;

    function [31:0] rr; input [6:0] op; input [5:0] d, a, b; begin rr = {op, 2'b00, d, a, b, 5'b0}; end endfunction
    function [31:0] stq; input [5:0] pa, pb, b; input integer off; reg [6:0] o; begin o = off / 4;
        stq = {`MEM_STQ, o[6:5], pa[5:1], o[4], b, pb[5:1], o[3], o[2:0], 2'b00}; end endfunction
    function [31:0] ldd; input [5:0] d1, d2, a; input [6:0] off; begin
        ldd = {`MEM_LDD, off[6:5], d1, a, d2, off[4:2], 2'b00}; end endfunction
    function [31:0] ldq; input [5:0] pa, pb, a; input integer off; reg [6:0] o; begin o = off / 4;
        ldq = {`MEM_LDQ, o[6:5], pa[5:1], o[4], a, pb[5:1], o[3], o[2:0], 2'b00}; end endfunction
    function [31:0] ldo; input [5:0] qa, qb, a; input integer off; reg [8:0] o; begin o = off / 4;
        ldo = {`MEM_LDO, o[8:7], qa[5:2], o[6:5], a, qb[5:2], o[4:0], 2'b00}; end endfunction
    function [255:0] at; input integer sl; input [31:0] syl; begin at = {224'd0, syl} << (32 * sl); end endfunction
    task chk; input [511:0] name; input [63:0] got, expected; begin
        if (got === expected) begin pass = pass + 1; end
        else begin fail = fail + 1; $display("FAIL DUAL=%0d slot %0d %0s got=%08x expected=%08x", `DUAL, s, name, got, expected); end
    end endtask
    task cyc; begin @(posedge clk); #1; end endtask
    reg [11:0] pcw;
    task hold; integer w; begin pcw = ia; w = 0;
        while (ia == pcw && w < 30) begin cyc; w = w + 1; end
        if (ia == pcw) begin fail = fail + 1; $display("TIMEOUT tb_ext_wide: the packet at %0d never committed", pcw); end end endtask
    task snap; begin mc = dut.u_piu.misalign; cst = dut.u_piu.st; cld = dut.u_piu.ld; cldb = dut.u_piu.ldbytes;
        cstb = dut.u_piu.stbytes; cfp = dut.u_piu.fpstall; end endtask
    task pre; begin for (k = 24; k < 48; k = k + 1) dut.gr[k] = PRE;
        dut.gr[10] = 32'hA0A0A0A0; dut.gr[11] = 32'hA1A1A1A1; dut.gr[12] = 32'hB0B0B0B0; dut.gr[13] = 32'hB1B1B1B1;
        snap; end endtask
    task run; input [31:0] base; input [255:0] p; begin dut.gr[8] = base; ne = 0; ipk = p; hold; ipk = 0; cyc; cyc; end endtask
    task fprun; input [255:0] p1, p2; begin ne = 0; ipk = p1; hold; ipk = p2; hold; ipk = 0; cyc; cyc; end endtask

    initial begin
        repeat (2) @(posedge clk);
        reset = 0; start = 1; #1;
        ipk = 256'd0; cyc;
        for (s = 2; s <= 3; s = s + 1) begin
            // SM
            pre; run(32'h102, at(s, stq(10, 12, 8, 0)));
            chk("SM stq misaligned: no D access", ne, 0);
            chk("SM stq misaligned: MISALIGN + 1", dut.u_piu.misalign, mc + 1);
            chk("SM stq misaligned: ST + 1", dut.u_piu.st, cst + 1);
            chk("SM stq misaligned: STBYTES + 16", dut.u_piu.stbytes, cstb + 16);
            // SI
            pre; run(32'hFDF4, at(s, stq(10, 12, 8, 0)));
            chk("SI stq word 3 in the PIU window: no D access", ne, 0);
            chk("SI stq PIU window: MISALIGN unchanged", dut.u_piu.misalign, mc);
            pre; run(32'hFFF0, at(s, stq(10, 12, 8, 0)));
            chk("SI stq in the hw_sem page: no D access", ne, 0);
            // SA
            pre; run(32'h100, at(s, stq(10, 12, 8, 0)));
            chk("SA stq aligned: 4 accesses", ne, 4);
            for (k = 0; k < 4; k = k + 1) begin
                chk("SA stq access k address", la[k], 32'h100 + 4 * k);
                chk("SA stq access k is a write", lw[k], 1'b1);
            end
            chk("SA stq access 0 d_word", lword[0], 1'b1);
            chk("SA stq data word 0 = r10", ld_[0], 32'hA0A0A0A0);
            chk("SA stq data word 1 = r11", ld_[1], 32'hA1A1A1A1);
            chk("SA stq data word 2 = r12", ld_[2], 32'hB0B0B0B0);
            chk("SA stq data word 3 = r13", ld_[3], 32'hB1B1B1B1);
            chk("SA stq: ST + 1", dut.u_piu.st, cst + 1);
            chk("SA stq: STBYTES + 16", dut.u_piu.stbytes, cstb + 16);
            // LM
            pre; run(32'h102, at(s, ldd(24, 25, 8, 0)));
            chk("LM ldd misaligned: no D access", ne, 0);
            chk("LM ldd misaligned: dst1 0", dut.gr[24], 0); chk("LM ldd misaligned: dst2 0", dut.gr[25], 0);
            chk("LM ldd misaligned: MISALIGN + 1", dut.u_piu.misalign, mc + 1);
            chk("LM ldd: LD + 1", dut.u_piu.ld, cld + 1); chk("LM ldd: LDBYTES + 8", dut.u_piu.ldbytes, cldb + 8);
            pre; run(32'h102, at(s, ldq(32, 34, 8, 0)));
            chk("LM ldq misaligned: no D access", ne, 0);
            for (k = 32; k < 36; k = k + 1) chk("LM ldq misaligned: destination 0", dut.gr[k], 0);
            chk("LM ldq misaligned: MISALIGN + 1", dut.u_piu.misalign, mc + 1);
            chk("LM ldq: LD + 1", dut.u_piu.ld, cld + 1); chk("LM ldq: LDBYTES + 16", dut.u_piu.ldbytes, cldb + 16);
            pre; run(32'h102, at(s, ldo(40, 44, 8, 0)));
            chk("LM ldo misaligned: no D access", ne, 0);
            for (k = 40; k < 48; k = k + 1) chk("LM ldo misaligned: destination 0", dut.gr[k], 0);
            chk("LM ldo misaligned: MISALIGN + 1", dut.u_piu.misalign, mc + 1);
            chk("LM ldo: LD + 1", dut.u_piu.ld, cld + 1); chk("LM ldo: LDBYTES + 32", dut.u_piu.ldbytes, cldb + 32);
            // LI
            pre; run(32'hFDFC, at(s, ldd(24, 25, 8, 0)));
            chk("LI ldd ea + 4 in the PIU window: no D access", ne, 0);
            chk("LI ldd: dst1 kept", dut.gr[24], PRE); chk("LI ldd: dst2 kept", dut.gr[25], PRE);
            pre; run(32'hFDF4, at(s, ldq(32, 34, 8, 0)));
            chk("LI ldq word 3 in the PIU window: no D access", ne, 0);
            for (k = 32; k < 36; k = k + 1) chk("LI ldq: destination kept", dut.gr[k], PRE);
            pre; run(32'hFDE4, at(s, ldo(40, 44, 8, 0)));
            chk("LI ldo word 7 in the PIU window: no D access", ne, 0);
            for (k = 40; k < 48; k = k + 1) chk("LI ldo: destination kept", dut.gr[k], PRE);
            chk("LI: MISALIGN unchanged", dut.u_piu.misalign, mc);
            // LA
            pre; run(32'h100, at(s, ldd(24, 25, 8, 0)));
            chk("LA ldd: 2 accesses", ne, 2);
            for (k = 0; k < 2; k = k + 1) begin chk("LA ldd address", la[k], 32'h100 + 4 * k); chk("LA ldd read", lw[k], 0); end
            chk("LA ldd dst1", dut.gr[24], port(32'h100)); chk("LA ldd dst2", dut.gr[25], port(32'h104));
            pre; run(32'h100, at(s, ldq(32, 34, 8, 0)));
            chk("LA ldq: 4 accesses", ne, 4);
            for (k = 0; k < 4; k = k + 1) begin chk("LA ldq address", la[k], 32'h100 + 4 * k); chk("LA ldq word", dut.gr[32 + k], port(32'h100 + 4 * k)); end
            pre; run(32'h100, at(s, ldo(40, 44, 8, 0)));
            chk("LA ldo: 8 accesses", ne, 8);
            for (k = 0; k < 8; k = k + 1) begin chk("LA ldo address", la[k], 32'h100 + 4 * k); chk("LA ldo word", dut.gr[40 + k], port(32'h100 + 4 * k)); end
            // FS: FP-14 on the stq fields in slot s (fadd 1.0 + 2.0 = 3.0 = 0x40400000)
            pre; dut.gr[4] = 32'h3F800000; dut.gr[5] = 32'h40000000; dut.gr[8] = 32'h100;
            fprun(at(4, rr(`FPU_FADD, 6'd11, 6'd4, 6'd5)), at(s, stq(10, 12, 8, 0)));
            chk("FS stq pair A high half pending: one FPSTALL", dut.u_piu.fpstall, cfp + 1);
            chk("FS stq pair A: 4 accesses", ne, 4);
            chk("FS stq pair A: word 1 = the FP sum", ld_[1], 32'h40400000);
            pre; dut.gr[4] = 32'h3F800000; dut.gr[5] = 32'h40000000; dut.gr[8] = 32'h100;
            fprun(at(5, rr(`FPU_FADD, 6'd13, 6'd4, 6'd5)), at(s, stq(10, 12, 8, 0)));
            chk("FS stq pair B high half pending: one FPSTALL", dut.u_piu.fpstall, cfp + 1);
            chk("FS stq pair B: word 3 = the FP sum", ld_[3], 32'h40400000);
            pre; dut.gr[4] = 32'h3F800000; dut.gr[5] = 32'h40000000; dut.gr[8] = 32'h100;
            fprun(at(6, rr(`FPU_FADD, 6'd12, 6'd4, 6'd5)), at(s, stq(10, 12, 8, 0)));
            chk("FS stq pair B low half pending: one FPSTALL", dut.u_piu.fpstall, cfp + 1);
            chk("FS stq pair B: word 2 = the FP sum", ld_[2], 32'h40400000);
            // FQ / FO: WAW of a wide load destination with a pending FP result (fmul 1.5 x 2.25 = 3.375 = 0x40580000)
            pre; dut.gr[4] = 32'h3FC00000; dut.gr[5] = 32'h40100000; dut.gr[8] = 32'h100;
            fprun(at(7, rr(`FPU_FMUL, 6'd33, 6'd4, 6'd5)), at(s, ldq(32, 34, 8, 0)));
            chk("FQ ldq pair A high half pending: one FPSTALL", dut.u_piu.fpstall, cfp + 1);
            chk("FQ ldq: the load's word is last", dut.gr[33], port(32'h104));
            pre; dut.gr[4] = 32'h3FC00000; dut.gr[5] = 32'h40100000; dut.gr[8] = 32'h100;
            fprun(at(4, rr(`FPU_FMUL, 6'd43, 6'd4, 6'd5)), at(s, ldo(40, 44, 8, 0)));
            chk("FO ldo quad A element 3 pending: one FPSTALL", dut.u_piu.fpstall, cfp + 1);
            chk("FO ldo: the load's word is last", dut.gr[43], port(32'h10C));
            pre; dut.gr[4] = 32'h3FC00000; dut.gr[5] = 32'h40100000; dut.gr[8] = 32'h100;
            fprun(at(5, rr(`FPU_FMUL, 6'd46, 6'd4, 6'd5)), at(s, ldo(40, 44, 8, 0)));
            chk("FO ldo quad B element 2 pending: one FPSTALL", dut.u_piu.fpstall, cfp + 1);
            chk("FO ldo quad B: the load's word is last", dut.gr[46], port(32'h118));
        end
        // drain: no D request 8 cycles after the last row (RR-11)
        k = 0; repeat (8) begin cyc; if (d_req || d2_req) k = k + 1; end
        s = 0; chk("DRAIN no D request", k, 0);
        $display("EXT_WIDE DUAL=%0d: %0d passed, %0d failed", `DUAL, pass, fail);
        $display("RESULT: EXT_WIDE %s", fail == 0 ? "PASSED" : "FAILED");
        $finish;
    end
endmodule
