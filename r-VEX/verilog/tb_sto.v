// tb_sto.v (round r36 K3, reviews/contracts/sto.md ST-01..09): the 256-bit stores (sto, opcode 0x10) of the store-only
// units in slots 0 / 1. Three cores get the same packets: b (bare), e (EXT_DMEM with random misses; DUAL_D by -DDUAL=1,
// port 2 hits at random) and o (bare, STO = 0: the off switch, opcode 0x10 undefined). The expected values come from a
// reference model in this bench (loads read the memory before the packet, then the stores in slot order 0, 1, 2, 3).
//   R rows   NR random packets: slots 0 / 1 sto (aligned, misaligned, any word in the I/O page, every offset sign, quads
//            r0..r3 and one quad twice), slots 2 / 3 ldw / ldq / ldo / stw / sth / stb / stq on the same 128 bytes, an ALU
//            op of slot 4 that overwrites a data register (WAR): memory, load destinations, ST / STBYTES / MISALIGN /
//            ALU counters of b, e, o; e: the access log (loads, slot 0's sto, slot 1's, the slot-2 / 3 stores: address,
//            write enable, data, d_word), MEMSEQ, no two writes of one word in one cycle
//   W / V    another master writes between two accesses of a packet; two sub-word stores of the PIU CTRL word
//   D rows   U: 0x10 in slots 2..7 writes nothing and counts as ALU; I: word 7 / word 0 only in the I/O page, per slot;
//            M: misaligned by 1, 2, 3, per slot; B: beside a taken branch of the other slot; P: 1024 bits in one packet
//   F rows   FP-14 (ST-09): a pending FP result named by the base or an element of either quad holds the packet once, a
//            neighbour outside the fields does not; with STO = 0 the fields match exactly
// Build: run_sim_all.sh tb_sto (-DDUAL=0) and tb_sto_dual (-DDUAL=1).
`timescale 1ns/1ps
`include "rvex_defs.vh"
`ifndef DUAL
`define DUAL 0
`endif
module tb_sto;
    localparam NR = 1000;
    reg clk = 0, reset = 1, start = 0;
    always #5 clk = ~clk;
    reg [255:0] ipk = 0;
    reg arb = 0, are = 0, aro = 0;
    integer pass = 0, fail = 0, k, j, s, n, row, seed = 36;

    rvex_core #(.EXT_IMEM(1)) b(.clk(clk), .reset(reset), .start(start), .done(), .cycles(),
        .d_req(), .d_we(), .d_addr(), .d_wdata(), .d_word(), .d_rdata(32'd0), .d_ready(1'b1),
        .d2_req(), .d2_we(), .d2_addr(), .d2_wdata(), .d2_rdata(32'd0), .d2_hit(1'b0), .stall_cycles(),
        .i_req(), .i_addr(), .i_rdata(ipk), .i_ready(arb), .istall_cycles());
    rvex_core #(.EXT_IMEM(1), .STO(0)) o(.clk(clk), .reset(reset), .start(start), .done(), .cycles(),
        .d_req(), .d_we(), .d_addr(), .d_wdata(), .d_word(), .d_rdata(32'd0), .d_ready(1'b1),
        .d2_req(), .d2_we(), .d2_addr(), .d2_wdata(), .d2_rdata(32'd0), .d2_hit(1'b0), .stall_cycles(),
        .i_req(), .i_addr(), .i_rdata(ipk), .i_ready(aro), .istall_cycles());
    reg  [31:0] xm [0:16383], rm [0:16383], ro [0:16383], r0m [0:16383];
    wire d_req, d_we, d_word, d2_req, d2_we; wire [31:0] d_addr, d_wdata, d2_addr, d2_wdata;
    reg  rdy = 1, hit2 = 1;
    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(1), .DUAL_D(`DUAL)) e(.clk(clk), .reset(reset), .start(start), .done(), .cycles(),
        .d_req(d_req), .d_we(d_we), .d_addr(d_addr), .d_wdata(d_wdata), .d_word(d_word), .d_rdata(xm[d_addr[15:2]]),
        .d_ready(rdy), .d2_req(d2_req), .d2_we(d2_we), .d2_addr(d2_addr), .d2_wdata(d2_wdata),
        .d2_rdata(xm[d2_addr[15:2]]), .d2_hit(hit2), .stall_cycles(),
        .i_req(), .i_addr(), .i_rdata(ipk), .i_ready(are), .istall_cycles());
    // RR-11 (r36 fix review 1 F4): cycles with an I / D request or a commit of a core that has reached done, counted over
    // the whole run up to $finish (as tb_sto_cpair's `late`) and checked last, after a 64-cycle tail (ST-M182 / ST-M183)
    integer late = 0;
    always @(posedge clk) if ((b.done === 1'b1 && (b.i_req | b.d_req | b.d2_req | b.commit) !== 1'b0) ||
                              (e.done === 1'b1 && (e.i_req | d_req | d2_req | e.commit) !== 1'b0) ||
                              (o.done === 1'b1 && (o.i_req | o.d_req | o.d2_req | o.commit) !== 1'b0)) late = late + 1;
    reg [31:0] xa [0:63], xv [0:63]; reg xw [0:63], xq [0:63]; integer nx = 0, np2 = 0; reg pin2 = 0, sw23 = 0;   // the expected accesses
    // access log of e, port 1 first within a cycle (port 2 completes with port 1)
    reg [31:0] la [0:63], lv [0:63]; reg lw [0:63], lq [0:63]; integer nl = 0, clash = 0, nd = 0, ndst = 0, nsem = 0;
    always @(posedge clk) if (!reset) begin
        if (b.commit) arb <= 1'b0;
        if (e.commit) are <= 1'b0;
        if (o.commit) aro <= 1'b0;
        if (`DUAL && pin2 && d_req && d2_req !== (nl + 1 < nx && !sw23 && !(nl + 1 < nx && xw[nl] && xw[nl + 1] && xa[nl] == xa[nl + 1]))) np2 = np2 + 1;
        if (d_req && !rdy) ndst = ndst + 1;
        if (d_req && !rdy && d_addr[15:8] == 8'hFF) nsem = nsem + 1;
        if (d_req && rdy) begin
            la[nl] = d_addr; lv[nl] = d_wdata; lw[nl] = d_we; lq[nl] = d_word; nl = nl + 1;
            if (d_we) xm[d_addr[15:2]] <= d_wdata;
            if (`DUAL && d2_req && hit2) begin
                la[nl] = d2_addr; lv[nl] = d2_wdata; lw[nl] = d2_we; lq[nl] = 1'b1; nl = nl + 1; nd = nd + 1;
                if (d_we && d2_we && d_addr[15:2] == d2_addr[15:2]) clash = clash + 1;
                if (d2_we) xm[d2_addr[15:2]] <= d2_wdata;
            end
        end
        rdy <= ($urandom(seed) % 4) != 0; hit2 <= ($urandom(seed) % 4) != 0;
    end

    integer poke = 0;
    always @(negedge clk) if (poke != 0 && nl >= poke) begin xm[64] = {xm[64][31:16], 8'hFF, xm[64][7:0]}; poke = 0; end

    function [31:0] wide; input [6:0] op; input [5:0] qa, qb, a; input integer off; reg [8:0] w; begin w = off >>> 2;   // LO-01 / ST-01
        wide = {op, w[8:7], qa[5:2], w[6:5], a, qb[5:2], w[4:0], 2'b00}; end endfunction
    function [31:0] quadop; input [6:0] op; input [5:0] pa, pb, a; input integer off; reg [6:0] w; begin w = off >>> 2;   // LQ-01 / SQS-01
        quadop = {op, w[6:5], pa[5:1], w[4], a, pb[5:1], w[3], w[2:0], 2'b00}; end endfunction
    function [31:0] mop; input [6:0] op; input [5:0] r, a; input [8:0] off; begin mop = {op, 2'b00, r, a, off, 2'b00}; end endfunction
    function [31:0] rr; input [6:0] op; input [5:0] d, a, c; begin rr = {op, 2'b00, d, a, c, 5'b0}; end endfunction
    function [31:0] ri; input [6:0] op; input [5:0] d, a; input [8:0] i; begin ri = {op, `SHORT_IMM, d, a, i, 2'b00}; end endfunction
    function [255:0] at; input integer sl; input [31:0] syl; begin at = {224'd0, syl} << (32 * sl); end endfunction
    function io; input [31:0] a; begin io = a[15:8] == 8'hFE || a[15:8] == 8'hFF; end endfunction
    function bad8; input [31:0] a; integer q; begin bad8 = 0; for (q = 0; q < 8; q = q + 1) if (io(a + 4 * q)) bad8 = 1; end endfunction
    task chk; input [639:0] name; input [63:0] got, expected; begin
        if (got === expected) pass = pass + 1;
        else begin fail = fail + 1; if (fail < 40) $display("FAIL DUAL=%0d row %0d %0s got=%08x expected=%08x", `DUAL, row, name, got, expected); end
    end endtask
    task setr; input [5:0] r; input [31:0] v; begin b.gr[r] = v; e.gr[r] = v; o.gr[r] = v; end endtask
    task setm; input integer w; input [31:0] v; begin b.dmem[w] = v; o.dmem[w] = v; xm[w] = v; rm[w] = v; ro[w] = v; end endtask
    reg [31:0] st_b, sb_b, mi_b, al_b, st_o, al_o, mi_o, st_e, sb_e, mi_e, ms_e, ms_b, fp_b, fp_e, fp_o, ds_e;
    task snap; begin st_b = b.u_piu.st; sb_b = b.u_piu.stbytes; mi_b = b.u_piu.misalign; al_b = b.u_piu.alu; st_o = o.u_piu.st;
        al_o = o.u_piu.alu; mi_o = o.u_piu.misalign; st_e = e.u_piu.st; sb_e = e.u_piu.stbytes; mi_e = e.u_piu.misalign;
        ms_e = e.u_piu.memseq; ms_b = b.u_piu.memseq; fp_b = b.u_piu.fpstall; fp_e = e.u_piu.fpstall; fp_o = o.u_piu.fpstall; ds_e = e.u_piu.dstall;
        nl = 0; nd = 0; ndst = 0; end endtask
    task go; input [255:0] p; integer w; begin   // one packet on the three cores
        ipk = p; arb = 1; are = 1; aro = 1; w = 0;
        while ((arb || are || aro) && w < 400) begin @(posedge clk); #1; w = w + 1; end
        if (arb || are || aro) begin fail = fail + 1; $display("TIMEOUT tb_sto: row %0d: a core never committed (%b%b%b) (RR-11)", row, arb, are, aro); $finish; end
    end endtask

    // ---- one random packet and its model ----
    reg [31:0] ea [0:3], g [0:63], gx [0:63]; integer kind [0:3]; reg [31:0] sy [0:3]; integer off, sz, nst_, nby, nmis, nsto, warr;
    reg [5:0] qa [0:3], qb [0:3];
    reg [31:0] t, m;
    task put; input [31:0] a, v; input we, q; begin xa[nx] = a; xv[nx] = v; xw[nx] = we; xq[nx] = q; nx = nx + 1; end endtask
    task wr; input [31:0] a, v; input both; begin rm[a[15:2]] = v; if (both) ro[a[15:2]] = v; end endtask
    function integer rnd; input integer lim; begin rnd = $urandom(seed) % lim; end endfunction
    task qst; input integer sl; integer q; begin   // sto of slot sl: model
        nsto = nsto + 1;
        if (bad8(ea[sl])) begin end
        else if (ea[sl][1:0] != 0) nmis = nmis + 1;
        else for (q = 0; q < 8; q = q + 1) begin
            t = g[(q < 4 ? qa[sl] : qb[sl]) + (q & 3)];
            wr(ea[sl] + 4 * q, t, 0); put(ea[sl] + 4 * q, t, 1, 1);
        end
    end endtask
    // kinds of slots 2 / 3: 0 none, 1 ldw, 2 ldq, 3 ldo, 4 stw, 5 sth, 6 stb, 7 stq; slot 2 loads into r16..r23, slot 3 into r24..r31
    task ldm; input integer sl; integer q, nw; reg [5:0] d; begin
        d = sl == 2 ? 16 : 24; nw = kind[sl] == 1 ? 1 : kind[sl] == 2 ? 4 : 8;
        for (q = 0; q < nw; q = q + 1) begin gx[d + q] = r0m[ea[sl][15:2] + q]; put(ea[sl] + 4 * q, 0, 0, kind[sl] == 1); end
    end endtask
    function [31:0] mrg; input integer kd; input [31:0] old, v; input [1:0] p; begin
        mrg = kd == 4 ? v : kd == 5 ? (p[1] ? {old[31:16], v[15:0]} : {v[15:0], old[15:0]}) :
              p == 0 ? {v[7:0], old[23:0]} : p == 1 ? {old[31:24], v[7:0], old[15:0]} :
              p == 2 ? {old[31:16], v[7:0], old[7:0]} : {old[31:8], v[7:0]}; end endfunction
    task stm; input integer sl; integer q; begin
        nst_ = nst_ + 1;
        if (kind[sl] == 7) begin nby = nby + 16;
            for (q = 0; q < 4; q = q + 1) begin t = g[(q < 2 ? qa[sl] : qb[sl]) + (q & 1)]; wr(ea[sl] + 4 * q, t, 1); put(ea[sl] + 4 * q, t, 1, 1); end end
        else begin nby = nby + (kind[sl] == 4 ? 4 : kind[sl] == 5 ? 2 : 1);
            ro[ea[sl][15:2]] = mrg(kind[sl], ro[ea[sl][15:2]], g[qa[sl]], ea[sl][1:0]);
            rm[ea[sl][15:2]] = mrg(kind[sl], rm[ea[sl][15:2]], g[qa[sl]], ea[sl][1:0]);
            put(ea[sl] & ~32'd3, rm[ea[sl][15:2]], 1, kind[sl] == 4); end
    end endtask
    task rpkt; integer q, hasal; reg [255:0] p; reg [8:0] im; begin
        for (q = 1; q < 64; q = q + 1) begin g[q] = $urandom(seed); end
        g[0] = 0; nx = 0; nst_ = 0; nby = 0; nmis = 0; nsto = 0;
        for (q = 0; q < 2; q = q + 1) begin   // slots 0 / 1
            kind[q] = rnd(5) != 0; off = 4 * rnd(512) - 1024;
            case (rnd(12))
                0: ea[q] = 32'hFDC0 + 4 * rnd(20);            // around the first I/O page
                1: ea[q] = 32'hFEE0 + 4 * rnd(80);            // inside it and past its end (words past 64 KB)
                2: ea[q] = 32'h100 + rnd(64);                 // any alignment
                default: ea[q] = 32'h100 + 4 * rnd(24);
            endcase
            qa[q] = rnd(16) == 0 ? 0 : 32 + 4 * rnd(8); qb[q] = rnd(16) == 0 ? qa[q] : rnd(16) == 0 ? 0 : 32 + 4 * rnd(8);
            g[8 + q] = ea[q] - off;
            sy[q] = kind[q] ? wide(`MEM_STO, qa[q], qb[q], 8 + q, off) : 32'd0;
        end
        for (q = 2; q < 4; q = q + 1) begin
            kind[q] = rnd(8); if (q == 3 && kind[2] == 7 && kind[3] >= 4) kind[3] = rnd(4);
            if (q == 3 && kind[3] == 7 && kind[2] >= 4) kind[3] = 4 + rnd(3);
            sz = kind[q] == 5 ? 2 : kind[q] == 6 ? 1 : 4;
            ea[q] = 32'h100 + sz * rnd(96 / sz);
            off = (kind[q] == 2 || kind[q] == 7) ? 4 * rnd(128) - 256 : kind[q] == 3 ? 4 * rnd(512) - 1024 : rnd(64) * 4;
            qa[q] = 32 + 2 * rnd(16); qb[q] = 32 + 2 * rnd(16); g[8 + q] = ea[q] - off;
            case (kind[q])
                0: sy[q] = 0;
                1: sy[q] = mop(`MEM_LDW, q == 2 ? 16 : 24, 8 + q, off);
                2: sy[q] = quadop(`MEM_LDQ, q == 2 ? 16 : 24, q == 2 ? 18 : 26, 8 + q, off);
                3: sy[q] = wide(`MEM_LDO, q == 2 ? 16 : 24, q == 2 ? 20 : 28, 8 + q, off);
                4: sy[q] = mop(`MEM_STW, qa[q], 8 + q, off);
                5: sy[q] = mop(`MEM_STH, qa[q], 8 + q, off);
                6: sy[q] = mop(`MEM_STB, qa[q], 8 + q, off);
                default: sy[q] = quadop(`MEM_STQ, qa[q], qb[q], 8 + q, off);
            endcase
        end
        for (q = 1; q < 64; q = q + 1) begin gx[q] = g[q]; setr(q, g[q]); end
        warr = 32 + rnd(32); im = rnd(512); gx[warr] = im;       // slot 4 overwrites a data register (the stores read the old one)
        p = {96'd0, ri(`ALU_ADD, warr, 6'd0, im), sy[3], sy[2], sy[1], sy[0]};
        for (q = 60; q < 110; q = q + 1) begin if (rnd(4) == 0) setm(q, $urandom(seed)); r0m[q] = rm[q]; ro[q] = rm[q]; o.dmem[q] = rm[q]; end
        // model: loads, slot 0, slot 1, slot 2 / 3 stores
        for (q = 2; q < 4; q = q + 1) if (kind[q] >= 1 && kind[q] <= 3) ldm(q);
        for (q = 0; q < 2; q = q + 1) if (kind[q]) qst(q);
        for (q = 2; q < 4; q = q + 1) if (kind[q] >= 4) stm(q);
        // port 2 (DUAL): every access pair but two writes of one word; none in a packet with two slot-2 / 3 stores of one word
        sw23 = kind[2] >= 4 && kind[3] >= 4 && ea[2][31:2] == ea[3][31:2]; pin2 = 1; np2 = 0;
        snap; go(p); @(posedge clk); #1; pin2 = 0;
        chk("R EXT port-2 requests", np2, 0);
        for (q = 60; q < 110; q = q + 1) begin
            chk("R memory word (bare)", b.dmem[q], rm[q]); chk("R memory word (EXT)", xm[q], rm[q]); chk("R memory word (STO = 0)", o.dmem[q], ro[q]); end
        for (q = 16; q < 64; q = q + 1) begin chk("R GR (bare)", b.gr[q], gx[q]); chk("R GR (EXT)", e.gr[q], gx[q]); chk("R GR (STO = 0)", o.gr[q], gx[q]); end
        chk("R ST (bare)", b.u_piu.st - st_b, nst_ + nsto); chk("R ST (EXT)", e.u_piu.st - st_e, nst_ + nsto);
        chk("R ST (STO = 0)", o.u_piu.st - st_o, nst_);
        chk("R STBYTES (bare)", b.u_piu.stbytes - sb_b, nby + 32 * nsto); chk("R STBYTES (EXT)", e.u_piu.stbytes - sb_e, nby + 32 * nsto);
        chk("R MISALIGN (bare)", b.u_piu.misalign - mi_b, nmis); chk("R MISALIGN (EXT)", e.u_piu.misalign - mi_e, nmis);
        chk("R MISALIGN (STO = 0)", o.u_piu.misalign - mi_o, 0);
        chk("R ALU (bare)", b.u_piu.alu - al_b, 1); chk("R ALU (STO = 0): an sto is an undefined op", o.u_piu.alu - al_o, 1 + nsto);
        chk("R MEMSEQ (bare)", b.u_piu.memseq - ms_b, 0);   // the bare core never holds for an sto
        chk("R EXT accesses", nl, nx); chk("R EXT DSTALL", e.u_piu.dstall - ds_e, ndst);
        chk("R EXT MEMSEQ", e.u_piu.memseq - ms_e, nx == 0 ? 0 : nx - 1 - nd);
        for (q = 0; q < nx; q = q + 1) begin
            chk("R EXT access address", la[q], xa[q]); chk("R EXT access write", lw[q], xw[q]);
            if (xw[q]) chk("R EXT access data", lv[q], xv[q]);
            if (xq[q]) chk("R EXT access d_word (a word load or store)", lq[q], 1'b1);
            if (!xq[q] && `DUAL == 0) chk("R EXT access d_word 0 (wide load, sub-word)", lq[q], 1'b0); end
        chk("R EXT two writes of one word in a cycle", clash, 0);
        for (q = 60; q < 110; q = q + 1) if (e.dmem[q] !== 32'hE0E0_0000 + q) chk("R EXT: the core's own dmem is never written", e.dmem[q], 32'hE0E0_0000 + q);
        // the memory of b and e outside the window stays (the I/O and misaligned rows)
        for (q = 16240; q < 16384; q = q + 1) begin
            if (b.dmem[q] !== rm[q]) begin chk("R memory near the I/O page (bare)", b.dmem[q], rm[q]); end
            if (xm[q] !== rm[q]) begin chk("R memory near the I/O page (EXT)", xm[q], rm[q]); end end
        for (q = 0; q < 60; q = q + 1) if (b.dmem[q] !== rm[q] || xm[q] !== rm[q]) chk("R memory below the window", b.dmem[q], rm[q]);
    end endtask
    task clean; begin for (k = 0; k < 16384; k = k + 1) setm(k, 32'h5EED_0000 + k); end endtask
    task same; input [639:0] name; integer bd; begin bd = 0;
        for (k = 0; k < 16384; k = k + 1) if (b.dmem[k] !== rm[k] || xm[k] !== rm[k]) bd = bd + 1; chk(name, bd, 0); end endtask
    task regs; begin for (k = 16; k < 64; k = k + 1) setr(k, 32'hD000_0000 + k); for (k = 2; k < 16; k = k + 1) setr(k, 0); end endtask

    // ---- FP-14 ----
    task fprow; input integer sl; input [5:0] pend; input integer want, wanto; input [639:0] name; begin
        regs; setr(4, 32'h3F800000); setr(5, 32'h40000000); setr(8, 32'h200); snap;
        go(at(4 + (pend & 3), rr(`FPU_FADD, pend, 6'd4, 6'd5)));
        go(at(sl, wide(`MEM_STO, 6'd40, 6'd48, 6'd8, 0)));
        chk(name, {b.u_piu.fpstall - fp_b, e.u_piu.fpstall - fp_e}, {32'd0 + want, 32'd0 + want});
        chk({name, " (STO = 0)"}, o.u_piu.fpstall - fp_o, wanto);
        @(posedge clk); #1;
        if (pend >= 40 && pend < 44) begin chk({name, ": the stored word is the FP sum (bare)"}, b.dmem[128 + pend - 40], 32'h40400000);
            chk({name, ": the stored word is the FP sum (EXT)"}, xm[128 + pend - 40], 32'h40400000); end
        if (pend >= 48 && pend < 52) begin chk({name, ": the stored word is the FP sum (bare)"}, b.dmem[132 + pend - 48], 32'h40400000);
            chk({name, ": the stored word is the FP sum (EXT)"}, xm[132 + pend - 48], 32'h40400000); end
    end endtask

    initial begin
        row = 0;
        for (k = 0; k < 16384; k = k + 1) begin xm[k] = 0; e.dmem[k] = 32'hE0E0_0000 + k; end
        repeat (2) @(posedge clk); #1;
        reset = 0; start = 1; clean; regs; @(posedge clk); #1; start = 0;
        for (row = 1; row <= NR; row = row + 1) rpkt;
        // U: 0x10 outside slots 0 / 1
        for (s = 2; s < 8; s = s + 1) begin row = 10000 + s;
            clean; regs; setr(8, 32'h100); snap; go(at(s, wide(`MEM_STO, 6'd40, 6'd44, 6'd8, 0))); @(posedge clk); #1;
            same("U 0x10 in slots 2..7 writes no memory");
            for (k = 16; k < 64; k = k + 1) chk("U 0x10 in slots 2..7 writes no GR", b.gr[k], 32'hD000_0000 + k);
            chk("U ST unchanged", b.u_piu.st - st_b, 0); chk("U ALU + 1", b.u_piu.alu - al_b, 1); chk("U no D access", nl, 0);
        end
        for (s = 0; s < 2; s = s + 1) begin
            // I: the ends of the I/O pages; M: misaligned
            for (j = 0; j < 6; j = j + 1) begin row = 11000 + 10 * s + j;
                clean; regs; case (j) 0: n = 32'hFDE4; 1: n = 32'hFDFC; 2: n = 32'hFFFC; 3: n = 32'h101; 4: n = 32'h102; default: n = 32'h103; endcase
                setr(8, n); snap; go(at(s, wide(`MEM_STO, 6'd40, 6'd44, 6'd8, 0))); @(posedge clk); #1;
                same("I / M nothing written"); chk("I / M no D access", nl, 0);
                chk("I / M MISALIGN (bare)", b.u_piu.misalign - mi_b, j >= 3); chk("I / M MISALIGN (EXT)", e.u_piu.misalign - mi_e, j >= 3);
                chk("I / M ST + 1", b.u_piu.st - st_b, 1); chk("I / M STBYTES + 32", b.u_piu.stbytes - sb_b, 32);
            end
            // a misaligned address in the I/O page counts no MISALIGN (SQS-03)
            row = 11500 + s; clean; regs; setr(8, 32'hFE02); snap; go(at(s, wide(`MEM_STO, 6'd40, 6'd44, 6'd8, 0)));
            @(posedge clk); #1; chk("I misaligned in the I/O page: MISALIGN unchanged", b.u_piu.misalign - mi_b, 0);
            // I0: the last word below the I/O page is stored (0xFDE0)
            row = 11600 + s; clean; regs; setr(8, 32'hFDE0); snap; go(at(s, wide(`MEM_STO, 6'd40, 6'd44, 6'd8, 0)));
            @(posedge clk); #1; for (k = 0; k < 8; k = k + 1) rm[16248 + k] = 32'hD000_0028 + k; same("I 0xFDE0: eight words stored");
            // B: a taken goto in the other slot (slot 1 goto beside a slot-0 sto, slot 0 goto beside a slot-1 sto)
            row = 12000 + s; clean; regs; setr(8, 32'h100); snap;
            go(at(s, wide(`MEM_STO, 6'd40, 6'd44, 6'd8, 0)) | at(1 - s, {`CTRL_GOTO, 8'd0, 12'h123, 5'd0}));
            chk("B taken goto beside the sto", b.pc, 12'h123); @(posedge clk); #1;
            for (k = 0; k < 8; k = k + 1) rm[64 + k] = 32'hD000_0028 + k; same("B the sto is stored");
        end
        // P: two ldo + two sto, the four memory ops of one packet (1024 bits)
        row = 13000; clean; regs; setr(8, 32'h100); setr(9, 32'h200); snap; n = b.u_piu.ldbytes; j = b.u_piu.pkt;
        go(at(0, wide(`MEM_STO, 6'd40, 6'd44, 6'd9, 0)) | at(1, wide(`MEM_STO, 6'd48, 6'd52, 6'd9, 32)) |
           at(2, wide(`MEM_LDO, 6'd16, 6'd20, 6'd8, 0)) | at(3, wide(`MEM_LDO, 6'd24, 6'd28, 6'd8, 32)));
        chk("P one packet", b.u_piu.pkt - j, 1);
        @(posedge clk); #1; chk("P 128 bytes in one packet", (b.u_piu.ldbytes - n) + (b.u_piu.stbytes - sb_b), 128);
        for (k = 0; k < 16; k = k + 1) begin chk("P loads (bare)", b.gr[16 + k], 32'h5EED_0040 + k); chk("P loads (EXT)", e.gr[16 + k], 32'h5EED_0040 + k);
            rm[128 + k] = 32'hD000_0028 + k; end
        same("P stores"); chk("P EXT: 32 accesses", nl, 32);
        // S: SEMSTALL counts the waits of a load in the hw_sem page, not those of the sto's words beside it (slots 2 and 3)
        for (s = 2; s < 4; s = s + 1) for (j = 0; j < 4; j = j + 1) begin row = 13500 + 10 * s + j;
            clean; regs; setr(8, 32'hFF00); setr(9, 32'h200); snap; n = e.u_piu.semstall; nsem = 0;
            go(at(0, wide(`MEM_STO, 6'd40, 6'd44, 6'd9, 0)) | at(s, mop(`MEM_LDW, 6'd16, 6'd8, 9'd0)));
            @(posedge clk); #1; chk("S SEMSTALL", e.u_piu.semstall - n, nsem); chk("S 9 accesses", nl, 9); end
        // W: another master (poke) writes byte 2 of word 0x100 between two accesses of one packet: a sub-word store merges
        // into the word its own access reads (EXT: never into a word forwarded inside the packet)
        row = 13700; clean; regs; setr(8, 32'h100); snap; poke = 1;            // MEM2-03: slot 2 stb byte 0, slot 3 stb byte 1
        go(at(2, mop(`MEM_STB, 6'd40, 6'd8, 9'd0)) | at(3, mop(`MEM_STB, 6'd41, 6'd8, 9'd1))); @(posedge clk); #1;
        chk("W two stb, the other master's byte stays", xm[64], 32'h2829_FF40); chk("W poked", poke, 0);
        for (s = 0; s < 2; s = s + 1) for (j = 2; j < 4; j = j + 1) begin row = 13710 + 10 * s + j;   // ST-06: sto, then stb of its word 0
            clean; regs; setr(8, 32'h100); snap; poke = 2;
            go(at(s, wide(`MEM_STO, 6'd40, 6'd44, 6'd8, 0)) | at(j, mop(`MEM_STB, 6'd41, 6'd8, 9'd0))); @(posedge clk); #1;
            chk("W sto + stb, the other master's byte stays", xm[64], 32'h2900_FF28); chk("W poked", poke, 0); end
        // V: two sub-word stores of one PIU word (CTRL) in one packet: slot 3 merges into slot 2's bytes, bare and EXT (MEM2-03)
        row = 13800; regs; setr(8, 127); go(at(0, ri(`ALU_SHL, 6'd8, 6'd8, 9'd9))); setr(9, 1); b.u_piu.en = 0; e.u_piu.en = 0; o.u_piu.en = 0;
        go(at(2, mop(`MEM_STB, 6'd9, 6'd8, 9'd3)) | at(3, mop(`MEM_STB, 6'd0, 6'd8, 9'd0))); @(posedge clk); #1;
        chk("V EN set by slot 2's byte (bare)", b.u_piu.en, 1); chk("V EN set by slot 2's byte (EXT)", e.u_piu.en, 1);
        b.u_piu.en = 1; e.u_piu.en = 1; o.u_piu.en = 1;
        // F
        for (s = 0; s < 2; s = s + 1) begin row = 14000 + s; clean;
            fprow(s, 8, 1, 1, "F base"); fprow(s, 9, 0, 0, "F neighbour of the base");
            for (k = 40; k < 44; k = k + 1) begin n = k; fprow(s, n, 1, n == 40, "F quad A element"); k = n; end
            for (k = 48; k < 52; k = k + 1) begin n = k; fprow(s, n, 1, n == 48, "F quad B element"); k = n; end
            fprow(s, 39, 0, 0, "F below quad A"); fprow(s, 44, 0, 0, "F above quad A"); fprow(s, 52, 0, 0, "F above quad B");
        end
        // F: 0x10 in slots 2..7 matches by its exact fields
        for (s = 2; s < 4; s = s + 1) begin row = 15000 + s; regs; setr(4, 32'h3F800000); snap;
            go(at(4, rr(`FPU_FADD, 6'd41, 6'd4, 6'd4))); go(at(s, wide(`MEM_STO, 6'd40, 6'd48, 6'd8, 0)));
            chk("F 0x10 in slots 2 / 3: no quad match", b.u_piu.fpstall - fp_b, 0); end
        row = 0; k = 0; nl = 0; repeat (8) begin @(posedge clk); #1; if (d_req || d2_req) k = k + 1; end
        chk("DRAIN no D request", k, 0);
        // DRAIN 2 (RR-11, Codex R68-04): a STOP on the three cores (cap 100), then 8 cycles with no D / I request and no commit
        ipk = {224'd0, `OP_STOP, 25'd0}; arb = 1; are = 1; aro = 1; j = 0;
        while (!(b.done === 1'b1 && e.done === 1'b1 && o.done === 1'b1) && j < 100) begin @(posedge clk); #1; j = j + 1; end
        if (!(b.done === 1'b1 && e.done === 1'b1 && o.done === 1'b1)) begin fail = fail + 1;
            $display("TIMEOUT tb_sto: no STOP of the three cores within 100 cycles (%b%b%b) (RR-11)", b.done, e.done, o.done); end
        k = 0; repeat (8) begin @(posedge clk); #1;
            if ((d_req | d2_req | b.i_req | e.i_req | o.i_req | b.commit | e.commit | o.commit) !== 1'b0) k = k + 1; end
        chk("DRAIN no D / I request after done", k, 0); chk("DRAIN done stays", {b.done, e.done, o.done}, 3'b111);
        repeat (64) @(posedge clk); #1;
        chk("DRAIN no request after done until the end", late, 0); chk("DRAIN done stays to the end", {b.done, e.done, o.done}, 3'b111);
        $display("STO DUAL=%0d: %0d passed, %0d failed", `DUAL, pass, fail);
        $display("RESULT: STO %s", fail == 0 ? "PASSED" : "FAILED");
        $finish;
    end
endmodule
