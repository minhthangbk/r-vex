// tb_sto_cpair.v (round r36 K9, Codex R67-02; reviews/contracts/sto.md ST-02 / 03 / 05 / 07 / 08, cpair.md CP-02 / 03 / 07):
// sto (slots 0 / 1) and hadd2p / hsub2p in one packet, where the packet also meets a control or stall edge. Each row is a
// small program run from one image on three cores: b (bare), x (EXT_IMEM + EXT_DMEM) and y (x with DUAL_D, port-2 hits at
// random); the D ports of x / y hold every access, or only a word 0 / a word 7, for a set number of cycles. The expected values
// come from the interpreter `iss` of this bench, which never looks at a core: all 64 GRs, the data memory, the access
// list of x / y in order (address, write enable, data: a doubled, lost or late store shows), packets, OPS, ST, STBYTES,
// MISALIGN, HWLOOP, CTRL, BRT, the bare cycles, and MEMSEQ / DSTALL of x.
//   Every directed row runs for the sto in slot 0, in slot 1 and in both, and the pair op in each other slot 0..7:
//   A  ordinary packet: the pair op writes words of data quad A, of quad B, or the sto's base (the old values are used)
//   B  the packet is the END packet of a hardware loop (1- and 2-packet bodies, LC 0..4): loop-backs and the last pass
//   C  beside a taken / untaken branch: slot 0 br, brf, goto, call, xnop, loop with the sto in slot 1; slot 1 br, brf,
//      goto with the sto in slot 0 (the core's form; s2hex always puts the control op in slot 0); also an END packet
//      with a taken slot-0 / slot-1 branch (the branch wins, the loop ends; s2hex refuses it, HL-03 defines it)
//   D  rows A, B, C, E again with D holds of 1, 2, 3, 7 and 20 cycles (every access, word 0 only, word 7 only) and I holds
//      (each length with half of the pair-op slots, each slot with at least two lengths)
//   E  a misaligned sto (1, 2, 3 bytes) in an ordinary packet, an END packet, beside a branch and beside an aligned sto
//   Every program ends with a drain: no D / I request and no commit after done (RR-11, Codex R68-04)
//   R  NR random programs of such packets (also ldw / stw of slots 2 / 3 on the same words)
//   Illegal, not run: two sto and a control op, one sto and two branches (slots 0 / 1 are taken), a sto in slots 2..7.
`timescale 1ns/1ps
`include "rvex_defs.vh"
module scp_x #(parameter DUAL = 0) (input clk, input reset, input start, output done);   // an EXT core, its memory, its access log
    reg [31:0] xm [0:16383];
    reg [31:0] la [0:4095], lv [0:4095]; reg lw [0:4095];
    integer nl = 0, sc = 0, nhold = 0, dl = 0, hmode = 0; reg imode = 0; reg [15:0] lf = 16'hACE1;
    wire d_req, d_we, d2_req, d2_we, i_req; wire [31:0] d_addr, d_wdata, d2_addr, d2_wdata; wire [11:0] ia;
    integer late = 0;                                // RR-11: cycles with a D or I request after done
    wire busy = d_req || d2_req || i_req || c.commit;
    always @(posedge clk) if (reset) late <= 0; else if (done && busy !== 1'b0) late <= late + 1;
    wire hit2 = DUAL && lf[5:4] != 2'b00;
    wire rdy  = sc >= (hmode == 0 || (hmode == 1 && nl % 8 == 0) || (hmode == 2 && nl % 8 == 7) ? dl : 0);
    rvex_core #(.EXT_IMEM(1), .EXT_DMEM(1), .DUAL_D(DUAL)) c(.clk(clk), .reset(reset), .start(start), .done(done), .cycles(),
        .d_req(d_req), .d_we(d_we), .d_addr(d_addr), .d_wdata(d_wdata), .d_word(), .d_rdata(xm[d_addr[15:2]]), .d_ready(rdy),
        .d2_req(d2_req), .d2_we(d2_we), .d2_addr(d2_addr), .d2_wdata(d2_wdata), .d2_rdata(xm[d2_addr[15:2]]), .d2_hit(hit2),
        .stall_cycles(), .i_req(i_req), .i_addr(ia), .i_rdata(tb_sto_cpair.prog[ia]), .i_ready(!imode || lf[1:0] != 2'b00), .istall_cycles());
    always @(posedge clk) begin
        lf <= {lf[14:0], lf[15] ^ lf[13] ^ lf[12] ^ lf[10]};
        if (reset) begin nl <= 0; sc <= 0; nhold <= 0; end
        else if (d_req && !rdy) begin sc <= sc + 1; nhold <= nhold + 1; end
        else if (d_req && nl < 4090) begin
            sc <= 0; nl <= nl + ((d2_req && hit2) ? 2 : 1);
            la[nl] = d_addr; lv[nl] = d_wdata; lw[nl] = d_we;
            if (d_we) xm[d_addr[15:2]] <= d_wdata;
            if (d2_req && hit2) begin
                la[nl + 1] = d2_addr; lv[nl + 1] = d2_wdata; lw[nl + 1] = d2_we;
                if (d2_we) xm[d2_addr[15:2]] <= d2_wdata;
            end
        end
    end
endmodule

module tb_sto_cpair;
    localparam NR = 200, W0 = 1024, NW = 512;      // data window: words W0 .. W0 + NW - 1 (bytes 0x1000..0x17FF)
    reg clk = 0, reset = 1, start = 0;
    always #5 clk = ~clk;
    integer pass = 0, fail = 0, row = 0, rows = 0, seed = 67;
    reg [255:0] prog [0:4095];
    wire done_b, done_x, done_y; wire [31:0] cyc;
    rvex_core b(.clk(clk), .reset(reset), .start(start), .done(done_b), .cycles(cyc),
        .d_req(), .d_we(), .d_addr(), .d_wdata(), .d_word(), .d_rdata(32'd0), .d_ready(1'b1),
        .d2_req(), .d2_we(), .d2_addr(), .d2_wdata(), .d2_rdata(32'd0), .d2_hit(1'b0), .stall_cycles(),
        .i_req(), .i_addr(), .i_rdata(256'd0), .i_ready(1'b1), .istall_cycles());
    scp_x #(0) x(.clk(clk), .reset(reset), .start(start), .done(done_x));
    scp_x #(1) y(.clk(clk), .reset(reset), .start(start), .done(done_y));

    // ---- encoders ----
    function [31:0] sto; input [5:0] qa, qb, a; input integer off; reg [8:0] w; begin w = off >>> 2;   // ST-01
        sto = {`MEM_STO, w[8:7], qa[5:2], w[6:5], a, qb[5:2], w[4:0], 2'b00}; end endfunction
    function [31:0] cp; input sub; input [5:0] d, a, c; begin cp = {`ALU_ASRPK, 2'b10, d, a, c, 2'b00, sub, 2'b00}; end endfunction   // CP-01
    function [31:0] addi; input [5:0] d, a; input [8:0] i; begin addi = {`ALU_ADD, 2'b01, d, a, i, 2'b00}; end endfunction
    function [31:0] mem; input [6:0] op; input [5:0] r, a; input [8:0] off; begin mem = {op, 2'b00, r, a, off, 2'b00}; end endfunction
    function [31:0] ctl; input [6:0] op; input [11:0] t; input [5:0] d; input [2:0] bi; begin ctl = {op, 2'b00, d, t, bi, 2'b00}; end endfunction
    task P; input integer p, sl; input [31:0] s; reg [255:0] t; begin t = prog[p]; t[32 * sl +: 32] = s; prog[p] = t; end endtask
    function integer rnd; input integer lim; begin rnd = $unsigned($urandom(seed)) % lim; end endfunction

    // ---- the reference: an interpreter of the ops used here (packet semantics: every source is read before the packet) ----
    reg [31:0] g [0:63], old [0:63], ig [0:63], mm [0:16383], im [0:16383]; reg [7:0] ibr;
    reg [31:0] xa [0:4095], xv [0:4095]; reg xw [0:4095];
    integer nx, n0, ops, st, sb, mis, hwl, ctr, brt, pkt, bub, seqh, w, q, s_, pc, nextpc, le, ls; reg [31:0] lc, s, ea, tw; reg [255:0] pk; reg red, stp, lpk;
    function [31:0] lane; input sub; input [31:0] u, v; integer h, l; begin   // pk16.md PK-02..04 hadd2 / hsub2
        h = sub ? $signed(u[31:16]) - $signed(v[31:16]) : $signed(u[31:16]) + $signed(v[31:16]);
        l = sub ? $signed(u[15:0]) - $signed(v[15:0]) : $signed(u[15:0]) + $signed(v[15:0]);
        h = h >>> 1; l = l >>> 1; lane = {h[15:0], l[15:0]}; end endfunction
    task acc; input we; input [31:0] a, v; begin xa[nx] = a; xv[nx] = v; xw[nx] = we; nx = nx + 1; if (we) mm[a[15:2]] = v; end endtask
    task iss; begin
        nx = 0; ops = 0; st = 0; sb = 0; mis = 0; hwl = 0; ctr = 0; brt = 0; pkt = 0; bub = 0; seqh = 0; pc = 0; lc = 0; ls = 0; le = 0; stp = 0;
        for (q = 0; q < 64; q = q + 1) g[q] = ig[q];
        while (!stp && pkt < 200) begin
            pk = prog[pc];
            if (pk[31:25] == `OP_STOP) stp = 1;
            else begin
                pkt = pkt + 1; nextpc = pc + 1; red = 0; lpk = 0; n0 = nx;
                for (q = 0; q < 64; q = q + 1) old[q] = g[q];
                // loads of slots 2 / 3, the sto of slots 0 / 1, the stores of slots 2 / 3 (ST-05 / ST-07)
                for (s_ = 2; s_ < 4; s_ = s_ + 1) begin s = pk[32 * s_ +: 32];
                    if (s[31:25] == `MEM_LDW) begin ea = old[s[16:11]] + s[10:2]; acc(0, ea, 0); end end
                for (s_ = 0; s_ < 8; s_ = s_ + 1) begin s = pk[32 * s_ +: 32];   // GR writes in slot order (a load reads mm before the stores)
                    if (s[31:25] != `OP_NOP) ops = ops + 1;
                    if (s[31:25] == `MEM_LDW) begin ea = old[s[16:11]] + s[10:2]; g[s[22:17]] = mm[ea[15:2]]; end
                    else if (s[31:25] == `ALU_ADD) g[s[22:17]] = old[s[16:11]] + s[10:2];
                    else if (s[31:25] == `ALU_ASRPK) begin
                        g[s[22:17]] = lane(s[2], old[s[16:11]], old[s[10:5]]); g[s[22:17] + 1] = lane(s[2], old[s[16:11] + 1], old[s[10:5] + 1]); end
                    else if (s_ < 2 && s[31:28] == 4'b0100 && s[27:25] != 0 || s_ < 2 && s[31:28] == 4'b0101) begin   // control ops
                        ctr = ctr + 1;
                        if (red) begin end                                       // MW-02: slot 0 redirected
                        else if (s[31:25] == `CTRL_XNOP) begin bub = bub + s[16:5]; end
                        else if (s[31:25] == `CTRL_LOOP) lpk = 1;
                        else if (s[31:25] == `CTRL_GOTO || s[31:25] == `CTRL_CALL || (s[31:25] == `CTRL_BR ? ibr[s[4:2]] : !ibr[s[4:2]])) begin
                            red = 1; nextpc = s[16:5]; if (s[31:25] == `CTRL_CALL) g[s[22:17]] = pc + 1; end
                    end
                end
                for (s_ = 0; s_ < 2; s_ = s_ + 1) begin s = pk[32 * s_ +: 32];
                    if (s[31:25] == `MEM_STO) begin st = st + 1; sb = sb + 32;
                        ea = old[s[16:11]] + {{21{s[24]}}, s[24:23], s[18:17], s[6:2], 2'b00};
                        if (ea[1:0] != 0) mis = mis + 1;
                        else for (q = 0; q < 8; q = q + 1) begin tw = old[4 * (q < 4 ? s[22:19] : s[10:7]) + (q & 3)]; acc(1, ea + 4 * q, tw); end end end
                for (s_ = 2; s_ < 4; s_ = s_ + 1) begin s = pk[32 * s_ +: 32];
                    if (s[31:25] == `MEM_STW) begin st = st + 1; sb = sb + 4; ea = old[s[16:11]] + s[10:2]; acc(1, ea, old[s[22:17]]); end end
                g[0] = 0;
                if (nx > n0) seqh = seqh + nx - n0 - 1;
                if (red) begin brt = brt + 1; lc = 0; end                         // HL-03
                else if (lpk) begin lc = old[pk[22:17]]; ls = pc + 1; le = pk[16:5]; end   // HL-01
                else if (pc == le && lc > 1) begin lc = lc - 1; nextpc = ls; hwl = hwl + 1; end   // HL-02
                pc = nextpc;
            end
        end
        if (!stp) begin fail = fail + 1; $display("FAIL row %0d: the reference program never stops (bench error)", row); $finish; end
    end endtask

    // ---- run one program and compare ----
    task chk; input [639:0] name; input [63:0] got, expected; begin
        if (got === expected) pass = pass + 1;
        else begin fail = fail + 1; $display("FAIL row %0d %0s got=%08x expected=%08x", row, name, got, expected);
            if (fail >= 30) begin $display("RESULT: STO_CPAIR FAILED"); $finish; end end
    end endtask
    integer k, nq;
    task chklog; input integer dual; integer bad, n; begin   // the access list of x / y
        bad = -1; n = dual ? y.nl : x.nl;
        chk(dual ? "y accesses" : "x accesses", n, nx);
        for (k = 0; k < nx && k < n; k = k + 1)
            if (bad < 0 && (dual ? (y.la[k] !== xa[k] || y.lw[k] !== xw[k] || (xw[k] && y.lv[k] !== xv[k]))
                                 : (x.la[k] !== xa[k] || x.lw[k] !== xw[k] || (xw[k] && x.lv[k] !== xv[k])))) bad = k;
        chk(dual ? "y first wrong access" : "x first wrong access", bad, -1);
    end endtask
    task run; input integer dl, hmode; input imode; begin
        rows = rows + 1;
        reset = 1; start = 0; repeat (2) @(posedge clk); #1; reset = 0;
        x.dl = dl; y.dl = dl; x.hmode = hmode; y.hmode = hmode; x.imode = imode; y.imode = imode;
        for (k = 0; k < 32; k = k + 1) b.imem[k] = prog[k];
        for (k = W0; k < W0 + NW; k = k + 1) begin mm[k] = im[k]; b.dmem[k] = im[k]; x.xm[k] = im[k]; y.xm[k] = im[k]; end
        for (k = 1; k < 64; k = k + 1) begin b.gr[k] = ig[k]; x.c.gr[k] = ig[k]; y.c.gr[k] = ig[k]; end
        for (k = 0; k < 8; k = k + 1) begin b.br[k] = ibr[k]; x.c.br[k] = ibr[k]; y.c.br[k] = ibr[k]; end
        iss;
        start = 1; w = 0;
        while (!(done_b === 1'b1 && done_x === 1'b1 && done_y === 1'b1) && w < 40000 && (w < 2000 || done_b === 1'b1)) begin @(posedge clk); #1; w = w + 1; end
        if (!(done_b === 1'b1 && done_x === 1'b1 && done_y === 1'b1)) begin
            $display("FAIL TIMEOUT tb_sto_cpair: row %0d: a core never reached STOP (%b%b%b) (RR-11)", row, done_b, done_x, done_y);
            $display("RESULT: STO_CPAIR FAILED"); $finish; end
        // RR-11 (Codex R68-04): the drain after STOP, before any comparison: 8 cycles in a row without a request (cap 64)
        nq = 0; w = 0;
        while (nq < 8 && w < 64) begin @(posedge clk); #1; w = w + 1; nq = (x.busy === 1'b0 && y.busy === 1'b0 && b.commit === 1'b0) ? nq + 1 : 0; end
        if (nq < 8) begin
            $display("FAIL TIMEOUT tb_sto_cpair: row %0d: requests for 64 cycles after STOP (x %b%b%b, y %b%b%b: d, d2, i) (RR-11)", row,
                     x.d_req, x.d2_req, x.i_req, y.d_req, y.d2_req, y.i_req);
            $display("RESULT: STO_CPAIR FAILED"); $finish; end
        chk("DRAIN no request after done (EXT)", x.late, 0); chk("DRAIN no request after done (DUAL)", y.late, 0);
        chk("DRAIN done stays", {done_b, done_x, done_y}, 3'b111);
        for (k = 0; k < 64; k = k + 1) if (b.gr[k] !== g[k] || x.c.gr[k] !== g[k] || y.c.gr[k] !== g[k]) begin
            chk("GR (bare)", {k[31:0], b.gr[k]}, {k[31:0], g[k]}); chk("GR (EXT)", {k[31:0], x.c.gr[k]}, {k[31:0], g[k]}); chk("GR (DUAL)", {k[31:0], y.c.gr[k]}, {k[31:0], g[k]}); end
        for (k = W0; k < W0 + NW; k = k + 1) if (b.dmem[k] !== mm[k] || x.xm[k] !== mm[k] || y.xm[k] !== mm[k]) begin
            chk("word (bare)", {k[31:0], b.dmem[k]}, {k[31:0], mm[k]}); chk("word (EXT)", {k[31:0], x.xm[k]}, {k[31:0], mm[k]}); chk("word (DUAL)", {k[31:0], y.xm[k]}, {k[31:0], mm[k]}); end
        chklog(0); chklog(1);
        chk("packets (bare)", b.u_piu.pkt, pkt);       chk("packets (EXT)", x.c.u_piu.pkt, pkt);       chk("packets (DUAL)", y.c.u_piu.pkt, pkt);
        chk("OPS (bare)", b.u_piu.ops, ops);           chk("OPS (EXT)", x.c.u_piu.ops, ops);           chk("OPS (DUAL)", y.c.u_piu.ops, ops);
        chk("ST (bare)", b.u_piu.st, st);              chk("ST (EXT)", x.c.u_piu.st, st);              chk("ST (DUAL)", y.c.u_piu.st, st);
        chk("STBYTES (bare)", b.u_piu.stbytes, sb);    chk("STBYTES (EXT)", x.c.u_piu.stbytes, sb);    chk("STBYTES (DUAL)", y.c.u_piu.stbytes, sb);
        chk("MISALIGN (bare)", b.u_piu.misalign, mis); chk("MISALIGN (EXT)", x.c.u_piu.misalign, mis); chk("MISALIGN (DUAL)", y.c.u_piu.misalign, mis);
        chk("HWLOOP (bare)", b.u_piu.hwloop, hwl);     chk("HWLOOP (EXT)", x.c.u_piu.hwloop, hwl);     chk("HWLOOP (DUAL)", y.c.u_piu.hwloop, hwl);
        chk("CTRL (bare)", b.u_piu.ctl, ctr);          chk("CTRL (EXT)", x.c.u_piu.ctl, ctr);          chk("BRT (bare)", b.u_piu.brt, brt); chk("BRT (EXT)", x.c.u_piu.brt, brt);
        chk("cycles (bare)", cyc, pkt + bub + 1); chk("MEMSEQ (EXT)", x.c.u_piu.memseq, seqh); chk("DSTALL (EXT)", x.c.u_piu.dstall, x.nhold);
    end endtask

    // ---- programs: r8..r47 data, r50 loop count, r52 / r53 the bases of slots 0 / 1, r54 / r55 fresh bases ----
    task fresh; begin
        for (k = 0; k < 32; k = k + 1) prog[k] = 256'd0;
        for (k = 1; k < 64; k = k + 1) ig[k] = $urandom(seed);
        ig[0] = 0; ig[52] = 32'h1100; ig[53] = 32'h1400; ig[54] = 32'h1200; ig[55] = 32'h1500; ig[50] = 3; ibr = 8'b0000_0010;   // b1 = 1, b0 = 0
        for (k = W0; k < W0 + NW; k = k + 1) im[k] = $urandom(seed);
    end endtask
    // the packet under test at p: sl = 0, 1 or 2 (both) slots with an sto; the pair op in slot f; v = what the pair op
    // writes: 0 words 0 / 1 of quad A, 1 words 2 / 3 of quad B, 2 the base pair r52:r53
    task body; input integer p, sl, f, v; begin
        if (sl != 1) P(p, 0, sto(8, 12, 52, 0));
        if (sl != 0) P(p, 1, sto(8, 12, 53, 32));
        P(p, f, cp(f & 1, v == 0 ? 8 : v == 1 ? 14 : 52, 8 + 2 * rnd(4), v == 2 ? 54 : 16));
    end endtask
    function legal; input integer sl, f; begin legal = f > 1 || (sl != 2 && f != sl); end endfunction
    // the bases step 64 bytes per pass: an ALU op of the same packet, in slots the pair op leaves free
    task step; input integer p, f; begin P(p, f == 7 ? 5 : 7, addi(52, 52, 64)); P(p, f == 6 ? 5 : 6, addi(53, 53, 64)); end endtask
    task stopat; input integer p; begin P(p, 0, {`OP_STOP, 25'd0}); end endtask
    task pickstall; output integer d, h; output i; begin
        case (rnd(5)) 0: d = 1; 1: d = 2; 2: d = 3; 3: d = 7; default: d = 20; endcase h = rnd(3); i = rnd(2); end endtask

    integer sl, f, v, n, hd, dly, hm, c, e1, t; reg ih;
    // hd = 0: no hold (rows A, B, C, E); 1..5: D holds of 1, 2, 3, 7, 20 cycles (row D), the place of the hold drawn, I holds
    task go; begin
        case (hd) 0: dly = 0; 1: dly = 1; 2: dly = 2; 3: dly = 3; 4: dly = 7; default: dly = 20; endcase
        hm = hd == 0 ? 0 : (sl + f + hd + v) % 3; ih = hd != 0 && rnd(2);
        stopat(31); run(dly, hm, ih); end endtask
    // C: the control op c of slot 0 (c < 8) or slot 1 (c >= 8), target packet t
    function [31:0] cop; input integer cc, tt; begin
        case (cc) 0: cop = ctl(`CTRL_BR, tt, 0, 1);  1: cop = ctl(`CTRL_BR, tt, 0, 0);  2: cop = ctl(`CTRL_BRF, tt, 0, 0);
                  3: cop = ctl(`CTRL_BRF, tt, 0, 1); 4: cop = ctl(`CTRL_GOTO, tt, 0, 0); 5: cop = ctl(`CTRL_CALL, tt, 63, 0);
                  6: cop = ctl(`CTRL_XNOP, 3, 0, 0); 7: cop = ctl(`CTRL_LOOP, 4, 50, 0);
                  8: cop = ctl(`CTRL_BR, tt, 0, 1);  9: cop = ctl(`CTRL_BR, tt, 0, 0); 10: cop = ctl(`CTRL_BRF, tt, 0, 0);
                  11: cop = ctl(`CTRL_BRF, tt, 0, 1); default: cop = ctl(`CTRL_GOTO, tt, 0, 0); endcase end endfunction

    // R: a random packet (slots 0 / 1 taken by c0 / c1 when they are not 0)
    reg [31:0] r0, r1;
    function [5:0] rq; input integer d; begin rq = 8 + 4 * rnd(10); end endfunction
    function [5:0] rp; input integer d; begin rp = 8 + 2 * rnd(20); end endfunction
    task rpk; input integer p; input [31:0] c0, c1; integer z; begin
        for (z = 0; z < 8; z = z + 1) begin
            r0 = 0;
            if (z < 2 && rnd(3) != 0) r0 = sto(rq(0), rq(0), rnd(8) == 0 ? 51 : 52 + rnd(4), 4 * rnd(48) - 96);
            else if (z == 2 && rnd(3) == 0) r0 = mem(`MEM_LDW, 8 + rnd(40), 52 + rnd(4), 4 * rnd(32));
            else if (z == 3 && rnd(3) == 0) r0 = mem(`MEM_STW, 8 + rnd(40), 52 + rnd(4), 4 * rnd(32));
            else if (z == 7) r0 = rnd(2) ? addi(52 + rnd(4), 52 + rnd(4), 4 * rnd(6)) : 0;
            else if (rnd(3) != 0) r0 = cp(rnd(2), rp(0), rp(0), rp(0));
            else if (rnd(2)) r0 = addi(8 + rnd(40), 8 + rnd(40), rnd(512));
            P(p, z, r0);
        end
        if (c0 != 0) P(p, 0, c0); if (c1 != 0) P(p, 1, c1);
    end endtask

    initial begin
        for (k = 0; k < 4096; k = k + 1) prog[k] = 256'd0;
        for (k = 0; k < 16384; k = k + 1) begin im[k] = 32'hA5000000 + k; mm[k] = im[k]; b.dmem[k] = im[k]; x.xm[k] = im[k]; y.xm[k] = im[k]; end
        for (hd = 0; hd < 6; hd = hd + 1) for (sl = 0; sl < 3; sl = sl + 1) for (f = 0; f < 8; f = f + 1) if (legal(sl, f) && (hd == 0 || (f + sl + hd) % 2 == 0)) begin
            // A
            for (v = 0; v < 3; v = v + 1) begin row = 10000 + 1000 * hd + 100 * sl + 10 * f + v; fresh; body(0, sl, f, v); stopat(1); go; end
            // B: LOOP at p1, the END packet is p2 (1-packet body) or p3; LC = n
            for (n = 0; n < 5; n = n + 1) for (e1 = 2; e1 < 4; e1 = e1 + 1) if (hd == 0 || n == 1 || n == 3) begin
                v = n & 1; row = 20000 + 1000 * hd + 100 * sl + 10 * f + n; fresh; ig[50] = n;
                P(1, 0, ctl(`CTRL_LOOP, e1, 50, 0)); if (e1 == 3) P(2, 4, addi(16, 16, 3)); body(e1, sl, f, v); step(e1, f);
                P(e1 + 1, 4, addi(40, 8, 1)); stopat(e1 + 2); go; end
            // B2: the packet follows the END packet / is the one before it (LC = 3)
            v = 0; row = 29000 + 100 * sl + 10 * f + hd; fresh; P(1, 0, ctl(`CTRL_LOOP, 3, 50, 0)); body(2, sl, f, 0); step(2, f); P(3, 4, addi(16, 16, 3));
            body(4, sl, f, 1); stopat(5); go;
            // C: at p1; p2 = the fall-through, p4 = the target
            if (sl < 2) for (c = sl ? 0 : 8; c < (sl ? 8 : 13); c = c + 1) if (f != 1 - sl) begin
                v = c & 1; row = 30000 + 1000 * hd + 100 * c + 10 * f; fresh; body(1, sl, f, v); P(1, 1 - sl, cop(c, 4));
                P(2, 4, addi(40, 8, 1)); P(3, 5, addi(41, 9, 2)); P(4, 6, addi(42, 10, 3)); stopat(5); go;
                // C2: the same in the END packet of an active loop (c = 6: xnop then the loop-back; taken: the loop ends)
                if (c != 7) begin row = row + 5; fresh; P(0, 4, addi(40, 40, 1)); P(1, 0, ctl(`CTRL_LOOP, 3, 50, 0)); P(2, 4, addi(41, 41, 1));
                    body(3, sl, f, v); step(3, f); P(3, 1 - sl, cop(c, 6)); P(4, 5, addi(42, 42, 2)); P(6, 6, addi(43, 43, 3)); stopat(7); go; end
            end
            // E: misaligned by n; plain, in an END packet, beside a branch; sl = 2: only slot 0's, only slot 1's, both
            for (n = 1; n < 4; n = n + 1) if (hd < 2 || n == 2) for (t = (sl == 2 ? 1 : 3); t < 4; t = t + 1) begin
                v = 0; row = 50000 + 1000 * hd + 100 * sl + 10 * f + n; fresh; body(0, sl, f, 0); stopat(1);
                if (t & 1) ig[52] = ig[52] + n; if (t & 2) ig[53] = ig[53] + n; go;
                row = row + 4; fresh; P(1, 0, ctl(`CTRL_LOOP, 2, 50, 0)); body(2, sl, f, 1); step(2, f); stopat(3);
                if (t & 1) ig[52] = ig[52] + n; if (t & 2) ig[53] = ig[53] + n; go;
                if (sl < 2 && f != 1 - sl) for (c = 0; c < 2; c = c + 1) begin
                    row = 60000 + 1000 * hd + 100 * sl + 10 * f + n; fresh; body(1, sl, f, c); P(1, 1 - sl, cop(sl ? c : 8 + c, 4));
                    P(2, 4, addi(40, 8, 1)); P(4, 6, addi(42, 10, 3)); stopat(5);
                    if (t & 1) ig[52] = ig[52] + n; if (t & 2) ig[53] = ig[53] + n; go; end
            end
        end
        // R
        for (n = 0; n < NR; n = n + 1) begin row = 80000 + n; fresh; ig[50] = rnd(5); ig[51] = 32'h1300 + rnd(4); ibr = $urandom(seed);
            e1 = 2 + rnd(3);
            rpk(0, 0, 0); rpk(1, ctl(`CTRL_LOOP, e1, 50, 0), 0);
            for (c = 2; c <= e1; c = c + 1) rpk(c, (c < e1 && rnd(4) == 0) ? ctl(rnd(2) ? `CTRL_BR : `CTRL_BRF, e1, 0, rnd(8)) : 0, 0);
            rpk(e1 + 1, ctl(rnd(2) ? `CTRL_BR : `CTRL_BRF, e1 + 3, 0, rnd(8)), 0); rpk(e1 + 2, 0, 0);
            rpk(e1 + 3, 0, ctl(rnd(2) ? `CTRL_BR : `CTRL_BRF, e1 + 5, 0, rnd(8))); rpk(e1 + 4, 0, 0); stopat(e1 + 5);
            pickstall(dly, hm, ih); if (rnd(3) == 0) dly = 0; run(dly, hm, ih);
        end
        // no word outside the window was ever written
        row = 0; c = 0; for (k = 0; k < 16384; k = k + 1) if (b.dmem[k] !== mm[k] || x.xm[k] !== mm[k] || y.xm[k] !== mm[k]) c = c + 1;
        chk("data memory at the end", c, 0);
        $display("tb_sto_cpair: %0d programs, %0d passed, %0d failed", rows, pass, fail);
        $display("RESULT: STO_CPAIR %s", fail == 0 ? "PASSED" : "FAILED");
        $finish;
    end
endmodule
