// tb_cpair.v (round r36 K6a, reviews/contracts/cpair.md CP-01..07): hadd2p / hsub2p (opcode 0x42 imm type 10), an ALU op
// of every slot on GR pairs. Two bare cores get the same packets: c (CPAIR = 1) and o (CPAIR = 0: the code is undefined).
// The reference model in this bench reads every source before the packet and applies the writes in slot order; a pending
// FP result (slots 4-7) lands after its packet unless a higher slot of the packet writes its register (FP-17).
//   R rows   NR groups of two packets: every slot draws a pair op (any pair r0:r1 .. r62:r63, half of them r0..r13 so that
//            sources and destinations of the packet collide), an undefined form of 0x42 imm type 10 / 11 (odd rD, rA, rB,
//            sub-ops 2..7), hadd2 / add (also with imm type 10), ldw (slots 2 / 3), fadd / fadd2 (slots 4-7) or nothing.
//            All 64 GRs of c and o, and FPSTALL of the second packet (FP-14: a pair op names three pairs, every other
//            0x42 form its three registers exactly) are compared
//   D rows   8 pair ops in one packet (values, PIU OPS / ALU / MAC); FP-14 per slot and field: both members of each pair
//            held once, the register after the pair not; FP-17 per slot pair: scalar and pair FP results dropped; R0:R1
`timescale 1ns/1ps
`include "rvex_defs.vh"
module tb_cpair;
    localparam NR = 2500;
    reg clk = 0, reset = 1, start = 0;
    always #5 clk = ~clk;
    reg [255:0] ipk = 0;
    reg arc = 0, aro = 0;
    integer pass = 0, fail = 0, row = 0, k, j, n, f, kf, seed = 42;

    rvex_core #(.EXT_IMEM(1)) c(.clk(clk), .reset(reset), .start(start), .done(), .cycles(),
        .d_req(), .d_we(), .d_addr(), .d_wdata(), .d_word(), .d_rdata(32'd0), .d_ready(1'b1),
        .d2_req(), .d2_we(), .d2_addr(), .d2_wdata(), .d2_rdata(32'd0), .d2_hit(1'b0), .stall_cycles(),
        .i_req(), .i_addr(), .i_rdata(ipk), .i_ready(arc), .istall_cycles());
    rvex_core #(.EXT_IMEM(1), .CPAIR(0)) o(.clk(clk), .reset(reset), .start(start), .done(), .cycles(),
        .d_req(), .d_we(), .d_addr(), .d_wdata(), .d_word(), .d_rdata(32'd0), .d_ready(1'b1),
        .d2_req(), .d2_we(), .d2_addr(), .d2_wdata(), .d2_rdata(32'd0), .d2_hit(1'b0), .stall_cycles(),
        .i_req(), .i_addr(), .i_rdata(ipk), .i_ready(aro), .istall_cycles());
    // RR-11 (r36 fix review 1 F4): cycles with an I / D request or a commit of a core that has reached done, counted over
    // the whole run up to $finish (as tb_sto_cpair's `late`) and checked last, after a 64-cycle tail (CP-M151 / CP-M152)
    integer late = 0;
    always @(posedge clk) if ((c.done === 1'b1 && (c.i_req | c.d_req | c.d2_req | c.commit) !== 1'b0) ||
                              (o.done === 1'b1 && (o.i_req | o.d_req | o.d2_req | o.commit) !== 1'b0)) late = late + 1;
    always @(posedge clk) if (!reset) begin
        if (c.commit) arc <= 1'b0;
        if (o.commit) aro <= 1'b0;
    end

    function integer rnd; input integer lim; begin rnd = $unsigned($urandom(seed)) % lim; end endfunction
    function [31:0] cp; input [2:0] sub; input [5:0] d, a, b; begin cp = {`ALU_ASRPK, 2'b10, d, a, b, sub, 2'b00}; end endfunction   // CP-01
    function [31:0] rr; input [6:0] op; input [5:0] d, a, b; begin rr = {op, 2'b00, d, a, b, 5'b0}; end endfunction
    function [31:0] mop; input [5:0] d; input [8:0] off; begin mop = {`MEM_LDW, 2'b00, d, 6'd0, off, 2'b00}; end endfunction
    function [31:0] f2; input [5:0] d, a, b; begin f2 = {`SQ_SIMD4, 2'b01, d, a, b, 3'd3, 2'b0}; end endfunction   // fadd2 (FP-20)
    function [255:0] at; input integer sl; input [31:0] syl; begin at = {224'd0, syl} << (32 * sl); end endfunction
    task chk; input [639:0] name; input [63:0] got, expected; begin
        if (got === expected) pass = pass + 1;
        else begin fail = fail + 1; if (fail < 40) $display("FAIL row %0d %0s got=%08x expected=%08x", row, name, got, expected); end
    end endtask
    task go; input [255:0] p; integer w; begin   // one packet on both cores
        ipk = p; arc = 1; aro = 1; w = 0;
        while ((arc || aro) && w < 50) begin @(posedge clk); #1; w = w + 1; end
        if (arc || aro) begin fail = fail + 1; $display("TIMEOUT tb_cpair: row %0d: a core never committed (%b%b) (RR-11)", row, arc, aro); $finish; end
    end endtask
    task setr; input [5:0] r; input [31:0] v; begin c.gr[r] = v; o.gr[r] = v; gc[r] = v; go_[r] = v; end endtask

    // ---- the model: gc / go_ = architectural GRs of c / o; pd[r] = pending FP result of the last packet ----
    reg [31:0] gc [0:63], go_ [0:63], old [0:63], dm [0:63], v, v2, ad; reg [63:0] pdc, pdo; reg [255:0] pk1; integer hold;
    function [31:0] lane; input [1:0] sub; input [31:0] x, y; integer h, l; begin   // pk16.md PK-02..04: add2, sub2, hadd2, hsub2
        h = sub[0] ? $signed(x[31:16]) - $signed(y[31:16]) : $signed(x[31:16]) + $signed(y[31:16]);
        l = sub[0] ? $signed(x[15:0]) - $signed(y[15:0]) : $signed(x[15:0]) + $signed(y[15:0]);
        if (sub[1]) begin h = h >>> 1; l = l >>> 1; end
        lane = {h[15:0], l[15:0]}; end endfunction
    function cpdef; input [31:0] s; input on; begin cpdef = on && s[31:25] == 7'h42 && s[24:23] == 2 && s[4:2] < 2 && s[22:17] % 2 == 0 && s[16:11] % 2 == 0 && s[10:5] % 2 == 0; end endfunction
    function names; input [31:0] s; input [5:0] d; input on; begin   // FP-14: the syllable names register d
        if (cpdef(s, on) || (s[31:25] == `SQ_SIMD4)) names = s[22:17] / 2 == d / 2 || s[16:11] / 2 == d / 2 || s[10:5] / 2 == d / 2;
        else if (s[31:25] == `MEM_LDW) names = s[22:17] == d || s[16:11] == d;
        else names = s[22:17] == d || s[16:11] == d || s[10:5] == d;
    end endfunction
    task wr; input on, p; input [5:0] d; input [31:0] x; begin
        if (d != 0) begin if (on) begin gc[d] = x; pdc[d] = p; end else begin go_[d] = x; pdo[d] = p; end end end endtask
    task model; input on; input [255:0] p; integer s_, r; reg [31:0] s; begin
        hold = 0;
        if ((on ? pdc : pdo) != 0) for (s_ = 0; s_ < 8; s_ = s_ + 1) for (r = 1; r < 64; r = r + 1) if ((on ? pdc[r] : pdo[r]) && names(p[32 * s_ +: 32], r, on)) hold = 1;
        for (r = 0; r < 64; r = r + 1) old[r] = on ? gc[r] : go_[r];
        if (on) pdc = 0; else pdo = 0;
        for (s_ = 0; s_ < 8; s_ = s_ + 1) begin s = p[32 * s_ +: 32];
            if (cpdef(s, on)) begin
                wr(on, 0, s[22:17], lane({1'b1, s[2]}, old[s[16:11]], old[s[10:5]]));
                wr(on, 0, s[22:17] + 1, lane({1'b1, s[2]}, old[s[16:11] + 1], old[s[10:5] + 1]));
            end
            else if (s[31:25] == 7'h42 && s[24:23] == 0) wr(on, 0, s[22:17], lane(s[3:2], old[s[16:11]], old[s[10:5]]));
            else if (s[31:25] == `ALU_ADD) wr(on, 0, s[22:17], old[s[16:11]] + (s[24] ? {20'b0, s[16:5]} : old[s[10:5]]));
            else if (s[31:25] == `MEM_LDW) wr(on, 0, s[22:17], dm[s[10:4]]);
            else if (s[31:25] == `FPU_FADD) wr(on, 1, s[22:17], 32'h40400000);   // 1.5 + 1.5
            else if (s[31:25] == `SQ_SIMD4) begin wr(on, 1, s[22:17], 32'h40400000); wr(on, 1, s[22:17] + 1, 32'h40400000); end
        end
    end endtask
    function [5:0] rg; input integer dummy; begin rg = rnd(14); end endfunction
    function [5:0] rp; input integer dummy; begin rp = rnd(2) ? 2 * rnd(7) : 2 * rnd(32); end endfunction
    task draw; input integer sl; reg [31:0] s; integer q; begin
        q = rnd(16); s = 0;
        if (q < 6) begin
            s = cp(rnd(2), rp(0), rp(0), rp(0));
            if (rnd(5) == 0) case (rnd(6))
                0: s[17] = 1; 1: s[11] = 1; 2: s[5] = 1; 3: s[3] = 1; 4: s[4] = 1; default: s[23] = 1; endcase
        end
        else if (q < 8) s = rr(7'h42, rg(0), rg(0), rg(0)) | (rnd(4) << 2);
        else if (q < 10) s = rr(`ALU_ADD, rg(0), rg(0), rg(0)) | (rnd(2) << 24);
        else if (q < 13 && (sl == 2 || sl == 3)) s = mop(rg(0), rnd(64) << 2);
        else if (q < 13 && sl > 3) s = rnd(2) ? rr(`FPU_FADD, 1 + rnd(13), 6'd60, 6'd61) : f2(2 + 2 * rnd(6), 6'd60, 6'd60);
        pk1[32 * sl +: 32] = s;
    end endtask
    reg [31:0] fpc, fpo;
    task compare; begin
        for (k = 0; k < 64; k = k + 1) begin
            if (c.gr[k] !== gc[k]) chk("R CPAIR = 1 register", {k[31:0], c.gr[k]}, {k[31:0], gc[k]});
            if (o.gr[k] !== go_[k]) chk("R CPAIR = 0 register", {k[31:0], o.gr[k]}, {k[31:0], go_[k]});
        end
        pass = pass + 1; end endtask
    task rp2; input [255:0] p; input stall; begin   // run p on the cores and the model
        fpc = c.u_piu.fpstall; fpo = o.u_piu.fpstall;
        model(1, p); n = hold; model(0, p); j = hold;
        go(p);
        if (stall) begin chk("FP-14 hold of c (CP-05)", c.u_piu.fpstall - fpc, n); chk("FP-14 hold of o (CP-07)", o.u_piu.fpstall - fpo, j); end
    end endtask
    task fill; begin for (k = 1; k < 64; k = k + 1) setr(k, $urandom(seed)); setr(60, 32'h3FC00000); setr(61, 32'h3FC00000); end endtask

    reg [31:0] a0, m0, p0, mc0;
    initial begin
        pdc = 0; pdo = 0; gc[0] = 0; go_[0] = 0;
        for (k = 0; k < 64; k = k + 1) begin dm[k] = $urandom(seed); c.dmem[k] = dm[k]; o.dmem[k] = dm[k]; end
        repeat (2) @(posedge clk); #1; reset = 0; start = 1; go(0); go(0);
        for (row = 1; row <= NR; row = row + 1) begin
            fill;
            pk1 = 0; for (f = 0; f < 8; f = f + 1) draw(f); rp2(pk1, 0);
            if (rnd(2)) begin   // FP operands back for the second packet (a pair op may have written r60 / r61)
                pk1 = 0; for (f = 0; f < 8; f = f + 1) begin draw(f); if (pk1[32 * f + 25 +: 7] == `FPU_FADD || pk1[32 * f + 25 +: 7] == `SQ_SIMD4) pk1[32 * f +: 32] = 0; end
                rp2(pk1, 1); end
            rp2(0, 1); compare;
        end
        // D1: eight pair ops in one packet, PIU (CP-07)
        fill; a0 = c.u_piu.alu; m0 = c.u_piu.ops; p0 = c.u_piu.mul16; mc0 = c.u_piu.pkt;
        pk1 = 0; for (f = 0; f < 8; f = f + 1) pk1 = pk1 | at(f, cp(f & 1, 2 * f + 4, 32 + 2 * f, 48 - 2 * f));
        rp2(pk1, 1);
        chk("CP-07 ALU + 8", c.u_piu.alu - a0, 8); chk("CP-07 OPS + 8", c.u_piu.ops - m0, 8); chk("CP-07 no MAC", c.u_piu.mul16 - p0, 0); chk("CP-07 one packet", c.u_piu.pkt - mc0, 1);
        rp2(0, 1); compare;
        // D2: FP-14 per slot and field (CP-05): r20 / r21 pending, then a pair op naming r20:r21 (held) or r18:r19, r22:r23 (not)
        for (f = 0; f < 8; f = f + 1) for (row = 0; row < 18; row = row + 1) begin
            fill; rp2(at(4 + (f & 3), rr(`FPU_FADD, row >= 9 ? 21 : 20, 6'd60, 6'd61)), 0);
            rp2(at(f, cp(f & 1, row % 3 == 0 ? 18 + 2 * ((row / 3) % 3) : 40, row % 3 == 1 ? 18 + 2 * ((row / 3) % 3) : 30, row % 3 == 2 ? 18 + 2 * ((row / 3) % 3) : 50)), 1);
            chk("D2 directed hold", n, ((row / 3) % 3) == 1);
            rp2(0, 1); compare;
        end
        // D3: FP-17 (CP-06): FP slot k, pair op of slot f > k or < k, scalar low / high and pair FP results, the pair beside not
        for (kf = 4; kf < 8; kf = kf + 1) for (f = 0; f < 8; f = f + 1) for (row = 0; row < 6; row = row + 1) if (f != kf) begin
            fill;
            pk1 = at(kf, row % 3 == 0 ? rr(`FPU_FADD, 20, 60, 61) : row % 3 == 1 ? rr(`FPU_FADD, 21, 60, 61) : f2(20, 60, 60)) | at(f, cp(1, row < 3 ? 20 : 22, 30, 32));
            rp2(pk1, 0); rp2(at(0, rr(`ALU_ADD, 25, 20, 0)), 1); rp2(at(0, rr(`ALU_ADD, 26, 21, 0)), 1);
            rp2(0, 1); compare;
        end
        // D4: R0:R1 destination (r0 stays 0, r1 written), R62:R63 (CP-04), per slot
        for (f = 0; f < 8; f = f + 1) begin fill; rp2(at(f, cp(0, 0, 62, 0)), 1); chk("CP-04 r0", c.gr[0], 0); rp2(at(f, cp(1, 62, 0, 6)), 1); rp2(0, 1); compare; end
        // DRAIN (RR-11, Codex R68-04): a STOP on both cores (cap 100), then 8 cycles with no I / D request and no commit
        row = 0; pk1 = {224'd0, `OP_STOP, 25'd0}; ipk = pk1; arc = 1; aro = 1; j = 0;
        while (!(c.done === 1'b1 && o.done === 1'b1) && j < 100) begin @(posedge clk); #1; j = j + 1; end
        if (!(c.done === 1'b1 && o.done === 1'b1)) begin fail = fail + 1;
            $display("TIMEOUT tb_cpair: no STOP of both cores within 100 cycles (%b%b) (RR-11)", c.done, o.done); end
        k = 0; repeat (8) begin @(posedge clk); #1;
            if ((c.i_req | o.i_req | c.d_req | o.d_req | c.d2_req | o.d2_req | c.commit | o.commit) !== 1'b0) k = k + 1; end
        chk("DRAIN no request after done", k, 0); chk("DRAIN done stays", {c.done, o.done}, 2'b11);
        repeat (64) @(posedge clk); #1;
        chk("DRAIN no request after done until the end", late, 0); chk("DRAIN done stays to the end", {c.done, o.done}, 2'b11);
        $display("tb_cpair: %0d passed, %0d failed", pass, fail);
        if (fail == 0) $display("RESULT: CPAIR PASSED"); else $display("RESULT: CPAIR FAILED");
        $finish;
    end
endmodule
