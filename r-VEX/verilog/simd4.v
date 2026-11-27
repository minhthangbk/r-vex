//======================================================================
// r-VEX | SIMD16 4-lane MAC unit (round r30 B2, reviews/contracts/simd4.md SQ-01..06), one per MUL slot (4..7)
//   opcode SQ_SIMD4 (0x0F), sub-op s = syl[4:2]; A pair (a0, a1) = GR[srcA], GR[srcA + 1], B pair (b0, b1) likewise
//   per word the simd16.md formulas (hi / lo = signed halves), the two word results added, every result mod 2^32:
//   s 0 dot4  = dot2(a0, b0) + dot2(a1, b1)     s 1 dotn4  = dotn2(a0, b0) + dotn2(a1, b1)
//   s 2 xdot4 = xdot2(a0, b0) + xdot2(a1, b1)   s 3 xdotn4 = xdotn2(a0, b0) + xdotn2(a1, b1)
//   s 4..7: the same plus the accumulator acc (GR[dst] of the packet, read before the packet's writes)
//   the core decides validity (slot 4..7, imt 00, even pair fields); this unit only computes
//   r32 B2 (simd8.md SD-01..): q = 1 (imm type 10, the dot8 family on GR quads A0..A3 / B0..B3): the second pair
//   (a2, a3) x (b2, b3) adds the same lane form, so dot8 = dot4(A0:A1, B0:B1) + dot4(A2:A3, B2:B3) (+ acc once)
//   r33 K3b (cmpy.md CX-02..04): cx = 1 (imm type 11, sub-ops 0..2) is the Q15 complex multiply of the words a0 (W) and
//   b0 (Q): the four products of their signed halves, two exact sums, each >>s 15, the low 16 bits packed {hi, lo}:
//   s 0 cmpy15 (hh - ll, hl + lh), s 1 cmpyc15 (B conjugated: hh + ll, lh - hl), s 2 cmpyr15 (cmpy15 + 2^14 before
//   each shift); the core makes sub-ops 3 and 7 write nothing (CX-05) and keeps 4..6 for the FP forms
//======================================================================
`ifndef RVEX_SIMD4_V
`define RVEX_SIMD4_V
module simd4 (
    input  wire [2:0]  sub,
    input  wire        q,
    input  wire        cx,
    input  wire [31:0] a0, a1, b0, b1, a2, a3, b2, b3, acc,
    output wire [31:0] result
);
    function [31:0] lane; input [1:0] k; input [31:0] a, b; reg signed [15:0] ah, al, bh, bl; begin
        ah = a[31:16]; al = a[15:0]; bh = b[31:16]; bl = b[15:0];
        case (k)
            2'd0: lane = ah * bh + al * bl;      // dot2
            2'd1: lane = ah * bh - al * bl;      // dotn2
            2'd2: lane = ah * bl + al * bh;      // xdot2
            default: lane = al * bh - ah * bl;   // xdotn2
        endcase
    end endfunction
    wire [31:0] dot = lane(sub[1:0], a0, b0) + lane(sub[1:0], a1, b1) +
                      (q ? lane(sub[1:0], a2, b2) + lane(sub[1:0], a3, b3) : 32'd0) + (sub[2] ? acc : 32'd0);
    // CX-02..04: 33-bit exact sums of two 31-bit-plus-sign products; bits [30:15] are the low 16 bits of sum >>s 15
    wire signed [15:0] wh = a0[31:16], wl = a0[15:0], qh = b0[31:16], ql = b0[15:0];
    wire signed [32:0] hh = wh * qh, ll = wl * ql, hl = wh * ql, lh = wl * qh;
    wire signed [32:0] rnd = sub[1:0] == 2'd2 ? 33'sd16384 : 33'sd0;
    wire signed [32:0] cs_h = (sub[1:0] == 2'd1 ? hh + ll : hh - ll) + rnd;
    wire signed [32:0] cs_l = (sub[1:0] == 2'd1 ? lh - hl : hl + lh) + rnd;
    assign result = cx ? {cs_h[30:15], cs_l[30:15]} : dot;
endmodule
`endif
