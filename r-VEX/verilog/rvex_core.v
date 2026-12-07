//======================================================================
// r-VEX | Integrated execution core (equivalent Verilog port)
//----------------------------------------------------------------------
// SCOPE / DEVIATION (documented in the review):
//   The original VHDL uses a multi-FSM, clock-level handshake spread over
//   fetch/decode/execute/mem/writeback plus a ~700-line top. That handshake
//   is NOT cycle-reproduced here. Instead this is a clean, synchronous
//   "one VLIW packet per active issue cycle" core that preserves:
//     - the slot resource model; since r29 (issue8.md IS8-01) 8 slots: ALU x8, CTRL slot 0, second branch
//       slot 1, MEM slots 2-3 (mem2.md), MUL / SIMD16 slots 4-7, FPU slots 4-5; since r30 (simd4.md) the 4-lane
//       SIMD16 op in slots 4-7 reads two GR pairs
//     - the syllable field layout of decode.vhd
//     - VEX packet semantics (all source reads happen before writes)
//   This is sufficient to drive every fixed/new instruction end-to-end and
//   observe GR / BR / data-memory / PC / XNOP-stall effects.
//
//   GR file is 64 deep (6-bit addresses) so $r0.63-style link regs are legal;
//   the VHDL constant GR_DEPTH=32 was a latent limitation. GR[0] is hardwired 0.
//
// MEMORY SYSTEM (2026-10-31):
//   PC_W     : PC width. 12 = the whole absolute branch field syl[16:5], so
//              imem holds 2**PC_W packets (was 8 bits / 256 packets).
//   DMEM_AW  : byte-address width of the internal data memory (was 10).
//   EXT_DMEM : 0 = internal single-cycle dmem (default, used by every
//              existing testbench). 1 = slot-3 loads/stores go out on the
//              d_* port (to an L1 D-cache). The port is combinational: on
//              d_ready the access completes in this cycle; without it the
//              WHOLE packet is held (no GR/BR/PC/memory update), i.e. the
//              core stalls on a cache miss and the compiler-visible
//              schedule is unchanged.
//   EXT_IMEM : 1 = packets come from the i_* port (an L1 I-cache); a fetch
//              miss holds the core the same way.
//
// PERFORMANCE INDICATOR UNIT (2026-10-31 r5, reviews/contracts/piu.md):
//   PIU      : 1 = slot-3 accesses with addr[15:8] == 8'hFE go to this core's
//              rvex_piu (event counters) instead of dmem / the D port. They
//              complete in one cycle and never stall.
//======================================================================
`include "rvex_defs.vh"
`include "rvex_piu.v"
`include "fpu.v"
`include "fma32.v"   // r32 fpu.md FP-18 (fused lanes)
`include "fpx.v"     // r32 FP family of 0x0F
`include "simd16.v"
`include "simd4.v"

module rvex_core #(
    parameter PC_W     = 12,
    parameter DMEM_AW  = 16,
    parameter EXT_DMEM = 0,
    parameter EXT_IMEM = 0,
    parameter PIU      = 1,
    parameter DUAL_D   = 0,    // r28 (mem2.md MEM2-10): second data port d2_* to a dual-port L1D (hit only)
    parameter SIMD16   = 1,    // r28 (simd16.md): dual 16x16 MAC ops in the MUL slots (4-7 since r29); 0 = codes undefined (write nothing)
    parameter STO      = 1,    // r36 (sto.md): 256-bit store-only units in slots 0 / 1 (sto, opcode 0x10); 0 = code undefined (writes nothing)
    parameter CPAIR    = 1,    // r36 (cpair.md): hadd2p / hsub2p on GR pairs in every slot (0x42 imm type 10); 0 = code undefined (writes nothing)
    parameter SIMD4    = 1,    // r30 (simd4.md): 4-lane SIMD16 op 0x0F on GR pairs in slots 4-7; 0 = code undefined (writes nothing)
    parameter FPU      = 1     // r27 (fpu.md): binary32 FADD/FSUB/FMUL in slots 4-5 since r29; 0 = no FPU (codes 12..14 undefined: write nothing, BUG-320)
) (
    input  wire clk,
    input  wire reset,
    input  wire start,
    output reg  done,
    output reg [31:0] cycles,
    // external data port (EXT_DMEM=1)
    output wire        d_req,
    output wire        d_we,
    output wire [31:0] d_addr,     // byte address, word aligned
    output wire [31:0] d_wdata,    // whole merged word (sub-word stores)
    output wire        d_word,     // the access is ldw/stw (hw_sem accepts only these)
    input  wire [31:0] d_rdata,
    input  wire        d_ready,
    // second data port (DUAL_D=1, r28 MEM2-10): the second access of a packet, completes only with a port-1 hit
    output wire        d2_req,
    output wire        d2_we,
    output wire [31:0] d2_addr,
    output wire [31:0] d2_wdata,
    input  wire [31:0] d2_rdata,
    input  wire        d2_hit,
    output reg  [31:0] stall_cycles,     // cycles held by D-side misses
    // external instruction port (EXT_IMEM=1, to an L1 I-cache)
    output wire              i_req,
    output wire [PC_W-1:0]   i_addr,
    input  wire [255:0]      i_rdata,        // r29 (issue8.md IS8-02): 8 syllables, slot k in [32k+31:32k]
    input  wire              i_ready,
    output reg  [31:0]       istall_cycles  // cycles held by I-side misses
);
    // ---- state ----
    reg [255:0] imem [0:(1<<PC_W)-1];      // instruction memory (8 syllables per packet, IS8-02)
    reg [31:0]  gr   [0:63];       // general registers ($r0.0 = 0)
    reg         br   [0:7];        // branch registers
    reg [31:0]  dmem [0:(1<<(DMEM_AW-2))-1]; // data memory (word addressed)
    reg [PC_W-1:0] pc;
    reg [11:0]  stall_cnt;
    reg         running;
    integer     i;

    // ---- current packet & syllables ----
    wire [255:0] packet = EXT_IMEM ? i_rdata : imem[pc];
    wire [31:0]  syl0 = packet[31:0];
    wire [31:0]  syl1 = packet[63:32];
    wire [31:0]  syl2 = packet[95:64];
    wire [31:0]  syl3 = packet[127:96];
    wire [31:0]  syl4 = packet[159:128];     // r29 IS8-01: slots 4-7 = ALU + MUL / SIMD16 (FPU in 4-5)
    wire [31:0]  syl5 = packet[191:160];
    wire [31:0]  syl6 = packet[223:192];
    wire [31:0]  syl7 = packet[255:224];

    // ---- field extraction ----
    wire [6:0] op0=syl0[31:25], op1=syl1[31:25], op2=syl2[31:25], op3=syl3[31:25];
    wire [1:0] imt0=syl0[24:23], imt1=syl1[24:23], imt2=syl2[24:23], imt3=syl3[24:23];
    wire [5:0] dst0=syl0[22:17], dst1=syl1[22:17], dst2=syl2[22:17], dst3=syl3[22:17];
    wire [5:0] r1a0=syl0[16:11], r1a1=syl1[16:11], r1a2=syl2[16:11], r1a3=syl3[16:11];
    wire [5:0] r2a0=syl0[10:5],  r2a1=syl1[10:5];
    // r28 (mem2.md MEM2-02): a slot-2 store reads its data GR from the dst field, as slot 3
    wire       st2 = (op2 == `MEM_STW) || (op2 == `MEM_STH) || (op2 == `MEM_STB);
    wire [5:0] r2a2 = st2 ? syl2[22:17] : syl2[10:5];
    // Stores read the data GR from the dst field; every other slot-3 op
    // (ALU, load) reads src2 from [10:5] like the other slots.
    wire       st3 = (op3 == `MEM_STW) || (op3 == `MEM_STH) || (op3 == `MEM_STB);
    wire [5:0] r2a3 = st3 ? syl3[22:17] : syl3[10:5];
    wire [2:0] dbr0=syl0[4:2],   dbr1=syl1[4:2],   dbr2=syl2[4:2],   dbr3=syl3[4:2];
    wire [6:0] op4=syl4[31:25], op5=syl5[31:25], op6=syl6[31:25], op7=syl7[31:25];
    wire [1:0] imt4=syl4[24:23], imt5=syl5[24:23], imt6=syl6[24:23], imt7=syl7[24:23];
    wire [5:0] dst4=syl4[22:17], dst5=syl5[22:17], dst6=syl6[22:17], dst7=syl7[22:17];
    wire [5:0] r1a4=syl4[16:11], r1a5=syl5[16:11], r1a6=syl6[16:11], r1a7=syl7[16:11];
    wire [5:0] r2a4=syl4[10:5],  r2a5=syl5[10:5],  r2a6=syl6[10:5],  r2a7=syl7[10:5];
    wire [2:0] dbr4=syl4[4:2],   dbr5=syl5[4:2],   dbr6=syl6[4:2],   dbr7=syl7[4:2];
    wire [2:0] sbr0=syl0[27:25], sbr1=syl1[27:25], sbr2=syl2[27:25];
    wire [11:0] off0=syl0[16:5];

    // ---- helper: is a compare/logic op that may target BR (CMPEQ..ANDL) ----
    // CLZ (0x65) and MTB (0x67) sit inside the CMPEQ..ANDL opcode range but are not compares: CLZ writes
    // only a GR (clz.md), so `clz $r0.0 = x` must write nothing (BUG-181, pfuzz.md PZ-02, found by pfuzz r17:
    // it wrote BR[syl[4:2]] = clz(x)[0] and counted as a brn writer). MTB keeps its own writeback branch.
    function is_cmp; input [6:0] op; begin
        is_cmp = (op >= `ALU_CMPEQ) && (op <= `ALU_ANDL) && (op != `ALU_CLZ) && (op != `ALU_MTB); end
    endfunction
    function is_mul; input [6:0] op; begin
        is_mul = (op[6:4] == 3'b000) && (op != `OP_NOP); end
    endfunction
    function is_fpu; input [6:0] op; begin   // fpu.md FP-01: FADD / FSUB / FMUL (slots 1-2 only)
        is_fpu = FPU && ((op == `FPU_FADD) || (op == `FPU_FSUB) || (op == `FPU_FMUL)); end
    endfunction
    function is_simd; input [6:0] op; begin   // simd16.md SM-07: 0x69..0x6F, 0x40 (slots 1-2 only)
        is_simd = SIMD16 && (((op >= `SM_DOT2) && (op <= `SM_XDOT2A)) || (op == `SM_XDOTN2A)); end
    endfunction
    // simd4.md SQ-01 / SQ-05 (r30): opcode 0x0F, imm type 00, both pair fields even; anything else writes nothing
    function is_sq; input [6:0] op; begin is_sq = SIMD4 && (op == `SQ_SIMD4); end endfunction
    // r33 K3b (cmpy.md CX-01, CX-05): imm type 11 sub-ops 0..2 are cmpy15 / cmpyc15 / cmpyr15 (scalar fields); 3 and 7
    // write nothing; 4..6 are the FP family (fpx_ok)
    function sq_ok; input [6:0] op; input [1:0] imt; input [5:0] ra, rb; input [2:0] sub; begin
        sq_ok = is_sq(op) && ((imt == `NO_IMM && !ra[0] && !rb[0]) ||
                              (imt == 2'b10 && ra[1:0] == 2'b00 && rb[1:0] == 2'b00) ||   // r32 SD-02: dot8 quads
                              (imt == 2'b11 && sub <= 3'd2)); end
    endfunction
    // r32 fpu.md FP-18..FP-22: the FP family of opcode 0x0F (imm type 01 / 11, sub-op syl[4:2]; fpx.v); defined sub-ops
    // only, pair forms with even rD / rA / rB; an undefined form writes nothing (FP-08)
    function is_fpx; input [6:0] op; input [1:0] imt; begin
        is_fpx = FPU && (op == `SQ_SIMD4) && (imt == 2'b01 || imt == 2'b11); end endfunction
    function fpx_pair; input [1:0] imt; input [2:0] sub; begin
        fpx_pair = !(imt == 2'b01 && sub <= 3'd2); end endfunction
    function fpx_ok; input [6:0] op; input [1:0] imt; input [2:0] sub; input [5:0] rd, ra, rb; begin
        fpx_ok = is_fpx(op, imt) && (imt == 2'b01 || (sub >= 3'd4 && sub <= 3'd6)) &&
                 (!fpx_pair(imt, sub) || (!rd[0] && !ra[0] && !rb[0])); end endfunction
    function [2:0] fpx_w; input [1:0] imt; input [2:0] sub; begin   // FP-22 FLOPs per op
        fpx_w = (imt == 2'b01 && sub >= 3'd6) ? 3'd4 : 3'd2; end endfunction
    function is_addcg_divs; input [6:0] op; begin
        is_addcg_divs = (op[6:3]==`ALU_ADDCG4) || (op[6:3]==`ALU_DIVS4); end
    endfunction

    // ---- operand read (combinational) ----
    wire [31:0] gr_r1_0 = gr[r1a0], gr_r2_0 = gr[r2a0];
    wire [31:0] gr_r1_1 = gr[r1a1], gr_r2_1 = gr[r2a1];
    wire [31:0] gr_r1_2 = gr[r1a2], gr_r2_2 = gr[r2a2];
    wire [31:0] gr_r1_3 = gr[r1a3], gr_r2_3 = gr[r2a3];
    wire [31:0] gr_r1_4 = gr[r1a4], gr_r2_4 = gr[r2a4];
    wire [31:0] gr_r1_5 = gr[r1a5], gr_r2_5 = gr[r2a5];
    wire [31:0] gr_r1_6 = gr[r1a6], gr_r2_6 = gr[r2a6];
    wire [31:0] gr_r1_7 = gr[r1a7], gr_r2_7 = gr[r2a7];

    // BRIMM (reviews/contracts/cmpbr.md): a compare/logic op with imm type
    // 2'b11 writes BR syl[19:17] = GR syl[16:11] <op> zext(syl[10:2]) and no
    // GR. A BR compare leaves the GR dst field free, so the BR index moves
    // there and syl[10:2] holds the immediate as for SHORT_IMM.
    function is_brimm; input [6:0] op; input [1:0] imt; begin
        is_brimm = (imt == `LONG_IMM) &&
                   (((op >= `ALU_CMPEQ) && (op <= `ALU_NORL)) || op == `ALU_ORL || op == `ALU_ANDL); end
    endfunction
    wire bi0 = is_brimm(op0, imt0), bi1 = is_brimm(op1, imt1),
         bi2 = is_brimm(op2, imt2), bi3 = is_brimm(op3, imt3),
         bi4 = is_brimm(op4, imt4), bi5 = is_brimm(op5, imt5),
         bi6 = is_brimm(op6, imt6), bi7 = is_brimm(op7, imt7);

    function [31:0] op2sel; input [1:0] imt; input bi; input [31:0] regv; input [31:0] syl; begin
        case (imt)
            `SHORT_IMM : op2sel = {23'b0, syl[10:2]};
            `BRANCH_IMM: op2sel = {20'b0, syl[16:5]};
            `LONG_IMM  : op2sel = bi ? {23'b0, syl[10:2]} : regv;
            default    : op2sel = regv;
        endcase
    end endfunction

    wire [31:0] a2_0 = op2sel(imt0, bi0, gr_r2_0, syl0);
    wire [31:0] a2_1 = op2sel(imt1, bi1, gr_r2_1, syl1);
    wire [31:0] a2_2 = op2sel(imt2, bi2, gr_r2_2, syl2);
    wire [31:0] a2_3 = op2sel(imt3, bi3, gr_r2_3, syl3);
    wire [31:0] a2_4 = op2sel(imt4, bi4, gr_r2_4, syl4);
    wire [31:0] a2_5 = op2sel(imt5, bi5, gr_r2_5, syl5);
    wire [31:0] a2_6 = op2sel(imt6, bi6, gr_r2_6, syl6);
    wire [31:0] a2_7 = op2sel(imt7, bi7, gr_r2_7, syl7);

    // BR operand for ALU (SLCT/SLCTF/ADDCG/DIVS use rb=syl[27:25])
    wire cin0 = br[sbr0], cin1 = br[sbr1], cin2 = br[sbr2];
    wire cin3 = br[syl3[27:25]];
    wire cin4 = br[syl4[27:25]], cin5 = br[syl5[27:25]], cin6 = br[syl6[27:25]], cin7 = br[syl7[27:25]];

    // ---- functional units ----
    // r29 (issue8.md IS8-01): an ALU in every slot; MUL / SIMD16 in slots 4-7; FPU in slots 4-5
    wire [31:0] alu0_rx,alu1_rx,alu2_rx,alu3_rx,alu4_rx,alu5_rx,alu6_rx,alu7_rx;
    wire        alu0_c,alu1_c,alu2_c,alu3_c,alu4_c,alu5_c,alu6_c,alu7_c;
    wire        alu0_vx,alu1_vx,alu2_vx,alu3_vx,alu4_vx,alu5_vx,alu6_vx,alu7_vx;
    // r33 K3a (asrpk.md AP-01..04): asrpk rD = rA, u5 (imm type 01; rA even: the pair rA, rA + 1; syl[10:9] = 00, mode
    // syl[8:7] = 00 truncate, u5 syl[6:2]): rD = { trunc16(GR[rA] >>s u5), trunc16(GR[rA + 1] >>s u5) } (GR[rA] in the
    // high half: the big-endian int16 order); an odd rA, another imm type or a nonzero syl[10:7] (the reserved modes)
    // writes nothing. ALU in every slot, latency 1; computed here because the ALU unit reads one register
    function asrpk_ok; input [6:0] op; input [1:0] imt; input [5:0] ra; input [31:0] syl; begin
        asrpk_ok = op == `ALU_ASRPK && imt == `SHORT_IMM && !ra[0] && syl[10:7] == 4'd0; end endfunction
    function [31:0] asrpk_r; input [31:0] hi, lo; input [4:0] u; reg [31:0] h, l; begin
        h = $signed(hi) >>> u; l = $signed(lo) >>> u; asrpk_r = {h[15:0], l[15:0]}; end endfunction
    // r33 K3b (pk16.md PK-01..06): opcode 0x42 imm type 00 is the packed-16 family, sub-op syl[4:2] (rD, rA, rB):
    // 0 add2, 1 sub2 (per half mod 2^16), 2 hadd2, 3 hsub2 (((a +- b) >>s 1) per signed half, 17-bit exact), 4 packhh,
    // 5 packll, 6 packhl, 7 packlh; imm types 10 / 11 of 0x42 write nothing
    function [31:0] pk16_r; input [31:0] a, b; input [2:0] sub; reg signed [16:0] sh, sl; begin
        case (sub)
            3'd0: pk16_r = {a[31:16] + b[31:16], a[15:0] + b[15:0]};
            3'd1: pk16_r = {a[31:16] - b[31:16], a[15:0] - b[15:0]};
            3'd2, 3'd3: begin
                sh = sub[0] ? $signed({a[31], a[31:16]}) - $signed({b[31], b[31:16]})
                            : $signed({a[31], a[31:16]}) + $signed({b[31], b[31:16]});
                sl = sub[0] ? $signed({a[15], a[15:0]}) - $signed({b[15], b[15:0]})
                            : $signed({a[15], a[15:0]}) + $signed({b[15], b[15:0]});
                pk16_r = {sh[16:1], sl[16:1]};
            end
            3'd4: pk16_r = {a[31:16], b[31:16]};
            3'd5: pk16_r = {a[15:0], b[15:0]};
            3'd6: pk16_r = {a[31:16], b[15:0]};
            default: pk16_r = {a[15:0], b[31:16]};
        endcase
    end endfunction
    wire [31:0] gr_rp_0 = gr[{r1a0[5:1], 1'b1}], gr_rp_1 = gr[{r1a1[5:1], 1'b1}], gr_rp_2 = gr[{r1a2[5:1], 1'b1}],
                gr_rp_3 = gr[{r1a3[5:1], 1'b1}], gr_rp_4 = gr[{r1a4[5:1], 1'b1}], gr_rp_5 = gr[{r1a5[5:1], 1'b1}],
                gr_rp_6 = gr[{r1a6[5:1], 1'b1}], gr_rp_7 = gr[{r1a7[5:1], 1'b1}];
    wire ap0 = op0 == `ALU_ASRPK, ap1 = op1 == `ALU_ASRPK, ap2 = op2 == `ALU_ASRPK, ap3 = op3 == `ALU_ASRPK,
         ap4 = op4 == `ALU_ASRPK, ap5 = op5 == `ALU_ASRPK, ap6 = op6 == `ALU_ASRPK, ap7 = op7 == `ALU_ASRPK;
    wire [31:0] alu0_r = !ap0 ? alu0_rx : imt0 == `NO_IMM ? pk16_r(gr_r1_0, gr_r2_0, syl0[4:2]) : asrpk_r(gr_r1_0, gr_rp_0, syl0[6:2]);
    wire [31:0] alu1_r = !ap1 ? alu1_rx : imt1 == `NO_IMM ? pk16_r(gr_r1_1, gr_r2_1, syl1[4:2]) : asrpk_r(gr_r1_1, gr_rp_1, syl1[6:2]);
    wire [31:0] alu2_r = !ap2 ? alu2_rx : imt2 == `NO_IMM ? pk16_r(gr_r1_2, gr_r2_2, syl2[4:2]) : asrpk_r(gr_r1_2, gr_rp_2, syl2[6:2]);
    wire [31:0] alu3_r = !ap3 ? alu3_rx : imt3 == `NO_IMM ? pk16_r(gr_r1_3, gr_r2_3, syl3[4:2]) : asrpk_r(gr_r1_3, gr_rp_3, syl3[6:2]);
    wire [31:0] alu4_r = !ap4 ? alu4_rx : imt4 == `NO_IMM ? pk16_r(gr_r1_4, gr_r2_4, syl4[4:2]) : asrpk_r(gr_r1_4, gr_rp_4, syl4[6:2]);
    wire [31:0] alu5_r = !ap5 ? alu5_rx : imt5 == `NO_IMM ? pk16_r(gr_r1_5, gr_r2_5, syl5[4:2]) : asrpk_r(gr_r1_5, gr_rp_5, syl5[6:2]);
    wire [31:0] alu6_r = !ap6 ? alu6_rx : imt6 == `NO_IMM ? pk16_r(gr_r1_6, gr_r2_6, syl6[4:2]) : asrpk_r(gr_r1_6, gr_rp_6, syl6[6:2]);
    wire [31:0] alu7_r = !ap7 ? alu7_rx : imt7 == `NO_IMM ? pk16_r(gr_r1_7, gr_r2_7, syl7[4:2]) : asrpk_r(gr_r1_7, gr_rp_7, syl7[6:2]);
    wire alu0_v = ap0 ? (asrpk_ok(op0, imt0, r1a0, syl0) || imt0 == `NO_IMM) : alu0_vx, alu1_v = ap1 ? (asrpk_ok(op1, imt1, r1a1, syl1) || imt1 == `NO_IMM) : alu1_vx,
         alu2_v = ap2 ? (asrpk_ok(op2, imt2, r1a2, syl2) || imt2 == `NO_IMM) : alu2_vx, alu3_v = ap3 ? (asrpk_ok(op3, imt3, r1a3, syl3) || imt3 == `NO_IMM) : alu3_vx,
         alu4_v = ap4 ? (asrpk_ok(op4, imt4, r1a4, syl4) || imt4 == `NO_IMM) : alu4_vx, alu5_v = ap5 ? (asrpk_ok(op5, imt5, r1a5, syl5) || imt5 == `NO_IMM) : alu5_vx,
         alu6_v = ap6 ? (asrpk_ok(op6, imt6, r1a6, syl6) || imt6 == `NO_IMM) : alu6_vx, alu7_v = ap7 ? (asrpk_ok(op7, imt7, r1a7, syl7) || imt7 == `NO_IMM) : alu7_vx;
    alu u_alu0(.aluop(op0),.src1(gr_r1_0),.src2(a2_0),.cin(cin0),.result(alu0_rx),.cout(alu0_c),.out_valid(alu0_vx));
    alu u_alu1(.aluop(op1),.src1(gr_r1_1),.src2(a2_1),.cin(cin1),.result(alu1_rx),.cout(alu1_c),.out_valid(alu1_vx));
    alu u_alu2(.aluop(op2),.src1(gr_r1_2),.src2(a2_2),.cin(cin2),.result(alu2_rx),.cout(alu2_c),.out_valid(alu2_vx));
    alu u_alu3(.aluop(op3),.src1(gr_r1_3),.src2(a2_3),.cin(cin3),.result(alu3_rx),.cout(alu3_c),.out_valid(alu3_vx));
    alu u_alu4(.aluop(op4),.src1(gr_r1_4),.src2(a2_4),.cin(cin4),.result(alu4_rx),.cout(alu4_c),.out_valid(alu4_vx));
    alu u_alu5(.aluop(op5),.src1(gr_r1_5),.src2(a2_5),.cin(cin5),.result(alu5_rx),.cout(alu5_c),.out_valid(alu5_vx));
    alu u_alu6(.aluop(op6),.src1(gr_r1_6),.src2(a2_6),.cin(cin6),.result(alu6_rx),.cout(alu6_c),.out_valid(alu6_vx));
    alu u_alu7(.aluop(op7),.src1(gr_r1_7),.src2(a2_7),.cin(cin7),.result(alu7_rx),.cout(alu7_c),.out_valid(alu7_vx));

    wire [31:0] mul4_r, mul5_r, mul6_r, mul7_r; wire mul4_v, mul5_v, mul6_v, mul7_v, mul4_o, mul5_o, mul6_o, mul7_o;
    mul u_mul4(.mulop(op4),.src1(gr_r1_4),.src2(a2_4),.result(mul4_r),.overflow(mul4_o),.out_valid(mul4_v));
    mul u_mul5(.mulop(op5),.src1(gr_r1_5),.src2(a2_5),.result(mul5_r),.overflow(mul5_o),.out_valid(mul5_v));
    mul u_mul6(.mulop(op6),.src1(gr_r1_6),.src2(a2_6),.result(mul6_r),.overflow(mul6_o),.out_valid(mul6_v));
    mul u_mul7(.mulop(op7),.src1(gr_r1_7),.src2(a2_7),.result(mul7_r),.overflow(mul7_o),.out_valid(mul7_v));
    // simd16.md SM-01..05 (r28): the accumulate forms read GR[dst] of the packet (before its writes)
    wire [31:0] sm4_r, sm5_r, sm6_r, sm7_r; wire sm4_v, sm5_v, sm6_v, sm7_v;
    simd16 u_sm4(.op(op4),.a(gr_r1_4),.b(a2_4),.acc(gr[dst4]),.result(sm4_r),.out_valid(sm4_v));
    simd16 u_sm5(.op(op5),.a(gr_r1_5),.b(a2_5),.acc(gr[dst5]),.result(sm5_r),.out_valid(sm5_v));
    simd16 u_sm6(.op(op6),.a(gr_r1_6),.b(a2_6),.acc(gr[dst6]),.result(sm6_r),.out_valid(sm6_v));
    simd16 u_sm7(.op(op7),.a(gr_r1_7),.b(a2_7),.acc(gr[dst7]),.result(sm7_r),.out_valid(sm7_v));
    // simd4.md SQ-02..06 (r30): the pair partners GR[srcA + 1], GR[srcB + 1] and the accumulator GR[dst], all read
    // before the packet's writes
    wire [31:0] sq4_r, sq5_r, sq6_r, sq7_r;
    simd4 u_sq4(.sub(syl4[4:2]),.q(imt4 == 2'b10),.cx(imt4 == 2'b11),.a0(gr_r1_4),.a1(gr[{r1a4[5:1],1'b1}]),.b0(gr_r2_4),.b1(gr[{r2a4[5:1],1'b1}]),
                 .a2(gr[{r1a4[5:2],2'b10}]),.a3(gr[{r1a4[5:2],2'b11}]),.b2(gr[{r2a4[5:2],2'b10}]),.b3(gr[{r2a4[5:2],2'b11}]),.acc(gr[dst4]),.result(sq4_r));
    simd4 u_sq5(.sub(syl5[4:2]),.q(imt5 == 2'b10),.cx(imt5 == 2'b11),.a0(gr_r1_5),.a1(gr[{r1a5[5:1],1'b1}]),.b0(gr_r2_5),.b1(gr[{r2a5[5:1],1'b1}]),
                 .a2(gr[{r1a5[5:2],2'b10}]),.a3(gr[{r1a5[5:2],2'b11}]),.b2(gr[{r2a5[5:2],2'b10}]),.b3(gr[{r2a5[5:2],2'b11}]),.acc(gr[dst5]),.result(sq5_r));
    simd4 u_sq6(.sub(syl6[4:2]),.q(imt6 == 2'b10),.cx(imt6 == 2'b11),.a0(gr_r1_6),.a1(gr[{r1a6[5:1],1'b1}]),.b0(gr_r2_6),.b1(gr[{r2a6[5:1],1'b1}]),
                 .a2(gr[{r1a6[5:2],2'b10}]),.a3(gr[{r1a6[5:2],2'b11}]),.b2(gr[{r2a6[5:2],2'b10}]),.b3(gr[{r2a6[5:2],2'b11}]),.acc(gr[dst6]),.result(sq6_r));
    simd4 u_sq7(.sub(syl7[4:2]),.q(imt7 == 2'b10),.cx(imt7 == 2'b11),.a0(gr_r1_7),.a1(gr[{r1a7[5:1],1'b1}]),.b0(gr_r2_7),.b1(gr[{r2a7[5:1],1'b1}]),
                 .a2(gr[{r1a7[5:2],2'b10}]),.a3(gr[{r1a7[5:2],2'b11}]),.b2(gr[{r2a7[5:2],2'b10}]),.b3(gr[{r2a7[5:2],2'b11}]),.acc(gr[dst7]),.result(sq7_r));
    wire        fx4 = fpx_ok(op4, imt4, syl4[4:2], dst4, r1a4, r2a4), fx5 = fpx_ok(op5, imt5, syl5[4:2], dst5, r1a5, r2a5),
                fx6 = fpx_ok(op6, imt6, syl6[4:2], dst6, r1a6, r2a6), fx7 = fpx_ok(op7, imt7, syl7[4:2], dst7, r1a7, r2a7);
    wire        fxp4 = fx4 && fpx_pair(imt4, syl4[4:2]), fxp5 = fx5 && fpx_pair(imt5, syl5[4:2]),
                fxp6 = fx6 && fpx_pair(imt6, syl6[4:2]), fxp7 = fx7 && fpx_pair(imt7, syl7[4:2]);
    wire [31:0] fpu4_r, fpu5_r, fpu6_r, fpu7_r; wire fpu4_v, fpu5_v, fpu6_v, fpu7_v;
    wire [31:0] fpx4_l, fpx4_h, fpx5_l, fpx5_h, fpx6_l, fpx6_h, fpx7_l, fpx7_h;   // r32 FP-18..FP-21 (fpx.v)
    wire        fp_wait;                 // FP-14 interlock, below
    wire        commit;                  // the packet commits this cycle (assigned below)
    generate if (FPU) begin : g_fpu
        // r31 FP-13: four FPUs (slots 4-7), two stages without a hold: stage 1 loads when its packet commits, the
        // result (stage 2, from the stage register only) is written by the pending write at the next clock edge
        fpu #(.PIPE(1)) u_fpu4(.clk(clk),.ld(commit),.fpuop(op4),.src1(gr_r1_4),.src2(a2_4),.result(fpu4_r),.out_valid(fpu4_v));
        fpu #(.PIPE(1)) u_fpu5(.clk(clk),.ld(commit),.fpuop(op5),.src1(gr_r1_5),.src2(a2_5),.result(fpu5_r),.out_valid(fpu5_v));
        fpu #(.PIPE(1)) u_fpu6(.clk(clk),.ld(commit),.fpuop(op6),.src1(gr_r1_6),.src2(a2_6),.result(fpu6_r),.out_valid(fpu6_v));
        fpu #(.PIPE(1)) u_fpu7(.clk(clk),.ld(commit),.fpuop(op7),.src1(gr_r1_7),.src2(a2_7),.result(fpu7_r),.out_valid(fpu7_v));
        // r32: the FP family of 0x0F; stage 1 loads only for its own ops (the lanes are evaluated only then)
        fpx u_fpx4(.clk(clk),.ld(commit && fx4),.imt(imt4),.sub(syl4[4:2]),.a0(gr_r1_4),.a1(gr[{r1a4[5:1],1'b1}]),
                   .b0(gr_r2_4),.b1(gr[{r2a4[5:1],1'b1}]),.d0(gr[dst4]),.d1(gr[{dst4[5:1],1'b1}]),.lo(fpx4_l),.hi(fpx4_h));
        fpx u_fpx5(.clk(clk),.ld(commit && fx5),.imt(imt5),.sub(syl5[4:2]),.a0(gr_r1_5),.a1(gr[{r1a5[5:1],1'b1}]),
                   .b0(gr_r2_5),.b1(gr[{r2a5[5:1],1'b1}]),.d0(gr[dst5]),.d1(gr[{dst5[5:1],1'b1}]),.lo(fpx5_l),.hi(fpx5_h));
        fpx u_fpx6(.clk(clk),.ld(commit && fx6),.imt(imt6),.sub(syl6[4:2]),.a0(gr_r1_6),.a1(gr[{r1a6[5:1],1'b1}]),
                   .b0(gr_r2_6),.b1(gr[{r2a6[5:1],1'b1}]),.d0(gr[dst6]),.d1(gr[{dst6[5:1],1'b1}]),.lo(fpx6_l),.hi(fpx6_h));
        fpx u_fpx7(.clk(clk),.ld(commit && fx7),.imt(imt7),.sub(syl7[4:2]),.a0(gr_r1_7),.a1(gr[{r1a7[5:1],1'b1}]),
                   .b0(gr_r2_7),.b1(gr[{r2a7[5:1],1'b1}]),.d0(gr[dst7]),.d1(gr[{dst7[5:1],1'b1}]),.lo(fpx7_l),.hi(fpx7_h));
    end else begin : g_nofpu
        assign fpx4_l = 32'd0; assign fpx4_h = 32'd0; assign fpx5_l = 32'd0; assign fpx5_h = 32'd0;
        assign fpx6_l = 32'd0; assign fpx6_h = 32'd0; assign fpx7_l = 32'd0; assign fpx7_h = 32'd0;
        assign fpu4_r = 32'd0; assign fpu5_r = 32'd0; assign fpu4_v = 1'b0; assign fpu5_v = 1'b0;
        assign fpu6_r = 32'd0; assign fpu7_r = 32'd0; assign fpu6_v = 1'b0; assign fpu7_v = 1'b0;
    end endgenerate

    // ---- complex pair ALU ops (r36 B4, reviews/contracts/cpair.md CP-01..04): 0x42 imm type 10, in every slot ----
    // hadd2p (sub-op syl[4:2] = 0) / hsub2p (1): rD = 2 x syl[22:18], rA = 2 x syl[16:12], rB = 2 x syl[10:6]; the pk16
    // hadd2 / hsub2 of GR[rA], GR[rB] -> GR[rD] and of GR[rA + 1], GR[rB + 1] -> GR[rD + 1]; an odd field, another
    // sub-op or CPAIR = 0 writes nothing
    function cp_ok; input [31:0] s; begin
        cp_ok = (CPAIR != 0) && s[31:25] == `ALU_ASRPK && s[24:23] == 2'b10 && s[4:3] == 2'b00 && !s[17] && !s[11] && !s[5]; end endfunction
    wire        cp0  = cp_ok(syl0);
    wire        cp1  = cp_ok(syl1);
    wire        cp2  = cp_ok(syl2);
    wire        cp3  = cp_ok(syl3);
    wire        cp4  = cp_ok(syl4);
    wire        cp5  = cp_ok(syl5);
    wire        cp6  = cp_ok(syl6);
    wire        cp7  = cp_ok(syl7);
    wire [31:0] cpl0 = pk16_r(gr[{syl0[16:12], 1'b0}], gr[{syl0[10:6], 1'b0}], {2'b01, syl0[2]}), cph0 = pk16_r(gr[{syl0[16:12], 1'b1}], gr[{syl0[10:6], 1'b1}], {2'b01, syl0[2]});
    wire [31:0] cpl1 = pk16_r(gr[{syl1[16:12], 1'b0}], gr[{syl1[10:6], 1'b0}], {2'b01, syl1[2]}), cph1 = pk16_r(gr[{syl1[16:12], 1'b1}], gr[{syl1[10:6], 1'b1}], {2'b01, syl1[2]});
    wire [31:0] cpl2 = pk16_r(gr[{syl2[16:12], 1'b0}], gr[{syl2[10:6], 1'b0}], {2'b01, syl2[2]}), cph2 = pk16_r(gr[{syl2[16:12], 1'b1}], gr[{syl2[10:6], 1'b1}], {2'b01, syl2[2]});
    wire [31:0] cpl3 = pk16_r(gr[{syl3[16:12], 1'b0}], gr[{syl3[10:6], 1'b0}], {2'b01, syl3[2]}), cph3 = pk16_r(gr[{syl3[16:12], 1'b1}], gr[{syl3[10:6], 1'b1}], {2'b01, syl3[2]});
    wire [31:0] cpl4 = pk16_r(gr[{syl4[16:12], 1'b0}], gr[{syl4[10:6], 1'b0}], {2'b01, syl4[2]}), cph4 = pk16_r(gr[{syl4[16:12], 1'b1}], gr[{syl4[10:6], 1'b1}], {2'b01, syl4[2]});
    wire [31:0] cpl5 = pk16_r(gr[{syl5[16:12], 1'b0}], gr[{syl5[10:6], 1'b0}], {2'b01, syl5[2]}), cph5 = pk16_r(gr[{syl5[16:12], 1'b1}], gr[{syl5[10:6], 1'b1}], {2'b01, syl5[2]});
    wire [31:0] cpl6 = pk16_r(gr[{syl6[16:12], 1'b0}], gr[{syl6[10:6], 1'b0}], {2'b01, syl6[2]}), cph6 = pk16_r(gr[{syl6[16:12], 1'b1}], gr[{syl6[10:6], 1'b1}], {2'b01, syl6[2]});
    wire [31:0] cpl7 = pk16_r(gr[{syl7[16:12], 1'b0}], gr[{syl7[10:6], 1'b0}], {2'b01, syl7[2]}), cph7 = pk16_r(gr[{syl7[16:12], 1'b1}], gr[{syl7[10:6], 1'b1}], {2'b01, syl7[2]});

    // ---- 64-bit loads (r29 B2, reviews/contracts/ldd.md): ldd in slot 2 / 3, encoding E2 ----
    // dst1 = syl[22:17], base = syl[16:11], dst2 = syl[10:5], offset = {syl[24:23], syl[4:2]} x 4 (LDD-01)
    function io_pg; input [31:0] a; begin   // LDD-04: the PIU window or the hw_sem page
        io_pg = (a[DMEM_AW-1:8] == 8'hFE) || (&a[DMEM_AW-1:8]); end endfunction
    wire        ldd3     = (op3 == `MEM_LDD);
    wire        ldd2     = (op2 == `MEM_LDD);
    wire [31:0] ldd_ea3  = gr_r1_3 + {25'b0, syl3[24:23], syl3[4:2], 2'b00};
    wire [31:0] ldd_ea2  = gr_r1_2 + {25'b0, syl2[24:23], syl2[4:2], 2'b00};
    wire        ldd_io3  = io_pg(ldd_ea3) || io_pg(ldd_ea3 + 32'd4);
    wire        ldd_io2  = io_pg(ldd_ea2) || io_pg(ldd_ea2 + 32'd4);
    wire        ldd_mis3 = (ldd_ea3[1:0] != 2'b00);               // LDD-03: both destinations 0
    wire        ldd_mis2 = (ldd_ea2[1:0] != 2'b00);
    wire        ldd_ok3  = ldd3 && !ldd_io3 && !ldd_mis3;         // LDD-02: two word reads
    wire        ldd_ok2  = ldd2 && !ldd_io2 && !ldd_mis2;
    wire [DMEM_AW-3:0] ldd_wa3 = ldd_ea3[DMEM_AW-1:2];
    wire [DMEM_AW-3:0] ldd_wa2 = ldd_ea2[DMEM_AW-1:2];

    // ---- 128-bit loads (r30 B2, reviews/contracts/ldq.md): ldq in slot 2 / 3, encoding P2 ----
    // pair A = 2 x syl[22:18], base = syl[16:11], pair B = 2 x syl[10:6],
    // offset = sext({syl[24:23], syl[17], syl[5], syl[4:2]}) x 4 = -256..252 (LQ-01)
    wire        ldq3     = (op3 == `MEM_LDQ);
    wire        ldq2     = (op2 == `MEM_LDQ);
    wire [31:0] ldq_ea3  = gr_r1_3 + {{23{syl3[24]}}, syl3[24:23], syl3[17], syl3[5], syl3[4:2], 2'b00};
    wire [31:0] ldq_ea2  = gr_r1_2 + {{23{syl2[24]}}, syl2[24:23], syl2[17], syl2[5], syl2[4:2], 2'b00};
    wire        ldq_io3  = io_pg(ldq_ea3) || io_pg(ldq_ea3 + 32'd4) || io_pg(ldq_ea3 + 32'd8) || io_pg(ldq_ea3 + 32'd12);   // LQ-04
    wire        ldq_io2  = io_pg(ldq_ea2) || io_pg(ldq_ea2 + 32'd4) || io_pg(ldq_ea2 + 32'd8) || io_pg(ldq_ea2 + 32'd12);
    wire        ldq_mis3 = (ldq_ea3[1:0] != 2'b00);               // LQ-03: all four destinations 0
    wire        ldq_mis2 = (ldq_ea2[1:0] != 2'b00);
    wire        ldq_ok3  = ldq3 && !ldq_io3 && !ldq_mis3;         // LQ-02: four word reads
    wire        ldq_ok2  = ldq2 && !ldq_io2 && !ldq_mis2;
    wire [DMEM_AW-3:0] ldq_wa3 = ldq_ea3[DMEM_AW-1:2];
    wire [DMEM_AW-3:0] ldq_wa2 = ldq_ea2[DMEM_AW-1:2];
    // ---- 256-bit loads (r32 B2, reviews/contracts/ldo.md): ldo in slot 2 / 3 ----
    // quad A = 4 x syl[22:19], base = syl[16:11], quad B = 4 x syl[10:7],
    // offset = sext({syl[24:23], syl[18:17], syl[6:2]}) x 4 = -1024..1020 (LO-01); words 0..3 -> quad A, 4..7 -> quad B
    wire        ldo3     = (op3 == `MEM_LDO);
    wire        ldo2     = (op2 == `MEM_LDO);
    wire [31:0] ldo_ea3  = gr_r1_3 + {{21{syl3[24]}}, syl3[24:23], syl3[18:17], syl3[6:2], 2'b00};
    wire [31:0] ldo_ea2  = gr_r1_2 + {{21{syl2[24]}}, syl2[24:23], syl2[18:17], syl2[6:2], 2'b00};
    function io8; input [31:0] a; begin   // LO-04: any of the eight words in the PIU window or the hw_sem page
        io8 = io_pg(a) || io_pg(a + 32'd4) || io_pg(a + 32'd8) || io_pg(a + 32'd12) ||
              io_pg(a + 32'd16) || io_pg(a + 32'd20) || io_pg(a + 32'd24) || io_pg(a + 32'd28); end endfunction
    wire        ldo_io3  = io8(ldo_ea3);
    wire        ldo_io2  = io8(ldo_ea2);
    wire        ldo_mis3 = (ldo_ea3[1:0] != 2'b00);               // LO-03: all eight destinations 0
    wire        ldo_mis2 = (ldo_ea2[1:0] != 2'b00);
    wire        ldo_ok3  = ldo3 && !ldo_io3 && !ldo_mis3;         // LO-02: eight word reads
    wire        ldo_ok2  = ldo2 && !ldo_io2 && !ldo_mis2;
    wire [DMEM_AW-3:0] ldo_wa3 = ldo_ea3[DMEM_AW-1:2];
    wire [DMEM_AW-3:0] ldo_wa2 = ldo_ea2[DMEM_AW-1:2];
    wire [5:0]  oa3 = {syl3[22:19], 2'b00}, ob3 = {syl3[10:7], 2'b00};
    wire [5:0]  oa2 = {syl2[22:19], 2'b00}, ob2 = {syl2[10:7], 2'b00};
    wire [5:0]  qa3 = {syl3[22:18], 1'b0}, qb3 = {syl3[10:6], 1'b0};
    wire [5:0]  qa2 = {syl2[22:18], 1'b0}, qb2 = {syl2[10:6], 1'b0};
    // ---- 128-bit store (r33 K3a, reviews/contracts/stq.md): stq in slot 2 / 3, the ldq P2 template ----
    // data pair A = 2 x syl[22:18] (words 0, 1), base syl[16:11], data pair B = 2 x syl[10:6] (words 2, 3), the ldq
    // offset (SQS-01); M[ea + 4k] = A0, A1, B0, B1 when ea is word aligned and no word is in the I/O page, else nothing
    // is written (MISALIGN counts a misaligned one, SQS-03 / SQS-04); the only store of its packet (s2hex, SQS-05)
    wire        stq3     = (op3 == `MEM_STQ);
    wire        stq2     = (op2 == `MEM_STQ);
    wire        stq_ok3  = stq3 && !ldq_io3 && !ldq_mis3;
    wire        stq_ok2  = stq2 && !ldq_io2 && !ldq_mis2;
    function [31:0] stqw; input [1:0] w; input [31:0] a0, a1, b0, b1; begin
        stqw = w == 2'd0 ? a0 : w == 2'd1 ? a1 : w == 2'd2 ? b0 : b1; end endfunction
    wire [31:0] sq3a0 = gr[qa3], sq3a1 = gr[qa3 | 6'd1], sq3b0 = gr[qb3], sq3b1 = gr[qb3 | 6'd1];
    wire [31:0] sq2a0 = gr[qa2], sq2a1 = gr[qa2 | 6'd1], sq2b0 = gr[qb2], sq2b1 = gr[qb2 | 6'd1];

    // ---- 256-bit stores (r36 B1, reviews/contracts/sto.md): two store-only units, sto in slot 0 / 1 (opcode 0x10) ----
    // the ldo template: data quad A = 4 x syl[22:19] (words 0..3), base syl[16:11], data quad B = 4 x syl[10:7] (words
    // 4..7), offset = sext({syl[24:23], syl[18:17], syl[6:2]}) x 4 (ST-01); ea word aligned and no word in the I/O page:
    // M[ea + 4k] = A0..A3, B0..B3, else nothing is written (ST-02..04). ST-05: the packet's stores apply in slot order
    // 0, 1, 2, 3 and its loads read the old words. STO = 0: opcode 0x10 is undefined in every slot (writes nothing)
    wire        sto0     = (STO != 0) && (op0 == `MEM_STO);
    wire        sto1     = (STO != 0) && (op1 == `MEM_STO);
    wire [31:0] sto_ea0  = gr_r1_0 + {{21{syl0[24]}}, syl0[24:23], syl0[18:17], syl0[6:2], 2'b00};
    wire [31:0] sto_ea1  = gr_r1_1 + {{21{syl1[24]}}, syl1[24:23], syl1[18:17], syl1[6:2], 2'b00};
    wire        sto_io0  = io8(sto_ea0);                          // ST-04
    wire        sto_io1  = io8(sto_ea1);
    wire        sto_mis0 = (sto_ea0[1:0] != 2'b00);               // ST-03
    wire        sto_mis1 = (sto_ea1[1:0] != 2'b00);
    wire        sto_ok0  = sto0 && !sto_io0 && !sto_mis0;         // ST-02
    wire        sto_ok1  = sto1 && !sto_io1 && !sto_mis1;
    wire [DMEM_AW-3:0] sto_wa0 = sto_ea0[DMEM_AW-1:2];
    wire [DMEM_AW-3:0] sto_wa1 = sto_ea1[DMEM_AW-1:2];
    wire [5:0]  ta0 = {syl0[22:19], 2'b00}, tb0 = {syl0[10:7], 2'b00};
    wire [5:0]  ta1 = {syl1[22:19], 2'b00}, tb1 = {syl1[10:7], 2'b00};
    wire [255:0] std0 = {gr[tb0 | 6'd3], gr[tb0 | 6'd2], gr[tb0 | 6'd1], gr[tb0], gr[ta0 | 6'd3], gr[ta0 | 6'd2], gr[ta0 | 6'd1], gr[ta0]};   // word k at [32k +: 32]
    wire [255:0] std1 = {gr[tb1 | 6'd3], gr[tb1 | 6'd2], gr[tb1 | 6'd1], gr[tb1], gr[ta1 | 6'd3], gr[ta1 | 6'd2], gr[ta1 | 6'd1], gr[ta1]};
    // ST-06: the word a slot-2 / slot-3 store of the same packet merges into (bare core): slot 1's sto, else slot 0's
    // ({hit, word}; every signal it reads is an argument)
    function [32:0] stfw; input [DMEM_AW-3:0] wa, a0, a1; input v0, v1; input [255:0] d0, d1; reg [DMEM_AW-3:0] x0, x1; begin
        x0 = wa - a0; x1 = wa - a1;
        stfw = (v1 && x1 < 8) ? {1'b1, d1[32 * x1[2:0] +: 32]} :
               (v0 && x0 < 8) ? {1'b1, d0[32 * x0[2:0] +: 32]} : 33'd0; end endfunction

    // ---- memory unit (slot 3) ----
    wire [31:0] mem_ea        = gr_r1_3 + {23'b0, syl3[10:2]};
    wire [DMEM_AW-1:0] dmem_byte_addr = mem_ea[DMEM_AW-1:0];
    wire [DMEM_AW-3:0] dmem_word_addr = dmem_byte_addr[DMEM_AW-1:2];
    wire [1:0] dmem_pos       = mem_ea[1:0];
    // PIU window = 0xFE00..0xFEFF exactly (piu.md): bits [DMEM_AW-1:8] == 0..0FE, zero-extended
    // (R21-2: [15:8] alone also mapped 0x1FE00 to the PIU when DMEM_AW = 17)
    wire        piu_hit       = PIU && (op3[6:4] == 3'b001) && !ldd3 && !ldq3 && !ldo3 && !stq3 && mem_ea[DMEM_AW-1:8] == 8'hFE;
    wire [31:0] piu_rdata;
    wire [31:0] dmem_word     = piu_hit ? piu_rdata : EXT_DMEM ? ext_word3 : dmem[dmem_word_addr];
    wire [31:0] dmem_word2, dmem_word3;   // r28 (mem2.md): the words the two memory units see
    wire [31:0] mem_load, mem_store; wire mem_is_load, mem_is_store, mem_v, mem_misal;
    mem_unit u_mem(.opcode(op3),.mem_val(dmem_word3),.reg_val(gr_r2_3),.pos(dmem_pos),
                   .load_data(mem_load),.store_data(mem_store),
                   .is_load(mem_is_load),.is_store(mem_is_store),.out_valid(mem_v),.misal(mem_misal));

    // ---- second memory unit (slot 2), r28 reviews/contracts/mem2.md ----
    wire [31:0] mem_ea2       = gr_r1_2 + {23'b0, syl2[10:2]};
    wire [DMEM_AW-1:0] dmem_byte_addr2 = mem_ea2[DMEM_AW-1:0];
    wire [DMEM_AW-3:0] dmem_word_addr2 = dmem_byte_addr2[DMEM_AW-1:2];
    wire [1:0] dmem_pos2      = mem_ea2[1:0];
    wire        piu_hit2      = PIU && (op2[6:4] == 3'b001) && !ldd2 && !ldq2 && !ldo2 && !stq2 && mem_ea2[DMEM_AW-1:8] == 8'hFE;
    wire [31:0] piu_rdata2;
    wire [31:0] mem_load2, mem_store2; wire mem2_is_load, mem2_is_store, mem2_v, mem2_misal;
    mem_unit u_mem2(.opcode(op2),.mem_val(dmem_word2),.reg_val(gr_r2_2),.pos(dmem_pos2),
                    .load_data(mem_load2),.store_data(mem_store2),
                    .is_load(mem2_is_load),.is_store(mem2_is_store),.out_valid(mem2_v),.misal(mem2_misal));
    wire mem2_acc  = (op2[6:4] == 3'b001) && (mem2_is_load || mem2_is_store);
    wire mem3_acc  = (op3[6:4] == 3'b001) && (mem_is_load || mem_is_store);
    wire mem_acc3_x = mem3_acc;
    // MEM2-03: loads read the memory before the packet; stores apply slot 2 then slot 3, so a slot-3 store to the word
    // slot 2 stores merges into slot 2's word (bare: dmem; EXT: the phase order of MEM2-04 gives the same)
    // r29 IS8-07 (A1, BUG-358): the bare core indexes dmem by the DMEM_AW-bit word address, so two stores whose
    // addresses agree modulo 2^DMEM_AW hit one dmem word; the EXT port sees the whole address
    wire same_word = mem2_acc && mem3_acc && (piu_hit2 == piu_hit) &&
                     (EXT_DMEM ? (mem_ea2[31:2] == mem_ea[31:2]) : (dmem_word_addr2 == dmem_word_addr));
    // MEM2-04: two external accesses run one after the other on the d_* port; a slot-3 load goes first when slot 2
    // stores, else slot 2 goes first. r29 (ldd.md LDD-06): an ldd is two accesses (word 0, then word 1); r30 (ldq.md
    // LQ-06): an ldq is four (words 0..3), so a packet has up to 8: the order is slot 2's then slot 3's, or slot 3's
    // first when slot 2 stores. seq_k = the accesses completed (their words kept in sv0..sv6); a packet without ldq
    // runs the r29 sequence cycle for cycle (the same indices). r32 (ldo.md LO-06): an ldo is eight (words 0..7), so a
    // packet has up to 16 (seq_k 4 bits, nacc 5 bits, sv0..sv14)
    wire x2a = EXT_DMEM && ((mem2_acc && !piu_hit2) || ldd_ok2 || ldq_ok2 || ldo_ok2 || stq_ok2);
    wire x3a = EXT_DMEM && ((mem_acc3_x && !piu_hit) || ldd_ok3 || ldq_ok3 || ldo_ok3 || stq_ok3);
    // SQS-06: an stq is four write accesses, words 0..3 (the ldq order)
    wire [4:0] n2 = !x2a ? 5'd0 : ldo_ok2 ? 5'd8 : (ldq_ok2 || stq_ok2) ? 5'd4 : ldd_ok2 ? 5'd2 : 5'd1;
    wire [4:0] n3 = !x3a ? 5'd0 : ldo_ok3 ? 5'd8 : (ldq_ok3 || stq_ok3) ? 5'd4 : ldd_ok3 ? 5'd2 : 5'd1;
    wire x2b = n2 >= 5'd2;
    wire x3b = n3 >= 5'd2;
    wire ext2 = x2a;
    wire ext3 = x3a;
    wire first3 = (mem2_is_store || stq2) && (mem_is_load || ldd3 || ldq3 || ldo3);  // the slot-3 load (ldd, ldq, ldo) goes first (SQS-05: before a slot-2 stq too)
    wire [4:0] nacc = n2 + n3;                            // external accesses of the packet
    // r36 sto.md ST-07: an sto is eight write accesses; the order of a packet is the slot-2 / 3 loads, slot 0's sto, slot
    // 1's sto, the slot-2 / 3 stores (up to 32 accesses). q0 / q1 = the accesses on port 1 / 2 in that order; k0 / k1
    // below = their index among the slot-2 / 3 accesses (the r32 order; 31 for a word of an sto), so the kept words
    // sv0..sv15 and the slot-2 / 3 arms read as before; a packet without sto runs the r35 sequence cycle for cycle
    wire [5:0] ns0  = (EXT_DMEM && sto_ok0) ? 6'd8 : 6'd0;
    wire [5:0] ns1  = (EXT_DMEM && sto_ok1) ? 6'd8 : 6'd0;
    wire [5:0] nst  = ns0 + ns1;
    wire [5:0] nld  = ((mem2_is_store || stq2) ? 6'd0 : {1'b0, n2}) + ((mem_is_store || stq3) ? 6'd0 : {1'b0, n3});   // accesses before the first sto word
    wire [5:0] ntot = {1'b0, nacc} + nst;                 // external accesses of the packet
    reg  [4:0] seq_k;
    wire [5:0] q0   = {1'b0, seq_k};
    wire [5:0] q1   = q0 + 6'd1;
    wire       curs = (q0 >= nld) && (q0 < nld + nst);    // port 1 / port 2 carry a word of an sto
    wire       p2s  = (q1 >= nld) && (q1 < nld + nst);
    wire [5:0] qs0  = q0 - nld, qs1 = q1 - nld;           // its index among the sto words (word k = the low 3 bits)
    wire       curs1 = (qs0 >= ns0), p2s1 = (qs1 >= ns0); // it is slot 1's
    wire [31:0] st_addr  = {(curs1 ? sto_ea1[31:2] : sto_ea0[31:2]) + {27'b0, qs0[2:0]}, 2'b00};
    wire [31:0] st2_addr = {(p2s1  ? sto_ea1[31:2] : sto_ea0[31:2]) + {27'b0, qs1[2:0]}, 2'b00};
    wire [31:0] st_wdata  = curs1 ? std1[32 * qs0[2:0] +: 32] : std0[32 * qs0[2:0] +: 32];
    wire [31:0] st2_wdata = p2s1  ? std1[32 * qs1[2:0] +: 32] : std0[32 * qs1[2:0] +: 32];
    wire seq_ph = (seq_k != 5'd0);                        // r28 name (tb_mem2): the first access completed
    reg [31:0] sv0, sv1, sv2, sv3, sv4, sv5, sv6, sv7, sv8, sv9, sv10, sv11, sv12, sv13, sv14, sv15;
    wire [511:0] svv = {sv15, sv14, sv13, sv12, sv11, sv10, sv9, sv8, sv7, sv6, sv5, sv4, sv3, sv2, sv1, sv0};
    wire [4:0] i2a = first3 ? n3 : 5'd0;                  // index of each slot's word 0 in the order
    wire [4:0] i3a = first3 ? 5'd0 : n2;
    wire [5:0] kq0 = q0 - (q0 < nld ? 6'd0 : nst), kq1 = q1 - (q1 < nld ? 6'd0 : nst);
    wire [4:0] k0 = curs ? 5'd31 : kq0[4:0];
    wire [4:0] k1 = p2s  ? 5'd31 : kq1[4:0];
    // (pure functions: a function in a continuous assignment is re-evaluated only when its arguments change)
    function acc_is3; input [4:0] j; input f3; input [4:0] m2, m3; begin acc_is3 = f3 ? (j < m3) : (j >= m2); end endfunction
    wire cur3   = (nacc == 5'd0) ? 1'b0 : acc_is3(k0, first3, n2, n3);   // the access on the port now is slot 3's
    wire [4:0] cur_w4 = cur3 ? k0 - i3a : k0 - i2a;      // ... and its word of the slot's ldd / ldq / ldo (0 otherwise)
    wire [2:0] cur_w  = cur_w4[2:0];
    // MEM2-10 (r28, DUAL_D): the next access of the order goes out on port 2 at the same time; when the dual-port
    // L1D reports a hit for it (both plain hits, different words) both complete in this cycle (LDD-06: every phase)
    wire dual_try = (DUAL_D != 0) && (q1 < ntot) && !(same_word && mem2_is_store && mem_is_store) && !(nst != 6'd0 && d_we && d2_we && d_addr == d2_addr);   // a load next to a store of its word reads the old word
    wire p2_is3   = acc_is3(k1, first3, n2, n3);                          // port 2 carries the access after the one on port 1
    wire [4:0] p2_w4 = p2_is3 ? k1 - i3a : k1 - i2a;
    wire [2:0] p2_w  = p2_w4[2:0];
    function [31:0] accw; input [4:0] j, ka, kb; input dt; input [31:0] r1, r2;
                          input [511:0] sv; begin   // word of access j (the 16 kept words as one vector)
        accw = (j == ka) ? r1 : (dt && j == kb) ? r2 : (j < 5'd16) ? sv[32 * j +: 32] : 32'd0;
    end endfunction
    wire [31:0] ext_word2 = accw(i2a,         k0, k1, dual_try, d_rdata, d2_rdata, svv);
    wire [31:0] ext_word3 = accw(i3a,         k0, k1, dual_try, d_rdata, d2_rdata, svv);
    wire [31:0] ext_ldd2b = accw(i2a + 5'd1, k0, k1, dual_try, d_rdata, d2_rdata, svv);
    wire [31:0] ext_ldd3b = accw(i3a + 5'd1, k0, k1, dual_try, d_rdata, d2_rdata, svv);
    wire [31:0] ext_q2c   = accw(i2a + 5'd2, k0, k1, dual_try, d_rdata, d2_rdata, svv);
    wire [31:0] ext_q3c   = accw(i3a + 5'd2, k0, k1, dual_try, d_rdata, d2_rdata, svv);
    wire [31:0] ext_q2d   = accw(i2a + 5'd3, k0, k1, dual_try, d_rdata, d2_rdata, svv);
    wire [31:0] ext_q3d   = accw(i3a + 5'd3, k0, k1, dual_try, d_rdata, d2_rdata, svv);
    wire [31:0] ldd3_w0 = EXT_DMEM ? ext_word3 : dmem[ldd_wa3];
    wire [31:0] ldd3_w1 = EXT_DMEM ? ext_ldd3b : dmem[ldd_wa3 + 1'b1];
    wire [31:0] ldd2_w0 = EXT_DMEM ? ext_word2 : dmem[ldd_wa2];
    wire [31:0] ldd2_w1 = EXT_DMEM ? ext_ldd2b : dmem[ldd_wa2 + 1'b1];
    // LQ-02 (bare: the DMEM_AW-bit word index, as LDD-02 and IS8-07)
    wire [31:0] ldq3_w0 = EXT_DMEM ? ext_word3 : dmem[ldq_wa3];
    wire [31:0] ldq3_w1 = EXT_DMEM ? ext_ldd3b : dmem[ldq_wa3 + 2'd1];
    wire [31:0] ldq3_w2 = EXT_DMEM ? ext_q3c   : dmem[ldq_wa3 + 2'd2];
    wire [31:0] ldq3_w3 = EXT_DMEM ? ext_q3d   : dmem[ldq_wa3 + 2'd3];
    wire [31:0] ldq2_w0 = EXT_DMEM ? ext_word2 : dmem[ldq_wa2];
    wire [31:0] ldq2_w1 = EXT_DMEM ? ext_ldd2b : dmem[ldq_wa2 + 2'd1];
    wire [31:0] ldq2_w2 = EXT_DMEM ? ext_q2c   : dmem[ldq_wa2 + 2'd2];
    wire [31:0] ldq2_w3 = EXT_DMEM ? ext_q2d   : dmem[ldq_wa2 + 2'd3];
    // LO-02 (bare: the DMEM_AW-bit word index, as LQ-02)
    wire [31:0] ldo3_w0 = EXT_DMEM ? accw(i3a + 5'd0, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa3 + 3'd0];
    wire [31:0] ldo3_w1 = EXT_DMEM ? accw(i3a + 5'd1, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa3 + 3'd1];
    wire [31:0] ldo3_w2 = EXT_DMEM ? accw(i3a + 5'd2, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa3 + 3'd2];
    wire [31:0] ldo3_w3 = EXT_DMEM ? accw(i3a + 5'd3, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa3 + 3'd3];
    wire [31:0] ldo3_w4 = EXT_DMEM ? accw(i3a + 5'd4, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa3 + 3'd4];
    wire [31:0] ldo3_w5 = EXT_DMEM ? accw(i3a + 5'd5, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa3 + 3'd5];
    wire [31:0] ldo3_w6 = EXT_DMEM ? accw(i3a + 5'd6, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa3 + 3'd6];
    wire [31:0] ldo3_w7 = EXT_DMEM ? accw(i3a + 5'd7, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa3 + 3'd7];
    wire [31:0] ldo2_w0 = EXT_DMEM ? accw(i2a + 5'd0, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa2 + 3'd0];
    wire [31:0] ldo2_w1 = EXT_DMEM ? accw(i2a + 5'd1, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa2 + 3'd1];
    wire [31:0] ldo2_w2 = EXT_DMEM ? accw(i2a + 5'd2, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa2 + 3'd2];
    wire [31:0] ldo2_w3 = EXT_DMEM ? accw(i2a + 5'd3, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa2 + 3'd3];
    wire [31:0] ldo2_w4 = EXT_DMEM ? accw(i2a + 5'd4, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa2 + 3'd4];
    wire [31:0] ldo2_w5 = EXT_DMEM ? accw(i2a + 5'd5, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa2 + 3'd5];
    wire [31:0] ldo2_w6 = EXT_DMEM ? accw(i2a + 5'd6, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa2 + 3'd6];
    wire [31:0] ldo2_w7 = EXT_DMEM ? accw(i2a + 5'd7, k0, k1, dual_try, d_rdata, d2_rdata, svv) : dmem[ldo_wa2 + 3'd7];
    wire [31:0] acc_a2 = ldo2 ? ldo_ea2 : (ldq2 || stq2) ? ldq_ea2 : ldd2 ? ldd_ea2 : mem_ea2;   // the address of each slot's access (word 0)
    wire [31:0] acc_a3 = ldo3 ? ldo_ea3 : (ldq3 || stq3) ? ldq_ea3 : ldd3 ? ldd_ea3 : mem_ea;
    wire [31:0] base_word2 = piu_hit2 ? piu_rdata2 : EXT_DMEM ? ext_word2 : dmem[dmem_word_addr2];
    // ST-06 (bare): a slot-2 / 3 store of a word an sto of the packet stores merges into the sto's word (slot order)
    wire [32:0] sfw2 = stfw(dmem_word_addr2, sto_wa0, sto_wa1, sto_ok0, sto_ok1, std0, std1);
    wire [32:0] sfw3 = stfw(dmem_word_addr,  sto_wa0, sto_wa1, sto_ok0, sto_ok1, std0, std1);
    assign dmem_word2 = (sfw2[32] && mem2_is_store && !EXT_DMEM) ? sfw2[31:0] : base_word2;
    // bare (or the PIU window) only: a slot-3 store merges into slot 2's stored word; in EXT mode the port already returns it
    assign dmem_word3 = (same_word && mem2_is_store && mem_is_store && (piu_hit || !EXT_DMEM)) ? mem_store2 : (sfw3[32] && mem_is_store && !EXT_DMEM) ? sfw3[31:0] : dmem_word;

    // ---- control unit (slot 0) ----
    wire [PC_W-1:0] c_pc_goto; wire [31:0] c_link; wire c_taken, c_wlink, c_xnop, c_rfi, c_v;
    wire [11:0] c_xnop_n;
    // BR/BRF read rb = syl[4:2]. With syl[17] set (brn/brfn,
    // reviews/contracts/brnew.md) the branch takes the value that slot 1..3
    // of this packet writes to that BR (slot 3 last, as in the writeback).
    function brw_hit; input [6:0] op; input [1:0] imt; input [31:0] syl; input [2:0] b; begin
        if (op == `ALU_MTB || is_addcg_divs(op))       brw_hit = (syl[4:2] == b);
        else if (is_brimm(op, imt))                    brw_hit = (syl[19:17] == b);
        else if (is_cmp(op) && syl[22:17] == 6'd0)     brw_hit = (syl[4:2] == b);
        else                                           brw_hit = 1'b0;
    end endfunction
    function brw_val; input [6:0] op; input [31:0] r; input c; begin
        brw_val = (op == `ALU_MTB || is_addcg_divs(op)) ? c : r[0];
    end endfunction
    wire [2:0] c_bi = syl0[4:2];
    wire c_new = syl0[17] && (op0 == `CTRL_BR || op0 == `CTRL_BRF);
    // r29 (IS8-05): slot 7 .. 1, the highest slot last (as the writeback); MEM ops of slots 2-3 write no BR
    wire c_br_in = !c_new ? br[c_bi] :
                   brw_hit(op7, imt7, syl7, c_bi) ? brw_val(op7, alu7_r, alu7_c) :
                   brw_hit(op6, imt6, syl6, c_bi) ? brw_val(op6, alu6_r, alu6_c) :
                   brw_hit(op5, imt5, syl5, c_bi) ? brw_val(op5, alu5_r, alu5_c) :
                   brw_hit(op4, imt4, syl4, c_bi) ? brw_val(op4, alu4_r, alu4_c) :
                   brw_hit(op3, imt3, syl3, c_bi) && op3[6:4] != 3'b001 ? brw_val(op3, alu3_r, alu3_c) :
                   brw_hit(op2, imt2, syl2, c_bi) && op2[6:4] != 3'b001 ? brw_val(op2, alu2_r, alu2_c) :
                   brw_hit(op1, imt1, syl1, c_bi) ? brw_val(op1, alu1_r, alu1_c) : br[c_bi];
    // The link register is implicit ($l0.0 = GR63), as in VEX: syl[16:5] is
    // the offset of return/rfi (SP + offset), so it cannot also name a GR.
    ctrl_unit #(.PC_W(PC_W)) u_ctrl(.opcode(op0),.pc(pc),.lr(gr[63]),.sp(gr[1]),.offset(off0),.br(c_br_in),
                     .pc_goto(c_pc_goto),.link_val(c_link),.taken(c_taken),.writes_link(c_wlink),
                     .is_xnop(c_xnop),.xnop_n(c_xnop_n),.is_rfi(c_rfi),.out_valid(c_v));

    wire slot0_is_ctrl = (op0[6:4] == 3'b010);
    wire slot0_is_stop = (op0 == `OP_STOP);

    // ---- second branch unit (slot 1), reviews/contracts/mwbr.md MW-01..04 (round r24, BUG-103) ----
    // Only br/brf/brn/brfn/goto act in slot 1; the slot-1 branch counts only when slot 0 does not change the PC
    // (taken branch, goto, call, return, rfi) and is no xnop (MW-02, program order). brn/brfn in slot 1 take the BR
    // that slot 0, 2 or 3 of this packet writes (slot 3 last, MW-03). A control op in slot 1 writes nothing (MW-04).
    wire slot1_is_ctrl = (op1[6:4] == 3'b010);
    wire slot1_is_br   = (op1 == `CTRL_BR || op1 == `CTRL_BRF || op1 == `CTRL_GOTO);
    // MW-01/04: STOP (0x1f, not class 010) in slot 1 is inert too (Codex R48 F1, BUG-257)
    wire slot1_inert   = slot1_is_ctrl || (op1 == `OP_STOP);
    wire [2:0] c1_bi   = syl1[4:2];
    wire c1_new = syl1[17] && (op1 == `CTRL_BR || op1 == `CTRL_BRF);
    wire c1_br_in = !c1_new ? br[c1_bi] :
                    brw_hit(op7, imt7, syl7, c1_bi) ? brw_val(op7, alu7_r, alu7_c) :
                    brw_hit(op6, imt6, syl6, c1_bi) ? brw_val(op6, alu6_r, alu6_c) :
                    brw_hit(op5, imt5, syl5, c1_bi) ? brw_val(op5, alu5_r, alu5_c) :
                    brw_hit(op4, imt4, syl4, c1_bi) ? brw_val(op4, alu4_r, alu4_c) :
                    brw_hit(op3, imt3, syl3, c1_bi) && op3[6:4] != 3'b001 ? brw_val(op3, alu3_r, alu3_c) :
                    brw_hit(op2, imt2, syl2, c1_bi) && op2[6:4] != 3'b001 ? brw_val(op2, alu2_r, alu2_c) :
                    brw_hit(op0, imt0, syl0, c1_bi) && !slot0_is_ctrl ? brw_val(op0, alu0_r, alu0_c) : br[c1_bi];
    wire c1_cond  = (op1 == `CTRL_GOTO) ? 1'b1 : (op1 == `CTRL_BR) ? c1_br_in : ~c1_br_in;
    wire slot0_redirect = slot0_is_ctrl && (c_taken || c_xnop);
    wire c1_taken = slot1_is_br && c1_cond && !slot0_redirect;
    wire [PC_W-1:0] c1_target = syl1[5+PC_W-1:5];

    // ---- hardware loop (slot 0), reviews/contracts/hwloop.md (round r34 K4a) ----
    // HL-01: `loop $rC, END` (0x2C) loads LC = GR[syl[22:17]], LS = PC + 1, LE = syl[16:5] at its commit; HL-02: the packet
    // at LE with LC > 1 decrements LC and the next PC is LS (LC <= 1: it falls through and LC stays, "no loop"); HL-03: a
    // taken redirect of slot 0 or 1 clears LC; HL-08: a LOOP while a loop is active replaces it; HL-09: only a commit
    reg  [31:0]     lp_c;
    reg  [PC_W-1:0] lp_s, lp_e;
    wire lp_op    = op0 == `CTRL_LOOP;
    wire lp_redir = c_taken || c1_taken;
    wire lp_at    = pc == lp_e && !lp_op && !lp_redir;
    wire lp_back  = lp_at && lp_c > 32'd1;
    wire [PC_W-1:0] pc_seq = lp_back ? lp_s : pc + 1'b1;   // the next PC of a packet that does not redirect

    // ---- per-slot GR result select (ALU vs MUL) ----
    // r29 (IS8-01): slots 1-3 have only the ALU (and MEM in 2-3); MUL / SIMD16 in 4-7, FPU in 4-5
    wire [31:0] res1 = alu1_r;
    wire [31:0] res2 = alu2_r;
    wire [31:0] res4 = is_fpu(op4) ? fpu4_r : is_sq(op4) ? sq4_r : is_simd(op4) ? sm4_r : is_mul(op4) ? mul4_r : alu4_r;
    wire [31:0] res5 = is_fpu(op5) ? fpu5_r : is_sq(op5) ? sq5_r : is_simd(op5) ? sm5_r : is_mul(op5) ? mul5_r : alu5_r;
    wire [31:0] res6 = is_sq(op6) ? sq6_r : is_simd(op6) ? sm6_r : is_mul(op6) ? mul6_r : alu6_r;
    wire [31:0] res7 = is_sq(op7) ? sq7_r : is_simd(op7) ? sm7_r : is_mul(op7) ? mul7_r : alu7_r;
    wire        slot2_is_mem = (op2[6:4] == 3'b001);      // r28 (MEM2-01): the slot-2 memory unit owns the 001xxxx range
    // BUG-320 (r27, review rule RR-03): the slot's unit must decode the op, as slot 0 does (alu0_v): an undefined
    // opcode writes nothing (it wrote the unit's 0 result before r27); r29: a MUL / SIMD / FPU op outside its slots is
    // undefined there (the ALU does not decode it)
    wire        val1 = alu1_v;
    wire        val2 = slot2_is_mem ? 1'b0 : alu2_v;
    // r31 FP-13: an FPU op writes through its pending write (next edge), never at its own commit
    wire        val4 = is_fpu(op4) ? 1'b0 : is_sq(op4) ? sq_ok(op4, imt4, r1a4, r2a4, syl4[4:2]) : is_simd(op4) ? sm4_v : is_mul(op4) ? mul4_v : alu4_v;
    wire        val5 = is_fpu(op5) ? 1'b0 : is_sq(op5) ? sq_ok(op5, imt5, r1a5, r2a5, syl5[4:2]) : is_simd(op5) ? sm5_v : is_mul(op5) ? mul5_v : alu5_v;
    wire        val6 = is_fpu(op6) ? 1'b0 : is_sq(op6) ? sq_ok(op6, imt6, r1a6, r2a6, syl6[4:2]) : is_simd(op6) ? sm6_v : is_mul(op6) ? mul6_v : alu6_v;
    wire        val7 = is_fpu(op7) ? 1'b0 : is_sq(op7) ? sq_ok(op7, imt7, r1a7, r2a7, syl7[4:2]) : is_simd(op7) ? sm7_v : is_mul(op7) ? mul7_v : alu7_v;
    // r31 FP-17 (Codex batch 2 F6): a GR write of slot k at this packet's commit (non-FP: val is 0 for FP ops); a pending
    // FP write of a lower slot to the same GR is dropped, so the highest slot of the packet wins (IS8-03)
    wire        gw5 = dst5 != 6'd0 && op5 != `ALU_MTB && !bi5 && ((op5 != `OP_NOP && val5) || is_addcg_divs(op5));
    wire        gw6 = dst6 != 6'd0 && op6 != `ALU_MTB && !bi6 && ((op6 != `OP_NOP && val6) || is_addcg_divs(op6));
    wire        gw7 = dst7 != 6'd0 && op7 != `ALU_MTB && !bi7 && ((op7 != `OP_NOP && val7) || is_addcg_divs(op7));

    // ---- external data port / miss stall ----
    assign i_req   = EXT_IMEM && running && !done && stall_cnt == 0;
    assign i_addr  = pc;
    wire   fstall  = i_req && !i_ready;          // packet not fetched yet
    // FP-12 (r27, user decision after the fmax A/B): a packet with an FP op in slot 1 or 2 is held for one cycle
    // (fp_wait: stage 1 of the FPU fills its register; nothing commits, no memory access is presented), then issues
    // with fp_ph = 1 (stage 2 result written back). Its operands cannot change while it is held (no commit).
    // r31 FP-13 / FP-14: one pending FP write per slot 4-7 (valid, destination); the next packet waits one cycle when
    // any of its register fields names a pending destination (slots 2-7 by pair: ldq and the 4-lane ops read / write
    // register pairs; a slot-0 control op also reads / writes GR1 (SP) and GR63 (LR)); FPSTALL counts that cycle
    reg        fpp_v4, fpp_v5, fpp_v6, fpp_v7;
    reg        fpp_h4, fpp_h5, fpp_h6, fpp_h7;   // r32 FP-21: the high half rD + 1 of a pending pair result
    reg        fpp_x4, fpp_x5, fpp_x6, fpp_x7;   // r32: the pending result is the FP family's (fpx.v)
    reg  [5:0] fpp_d4, fpp_d5, fpp_d6, fpp_d7;
    // pair: the slot may hold a pair op (ldq in slots 2-3, a 4-lane op in slots 4-7); a field matches by pair only when
    // the syllable is that op (r31: other ops by exact field, so an FP result in r9 does not hold a reader of r8)
    // FP-19: the defined forms of the FP family (imm type 01 sub-ops 0..7, imm type 11 sub-ops 4..6)
    function fpx_def; input [1:0] imt; input [2:0] sub; begin
        fpx_def = imt == 2'b01 || (imt == 2'b11 && sub >= 3'd4 && sub <= 3'd6); end endfunction
    function fhit; input [5:0] d; input [31:0] s; input pair; reg lq, sq, fp, qd, od, im, co, ap, lo; begin
        // Codex R59-02 / R60-01 (FP-14): every field matches by its own width: a pair field by pair, a quad field by quad, a
        // scalar field exactly (the rD of dot4 / dot8 / scalar fmadd, the base of ldq / ldo); an undefined 0x0F form exactly
        lq = pair && (s[31:25] == `MEM_LDQ || s[31:25] == `MEM_STQ);   // LQ-01 / SQS-01: pairs [22:18] / [10:6], base [16:11]
        sq = pair && s[31:25] == `SQ_SIMD4 && s[24:23] == 2'b00;      // SQ-01: rD [22:17], pairs [16:12] / [10:6]
        fp = pair && s[31:25] == `SQ_SIMD4 && fpx_def(s[24:23], s[4:2]) && fpx_pair(s[24:23], s[4:2]);   // FP-20: 3 pairs
        // r32 SD-05: a dot8 (0x0F imm type 10) writes the scalar rD [22:17], reads the quads [16:13] / [10:7]
        qd = pair && s[31:25] == `SQ_SIMD4 && s[24:23] == 2'b10;
        od = pair && s[31:25] == `MEM_LDO;        // r32 LO-05: an ldo writes the quads [22:19] / [10:7], reads base [16:11]
        // r33 K2 (BUG-436): an immediate or offset field names no register: the ALU / MUL / slct short-immediate and BRIMM
        // forms (imm type 01, and 11 of a BRIMM compare; immediate syl[10:2]; not 0x0F, whose imm type selects the op), the plain loads, stores
        // and pft (offset syl[10:2]) compare rD / rA only; the control ops goto .. rfi (offset syl[16:5]) rD only (the
        // implicit SP / LR reads of a slot-0 control op are the c0 term of fdep)
        // (imm type 11 is an immediate only for a BRIMM compare: op2sel gives every other imm type 11 op its register,
        // r33 K3a pfuzz v13 seed 42: xor /*imt=3*/ of a pending fadd result)
        im = ((s[31] || s[31:29] == 3'b011 || (s[31:28] == 4'b0000 && s[31:25] != `SQ_SIMD4)) &&
              (s[24:23] == `SHORT_IMM || is_brimm(s[31:25], s[24:23]))) ||
             (s[31:25] >= `MEM_LDW && s[31:25] <= `MEM_PFT);
        co = s[31:25] >= `CTRL_GOTO && s[31:25] <= `CTRL_RFI;
        lo = s[31:25] == `CTRL_LOOP;   // r34 hwloop.md HL-01: a loop reads rC [22:17]; syl[16:5] is END, no register
        ap = s[31:25] == `ALU_ASRPK && s[24:23] == `SHORT_IMM;   // r33 K3a AP-05: asrpk reads the pair rA, rA + 1 (every slot);
        // r33 K3b PK-01: imm type 00 (the packed-16 family) reads rA [16:11] and rB [10:5] exactly (the default term)
        fhit = od ? (s[22:19] == d[5:2] || s[16:11] == d || s[10:7] == d[5:2])
             : qd ? (s[22:17] == d || s[16:13] == d[5:2] || s[10:7] == d[5:2])
             : lq ? (s[22:18] == d[5:1] || s[16:11] == d || s[10:6] == d[5:1])
             : sq ? (s[22:17] == d || s[16:12] == d[5:1] || s[10:6] == d[5:1])
             : fp ? (s[22:18] == d[5:1] || s[16:12] == d[5:1] || s[10:6] == d[5:1])
             : ap ? (s[22:17] == d || s[16:12] == d[5:1])
             : co ? (s[22:17] == d)
             : lo ? (s[22:17] == d)
             : im ? (s[22:17] == d || s[16:11] == d)
                  : (s[22:17] == d || s[16:11] == d || s[10:5] == d);
        // r36 sto.md ST-09: an sto of slot 0 / 1 (pair = 0) reads the quads [22:19] / [10:7] and the base [16:11]
        // r36 cpair.md CP-05: a pair op names three pairs (every slot)
        if (cp_ok(s)) fhit = (s[22:18] == d[5:1] || s[16:12] == d[5:1] || s[10:6] == d[5:1]);
        if (!pair && STO != 0 && s[31:25] == `MEM_STO) fhit = (s[22:19] == d[5:2] || s[16:11] == d || s[10:7] == d[5:2]); end endfunction
    // every signal the match reads is an argument (a continuous assignment re-evaluates on its operands only)
    function fdep; input [5:0] d; input [255:0] pk; input c0; begin
        fdep = fhit(d, pk[31:0], 1'b0) || fhit(d, pk[63:32], 1'b0) || fhit(d, pk[95:64], 1'b1) || fhit(d, pk[127:96], 1'b1) ||
               fhit(d, pk[159:128], 1'b1) || fhit(d, pk[191:160], 1'b1) || fhit(d, pk[223:192], 1'b1) ||
               fhit(d, pk[255:224], 1'b1) || (c0 && (d == 6'd1 || d == 6'd63)); end endfunction
    wire   fp_dep  = (fpp_v4 && fdep(fpp_d4, packet, slot0_is_ctrl)) || (fpp_v5 && fdep(fpp_d5, packet, slot0_is_ctrl)) ||
                     (fpp_v6 && fdep(fpp_d6, packet, slot0_is_ctrl)) || (fpp_v7 && fdep(fpp_d7, packet, slot0_is_ctrl)) ||
                     // r32 FP-21: a pending high half (rD + 1 of a pair result) interlocks its readers too
                     (fpp_h4 && fdep({fpp_d4[5:1], 1'b1}, packet, slot0_is_ctrl)) || (fpp_h5 && fdep({fpp_d5[5:1], 1'b1}, packet, slot0_is_ctrl)) ||
                     (fpp_h6 && fdep({fpp_d6[5:1], 1'b1}, packet, slot0_is_ctrl)) || (fpp_h7 && fdep({fpp_d7[5:1], 1'b1}, packet, slot0_is_ctrl));
    assign fp_wait = running && !done && stall_cnt == 0 && !fstall && !slot0_is_stop && fp_dep;
    wire issue   = running && !done && stall_cnt == 0 && !fstall && !slot0_is_stop && !fp_wait;
    wire mem_acc = mem3_acc;
    assign d_req   = issue && (q0 < ntot);
    assign d_we    = curs ? 1'b1 : cur3 ? (mem_is_store || stq3) : (mem2_is_store || stq2);
    assign d_addr  = curs ? st_addr : {(cur3 ? acc_a3[31:2] : acc_a2[31:2]) + {27'b0, cur_w}, 2'b00};
    assign d_wdata = curs ? st_wdata : cur3 ? (stq3 ? stqw(cur_w[1:0], sq3a0, sq3a1, sq3b0, sq3b1) : mem_store)
                          : (stq2 ? stqw(cur_w[1:0], sq2a0, sq2a1, sq2b0, sq2b1) : mem_store2);
    assign d_word  = curs ? 1'b1 : cur3 ? ((op3 == `MEM_LDW) || (op3 == `MEM_STW) || stq3) : ((op2 == `MEM_LDW) || (op2 == `MEM_STW) || stq2);
    wire   dstall  = d_req && !d_ready;
    // MEM2-04 / MEM2-05: the first of two external accesses completed: hold the packet one cycle (MEMSEQ)
    assign d2_req   = issue && dual_try;
    assign d2_we    = p2s ? 1'b1 : p2_is3 ? (mem_is_store || stq3) : (mem2_is_store || stq2);
    assign d2_addr  = p2s ? st2_addr : {(p2_is3 ? acc_a3[31:2] : acc_a2[31:2]) + {27'b0, p2_w}, 2'b00};
    assign d2_wdata = p2s ? st2_wdata : p2_is3 ? (stq3 ? stqw(p2_w[1:0], sq3a0, sq3a1, sq3b0, sq3b1) : mem_store)
                             : (stq2 ? stqw(p2_w[1:0], sq2a0, sq2a1, sq2b0, sq2b1) : mem_store2);
    wire   dual_ok = dual_try && d2_hit;
    wire [4:0] seq_step = dual_ok ? 5'd2 : 5'd1;
    wire   memseq  = d_req && d_ready && (q0 + {1'b0, seq_step} < ntot);

    // ---- performance indicator unit ----
    wire   active  = running && !done;
    assign commit  = issue && !dstall && !memseq;
    // hwloop.md HL-09: the loop state changes only at a commit (a held LOOP or END packet changes nothing)
    always @(posedge clk) begin
        if (reset) begin
            lp_c <= 32'd0; lp_s <= {PC_W{1'b0}}; lp_e <= {PC_W{1'b0}};
        end else if (commit) begin
            if (lp_op) begin
                lp_c <= gr[dst0]; lp_s <= pc + 1'b1; lp_e <= off0[PC_W-1:0];   // HL-01 / HL-08
            end else if (lp_redir) lp_c <= 32'd0;                               // HL-03
            else if (lp_back) lp_c <= lp_c - 32'd1;                            // HL-02
        end
    end
    rvex_piu u_piu(.clk(clk), .reset(reset),
        .active(active), .commit(commit), .xnop_c(active && stall_cnt != 0), .fpstall_c(fp_wait),
        .istall_c(active && stall_cnt == 0 && fstall), .dstall_c(dstall),
        .semstall_c(curs ? 1'b0 : cur3 ? &acc_a3[DMEM_AW-1:8] : &acc_a2[DMEM_AW-1:8]), .memseq_c(memseq),
        .opv({op7, op6, op5, op4, op3, op2, op1, op0}),
        .ctrl0(slot0_is_ctrl), .taken0(slot0_is_ctrl && c_taken && !c_xnop),
        .ctrl1(slot1_is_ctrl), .taken1(c1_taken),   // mwbr.md MW-05
        .hwl(lp_back),                               // r34 hwloop.md HL-06 / piu.md PIU-24: a loop-back (counted at commit)
        // r29 (IS8-06): the MUL / SIMD slots 4-7 and the FPU slots 4-5
        .mulv({is_mul(op7), is_mul(op6), is_mul(op5), is_mul(op4)}),
        .fpv({is_fpu(op7) || fx7, is_fpu(op6) || fx6, is_fpu(op5) || fx5, is_fpu(op4) || fx4}),   // PIU-20 / r32 PIU-22 FPOP
        // r32 fpu.md FP-22: FLOPs per slot (1 scalar FPU op, 2 FMA / pair op, 4 fmadd2 / fmsub2)
        .fpw({fx7 ? fpx_w(imt7, syl7[4:2]) : {2'b0, is_fpu(op7)}, fx6 ? fpx_w(imt6, syl6[4:2]) : {2'b0, is_fpu(op6)},
              fx5 ? fpx_w(imt5, syl5[4:2]) : {2'b0, is_fpu(op5)}, fx4 ? fpx_w(imt4, syl4[4:2]) : {2'b0, is_fpu(op4)}}),
        // simd16.md SM-06: MUL16 and MULPKT (r28); simd4.md SQ-07 (r30): a 4-lane op is one MUL16 op, one with an odd
        // pair field or imm type != 00 is undefined (writes nothing) and counts as an ALU op like codes 12..15
        .smv({is_simd(op7) || sq_ok(op7, imt7, r1a7, r2a7, syl7[4:2]), is_simd(op6) || sq_ok(op6, imt6, r1a6, r2a6, syl6[4:2]),
              is_simd(op5) || sq_ok(op5, imt5, r1a5, r2a5, syl5[4:2]), is_simd(op4) || sq_ok(op4, imt4, r1a4, r2a4, syl4[4:2])}),
        .ld3((mem_acc && mem_is_load) || ldd3 || ldq3 || ldo3), .st3((mem_acc && mem_is_store) || stq3),   // LDD-07 / LQ-07 / LO-07: an ldd / ldq / ldo is one LD
        .ld2((mem2_acc && mem2_is_load) || ldd2 || ldq2 || ldo2), .st2((mem2_acc && mem2_is_store) || stq2),   // MEM2-05 (r28)
        .st01({sto1, sto0}),   // sto.md ST-08: an sto is one ST op of 32 bytes; MISALIGN as SQS-03
        .misal01({sto1 && !sto_io1 && sto_mis1, sto0 && !sto_io0 && sto_mis0}),
        // PIU-18: a test-and-set ldw on hw_sem (system only: EXT_DMEM) that found the lock taken
        // window decoded like rvex_system (d_addr[AW-1:8] all ones; Codex R20 C-1: [15:8] was wrong for AW != 16)
        .semfail3(EXT_DMEM && op3 == `MEM_LDW && &mem_ea[DMEM_AW-1:8] && dmem_word3[0]),
        .semfail2(EXT_DMEM && op2 == `MEM_LDW && &mem_ea2[DMEM_AW-1:8] && dmem_word2[0]),
        // PIU-19 (misalign.md MA-03, r21 BUG-182): a committed slot-3 access that is not naturally aligned
        .misal3((mem_acc && mem_misal) || (ldd3 && !ldd_io3 && ldd_mis3) || (ldq3 && !ldq_io3 && ldq_mis3) || (ldo3 && !ldo_io3 && ldo_mis3) || (stq3 && !ldq_io3 && ldq_mis3)),   // LDD-03 / LQ-03 / LO-03 / SQS-03
        .misal2((mem2_acc && mem2_misal) || (ldd2 && !ldd_io2 && ldd_mis2) || (ldq2 && !ldq_io2 && ldq_mis2) || (ldo2 && !ldo_io2 && ldo_mis2) || (stq2 && !ldq_io2 && ldq_mis2)),
        .addr(mem_ea[7:2]), .rdata(piu_rdata),
        .we(commit && piu_hit && mem_is_store), .wdata(mem_store),
        .addr2(mem_ea2[7:2]), .rdata2(piu_rdata2), .we2(commit && piu_hit2 && mem2_is_store), .wdata2(mem_store2));

    // ================= sequential execution =================
    always @(posedge clk) begin
        if (reset) begin
            pc <= {PC_W{1'b0}}; stall_cnt <= 12'd0; running <= 1'b0; done <= 1'b0; cycles <= 32'd0;
            stall_cycles <= 32'd0; istall_cycles <= 32'd0; seq_k <= 5'd0;
            fpp_v4 <= 1'b0; fpp_v5 <= 1'b0; fpp_v6 <= 1'b0; fpp_v7 <= 1'b0;
            fpp_h4 <= 1'b0; fpp_h5 <= 1'b0; fpp_h6 <= 1'b0; fpp_h7 <= 1'b0;
            fpp_x4 <= 1'b0; fpp_x5 <= 1'b0; fpp_x6 <= 1'b0; fpp_x7 <= 1'b0;
            sv0 <= 32'd0; sv1 <= 32'd0; sv2 <= 32'd0; sv3 <= 32'd0; sv4 <= 32'd0; sv5 <= 32'd0; sv6 <= 32'd0;
            sv7 <= 32'd0; sv8 <= 32'd0; sv9 <= 32'd0; sv10 <= 32'd0; sv11 <= 32'd0; sv12 <= 32'd0; sv13 <= 32'd0; sv14 <= 32'd0; sv15 <= 32'd0;
            for (i=0;i<64;i=i+1) gr[i] <= 32'd0;
            for (i=0;i<8;i=i+1)  br[i] <= 1'b0;
        end else begin
            if (start) running <= 1'b1;
            if (running && !done) begin
                cycles <= cycles + 1;
                // r31 FP-13: the pending FP writes land at this edge whatever the packet does (a stall included);
                // the commit branch below sets the next ones (nonblocking: its assignments win)
                // r32: slot order, low half before high half, so the highest slot's write is the last one (FP-17)
                if (fpp_v4) gr[fpp_d4] <= fpp_x4 ? fpx4_l : fpu4_r;
                if (fpp_h4) gr[{fpp_d4[5:1], 1'b1}] <= fpx4_h;
                if (fpp_v5) gr[fpp_d5] <= fpp_x5 ? fpx5_l : fpu5_r;
                if (fpp_h5) gr[{fpp_d5[5:1], 1'b1}] <= fpx5_h;
                if (fpp_v6) gr[fpp_d6] <= fpp_x6 ? fpx6_l : fpu6_r;
                if (fpp_h6) gr[{fpp_d6[5:1], 1'b1}] <= fpx6_h;
                if (fpp_v7) gr[fpp_d7] <= fpp_x7 ? fpx7_l : fpu7_r;
                if (fpp_h7) gr[{fpp_d7[5:1], 1'b1}] <= fpx7_h;
                fpp_v4 <= 1'b0; fpp_v5 <= 1'b0; fpp_v6 <= 1'b0; fpp_v7 <= 1'b0;
                fpp_h4 <= 1'b0; fpp_h5 <= 1'b0; fpp_h6 <= 1'b0; fpp_h7 <= 1'b0;
                if (stall_cnt != 0) begin
                    stall_cnt <= stall_cnt - 1;         // XNOP bubble
                end else if (fstall) begin
                    istall_cycles <= istall_cycles + 1;  // I-cache miss: no packet yet
                end else if (dstall) begin
                    stall_cycles <= stall_cycles + 1;    // D-cache miss: hold the packet
                end else if (memseq) begin
                    seq_k <= seq_k + seq_step;        // MEM2-04 / LDD-06 / LQ-06 / LO-06: keep the words done
                    if (!curs) case (k0) 5'd0: sv0 <= d_rdata; 5'd1: sv1 <= d_rdata; 5'd2: sv2 <= d_rdata; 5'd3: sv3 <= d_rdata; 5'd4: sv4 <= d_rdata; 5'd5: sv5 <= d_rdata; 5'd6: sv6 <= d_rdata; 5'd7: sv7 <= d_rdata; 5'd8: sv8 <= d_rdata; 5'd9: sv9 <= d_rdata; 5'd10: sv10 <= d_rdata; 5'd11: sv11 <= d_rdata; 5'd12: sv12 <= d_rdata; 5'd13: sv13 <= d_rdata; 5'd14: sv14 <= d_rdata; default: sv15 <= d_rdata; endcase   // ST-07: indices of the slot-2 / 3 accesses
                    if (dual_ok && !p2s) case (k1) 5'd0: sv0 <= d2_rdata; 5'd1: sv1 <= d2_rdata; 5'd2: sv2 <= d2_rdata; 5'd3: sv3 <= d2_rdata; 5'd4: sv4 <= d2_rdata; 5'd5: sv5 <= d2_rdata; 5'd6: sv6 <= d2_rdata; 5'd7: sv7 <= d2_rdata; 5'd8: sv8 <= d2_rdata; 5'd9: sv9 <= d2_rdata; 5'd10: sv10 <= d2_rdata; 5'd11: sv11 <= d2_rdata; 5'd12: sv12 <= d2_rdata; 5'd13: sv13 <= d2_rdata; 5'd14: sv14 <= d2_rdata; default: sv15 <= d2_rdata; endcase
                end else if (fp_wait) begin
                    // FP-14: the pending FP writes land this cycle; the packet issues in the next one
                end else if (slot0_is_stop) begin
                    done <= 1'b1;                        // STOP
                end else begin
                    //--------------- writeback slot 0 ---------------
                    if (slot0_is_ctrl) begin
                        if (c_wlink && dst0 != 6'd0) gr[dst0] <= c_link;   // CALL/RETURN link
                    end else if (op0 == `ALU_MTB) begin
                        br[dbr0] <= alu0_c;
                    end else if (bi0) begin
                        br[syl0[19:17]] <= alu0_r[0];
                    end else if (is_addcg_divs(op0)) begin
                        if (dst0 != 6'd0) gr[dst0] <= alu0_r; br[dbr0] <= alu0_c;
                    end else if (is_cmp(op0) && dst0 == 6'd0) begin
                        br[dbr0] <= alu0_r[0];
                    end else if (op0 != `OP_NOP && alu0_v && dst0 != 6'd0) begin
                        gr[dst0] <= alu0_r;
                    end
                    if (cp0) begin gr[dst0] <= cpl0; gr[{syl0[22:18], 1'b1}] <= cph0; end   // cpair.md CP-02

                    //--------------- writeback slot 1 ---------------
                    if (slot1_inert) begin end              // MW-04: a slot-1 control op or STOP writes no GR / BR
                    else if (op1 == `ALU_MTB) br[dbr1] <= alu1_c;
                    else if (bi1) br[syl1[19:17]] <= alu1_r[0];
                    else if (is_addcg_divs(op1)) begin
                        if (dst1 != 6'd0) gr[dst1] <= alu1_r; br[dbr1] <= alu1_c;
                    end else if (is_cmp(op1) && dst1 == 6'd0) br[dbr1] <= alu1_r[0];
                    else if (op1 != `OP_NOP && val1 && dst1 != 6'd0) gr[dst1] <= res1;
                    if (cp1) begin gr[dst1] <= cpl1; gr[{syl1[22:18], 1'b1}] <= cph1; end   // cpair.md CP-02

                    //--------------- sto.md ST-02 / ST-05: slot 0's sto, then slot 1's (bare; EXT: the write accesses) ---------------
                    if (sto_ok0 && !EXT_DMEM) begin
                        dmem[sto_wa0 + 3'd0] <= std0[32 * 0 +: 32];
                        dmem[sto_wa0 + 3'd1] <= std0[32 * 1 +: 32];
                        dmem[sto_wa0 + 3'd2] <= std0[32 * 2 +: 32];
                        dmem[sto_wa0 + 3'd3] <= std0[32 * 3 +: 32];
                        dmem[sto_wa0 + 3'd4] <= std0[32 * 4 +: 32];
                        dmem[sto_wa0 + 3'd5] <= std0[32 * 5 +: 32];
                        dmem[sto_wa0 + 3'd6] <= std0[32 * 6 +: 32];
                        dmem[sto_wa0 + 3'd7] <= std0[32 * 7 +: 32];
                    end
                    if (sto_ok1 && !EXT_DMEM) begin
                        dmem[sto_wa1 + 3'd0] <= std1[32 * 0 +: 32];
                        dmem[sto_wa1 + 3'd1] <= std1[32 * 1 +: 32];
                        dmem[sto_wa1 + 3'd2] <= std1[32 * 2 +: 32];
                        dmem[sto_wa1 + 3'd3] <= std1[32 * 3 +: 32];
                        dmem[sto_wa1 + 3'd4] <= std1[32 * 4 +: 32];
                        dmem[sto_wa1 + 3'd5] <= std1[32 * 5 +: 32];
                        dmem[sto_wa1 + 3'd6] <= std1[32 * 6 +: 32];
                        dmem[sto_wa1 + 3'd7] <= std1[32 * 7 +: 32];
                    end

                    //--------------- writeback slot 2 ---------------
                    if (slot2_is_mem) begin                 // r28 (MEM2-01): slot-2 memory unit
                        if (ldd2) begin                     // ldd.md LDD-02..04 (dst2 after dst1)
                            if (!ldd_io2 && dst2 != 6'd0) gr[dst2] <= ldd_mis2 ? 32'd0 : ldd2_w0;
                            if (!ldd_io2 && syl2[10:5] != 6'd0) gr[syl2[10:5]] <= ldd_mis2 ? 32'd0 : ldd2_w1;
                        end else if (ldo2) begin            // ldo.md LO-02..04 (quad A, then quad B)
                            if (!ldo_io2 && oa2 != 6'd0) gr[oa2] <= ldo_mis2 ? 32'd0 : ldo2_w0;
                            if (!ldo_io2) gr[oa2 | 6'd1] <= ldo_mis2 ? 32'd0 : ldo2_w1;
                            if (!ldo_io2) gr[oa2 | 6'd2] <= ldo_mis2 ? 32'd0 : ldo2_w2;
                            if (!ldo_io2) gr[oa2 | 6'd3] <= ldo_mis2 ? 32'd0 : ldo2_w3;
                            if (!ldo_io2 && ob2 != 6'd0) gr[ob2] <= ldo_mis2 ? 32'd0 : ldo2_w4;
                            if (!ldo_io2) gr[ob2 | 6'd1] <= ldo_mis2 ? 32'd0 : ldo2_w5;
                            if (!ldo_io2) gr[ob2 | 6'd2] <= ldo_mis2 ? 32'd0 : ldo2_w6;
                            if (!ldo_io2) gr[ob2 | 6'd3] <= ldo_mis2 ? 32'd0 : ldo2_w7;
                        end else if (ldq2) begin            // ldq.md LQ-02..04 (pair A, then pair B)
                            if (!ldq_io2 && qa2 != 6'd0) gr[qa2] <= ldq_mis2 ? 32'd0 : ldq2_w0;
                            if (!ldq_io2) gr[qa2 | 6'd1] <= ldq_mis2 ? 32'd0 : ldq2_w1;
                            if (!ldq_io2 && qb2 != 6'd0) gr[qb2] <= ldq_mis2 ? 32'd0 : ldq2_w2;
                            if (!ldq_io2) gr[qb2 | 6'd1] <= ldq_mis2 ? 32'd0 : ldq2_w3;
                        end else if (stq2) begin            // stq.md SQS-02 (bare; EXT: the four write accesses)
                            if (stq_ok2 && !EXT_DMEM) begin
                                dmem[ldq_wa2] <= sq2a0; dmem[ldq_wa2 + 2'd1] <= sq2a1;
                                dmem[ldq_wa2 + 2'd2] <= sq2b0; dmem[ldq_wa2 + 2'd3] <= sq2b1;
                            end
                        end else if (mem2_is_store && !EXT_DMEM && !piu_hit2) dmem[dmem_word_addr2] <= mem_store2;
                        else if (mem2_is_load && dst2 != 6'd0) gr[dst2] <= mem_load2;
                    end else if (op2 == `ALU_MTB) br[dbr2] <= alu2_c;
                    else if (bi2) br[syl2[19:17]] <= alu2_r[0];
                    else if (is_addcg_divs(op2)) begin
                        if (dst2 != 6'd0) gr[dst2] <= alu2_r; br[dbr2] <= alu2_c;
                    end else if (is_cmp(op2) && dst2 == 6'd0) br[dbr2] <= alu2_r[0];
                    else if (op2 != `OP_NOP && val2 && dst2 != 6'd0) gr[dst2] <= res2;
                    if (cp2) begin gr[dst2] <= cpl2; gr[{syl2[22:18], 1'b1}] <= cph2; end   // cpair.md CP-02

                    //--------------- writeback slot 3 (ALU or MEM) ---------------
                    if (op3[6:4] == 3'b001) begin           // MEM range
                        if (ldd3) begin                     // ldd.md LDD-02..04 (dst2 after dst1)
                            if (!ldd_io3 && dst3 != 6'd0) gr[dst3] <= ldd_mis3 ? 32'd0 : ldd3_w0;
                            if (!ldd_io3 && syl3[10:5] != 6'd0) gr[syl3[10:5]] <= ldd_mis3 ? 32'd0 : ldd3_w1;
                        end else if (ldo3) begin            // ldo.md LO-02..04 (quad A, then quad B)
                            if (!ldo_io3 && oa3 != 6'd0) gr[oa3] <= ldo_mis3 ? 32'd0 : ldo3_w0;
                            if (!ldo_io3) gr[oa3 | 6'd1] <= ldo_mis3 ? 32'd0 : ldo3_w1;
                            if (!ldo_io3) gr[oa3 | 6'd2] <= ldo_mis3 ? 32'd0 : ldo3_w2;
                            if (!ldo_io3) gr[oa3 | 6'd3] <= ldo_mis3 ? 32'd0 : ldo3_w3;
                            if (!ldo_io3 && ob3 != 6'd0) gr[ob3] <= ldo_mis3 ? 32'd0 : ldo3_w4;
                            if (!ldo_io3) gr[ob3 | 6'd1] <= ldo_mis3 ? 32'd0 : ldo3_w5;
                            if (!ldo_io3) gr[ob3 | 6'd2] <= ldo_mis3 ? 32'd0 : ldo3_w6;
                            if (!ldo_io3) gr[ob3 | 6'd3] <= ldo_mis3 ? 32'd0 : ldo3_w7;
                        end else if (ldq3) begin            // ldq.md LQ-02..04 (pair A, then pair B)
                            if (!ldq_io3 && qa3 != 6'd0) gr[qa3] <= ldq_mis3 ? 32'd0 : ldq3_w0;
                            if (!ldq_io3) gr[qa3 | 6'd1] <= ldq_mis3 ? 32'd0 : ldq3_w1;
                            if (!ldq_io3 && qb3 != 6'd0) gr[qb3] <= ldq_mis3 ? 32'd0 : ldq3_w2;
                            if (!ldq_io3) gr[qb3 | 6'd1] <= ldq_mis3 ? 32'd0 : ldq3_w3;
                        end else if (stq3) begin            // stq.md SQS-02
                            if (stq_ok3 && !EXT_DMEM) begin
                                dmem[ldq_wa3] <= sq3a0; dmem[ldq_wa3 + 2'd1] <= sq3a1;
                                dmem[ldq_wa3 + 2'd2] <= sq3b0; dmem[ldq_wa3 + 2'd3] <= sq3b1;
                            end
                        end else if (mem_is_store && !EXT_DMEM && !piu_hit) dmem[dmem_word_addr] <= mem_store;
                        else if (mem_is_load && dst3 != 6'd0) gr[dst3] <= mem_load;
                        // PFT / SYL_FOLLOW -> no writeback
                    end else if (op3 == `ALU_MTB) br[dbr3] <= alu3_c;
                    else if (bi3) br[syl3[19:17]] <= alu3_r[0];
                    else if (is_addcg_divs(op3)) begin
                        if (dst3 != 6'd0) gr[dst3] <= alu3_r; br[dbr3] <= alu3_c;
                    end else if (is_cmp(op3) && dst3 == 6'd0) br[dbr3] <= alu3_r[0];
                    else if (op3 != `OP_NOP && alu3_v && dst3 != 6'd0) gr[dst3] <= alu3_r;
                    if (cp3) begin gr[dst3] <= cpl3; gr[{syl3[22:18], 1'b1}] <= cph3; end   // cpair.md CP-02

                    //--------------- writeback slots 4..7 (ALU / MUL / SIMD16; FPU 4-5), r29 IS8-01 ---------------
                    if (op4 == `ALU_MTB) br[dbr4] <= alu4_c;
                    else if (bi4) br[syl4[19:17]] <= alu4_r[0];
                    else if (is_addcg_divs(op4)) begin
                        if (dst4 != 6'd0) gr[dst4] <= alu4_r; br[dbr4] <= alu4_c;
                    end else if (is_cmp(op4) && dst4 == 6'd0) br[dbr4] <= alu4_r[0];
                    else if (op4 != `OP_NOP && val4 && dst4 != 6'd0) gr[dst4] <= res4;
                    if (cp4) begin gr[dst4] <= cpl4; gr[{syl4[22:18], 1'b1}] <= cph4; end   // cpair.md CP-02
                    if (op5 == `ALU_MTB) br[dbr5] <= alu5_c;
                    else if (bi5) br[syl5[19:17]] <= alu5_r[0];
                    else if (is_addcg_divs(op5)) begin
                        if (dst5 != 6'd0) gr[dst5] <= alu5_r; br[dbr5] <= alu5_c;
                    end else if (is_cmp(op5) && dst5 == 6'd0) br[dbr5] <= alu5_r[0];
                    else if (op5 != `OP_NOP && val5 && dst5 != 6'd0) gr[dst5] <= res5;
                    if (cp5) begin gr[dst5] <= cpl5; gr[{syl5[22:18], 1'b1}] <= cph5; end   // cpair.md CP-02
                    if (op6 == `ALU_MTB) br[dbr6] <= alu6_c;
                    else if (bi6) br[syl6[19:17]] <= alu6_r[0];
                    else if (is_addcg_divs(op6)) begin
                        if (dst6 != 6'd0) gr[dst6] <= alu6_r; br[dbr6] <= alu6_c;
                    end else if (is_cmp(op6) && dst6 == 6'd0) br[dbr6] <= alu6_r[0];
                    else if (op6 != `OP_NOP && val6 && dst6 != 6'd0) gr[dst6] <= res6;
                    if (cp6) begin gr[dst6] <= cpl6; gr[{syl6[22:18], 1'b1}] <= cph6; end   // cpair.md CP-02
                    if (op7 == `ALU_MTB) br[dbr7] <= alu7_c;
                    else if (bi7) br[syl7[19:17]] <= alu7_r[0];
                    else if (is_addcg_divs(op7)) begin
                        if (dst7 != 6'd0) gr[dst7] <= alu7_r; br[dbr7] <= alu7_c;
                    end else if (is_cmp(op7) && dst7 == 6'd0) br[dbr7] <= alu7_r[0];
                    else if (op7 != `OP_NOP && val7 && dst7 != 6'd0) gr[dst7] <= res7;
                    if (cp7) begin gr[dst7] <= cpl7; gr[{syl7[22:18], 1'b1}] <= cph7; end   // cpair.md CP-02

                    //--------------- PC / stall update ---------------
                    // FP-13: this packet's FP ops write at the next edge (FP-M14 mutant point: their destinations)
                    // r32 FP-17 / FP-21: a pending half is dropped when a higher slot of the packet writes the same GR
                    fpp_v4 <= (is_fpu(op4) || fx4) && dst4 != 6'd0 && !(gw5 && dst5 == dst4) && !(gw6 && dst6 == dst4) && !(gw7 && dst7 == dst4); fpp_d4 <= dst4;
                    fpp_v5 <= (is_fpu(op5) || fx5) && dst5 != 6'd0 && !(gw6 && dst6 == dst5) && !(gw7 && dst7 == dst5); fpp_d5 <= dst5;
                    fpp_v6 <= (is_fpu(op6) || fx6) && dst6 != 6'd0 && !(gw7 && dst7 == dst6); fpp_d6 <= dst6;
                    fpp_v7 <= (is_fpu(op7) || fx7) && dst7 != 6'd0; fpp_d7 <= dst7;
                    fpp_h4 <= fxp4 && dst4 != 6'd0 && !(gw5 && dst5 == (dst4 | 6'd1)) && !(gw6 && dst6 == (dst4 | 6'd1)) && !(gw7 && dst7 == (dst4 | 6'd1));
                    fpp_h5 <= fxp5 && dst5 != 6'd0 && !(gw6 && dst6 == (dst5 | 6'd1)) && !(gw7 && dst7 == (dst5 | 6'd1));
                    fpp_h6 <= fxp6 && dst6 != 6'd0 && !(gw7 && dst7 == (dst6 | 6'd1));
                    fpp_h7 <= fxp7 && dst7 != 6'd0;
                    fpp_x4 <= fx4; fpp_x5 <= fx5; fpp_x6 <= fx6; fpp_x7 <= fx7;
                    // cpair.md CP-06 (FP-17): a pair op of a higher slot drops the pending FP halves its pair holds
                    if ((cp5 && syl5[22:18] == syl4[22:18]) || (cp6 && syl6[22:18] == syl4[22:18]) || (cp7 && syl7[22:18] == syl4[22:18])) begin fpp_v4 <= 1'b0; fpp_h4 <= 1'b0; end
                    if ((cp6 && syl6[22:18] == syl5[22:18]) || (cp7 && syl7[22:18] == syl5[22:18])) begin fpp_v5 <= 1'b0; fpp_h5 <= 1'b0; end
                    if ((cp7 && syl7[22:18] == syl6[22:18])) begin fpp_v6 <= 1'b0; fpp_h6 <= 1'b0; end
                    seq_k <= 5'd0;                          // MEM2-04: the next packet starts with its first access
                    if (slot0_is_ctrl && c_xnop) begin
                        stall_cnt <= c_xnop_n;              // NEW: XNOP stall n cycles
                        pc <= pc_seq;                       // hwloop.md HL-02: an XNOP in the END packet loops back
                    end else if (slot0_is_ctrl && c_taken) begin
                        pc <= c_pc_goto;                    // branch / call / return
                    end else if (c1_taken) begin
                        pc <= c1_target;                    // MW-02: slot-1 branch (slot 0 did not redirect)
                    end else begin
                        pc <= pc_seq;                       // hwloop.md HL-02: LS after the END packet of an active loop
                    end
                end
            end
            gr[0] <= 32'd0; // r0 hardwired
        end
    end
endmodule
