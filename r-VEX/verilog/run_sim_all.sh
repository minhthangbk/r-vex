#!/usr/bin/env bash
# Build + run the FULL r-VEX Verilog test suite with Icarus Verilog.
# Requires iverilog/vvp on PATH (installed at F:\APPs\iverilog).
#
# Suite:
#   tb_units      original datapath sanity (bug-fix proofs)
#   tb_alu_full   exhaustive ALU opcode coverage
#   tb_mul_full   MUL incl. saturation / overflow flag
#   tb_mem_full   all load/store byte-half positions
#   tb_ctrl       ctrl_unit branch/link directed tests
#   tb_alu_rand   constrained-random ALU vs reference model
#   tb_mul_rand   constrained-random MUL vs reference model
#   tb_core       original integrated core program
#   tb_core_prog  2nd core program (branch/CALL/RETURN/SLCT/VLIW)
#   tb_core_carry 3rd core program (ADDCG carry-chain + STH/STB->load)
#   tb_codex_stall external-port hold contract (I/D miss, XNOP, carry, STOP)
#   tb_piu        performance indicator unit, bare core (reviews/contracts/piu.md)
#   tb_piu_sys    PIU in rvex_system: misses, hw_sem, per-core PIUs
#   tb_fpu / tb_fpu_core  binary32 FPU vs f32ref.py vectors, through the core (reviews/contracts/fpu.md, r27)
#   tb_misalign   misaligned accesses: mem_unit arms, PIU MISALIGN (reviews/contracts/misalign.md, r21 BUG-182)
#   tb_cmpbr      compare to BR with an immediate (reviews/contracts/cmpbr.md)
#   tb_brnew      brn/brfn: branch on the BR written in its own packet (reviews/contracts/brnew.md)
#   tb_mwbr       two branches in one packet: slot-1 branch unit (reviews/contracts/mwbr.md, r24)
#   tb_hwloop     hardware loop: loop $rC, END on the bare and the stalled EXT core (reviews/contracts/hwloop.md, r34)
#   tb_coherence  constrained-random MSI L1D/bus/L2 vs golden memory (4 seeds; + 6 seeds with DPF = 4)
#   tb_l1i_pf / tb_l1d_pf  cache prefetch, directed (reviews/contracts/prefetch.md)
#   tb_bus_lat    r12 bus latency / write buffers, directed timing (reviews/contracts/bus.md); tb_coherence_bus
#   tb_hw_sem     constrained-random hardware semaphores (4 seeds)
set -e
export PATH="/f/APPs/iverilog/bin:$PATH"
cd "$(dirname "$0")"

CORE="rvex_defs.vh alu.v mul.v mem_unit.v ctrl_unit.v rvex_core.v"
LOG="sim_results_all.log"
: > "$LOG"

run() {   # name  "<sources>"  <top.v>  [iverilog flags; r33 5a gate 3: tb_ext_wide_dual -DDUAL=1]
    local name="$1"; local srcs="$2"; local tb="$3"; local fl="${4:-}"
    echo "### Building $name ###" | tee -a "$LOG"
    iverilog -g2012 -I . $fl -o "$name.vvp" $srcs "$tb"
    echo "### Running  $name ###" | tee -a "$LOG"
    vvp "$name.vvp" | tee -a "$LOG"
    echo | tee -a "$LOG"
}

run tb_units     "rvex_defs.vh alu.v mul.v mem_unit.v"        tb_units.v
run tb_alu_full  "rvex_defs.vh alu.v"                         tb_alu_full.v
run tb_mul_full  "rvex_defs.vh mul.v"                         tb_mul_full.v
run tb_mem_full  "rvex_defs.vh mem_unit.v"                    tb_mem_full.v
run tb_ctrl       "rvex_defs.vh ctrl_unit.v"                  tb_ctrl.v
run tb_alu_rand   "rvex_defs.vh alu.v"                        tb_alu_rand.v
run tb_mul_rand   "rvex_defs.vh mul.v"                        tb_mul_rand.v
run tb_core       "$CORE"                                     tb_core.v
run tb_core_prog  "$CORE"                                     tb_core_prog.v
run tb_core_carry "$CORE"                                     tb_core_carry.v
run tb_codex_stall "$CORE"                                     tb_codex_stall.v
run tb_piu        "$CORE"                                     tb_piu.v
run tb_misalign   "$CORE"                                     tb_misalign.v
run tb_piu_sys    "$CORE l1i_cache.v l1d_cache.v coh_bus.v l2_cache.v hw_sem.v rvex_system.v" tb_piu_sys.v
run tb_codex_piu_edges   "rvex_piu.v"                          tb_codex_piu_edges.v
run tb_codex_piu_core    "$CORE"                               tb_codex_piu_core.v
run tb_codex_r21_piuaw  "$CORE l1i_cache.v l1d_cache.v coh_bus.v l2_cache.v hw_sem.v rvex_system.v" tb_codex_r21_piuaw.v
run tb_codex_semfail     "$CORE l1i_cache.v l1d_cache.v coh_bus.v l2_cache.v hw_sem.v rvex_system.v" tb_codex_semfail.v
run tb_codex_r42_misal_sys "$CORE l1i_cache.v l1d_cache.v coh_bus.v l2_cache.v hw_sem.v rvex_system.v" tb_codex_r42_misal_sys.v
run tb_codex_piu_dualctrl "$CORE l1i_cache.v l1d_cache.v coh_bus.v l2_cache.v hw_sem.v rvex_system.v" tb_codex_piu_dualctrl.v
run tb_codex_piu_r11     "$CORE"                               tb_codex_piu_r11.v
# r27 (reviews/contracts/fpu.md): binary32 FPU, unit vectors from the reference model, then through the core
F32REF=${F32REF:-../../../toolchain/sim/f32ref.py}   # the gate runs a copy of this directory and passes the path
[ -f "$F32REF" ] || { echo "FAIL tb_fpu: reference model $F32REF not found (set F32REF)"; exit 2; }
python3 "$F32REF" vectors 200000 7 > fpu_vec.txt || { echo "FAIL tb_fpu: f32ref.py vectors failed"; exit 2; }
wc -l < fpu_vec.txt > fpu_vec.n   # final verify r28 F9 sweep (BUG-355): the bench must read every line
run tb_fpu               "rvex_defs.vh fpu.v"                   tb_fpu.v
# r32 (fpu.md FP-18 / FP-20): the fused lane against f32ref fma vectors and the lane identities on the scalar vectors
python3 "$F32REF" fmavectors 40000 13 > fma_vec.txt || { echo "FAIL tb_fma: f32ref.py fmavectors failed"; exit 2; }
wc -l < fma_vec.txt > fma_vec.n
python3 "$F32REF" vectors 20000 17 > fpu_vec.txt   # a smaller scalar set for the lane identities (tb_fma reads it whole)
run tb_fma               "fma32.v"                              tb_fma.v
rm -f fpu_vec.txt fpu_vec.n fma_vec.txt fma_vec.n
run tb_fpu_core          "$CORE"                               tb_fpu_core.v
run tb_fpu_pipe          "$CORE"                               tb_fpu_pipe.v   # r31 fpu.md FP-13 / FP-14: pipelined FPUs, interlock
run tb_k3a               "$CORE"                               tb_k3a.v        # r33 stq.md SQS-01..08, asrpk.md AP-01..05
run tb_k3b               "$CORE"                               tb_k3b.v        # r33 cmpy.md CX-01..05, pk16.md PK-01..04 / PK-06
run tb_wide_s2           "$CORE"                               tb_wide_s2.v    # r33 5a gate 2 F1: ldd / ldq / ldo slot-2 misaligned + I/O rows
run tb_ext_wide          "$CORE"                               tb_ext_wide.v   -DDUAL=0   # r33 5a gate 3 F1: EXT D-port guard copies
run tb_ext_wide_dual     "$CORE"                               tb_ext_wide.v   -DDUAL=1   # r33 5a gate 3 F2: DUAL_D port-2 stq arms
run tb_wide_ends         "$CORE"                               tb_wide_ends.v  # r33 5a gate 3 F3 / F4: word-0 I/O end, PIU-23 widths
run tb_hwloop            "$CORE"                               tb_hwloop.v     # r34 hwloop.md HL-01..03 / HL-06 / HL-08 / HL-09: hardware loop
run tb_fpx_core          "$CORE"                               tb_fpx_core.v   # r32 fpu.md FP-17..FP-22: FMA, pair, cross-lane
run tb_r27_fp_hold       "$CORE"                               tb_r27_fp_hold.v
run tb_mem2             "$CORE"                               tb_mem2.v
run tb_mem2_sys         "$CORE l1i_cache.v l1d_cache.v coh_bus.v l2_cache.v hw_sem.v rvex_system.v" tb_mem2_sys.v
# r29 B2 (reviews/contracts/ldd.md LDD-01..07): 64-bit loads on the bare, EXT and dual-port cores
run tb_ldd               "$CORE"                               tb_ldd.v
run tb_ldq               "$CORE"                               tb_ldq.v
run tb_ldo               "$CORE"                               tb_ldo.v       # r32 ldo.md LO-02..07: 256-bit loads
run tb_sto               "$CORE"                               tb_sto.v   -DDUAL=0   # r36 sto.md ST-01..09: 256-bit stores of slots 0 / 1
run tb_sto_dual          "$CORE"                               tb_sto.v   -DDUAL=1   # ... with the DUAL_D port
run tb_cpair             "$CORE"                               tb_cpair.v     # r36 cpair.md CP-01..07: hadd2p / hsub2p on GR pairs
run tb_sto_cpair         "$CORE"                               tb_sto_cpair.v # r36 sto.md / cpair.md (Codex R67-02): sto + pair op at loop ends, branches, D holds
# r28 (reviews/contracts/simd16.md): SIMD16 unit vectors from the reference model, then through the core
SMREF=${SMREF:-../../../toolchain/sim/simd16ref.py}   # the gate runs a copy of this directory and passes the path
[ -f "$SMREF" ] || { echo "FAIL tb_simd16: reference model $SMREF not found (set SMREF)"; exit 2; }
python3 "$SMREF" vectors 20000 11 > simd16_vec.txt || { echo "FAIL tb_simd16: simd16ref.py vectors failed"; exit 2; }
wc -l < simd16_vec.txt > simd16_vec.n   # final verify r28 F9 (BUG-355): the bench must read every line
run tb_issue8           "$CORE"                               tb_issue8.v
run tb_simd16           "$CORE"                               tb_simd16.v
rm -f simd16_vec.txt simd16_vec.n
# r30 B2 (reviews/contracts/simd4.md): 4-lane SIMD16 unit vectors from the same reference model, then through the core
python3 "$SMREF" vectors4 20000 13 > simd4_vec.txt || { echo "FAIL tb_simd4: simd16ref.py vectors4 failed"; exit 2; }
wc -l < simd4_vec.txt > simd4_vec.n
run tb_simd4            "$CORE"                               tb_simd4.v
rm -f simd4_vec.txt simd4_vec.n
# r32 simd8.md SD-03: the dot8 family (0x0F imm type 10) against simd16ref.py vectors8
python3 "$SMREF" vectors8 20000 17 > simd8_vec.txt || { echo "FAIL tb_dot8: simd16ref.py vectors8 failed"; exit 2; }
wc -l < simd8_vec.txt > simd8_vec.n
run tb_dot8             "$CORE"                               tb_dot8.v
rm -f simd8_vec.txt simd8_vec.n
run tb_verify_piu_pkt    "$CORE"                               tb_verify_piu_pkt.v
run tb_codex_cmpbr_oldbr "$CORE"                             tb_codex_cmpbr_oldbr.v
run tb_verify_cmpbr_pkt  "$CORE"                             tb_verify_cmpbr_pkt.v
run tb_brnew           "$CORE"                             tb_brnew.v
run tb_mwbr            "$CORE"                             tb_mwbr.v
run tb_codex_r48_mwbr_edges "$CORE"                        tb_codex_r48_mwbr_edges.v
run tb_codex_r48_mwbr_stall "$CORE"                        tb_codex_r48_mwbr_stall.v
run tb_codex_r49_slot1_decode "$CORE"                    tb_codex_r49_slot1_decode.v
run tb_codex_brnew_edges "$CORE"                           tb_codex_brnew_edges.v
# cache prefetch (reviews/contracts/prefetch.md, r11)
run tb_l1i_pf          "l1i_cache.v"                       tb_l1i_pf.v
run tb_l1d_pf          "l1d_cache.v coh_bus.v l2_cache.v"  tb_l1d_pf.v
run tb_sblock          "l1d_cache.v coh_bus.v l2_cache.v"  tb_sblock.v      # r23 bus.md BUS-08 (BUG-044; RDX, RD, UPGR: Codex R46 F4)
run tb_codex_r46_age_wrap "l1d_cache.v coh_bus.v l2_cache.v" tb_codex_r46_age_wrap.v   # r23 DPF-14 age matrix (Codex R46 F2)
run tb_codex_r47_age_paths "l1d_cache.v coh_bus.v l2_cache.v" tb_codex_r47_age_paths.v # r23 DPF-14 every marking path (Codex R47 b)
for d in 1 2 3 4; do   # r23 DPF-11..13 stride corners (Codex R46 d): 16/255 accepted, 15/256 rejected, store-only, kills
    iverilog -g2012 -I . -Ptb_codex_r46_stride_edges.DEG=$d -o tb_codex_r46_stride_edges.vvp l1d_cache.v coh_bus.v l2_cache.v tb_codex_r46_stride_edges.v
    echo "### Running  tb_codex_r46_stride_edges DEG=$d ###" | tee -a "$LOG"
    vvp tb_codex_r46_stride_edges.vvp | tee -a "$LOG"
done
# final verify r11: prefetch corners inside MSI, 2 seeds x 2 shapes
iverilog -g2012 -I . -o tb_verify_r11_dpf.vvp l1d_cache.v coh_bus.v l2_cache.v tb_verify_r11_dpf.v
iverilog -g2012 -I . -Ptb_verify_r11_dpf.L1S=4 -Ptb_verify_r11_dpf.DEG=2 -o tb_verify_r11_dpf4.vvp l1d_cache.v coh_bus.v l2_cache.v tb_verify_r11_dpf.v
for seed in 1 2; do
    echo "### Running  tb_verify_r11_dpf seed $seed ###" | tee -a "$LOG"
    vvp tb_verify_r11_dpf.vvp +SEED=$seed | tee -a "$LOG"
    # r33 5a gate 6 F1 (BUG-486): its own header, so coverage COV-06 sees one RESULT line per section
    echo "### Running  tb_verify_r11_dpf4 seed $seed ###" | tee -a "$LOG"
    vvp tb_verify_r11_dpf4.vvp +SEED=$seed | tee -a "$LOG"
done
run tb_codex_r22_ipf_edges "l1i_cache.v"                  tb_codex_r22_ipf_edges.v
run tb_codex_r22_dpf_edges "l1d_cache.v coh_bus.v l2_cache.v" tb_codex_r22_dpf_edges.v
iverilog -g2012 -I . -Ptb_l1d_pf.DEG=1 -o tb_l1d_pf1.vvp l1d_cache.v coh_bus.v l2_cache.v tb_l1d_pf.v
echo "### Running  tb_l1d_pf DEG=1 ###" | tee -a "$LOG"
vvp tb_l1d_pf1.vvp | tee -a "$LOG"
# r23 (prefetch.md DPF-11..14): stride targets and oldest-first order, degree 2 and 1 (DEG 1 STR 1 AGE 1 = system)
for d in 2 1; do
    iverilog -g2012 -I . -Ptb_l1d_pf.DEG=$d -Ptb_l1d_pf.STR=1 -Ptb_l1d_pf.AGE=1 -o tb_l1d_pfs$d.vvp l1d_cache.v coh_bus.v l2_cache.v tb_l1d_pf.v
    echo "### Running  tb_l1d_pf DEG=$d STR=1 AGE=1 ###" | tee -a "$LOG"
    vvp tb_l1d_pfs$d.vvp | tee -a "$LOG"
done
# compare to BR with an immediate (reviews/contracts/cmpbr.md), 3 seeds
iverilog -g2012 -I . -o tb_cmpbr.vvp $CORE tb_cmpbr.v
for seed in 1 2 3; do
    echo "### Running  tb_cmpbr seed $seed ###" | tee -a "$LOG"
    vvp tb_cmpbr.vvp +SEED=$seed | tee -a "$LOG"
done
# MSI coherence: 2 x L1D + atomic snooping bus + L2, random traffic, 4 seeds. Main repo flow v1.44 per-cycle phase
# (toolchain/sim/phase.py, user 2026-11-24 "tắt tb_coherence đến khi core đạt performance của B4860"): the gate sets
# RVEX_CACHE_SIMS_OFF=1 and these four plain runs are skipped (the DPF / bus / WBB / geometry variants below stay)
if [ "${RVEX_CACHE_SIMS_OFF:-0}" = 1 ]; then
    echo "PHASE-SKIPPED tb_coherence seeds 1-4 (per-cycle phase: cache-system simulations off, user 2026-11-24)" | tee -a "$LOG"
else
iverilog -g2012 -I . -o tb_coherence.vvp l1d_cache.v coh_bus.v l2_cache.v tb_coherence.v
for seed in 1 2 3 4; do
    echo "### Running  tb_coherence seed $seed ###" | tee -a "$LOG"
    vvp tb_coherence.vvp +SEED=$seed +CYCLES=50000 | tee -a "$LOG"
done
fi
# the same with the L1D stream prefetch buffer (prefetch.md DPF-03): 4 sparse seeds (idle gaps
# for prefetches) and 2 dense seeds
iverilog -g2012 -I . -Ptb_coherence.DPF=4 -o tb_coherence_pf.vvp l1d_cache.v coh_bus.v l2_cache.v tb_coherence.v
for seed in 1 2 3 4; do
    echo "### Running  tb_coherence_pf seed $seed sparse ###" | tee -a "$LOG"
    vvp tb_coherence_pf.vvp +SEED=$seed +CYCLES=50000 +SPARSE | tee -a "$LOG"
done
for seed in 5 6; do
    echo "### Running  tb_coherence_pf seed $seed ###" | tee -a "$LOG"
    vvp tb_coherence_pf.vvp +SEED=$seed +CYCLES=50000 | tee -a "$LOG"
done
iverilog -g2012 -I . -Ptb_coherence.DPF=4 -Ptb_coherence.DPF_DEG=1 -o tb_coherence_pf1.vvp l1d_cache.v coh_bus.v l2_cache.v tb_coherence.v
for seed in 3 5 7 8; do
    echo "### Running  tb_coherence_pf DEG=1 seed $seed sparse ###" | tee -a "$LOG"
    vvp tb_coherence_pf1.vvp +SEED=$seed +CYCLES=50000 +SPARSE | tee -a "$LOG"
done

# r12 bus latency and write buffers (reviews/contracts/bus.md): directed timing over FAST FWD WBB WBUF (DPF)
for c in "0 0 0 0 0" "1 0 0 0 0" "1 1 0 0 0" "0 0 1 0 0" "0 0 0 1 0" "1 1 1 0 0" "1 1 1 1 0" "1 1 1 1 4" "0 0 1 0 4"; do
    set -- $c
    iverilog -g2012 -I . -Ptb_bus_lat.FAST=$1 -Ptb_bus_lat.FWD=$2 -Ptb_bus_lat.WBB=$3 -Ptb_bus_lat.WBUF=$4 -Ptb_bus_lat.DPF=$5 \
        -o tb_bus_lat.vvp l1d_cache.v coh_bus.v l2_cache.v tb_bus_lat.v
    echo "### Running  tb_bus_lat FAST=$1 FWD=$2 WBB=$3 WBUF=$4 DPF=$5 ###" | tee -a "$LOG"
    vvp tb_bus_lat.vvp | tee -a "$LOG"
done
# random MSI with every r12 feature (+ DPF = 4, DEG 1, r23 STR 1 AGE 1 = the rvex_system defaults), dense and sparse,
# and the write-back buffer alone
iverilog -g2012 -I . -Ptb_coherence.FAST=1 -Ptb_coherence.FWD=1 -Ptb_coherence.WBB=1 -Ptb_coherence.WBUF=1 \
    -Ptb_coherence.DPF=4 -Ptb_coherence.DPF_DEG=1 -Ptb_coherence.DPF_STR=1 -Ptb_coherence.DPF_AGE=1 -o tb_coherence_bus.vvp l1d_cache.v coh_bus.v l2_cache.v tb_coherence.v
for seed in 1 2 3 4; do
    echo "### Running  tb_coherence_bus seed $seed ###" | tee -a "$LOG"
    vvp tb_coherence_bus.vvp +SEED=$seed +CYCLES=50000 | tee -a "$LOG"
    echo "### Running  tb_coherence_bus seed $seed sparse ###" | tee -a "$LOG"
    vvp tb_coherence_bus.vvp +SEED=$((seed + 10)) +CYCLES=50000 +SPARSE | tee -a "$LOG"
done
# Codex R24: bus/L2 edges (flush data, gap fairness, L2_LAT 1/2, WBUF write miss) and WBB races
# Codex R29 (round r14): DPF read sourced from the peer M line; L2 dirty victim posted while a newer M copy lives
# Codex R31 (round r15): WBB race windows W3b (second dirty victim, bus held), W4 (same-cycle reload vs peer RDX), P3' (store to a line whose prefetch is in flight, system defaults)
for t in tb_codex_r24_bus_edges tb_codex_r24_wbb_races tb_codex_r29_pf_m tb_codex_r29_l2_mvictim tb_codex_r31_w3b tb_codex_r31_w4 tb_codex_r31_p3; do
    iverilog -g2012 -I . -o $t.vvp l1d_cache.v coh_bus.v l2_cache.v $t.v
    echo "### Running  $t ###" | tee -a "$LOG"
    vvp $t.vvp | sed 's/TIMEOUT/TIMEOUT FAILED/' | tee -a "$LOG"
done
iverilog -g2012 -I . -Ptb_coherence.WBB=1 -o tb_coherence_wbb.vvp l1d_cache.v coh_bus.v l2_cache.v tb_coherence.v
for seed in 5 6; do
    echo "### Running  tb_coherence_wbb seed $seed ###" | tee -a "$LOG"
    vvp tb_coherence_wbb.vvp +SEED=$seed +CYCLES=50000 | tee -a "$LOG"
done

# final verify r12: two-core write-back-buffer races swept over start offsets (tb_verify_r12_wbb.v)
iverilog -g2012 -I . -o tb_verify_r12_wbb.vvp l1d_cache.v coh_bus.v l2_cache.v tb_verify_r12_wbb.v
echo "### Running  tb_verify_r12_wbb ###" | tee -a "$LOG"
vvp tb_verify_r12_wbb.vvp | tee -a "$LOG"
# final verify r12 F4 (bus.md BUS-02): every FAST/FWD/WBB/WBUF combination x DPF 0/4, one seed each
for f in 0 1; do for w in 0 1; do for b in 0 1; do for u in 0 1; do for d in 0 4; do
    iverilog -g2012 -I . -Ptb_coherence.FAST=$f -Ptb_coherence.FWD=$w -Ptb_coherence.WBB=$b -Ptb_coherence.WBUF=$u \
        -Ptb_coherence.DPF=$d -Ptb_coherence.DPF_DEG=1 -o tb_coherence_cmb.vvp l1d_cache.v coh_bus.v l2_cache.v tb_coherence.v
    echo "### Running  tb_coherence FAST=$f FWD=$w WBB=$b WBUF=$u DPF=$d ###" | tee -a "$LOG"
    vvp tb_coherence_cmb.vvp +SEED=$((40 + f + 2*w + 4*b + 8*u + d)) +CYCLES=20000 | tee -a "$LOG"
done; done; done; done; done

# hardware semaphores (hw_sem.v): mutual exclusion + non-atomic RMW + starvation, 4 seeds
# r18 (ppa.md PPA-14, BUG-187/190): full-size caches (tag width 0), accesses above the 64 KB space with FWD=0,
# and tb_coherence (Codex R36 F2: data checks for any L1S) on 2-set and 4096-set L1s
T=tb_codex_r36_fullsize
for g in "-P$T.L1S=4096 -P$T.L2S=4096 -P$T.FAST=0 -P$T.FWD=0 -P$T.WBB=0 -P$T.WBUF=0 -P$T.DPF=0|+HIGH" "-P$T.L1S=4096 -P$T.L2S=2|" "-P$T.L1S=2 -P$T.L2S=4096|"; do
    iverilog -g2012 -I . ${g%%|*} -o $T.vvp l1d_cache.v coh_bus.v l2_cache.v $T.v
    echo "### Running  $T ${g%%|*} ###" | tee -a "$LOG"
    vvp $T.vvp ${g##*|} | tee -a "$LOG"
done
for g in "2 16 64" "4096 4096 128"; do
    set -- $g
    iverilog -g2012 -I . -Ptb_coherence.L1S=$1 -Ptb_coherence.L2S=$2 -Ptb_coherence.NW=$3 -Ptb_coherence.DPF=4 -Ptb_coherence.DPF_DEG=1 \
        -Ptb_coherence.FAST=1 -Ptb_coherence.WBB=1 -o tb_coherence_geo.vvp l1d_cache.v coh_bus.v l2_cache.v tb_coherence.v
    echo "### Running  tb_coherence L1S=$1 L2S=$2 ###" | tee -a "$LOG"
    vvp tb_coherence_geo.vvp +SEED=7 +CYCLES=30000 | tee -a "$LOG"
done
iverilog -g2012 -I . -o tb_hw_sem.vvp hw_sem.v tb_hw_sem.v
for seed in 1 2 3 4; do
    echo "### Running  tb_hw_sem seed $seed ###" | tee -a "$LOG"
    vvp tb_hw_sem.vvp +SEED=$seed +CYCLES=50000 | tee -a "$LOG"
done

echo "================= SUITE SUMMARY =================" | tee -a "$LOG"
grep -E 'RESULT:' "$LOG" | tee -a "$LOG"
# non-zero exit if any suite reported a failure/mismatch
# whole words (-w): PIU-18 tests print SEMFAIL (R21-1)
if grep -Eqw 'FAIL|FAILED|FAILURES' "$LOG"; then
    echo "OVERALL: FAILURES PRESENT" | tee -a "$LOG"; exit 1
else
    echo "OVERALL: ALL SUITES PASSED" | tee -a "$LOG"
fi
