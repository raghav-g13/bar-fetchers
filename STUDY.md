# barf.study: baseline prefetchers for the Chipyard prefetcher study

This package ports well-known Data Prefetching Championship (DPC-1 to DPC-4) designs and their
direct descendants into Chisel. They are baselines for our own prefetcher work, not exact replicas
of the championship code. The selection follows the "Prefetcher Family Atlas" survey: up to five
families per cache level, with the strongest or most influential design from each.

## Hierarchy and attachment points

Every study config builds the same three-level hierarchy:

```
core ── L1D ──[L2 slot]── private cluster L2 (InclusiveCache, 256 KiB) ──[LLC slot]── system LLC (InclusiveCache, level 3) ── DRAM
         ▲
     [L1D slot]
```

| Slot | Where | Trains on | Issues | Address | PC |
|---|---|---|---|---|---|
| L1D (Rocket) | `StudyHellaCachePrefetchWrapper` around the HellaCache | core loads and stores at s2 | `M_PFR` / `M_PFW` requests into the L1D | virtual | real (`HasCorePCHint`, from `RocketCore.io.dmemPC`) |
| L1D (BOOM v3/v4) | inside the BOOM D$ (`BoomStudyL1DPrefetcherKey`) | LSU load and store requests | prefetches through the D$ prefetch port (see BOOM notes) | physical, kept within the page | real (`uop.debug_pc`) |
| L2 | `StudyTLPrefetcher` on the tile master port | L1D misses (Acquire, Get, Put) | TileLink `Hint` into the cluster L2 | physical | **none** |
| LLC | `StudyTLPrefetcher` on the cluster master port | cluster-L2 misses | TileLink `Hint` into the system LLC | physical | **none** |

Every prefetcher implements the same interface (`StudyPrefetcher`, `PFIO`):

- `access`: a demand access (address, PC if present, write flag).
- `fill`: a line arrived. It carries the measured miss latency, so timeliness-driven designs such as Berti have it.
- `req`: prefetch requests out.

The shared `PFOutput` block handles queueing, de-duplication of recent prefetches, and dropping page-crossing prefetches when addresses are physical.

### PC policy

We treat PC propagation below the L1 as unrealistic in hardware; a proper argument will come later. In the meantime:

- Every design that uses a PC sets `usesPC = true` and names its `pcProxy`.
- Elaboration prints a `FLAG` line when such a design sits at the L2 or LLC, where there is no PC:
  ```
  [barf.study] FLAG: <name> uses the PC but L2 has no PC; running with proxy: <proxy>
  ```
- The proxy is either the published PC-free variant (for example, Pythia's feature set without PC features) or our own. See the table below.

## Ported prefetchers

| Level | Family | Design | Params class | Uses PC? | At L2/LLC: proxy |
|---|---|---|---|---|---|
| any | control | Next-N-line | `NextLineParams` | no | n/a |
| L1D | IPCP | IP-stride (ChampSim `ip_stride`), 256×4, ~3.5 KiB; `skipZeroStride = true` gives IPCP's zero-stride rule | `IPStrideParams` | yes (IP table) | L1D only; proxy = folded 4 KiB page number |
| L1D | IPCP | IPCP (DPC-3 winner; ISCA'20 sizes), ~515 B | `IPCPParams` | yes (IP table) | L1D only; if forced lower it **FLAG**s and uses the folded 4 KiB page number as the IP |
| L1D | Berti | Berti (MICRO'22; base of DPC-4 BertiGO), ~2.6 KiB | `BertiParams` | yes (IP-indexed deltas) | L1D only; proxy = folded page number (≈ the authors' DPC-3 per-page Berti) |
| L1D | Berti | Global Berti (DPC-4 gBerti): Berti + cross-IP global training, ~2.7 KiB; additions switchable (`globalTrain`, `localFlag`, `incBit`, `trainEmpty`, `colOnAccess`) | `GBertiParams` | yes | as Berti |
| L1D | Berti | BertiGO's L1D part (DPC-4): Berti + path signatures, region filter, middle confidence, ~26.5 KiB; `BertiGOParams.allOff`, `BertiGOParams.bertiEquivalent` | `BertiGOParams` | yes (IP + path signature) | as Berti; path signature folds the last 4 page numbers |
| L1D | Bingo | SMS (ISCA'06), 2 KiB regions, FT 32, AT 64, PHT 256×16 (published 1024×16), ~26.2 KiB | `SMSParams` | yes (PC+offset) | L1D only; proxy = PC-free "Address" indexing |
| L1D | Bingo | Bingo (DPC-3), PHT 256×15, 30.9 KiB | `BingoParams` | yes (long event PC+address, short event PC+offset) | — |
| L1D | MLOP | MLOP (DPC-3), 10.2 KiB | `MLOPParams` | no | — |
| L1D | EDP | Entangling Data Prefetcher (DPC-4), 31.6 KiB | `EDPParams` | yes (IP tag) | not designed for L2/LLC; if forced there it **FLAG**s and uses an XOR-fold of the 4 KiB page number |
| L2 | BOP | Best-Offset (DPC-2 winner), ~2.3 Kbit | `BOPParams` | no | — |
| L2 | AMPM | AMPM (DPC-1 winner), 64 × 4 KiB zones, ~13 Kbit | `AMPMParams` | no | — |
| L2 | SPP | SPP-PPF (DPC-3, ~42.8 KiB) | `SPPPPFParams` | PPF uses IP features | **FLAG**: features evaluated with ip = 0: ip-history → bias weight, ip^depth → depth, ip^sig_delta → sig_delta; other features unchanged |
| L2 | SPP | SPP (spp_dev, ~5.3 KiB), with the FILL_LLC tier issued | `SPPParams(SPPConfig.spp.copy(issueLowTier = true))` | no | — |
| L2 | Pythia | Pythia (MICRO'21; DPC-4 baseline parameters), 26.1 KiB | `PythiaParams` | DPC-4 baseline features {PC, PC_Delta} | **FLAG**: {Delta_Path, Offset_Delta}. Delta_Path is the paper's own PC-free feature; Offset_Delta is the authors' PC_Offset_Delta with PC = 0 |
| LLC | ANeLin | ANeLin (BertiGO's LLC part, DPC-4), sampler at 1/4 of sets, 18.5 KiB (`ANeLinParams.published` ≈ 71 KiB) | `ANeLinParams` | yes (per-IP statistics) | **FLAG**: statistics are kept per *delta context* (in-page line delta from the previous access to the same page, clipped to ±31, 64 contexts) instead of per IP |
| LLC | Bingo+ | Bingo+ (SPPAM's LLC Bingo), PHT 512×15, 54.4 KiB | `BingoPlusParams()` | yes | **FLAG**: SMS-style PC-free events: long = trigger line address, short = trigger offset in the region, backed by our own 32×16 per-offset footprint table |

Each file header lists its deviations from the reference design in full.

## Using it

Base configs (`generators/chipyard/src/main/scala/config/PrefetcherStudyConfigs.scala`):

- `StudyBaseRocketConfig`: one Rocket core with a non-blocking L1D (8 MSHRs).
- `StudyBaseLargeBoomV3Config` / `StudyBaseLargeBoomV4Config`: one Large BOOM core, moved into cluster 0 with `WithTilesInCluster(0)`, with its L1D raised from 4 to 8 MSHRs to match the Rocket base.
- `StudyBaseBloomConfig` / `StudyBaseBloom3LConfig`: one BLOOM core, two or three levels (see BLOOM below). `BloomReferenceConfig` is BLOOM with its own prefetchers.

To pick prefetchers, add fragments on top of a base config:

```scala
class MyConfig extends Config(
  new barf.study.WithStudyLLCPrefetcher(barf.study.NextLineParams()) ++
  new barf.study.WithStudyL2Prefetcher(barf.study.BOPParams()) ++
  new barf.study.WithStudyRocketL1DPrefetcher(barf.study.NextLineParams()) ++   // or WithStudyBoomL1DPrefetcher
  new chipyard.StudyBaseRocketConfig)
```

Named configs, also in `PrefetcherStudyConfigs.scala`:

| Slot | Rocket | BOOM v3 (Large) | BLOOM |
|---|---|---|---|
| none | `StudyBaseRocketConfig` | `StudyBaseLargeBoomV3Config` (v4: `StudyBaseLargeBoomV4Config`) | `StudyBaseBloomConfig`, `StudyBaseBloom3LConfig` |
| L1D | `IPCPL1DRocketConfig`, `BertiL1DRocketConfig`, `BingoL1DRocketConfig`, `MLOPL1DRocketConfig`, `EDPL1DRocketConfig` | `IPCPL1DLargeBoomConfig`, `BertiL1DLargeBoomConfig` | `BertiL1DBloomConfig`, `IPCPL1DBloomConfig`, `BertiL1DBloom3LConfig` |
| L2 | `BOPL2RocketConfig`, `AMPML2RocketConfig`, `SPPL2RocketConfig`, `SPPPPFL2RocketConfig`, `PythiaL2RocketConfig` | `PythiaL2LargeBoomConfig` | — |
| LLC | `ANeLinLLCRocketConfig`, `BingoPlusLLCRocketConfig` | — | — |
| family steps | `<Design>L1DRocketConfig` for BOP, MLOP, SMS, Bingo, Berti, GBerti, BertiGO, IPStride, IPStrideSkipZero, IPCP; `BOPL2RocketConfig`, `MLOPL2RocketConfig` | — | `<Design>L1DBloomConfig` and `<Design>L1DBloom3LConfig` for the same ten; `BOPL2Bloom[3L]Config`, `MLOPL2Bloom[3L]Config` |
| stack | `DPC4StackRocketConfig` (Berti + Pythia + ANeLin) | `DPC4StackLargeBoomConfig` | `DPC4StackBloom3LConfig` |
| smoke | `StudyNextLineAllRocketConfig` (NextLine in all slots) | `StudyNextLineAllLargeBoomV3Config` | `StudyNextLineAllBloomConfig`, `StudyNextLineAllBloom3LConfig` |
| coherence | `StudyCoherenceNextLineQuadRocketConfig` (4 cores, NextLine in all slots; run `coherence-stress`) | `StudyCoherenceNextLineQuadSmallBoomConfig` (4 Small BOOMs) | — (to do) |

Run a config in Verilator:

```
cd sims/verilator
make CONFIG=IPCPL1DRocketConfig run-binary-fast BINARY=../../tests/build/pf-microbench.riscv LOADMEM=1
```

Builds need `firtool` on PATH or `FIRTOOL_BIN=...` (see Future steps, CIRCT). Prefetchers with large tables also need a big Java stack for MacroCompiler, for example `JAVA_TOOL_OPTIONS="-Xmx8G -Xss512M"`.

Unit-level checks run in a behavioural cache model (`src/test/scala/study/PFSim.scala`, `PFSanity.scala`): every catalog entry × level × canonical trace (stream, two strides, footprint, complex stride, random), reporting coverage and accuracy.

For a system-level smoke test, run `tests/pf-microbench.c`. It covers stream, stride, two-stride, footprint and pointer-chase kernels, checks results, and prints cycles per kernel.

## BOOM L1D notes

Stock BOOM only supports its own next-line prefetcher, so two changes in `generators/boom` (v3 and v4) make the D$ usable by a study prefetcher. Both apply only when `BoomStudyL1DPrefetcherKey` is set; without it BOOM is unchanged.

- **Prefetched lines are committed** (`lsu/mshrs.scala`, `commit_study_pf`). A prefetch has no entry in the MSHR's replay queue, so stock BOOM takes the "misspeculated, nothing to commit" exit and drops the refilled line. Prefetch-only MSHRs now write the line into the cache.
- **Prefetches cannot starve** (`lsu/dcache.scala`, `pfSteal`). The LSU outranks prefetches at the D$ port and requests it almost every cycle, so on the first BOOM runs only 26 prefetches entered during the whole stream kernel. A prefetch that has waited 4 cycles (`studyPfMaxWait`) now holds the LSU off for one cycle, a stall the LSU already handles.

Even with both changes, about half the prefetches that reach the D$ miss but get no MSHR and are dropped (Berti on `pf-microbench`: 20,188 of 38,044). Likely causes are all MSHRs busy or another MSHR holding the same set; the counters did not separate them. Rocket's L1D does not have these problems.

## Verification so far

All study configs elaborate to Verilog. Elaboration prints a `FLAG` line for each L2/LLC design that originally used a PC: SPP-PPF, Pythia, ANeLin and Bingo+.

**`tests/pf-microbench.c`** (Verilator, one core, cycles per kernel, lower is better; every run passed its result checks):

| Rocket | stream | stride5 | two-stride | footprint | chase |
|---|---|---|---|---|---|
| none | 585766 | 80597 | 124631 | 114268 | 324156 |
| NextLine, all slots | 242120 | 100695 | 111559 | 102209 | 226600 |
| IPCP L1D | 156897 | 34922 | 52092 | 70106 | 262255 |
| Berti L1D | 139461 | 19481 | 46111 | 37527 | 322916 |
| Bingo L1D | 181535 | 52443 | 66088 | 48081 | 317922 |
| MLOP L1D | 159197 | 81678 | 110422 | 116288 | 251065 |
| EDP L1D | 138314 | 19905 | 47680 | 51447 | 324769 |
| BOP L2 | 259793 | 83557 | 107313 | 105738 | 281816 |
| AMPM L2 | 381971 | 63658 | 99374 | 112738 | 256137 |
| SPP L2 | 248513 | 54862 | 87176 | 83568 | 309698 |
| SPP-PPF L2 | 245481 | 52804 | 84230 | 78929 | 310976 |
| Pythia L2 | 237631 | 86980 | 94625 | 100698 | 222080 |
| ANeLin LLC | 585766 | 80597 | 124631 | 114268 | 324156 |
| Bingo+ LLC | 369149 | 78128 | 103830 | 98528 | 278774 |
| DPC-4 stack | 140273 | 20026 | 54029 | 38305 | 222744 |

| BOOM v3 Large (8 MSHRs) | stream | stride5 | two-stride | footprint | chase |
|---|---|---|---|---|---|
| none | 153187 | 21491 | 45323 | 30100 | 302948 |
| NextLine, all slots | 151364 | 26490 | 59353 | 42291 | 207345 |
| IPCP L1D | 152601 | 21709 | 46708 | 33557 | 266892 |
| Berti L1D | 151789 | 21657 | 45739 | 30965 | 303791 |
| DPC-4 stack | 153120 | 21919 | 48211 | 36732 | 192575 |

How to read these:
- The kernels are short (about 1–4 M cycles in total). They show that each prefetcher is wired up and issues useful prefetches, not how the designs rank.
- **Rocket and BOOM appear to share a floor.** The best stream and stride5 times on both cores sit near about 140–150k and 20k cycles, which looks like a memory-system limit. That floor is inferred from these runs, not measured separately.
- **BOOM leaves little room on these kernels.** With 8 MSHRs, out-of-order overlap already brings BOOM close to that floor, so L1D prefetchers barely change stream, stride or footprint times, and extra prefetch traffic makes them worse. Only the pointer chase has room to improve.
- **ANeLin is identical to no prefetching** because it makes no decision within the run (see Known issues).
- **The chase kernel's nodes are laid out sequentially**, so the stream-like designs (Pythia, NextLine, IPCP) partly cover it.

**`tests/coherence-stress.c`** (4 harts; AMO counter, stripe rotation, false sharing, cross-hart ping-pong) passed on `ClusteredCoherencyRocketConfig`, `ClusteredCoherencySmallL2RocketConfig`, `StudyCoherenceNextLineQuadRocketConfig` and `StudyCoherenceNextLineQuadSmallBoomConfig` (the last two with prefetching in every slot).

**Unit level:** each ported design has a test in `src/test/scala/study` that runs canonical traces in the behavioural cache model and reports coverage and accuracy. `BertiTest`, `EDPTest` and `MLOPTest` gave identical results before and after their tables were moved to `WayMem` (a per-way storage layout that avoids a MacroCompiler stack overflow).

## BLOOM (BOOM v5 + MiracleGro)

BLOOM is ucb-bar chipyard `boomv5`'s `MegaBoomMGBigCacheConfig`: a MegaBoom v5 core (riscv-boom `boomv5`) with the MiracleGro design-space-exploration features, a 256-bit system bus, a 1 MiB 4-bank L2 and 64 GiB of DRAM. This setup takes it with these decisions:

| Part | Taken | Not taken |
|---|---|---|
| riscv-boom `boomv5` | the `boom.v5` core and its MiracleGro core features; the 3 upstream v3/v4 fixes | — |
| ucb-bar rocket-chip (boomv5 pin) | all of it; v5 needs its PTW leaf slots and L2-TLB superpage section | — |
| ucb-bar rocket-chip-inclusive-cache (boomv5 pin) | nothing | RRIP, EarlyAcquire, ResponseBypass, L2PageAhead, L2 perf counters and timing hardening. They were built for a last-level L2 and are untested with this cache's outer probes; compare separately later. |
| ucb-bar chipyard `boomv5` | v5 configs and tile glue, `MemIdPool`, `LowLatencyMissPath` (core part), StreamAhead, FireSim v5 support, `TLBusTracer` (present, unused) | MiracleGro's L2 fragments; the L2 outer-buffer part of `LowLatencyMissPath` (now `l2OuterBuffer = None`); the L2 counter link (the core's L2 counter inputs read zero) |
| ucb-bar bar-fetchers (boomv5 pin) | StreamAhead, `TLPrefetcher` fixes | — |

Study configs (`PrefetcherStudyConfigs.scala`):

- `StudyBaseBloomConfig`: two levels, as BLOOM ships (L1 → 1 MiB LLC). Slots: L1D and the tile port into the LLC.
- `StudyBaseBloom3LConfig`: the same core and bus in the study hierarchy (L1 → private 256 KiB L2 → 1 MiB L3). Slots: L1D, L2, LLC.
- `BloomReferenceConfig`: BLOOM with its own prefetchers, two levels, no instrumentation.
- In the study bases BLOOM's own L1D prefetchers (next-line, L1DStreamFill, StreamFillPort) and StreamAhead are off (`WithoutBoomV5L1DPrefetchers`); its L1I prefetch stays. The L1D keeps BLOOM's 16 MSHRs.
- TMA, pipeline-trace and perf-counter instrumentation is available (`boom.v5.common.WithBoomTMACounters` and others) but not used.

The v5 D$ gets the same study L1D hook as v3/v4: prefetch-only MSHRs install the line (v5's `park_ok` path), and a prefetch that has waited 4 cycles holds the LSU off for one cycle.

**`tests/pf-microbench.c` on BLOOM** (Verilator, one core, cycles per kernel, lower is better; every run passed its result checks):

| BLOOM, 2 levels | stream | stride5 | two-stride | footprint | chase |
|---|---|---|---|---|---|
| none (`StudyBaseBloomConfig`) | 21686 | 3389 | 5895 | 7781 | 73914 |
| BLOOM's own prefetchers (`BloomReferenceConfig`) | 24832 | 3407 | 10367 | 9183 | 79769 |
| Berti L1D | 21596 | 3392 | 5919 | 7781 | 74422 |
| IPCP L1D | 22411 | 3924 | 6510 | 8072 | 73822 |
| NextLine, all slots | 30874 | 8948 | 13320 | 9389 | 74973 |

| BLOOM, 3 levels | stream | stride5 | two-stride | footprint | chase |
|---|---|---|---|---|---|
| none (`StudyBaseBloom3LConfig`) | 49016 | 7928 | 16982 | 11300 | 154856 |
| Berti L1D | 48833 | 7873 | 17165 | 11290 | 154841 |
| DPC-4 stack | 65555 | 9678 | 24995 | 16413 | 101892 |
| NextLine, all slots | 84270 | 15322 | 34449 | 29678 | 115951 |

How to read these:
- **BLOOM is about 7–8× faster than BOOM v3 Large** on these kernels (stream 21.7k vs 153k cycles with no prefetching).
- **On two levels, no prefetcher beats having none.** Stream moves 8192 lines in 21.7k cycles, about 2.6 cycles per line, where one line takes 2 beats on the 256-bit bus. The base is already close to bus bandwidth, so prefetch traffic competes with demand misses. NextLine in every slot is the worst case (up to +164%). BLOOM's own prefetchers are also slower than none here, presumably because they target longer workloads.
- **On three levels, only the pointer chase gains.** The cluster L2 hop makes the base 2–3× slower than two levels. The DPC-4 stack cuts the chase by 34% and NextLine by 25%, both likely through their L2/LLC prefetches, while both slow the streaming kernels by 22–163%.
- **Berti has no effect on BLOOM at either depth.** Whether it issues too few prefetches or issues them too late has not been checked yet (see Future steps).
- **IPCP's small slowdowns may come partly from `pfSteal`**, which costs more on a core that keeps the D$ port busy (see Future steps, item 10).
- These kernels are too short and too bandwidth-bound to rank prefetchers on BLOOM; the longer benchmarks are needed for that.

## Known issues

- **Merged demands count as prefetch fills.** In the Rocket L1D `FillTracker`, the source ID is bound to the access recorded when the Acquire leaves the cache. If a demand access merges into a prefetch that is already in flight, the fill is still reported with `prefetch = true`. The original EDP counts that case as a demand fill and trains on it, so EDP (and Berti) train slightly less here than in ChampSim.
- **Prefetch fills carry the trigger's PC, approximately.** Prefetch requests carry no PC, so the Rocket wrapper tags each one with the PC of the most recent training access. That is normally the access that triggered it.
- **Berti's history is shallow for very fast streams.** With 16 history ways it finds no timely delta when the stream needs about 30 lines of lookahead; `histWays = 32` should fix this for about +0.75 KiB. Its 16×16 coverage compare in one cycle may also be a timing path.
- **IPCP's region detector (RST) is reconstructed from memory.** The rules for its global-stream region table were rebuilt from the ISCA'20 paper, which was not among the local sources. The 64-entry, direct-mapped IP table aliases in the expected way.
- **EDP zero-delta rule.** The paper and the reference code disagree on when to add a zero delta. The port follows the code; `EDPParams(paperZeroDelta = true)` gives the paper's behaviour.
- **EDP warm-up and delta limits.** EDP needs a 16-training confidence epoch per delta, so it warms up slowly. Its ±127-line delta limit also means it learns nothing on fast footprint or stride-5 traces in PFSim. Both are faithful to the original.

- **No bandwidth signal.** Pythia always uses its low-bandwidth rewards and its fallback. When every Q-value is ≤ 0 it takes action +1, so on unpredictable traffic it behaves like next-line rather than going quiet. This matches the reference code.
- **Pythia on the footprint trace.** In PFSim, Pythia issues on the footprint trace but none of those prefetches are useful. This is under investigation.
- **ANeLin decision delay and latency threshold.** With the published counter sizes, ANeLin needs more than 16k sampler evictions before its first decision, so it is silent in short runs. `missLatencyThresh` must sit above the LLC hit latency as seen from the cluster port; the study configs set it explicitly.
- **Bingo/Bingo+ generation timeout.** Neither design sees evictions, so a generation ends after `genTimeoutFills` fills without an access to the region (or on an AT eviction). The defaults are 512 for a 32 KiB L1D and 8192 for a 512 KiB LLC; match them to the real cache size.
- **Triggering without hit/miss information.** The L2/LLC adapters and the L1D interface do not say whether an access hit. Designs that trigger on misses (BOP, AMPM, ANeLin, MLOP) therefore trigger on every access, or on lines their own state says are new. This raises their prefetch rate compared with the originals.
- **L1-level prefetches only.** No slot can choose a lower fill level. Lower-level prefetches that the originals send to L2 or the LLC (Berti's L2 deltas, Bingo's 25–75% votes, MLOP's L2 offsets, EDP's L2 deltas) are dropped or off by default.

## Future steps

1. **Longer benchmarks.** Run SPEC CPU2017 (SimPoints or short regions), GAP and the DPC traces' workloads on FireSim or long Verilator runs. Report IPC, coverage, accuracy, and L2/LLC traffic per prefetcher and per level. The microbenchmark only checks for correctness and gives a sanity number.
2. **BLOOM.** Study bases, the v5 L1D hook and `pf-microbench` results are in (see BLOOM above). Still to do: a 4-core BLOOM coherence check, the longer benchmarks on BLOOM (needed to rank prefetchers there), and per-prefetcher issue/useful counts on BLOOM, starting with why Berti has no effect.
3. **More MSHRs for headroom.** With 8 L1D MSHRs, BOOM already sits near the memory-system floor on `pf-microbench`, and about half its L1D prefetches are dropped for lack of an MSHR. Raise L1D MSHRs (and the L2/LLC MSHR counts where they limit) so prefetchers have room to show differences, and sweep the count to pick the study default.
4. **PC piping to L2/LLC.** Carry the requesting PC (or a hashed PC) in a TileLink user field: core → L1D MSHR → tile port → cluster L2 → cluster port. This lets us run the PC-based designs in their original form and measure how much each proxy costs. It also gives a data point for the "PC below L1 is unrealistic" case: it costs wires, MSHR state, and metadata in every cache level.
5. **BertiGO extras.** Port the DPC-4 BertiGO additions on top of Berti.
6. **Triangel.** Temporal prefetching at L2 that needs metadata stored in a partition of the LLC. That requires a way-partitioning hook in InclusiveCache; deferred.
7. **HPAC / FDP.** These are feedback throttling controllers rather than prefetchers. They need accuracy, lateness and pollution counters from the caches, exported to a controller that sets each prefetcher's degree. Deferred until the base prefetchers are stable.
8. **CIRCT.** Run `build-setup.sh` step 10 (CIRCT install). Builds currently use `FIRTOOL_BIN=.../v80-chipyard/.conda-env/bin/firtool` (1.75.0).
9. **Shuttle (and other cores).** Only Rocket drives `HasCorePCHint`; Shuttle needs the same side-band.
10. **Prefetch-port arbitration on BLOOM.** Compare our starvation guard (`pfSteal`) with MiracleGro's `StreamFillPort` (stream fills probe a private tag copy and take a lowest-priority MSHR input) for study prefetchers.
11. **MiracleGro's L2 features.** Evaluate ucb-bar's rocket-chip-inclusive-cache (RRIP, EarlyAcquire, ResponseBypass, L2PageAhead, counters) as a separate baseline, in a separate checkout, before deciding whether to port any of it onto the clustered-coherency cache.
12. **Bus tracing.** `TLBusTracer` / `WithTileBusTracer` came with boomv5. Look at whether it, or a different implementation of our own, fits the study's L2/LLC traffic analysis.
13. **More SRAM ports.** Every port keeps each SRAM at one read and one write port (Pythia: two reads, one write), and several lose work to that limit. From the deviation notes in each header (not yet measured), the expected benefit of more ports is:
    - **SPP-PPF (high):** the original walks the whole lookahead path per access; ours walks one depth per cycle plus one cycle per qualifying way, skips the lookahead when a newer access is waiting, and drops accesses when its 4-entry queue is full.
    - **MLOP (medium–high):** triggers that arrive while the 5-cycle scoring engine is busy are not scored, and a new access does not prefetch while the previous one is still issuing.
    - **Bingo (medium):** trigger lookups and generation inserts share the PHT's read port; inserts are dropped when their 4-entry queue is full, and a lookup that cannot start is replaced by the next trigger.
    - **EDP (medium):** one delta per cycle through one engine with dropping job queues; a clear that collides with a fill on the single write port is dropped. Needs a second write port, not just reads.
    - **ANeLin (low–medium):** the sampler reads two sets per access over 3 cycles and skips training for accesses arriving meanwhile; it samples anyway.
    - **Berti (low–medium):** 2-cycle training plus one cycle per new delta, with 2-entry event queues that drop in miss bursts.
    - **Pythia (low):** a third read port would make training single-cycle; jobs drop only above about one access per 3 cycles.
    - **AMPM, BOP (low):** limited by issue width (one candidate per cycle) and a one-pop-per-cycle delay queue, not SRAM ports. **IPCP, NextLine:** registers only.

    Duplicating an SRAM adds read ports only (every copy takes every write); that covers all of the above except EDP. Drops will be more frequent on BLOOM's higher access rate. Measure first: Pythia, ANeLin and Berti already count their drops.
