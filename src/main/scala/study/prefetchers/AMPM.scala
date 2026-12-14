// Access Map Pattern Matching prefetcher (AMPM)
//
// Citation: Y. Ishii, M. Inaba, K. Hiraki, "Access Map Pattern Matching Prefetch: Optimization
//   Friendly Method", 1st Data Prefetching Championship (DPC-1), 2009 (winner); also
//   "Access map pattern matching for data cache prefetch", ICS 2009.
// Ported from: the DPC-1 paper text (no reference source code). Fresh implementation; the older
//   barf/AMPM.scala in this repo was not reused.
//
// Mechanism (paper sections 2.2-2.4, 3):
//   - Memory access map table: fully-associative (CAM), LRU-replaced "hot zones"; each zone keeps
//     a 2-bit state per line: Init, Prefetch, Access, Success.
//     Demand access: Init->Access, Prefetch->Success. Prefetch issued: Init->Prefetch.
//   - On each demand access at line offset o, the pattern-matching detectors test every stride k
//     in parallel: forward candidate o+k if lines o-k and o-2k are Access/Success and o+k is Init;
//     backward candidate o-k if o+k and o+2k are Access/Success and o-k is Init.
//   - Priority encoders pick the candidates nearest to o first (forward before backward on a tie)
//     and issue up to `degree` of them. A new demand access discards the previous candidates
//     (paper section 3.3, pipelined generator).
//   - Adaptive degree (section 2.4): degree = memory latency / zone access interval, i.e. the
//     largest d <= maxDegree with d * interval <= latency, where interval comes from a per-zone
//     access counter and interval timer, and latency is a running average of demand fill latency.
//   - "When the number of Success states in the map is larger than that of Prefetch, the
//     prefetcher uses the Prefetch states as Access or Success" (evaluated per zone).
//
// Structures and storage (defaults, 32-bit physical addresses):
//   zones = 64 (Reg CAM for tags; maps in a 64 x 128-bit SyncReadMem), zone = 4 KiB page = 64 lines
//   per zone: valid 1 + tag 20 + map 64x2 + LRU stamp 32 + interval timer 18 + access counter 4
//            = 203 bits; x64 = 12992 bits
//   + candidate regs 62 + issue FSM ~40 + latency average 16 -> ~13.1 Kbits (~1.64 KiB)
//
// PC: not used (the design is explicitly PC-free). No proxy needed.
//
// Deviations from the original:
//   1. Zone size: the paper uses 16 KiB zones (256 lines) and concatenates 3 neighbouring zones
//      for matching. With physical addresses prefetches may not leave the 4 KiB page, so a zone is
//      one page (64 lines), no concatenation is needed, and strides are k = 1..31 (every stride
//      for which o-2k and o+k both fit in the page). The zone count (52 in the paper) is 64,
//      covering 256 KiB; it is a parameter.
//   2. Adaptive degree: the paper names the inputs (access-frequency counter, interval timer,
//      memory latency) but not the exact arithmetic. Here: interval = elapsed/count over a window
//      that is halved when the 4-bit counter saturates; degree = max d in [1, maxDegree] with
//      d * elapsed <= latency * count (no divider). Latency = EWMA (1/8) of demand fill latency
//      (io.fill, prefetch = false), initialised to `initLatency`.
//   3. Not implemented: degree restriction from L2 conflict misses and from map-table conflict
//      misses (section 2.4 items 2-3). Item 2 needs L2 miss information at access time, which the
//      L2 attachment point does not provide (accesses are L1 misses, hit/miss unknown). Item 3's
//      policy is not specified in the paper. `maxDegree` (default 8) caps the adaptive degree instead.
//   4. The adaptive stream prefetcher used at L1 in the DPC-1 entry (section 4.1) and the extra
//      32-entry prefetch MSHR (section 4.2) are outside the L2 prefetcher and are not modelled.
//   5. Candidates are issued one per cycle (the paper's generator makes two per cycle). The map
//      table is a SyncReadMem read in the access cycle; matching happens one cycle later.
//   6. LRU uses a per-zone last-touch time stamp (paper: 6-bit LRU status).

package barf.study

import chisel3._
import chisel3.util._

case class AMPMParams(
  zones: Int = 64,
  maxDegree: Int = 8,
  initLatency: Int = 200,
  timerBits: Int = 18,
  counterBits: Int = 4
) extends StudyPrefetcherParams {
  val name = "AMPM"
  val designedFor: Set[PFLevel] = Set(PFLevel.L2)
  val usesPC = false
  def build(g: PFGeometry) = new AMPMPrefetcher(this, g)
  def storageBits(g: PFGeometry): Int = {
    val lines = 1 << g.pageOffBits
    zones * (1 + g.pageNumBits + 2 * lines + 32 + timerBits + counterBits) + 2 * (lines - 2) + 40 + 16
  }
}

object AMPMState {
  val Init = 0.U(2.W)
  val Prefetch = 1.U(2.W)
  val Access = 2.U(2.W)
  val Success = 3.U(2.W)
}

class AMPMPrefetcher(p: AMPMParams, g: PFGeometry) extends StudyPrefetcher(g) {
  import AMPMState._
  val N = 1 << g.pageOffBits        // lines per zone (64)
  val K = N / 2 - 1                 // strides 1..31
  val zW = log2Ceil(p.zones)
  println(s"[barf.study] AMPM storage estimate: ${p.storageBits(g)} bits (${p.storageBits(g) / 8} B)")

  // ---------------------------------------------------------------- memory access map table
  // tags, LRU and frequency state in registers (CAM); the 2-bit maps in a SyncReadMem indexed by
  // the matching entry (stage 0: CAM match + map read; stage 1: pattern match + map write)
  val valid = RegInit(VecInit(Seq.fill(p.zones)(false.B)))
  val tags = Reg(Vec(p.zones, UInt(g.pageNumBits.W)))
  val maps = SyncReadMem(p.zones, Vec(N, UInt(2.W)))
  val stamp = Reg(Vec(p.zones, UInt(32.W)))               // LRU
  val winStart = Reg(Vec(p.zones, UInt(p.timerBits.W)))   // interval timer
  val count = Reg(Vec(p.zones, UInt(p.counterBits.W)))    // access counter
  val now18 = now(p.timerBits - 1, 0)

  // ---------------------------------------------------------------- latency average (x8 fixed point)
  val lat8 = RegInit((p.initLatency * 8).U(19.W))
  when (io.fill.valid && !io.fill.bits.prefetch) {
    lat8 := lat8 - (lat8 >> 3) + io.fill.bits.latency
  }
  val latency = lat8 >> 3

  // ---------------------------------------------------------------- stage 0: lookup
  val acc = io.access
  val page = acc.bits.page
  val off = acc.bits.pageOff
  val hitVec = VecInit((0 until p.zones).map(i => valid(i) && tags(i) === page))
  val hit = hitVec.asUInt.orR
  val hitIdx = OHToUInt(hitVec)
  val anyInvalid = !valid.asUInt.andR
  val firstInvalid = PriorityEncoder(valid.map(!_))
  // oldest stamp (pairwise min tree)
  val lruIdx = stamp.zipWithIndex.map { case (s, i) => (s, i.U(zW.W)) }.reduce { (a, b) =>
    val takeA = a._1 <= b._1
    (Mux(takeA, a._1, b._1), Mux(takeA, a._2, b._2))
  }._2
  val zIdx = Mux(hit, hitIdx, Mux(anyInvalid, firstInvalid, lruIdx))

  // adaptive degree
  val elapsed = Mux(hit, now18 - winStart(zIdx), 0.U)
  val cntNew = Mux(hit, count(zIdx) + 1.U, 1.U) // counter value including this access (saturating below)
  val cntSat = Mux(hit && count(zIdx) === ((1 << p.counterBits) - 1).U, count(zIdx), cntNew)
  val budget = latency * cntSat
  val fits = (1 to p.maxDegree).map(d => (elapsed * d.U) <= budget)
  val degree = PriorityMux(fits.reverse :+ true.B, ((1 to p.maxDegree).reverse :+ 1).map(_.U(log2Ceil(p.maxDegree + 1).W)))

  val rowRead = maps.read(zIdx, acc.valid)
  when (acc.valid) {
    when (!hit) {
      valid(zIdx) := true.B
      tags(zIdx) := page
      winStart(zIdx) := now18
      count(zIdx) := 1.U
    } .otherwise {
      when (count(zIdx) === ((1 << p.counterBits) - 1).U) {
        // halve the window: counter and elapsed time
        count(zIdx) := (count(zIdx) >> 1) + 1.U
        winStart(zIdx) := winStart(zIdx) + (elapsed >> 1)
      } .otherwise {
        count(zIdx) := cntNew
      }
    }
    stamp(zIdx) := now
  }
  val s1v = RegNext(acc.valid, false.B)
  val s1hit = RegEnable(hit, acc.valid)
  val s1z = RegEnable(zIdx, acc.valid)
  val s1off = RegEnable(off, acc.valid)
  val s1page = RegEnable(page, acc.valid)
  val s1deg = RegEnable(degree, acc.valid)

  // ---------------------------------------------------------------- issue state
  val pend = RegInit(0.U((2 * K).W))
  val pendValid = RegInit(false.B)        // pendRow holds the newest copy of zone pendZone
  val pendZone = Reg(UInt(zW.W))
  val pendRow = Reg(Vec(N, UInt(2.W)))
  val pendPage = Reg(UInt(g.pageNumBits.W))
  val pendOff = Reg(UInt(g.pageOffBits.W))
  val left = RegInit(0.U(log2Ceil(p.maxDegree + 1).W))

  // ---------------------------------------------------------------- stage 1: pattern matching
  val map = Mux(!s1hit, VecInit(Seq.fill(N)(Init)), Mux(pendValid && pendZone === s1z, pendRow, rowRead))
  val nS = PopCount(map.map(_ === Success))
  val nP = PopCount(map.map(_ === Prefetch))
  val pfAsAccess = nS > nP
  val accBits = VecInit(map.map(s => s === Access || s === Success || (pfAsAccess && s === Prefetch))).asUInt
  val initBits = VecInit(map.map(_ === Init)).asUInt
  // align so that line `off` sits at bit N; out-of-zone positions read as 0 (not accessed, not Init)
  def align(x: UInt): UInt = ((x.pad(2 * N) << N) >> s1off)(2 * N - 1, 0)
  val ya = align(accBits)
  val yi = align(initBits)
  val fwd = (1 to K).map(k => ya(N - k) && ya(N - 2 * k) && yi(N + k))
  val bwd = (1 to K).map(k => ya(N + k) && ya(N + 2 * k) && yi(N - k))
  // nearest first: +1, -1, +2, -2, ...
  val candidates = VecInit((0 until K).flatMap(i => Seq(fwd(i), bwd(i)))).asUInt
  // the touched line moves Init->Access / Prefetch->Success
  val cur = map(s1off)
  val newState = Mux(cur === Prefetch || cur === Success, Success, Access)
  val newRow = VecInit((0 until N).map(i => Mux(s1off === i.U, newState, map(i))))

  val out = Module(new PFOutput(g))
  val sel = PriorityEncoder(pend)
  val selK = (sel >> 1) +& 1.U
  val selBwd = sel(0)
  val pfOff = Mux(selBwd, pendOff - selK, pendOff + selK)(g.pageOffBits - 1, 0)
  val issuing = !s1v && left =/= 0.U && pend =/= 0.U
  out.io.in.valid := issuing
  out.io.in.bits.addr := Cat(pendPage, pfOff, 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := true.B
  out.io.base.bits := Cat(pendPage, pendOff, 0.U(g.offBits.W))
  io.req <> out.io.out

  when (s1v) {
    maps.write(s1z, newRow)
    // new candidates replace the previous ones (paper 3.3)
    pend := candidates
    pendValid := true.B
    pendZone := s1z
    pendRow := newRow
    pendPage := s1page
    pendOff := s1off
    left := s1deg
  } .elsewhen (issuing && out.io.in.ready) {
    pend := pend & ~UIntToOH(sel, 2 * K)
    left := left - 1.U
    // Init -> Prefetch
    val row = VecInit((0 until N).map(i => Mux(pfOff === i.U, Prefetch, pendRow(i))))
    pendRow := row
    maps.write(pendZone, row)
  }
}
