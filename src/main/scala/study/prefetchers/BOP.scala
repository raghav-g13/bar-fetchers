// Best-Offset Prefetcher (BOP)
//
// Citation: P. Michaud, "Best-Offset Hardware Prefetching", HPCA 2016; DPC-2 winner
//   ("A Best-Offset Prefetcher", 2nd Data Prefetching Championship, 2015).
// Ported from: the DPC-2 submission source dpc2_michaud.c (submission ID 3).
//
// Mechanism (as in the source):
//   - On every triggering access X the prefetcher issues one prefetch X+D (D = current best
//     offset), if X+D is in the same 4 KiB page, and pushes X into a delay queue.
//   - Recent-requests (RR) table, two direct-mapped banks of 2^RRINDEX tags (RRTAG bits):
//       "right" bank: written on a fill of a prefetched line Y with Y-D (or with Y itself on every
//                    fill while prefetching is off, D = 0);
//       "left" bank : written with X when X leaves the delay queue (DELAY cycles after the access).
//   - Learning: one offset of the list is tested per triggering access: score[d]++ if X-d hits
//     the RR table (same page). A phase ends after ROUND_MAX rounds or when a score reaches
//     SCORE_MAX; the best offset becomes D (D = 0, prefetch off, if best score <= BAD_SCORE).
//   - Offset list: the 46 offsets of the DPC-2 source, i.e. +-(2^i 3^j 5^k) up to 40 lines.
//     (The HPCA paper lists positive offsets up to 256; with physical addresses and 4 KiB pages
//     only |d| < 64 can be useful, which is exactly why the DPC-2 version uses this list.)
//
// Structures and storage (defaults):
//   RR table   : 2 x 64 x 12 bits                      = 1536 bits
//   delay queue: 15 x (18 + 12 + 1) bits + 2 x 4 ptr   =  473 bits
//   scores     : 46 x 5 + max 5 + best 7 + round 7 + p 6 =  255 bits
//   offset reg : 7 bits
//   total ~ 2271 bits (~284 B). (The source also has 2048 prefetch bits in the L2 tag array and
//   a 42-bit throttle; neither exists here, see deviations.) All small: Reg / Reg(Vec).
//
// PC: not used (designed as a PC-free L2 prefetcher). No proxy needed.
//
// Deviations from the original:
//   1. Trigger: the source trains and prefetches on L2 misses and on L2 hits to prefetched lines
//      (per-line "prefetch bit" in the L2 tags). At our L2 attachment point the access stream
//      is the L1D miss stream and the L2 hit/miss outcome is not known at access time, so every
//      access triggers (superset of the original trigger set; L2 hits on non-prefetched lines are
//      extra triggers). The L2 per-line prefetch bits (2048 bits) are therefore not modelled.
//   2. Prefetch throttling (MSHR-occupancy threshold, LLC access-rate gauge, the FILL_LLC fallback)
//      is DPC-2-simulator specific (the author says so in the source) and is not implemented:
//      a prefetch is always issued when D != 0 and X+D is in the page; back-pressure from the
//      output queue is the only throttle. knob_small_llc / knob_low_bandwidth: BAD_SCORE = 1.
//   3. The delay queue pops at most one entry per cycle (the source pops all ready entries in a
//      DPC-2 "operate" call); on push into a full queue the head is written to the left bank, as
//      in the source. Time stamps use the low TIME_BITS of the cycle counter, as in the source.
//   4. RR bank writes from a fill and from the delay queue go to different banks, so both can
//      happen in one cycle; nothing is lost.
//   5. Fill-time "prefetch" flag: io.fill.bits.prefetch (HintAck for our prefetch) is used where
//      the source uses the L2 fill's prefetch flag.

package barf.study

import chisel3._
import chisel3.util._

case class BOPParams(
  offsets: Seq[Int] = Seq(1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 7, -7, 8, -8, 9, -9, 10, -10,
    11, -11, 12, -12, 13, -13, 14, -14, 15, -15, 16, -16, 18, -18, 20, -20, 24, -24, 30, -30,
    32, -32, 36, -36, 40, -40),
  defaultOffset: Int = 1,
  scoreMax: Int = 31,
  roundMax: Int = 100,
  badScore: Int = 1,
  rrIndexBits: Int = 6,
  rrTagBits: Int = 12,
  delayQSize: Int = 15,
  delay: Int = 60,
  timeBits: Int = 12
) extends StudyPrefetcherParams {
  val name = "BOP"
  val designedFor: Set[PFLevel] = Set(PFLevel.L2)
  val usesPC = false
  def build(g: PFGeometry) = new BOPPrefetcher(this, g)
  def storageBits: Int = {
    val n = offsets.size
    2 * (1 << rrIndexBits) * rrTagBits +
      delayQSize * (rrIndexBits + rrTagBits + timeBits + 1) + 2 * log2Ceil(delayQSize) +
      n * log2Ceil(scoreMax + 1) + log2Ceil(scoreMax + 1) + 7 + log2Ceil(roundMax + 1) + log2Ceil(n) + 7
  }
}

class BOPPrefetcher(p: BOPParams, g: PFGeometry) extends StudyPrefetcher(g) {
  val nOff = p.offsets.size
  val offW = 8 // signed offset register width (7 bits + sign margin)
  val lineW = g.lineBits
  val pageLineBits = g.pageOffBits
  val scoreW = log2Ceil(p.scoreMax + 1)

  println(s"[barf.study] BOP storage estimate: ${p.storageBits} bits (${p.storageBits / 8} B)")

  def samePage(a: UInt, b: UInt): Bool = (a >> pageLineBits) === (b >> pageLineBits)
  def addOff(line: UInt, off: SInt): UInt = (line + off.pad(lineW).asUInt)(lineW - 1, 0)
  def subOff(line: UInt, off: SInt): UInt = (line - off.pad(lineW).asUInt)(lineW - 1, 0)
  def trunc(x: UInt, n: Int): UInt = x(n - 1, 0)

  // ---------------------------------------------------------------- RR table
  val rrSize = 1 << p.rrIndexBits
  // the source zero-initialises the RR table
  val rrLeft = RegInit(VecInit(Seq.fill(rrSize)(0.U(p.rrTagBits.W))))
  val rrRight = RegInit(VecInit(Seq.fill(rrSize)(0.U(p.rrTagBits.W))))
  // the hashes look at line-address bits above the index; pad so narrow addresses still work
  def wide(l: UInt): UInt = l.pad(3 * p.rrIndexBits + p.rrTagBits)
  def rrTag(l: UInt): UInt = trunc(wide(l) >> p.rrIndexBits, p.rrTagBits)
  def rrIdxL(l: UInt): UInt = trunc(wide(l) ^ (wide(l) >> p.rrIndexBits), p.rrIndexBits)
  def rrIdxR(l: UInt): UInt = trunc(wide(l) ^ (wide(l) >> (2 * p.rrIndexBits)), p.rrIndexBits)
  def rrHit(l: UInt): Bool = rrLeft(rrIdxL(l)) === rrTag(l) || rrRight(rrIdxR(l)) === rrTag(l)

  // ---------------------------------------------------------------- prefetch offset and scores
  val offsetTab = VecInit(p.offsets.map(_.S(offW.W)))
  val prefetchOffset = RegInit(p.defaultOffset.S(offW.W))
  val scores = RegInit(VecInit(Seq.fill(nOff)(0.U(scoreW.W))))
  val maxScore = RegInit(0.U(scoreW.W))
  val bestOffset = RegInit(0.S(offW.W))
  val round = RegInit(0.U(log2Ceil(p.roundMax + 1).W))
  val ptr = RegInit(0.U(log2Ceil(nOff).W))

  // ---------------------------------------------------------------- delay queue
  val dqLine = Reg(Vec(p.delayQSize, UInt((p.rrIndexBits + p.rrTagBits).W)))
  val dqTime = Reg(Vec(p.delayQSize, UInt(p.timeBits.W)))
  val dqValid = RegInit(VecInit(Seq.fill(p.delayQSize)(false.B)))
  val dqHead = RegInit(0.U(log2Ceil(p.delayQSize).W))
  val dqTail = RegInit(0.U(log2Ceil(p.delayQSize).W))
  def incr(x: UInt): UInt = Mux(x === (p.delayQSize - 1).U, 0.U, x + 1.U)
  val now12 = trunc(now, p.timeBits)
  val headReady = dqValid(dqHead) &&
    trunc(now12 - dqTime(dqHead), p.timeBits) >= p.delay.U

  // ---------------------------------------------------------------- access path
  val acc = io.access
  val X = acc.bits.line(lineW - 1, 0)
  val doPush = WireDefault(false.B)

  // learning: test offset[ptr]
  val testOff = offsetTab(ptr)
  val testLine = subOff(X, testOff)
  val hitTest = samePage(X, testLine) && rrHit(testLine)
  when (acc.valid) {
    val newScore = scores(ptr) + 1.U
    val curMax = WireDefault(maxScore)
    val curBest = WireDefault(bestOffset)
    when (hitTest) {
      scores(ptr) := newScore
      when (newScore >= maxScore) {
        curMax := newScore
        curBest := testOff
      }
    }
    maxScore := curMax
    bestOffset := curBest
    val lastOfRound = ptr === (nOff - 1).U
    val newRound = round + 1.U
    val phaseEnd = lastOfRound && (curMax === p.scoreMax.U || newRound === p.roundMax.U)
    when (phaseEnd) {
      prefetchOffset := Mux(curMax <= p.badScore.U, 0.S,
        Mux(curBest =/= 0.S, curBest, p.defaultOffset.S(offW.W)))
      scores.foreach(_ := 0.U)
      maxScore := 0.U
      bestOffset := 0.S
      round := 0.U
      ptr := 0.U
    } .otherwise {
      when (lastOfRound) { round := newRound }
      ptr := Mux(lastOfRound, 0.U, ptr + 1.U)
    }
  }

  // issue: one prefetch X+D (same page) per triggering access
  val out = Module(new PFOutput(g))
  val pfLine = addOff(X, prefetchOffset)
  val offOn = prefetchOffset =/= 0.S
  val issue = acc.valid && offOn && samePage(X, pfLine)
  // offset off: push X for learning only; offset on and in page: push X and prefetch
  doPush := acc.valid && (!offOn || samePage(X, pfLine))
  out.io.in.valid := issue
  out.io.in.bits.addr := Cat(pfLine, 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := true.B
  out.io.base.bits := acc.bits.addr
  io.req <> out.io.out

  // delay queue push / pop (one left-bank write per cycle)
  val full = dqValid(dqTail)
  val popHead = headReady || (doPush && full)
  when (popHead) {
    val hl = dqLine(dqHead)
    rrLeft(rrIdxL(hl)) := rrTag(hl)
    dqValid(dqHead) := false.B
    dqHead := incr(dqHead)
  }
  when (doPush) {
    dqLine(dqTail) := trunc(X.pad(p.rrIndexBits + p.rrTagBits), p.rrIndexBits + p.rrTagBits)
    dqTime(dqTail) := now12
    dqValid(dqTail) := true.B
    dqTail := incr(dqTail)
  }

  // ---------------------------------------------------------------- fill path (right bank)
  val Y = io.fill.bits.line(lineW - 1, 0)
  val baseY = subOff(Y, prefetchOffset)
  when (io.fill.valid && (io.fill.bits.prefetch || !offOn) && samePage(Y, baseY)) {
    rrRight(rrIdxR(baseY)) := rrTag(baseY)
  }
}
