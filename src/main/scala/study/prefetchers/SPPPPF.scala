// Signature Path Prefetcher (SPP) and SPP + Perceptron Prefetch Filter (SPP-PPF)
//
// Citations:
//   SPP:     J. Kim, S. H. Pugsley, P. V. Gratz, A. L. N. Reddy, C. Wilkerson, Z. Chishti,
//            "Path Confidence based Lookahead Prefetching", MICRO 2016.
//   SPP-PPF: E. Bhatia, G. Chacon, S. Pugsley, E. Teran, P. V. Gratz, D. A. Jimenez,
//            "Perceptron-Based Prefetch Filtering", ISCA 2019 (DPC-3 entry, team 12).
// Ported from:
//   SPPPPFParams: DPC-3 team 12 source, enhancing/team_12.l2c_pref (SPP + PPF, L2).
//   SPPParams:    ChampSim spp_dev as embedded in the DPC-3 T-SKID entry (spp.021.l2c_pref);
//                 the plain-SPP baseline (PF_THRESHOLD 25, FILL_THRESHOLD 90, PT_SET 512).
//
// Mechanism (both):
//   - Signature table (ST): per physical page, last line offset and a 12-bit signature
//     sig' = (sig << 3) ^ sigDelta(delta) (7-bit sign-magnitude delta).
//   - Pattern table (PT): per signature (hashed set), 4 (delta, c_delta) ways and a c_sig counter;
//     counters halve when c_sig saturates. Trained with (last_sig, delta) on every access.
//   - Lookahead: from the current signature, read PT; confidence of a way is
//     c_delta/c_sig at depth 0, and alpha * c_delta/c_sig * path_conf at depth > 0 (alpha = global
//     prefetch accuracy useful/issued). Follow the most confident way, update signature and base,
//     repeat while some candidate qualifies.
//   - Prefetch filter (1024-entry quotient/remainder table): drops redundant prefetches, marks
//     useful on demand hits, and drives the global accuracy counters.
//   - Global history register (GHR, 8 entries): lookahead candidates that would cross the page
//     are remembered (signature, confidence, target offset, delta) and used to bootstrap the
//     signature of a new page whose first access hits that offset. No cross-page prefetch is
//     ever issued, so this is legal with physical addresses; kept as in the source.
//   SPP: issue if conf >= PF_THRESHOLD (25); into L2 if conf >= FILL_THRESHOLD (90), else LLC.
//   SPP-PPF: every SPP candidate with conf > 0 is scored by a hashed perceptron (sum of one 5-bit
//     weight per feature table); sum >= TH_HI (-5) -> L2 prefetch, TH_LO (-15) <= sum < TH_HI ->
//     LLC prefetch, else rejected. Accepted L2 prefetches are logged with their features in the
//     prefetch table (the filter), rejected ones in a 1024-entry reject table. Training: demand
//     hit on a logged prefetch -> positive; demand hit on a rejected candidate -> negative
//     (should have prefetched); eviction of an unused prefetch -> negative. Per-page-count limit
//     num_pf < PQ_SIZE / distinct_pages(last 6 accesses).
//
// PC usage (SPP-PPF only; plain SPP is PC-free):
//   FLAG: the PPF features 5 (ip_1^ip_2>>1^ip_3>>2), 6 (ip^depth), 7 (ip^sig_delta) use the PC,
//   which does not exist at L2. Proxy: the source's feature hashes are evaluated with ip = 0.
//   Feature 5 collapses to one constant entry (a bias weight), feature 6 becomes `depth`, feature
//   7 becomes `sig_delta`; the PC-free features 0-4 and 8 (address, cache line, page,
//   confidence^page, signature^delta, confidence) are unchanged. Thresholds are kept at the
//   published values (the bias weight plus 6 informative features keep the same sum range).
//
// Structures and storage (defaults; 32-bit physical addresses):
//                         SPP-PPF                          SPP
//   ST  64 sets x 4 ways x (1+16+6+12+2)  =  9472 bits     same
//   PT  2048 x (4 + 4x(7+4))              = 98304 bits     512 sets: 24576 bits
//   prefetch filter 1024 x (1+1+6 + features 24+7+12+7+4+9) = 72704 bits;  SPP: 1024 x 8 = 8192
//   reject filter   1024 x (1+8 + features 63)              = 73728 bits;  SPP: none
//   perceptron weights 5 bits x (2048+4096+4096+4096+1024+1+16+2048+128) = 87765 bits; SPP: none
//   GHR 8 x (1+12+7+6+7), counters, regs                     ~ 400 bits
//   total SPP-PPF ~ 342 Kbits = ~42.8 KiB (L2 budget 128 KiB); SPP ~ 42.6 Kbits = ~5.3 KiB.
//   (The source keeps 64-bit full-address and PC metadata per filter entry; here only the bits the
//   feature hashes actually use are stored.) Large tables are SyncReadMem.
//
// Deviations from the original:
//   1. Timing: the source does an entire lookahead walk inside one call. Here a sequential engine
//      handles one access at a time: ST + filter read -> ST/filter update + PT read -> PT update +
//      lookahead PT read -> per depth: 1 cycle + 1 cycle per qualifying way (pipelined filter and
//      weight reads). Accesses wait in a 4-entry queue (dropped if it is full). Every dequeued
//      access trains ST/PT/filter, but its lookahead is skipped if a newer access is already
//      waiting (`preemptAt` = 1), and a running lookahead stops at a depth boundary once `cutAt`
//      (3) accesses are waiting, so prefetches are generated from recent accesses. Depth is capped at `maxDepth` (16).
//   2. ST: 256 entries as 64 sets x 4 ways (source: fully associative, 256 ways), per-set LRU.
//   3. Hashes: the source's get_hash (Jenkins 32-bit mix followed by a 64-bit Knuth multiply)
//      is replaced by the Jenkins 32-bit mix alone (shift/add/xor; no wide multiplier).
//   4. Arithmetic: c_delta/c_sig (both 4-bit) comes from a 256-entry ROM in percent; depth>0
//      confidence alpha*ratio*path/10000 uses a constant reciprocal multiply (error < 0.01).
//      Global accuracy alpha = 100*useful/issued is recomputed continuously by a 17-cycle serial
//      divider, so it lags by up to ~17 cycles.
//   5. Eviction feedback (L2C_EVICT) is not observable at the L2 attachment point. Approximation:
//      when a new prefetch overwrites a filter entry that was prefetched and never used, that
//      entry is treated as evicted (pf_useful--, negative perceptron training). The reject-table
//      reset on eviction is dropped.
//   6. FILL_LLC prefetches (SPP: 25 <= conf < 90; PPF: TH_LO <= sum < TH_HI) have no target here
//      (our prefetch hint fills the L2). They still count as lookahead candidates and toward
//      num_pf, but are not issued unless `issueLowTier = true`.
//   7. MSHR/PQ-occupancy checks of the source are replaced by output-queue back-pressure.
//   8. Tables are cleared after reset by a background sweep (one entry per cycle per table, up to
//      4096 cycles for the largest weight table) that does not stall the prefetcher: until the sweep
//      passes an entry it reads the raw array contents, and one early update per entry can be lost.
//      (The source starts from zeroed C arrays.)
//   9. Perceptron feature tables keep their published sizes except feature 5 (1 entry, constant
//      under the PC proxy) and feature 6 (maxDepth entries, the reachable range of depth).

package barf.study

import chisel3._
import chisel3.util._

case class SPPConfig(
  ppf: Boolean,
  ptSets: Int,
  maxCandidates: Int,                 // pf_q size: 16 (spp_dev, L2C_MSHR_SIZE) / 100 (PPF)
  stSets: Int = 64, stWays: Int = 4, stTagBits: Int = 16,
  sigBits: Int = 12, sigShift: Int = 3,
  ptWays: Int = 4,
  filterQuotientBits: Int = 10, filterRemainderBits: Int = 6,
  rejectQuotientBits: Int = 10, rejectRemainderBits: Int = 8,
  pfThreshold: Int = 25, fillThreshold: Int = 90,          // SPP
  percHi: Int = -5, percLo: Int = -15,                     // PPF
  posUpdate: Int = 90, negUpdate: Int = -80, weightBits: Int = 5,
  mshrSize: Int = 16,                                      // reject recording limit (PPF)
  pqSize: Int = 16, pagesTracked: Int = 6,                 // num_pf limit (PPF)
  ghrEntries: Int = 8, globalCounterBits: Int = 10,
  issueLowTier: Boolean = false,
  maxDepth: Int = 16,
  accessQueue: Int = 4, preemptAt: Int = 1, cutAt: Int = 3
) {
  require(isPow2(maxDepth) && isPow2(ptSets) && isPow2(stSets))
  /** Perceptron table sizes (feature 5 and 6 reduced, see header). */
  def percSizes: Seq[Int] = Seq(2048, 4096, 4096, 4096, 1024, 1, maxDepth, 2048, 128)
  def depthBits: Int = log2Ceil(maxDepth)
  def featBits: Int = 24 + 7 + sigBits + 7 + depthBits + 9
  def storageBits(g: PFGeometry): Int = {
    val st = stSets * stWays * (1 + stTagBits + g.pageOffBits + sigBits + log2Ceil(stWays))
    val pt = ptSets * (4 + ptWays * (7 + 4))
    val filt = (1 << filterQuotientBits) * (2 + filterRemainderBits + (if (ppf) featBits else 0))
    val rej = if (ppf) (1 << rejectQuotientBits) * (1 + rejectRemainderBits + featBits) else 0
    val w = if (ppf) percSizes.sum * weightBits else 0
    val ghr = ghrEntries * (1 + sigBits + 7 + 6 + 7) + 2 * globalCounterBits + 7 + 100
    st + pt + filt + rej + w + ghr
  }
}

object SPPConfig {
  val spp = SPPConfig(ppf = false, ptSets = 512, maxCandidates = 16)
  val ppf = SPPConfig(ppf = true, ptSets = 2048, maxCandidates = 100)
}

// Study baseline: the catalog registers SPP with issueLowTier = true, because our L2 prefetch hint
// cannot target the LLC, and with only the conf >= 90 tier, SPP issues little beyond depth 0.
case class SPPParams(cfg: SPPConfig = SPPConfig.spp) extends StudyPrefetcherParams {
  require(!cfg.ppf)
  val name = "SPP"
  val designedFor: Set[PFLevel] = Set(PFLevel.L2)
  val usesPC = false
  def build(g: PFGeometry) = new SPPPrefetcher(cfg, g)
}

case class SPPPPFParams(cfg: SPPConfig = SPPConfig.ppf) extends StudyPrefetcherParams {
  require(cfg.ppf)
  val name = "SPP-PPF"
  val designedFor: Set[PFLevel] = Set(PFLevel.L2)
  val usesPC = true
  override val pcProxy = "PPF features 5 (ip history), 6 (ip^depth), 7 (ip^sig_delta) evaluated with ip=0: " +
    "feature 5 -> constant bias weight, 6 -> depth, 7 -> sig_delta; PC-free features unchanged"
  def build(g: PFGeometry) = new SPPPrefetcher(cfg, g)
}

/** SyncReadMem with one read and one write port, swept to zero after reset (one entry per cycle,
  * whenever the write port is free). Reads are not blocked during the sweep: an entry not yet swept
  * returns whatever the array holds (zero in Verilator, garbage in silicon), and a normal write to
  * an entry the sweep has not reached yet is overwritten with zero when the sweep gets there. */
class SPPZMem[T <: Data](n0: Int, gen: T) {
  val n = n0 max 2
  val aw = log2Ceil(n) max 1
  // Stored as flat UInt: firtool's LowerMemory rejects some aggregate-typed SyncReadMems.
  private val mem = SyncReadMem(n, UInt(gen.getWidth.W), SyncReadMem.ReadFirst)
  val raddr = WireDefault(0.U(aw.W))
  val ren = WireDefault(false.B)
  val wen = WireDefault(false.B)
  val waddr = WireDefault(0.U(aw.W))
  val wdata = WireDefault(0.U.asTypeOf(gen))
  private val ptr = RegInit(0.U(log2Ceil(n + 1).W))
  private val done = ptr === n.U
  val rdata: T = mem.read(raddr, ren).asTypeOf(gen)
  when (wen) {
    mem.write(waddr, wdata.asUInt)
  } .elsewhen (!done) {
    mem.write(ptr(aw - 1, 0), 0.U(gen.getWidth.W))
    ptr := ptr + 1.U
  }
  def read(a: UInt): Unit = { ren := true.B; raddr := a }
  def write(a: UInt, d: T): Unit = { wen := true.B; waddr := a; wdata := d }
}

class SPPPrefetcher(c: SPPConfig, g: PFGeometry) extends StudyPrefetcher(g) {
  println(s"[barf.study] ${if (c.ppf) "SPP-PPF" else "SPP"} storage estimate: ${c.storageBits(g)} bits (${c.storageBits(g) / 8} B)")

  val offW = g.pageOffBits                   // 6
  val sigW = c.sigBits
  val sigMask = (1 << sigW) - 1
  val dW = 7                                  // PT delta, signed
  val ldW = 12                                // accumulated lookahead delta, signed
  val depthW = c.depthBits
  val confW = 7
  val sumW = 9
  val lineW = g.lineBits
  val stSetW = log2Ceil(c.stSets)
  val wayW = log2Ceil(c.ptWays)

  // ---------------------------------------------------------------- helpers
  def jmix(x: UInt): UInt = {
    var k = x.pad(32)(31, 0)
    def m(v: UInt) = v(31, 0)
    k = m(k + (k << 12)); k = k ^ (k >> 22)
    k = m(k + (k << 4));  k = k ^ (k >> 9)
    k = m(k + (k << 10)); k = k ^ (k >> 2)
    k = m(k + (k << 7));  k = k ^ (k >> 12)
    k
  }
  /** 7-bit sign-magnitude delta used in signatures (|d| <= 63). */
  def sigDelta(d: SInt): UInt = Mux(d < 0.S, (0.S - d).asUInt + 64.U, d.asUInt)
  /** Same, for wide accumulated deltas (perceptron features). */
  def sigDeltaWide(d: SInt): UInt = Mux(d < 0.S, (0.S - d).asUInt + 64.U, d.asUInt)
  def nextSig(sig: UInt, d: SInt): UInt = ((sig << c.sigShift) ^ sigDelta(d).pad(sigW))(sigW - 1, 0)
  def ptIndex(sig: UInt): UInt = jmix(sig)(log2Ceil(c.ptSets) - 1, 0)
  def fHash(line: UInt) = jmix(line)
  def fQuot(line: UInt): UInt = (fHash(line) >> c.filterRemainderBits)(c.filterQuotientBits - 1, 0)
  def fRem(line: UInt): UInt = fHash(line)(c.filterRemainderBits - 1, 0)
  def rQuot(line: UInt): UInt = (fHash(line) >> c.rejectRemainderBits)(c.rejectQuotientBits - 1, 0)
  def rRem(line: UInt): UInt = fHash(line)(c.rejectRemainderBits - 1, 0)
  def addLine(line: UInt, d: SInt): UInt = (line + d.pad(lineW).asUInt)(lineW - 1, 0)

  // ---------------------------------------------------------------- types
  class STEntry extends Bundle {
    val valid = Bool(); val tag = UInt(c.stTagBits.W); val lastOff = UInt(offW.W)
    val sig = UInt(sigW.W); val age = UInt(log2Ceil(c.stWays).max(1).W)
  }
  class PTSet extends Bundle {
    val cSig = UInt(4.W)
    val delta = Vec(c.ptWays, SInt(dW.W))
    val cDelta = Vec(c.ptWays, UInt(4.W))
  }
  class Feat extends Bundle {
    val addr = UInt(24.W)          // trigger (train) address bits [23:0]
    val delta = SInt(dW.W)         // pf line - trigger line (in page)
    val sig = UInt(sigW.W)         // current signature at prediction
    val conf = UInt(confW.W)
    val depth = UInt(depthW.W)
    val sum = SInt(sumW.W)
  }
  class FiltEntry extends Bundle {
    val valid = Bool(); val useful = Bool(); val rem = UInt(c.filterRemainderBits.W)
    val f = if (c.ppf) Some(new Feat) else None
  }
  class RejEntry extends Bundle {
    val valid = Bool(); val rem = UInt(c.rejectRemainderBits.W); val f = new Feat
  }
  class UpdReq extends Bundle { val f = new Feat; val dir = Bool() }

  /** Perceptron table indices (source get_perc_index, with ip = 0). */
  def percIdx(addr: UInt, sd: UInt, sig: UInt, conf: UInt, depth: UInt): Seq[UInt] = {
    val page12 = addr(23, 12)
    val raw = Seq(addr(10, 0), addr(17, 6), page12, conf.pad(12) ^ page12,
      (sig.pad(16) ^ sd.pad(16))(9, 0), 0.U(1.W), depth, sd.pad(11)(10, 0), conf)
    raw.zip(c.percSizes).map { case (r, n) => r.pad(log2Ceil(n) max 1)((log2Ceil(n) max 1) - 1, 0) }
  }

  // ---------------------------------------------------------------- tables
  val st = new SPPZMem(c.stSets, Vec(c.stWays, new STEntry))
  val pt = new SPPZMem(c.ptSets, new PTSet)
  val filt = new SPPZMem(1 << c.filterQuotientBits, new FiltEntry)
  val rej = if (c.ppf) Some(new SPPZMem(1 << c.rejectQuotientBits, new RejEntry)) else None
  val weights = if (c.ppf) c.percSizes.map(n => new SPPZMem(n, SInt(c.weightBits.W))) else Nil

  // ratio ROM: 100 * c_delta / c_sig
  val ratioRom = VecInit((0 until 256).map { i =>
    val cs = i >> 4; val cd = i & 15
    (if (cs == 0) 0 else math.min(127, 100 * cd / cs)).U(confW.W)
  })
  def ratio(cs: UInt, cd: UInt): UInt = ratioRom(Cat(cs, cd))

  // ---------------------------------------------------------------- global accuracy
  val gcMax = (1 << c.globalCounterBits) - 1
  val pfIssued = RegInit(0.U(c.globalCounterBits.W))
  val pfUseful = RegInit(0.U(c.globalCounterBits.W))
  val usefulInc = WireDefault(false.B)
  val usefulDec = WireDefault(false.B)
  val issuedInc = WireDefault(false.B)
  locally {
    val u1 = Mux(usefulInc, Mux(pfUseful === gcMax.U, pfUseful, pfUseful + 1.U), pfUseful)
    val u2 = Mux(usefulDec && u1 =/= 0.U, u1 - 1.U, u1)
    val i1 = pfIssued +& issuedInc
    when (i1 > gcMax.U) {
      pfIssued := i1 >> 1
      pfUseful := u2 >> 1
    } .otherwise {
      pfIssued := i1
      pfUseful := u2
    }
  }
  // serial restoring divider: alpha = 100 * useful / issued
  val numW = c.globalCounterBits + 7
  val alpha = RegInit(0.U(confW.W))
  val dvNum = Reg(UInt(numW.W))
  val dvDen = Reg(UInt(c.globalCounterBits.W))
  val dvRem = Reg(UInt((c.globalCounterBits + 1).W))
  val dvQ = Reg(UInt(numW.W))
  val dvCnt = RegInit(0.U(log2Ceil(numW + 1).W))
  when (dvCnt === 0.U) {
    dvNum := pfUseful * 100.U
    dvDen := pfIssued
    dvRem := 0.U
    dvQ := 0.U
    dvCnt := numW.U
  } .otherwise {
    val r = Cat(dvRem(c.globalCounterBits - 1, 0), dvNum(numW - 1))
    val ge = r >= dvDen
    dvRem := Mux(ge, r - dvDen, r)
    dvNum := dvNum << 1
    val q = Cat(dvQ(numW - 2, 0), ge)
    dvQ := q
    dvCnt := dvCnt - 1.U
    when (dvCnt === 1.U) {
      alpha := Mux(dvDen === 0.U, 0.U, Mux(q > 127.U, 127.U, q))
    }
  }

  // ---------------------------------------------------------------- GHR
  val ghrValid = RegInit(VecInit(Seq.fill(c.ghrEntries)(false.B)))
  val ghrSig = RegInit(VecInit(Seq.fill(c.ghrEntries)(0.U(sigW.W))))
  val ghrConf = RegInit(VecInit(Seq.fill(c.ghrEntries)(0.U(confW.W))))
  val ghrOff = RegInit(VecInit(Seq.fill(c.ghrEntries)(0.U(offW.W))))
  val ghrDelta = RegInit(VecInit(Seq.fill(c.ghrEntries)(0.S(dW.W))))

  // ---------------------------------------------------------------- perceptron update engine
  val updQ = Module(new Queue(new UpdReq, 4))
  updQ.io.enq.valid := false.B
  updQ.io.enq.bits := DontCare
  val updBusy = RegInit(false.B)
  updQ.io.deq.ready := false.B

  // ---------------------------------------------------------------- access queue and page tracker
  val accQ = Module(new Queue(UInt(g.addrBits.W), c.accessQueue))
  accQ.io.enq.valid := io.access.valid
  accQ.io.enq.bits := io.access.bits.addr
  accQ.io.deq.ready := false.B
  val pageTrk = RegInit(VecInit(Seq.fill(c.pagesTracked)(0.U(g.pageNumBits.W))))
  val distinct = PopCount((0 until c.pagesTracked).map(i => !(0 until i).map(j => pageTrk(i) === pageTrk(j)).foldLeft(false.B)(_ || _)))
  val pfLimitRom = VecInit((0 to c.pagesTracked).map(d => (if (d == 0) c.pqSize else c.pqSize / d).U(8.W)))

  // ---------------------------------------------------------------- engine state
  val sIdle :: sTrain :: sPTUpd :: sLAResp :: sCandEval :: Nil = Enum(5)
  val state = RegInit(sIdle)

  val aAddr = Reg(UInt(g.addrBits.W))
  def aLine = aAddr >> g.offBits
  def aPage = aAddr >> g.pageBits
  def aOff = aLine(offW - 1, 0)
  val lastSig = Reg(UInt(sigW.W))
  val trDelta = Reg(SInt(dW.W))
  val baseLine = Reg(UInt(lineW.W))
  val prevDelta = Reg(SInt(ldW.W))
  val sig = Reg(UInt(sigW.W))
  val laConf = Reg(UInt(confW.W))
  val depth = Reg(UInt(depthW.W))
  val candCount = Reg(UInt(8.W))
  val numPf = Reg(UInt(8.W))
  val pfLimit = Reg(UInt(8.W))
  val wDelta = Reg(Vec(c.ptWays, SInt(dW.W)))
  val wConf = Reg(Vec(c.ptWays, UInt(confW.W)))
  val wMask = Reg(UInt(c.ptWays.W))
  val found = Reg(Bool())
  val maxConf = Reg(UInt(confW.W))
  val laWay = Reg(UInt(wayW.W))
  val cWay = Reg(UInt(wayW.W))
  val cLine = Reg(UInt(lineW.W))
  val cInPage = Reg(Bool())
  val cCurDelta = Reg(SInt(ldW.W))
  val doUpd = RegInit(false.B)          // PT update needed for this access (last_sig != 0)
  val ptFwd = RegInit(false.B)          // PT set written in the same cycle as the lookahead read
  val ptFwdData = Reg(new PTSet)

  val out = Module(new PFOutput(g))
  out.io.in.valid := false.B
  out.io.in.bits.addr := Cat(cLine, 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := true.B
  out.io.base.bits := aAddr
  io.req <> out.io.out

  // weight read address mux: prediction has priority over the update engine
  val predIdx = Wire(Vec(9, UInt(13.W)))
  predIdx := DontCare
  val predicting = WireDefault(false.B)

  /** Take the next access from the queue (ST, filter and reject reads), or go idle. */
  def startNext(): Unit = {
    accQ.io.deq.ready := true.B
    when (accQ.io.deq.valid) {
      val a = accQ.io.deq.bits
      val line = a >> g.offBits
      val page = a >> g.pageBits
      aAddr := a
      st.read(page(stSetW - 1, 0))
      filt.read(fQuot(line))
      rej.foreach(_.read(rQuot(line)))
      pageTrk(0) := page
      for (i <- 1 until c.pagesTracked) pageTrk(i) := pageTrk(i - 1)
      state := sTrain
    } .otherwise {
      state := sIdle
    }
  }

  /** Start evaluating one candidate way: filter read and perceptron weight reads. */
  def issueCand(w: UInt, d: SInt, conf: UInt): Unit = {
    val line = addLine(baseLine, d)
    val cur = prevDelta + d
    cWay := w
    cLine := line
    cInPage := (line >> offW) === (aLine >> offW)
    cCurDelta := cur
    filt.read(fQuot(line))
    if (c.ppf) {
      val idx = percIdx(aAddr.pad(24)(23, 0), sigDeltaWide(cur), sig, conf, depth)
      for (i <- 0 until 9) predIdx(i) := idx(i)
      predicting := true.B
    }
  }

  // ---------------------------------------------------------------- FSM
  switch (state) {
    is (sIdle) { startNext() }

    is (sTrain) {
      // ---- signature table
      val set = st.rdata
      val tag = (aPage >> stSetW).pad(c.stTagBits)(c.stTagBits - 1, 0)
      val hitV = VecInit(set.map(e => e.valid && e.tag === tag))
      val hit = hitV.asUInt.orR
      val hitW = OHToUInt(hitV)
      val invV = set.map(!_.valid)
      val anyInv = invV.reduce(_ || _)
      val oldest = set.zipWithIndex.map { case (e, i) => (e.age, i.U) }.reduce((a, b) => (Mux(a._1 >= b._1, a._1, b._1), Mux(a._1 >= b._1, a._2, b._2)))._2
      val w = Mux(hit, hitW, Mux(anyInv, PriorityEncoder(invV), oldest))
      val e = set(w)
      val delta = (aOff.zext - e.lastOff.zext)(dW - 1, 0).asSInt
      val ls = Mux(hit && delta =/= 0.S, e.sig, 0.U)
      val newE = Wire(new STEntry)
      newE := e
      newE.valid := true.B
      newE.tag := tag
      // GHR bootstrap on a miss: entry with matching offset and max confidence
      val ghrMatch = (0 until c.ghrEntries).map(i => ghrOff(i) === aOff && ghrConf(i) =/= 0.U)
      val ghrBest = (0 until c.ghrEntries).map(i => (ghrMatch(i), ghrConf(i), i.U)).reduce { (a, b) =>
        val takeB = b._1 && (!a._1 || b._2 > a._2)
        (a._1 || b._1, Mux(takeB, b._2, a._2), Mux(takeB, b._3, a._3))
      }
      val missSig = Mux(ghrBest._1, nextSig(ghrSig(ghrBest._3), ghrDelta(ghrBest._3)), 0.U)
      val cs = WireDefault(0.U(sigW.W))
      when (hit) {
        when (delta =/= 0.S) {
          newE.sig := nextSig(e.sig, delta)
          newE.lastOff := aOff
          cs := nextSig(e.sig, delta)
        }
      } .otherwise {
        newE.sig := missSig
        newE.lastOff := aOff
        cs := missSig
      }
      val oldAge = Mux(hit, e.age, (c.stWays - 1).U)
      val newSet = Wire(Vec(c.stWays, new STEntry))
      for (i <- 0 until c.stWays) {
        newSet(i) := set(i)
        when (set(i).age < oldAge && i.U =/= w) { newSet(i).age := set(i).age + 1.U }
      }
      newE.age := 0.U
      newSet(w) := newE
      st.write(aPage(stSetW - 1, 0), newSet)
      lastSig := ls
      trDelta := delta
      sig := cs

      // ---- prefetch filter: demand
      val fe = filt.rdata
      val rem = fRem(aLine)
      val remHit = fe.rem === rem
      val newF = WireDefault(fe)
      when (remHit && !fe.useful) {
        newF.useful := true.B
        filt.write(fQuot(aLine), newF)
        when (fe.valid) {
          usefulInc := true.B
          if (c.ppf) {
            updQ.io.enq.valid := true.B
            updQ.io.enq.bits.f := fe.f.get
            updQ.io.enq.bits.dir := true.B
          }
        }
      }
      rej.foreach { r =>
        val re = r.rdata
        when (!(fe.valid && remHit) && re.valid && re.rem === rRem(aLine)) {
          // rejected but demanded: should have prefetched
          updQ.io.enq.valid := true.B
          updQ.io.enq.bits.f := re.f
          updQ.io.enq.bits.dir := false.B
          r.write(rQuot(aLine), 0.U.asTypeOf(new RejEntry))
        }
      }

      // ---- PT update read, lookahead init
      baseLine := aLine
      prevDelta := 0.S
      laConf := 100.U
      depth := 0.U
      candCount := 0.U
      numPf := 0.U
      pfLimit := (if (c.ppf) pfLimitRom(distinct) else 255.U)
      doUpd := ls =/= 0.U
      pt.read(ptIndex(ls))
      state := sPTUpd
    }

    is (sPTUpd) {
      val s = pt.rdata
      val hitV = VecInit(s.delta.map(_ === trDelta))
      val hit = hitV.asUInt.orR
      // victim: minimum c_delta (strictly below C_SIG_MAX), first on ties; way 0 if none
      val vict = s.cDelta.zipWithIndex.map { case (cd, i) => (cd, i.U(wayW.W)) }
        .foldLeft((15.U(4.W), 0.U(wayW.W), false.B)) { case ((m, wi, f), (cd, i)) =>
          val take = cd < m
          (Mux(take, cd, m), Mux(take, i, wi), f || take)
        }
      val w = Mux(hit, OHToUInt(hitV), vict._2)
      val cd5 = Wire(Vec(c.ptWays, UInt(5.W)))
      for (i <- 0 until c.ptWays) cd5(i) := s.cDelta(i)
      val ns = Wire(new PTSet)
      ns := s
      when (hit) { cd5(w) := s.cDelta(w) +& 1.U } .otherwise { ns.delta(w) := trDelta; cd5(w) := 0.U }
      val csig5 = s.cSig +& 1.U
      val halve = csig5 > 15.U
      ns.cSig := Mux(halve, csig5 >> 1, csig5)
      for (i <- 0 until c.ptWays) ns.cDelta(i) := Mux(halve, cd5(i) >> 1, cd5(i))
      when (doUpd) { pt.write(ptIndex(lastSig), ns) }
      when (accQ.io.count >= c.preemptAt.U) {
        // a newer access is waiting: train only, run the lookahead from the newest access
        startNext()
      } .otherwise {
        // lookahead read in the same cycle; forward if it is the set being written
        pt.read(ptIndex(sig))
        ptFwd := doUpd && ptIndex(sig) === ptIndex(lastSig)
        ptFwdData := ns
        state := sLAResp
      }
    }

    is (sLAResp) {
      val s = Mux(ptFwd, ptFwdData, pt.rdata)
      val conf = (0 until c.ptWays).map { i =>
        val r = ratio(s.cSig, s.cDelta(i))
        val prod = (alpha * r * laConf)(20, 0)
        Mux(depth === 0.U, r, ((prod * 6711.U) >> 26)(confW - 1, 0))
      }
      for (i <- 0 until c.ptWays) { wConf(i) := conf(i); wDelta(i) := s.delta(i) }
      val qual = conf.map(cf => if (c.ppf) cf =/= 0.U else cf >= c.pfThreshold.U)
      val m = VecInit(qual).asUInt & Fill(c.ptWays, s.cSig =/= 0.U)
      found := false.B
      maxConf := 0.U
      val w0 = PriorityEncoder(m)
      wMask := m & ~UIntToOH(w0, c.ptWays)
      when (m =/= 0.U) {
        issueCand(w0, s.delta(w0), VecInit(conf)(w0))
        state := sCandEval
      } .otherwise {
        startNext()
      }
    }

    is (sCandEval) {
      val w = cWay
      val conf = wConf(w)
      val fe = filt.rdata
      val rem = fRem(cLine)
      val filterHit = (fe.valid || fe.useful) && fe.rem === rem
      val sum = if (c.ppf) weights.map(_.rdata).reduce(_ +& _).pad(sumW).asSInt else 0.S(sumW.W)
      val doPf = if (c.ppf) sum >= c.percLo.S else true.B
      val fillL2 = if (c.ppf) sum >= c.percHi.S else conf >= c.fillThreshold.U
      val queued = doPf && candCount < c.maxCandidates.U
      val canIssue = queued && cInPage && numPf < pfLimit && !filterHit
      val emitL2 = canIssue && fillL2
      val emit = canIssue && (fillL2 || c.issueLowTier.B)
      out.io.in.valid := emit
      val stall = emit && !out.io.in.ready
      when (stall) {
        // hold: re-read the same candidate so its data is valid next cycle
        issueCand(w, wDelta(w), conf)
      } .otherwise {
        val cc = candCount + queued
        candCount := cc
        when (queued) {
          found := true.B
          when (conf > maxConf) { maxConf := conf; laWay := w }
        }
        when (canIssue) { numPf := numPf + 1.U }
        val feat = Wire(new Feat)
        feat.addr := aAddr.pad(24)(23, 0)
        feat.delta := cCurDelta(dW - 1, 0).asSInt
        feat.sig := sig
        feat.conf := conf
        feat.depth := depth
        feat.sum := sum
        when (emitL2) {
          issuedInc := true.B
          val ne = Wire(new FiltEntry)
          ne.valid := true.B
          ne.useful := false.B
          ne.rem := rem
          ne.f.foreach(_ := feat)
          filt.write(fQuot(cLine), ne)
          // overwrite of a never-used prefetch: treat as its eviction
          when (fe.valid && !fe.useful) {
            usefulDec := true.B
            if (c.ppf) {
              updQ.io.enq.valid := true.B
              updQ.io.enq.bits.f := fe.f.get
              updQ.io.enq.bits.dir := false.B
            }
          }
        }
        rej.foreach { r =>
          when (!fillL2 && cInPage && cc < c.mshrSize.U && !filterHit) {
            val re = Wire(new RejEntry)
            re.valid := true.B
            re.rem := rRem(cLine)
            re.f := feat
            r.write(rQuot(cLine), re)
          }
        }
        // page-crossing candidate: remember in the GHR
        when (queued && !cInPage) {
          val off = cLine(offW - 1, 0)
          val same = (0 until c.ghrEntries).map(i => ghrValid(i) && ghrOff(i) === off)
          val anySame = same.reduce(_ || _)
          val vict = (0 until c.ghrEntries).foldLeft((100.U(8.W), 0.U(4.W), false.B)) { case ((m, vi, f), i) =>
            val take = ghrConf(i) < m
            (Mux(take, ghrConf(i), m), Mux(take, i.U, vi), f || take)
          }
          val idx = Mux(anySame, PriorityEncoder(same), vict._2)(log2Ceil(c.ghrEntries) - 1, 0)
          when (anySame || vict._3) {
            ghrValid(idx) := true.B
            ghrSig(idx) := sig
            ghrConf(idx) := conf
            ghrOff(idx) := off
            ghrDelta(idx) := wDelta(w)
          }
        }
        // next way or next depth
        val rest = wMask
        val wn = PriorityEncoder(rest)
        when (rest =/= 0.U) {
          wMask := rest & ~UIntToOH(wn, c.ptWays)
          issueCand(wn, wDelta(wn), wConf(wn))
        } .otherwise {
          val anyFound = found || queued
          val takeCur = queued && conf > maxConf
          val lc = Mux(takeCur, conf, maxConf)
          val d = Mux(takeCur, wDelta(w), wDelta(laWay))
          baseLine := addLine(baseLine, d)
          prevDelta := prevDelta + d
          val ns = nextSig(sig, d)
          sig := ns
          laConf := lc
          depth := depth + 1.U
          val more = anyFound && depth =/= (c.maxDepth - 1).U && cc < c.maxCandidates.U &&
            accQ.io.count < c.cutAt.U
          when (more) {
            pt.read(ptIndex(ns))
            ptFwd := false.B
            state := sLAResp
          } .otherwise {
            startNext()
          }
        }
      }
    }
  }

  // ---------------------------------------------------------------- perceptron read port + update
  if (c.ppf) {
    val head = updQ.io.deq.bits
    val uIdx = percIdx(head.f.addr, sigDeltaWide(head.f.delta.pad(ldW)), head.f.sig, head.f.conf, head.f.depth)
    val startUpd = !updBusy && updQ.io.deq.valid && !predicting
    for (i <- 0 until 9) {
      when (predicting) { weights(i).read(predIdx(i)) }
        .elsewhen (startUpd) { weights(i).read(uIdx(i)) }
    }
    when (startUpd) { updBusy := true.B }
    when (updBusy) {
      // read data is valid this cycle (the read was issued last cycle; prediction did not run
      // in between because startUpd excludes it)
      val sum = head.f.sum
      val hiSide = sum >= c.percHi.S
      val wmax = (1 << (c.weightBits - 1)) - 1
      val wmin = -(1 << (c.weightBits - 1))
      val train = !head.dir || (sum > c.negUpdate.S && sum < c.posUpdate.S)
      // wrong: move away from the predicted side; right but weak: reinforce
      val up = Mux(head.dir, hiSide, !hiSide)
      for (i <- 0 until 9) {
        val wv = weights(i).rdata
        val nw = Mux(up, Mux(wv === wmax.S, wv, wv + 1.S), Mux(wv === wmin.S, wv, wv - 1.S))
        when (train) { weights(i).write(uIdx(i), nw) }
      }
      updQ.io.deq.ready := true.B
      updBusy := false.B
    }
  }
}
