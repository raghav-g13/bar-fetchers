// BertiGO (L1D part): Berti + region bitmap filter + IP-path signatures + middle-confidence launches.
//
// Citation: S. Singh, A. Navarro-Torres, A. Ros, "Pushing the Limits of the Berti Prefetcher"
//   (BertiGO), DPC-4 (2025), 1st place. Only the L1D prefetcher is ported here (the L2 Pythia with
//   set dueling is out of scope; the LLC ANeLin is in ANeLin.scala).
// Reference sources: DPC-4 submissions/BertiGO/BertiGo/{BertiGo.cc, BertiGo.h, BertiGo_parameters.h,
//   Filter.h} and final-versions/BertiGO-final.pdf (Sec. 2, Table 1).
//
// Family: Berti -> (Global Berti) -> BertiGO. This file is Berti.scala (same code base, same
//   conventions) plus exactly the BertiGO additions, each a BertiGOParams knob (default on):
//   pathSignatures   IP-path signature: hash of the current IP and the last 4 IPs (16 b each,
//                    shift-by-3 XOR fold, then the IP hash). It is a second key into the history
//                    and delta tables. Predictions from both keys are merged: IP deltas first, then
//                    path deltas the IP does not already have.
//                    Training, as in BertiGo.cc: a demand miss inserts the line into the history under
//                    both keys, but the timely-delta search at the miss fill uses only the IP key. A demand
//                    hit on a prefetched line searches and inserts under both keys (IP first). So
//                    path deltas are learned only from hits on prefetched lines.
//   regionFilter     Region-bitmap redundant-prefetch filter (Filter.h): entries of (4 KiB page
//                    tag, 64-bit line bitmap) with NRU replacement. Every demand access sets its
//                    line's bit. A candidate whose bit is set is dropped; one that passes sets its bit.
//   middleConfidence If an IP has no L1/L2/L2R delta and its counter is >= 8, deltas whose current
//                    coverage is > 14 are launched as L1 (> 12 as L2, which only counts for the
//                    path de-duplication because L2 deltas are not issued; see Berti deviation 1).
//   Published BertiGO values that differ from the Berti (MICRO'22) values in Berti.scala:
//     delta table 64 IPs (Berti 16), history 48 x 32 = 1536 entries (Berti 8 x 16; here 32 x 32, see
//     deviation B2), 16-bit IP tags with the "entangling" hash ip ^ ip>>2 ^ ip>>5 (Berti: 10-bit
//     (ip>>1)^(ip>>4)), status thresholds L1/L2/L2R = 10/6/4 (Berti 10/8/6).
//   With pathSignatures = regionFilter = middleConfidence = false (`BertiGOParams.allOff`) the
//   mechanism is Berti.scala apart from: those sizes, hash and thresholds; the history set index
//   (XOR fold of the key, B2); new deltas allocated newest history entry first; the faster
//   training pipeline (B10). `bertiEquivalent` (all off, with Berti's values, set index,
//   allocation order and training timing) differs from Berti.scala only in the delta-table
//   implementation (B9). In BertiGOTest it gives Berti's exact stats on 5 of 6 canonical traces,
//   and on footprint the same coverage with 555 vs 569 issued.
//   Identical to Berti.scala: history organisation (FIFO per set, entry = tag/line24/time16),
//   timeliness test and walk, delta table entry layout (13-bit delta, 4-bit coverage, 2-bit
//   status, 4-bit per-IP counter with roll at 16), replacement (lowest R/L2R), prefetched-line
//   shadow for hit-on-prefetch latency, training trigger (miss fill / hit on prefetched), issue
//   order (one candidate per cycle, smallest |delta| first, one pending trigger slot), PFOutput
//   use, and the PC proxy.
//
// Structure sizes (defaults, Rocket L1D 40-bit VA; `BertiGOParams.storageBits(g)`):
//   History       32 x 32 x (tag11 + line24 + time16) + valid 1024 + ptr 32x5  =  53,408 b
//   Delta table   64 x (valid1 + tag16 + ctr4 + 16 x (valid1 + delta13 + cov4 + status2)) + 6 = 21,830 b
//                 (paper: 2.03 KB with 8-bit deltas; the code keeps |delta| < 4096, as Berti.scala)
//   Prefetched-line shadow (as Berti) 256 x (valid1 + tag26 + lat12)         =   9,984 b
//   Region filter 64 sets x 21 ways x (tag22 + bitmap64 + stamp8 + valid1) + NRU 1344 = 129,024 b
//   Miss-context table (path key of recent accesses) 64 x (v1 + tag28 + 16)  =   2,880 b
//   Last 4 IPs 4 x 16 = 64 b, fill counter 15 b, queues / FSMs / pipeline / issue snapshots
//   (~1.5 Kib, not in storageBits)
//   Total 217,205 b = 26.5 KiB at Rocket, 24.9 KiB at BOOM (32-bit PA) (paper: 29.72 KB; budget 32 KiB).
//
// PC usage: real PC at L1D. Without a PC (L2/LLC, or !pcValid) the IP is replaced by the folded
//   4 KiB page number (as in Berti.scala); the path signature then folds the page numbers of the last
//   4 accesses ("page path"). BertiGO was only published for L1D.
//
// Deviations inherited from Berti.scala (see its header): 1 only L1-status deltas are issued (no
//   L2 fills, no MSHR-occupancy demotion); 2 misses are seen at their fill (history insert at fill
//   time with the access timestamp); 3 hits on prefetched lines via a 256-entry tagged shadow;
//   4 training pipeline, queues, duplicate deltas in one event counted once; 5 one-per-cycle
//   issue with a one-entry pending slot; 6 PFOutput's recent filter replaces the MSHR/PQ check;
//   7 latency overflow handling.
// BertiGO-specific deviations:
//   B1. Filter organisation: Filter.h is 1360-entry fully associative (15.6 KB). Here it is a
//       SyncReadMem of 64 sets x 21 ways = 1344 entries with NRU per set, stored tag = all page bits
//       above the set index (no aliasing). Lookup/mark is a 2-stage read-modify-write pipeline
//       (with forwarding of the previous write). A demand-access mark takes the port. A candidate
//       uses it in cycles without an access, except that after 2 blocked cycles it takes priority
//       and that cycle's demand mark is skipped. In the C++ a filtered candidate costs nothing. To
//       come close, the trigger access's own demand-mark lookup returns its page bitmap in the cycle
//       the delta snapshot is loaded. Deltas landing in that page on an already-set bit are removed
//       before the walk (the paper suggests this whole-page filtering). The rest are checked one by
//       one.
//   B2. History: 48 sets x 32 ways in the C++ (set = tag mod 48). There is no modulo by 3 in
//       hardware here, so it is 32 sets x 32 ways: the same per-set (per-IP) walk depth, which sets
//       how many timely deltas an event finds, but 2/3 of the capacity (1024 entries). (32 x 48
//       keeps the capacity but deepens the walk, so each event finds ~50% more deltas.) The set is
//       an XOR fold of the 16-bit key (histSetFold), not its low bits: like key % 48 it depends on
//       every key bit. With low bits, aligned IPs and their path keys collided in one set and halved
//       the IP's history.
//   B3. Filter eviction clearing: the C++ clears a line's bit when the L1D evicts it. The study
//       interface has no eviction signal. Instead each filter entry keeps an 8-bit stamp of a global
//       fill epoch (epoch = fills / (filterEvictWindow / 4)). An entry that no access or issued
//       prefetch has touched for about `filterEvictWindow` fills (default 512, roughly the L1D
//       capacity in lines) counts as fully evicted (invalid). Under LRU, a page none of whose lines
//       was touched during C fills has no line left in a C-line cache. Lines evicted
//       earlier, e.g. by conflict misses, keep their bit until then. Stamps wrap every 256 epochs,
//       so a page untouched for exactly a multiple of 64 x window fills can look fresh again.
//   B4. The path key of a demand miss is needed at its fill (the C++ inserts it at access time;
//       real hardware would keep it in the MSHR). A 64-entry direct-mapped "miss context" table
//       (index = line low bits) records (line, path key) for every access. If a later access with the
//       same index overwrote it before the fill, the miss is not inserted under the path key.
//   B5. The PC history and the path hash use bits [15:0] of the PC (as the C++), the IP hash the
//       PC as given (40-bit VA at Rocket; the C++ uses the full 64-bit IP).
//   B6. Page-crossing candidates at a physical L1D (BOOM) are discarded before the filter (the
//       C++ checks NO_CROSS_PAGE before the filter too); PFOutput's base check is then unused.
//   B7. The multicore filter bypass (LLC 0xcafe hint) is not modelled.
//   B8. The C++ history walk starts by checking the oldest slot first (quirk of its pointer loop);
//       Berti.scala and this port walk strictly newest -> oldest.
//   B9. Delta table in a SyncReadMem (64 entries x 341 b; a register array made Verilator ~4x
//       slower). Valid + tag CAM and a per-entry "has a delta to launch" bit stay in registers.
//       Training reads the entry with the history row, then writes it back (sSearch, each sAlloc
//       cycle). The issue FSM reads the IP entry, then the path entry, into a snapshot (one cycle
//       each) and walks it. Berti.scala re-reads the live table every cycle instead, so training
//       that changes an entry mid-walk is not seen until the next trigger (timing-only difference).
//   B10. Training throughput: the C++ trains instantly. Here a training phase takes one cycle
//       (sSearch) plus one cycle per `allocPerCycle` (16) new deltas. The next phase's history row and
//       delta entry are read in the cycle the current phase finishes (trainPipelined, with
//       forwarding). Training queues are 4 deep (Berti.scala: 2, one delta per cycle, idle cycle
//       between phases; `bertiEquivalent` uses those values). With 32-entry history rows an event
//       finds up to ~32 timely deltas for 16 slots (churn), so the Berti.scala settings dropped many
//       training events. On the test traces BertiGO now drops almost none.
//       New deltas are allocated newest history entry first (allocAgeOrder), as the C++ calls add()
//       in walk order. Berti.scala allocates in physical slot order. When more timely deltas are
//       found than there are free/replaceable slots, the order decides which survive (the C++ keeps
//       the smallest).

package barf.study

import chisel3._
import chisel3.util._

case class BertiGOParams(
  // ---- BertiGO additions (knobs; all on = BertiGO)
  pathSignatures: Boolean = true,
  regionFilter: Boolean = true,
  middleConfidence: Boolean = true,
  // ---- Berti core (BertiGO values)
  histSets: Int = 32,
  histWays: Int = 32,
  histSetFold: Boolean = true,       // set = XOR fold of the key (C++: key % 48); false = low bits (Berti.scala)
  ipHashBits: Int = 16,
  entanglingHash: Boolean = true,    // false = Berti's (ip>>1)^(ip>>4)
  histLineBits: Int = 24,
  timeBits: Int = 16,
  latBits: Int = 12,
  dtEntries: Int = 64,
  dtDeltas: Int = 16,
  deltaBits: Int = 13,               // |delta| < 2^(deltaBits-1) (C++: DELTA_MASK 12)
  covBits: Int = 4,
  counterMax: Int = 16,
  thrL1: Int = 10,
  thrL2: Int = 6,
  thrL2R: Int = 4,
  shadowEntries: Int = 256,
  trainQueueDepth: Int = 4,
  allocPerCycle: Int = 16,           // new deltas inserted per training cycle (Berti.scala: 1)
  trainPipelined: Boolean = true,    // overlap the next phase's table read with the current phase's end
  allocAgeOrder: Boolean = true,     // allocate new deltas newest history entry first (C++ walk order); Berti.scala: slot order
  // ---- middle confidence
  midThrL1: Int = 14,
  midThrL2: Int = 12,
  midLaunchCtr: Int = 8,
  // ---- IP path
  pathLen: Int = 4,
  pathIpBits: Int = 16,
  pathShift: Int = 3,
  ctxEntries: Int = 64,
  // ---- region filter
  filterSets: Int = 64,
  filterWays: Int = 21,
  filterEvictWindow: Int = 512,      // fills after which an untouched page counts as evicted (B3)
  filterStampBits: Int = 8,
  filterStarve: Int = 2,             // blocked candidate cycles before it pre-empts a demand mark
  debug: Boolean = false
) extends StudyPrefetcherParams {
  val name = "BertiGO"
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D)
  val usesPC = true
  override val pcProxy = "folded 4 KiB page number replaces the IP; path signature folds the last 4 page numbers"
  def build(g: PFGeometry) = new BertiGOPrefetcher(this, g)

  def storageBits(g: PFGeometry): Int = {
    val setBits = log2Ceil(histSets)
    val hist = histSets * histWays * (1 + ipHashBits - setBits + histLineBits + timeBits) + histSets * log2Ceil(histWays)
    val dt = dtEntries * (1 + ipHashBits + log2Ceil(counterMax) + dtDeltas * (1 + deltaBits + covBits + 2)) + log2Ceil(dtEntries)
    val sh = shadowEntries * (1 + (g.lineBits - log2Ceil(shadowEntries)) + latBits)
    val path = if (pathSignatures) pathLen * pathIpBits + ctxEntries * (1 + g.lineBits - log2Ceil(ctxEntries) + ipHashBits) else 0
    val filt = if (regionFilter)
      filterSets * filterWays * (g.pageNumBits - log2Ceil(filterSets) + (1 << g.pageOffBits) + filterStampBits + 2) +   // + valid + NRU
        log2Ceil(filterEvictWindow / 4) + filterStampBits
      else 0
    hist + dt + sh + path + filt
  }
}

object BertiGOParams {
  /** All BertiGO additions off and Berti's (MICRO'22) sizes, hash and thresholds: behaves as Berti.scala. */
  val bertiEquivalent = BertiGOParams(pathSignatures = false, regionFilter = false, middleConfidence = false,
    histSets = 8, histWays = 16, ipHashBits = 10, entanglingHash = false, dtEntries = 16, thrL2 = 8, thrL2R = 6, allocPerCycle = 1, trainQueueDepth = 2,
    trainPipelined = false, histSetFold = false, allocAgeOrder = false)
  /** All BertiGO additions off, BertiGO table sizes / hash / thresholds. */
  val allOff = BertiGOParams(pathSignatures = false, regionFilter = false, middleConfidence = false)
}

/** Delta-table entry body (the part kept in the SyncReadMem; valid + tag are CAM registers). */
class BertiGODTBody(p: BertiGOParams) extends Bundle {
  val ctr    = UInt(log2Ceil(p.counterMax).W)
  val deltas = Vec(p.dtDeltas, new BertiDelta(p.deltaBits, p.covBits))
}

class BertiGOTrainEv(p: BertiGOParams) extends Bundle {
  val tag        = UInt(p.ipHashBits.W)
  val line       = UInt(p.histLineBits.W)
  val ins        = UInt(p.timeBits.W)
  val cutoff     = UInt(p.timeBits.W)
  val search     = Bool()
  val pathTag    = UInt(p.ipHashBits.W)
  val pathDo     = Bool()          // second phase under the path key
  val pathSearch = Bool()          // ... with a timely-delta search (hit on prefetched) or insert only (miss)
}

class BertiGOFilterEntry(tagBits: Int, mapBits: Int, stampBits: Int) extends Bundle {
  val tag    = UInt(tagBits.W)
  val bitmap = UInt(mapBits.W)
  val stamp  = UInt(stampBits.W)
}

class BertiGOPrefetcher(p: BertiGOParams, g: PFGeometry) extends StudyPrefetcher(g) {
  require(isPow2(p.histSets) && p.histSets >= 2 && p.histWays >= 2 && isPow2(p.dtEntries) && isPow2(p.shadowEntries))
  require(isPow2(p.counterMax) && p.thrL1 < (1 << p.covBits) && p.midThrL1 < (1 << p.covBits))
  require(isPow2(p.filterSets) && isPow2(p.ctxEntries) && isPow2(p.filterEvictWindow) && p.filterEvictWindow >= 4)
  val setBits  = log2Ceil(p.histSets)
  val wayBits  = log2Ceil(p.histWays)
  val W        = p.histWays
  val E        = p.dtEntries
  val D        = p.dtDeltas
  val eBits    = log2Ceil(E)
  val shIdx    = log2Ceil(p.shadowEntries)
  val latMax   = (1 << p.latBits) - 1
  val maxDelta = 1 << (p.deltaBits - 1)
  val R = 0.U(2.W); val L1 = 1.U(2.W); val L2 = 2.U(2.W); val L2R = 3.U(2.W)

  val t = now(p.timeBits - 1, 0)

  def hashIP(x: UInt): UInt =
    if (p.entanglingHash) { val w = x.pad(p.ipHashBits + 5); (w ^ (w >> 2) ^ (w >> 5))(p.ipHashBits - 1, 0) }
    else { val w = x.pad(p.ipHashBits + 4); ((w >> 1) ^ (w >> 4))(p.ipHashBits - 1, 0) }
  def ipHash(pc: UInt, pcValid: Bool, addr: UInt): UInt = {
    val proxy = PCProxy.region(addr, g.pageBytes, p.ipHashBits)
    if (g.hasPC) Mux(pcValid, hashIP(pc), proxy) else proxy
  }
  /** The 16-bit value an access contributes to the IP path. */
  def pathIP(pc: UInt, pcValid: Bool, addr: UInt): UInt = {
    val proxy = PCProxy.region(addr, g.pageBytes, p.pathIpBits)
    if (g.hasPC) Mux(pcValid, pc.pad(p.pathIpBits)(p.pathIpBits - 1, 0), proxy) else proxy
  }
  /** History set of a key: XOR fold of the whole key (histSetFold), like the C++'s tag % 48 every
    * key bit matters. The fold is invertible given tag >> setBits, so the stored tag is unchanged.
    * Berti.scala: low bits. */
  def histSet(tag: UInt): UInt = if (p.histSetFold) PCProxy.fold(tag, setBits) else tag(setBits - 1, 0)
  def hl(line: UInt): UInt = line.pad(p.histLineBits)(p.histLineBits - 1, 0)
  def classify(c: UInt): UInt =
    Mux(c > p.thrL1.U, L1, Mux(c > p.thrL2.U, L2, Mux(c > p.thrL2R.U, L2R, R)))
  def satInc(c: UInt): UInt = Mux(c.andR, c, c + 1.U)
  def argMin(keys: Seq[UInt]): (UInt, UInt) = {
    val l = keys.zipWithIndex.map { case (k, i) => (k, i.U(log2Ceil(keys.size max 2).W)) }
    l.reduceLeft[(UInt, UInt)] { case ((ka, ia), (kb, ib)) =>
      val b = kb < ka; (Mux(b, kb, ka), Mux(b, ib, ia)) } match { case (k, i) => (i, k) }
  }
  def wrapInc(x: UInt): UInt = if (isPow2(W)) x + 1.U else Mux(x === (W - 1).U, 0.U, x + 1.U)
  def wrapDec(x: UInt): UInt = if (isPow2(W)) x - 1.U else Mux(x === 0.U, (W - 1).U, x - 1.U)

  // delta-table entry views
  def nonR(e: BertiGODTBody): UInt = VecInit(e.deltas.map(x => x.valid && x.status =/= R)).asUInt
  def midAct(e: BertiGODTBody): Bool =
    if (p.middleConfidence) !nonR(e).orR && e.ctr >= p.midLaunchCtr.U else false.B
  /** Deltas issued into L1 (status L1, or middle-confidence L1). */
  def launchMask(e: BertiGODTBody): UInt =
    VecInit(e.deltas.map(x => x.valid && x.status === L1)).asUInt |
      Mux(midAct(e), VecInit(e.deltas.map(x => x.valid && x.cov > p.midThrL1.U)).asUInt, 0.U)
  /** Deltas the IP reports at all (L1/L2/L2R, or middle L1/L2): the "seen" set of the path merge. */
  def seenMask(e: BertiGODTBody): UInt =
    nonR(e) | Mux(midAct(e), VecInit(e.deltas.map(x => x.valid && x.cov > p.midThrL2.U)).asUInt, 0.U)

  // ------------------------------------------------------------------ state
  val histMem   = WayMem(p.histSets, Vec(W, new BertiHistEntry(p.ipHashBits - setBits, p.histLineBits, p.timeBits)))
  val histValid = RegInit(VecInit(Seq.fill(p.histSets)(0.U(W.W))))
  val histPtr   = RegInit(VecInit(Seq.fill(p.histSets)(0.U(wayBits.W))))
  // delta table: CAM (valid, tag) + "has something to launch" summary in registers, bodies in a 2R1W SyncReadMem
  val dtV       = RegInit(VecInit(Seq.fill(E)(false.B)))
  val dtTag     = Reg(Vec(E, UInt(p.ipHashBits.W)))
  val dtAnyL    = RegInit(VecInit(Seq.fill(E)(false.B)))
  val dtMem     = SyncReadMem(E, UInt((new BertiGODTBody(p)).getWidth.W))
  val dtPtr     = RegInit(0.U(eBits.W))
  def cam(tag: UInt): Vec[Bool] = VecInit((0 until E).map(i => dtV(i) && dtTag(i) === tag))
  val dtWrEn    = WireDefault(false.B)
  val dtWrIdx   = WireDefault(0.U(eBits.W))
  val dtWrBody  = Wire(new BertiGODTBody(p)); dtWrBody := DontCare
  when (dtWrEn) { dtMem.write(dtWrIdx, dtWrBody.asUInt); dtAnyL(dtWrIdx) := launchMask(dtWrBody).orR }

  val shadow    = SyncReadMem(p.shadowEntries, new BertiShadowEntry(g.lineBits - shIdx, p.latBits))
  val shValid   = RegInit(VecInit(Seq.fill(p.shadowEntries)(false.B)))

  // ------------------------------------------------------------------ access: keys
  val a    = io.access.bits
  val aV   = io.access.valid
  val aTag = ipHash(a.pc, a.pcValid, a.addr)
  val aPath: UInt = if (p.pathSignatures) {
    val pcHist = RegInit(VecInit(Seq.fill(p.pathLen)(0.U(p.pathIpBits.W))))   // pcHist(0) = previous access
    val cur = pathIP(a.pc, a.pcValid, a.addr)
    val raw = (pcHist.reverse :+ cur).foldLeft(0.U(1.W)) { case (acc, x) => (acc << p.pathShift) ^ x }
    when (aV) {
      pcHist(0) := cur
      for (i <- 1 until p.pathLen) pcHist(i) := pcHist(i - 1)
    }
    hashIP(raw)
  } else 0.U(p.ipHashBits.W)

  // miss-context table (B4): path key of recent accesses, read at the miss fill
  val ctxIdxBits = log2Ceil(p.ctxEntries)
  val fillPath = Wire(UInt(p.ipHashBits.W))
  val fillPathV = Wire(Bool())
  if (p.pathSignatures) {
    val ctxV   = RegInit(VecInit(Seq.fill(p.ctxEntries)(false.B)))
    val ctxTag = Reg(Vec(p.ctxEntries, UInt((g.lineBits - ctxIdxBits).W)))
    val ctxKey = Reg(Vec(p.ctxEntries, UInt(p.ipHashBits.W)))
    val fi = io.fill.bits.line(ctxIdxBits - 1, 0)
    fillPathV := ctxV(fi) && ctxTag(fi) === (io.fill.bits.line >> ctxIdxBits)
    fillPath := ctxKey(fi)
    when (aV) {
      val ai = a.line(ctxIdxBits - 1, 0)
      ctxV(ai) := true.B; ctxTag(ai) := a.line >> ctxIdxBits; ctxKey(ai) := aPath
    }
  } else { fillPath := 0.U; fillPathV := false.B }

  // ------------------------------------------------------------------ hit-on-prefetched detection
  val shRd = shadow.read(a.line(shIdx - 1, 0), aV)
  val s1V    = RegNext(aV, false.B)
  val s1Line = RegEnable(a.line, aV)
  val s1Tag  = RegEnable(aTag, aV)
  val s1Path = RegEnable(aPath, aV)
  val s1Time = RegEnable(t, aV)
  val s1Idx  = s1Line(shIdx - 1, 0)
  val s1PfHit = s1V && shValid(s1Idx) && shRd.tag === (s1Line >> shIdx)
  when (s1PfHit) { shValid(s1Idx) := false.B }

  val hitQ = Module(new Queue(new BertiGOTrainEv(p), p.trainQueueDepth))
  hitQ.io.enq.valid := s1PfHit
  hitQ.io.enq.bits.tag := s1Tag
  hitQ.io.enq.bits.line := hl(s1Line)
  hitQ.io.enq.bits.ins := s1Time
  hitQ.io.enq.bits.cutoff := s1Time - shRd.lat
  hitQ.io.enq.bits.search := true.B
  hitQ.io.enq.bits.pathTag := s1Path
  hitQ.io.enq.bits.pathDo := p.pathSignatures.B
  hitQ.io.enq.bits.pathSearch := true.B

  // ------------------------------------------------------------------ fills
  val f    = io.fill.bits
  val fIdx = f.line(shIdx - 1, 0)
  val fLat = f.latency
  when (io.fill.valid) {
    when (f.prefetch) {
      val w = Wire(new BertiShadowEntry(g.lineBits - shIdx, p.latBits))
      w.tag := f.line >> shIdx
      w.lat := Mux(fLat > latMax.U, 0.U, fLat)
      shadow.write(fIdx, w)
      shValid(fIdx) := true.B
    } .otherwise { shValid(fIdx) := false.B }
  }
  val fillQ = Module(new Queue(new BertiGOTrainEv(p), p.trainQueueDepth))
  fillQ.io.enq.valid := io.fill.valid && !f.prefetch
  fillQ.io.enq.bits.tag := ipHash(f.pc, f.pcValid, f.addr)
  fillQ.io.enq.bits.line := hl(f.line)
  fillQ.io.enq.bits.ins := t - fLat(p.timeBits - 1, 0)
  fillQ.io.enq.bits.cutoff := t - (fLat << 1)(p.timeBits - 1, 0)
  fillQ.io.enq.bits.search := fLat =/= 0.U && fLat <= latMax.U
  fillQ.io.enq.bits.pathTag := fillPath
  fillQ.io.enq.bits.pathDo := fillPathV
  fillQ.io.enq.bits.pathSearch := false.B     // BertiGo.cc trains only the IP key at a miss fill

  val arb = Module(new Arbiter(new BertiGOTrainEv(p), 2))
  arb.io.in(0) <> fillQ.io.deq
  arb.io.in(1) <> hitQ.io.deq

  // ------------------------------------------------------------------ training FSM
  // Per event: phase IP (search + insert + allocate), then optionally phase path (same steps under
  // the path key). With trainPipelined, the next phase's history row and delta entry are read in
  // the cycle that finishes the current phase (the history way and delta entry written in that
  // cycle are forwarded), so a phase without new deltas costs one cycle. Without it (Berti.scala
  // timing) an idle cycle (sIdle / sPathRd) separates phases.
  val sIdle :: sSearch :: sAlloc :: sPathRd :: Nil = Enum(4)
  val st = RegInit(sIdle)
  val ev = Reg(new BertiGOTrainEv(p))
  val curTag    = Reg(UInt(p.ipHashBits.W))
  val curSearch = Reg(Bool())
  val pathPend  = RegInit(false.B)
  val searchFin = WireDefault(false.B)   // sSearch finishes the phase this cycle
  val allocFin  = WireDefault(false.B)   // sAlloc finishes the phase this cycle
  val finishing = if (p.trainPipelined) st === sIdle || searchFin || allocFin else st === sIdle || st === sPathRd
  val goPath    = if (p.trainPipelined) finishing && st =/= sIdle && pathPend else st === sPathRd
  arb.io.out.ready := finishing && !goPath
  val trRead = arb.io.out.fire || goPath
  val rdTag  = Mux(goPath, ev.pathTag, arb.io.out.bits.tag)
  val rdSetT = histSet(rdTag)
  val rowRaw = histMem.read(rdSetT, trRead)
  val trHitV = cam(rdTag)
  val trIdx  = OHToUInt(trHitV)
  val trRaw  = dtMem.read(trIdx, trRead).asTypeOf(new BertiGODTBody(p))
  val dHit   = Reg(Bool())
  val dIdx   = Reg(UInt(eBits.W))
  when (trRead) { dHit := trHitV.asUInt.orR; dIdx := trIdx }
  // read-during-write forwarding (only happens with trainPipelined)
  val hWrEn  = WireDefault(false.B)
  val hWrSet = WireDefault(0.U(setBits.W))
  val hWrWay = WireDefault(0.U(wayBits.W))
  val hWrEnt = Wire(new BertiHistEntry(p.ipHashBits - setBits, p.histLineBits, p.timeBits)); hWrEnt := DontCare
  val fwH    = RegNext(trRead && hWrEn && hWrSet === rdSetT, false.B)
  val fwHWay = RegNext(hWrWay)
  val fwHEnt = RegNext(hWrEnt)
  val row    = VecInit((0 until W).map(i => Mux(fwH && fwHWay === i.U, fwHEnt, rowRaw(i))))
  val fwD    = RegNext(trRead && dtWrEn && dtWrIdx === trIdx, false.B)
  val fwDB   = RegNext(dtWrBody)
  val trEnt  = Mux(fwD, fwDB, trRaw)
  val phaseDone = if (p.trainPipelined) sIdle else Mux(pathPend, sPathRd, sIdle)

  val allocMask = RegInit(0.U(W.W))
  val allocDel  = Reg(Vec(W, SInt(p.deltaBits.W)))
  val allocEnt  = Reg(UInt(eBits.W))
  val wEnt      = Reg(new BertiGODTBody(p))      // working copy of the entry being allocated into

  when (st === sSearch) {
    val set   = histSet(curTag)
    val tagHi = curTag >> setBits
    val ptr   = histPtr(set)
    val vbits = histValid(set)
    val ageCut = t - ev.cutoff
    val age    = (0 until W).map(i => Mux(ptr > i.U, ptr -& (i + 1).U, ptr +& (W - 1 - i).U))   // newest = 0
    val timely = (0 until W).map(i => vbits(i) && row(i).tag === tagHi && (t - row(i).time) >= ageCut)
    val same   = (0 until W).map(i => timely(i) && row(i).line === ev.line)
    val stopAge = same.zip(age).map { case (s, ag) => Mux(s, ag.pad(wayBits + 1), W.U) }.reduce((x, y) => Mux(x < y, x, y))
    val dFull  = (0 until W).map(i => ev.line.zext -& row(i).line.zext)
    val sel    = (0 until W).map(i => curSearch && timely(i) && age(i) < stopAge &&
                   dFull(i) < maxDelta.S && dFull(i) > (-maxDelta).S)
    val dd     = dFull.map(_(p.deltaBits - 1, 0).asSInt)
    val anySel = sel.reduce(_ || _)

    val newest = wrapDec(ptr)
    when (!(vbits(newest) && row(newest).line === ev.line)) {
      val ne = Wire(new BertiHistEntry(p.ipHashBits - setBits, p.histLineBits, p.timeBits))
      ne.tag := tagHi; ne.line := ev.line; ne.time := ev.ins
      histMem.write(set, VecInit(Seq.fill(W)(ne)), UIntToOH(ptr, W).asBools)
      hWrEn := true.B; hWrSet := set; hWrWay := ptr; hWrEnt := ne
      histValid(set) := vbits | UIntToOH(ptr, W)
      histPtr(set) := wrapInc(ptr)
    }

    val ent    = trEnt
    val eq     = Seq.tabulate(W, D)((i, s) => ent.deltas(s).valid && ent.deltas(s).delta === dd(i))
    val newMask = VecInit((0 until W).map(i => sel(i) && !eq(i).reduce(_ || _))).asUInt
    st := phaseDone
    searchFin := !(anySel && (!dHit || newMask.orR))
    when (anySel) {
      when (dHit) {
        val roll = ent.ctr === (p.counterMax - 1).U
        val upd  = Wire(new BertiGODTBody(p))
        upd := ent
        upd.ctr := Mux(roll, 0.U, ent.ctr + 1.U)
        for (s <- 0 until D) {
          val m = (0 until W).map(i => sel(i) && eq(i)(s)).reduce(_ || _)
          val base = Mux(roll, 0.U, ent.deltas(s).cov)
          upd.deltas(s).cov := Mux(m, satInc(base), base)
          when (roll) { upd.deltas(s).status := classify(ent.deltas(s).cov) }
        }
        dtWrEn := true.B; dtWrIdx := dIdx; dtWrBody := upd
        wEnt := upd
        allocMask := newMask
        allocEnt := dIdx
        when (newMask.orR) { st := sAlloc }
      } .otherwise {
        val n = Wire(new BertiGODTBody(p))
        n := 0.U.asTypeOf(n)
        n.ctr := 1.U
        dtWrEn := true.B; dtWrIdx := dtPtr; dtWrBody := n
        dtV(dtPtr) := true.B; dtTag(dtPtr) := curTag
        dtPtr := dtPtr + 1.U
        wEnt := n
        allocMask := VecInit(sel).asUInt
        allocEnt := dtPtr
        st := sAlloc
      }
      if (p.allocAgeOrder) {
        // store the candidates newest-first (the C++ walk order) so allocation follows age
        val wayOf = (0 until W).map(a => Mux(ptr > a.U, ptr -& (a + 1).U, ptr +& (W - 1 - a).U)(wayBits - 1, 0))
        val ddV   = VecInit(dd)
        val selNew = Mux(dHit, newMask, VecInit(sel).asUInt)
        for (a <- 0 until W) allocDel(a) := ddV(wayOf(a))
        allocMask := VecInit(wayOf.map(w => selNew(w))).asUInt
      } else {
        for (i <- 0 until W) allocDel(i) := dd(i)
      }
    }
  }

  /** One Berti delta insertion (exists -> cov++, else free slot, else replace lowest R/L2R). */
  def allocOne(ent: BertiGODTBody, d: SInt): BertiGODTBody = {
    val exist = VecInit(ent.deltas.map(x => x.valid && x.delta === d))
    val free  = VecInit(ent.deltas.map(!_.valid))
    val rank  = ent.deltas.map(x => Mux(x.status === R, 0.U(2.W), Mux(x.status === L2R, 1.U(2.W), 2.U(2.W))))
    val (vIdx, vKey) = argMin(rank.zip(ent.deltas).map { case (r, x) => Cat(r, x.cov) })
    val fresh = Wire(new BertiDelta(p.deltaBits, p.covBits))
    fresh.valid := true.B; fresh.delta := d; fresh.cov := 1.U; fresh.status := R
    val upd = Wire(new BertiGODTBody(p))
    upd := ent
    when (exist.asUInt.orR) {
      val ei = OHToUInt(exist)
      upd.deltas(ei).cov := satInc(ent.deltas(ei).cov)
    } .elsewhen (free.asUInt.orR) {
      upd.deltas(PriorityEncoder(free)) := fresh
    } .elsewhen ((vKey >> p.covBits) < 2.U) {
      upd.deltas(vIdx) := fresh
    }
    upd
  }

  when (st === sAlloc) {
    // up to allocPerCycle new deltas per cycle, applied in sequence (lowest history slot first)
    var ent: BertiGODTBody = wEnt
    var mask: UInt = allocMask
    for (_ <- 0 until p.allocPerCycle) {
      val i = PriorityEncoder(mask)
      val nxt = allocOne(ent, allocDel(i))
      val e2 = Wire(new BertiGODTBody(p))
      e2 := Mux(mask.orR, nxt.asUInt, ent.asUInt).asTypeOf(e2)
      ent = e2
      mask = mask & ~UIntToOH(i, W)
    }
    wEnt := ent
    dtWrEn := true.B; dtWrIdx := allocEnt; dtWrBody := ent
    allocMask := mask
    when (mask === 0.U) { st := phaseDone; allocFin := true.B }
  }

  // next phase / next event
  when (goPath) {
    curTag := ev.pathTag; curSearch := ev.pathSearch; pathPend := false.B; st := sSearch
  } .elsewhen (arb.io.out.fire) {
    ev := arb.io.out.bits; curTag := arb.io.out.bits.tag; curSearch := arb.io.out.bits.search
    pathPend := arb.io.out.bits.pathDo; st := sSearch
  }

  // ------------------------------------------------------------------ prediction / issue
  // Trigger: an access whose IP (or IP-path) entry has something to launch. The entry bodies are
  // then read from dtMem (one cycle per phase) into a snapshot that the issue FSM walks.
  val aHitV = cam(aTag)
  val aAny  = aHitV.asUInt.orR && dtAnyL(OHToUInt(aHitV))
  val pHitV = cam(aPath)
  val pAny  = (if (p.pathSignatures) pHitV.asUInt.orR && dtAnyL(OHToUInt(pHitV)) else false.B)

  // Pending slot (Berti: one entry, overwritten by newer triggers) holds a snapshot of the
  // trigger's entries: the IP entry is read at the trigger cycle, the path entry one cycle later.
  val pend    = RegInit(false.B)
  val pLn     = Reg(UInt(g.lineBits.W))
  val pIpD    = Reg(Vec(D, SInt(p.deltaBits.W)))
  val pIpM    = Reg(UInt(D.W))
  val pIpS    = Reg(UInt(D.W))
  val pPD     = Reg(Vec(D, SInt(p.deltaBits.W)))
  val pPM     = Reg(UInt(D.W))
  val ld1V    = RegInit(false.B)
  val ld1Path = Reg(Bool())
  val ld1PIdx = Reg(UInt(eBits.W))
  val ld1PV   = Reg(Bool())
  val ld2V    = RegInit(false.B)
  // walking state
  val act     = RegInit(false.B)
  val curLn   = Reg(UInt(g.lineBits.W))
  val ipD     = Reg(Vec(D, SInt(p.deltaBits.W)))
  val ipM     = Reg(UInt(D.W))
  val pD      = Reg(Vec(D, SInt(p.deltaBits.W)))
  val pM      = Reg(UInt(D.W))

  val trig    = aV && (aAny || pAny)
  val isRdEn  = WireDefault(false.B)
  val isRdIdx = WireDefault(0.U(eBits.W))
  val isRaw   = dtMem.read(isRdIdx, isRdEn).asTypeOf(new BertiGODTBody(p))
  // forward a training write to the same entry in the read cycle (read-during-write)
  val isFwd   = RegNext(isRdEn && dtWrEn && dtWrIdx === isRdIdx, false.B)
  val isFwdB  = RegEnable(dtWrBody, isRdEn)
  val isEnt   = Mux(isFwd, isFwdB, isRaw)

  val phaseP = !ipM.orR                 // IP deltas first, then path deltas
  val live   = Mux(phaseP, pM, ipM)
  val curD   = Mux(phaseP, pD, ipD)
  val out  = Module(new PFOutput(g))
  val absD = curD.zipWithIndex.map { case (d, s) =>
    Mux(live(s), Mux(d < 0.S, 0.S -& d, d).asUInt.pad(p.deltaBits), ((1 << p.deltaBits) - 1).U) }
  val (sIdx, _) = argMin(absD)
  val cand = (curLn.zext + curD(sIdx)).asUInt(g.lineBits - 1, 0)
  val candV = act && live.orR
  val candTaken = Wire(Bool())        // the current candidate leaves the FSM this cycle

  // page bitmap returned by the demand mark of the access one cycle ago (bulk pre-filter of a
  // trigger's same-page deltas, see B1)
  val pfV   = WireDefault(false.B)
  val pfPg  = WireDefault(0.U(g.lineBits.W))
  val pfMap = WireDefault(0.U((1 << g.pageOffBits).W))
  io.req <> out.io.out
  if (p.regionFilter) {
    // ---------------------------------------------------------------- region bitmap filter (B1, B3)
    val fsBits   = log2Ceil(p.filterSets)
    val mapBits  = 1 << g.pageOffBits
    val fTagBits = (g.pageNumBits - fsBits) max 1
    val fW       = p.filterWays
    val epShift  = log2Ceil(p.filterEvictWindow / 4)
    val fc       = RegInit(0.U((epShift + p.filterStampBits).W))
    when (io.fill.valid) { fc := fc + 1.U }
    val epoch    = fc >> epShift
    val fmem     = WayMem(p.filterSets, Vec(fW, new BertiGOFilterEntry(fTagBits, mapBits, p.filterStampBits)))
    val nru      = RegInit(VecInit(Seq.fill(p.filterSets)(0.U(fW.W))))
    val fvalid   = RegInit(VecInit(Seq.fill(p.filterSets)(0.U(fW.W))))

    val skid = Module(new Queue(new PFRequest(g), 3))
    val s1F  = RegInit(false.B)        // stage-1 op valid
    val s1C  = Reg(Bool())             // stage-1 op is a candidate
    val s1L  = Reg(UInt(g.lineBits.W))
    val starve = RegInit(0.U(2.W))

    val crosses = if (g.virtual) false.B else (cand >> g.pageOffBits) =/= (curLn >> g.pageOffBits)
    val room    = (skid.io.count +& (s1F && s1C).asUInt) < 3.U
    val candWant = candV && !crosses && room
    val candWins = candWant && (!aV || starve >= p.filterStarve.U)
    starve := Mux(candWant && !candWins, Mux(starve.andR, starve, starve + 1.U), 0.U)
    candTaken := candWins || (candV && crosses)

    val opV = aV || candWant
    val opL = Mux(candWins, cand, a.line)
    val rdSet = (opL >> g.pageOffBits)(fsBits - 1, 0)
    val raw = fmem.read(rdSet, opV)
    s1F := opV; s1C := candWins; s1L := opL

    // forwarding of the previous cycle's write
    val lwV   = RegInit(false.B)
    val lwSet = Reg(UInt(fsBits.W))
    val lwWay = Reg(UInt(log2Ceil(fW max 2).W))
    val lwEnt = Reg(new BertiGOFilterEntry(fTagBits, mapBits, p.filterStampBits))

    val s1Page = s1L >> g.pageOffBits
    val s1Set  = s1Page(fsBits - 1, 0)
    val s1FTag = (s1Page >> fsBits).pad(fTagBits)(fTagBits - 1, 0)
    val s1Off  = s1L(g.pageOffBits - 1, 0)
    val rowF   = VecInit((0 until fW).map(w => Mux(lwV && lwSet === s1Set && lwWay === w.U, lwEnt, raw(w))))
    val vRow   = fvalid(s1Set)
    val liveF  = VecInit(rowF.zipWithIndex.map { case (e, w) =>
                   vRow(w) && e.bitmap =/= 0.U && (epoch - e.stamp)(p.filterStampBits - 1, 0) < 4.U })
    val hitF   = VecInit((0 until fW).map(w => liveF(w) && rowF(w).tag === s1FTag))
    val fHit   = hitF.asUInt.orR
    val hWay   = OHToUInt(hitF)
    val hEnt   = rowF(hWay)
    val filtered = s1C && fHit && hEnt.bitmap(s1Off)
    val nruRow = nru(s1Set)
    val freeF  = ~liveF.asUInt
    val nruVic = Mux((~nruRow).orR, PriorityEncoder(~nruRow), 0.U)
    val way    = Mux(fHit, hWay, Mux(freeF.orR, PriorityEncoder(freeF), nruVic))
    val ne     = Wire(new BertiGOFilterEntry(fTagBits, mapBits, p.filterStampBits))
    ne.tag    := s1FTag
    ne.bitmap := Mux(fHit, hEnt.bitmap, 0.U) | UIntToOH(s1Off, mapBits)
    ne.stamp  := epoch
    val doW = s1F && !filtered
    lwV := doW; lwSet := s1Set; lwWay := way; lwEnt := ne
    when (doW) {
      fmem.write(s1Set, VecInit(Seq.fill(fW)(ne)), UIntToOH(way, fW).asBools)
      val touched = nruRow | UIntToOH(way, fW)
      nru(s1Set) := Mux(touched.andR, UIntToOH(way, fW), touched)
      fvalid(s1Set) := vRow | UIntToOH(way, fW)
    }
    if (p.debug) {
      when (s1F && s1C) { printf(cf"[BG] cand line=${s1L}%x filtered=${filtered} hit=${fHit} way=${way}\n") }
      when (s1F && !s1C) { printf(cf"[BG] mark line=${s1L}%x hit=${fHit} way=${way}\n") }
    }
    pfV := s1F && !s1C; pfPg := s1Page; pfMap := ne.bitmap
    skid.io.enq.valid := s1F && s1C && !filtered
    skid.io.enq.bits.addr := Cat(s1L, 0.U(g.offBits.W))
    skid.io.enq.bits.write := false.B
    out.io.in <> skid.io.deq
    out.io.base.valid := false.B
    out.io.base.bits := 0.U
  } else {
    out.io.in.valid := candV
    out.io.in.bits.addr := Cat(cand, 0.U(g.offBits.W))
    out.io.in.bits.write := false.B
    out.io.base.valid := act
    out.io.base.bits := Cat(curLn, 0.U(g.offBits.W))
    candTaken := candV && out.io.in.ready
  }

  val pMapV = RegInit(false.B)
  val pMap  = Reg(UInt((1 << g.pageOffBits).W))
  val ldMapV = ld1V && pfV && pfPg === (pLn >> g.pageOffBits)
  /** Drop deltas whose target is in the trigger's page and already marked in the filter. */
  def prefilt(e: BertiGODTBody, mapV: Bool, map: UInt): UInt =
    ~Mux(mapV, VecInit(e.deltas.map { x =>
      val tgt = (pLn.zext + x.delta).asUInt(g.lineBits - 1, 0)
      (tgt >> g.pageOffBits) === (pLn >> g.pageOffBits) && map(tgt(g.pageOffBits - 1, 0))
    }).asUInt, 0.U(D.W))
  when (ld1V) { pMapV := ldMapV; pMap := pfMap }
  // snapshot loading
  ld2V := false.B
  when (ld1V) {
    val e = isEnt
    when (!ld1Path) {
      for (k <- 0 until D) pIpD(k) := e.deltas(k).delta
      pIpM := launchMask(e) & prefilt(e, ldMapV, pfMap); pIpS := seenMask(e); pPM := 0.U
      when (ld1PV) { isRdEn := true.B; isRdIdx := ld1PIdx; ld2V := true.B } .otherwise { pend := true.B }
    } .otherwise {
      pIpM := 0.U; pIpS := 0.U
      for (k <- 0 until D) pPD(k) := e.deltas(k).delta
      pPM := launchMask(e) & prefilt(e, ldMapV, pfMap)
      pend := true.B
    }
  }
  // a snapshot completing while the walker is idle starts it directly (same latency as Berti.scala)
  val ldDone  = (ld1V && !(!ld1Path && ld1PV)) || ld2V
  val direct  = ldDone && !act && !pend
  when (ld2V) {
    val e = isEnt
    for (k <- 0 until D) pPD(k) := e.deltas(k).delta
    val dup = VecInit(e.deltas.map(x => (0 until D).map(j => pIpS(j) && pIpD(j) === x.delta).reduce(_ || _))).asUInt
    pPM := launchMask(e) & ~dup & prefilt(e, pMapV, pMap)
    pend := true.B
  }
  // walk
  when (act) {
    when (!live.orR) { act := false.B }
    .elsewhen (candTaken) {
      val rest = live & ~UIntToOH(sIdx, D)
      when (phaseP) { pM := rest } .otherwise { ipM := rest }
      when (rest === 0.U && (phaseP || !pM.orR)) { act := false.B }
    }
  } .elsewhen (pend) {
    act := true.B
    curLn := pLn; ipD := pIpD; ipM := pIpM; pD := pPD; pM := pPM
    pend := false.B
  } .elsewhen (direct) {
    val e = isEnt
    val m = launchMask(e) & Mux(ld2V, prefilt(e, pMapV, pMap), prefilt(e, ldMapV, pfMap))
    act := true.B
    curLn := pLn
    when (ld2V) {
      val dup = VecInit(e.deltas.map(x => (0 until D).map(j => pIpS(j) && pIpD(j) === x.delta).reduce(_ || _))).asUInt
      ipD := pIpD; ipM := pIpM
      for (k <- 0 until D) pD(k) := e.deltas(k).delta
      pM := m & ~dup
    } .elsewhen (ld1Path) {
      ipM := 0.U
      for (k <- 0 until D) pD(k) := e.deltas(k).delta
      pM := m
    } .otherwise {
      for (k <- 0 until D) ipD(k) := e.deltas(k).delta
      ipM := m; pM := 0.U
    }
    pend := false.B
  }
  if (p.debug) {
    when (fillQ.io.enq.valid && !fillQ.io.enq.ready) { printf(cf"[BG] drop fill ev\n") }
    when (hitQ.io.enq.valid && !hitQ.io.enq.ready) { printf(cf"[BG] drop hit ev\n") }
    when (st === sSearch) { printf(cf"[BG] search tag=${curTag}%x path=${pathPend} srch=${curSearch} dHit=${dHit}\n") }
    when (st === sAlloc) { printf(cf"[BG] alloc mask=${allocMask}%x\n") }
    when (trig) { printf(cf"[BG] trig line=${a.line}%x ip=${aAny} path=${pAny}\n") }
  }
  // a new trigger replaces the pending slot (and any snapshot still loading)
  ld1V := trig
  when (trig) {
    pend := false.B
    ld2V := false.B
    isRdEn := true.B; isRdIdx := Mux(aAny, OHToUInt(aHitV), OHToUInt(pHitV))
    ld1Path := !aAny; ld1PIdx := OHToUInt(pHitV); ld1PV := aAny && pAny
    pLn := a.line
  }
}
