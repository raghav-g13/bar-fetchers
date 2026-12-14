// EDP: the Entangling Data Prefetcher (L1D component).
//
// Citation: A. Navarro-Torres, S. Singh, B. Panda, A. Ros, "The Entangling Data Prefetcher",
//   4th Data Prefetching Championship (DPC-4), 2025 (joint 3rd place).
// Ported from the DPC-4 submission source submissions/EDP/edp/{edp.cc, edp.h, filter.h,
//   cacheStruct.hh} and the paper final-versions/EDP-final.pdf. Where code and paper disagree the
//   code (what produced the published numbers) is followed unless noted.
//
// Mechanism (per the paper, section 2):
//   * ipTag = (ip ^ ip>>2 ^ ip>>5) & 0x3FFF.
//   * Instruction history: global FIFO of IPs that missed, with miss timestamps.
//   * Data history: per-IP (set = ipTag % 32) FIFO of (ipTag, 12-bit line addr, timestamp) of
//     demand-miss fills and prefetch hits.
//   * Training (on a demand fill with latency L, or on the first demand hit to a prefetched line
//     whose prefetch took L): init = (fill time - 2L) for fills / (now - L) for prefetch hits.
//     - IP_trigger(s): the 4 newest instruction-history entries with ts <= init (else the IP itself).
//     - Local deltas: newest-first walk of the IP's data history, entries with ts <= init,
//       |delta| <= maxStride, stop on a zero delta (see deviations), at most 17 deltas.
//     - Delta table (per IP_target): +1 confidence for each seen delta (new deltas take an
//       R-level slot); every 16 trainings, deltas with conf >= 7 become L1D, >= 5 become L2,
//       others R (replaceable); confidences reset.
//     - Last address table (IP -> last line, direction, pointer into the delta table).
//     - Entangling table (IP_trigger -> up to 4 pointers into the last address table).
//   * Triggering: on every access by an IP that has entangled targets, for each target take its
//     last address and its L1D (and L2) deltas, sorted by |delta|, push base+delta into the
//     proxy prefetch queues (to-L1D / to-L2, 16 entries each, drop oldest, dedup), then clear the
//     entangling pointers (they are re-learned by later training).
//   * Issue: pop the to-L1D PPQ (then to-L2) and drop lines present in the prefetch (Bloom)
//     filter; set the filter on every demand access and every issued prefetch.
//
// Structure sizes (defaults = published sizes) and storage at L1D (addrBits 40 -> 34-bit lines):
//   Instruction history   32 x (14b ip + 16b ts + v)                         =    992 b
//   Data history          32 sets x 32 ways x (14b ip + 16b ts + 12b addr)    = 43,008 b (+352 b ptrs)
//   Delta table           512 x (14b tag + 4b confG + 16 x (8b delta + 4b conf + 2b level + v))
//                         + valid/NRU                                          = 133,120 b
//   Last address table    32 x (14b tag + 2b dir + 34b line + 9b ptr + v + lv + nru) = 1,984 b
//   Entangling table      64 x (14b tag + 4 x (5b ptr + v) + v + nru)          =  2,560 b
//   Proxy prefetch queue  16 x 34b (to-L1D only by default; 2nd queue if issueL2Deltas) = 544 b
//   Prefetch filter       65,536 bits (8 KiB, as in filter.h; 2 hash functions) = 65,536 b
//   Prefetched-line table 512 x (v + 8b partial tag + 12b latency)             = 10,752 b
//   Total ~= 258.9 Kb = 31.6 KiB  (<= 32 KiB L1D budget; paper: 31.98 KB). `EDPParams.storageBits`
//   computes and prints it at elaboration.
//
// PC usage: the IP is the core of the design (trigger/target IPs). At L1D the real PC is used.
// If instantiated without a PC (L2/LLC; not a published configuration) the authors offer no
// PC-free variant; we use a proxy: the IP tag is the XOR-fold of the 4 KiB page number of the
// access, so "instructions" become pages (deltas are learned per page and pages are entangled
// with earlier-missing pages). This is our own proposal, flagged via `pcProxy`.
//
// Out of scope: the DPC-4 build also ran Pythia at L2 and an LLC "infollc" monitor that throttles
// the L1D degree (16/4/1/off) from LLC/DRAM-bandwidth state; neither is ported (the degree is a
// fixed parameter, `issuesPerTarget` = 16).
//
// Deviations from the original:
//  1. Delta table is 64 sets x 8 ways (NRU per set) in a SyncReadMem instead of 512-entry fully
//     associative (paper section 5 itself says the FA structures are not a feasible implementation).
//     Data history, delta table, prefetch filter and prefetched-line table are SyncReadMems;
//     training and triggering run in one sequential engine (1 delta / cycle), with small job
//     queues; jobs arriving while the queues are full are dropped.
//  2. Misses are only visible at fill time on this interface, so the instruction history is
//     written at the demand fill with timestamp (now - latency) = the miss time, instead of at
//     the miss. The FIFO is thus ordered by fill, not by miss.
//  3. Prefetch hits are detected with a direct-mapped 512-entry prefetched-line table (partial
//     tags) written on fills, standing in for the per-line timestamp the paper adds to the L1D
//     ("shadow cache" in the code). Partial-tag aliasing can cause rare spurious training.
//  4. Prefetch filter eviction-clear: the interface has no eviction address, so instead of
//     clearing a line's bits on its eviction, one 64-bit row per filter bank is cleared every
//     `filterFillsPerRowClear` fills (sweep), so a stale bit lives about one L1D turnover. The
//     64 Kb filter is split into two 32 Kb banks (one per hash function).
//  5. 16-bit timestamps compared modulo 2^16 (the code compares masked values without wrap
//     handling); data-history addresses are 12 bits everywhere and deltas are 12-bit modular
//     differences (the code mixes full and 12-bit addresses). maxStride = 127 (8-bit deltas, as in
//     the paper's storage table; the code allows 128).
//  6. Confidences are 4-bit saturating at 15 (code: saturate at 16); identical behaviour since
//     every threshold is <= 15 and confidences are reset each 16-training epoch. The dead L2R
//     level (confL2R == confL2C in the code) is not implemented; levels are L1D/L2/I(new)/R.
//  7. The code permanently std::sort()s the delta slots on every trigger (changing which R slot a
//     new delta later takes); we emit in sorted order without reordering storage. Candidates are
//     emitted target by target (sorted by level then |delta|) instead of interleaved across
//     targets; PPQ order differs only when more than 16 candidates are generated at once.
//  8. The issue path has no MSHR-occupancy test and no fill-level choice: this interface cannot
//     ask for an L2-only fill. By default L2-level (medium confidence) deltas are NOT issued
//     (`issueL2Deltas = false`); set it to issue them into the L1D when the to-L1D PPQ is empty.
//     Backpressure from the cache replaces the PQ/RQ occupancy test.
//  9. Zero deltas: the code adds a zero delta only when no trigger IP differs from the target (and
//     stops at a zero delta otherwise), the opposite of the paper text ("including the delta zero
//     when IP_trigger differs from IP_target"). Default follows the code; `paperZeroDelta = true`
//     follows the paper.
// 10. When !g.virtual, candidates leaving the 4 KiB page of the target's last address are dropped
//     at PPQ insertion.

package barf.study

import chisel3._
import chisel3.util._

case class EDPParams(
  ipTagBits: Int = 14,
  tsBits: Int = 16,
  instHistSize: Int = 32,
  numFindTriggers: Int = 4,
  dataHistSets: Int = 32,
  dataHistWays: Int = 32,
  dataAddrBits: Int = 12,
  deltaSets: Int = 64,
  deltaWays: Int = 8,
  numDeltas: Int = 16,
  deltaBits: Int = 8,
  maxStride: Int = 127,
  maxConf: Int = 16,
  confL1D: Int = 7,
  confL2: Int = 5,
  latEntries: Int = 32,
  etEntries: Int = 64,
  etTargets: Int = 4,
  issuesPerTarget: Int = 16,
  ppqDepth: Int = 16,
  issueL2Deltas: Boolean = false,
  filterBits: Int = 65536,
  filterFillsPerRowClear: Int = 1,
  shadowEntries: Int = 512,
  shadowTagBits: Int = 8,
  shadowLatBits: Int = 12,
  trainQDepth: Int = 2,
  triggerQDepth: Int = 2,
  paperZeroDelta: Boolean = false
) extends StudyPrefetcherParams {
  val name = "EDP"
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D)
  val usesPC = true
  override val pcProxy = "IP tag = XOR-fold of the 4 KiB page number (pages act as trigger/target 'IPs')"
  def build(g: PFGeometry) = {
    val s = storageBits(g)
    println(f"[barf.study] EDP storage at ${g.level.name}: ${s.map { case (k, v) => s"$k=$v" }.mkString(" ")} " +
      f"total=${s.map(_._2).sum} bits = ${s.map(_._2).sum / 8192.0}%.2f KiB")
    new EDPPrefetcher(this, g)
  }

  require(isPow2(instHistSize) && isPow2(dataHistSets) && isPow2(dataHistWays) && isPow2(deltaSets) &&
    isPow2(deltaWays) && isPow2(latEntries) && isPow2(etEntries) && isPow2(ppqDepth) && isPow2(shadowEntries))
  require(isPow2(maxConf) && confL1D < maxConf && confL2 <= confL1D)
  require(maxStride < (1 << (deltaBits - 1)) && maxStride < (1 << (dataAddrBits - 1)))
  require(filterBits % 128 == 0 && isPow2(filterBits))
  def confBits = log2Ceil(maxConf)
  def slotBits = deltaBits + confBits + 2 + 1
  def dPtrBits = log2Ceil(deltaSets * deltaWays)

  def storageBits(g: PFGeometry): Seq[(String, Int)] = Seq(
    "instHist" -> (instHistSize * (ipTagBits + tsBits + 1) + log2Ceil(instHistSize)),
    "dataHist" -> (dataHistSets * dataHistWays * (ipTagBits + tsBits + dataAddrBits) +
      dataHistSets * (log2Ceil(dataHistWays) + log2Ceil(dataHistWays + 1))),
    "deltaTable" -> (deltaSets * deltaWays * (ipTagBits + confBits + numDeltas * slotBits + 2)),
    "lastAddr" -> (latEntries * (ipTagBits + 2 + g.lineBits + dPtrBits + 3)),
    "entangling" -> (etEntries * (ipTagBits + etTargets * (log2Ceil(latEntries) + 1) + 2)),
    "ppq" -> ((if (issueL2Deltas) 2 else 1) * ppqDepth * g.lineBits),
    "filter" -> filterBits,
    "pfLineTable" -> (shadowEntries * (1 + shadowTagBits + shadowLatBits)))
}

object EDPLevel {
  val L1D = 0.U(2.W)
  val L2 = 1.U(2.W)
  val I = 2.U(2.W)
  val R = 3.U(2.W)
}

class EDPSlot(p: EDPParams) extends Bundle {
  val delta = SInt(p.deltaBits.W)
  val conf = UInt(p.confBits.W)
  val level = UInt(2.W)
  val used = Bool()
}
class EDPDeltaEntry(p: EDPParams) extends Bundle {
  val tag = UInt(p.ipTagBits.W)
  val confG = UInt(p.confBits.W)
  val slots = Vec(p.numDeltas, new EDPSlot(p))
}
class EDPHistEntry(p: EDPParams) extends Bundle {
  val tag = UInt(p.ipTagBits.W)
  val ts = UInt(p.tsBits.W)
  val addr = UInt(p.dataAddrBits.W)
}
class EDPIHEntry(p: EDPParams) extends Bundle {
  val tag = UInt(p.ipTagBits.W)
  val ts = UInt(p.tsBits.W)
}
class EDPShadowEntry(p: EDPParams) extends Bundle {
  val valid = Bool()
  val tag = UInt(p.shadowTagBits.W)
  val lat = UInt(p.shadowLatBits.W)
}
class EDPLATEntry(p: EDPParams, lineBits: Int) extends Bundle {
  val valid = Bool()
  val tag = UInt(p.ipTagBits.W)
  val dir = UInt(2.W) // 0 none, 1 up, 2 down
  val lastValid = Bool()
  val last = UInt(lineBits.W)
  val dPtr = UInt(p.dPtrBits.W)
}
class EDPETEntry(p: EDPParams) extends Bundle {
  val valid = Bool()
  val tag = UInt(p.ipTagBits.W)
  val ptr = Vec(p.etTargets, UInt(log2Ceil(p.latEntries).W))
  val pv = Vec(p.etTargets, Bool())
}
class EDPTrainJob(p: EDPParams, lineBits: Int) extends Bundle {
  val ip = UInt(p.ipTagBits.W)
  val line = UInt(lineBits.W)
  val init = UInt(p.tsBits.W) // absolute timestamp: entries with ts <= init are timely
}
class EDPTriggerJob(p: EDPParams) extends Bundle {
  val ptr = Vec(p.etTargets, UInt(log2Ceil(p.latEntries).W))
  val pv = Vec(p.etTargets, Bool())
}

/** Proxy prefetch queue: FIFO of line addresses, drops the oldest when full, deduplicates. */
class EDPPPQ(lineBits: Int, depth: Int) extends Module {
  val io = IO(new Bundle {
    val enq = Flipped(Valid(UInt(lineBits.W)))
    val skip = Input(Bool())                    // external dedup (e.g. already in the other PPQ)
    val query = Input(UInt(lineBits.W))
    val contains = Output(Bool())
    val deq = Decoupled(UInt(lineBits.W))
  })
  val w = log2Ceil(depth)
  val buf = Reg(Vec(depth, UInt(lineBits.W)))
  val head = RegInit(0.U(w.W))
  val tail = RegInit(0.U(w.W))
  val count = RegInit(0.U((w + 1).W))
  val live = VecInit((0 until depth).map(i => (i.U(w.W) - head)(w - 1, 0) < count))
  def has(l: UInt) = (0 until depth).map(i => live(i) && buf(i) === l).reduce(_ || _)
  io.contains := has(io.query)
  val full = count === depth.U
  io.deq.valid := count =/= 0.U
  io.deq.bits := buf(head)
  val doDeq = io.deq.fire
  val doEnq = io.enq.valid && !io.skip && !has(io.enq.bits)
  when(doEnq) {
    buf(tail) := io.enq.bits
    tail := tail + 1.U
  }
  when(doDeq || (doEnq && full)) { head := head + 1.U } // full + enq: overwrite (drop) the oldest
  when(doEnq && !doDeq && !full) { count := count + 1.U }
    .elsewhen(doDeq && !doEnq) { count := count - 1.U }
}

object EDPState extends ChiselEnum {
  val idle, trRead, trScan, trCommit, trEt, gRead, gSel, gEmit = Value
}

class EDPPrefetcher(p: EDPParams, g: PFGeometry) extends StudyPrefetcher(g) {
  import EDPState._
  val TB = p.ipTagBits
  val LB = g.lineBits
  val now16 = now(p.tsBits - 1, 0)
  def age(ts: UInt): UInt = (now16 - ts)(p.tsBits - 1, 0)

  def ipOf(addr: UInt, pc: UInt): UInt =
    if (g.hasPC) { val x = pc.pad(TB); (x ^ (x >> 2) ^ (x >> 5))(TB - 1, 0) }
    else PCProxy.region(addr, g.pageBytes, TB)
  def pcOk(v: Bool): Bool = if (g.hasPC) v else true.B

  /** NRU (Cache_Berti): victim = first way with nru==0, else clear all and use way 0. */
  def nruVictim(nru: UInt): (UInt, UInt) = {
    val free = ~nru
    val any = free.orR
    val idx = Mux(any, PriorityEncoder(free), 0.U)
    (idx, Mux(any, nru | UIntToOH(idx, nru.getWidth), UIntToOH(0.U, nru.getWidth)))
  }
  def newestFirst[T <: Data](v: Seq[T], ptr: UInt): Seq[T] = {
    val n = v.length; val w = log2Ceil(n)
    val vv = VecInit(v)
    (0 until n).map(k => vv((ptr - (k + 1).U)(w - 1, 0)))
  }

  // ------------------------------------------------------------------ state
  val ih = Reg(Vec(p.instHistSize, new EDPIHEntry(p)))
  val ihV = RegInit(VecInit(Seq.fill(p.instHistSize)(false.B)))
  val ihPtr = RegInit(0.U(log2Ceil(p.instHistSize).W))

  val dh = WayMem(p.dataHistSets, Vec(p.dataHistWays, new EDPHistEntry(p)))
  val dhPtr = RegInit(VecInit(Seq.fill(p.dataHistSets)(0.U(log2Ceil(p.dataHistWays).W))))
  val dhCnt = RegInit(VecInit(Seq.fill(p.dataHistSets)(0.U(log2Ceil(p.dataHistWays + 1).W))))

  val dt = WayMem(p.deltaSets, Vec(p.deltaWays, new EDPDeltaEntry(p)))
  val dtValid = RegInit(VecInit(Seq.fill(p.deltaSets)(0.U(p.deltaWays.W))))
  val dtNru = RegInit(VecInit(Seq.fill(p.deltaSets)(0.U(p.deltaWays.W))))

  val lat = RegInit(VecInit(Seq.fill(p.latEntries)(0.U.asTypeOf(new EDPLATEntry(p, LB)))))
  val latNru = RegInit(0.U(p.latEntries.W))
  val et = RegInit(VecInit(Seq.fill(p.etEntries)(0.U.asTypeOf(new EDPETEntry(p)))))
  val etNru = RegInit(0.U(p.etEntries.W))

  val trainQ = Module(new Queue(new EDPTrainJob(p, LB), p.trainQDepth))
  val trigQ = Module(new Queue(new EDPTriggerJob(p), p.triggerQDepth))
  val ppq1 = Module(new EDPPPQ(LB, p.ppqDepth))
  val ppq2 = if (p.issueL2Deltas) Some(Module(new EDPPPQ(LB, p.ppqDepth))) else None

  // ------------------------------------------------------------------ access path
  val acc = io.access
  val accLine = acc.bits.line
  val accIp = ipOf(acc.bits.addr, acc.bits.pc)
  val accOk = acc.valid && pcOk(acc.bits.pcValid) && accIp =/= 0.U

  // Last address table: every access of a tracked IP updates its last address.
  val latHitVec = VecInit(lat.map(e => e.valid && e.tag === accIp))
  when(accOk && latHitVec.asUInt.orR) {
    val i = PriorityEncoder(latHitVec)
    lat(i).last := accLine
    lat(i).lastValid := true.B
    latNru := latNru | UIntToOH(i, p.latEntries)
  }
  // Entangling table: an access by an IP_trigger launches prefetches for its targets.
  val etHitVec = VecInit(et.map(e => e.valid && e.tag === accIp))
  val etHit = etHitVec.asUInt.orR
  val etIdx = PriorityEncoder(etHitVec)
  trigQ.io.enq.valid := accOk && etHit && et(etIdx).pv.asUInt.orR
  trigQ.io.enq.bits.ptr := et(etIdx).ptr
  trigQ.io.enq.bits.pv := et(etIdx).pv
  when(accOk && etHit) { etNru := etNru | UIntToOH(etIdx, p.etEntries) }
  when(trigQ.io.enq.fire) { et(etIdx).pv.foreach(_ := false.B) }

  // Prefetched-line table: detect the first demand hit on a line we prefetched.
  val shIdxBits = log2Ceil(p.shadowEntries)
  def shIdx(l: UInt) = l(shIdxBits - 1, 0)
  def shTag(l: UInt) = PCProxy.fold(l >> shIdxBits, p.shadowTagBits)
  val sh = SyncReadMem(p.shadowEntries, new EDPShadowEntry(p))
  val shRd = sh.read(shIdx(accLine), acc.valid)
  val a1Valid = RegNext(accOk, false.B)
  val a1Line = Reg(UInt(LB.W)); a1Line := accLine
  val a1Ip = Reg(UInt(TB.W)); a1Ip := accIp
  val pfHit = a1Valid && shRd.valid && shRd.tag === shTag(a1Line)

  // ------------------------------------------------------------------ fill path / training events
  val fill = io.fill
  val fillIp = ipOf(fill.bits.addr, fill.bits.pc)
  val fillTrain = fill.valid && !fill.bits.prefetch && pcOk(fill.bits.pcValid) && fillIp =/= 0.U &&
    fill.bits.latency =/= 0.U
  val maxD = (1 << (p.tsBits - 1)) - 1
  val lat16 = Mux(fill.bits.latency > maxD.U, maxD.U, fill.bits.latency)
  val fillD = Mux((lat16 << 1) > maxD.U, maxD.U, lat16 << 1) // init = miss time - latency

  // shadow writes: fills (prefetch -> valid entry, demand -> invalidate), else clear on prefetch hit
  val shW = Wire(new EDPShadowEntry(p))
  shW.valid := fill.bits.prefetch
  shW.tag := shTag(fill.bits.line)
  shW.lat := Mux(fill.bits.latency >= (1 << p.shadowLatBits).U, ((1 << p.shadowLatBits) - 1).U, fill.bits.latency)
  when(fill.valid || pfHit) { // single write port; a clear that collides with a fill is dropped
    sh.write(Mux(fill.valid, shIdx(fill.bits.line), shIdx(a1Line)),
      Mux(fill.valid, shW, 0.U.asTypeOf(new EDPShadowEntry(p))))
  }

  // instruction history: demand misses, timestamped at the miss
  when(fillTrain) {
    ih(ihPtr).tag := fillIp
    ih(ihPtr).ts := now16 - lat16
    ihV(ihPtr) := true.B
    ihPtr := ihPtr + 1.U
  }

  // one training event per cycle: demand fill first, else prefetch hit
  val evValid = fillTrain || pfHit
  val evIp = Mux(fillTrain, fillIp, a1Ip)
  val evLine = Mux(fillTrain, fill.bits.line, a1Line)
  val evD = Mux(fillTrain, fillD, shRd.lat)
  trainQ.io.enq.valid := evValid
  trainQ.io.enq.bits.ip := evIp
  trainQ.io.enq.bits.line := evLine
  trainQ.io.enq.bits.init := now16 - evD

  // data history insert (always, even if the training job is dropped): ts = now (fill/hit time)
  val dhSetBits = log2Ceil(p.dataHistSets)
  val dhWSet = evIp(dhSetBits - 1, 0)
  val dhWEntry = Wire(new EDPHistEntry(p))
  dhWEntry.tag := evIp
  dhWEntry.ts := now16
  dhWEntry.addr := evLine(p.dataAddrBits - 1, 0)
  when(evValid) {
    dh.write(dhWSet, VecInit(Seq.fill(p.dataHistWays)(dhWEntry)), UIntToOH(dhPtr(dhWSet), p.dataHistWays).asBools)
    dhPtr(dhWSet) := dhPtr(dhWSet) + 1.U
    when(dhCnt(dhWSet) =/= p.dataHistWays.U) { dhCnt(dhWSet) := dhCnt(dhWSet) + 1.U }
  }

  // ------------------------------------------------------------------ engine (training + triggering)
  val state = RegInit(idle)
  val job = Reg(new EDPTrainJob(p, LB))
  val tjob = Reg(new EDPTriggerJob(p))
  val trig = Reg(Vec(p.numFindTriggers, UInt(TB.W)))
  val trigV = Reg(Vec(p.numFindTriggers, Bool()))
  val diffIp = Reg(Bool())
  val dhRdPtr = Reg(UInt(log2Ceil(p.dataHistWays).W))
  val dhRdCnt = Reg(UInt(log2Ceil(p.dataHistWays + 1).W))
  val scanMask = Reg(UInt(p.dataHistWays.W))
  val strides = Reg(Vec(p.dataHistWays, SInt(p.deltaBits.W)))
  val W = Reg(new EDPDeltaEntry(p))
  val dtHit = Reg(Bool())
  val dtWay = Reg(UInt(log2Ceil(p.deltaWays).W))
  val found = Reg(Bool())
  val nFound = Reg(UInt(log2Ceil(p.numDeltas + 2).W))
  val dir = Reg(UInt(2.W))
  val latIdx = Reg(UInt(log2Ceil(p.latEntries).W))
  val k = Reg(UInt(log2Ceil(p.etTargets max p.numFindTriggers).W))
  val gBase = Reg(UInt(LB.W))
  val gOk = Reg(Bool())
  val gWay = Reg(UInt(log2Ceil(p.deltaWays).W))
  val gSlots = Reg(Vec(p.numDeltas, new EDPSlot(p)))
  val gElig = Reg(UInt(p.numDeltas.W))
  val gCnt = Reg(UInt(log2Ceil(p.issuesPerTarget + 1).W))

  val dtSetBits = log2Ceil(p.deltaSets)
  val dtWayBits = log2Ceil(p.deltaWays)
  val dhRdAddr = WireDefault(job.ip(dhSetBits - 1, 0))
  val dhRdEn = WireDefault(false.B)
  val dhRow = dh.read(dhRdAddr, dhRdEn)
  val dtRdAddr = WireDefault(job.ip(dtSetBits - 1, 0))
  val dtRdEn = WireDefault(false.B)
  val dtRow = dt.read(dtRdAddr, dtRdEn)

  trigQ.io.deq.ready := state === idle
  trainQ.io.deq.ready := state === idle && !trigQ.io.deq.valid

  ppq1.io.enq.valid := false.B
  ppq1.io.enq.bits := DontCare
  ppq1.io.skip := false.B
  ppq2.foreach { q => q.io.enq.valid := false.B; q.io.enq.bits := DontCare; q.io.query := DontCare }

  // instruction-history trigger search (combinational, used when a training job starts)
  val ihOrd = newestFirst(ih, ihPtr)
  val ihVOrd = newestFirst(ihV, ihPtr)
  val startInit = trainQ.io.deq.bits.init
  val ihQual = VecInit((0 until p.instHistSize).map(i => ihVOrd(i) && age(ihOrd(i).ts) >= age(startInit))).asUInt

  def advanceTarget(): Unit = {
    when(k === (p.etTargets - 1).U) { state := idle }.otherwise { k := k + 1.U; state := gRead }
  }

  switch(state) {
    is(idle) {
      when(trigQ.io.deq.fire) {
        tjob := trigQ.io.deq.bits
        k := 0.U
        state := gRead
      }.elsewhen(trainQ.io.deq.fire) {
        val j = trainQ.io.deq.bits
        job := j
        // up to numFindTriggers newest timely IPs; the IP itself if none
        var m = ihQual
        val tv = Wire(Vec(p.numFindTriggers, Bool()))
        val tt = Wire(Vec(p.numFindTriggers, UInt(TB.W)))
        for (i <- 0 until p.numFindTriggers) {
          val idx = PriorityEncoder(m)
          tv(i) := m.orR
          tt(i) := VecInit(ihOrd)(idx).tag
          m = m & ~UIntToOH(idx, p.instHistSize)
        }
        val none = !ihQual.orR
        trigV := tv
        trig := tt
        when(none) { trigV(0) := true.B; trig(0) := j.ip }
        diffIp := (tv zip tt).map { case (v, t) => v && t =/= j.ip }.reduce(_ || _)
        dhRdAddr := j.ip(dhSetBits - 1, 0)
        dhRdEn := true.B
        dtRdAddr := j.ip(dtSetBits - 1, 0)
        dtRdEn := true.B
        dhRdPtr := dhPtr(j.ip(dhSetBits - 1, 0))
        dhRdCnt := dhCnt(j.ip(dhSetBits - 1, 0))
        state := trRead
      }
    }
    is(trRead) {
      // data history: timely same-IP entries with a bounded delta, newest first
      val ord = newestFirst(dhRow, dhRdPtr)
      val cur = job.line(p.dataAddrBits - 1, 0)
      val q = Wire(Vec(p.dataHistWays, Bool()))
      for (i <- 0 until p.dataHistWays) {
        val e = ord(i)
        val s = (cur - e.addr)(p.dataAddrBits - 1, 0).asSInt
        q(i) := i.U < dhRdCnt && e.tag === job.ip && age(e.ts) >= age(job.init) &&
          s <= p.maxStride.S && s >= (-p.maxStride).S
        strides(i) := s(p.deltaBits - 1, 0).asSInt
      }
      scanMask := q.asUInt
      // delta table entry (or a fresh one)
      val set = job.ip(dtSetBits - 1, 0)
      val hv = VecInit((0 until p.deltaWays).map(w => dtValid(set)(w) && dtRow(w).tag === job.ip))
      dtHit := hv.asUInt.orR
      dtWay := PriorityEncoder(hv)
      val fresh = Wire(new EDPDeltaEntry(p))
      fresh.tag := job.ip
      fresh.confG := 0.U
      fresh.slots.foreach { s => s.delta := 0.S; s.conf := 0.U; s.level := EDPLevel.R; s.used := false.B }
      W := Mux(hv.asUInt.orR, dtRow(PriorityEncoder(hv)), fresh)
      found := false.B
      nFound := 0.U
      state := trScan
    }
    is(trScan) {
      val i = PriorityEncoder(scanMask)
      val s = strides(i)
      val zero = s === 0.S
      val stopBefore = zero && (if (p.paperZeroDelta) !diffIp else diffIp)
      val next = Mux(found, trCommit, idle)
      when(scanMask === 0.U || stopBefore) {
        state := next
      }.otherwise {
        val mv = W.slots.map(sl => sl.used && sl.delta === s)
        val rv = W.slots.map(sl => sl.level === EDPLevel.R)
        when(mv.reduce(_ || _)) {
          val mi = PriorityEncoder(mv)
          when(W.slots(mi).conf =/= (p.maxConf - 1).U) { W.slots(mi).conf := W.slots(mi).conf + 1.U }
        }.elsewhen(rv.reduce(_ || _)) {
          val ri = PriorityEncoder(rv)
          W.slots(ri).delta := s
          W.slots(ri).conf := 1.U
          W.slots(ri).used := true.B
          W.slots(ri).level := EDPLevel.I
        }
        when(!found) { dir := Mux(s < 0.S, 2.U, 1.U) }
        found := true.B
        nFound := nFound + 1.U
        val rest = scanMask & ~UIntToOH(i, p.dataHistWays)
        scanMask := rest
        when(nFound === p.numDeltas.U || zero || rest === 0.U) { state := trCommit }
      }
    }
    is(trCommit) {
      // delta table: global confidence, epoch reclassification, write back
      val nw = Wire(new EDPDeltaEntry(p))
      nw := W
      when(W.confG === (p.maxConf - 1).U) {
        nw.confG := 0.U
        for (i <- 0 until p.numDeltas) {
          val c = W.slots(i).conf
          nw.slots(i).level := Mux(c >= p.confL1D.U, EDPLevel.L1D, Mux(c >= p.confL2.U, EDPLevel.L2, EDPLevel.R))
          nw.slots(i).conf := 0.U
        }
      }.otherwise { nw.confG := W.confG + 1.U }
      val set = job.ip(dtSetBits - 1, 0)
      val (vic, nruIns) = nruVictim(dtNru(set))
      val way = Mux(dtHit, dtWay, vic)
      dt.write(set, VecInit(Seq.fill(p.deltaWays)(nw)), UIntToOH(way, p.deltaWays).asBools)
      dtValid(set) := dtValid(set) | UIntToOH(way, p.deltaWays)
      dtNru(set) := Mux(dtHit, dtNru(set) | UIntToOH(dtWay, p.deltaWays), nruIns)
      // last address table
      val lh = VecInit(lat.map(e => e.valid && e.tag === job.ip))
      val lHit = lh.asUInt.orR
      val (lvic, lnruIns) = nruVictim(latNru)
      val li = Mux(lHit, PriorityEncoder(lh), lvic)
      val old = lat(li)
      val oldLastValid = lHit && old.lastValid
      val dirEq = lHit && old.dir === dir
      lat(li).valid := true.B
      lat(li).tag := job.ip
      lat(li).dir := dir
      lat(li).lastValid := true.B
      lat(li).last := Mux(dirEq || !oldLastValid, job.line, old.last)
      lat(li).dPtr := Cat(set, way)
      latNru := Mux(lHit, latNru | UIntToOH(li, p.latEntries), lnruIns)
      latIdx := li
      k := 0.U
      state := trEt
    }
    is(trEt) {
      // entangle each trigger IP with this target
      when(trigV(k)) {
        val t = trig(k)
        val eh = VecInit(et.map(e => e.valid && e.tag === t))
        val hit = eh.asUInt.orR
        val (evic, enruIns) = nruVictim(etNru)
        val ei = Mux(hit, PriorityEncoder(eh), evic)
        val base = Wire(new EDPETEntry(p))
        when(hit) { base := et(ei) }.otherwise {
          base := 0.U.asTypeOf(new EDPETEntry(p)); base.valid := true.B; base.tag := t
        }
        val merged = (0 until p.etTargets).map { j =>
          base.pv(j) && lat(base.ptr(j)).valid && lat(base.ptr(j)).tag === job.ip
        }.reduce(_ || _)
        val free = VecInit(base.pv.map(!_))
        val nb = Wire(new EDPETEntry(p))
        nb := base
        when(!merged && free.asUInt.orR) {
          nb.ptr(PriorityEncoder(free)) := latIdx
          nb.pv(PriorityEncoder(free)) := true.B
        }
        et(ei) := nb
        etNru := Mux(hit, etNru | UIntToOH(ei, p.etEntries), enruIns)
      }
      when(k === (p.numFindTriggers - 1).U) { state := idle }.otherwise { k := k + 1.U }
    }
    is(gRead) {
      when(!tjob.pv(k)) {
        advanceTarget()
      }.otherwise {
        val l = lat(tjob.ptr(k))
        gBase := l.last
        gOk := l.valid && l.lastValid
        gWay := l.dPtr(dtWayBits - 1, 0)
        dtRdAddr := l.dPtr >> dtWayBits
        dtRdEn := true.B
        state := gSel
      }
    }
    is(gSel) {
      val e = dtRow(gWay)
      gSlots := e.slots
      gElig := VecInit(e.slots.map(s => gOk && s.used &&
        (s.level === EDPLevel.L1D || (if (p.issueL2Deltas) s.level === EDPLevel.L2 else false.B)))).asUInt
      gCnt := 0.U
      state := gEmit
    }
    is(gEmit) {
      when(gElig === 0.U || gCnt === p.issuesPerTarget.U) {
        advanceTarget()
      }.otherwise {
        // smallest (level, |delta|) first, as the code's std::sort
        val keyed = (0 until p.numDeltas).map { i =>
          val d = gSlots(i).delta.pad(p.deltaBits + 1)
          val a = Mux(d < 0.S, 0.S - d, d).asUInt(p.deltaBits - 1, 0)
          (Cat(!gElig(i), gSlots(i).level(0), a), i.U(log2Ceil(p.numDeltas).W))
        }
        val (_, bi) = keyed.reduce { (x, y) => val tb = y._1 < x._1; (Mux(tb, y._1, x._1), Mux(tb, y._2, x._2)) }
        val sl = gSlots(bi)
        val cand = (gBase.asSInt + sl.delta).asUInt(LB - 1, 0)
        val pageOk = if (g.virtual) true.B else (cand >> g.pageOffBits) === (gBase >> g.pageOffBits)
        val toL1 = sl.level === EDPLevel.L1D
        ppq1.io.enq.valid := pageOk && toL1
        ppq1.io.enq.bits := cand
        ppq2.foreach { q => q.io.enq.valid := pageOk && !toL1; q.io.enq.bits := cand }
        gElig := gElig & ~UIntToOH(bi, p.numDeltas)
        gCnt := gCnt + 1.U
      }
    }
  }
  ppq1.io.query := ppq2.map(_ => ppq1.io.enq.bits).getOrElse(0.U)
  ppq2.foreach { q => q.io.skip := ppq1.io.contains }

  // ------------------------------------------------------------------ issue: PPQ -> filter -> output
  val out = Module(new PFOutput(g))
  val fRows = p.filterBits / 2 / 64
  val hBits = log2Ceil(p.filterBits / 2)
  def h1(l: UInt): UInt = l.pad(hBits)(hBits - 1, 0)
  def h2(l: UInt): UInt = { val x = l.pad(64); ((x >> 7) ^ (x << 3) ^ (x >> 13))(hBits - 1, 0) }
  val fA = SyncReadMem(fRows, Vec(64, Bool()))
  val fB = SyncReadMem(fRows, Vec(64, Bool()))

  val stg = RegInit(false.B)
  val stgFresh = RegInit(false.B)
  val stgLine = Reg(UInt(LB.W))
  val stgPresent = Reg(Bool())
  val popL1 = !stg && ppq1.io.deq.valid
  val popL2 = ppq2.map(q => !stg && !ppq1.io.deq.valid && q.io.deq.valid).getOrElse(false.B)
  ppq1.io.deq.ready := popL1
  ppq2.foreach(_.io.deq.ready := popL2)
  val rdLine = Mux(popL1, ppq1.io.deq.bits, ppq2.map(_.io.deq.bits).getOrElse(ppq1.io.deq.bits))
  val rdEn = popL1 || popL2
  val rA = fA.read(h1(rdLine) >> 6, rdEn)
  val rB = fB.read(h2(rdLine) >> 6, rdEn)
  when(rdEn) { stg := true.B; stgFresh := true.B; stgLine := rdLine }
  val present = Mux(stgFresh, rA(h1(stgLine)(5, 0)) && rB(h2(stgLine)(5, 0)), stgPresent)
  when(stgFresh) { stgFresh := false.B; stgPresent := present }
  val portFree = !acc.valid
  out.io.in.valid := stg && !present && portFree
  out.io.in.bits.addr := Cat(stgLine, 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := false.B // page check done at PPQ insertion
  out.io.base.bits := 0.U
  when(stg && present) { stg := false.B }
  when(out.io.in.fire) { stg := false.B }
  io.req <> out.io.out

  // filter writes (one port per bank): demand access > issued prefetch > decay sweep
  val clrPending = RegInit(0.U(4.W))
  val clrRow = RegInit(0.U(log2Ceil(fRows).W))
  val fillCnt = RegInit(0.U(log2Ceil(p.filterFillsPerRowClear + 1).W))
  val clrTick = WireDefault(false.B)
  when(fill.valid) {
    when(fillCnt === (p.filterFillsPerRowClear - 1).U) { fillCnt := 0.U; clrTick := true.B }
      .otherwise { fillCnt := fillCnt + 1.U }
  }
  val setLine = Mux(acc.valid, accLine, stgLine)
  val doSet = acc.valid || out.io.in.fire
  val doClr = !doSet && clrPending =/= 0.U
  val ones = VecInit(Seq.fill(64)(true.B))
  val zeros = VecInit(Seq.fill(64)(false.B))
  val allMask = Seq.fill(64)(true.B)
  when(doSet || doClr) {
    fA.write(Mux(doSet, h1(setLine) >> 6, clrRow), Mux(doSet, ones, zeros),
      VecInit(UIntToOH(h1(setLine)(5, 0), 64).asBools.zip(allMask).map { case (b, a) => Mux(doSet, b, a) }))
    fB.write(Mux(doSet, h2(setLine) >> 6, clrRow), Mux(doSet, ones, zeros),
      VecInit(UIntToOH(h2(setLine)(5, 0), 64).asBools.zip(allMask).map { case (b, a) => Mux(doSet, b, a) }))
  }
  when(doClr) { clrRow := clrRow + 1.U }
  val clrNext = clrPending + clrTick.asUInt - doClr.asUInt
  clrPending := Mux(clrPending === 15.U && clrTick && !doClr, 15.U, clrNext)
}
