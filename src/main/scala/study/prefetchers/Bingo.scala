// Bingo spatial data prefetcher, and its PC-free LLC variant ("Bingo+" slot).
//
// Citation:
//   M. Bakhshalipour, M. Shakerinava, P. Lotfi-Kamran, H. Sarbazi-Azad, "Bingo Spatial Data
//   Prefetcher", HPCA 2019. DPC-3 entry (2nd place, team "Accurately").
//   LLC variant: SPPAM (DPC-4) uses Bingo ("Bingo+") as its LLC prefetcher.
//
// Ported from:
//   DPC-3  Accurately/bingo/bingo_dpc3.l1d_pref           (L1D Bingo, the reference mechanism)
//   DPC-4  submissions/SPPAM/bingo_plus/bingo_plus.{h,cc}  (LLC changes, see BingoPlusParams)
//
// Mechanism (as in the DPC-3 code):
//   - 2 KiB spatial regions (32 lines). A region's first access ("trigger") allocates a Filter
//     Table (FT) entry {region, PC, offset}. A second access to a different offset moves it to the
//     Accumulation Table (AT), which ORs every further access into a 32-bit footprint.
//   - A generation ends when the AT entry leaves the AT; the footprint (rotated so the trigger
//     offset is bit 0) is written to the Pattern History Table (PHT).
//   - On a trigger the PHT set selected by the *short event* (PC+Offset) is read. A way matching
//     the *long event* (PC+Address, 16 low block-address bits) supplies its footprint directly;
//     otherwise every way matching the short event votes and lines with >= 75% of the votes are
//     predicted. A long-event hit refreshes the way's LRU position.
//   - The predicted footprint goes into the Prefetch Streamer (PS); lines are issued nearest the
//     most recent access to the region first, preferring the positive direction; every demand
//     access to the region removes its own line from the pending pattern.
//
// PC usage / proxy:
//   L1D: real PC (16 low bits), exactly as published.
//   No PC (L2/LLC, the Bingo+ slot): SPPAM's Bingo+ still uses the PC at the LLC (ChampSim
//   propagates it, and the SPPAM paper makes no PC-free proposal), so it gives no guidance. We use
//   the PC-free events evaluated by SMS (Somogyi et al., ISCA 2006), Bingo's predecessor:
//     long event  = trigger line address (pcFreeLongBits low bits of the block number, default 26 =
//                   the whole line address for a 32-bit PA)
//     short event = trigger offset within the region.
//   With no PC the short event has only 32 values, so indexing the PHT by it (as the PC design
//   does) would use 32 sets. Instead the PHT is indexed by a hash of the long event, and the short
//   event gets its own small table: 32 sets (one per trigger offset) x pcFreeShortWays recent
//   footprints (FIFO), which vote with the same 75% threshold when the long event misses.
//
// Structures and storage (bits counted as valid + tag + data + LRU rank; printed at elaboration):
//   Published DPC-3 L1D: FT 64 (4x16), AT 128 (8x16), PHT 8K (512 sets x 16 ways, ~60 KB),
//     PS 128 (8x16); total ~64 KB, which exceeds the DPC-4 32 KiB L1D budget.
//   BingoParams() default (L1D): FT 64, AT 128, PHT 256 sets x 15 ways (3840 entries), PS 16,
//     insert queue 4  ->  about 30.5 KiB with a 40-bit VA (exact number printed).
//   BingoPlusParams() (LLC, PC-free): FT 64, AT 128, PHT 512 x 15 (7680 entries, the Bingo+
//     size), short table 32 x 16, PS 16  ->  about 56 KiB with a 32-bit PA (budget 256 KiB).
//
// Deviations from the original:
//   1. No eviction notification exists at our attachment points. The original ends a generation
//      when any line of the region is evicted from the cache. We approximate that with a timeout:
//      each FT/AT entry records a 16-bit "fill count" stamp on every access to its region; a
//      background scanner (one AT + one FT entry per cycle) ends the generation of any region not
//      accessed for genTimeoutFills fills (= the cache's line count, i.e. an LRU-cache estimate;
//      default 512 for a 32 KiB L1D, 8192 for Bingo+ = 512 KiB of LLC; tune to the real cache).
//      AT LRU replacement still ends generations as in the original.
//   2. PHT scaled from 512x16 to 256x15 at L1D to fit 32 KiB (parameterized).
//   3. Vote outcomes in [25%, 75%) are prefetched into L2 by the original; we cannot steer fill
//      level, so only lines with >= 75% of the votes (L1 fills) are issued. Bingo+ already
//      dropped the L2/LLC thresholds, so the LLC variant matches its source here.
//   4. Prefetch Streamer is 16 entries (not 128), FIFO-replaced (not LRU), and drains as fast as
//      the output queue accepts instead of issuing only on accesses (PQ/MSHR occupancy checks of
//      ChampSim have no equivalent here). Issue order (nearest first, + before -) is preserved.
//   5. The PHT is a 1R1W SyncReadMem serviced by a 2-cycle read/modify/write pipeline. Lookups for
//      triggers have priority over generation inserts; inserts wait in a 4-entry queue and are
//      dropped if it is full. A trigger lookup that cannot start before the next trigger is
//      replaced by the newer trigger. After reset the PHT is cleared for phtSets cycles, during
//      which no lookups/inserts happen.
//   6. FT/AT/PS set index = XOR-fold of the region number (the original hashes the same way);
//      tags hold the full region number (the original truncates to 37 bits).
//   7. PC-free mode (no PC): see "PC usage / proxy" above; the separate short-event table is our
//      addition. Bingo+'s per-core partitioning and core-proportion metadata are not relevant
//      (one instance per cache here).
//   8. Training: the L1D original trains on loads only (trainOnWrites = false). Bingo+ trains on
//      every non-prefetch request (trainOnWrites = true) but issues only on loads; we issue on
//      every trained access.

package barf.study

import chisel3._
import chisel3.util._

case class BingoParams(
  name: String = "Bingo",
  designedFor: Set[PFLevel] = Set(PFLevel.L1D, PFLevel.LLC),
  regionBytes: Int = 2048,       // REGION_SIZE
  pcWidth: Int = 16,             // PC_WIDTH
  minAddrWidth: Int = 5,         // MIN_ADDR_WIDTH (= log2 lines per region)
  maxAddrWidth: Int = 16,        // MAX_ADDR_WIDTH (block-address bits of the long event)
  ftSets: Int = 4, ftWays: Int = 16,     // FT_SIZE = 64
  atSets: Int = 8, atWays: Int = 16,     // AT_SIZE = 128
  phtSets: Int = 256, phtWays: Int = 15, // published 512 x 16 (scaled, see header)
  psEntries: Int = 16,                   // PF_STREAMER_SIZE (published 128)
  voteNum: Int = 3, voteDen: Int = 4,    // L1D_THRESH = 0.75
  insQueueDepth: Int = 4,
  trainOnWrites: Boolean = false,
  pcFreeLongBits: Int = 26,              // PC-free long event: low block-address bits
  pcFreeShortWays: Int = 16,             // PC-free short-event table: footprints per offset
  genTimeoutFills: Int = 512,            // eviction proxy: end a generation after this many fills
                                         // without an access to the region (0 = off); 512 = 32 KiB L1D
  stampBits: Int = 16
) extends StudyPrefetcherParams {
  val usesPC = true
  override def pcProxy: String =
    s"PC-free events (SMS-style): long = trigger line address ($pcFreeLongBits bits), " +
    s"short = trigger offset in the ${regionBytes}B region; PHT indexed by hashed line address, " +
    s"separate per-offset table of $pcFreeShortWays recent footprints votes on long-event miss"
  def build(g: PFGeometry) = new BingoPrefetcher(this, g)
}

/** SPPAM's LLC "Bingo+": Bingo with the PHT cut to 15 ways x 512 sets, only the 75% vote
  * threshold, and training on all demand (non-prefetch) requests. Runs PC-free at the LLC. */
object BingoPlusParams {
  def apply(): BingoParams = BingoParams(
    name = "Bingo+", designedFor = Set(PFLevel.LLC),
    phtSets = 512, phtWays = 15, trainOnWrites = true, genTimeoutFills = 8192)
}

class BingoFTE(regW: Int, pcW: Int, offW: Int, stW: Int) extends Bundle {
  val stamp  = UInt(stW.W)
  val region = UInt(regW.W)
  val pc     = UInt(pcW.W)
  val off    = UInt(offW.W)
}
class BingoATE(regW: Int, pcW: Int, offW: Int, patLen: Int, stW: Int) extends Bundle {
  val stamp  = UInt(stW.W)
  val region = UInt(regW.W)
  val pc     = UInt(pcW.W)
  val off    = UInt(offW.W)
  val pat    = UInt(patLen.W)
}
class BingoPHTE(tagW: Int, patLen: Int, rankW: Int) extends Bundle {
  val valid = Bool()
  val tag   = UInt(tagW.W)
  val pat   = UInt(patLen.W)
  val rank  = UInt(rankW.W)
}
class BingoIns(pcW: Int, blkW: Int, patLen: Int) extends Bundle {
  val pc  = UInt(pcW.W)
  val blk = UInt(blkW.W)
  val pat = UInt(patLen.W)
}
class BingoOp(idxW: Int, tagW: Int, offW: Int, regW: Int, patLen: Int) extends Bundle {
  val isIns  = Bool()
  val set    = UInt(idxW.W)
  val tag    = UInt(tagW.W)
  val off    = UInt(offW.W)
  val region = UInt(regW.W)
  val pat    = UInt(patLen.W)
}
class BingoPSE(regW: Int, patLen: Int, offW: Int) extends Bundle {
  val region = UInt(regW.W)
  val pat    = UInt(patLen.W)
  val cur    = UInt(offW.W)
}

/** True-LRU via per-way ranks (0 = MRU). Ranks must start as a permutation. */
object BingoLRU {
  def touch(r: Seq[UInt], w: UInt): Vec[UInt] = {
    val rw = VecInit(r)(w)
    VecInit(r.indices.map(i => Mux(i.U === w, 0.U, Mux(r(i) < rw, r(i) + 1.U, r(i)))))
  }
  def victim(v: Seq[Bool], r: Seq[UInt]): UInt =
    Mux(v.reduce(_ && _), PriorityEncoder(r.map(_ === (r.length - 1).U)), PriorityEncoder(v.map(!_)))
}

object BingoStorage {
  case class Est(parts: Seq[(String, Long)]) {
    def bits: Long = parts.map(_._2).sum
    override def toString =
      parts.map { case (n, b) => f"$n=${b / 8.0 / 1024}%.2fKiB" }.mkString(", ") + f", total=${bits / 8.0 / 1024}%.2fKiB"
  }
  def apply(p: BingoParams, g: PFGeometry): Est = {
    val patLen = p.regionBytes / g.blockBytes
    val offW = log2Ceil(patLen)
    val regW = g.lineBits - offW
    val pcMode = g.hasPC
    val pcFW = if (pcMode) p.pcWidth else 0
    val idxW = log2Ceil(p.phtSets)
    val rankW = log2Ceil(p.phtWays) max 1
    val longTagW =
      if (pcMode) (p.maxAddrWidth - offW) + (p.pcWidth + offW - idxW)
      else math.min(p.pcFreeLongBits, g.lineBits) - idxW
    val stW = if (p.genTimeoutFills > 0) p.stampBits else 0
    val ft = p.ftSets * p.ftWays * (stW + 1 + regW - log2Ceil(p.ftSets) + pcFW + offW + log2Ceil(p.ftWays))
    val at = p.atSets * p.atWays * (stW + 1 + regW - log2Ceil(p.atSets) + pcFW + offW + patLen + log2Ceil(p.atWays))
    val pht = p.phtSets * p.phtWays * (1 + longTagW + patLen + rankW)
    val ps = p.psEntries * (1 + regW + patLen + offW)
    val iq = p.insQueueDepth * (pcFW + g.lineBits + patLen)
    val st = if (pcMode) 0 else patLen * (p.pcFreeShortWays * (1 + patLen) + log2Ceil(p.pcFreeShortWays))
    Est(Seq("FT" -> ft.toLong, "AT" -> at.toLong, "PHT" -> pht.toLong, "shortTbl" -> st.toLong,
            "PS" -> ps.toLong, "insQ" -> iq.toLong))
  }
}

class BingoPrefetcher(p: BingoParams, g: PFGeometry) extends StudyPrefetcher(g) {
  val patLen = p.regionBytes / g.blockBytes
  val offW = log2Ceil(patLen)
  require(isPow2(patLen) && p.minAddrWidth == offW, "minAddrWidth must be log2(lines per region)")
  require(p.regionBytes <= g.pageBytes)
  require(isPow2(p.phtSets) && isPow2(p.ftSets) && isPow2(p.atSets) && isPow2(p.psEntries))
  require(isPow2(p.pcFreeShortWays))
  val pcMode = g.hasPC
  val regW = g.lineBits - offW
  val pcFW = if (pcMode) p.pcWidth else 1
  val idxW = log2Ceil(p.phtSets)
  val rankW = log2Ceil(p.phtWays) max 1
  val shortKeyW = p.pcWidth + offW
  val shortTagW = shortKeyW - idxW
  val longBits = if (pcMode) p.maxAddrWidth else math.min(p.pcFreeLongBits, g.lineBits)
  val longTagW = if (pcMode) (p.maxAddrWidth - offW) + shortTagW else longBits - idxW
  require(shortTagW > 0 && longTagW > 0)

  println(s"[barf.study] ${p.name} @${g.level.name} (${if (pcMode) "PC" else "PC-free"}): storage ${BingoStorage(p, g)}")

  // ------------------------------------------------------------------ helpers
  /** hash_index(): low block replaced by the XOR of all blocks. */
  def hashIndex(key: UInt, w: Int): UInt = Cat(key >> w, PCProxy.fold(key, w))
  def setOf(r: UInt, n: Int): UInt = if (n <= 1) 0.U else PCProxy.fold(r, log2Ceil(n))
  /** y[i] = x[(i+n) mod len]: the original my_rotate(x, -n). */
  def rotR(x: UInt, n: UInt): UInt = (Cat(x, x) >> n)(patLen - 1, 0)
  /** y[i] = x[(i-n) mod len]: the original my_rotate(x, +n). */
  def rotL(x: UInt, n: UInt): UInt = rotR(x, patLen.U((offW + 1).W) - n)
  /** (PHT set, long tag); the low shortTagW tag bits are the short-event tag in PC mode. */
  def phtKey(pc: UInt, blk: UInt): (UInt, UInt) = {
    if (pcMode) {
      val h = hashIndex(Cat(pc(p.pcWidth - 1, 0), blk(offW - 1, 0)), idxW)
      val base = blk.pad(p.maxAddrWidth)(p.maxAddrWidth - 1, offW)
      (h(idxW - 1, 0), Cat(base, h(shortKeyW - 1, idxW)))
    } else {
      val h = hashIndex(blk.pad(longBits)(longBits - 1, 0), idxW)
      (h(idxW - 1, 0), h(longBits - 1, idxW))
    }
  }

  // ------------------------------------------------------------------ access decode
  val a = io.access.bits
  val train = io.access.valid && (p.trainOnWrites.B || !a.write)
  val blk = a.line
  val region = blk >> offW
  val off = blk(offW - 1, 0)
  val pc = if (pcMode) Mux(a.pcValid, a.pc.pad(p.pcWidth)(p.pcWidth - 1, 0), 0.U(p.pcWidth.W)) else 0.U(1.W)

  // ------------------------------------------------------------------ filter / accumulation tables
  val timeout = p.genTimeoutFills > 0
  val stW = if (timeout) p.stampBits else 1
  require(!timeout || p.genTimeoutFills < (1 << (p.stampBits - 1)))
  val fillCnt = RegInit(0.U(stW.W))
  if (timeout) when (io.fill.valid) { fillCnt := fillCnt + 1.U }
  def ranksInit(sets: Int, ways: Int) =
    RegInit(VecInit(Seq.fill(sets)(VecInit((0 until ways).map(_.U((log2Ceil(ways) max 1).W))))))
  def validInit(sets: Int, ways: Int) = RegInit(VecInit(Seq.fill(sets)(VecInit(Seq.fill(ways)(false.B)))))

  val ft  = Reg(Vec(p.ftSets, Vec(p.ftWays, new BingoFTE(regW, pcFW, offW, stW))))
  val ftV = validInit(p.ftSets, p.ftWays)
  val ftR = ranksInit(p.ftSets, p.ftWays)
  val at  = Reg(Vec(p.atSets, Vec(p.atWays, new BingoATE(regW, pcFW, offW, patLen, stW))))
  val atV = validInit(p.atSets, p.atWays)
  val atR = ranksInit(p.atSets, p.atWays)

  val atS = setOf(region, p.atSets)
  val atHitV = (0 until p.atWays).map(w => atV(atS)(w) && at(atS)(w).region === region)
  val atHit = atHitV.reduce(_ || _)
  val atHW = PriorityEncoder(atHitV)
  val ftS = setOf(region, p.ftSets)
  val ftHitV = (0 until p.ftWays).map(w => ftV(ftS)(w) && ft(ftS)(w).region === region)
  val ftHit = ftHitV.reduce(_ || _)
  val ftHW = PriorityEncoder(ftHitV)
  val ftE = ft(ftS)(ftHW)

  val trigger = train && !atHit && !ftHit
  val promote = train && !atHit && ftHit && ftE.off =/= off

  val insQ = Module(new Queue(new BingoIns(pcFW, g.lineBits, patLen), p.insQueueDepth))
  insQ.io.enq.valid := false.B
  insQ.io.enq.bits := DontCare

  when (train && atHit) {
    at(atS)(atHW).pat := at(atS)(atHW).pat | UIntToOH(off, patLen)
    at(atS)(atHW).stamp := fillCnt
    atR(atS) := BingoLRU.touch(atR(atS), atHW)
  }
  when (train && !atHit && ftHit) {
    ftR(ftS) := BingoLRU.touch(ftR(ftS), ftHW)
    ft(ftS)(ftHW).stamp := fillCnt
  }
  when (trigger) {
    val vw = BingoLRU.victim(ftV(ftS), ftR(ftS))
    ft(ftS)(vw).region := region
    ft(ftS)(vw).pc := pc
    ft(ftS)(vw).off := off
    ft(ftS)(vw).stamp := fillCnt
    ftV(ftS)(vw) := true.B
    ftR(ftS) := BingoLRU.touch(ftR(ftS), vw)
  }
  when (promote) {
    ftV(ftS)(ftHW) := false.B
    val vw = BingoLRU.victim(atV(atS), atR(atS))
    val old = at(atS)(vw)
    // generation of the evicted AT region ends: footprint goes to the PHT
    insQ.io.enq.valid := atV(atS)(vw)
    insQ.io.enq.bits.pc := old.pc
    insQ.io.enq.bits.blk := Cat(old.region, old.off)
    insQ.io.enq.bits.pat := old.pat
    at(atS)(vw).region := region
    at(atS)(vw).pc := ftE.pc
    at(atS)(vw).off := ftE.off
    at(atS)(vw).pat := UIntToOH(ftE.off, patLen) | UIntToOH(off, patLen)
    at(atS)(vw).stamp := fillCnt
    atV(atS)(vw) := true.B
    atR(atS) := BingoLRU.touch(atR(atS), vw)
  }

  // Eviction proxy: a scanner visits one AT and one FT entry per cycle; a region not accessed for
  // genTimeoutFills fills is treated as evicted (generation ends, as in Bingo::eviction()).
  if (timeout) {
    val atN = p.atSets * p.atWays
    val ftN = p.ftSets * p.ftWays
    val atScan = RegInit(0.U(log2Ceil(atN).W))
    val ftScan = RegInit(0.U(log2Ceil(ftN).W))
    atScan := atScan + 1.U
    ftScan := ftScan + 1.U
    val aw = if (p.atWays > 1) atScan(log2Ceil(p.atWays) - 1, 0) else 0.U
    val as = if (p.atSets > 1) atScan >> log2Ceil(p.atWays) else 0.U
    val fw = if (p.ftWays > 1) ftScan(log2Ceil(p.ftWays) - 1, 0) else 0.U
    val fs = if (p.ftSets > 1) ftScan >> log2Ceil(p.ftWays) else 0.U
    val aE = at(as)(aw)
    val aOld = atV(as)(aw) && (fillCnt - aE.stamp) > p.genTimeoutFills.U
    val aBusy = train && atS === as
    when (aOld && !aBusy && !promote) {
      insQ.io.enq.valid := true.B
      insQ.io.enq.bits.pc := aE.pc
      insQ.io.enq.bits.blk := Cat(aE.region, aE.off)
      insQ.io.enq.bits.pat := aE.pat
      atV(as)(aw) := false.B
    }
    val fOld = ftV(fs)(fw) && (fillCnt - ft(fs)(fw).stamp) > p.genTimeoutFills.U
    when (fOld && !(train && ftS === fs)) { ftV(fs)(fw) := false.B }
  }

  // ------------------------------------------------------------------ PHT (SyncReadMem, 2-cycle RMW)
  val pht = SyncReadMem(p.phtSets, Vec(p.phtWays, new BingoPHTE(longTagW, patLen, rankW)))
  val sweeping = RegInit(true.B)
  val sweepCnt = RegInit(0.U(idxW.W))
  when (sweeping) {
    val row = Wire(Vec(p.phtWays, new BingoPHTE(longTagW, patLen, rankW)))
    for (w <- 0 until p.phtWays) {
      row(w).valid := false.B; row(w).tag := 0.U; row(w).pat := 0.U; row(w).rank := w.U
    }
    pht.write(sweepCnt, row)
    sweepCnt := sweepCnt + 1.U
    when (sweepCnt === (p.phtSets - 1).U) { sweeping := false.B }
  }

  def opT = new BingoOp(idxW, longTagW, offW, regW, patLen)
  val lkPend = RegInit(0.U.asTypeOf(Valid(opT)))
  val s1 = RegInit(0.U.asTypeOf(Valid(opT)))

  val insOp = Wire(opT)
  locally {
    val (s, t) = phtKey(insQ.io.deq.bits.pc, insQ.io.deq.bits.blk)
    insOp.isIns := true.B
    insOp.set := s
    insOp.tag := t
    insOp.off := insQ.io.deq.bits.blk(offW - 1, 0)
    insOp.region := DontCare
    insOp.pat := insQ.io.deq.bits.pat
  }
  def hazard(o: BingoOp): Bool = s1.valid && s1.bits.set === o.set
  val issueLk = !sweeping && lkPend.valid && !hazard(lkPend.bits)
  val issueIns = !sweeping && !issueLk && insQ.io.deq.valid && !hazard(insOp)
  insQ.io.deq.ready := issueIns
  val op = Mux(issueLk, lkPend.bits, insOp)
  val rd = pht.read(op.set, issueLk || issueIns)
  s1.valid := issueLk || issueIns
  s1.bits := op
  when (issueLk) { lkPend.valid := false.B }
  when (trigger) {
    val (s, t) = phtKey(pc, blk)
    lkPend.valid := true.B
    lkPend.bits.isIns := false.B
    lkPend.bits.set := s
    lkPend.bits.tag := t
    lkPend.bits.off := off
    lkPend.bits.region := region
    lkPend.bits.pat := 0.U
  }

  // PC-free short-event table: one set per trigger offset, FIFO ways
  val stWays = p.pcFreeShortWays
  val (stMatch, stPats) = if (pcMode) (Seq.fill(stWays)(false.B), Seq.fill(stWays)(0.U(patLen.W))) else {
    val stMem = SyncReadMem(patLen, Vec(stWays, UInt(patLen.W)))
    val stV = validInit(patLen, stWays)
    val stPtr = RegInit(VecInit(Seq.fill(patLen)(0.U((log2Ceil(stWays) max 1).W))))
    val rdSt = stMem.read(op.off, issueLk)
    when (issueIns) {
      val ptr = stPtr(insOp.off)
      stMem.write(insOp.off, VecInit(Seq.fill(stWays)(rotR(insOp.pat, insOp.off))), UIntToOH(ptr, stWays).asBools)
      stV(insOp.off)(ptr) := true.B
      stPtr(insOp.off) := ptr + 1.U
    }
    ((0 until stWays).map(w => stV(s1.bits.off)(w)), rdSt.toSeq)
  }

  // stage 1: compare / vote / write back
  val longM = rd.map(e => e.valid && e.tag === s1.bits.tag)
  val longHit = longM.reduce(_ || _)
  val lw = PriorityEncoder(longM)
  val shortM: Seq[Bool] =
    if (pcMode) rd.map(e => e.valid && e.tag(shortTagW - 1, 0) === s1.bits.tag(shortTagW - 1, 0)) else stMatch
  val shortPats: Seq[UInt] = if (pcMode) rd.map(_.pat) else stPats
  val nVoters = PopCount(shortM)
  val voted = VecInit((0 until patLen).map { i =>
    val c = PopCount(shortM.zip(shortPats).map { case (m, pt) => m && pt(i) })
    nVoters =/= 0.U && (c * p.voteDen.U) >= (nVoters * p.voteNum.U)
  }).asUInt
  val stored = Mux(longHit, VecInit(rd.map(_.pat))(lw), voted)
  val pred = rotL(stored, s1.bits.off) & ~UIntToOH(s1.bits.off, patLen)
  val psIns = s1.valid && !s1.bits.isIns && pred =/= 0.U

  val ranks = rd.map(_.rank)
  val insW = Mux(longHit, lw, BingoLRU.victim(rd.map(_.valid), ranks))
  val touchW = Mux(s1.bits.isIns, insW, lw)
  val newRanks = BingoLRU.touch(ranks, touchW)
  val newRow = Wire(Vec(p.phtWays, new BingoPHTE(longTagW, patLen, rankW)))
  for (w <- 0 until p.phtWays) {
    newRow(w) := rd(w)
    newRow(w).rank := newRanks(w)
    when (s1.bits.isIns && insW === w.U) {
      newRow(w).valid := true.B
      newRow(w).tag := s1.bits.tag
      newRow(w).pat := rotR(s1.bits.pat, s1.bits.off)
    }
  }
  when (s1.valid && (s1.bits.isIns || longHit)) { pht.write(s1.bits.set, newRow) }

  // ------------------------------------------------------------------ prefetch streamer + issue
  val nPS = p.psEntries
  val psW = log2Ceil(nPS) max 1
  val ps = Reg(Vec(nPS, new BingoPSE(regW, patLen, offW)))
  val psV = RegInit(VecInit(Seq.fill(nPS)(false.B)))
  val act = RegInit(0.U(psW.W))
  val psPtr = RegInit(0.U(psW.W))

  val out = Module(new PFOutput(g))
  val ae = ps(act)
  val aValid = psV(act) && ae.pat =/= 0.U
  val pos = ae.pat >> (ae.cur +& 1.U)
  val neg = Reverse(ae.pat) >> (patLen.U((offW + 1).W) - ae.cur)
  val il = Cat((0 until patLen).reverse.flatMap(k => Seq(neg(k), pos(k))))
  val sel = PriorityEncoder(il)
  val dist = (sel >> 1)(offW - 1, 0)
  val tgt = Mux(sel(0), ae.cur - 1.U - dist, ae.cur + 1.U + dist)(offW - 1, 0)
  out.io.in.valid := aValid
  out.io.in.bits.addr := Cat(ae.region, tgt, 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := true.B
  out.io.base.bits := Cat(ae.region, ae.cur, 0.U(g.offBits.W))
  io.req <> out.io.out

  val psHitV = (0 until nPS).map(i => psV(i) && ps(i).region === region)
  for (i <- 0 until nPS) {
    val clrIssue = Mux(out.io.in.fire && act === i.U, UIntToOH(tgt, patLen), 0.U)
    val clrTouch = Mux(train && psHitV(i), UIntToOH(off, patLen), 0.U)
    val np = ps(i).pat & ~clrIssue & ~clrTouch
    ps(i).pat := np
    when (train && psHitV(i)) { ps(i).cur := off }
    when (psV(i) && np === 0.U) { psV(i) := false.B }
  }
  val live = (0 until nPS).map(i => psV(i) && ps(i).pat =/= 0.U)
  when (!aValid) { act := PriorityEncoder(live) }
  when (train && psHitV.reduce(_ || _)) { act := PriorityEncoder(psHitV) }
  when (psIns) {
    val r = s1.bits.region
    val hitV = (0 until nPS).map(i => psV(i) && ps(i).region === r)
    val inv = psV.map(!_)
    val slot = Mux(hitV.reduce(_ || _), PriorityEncoder(hitV),
               Mux(inv.reduce(_ || _), PriorityEncoder(inv), psPtr))
    when (!hitV.reduce(_ || _) && !inv.reduce(_ || _)) { psPtr := psPtr + 1.U }
    ps(slot).region := r
    ps(slot).pat := pred
    ps(slot).cur := s1.bits.off
    psV(slot) := true.B
    act := slot
  }
}
