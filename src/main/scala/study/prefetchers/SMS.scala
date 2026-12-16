// SMS: Spatial Memory Streaming, an L1D spatial-footprint prefetcher.
//
// Citation:
//   S. Somogyi, T. F. Wenisch, A. Ailamaki, B. Falsafi, A. Moshovos, "Spatial Memory Streaming",
//   ISCA 2006. Section/page references below are to that paper (Sec. 2.1 generations, Sec. 3.1
//   AGT, Sec. 3.2 PHT and prediction registers, Sec. 4.5 / Fig. 11 practical configuration).
//
// Ported from:
//   No official SMS code exists. Reference implementation: uMAMA's ChampSim SMS (DPC-4,
//   submissions/uMAMA/umama/sms2/{sms2.h,sms2.cc,sms2_aux.cc}, R. Bera). Where it departs from the
//   ISCA'06 design we follow ISCA'06 (listed below). Structurally the port is a copy of our Bingo
//   port (Bingo.scala), Bingo being "SMS footprints + long/short event lookup in one table", so that
//   SMS -> Bingo in an experiment changes only what the two papers change.
//
// Mechanism (ISCA'06):
//   - 2 KiB spatial regions (32 lines). The Active Generation Table (AGT) = Filter Table (FT) +
//     Accumulation Table (AT). "Each L1 access first searches the accumulation table" (Sec. 3.1):
//     training covers every L1 access, loads and stores. A region's first access ("trigger",
//     Sec. 2.1: the first access of a generation, hit or miss) allocates an FT entry
//     {region, PC, offset}; a second access to a different line moves it to the AT, which ORs every
//     further access into a 32-bit footprint.
//   - The generation ends when a line of the region leaves the cache (see deviation 1) or the AT
//     entry is replaced ("if either table is full ... a victim entry is selected and the
//     corresponding generation is terminated", Sec. 3.1). An AT entry's footprint is then written to the Pattern History Table (PHT),
//     indexed by the trigger's PC+offset; a matching entry is overwritten (the most recent
//     footprint, no voting/hysteresis). FT entries (single-access generations) are discarded.
//   - On a trigger the PHT is looked up with the trigger's PC+offset; on a hit the footprint
//     (without the trigger line) is streamed out as prefetches.
//
// Identical to Bingo.scala (family neighbour):
//   region size/decode, FT/AT organisation (set-associative Reg tables, XOR-folded set index, true
//   LRU via BingoLRU, full region tags), generation-end timeout + AT replacement, the PHT hash
//   (hashIndex of Cat(PC[15:0], offset), i.e. Bingo's short event and set index), the 2-cycle
//   SyncReadMem read/modify/write pipeline with trigger priority and 4-entry insert queue, the
//   reset sweep, footprint rotation (stored relative to the trigger offset; with the offset in the
//   key this is a bijection, so predictions are those of an absolute footprint), PFOutput, and the
//   16-entry prediction-register storage (BingoPSE, slot allocation: same region > free > FIFO).
// Published differences from Bingo (the point of the SMS -> Bingo step):
//   - One event only: PC+Offset. No long (PC+Address) event, no voting: a PHT way matches only if
//     its whole PC+offset key matches, and stores the most recent footprint for that key.
//   - PHT tag = PC+offset key bits not covered by the index (13 bits at 256 sets), not Bingo's
//     long tag (24 bits). The PHT LRU is refreshed on every lookup hit (Bingo: long-event hits only).
//   - Issue order (ISCA'06 Sec. 3.2): active prediction registers are served round-robin, one line
//     per issue, and demand accesses do not clear pending bits. Bingo.scala's streamer instead
//     follows the most recently accessed region and clears demand-touched lines (Bingo DPC-3 code).
//     Within a register both go nearest-first, + before -; SMS measures distance from the trigger
//     offset, Bingo from the region's latest access.
//   - PHT size 256 x 16 (Bingo 256 x 15), AGT 32 FT + 64 AT entries (ISCA'06 Fig. 11 / Sec. 4.5
//     practical configuration; Bingo DPC-3: 64 + 128). Set ftSets=4, atSets=8 to equalise the AGT with Bingo.
//   - Trains on loads and stores (trainOnWrites = true): ISCA'06 Sec. 3.1 ("Each L1 access first
//     searches the accumulation table") and uMAMA record every L1 access; Bingo's DPC-3 code trains on loads only. Set trainOnWrites=false to equalise.
//
// PC usage / proxy:
//   L1D: real PC (16 low bits, as Bingo.scala; ISCA'06 uses the full PC).
//   No PC (designedFor is L1D only; at L2/LLC a warning + FLAG are printed): index by the trigger
//   line address (pcFreeLongBits low bits of the block number, default 26), i.e. ISCA'06's "Address"
//   indexing scheme, and the same key/hash as Bingo's PC-free long event. (ISCA'06's other PC-free
//   option, "Offset", has only 32 keys and would leave the PHT almost empty.) Bingo PC-free then
//   adds its per-offset voting table on top of this.
//
// Structures and storage (bits = valid + tag + data + LRU rank + timeout stamp; printed at elaboration):
//   ISCA'06 (Fig. 11 caption): FT 32, AT 64, 2kB regions, PHT 16K entries 16-way (1024 sets; ~ 16K x (tag + 32b) ~ 90+ KiB),
//     beyond the 32 KiB DPC-4 L1D budget.
//   uMAMA: FT 96 (FIFO), AT 48 (LRU), PHT 3072 (192 x 16), 384-entry prefetch buffer.
//   SMSParams() default (L1D): FT 32 (2x16), AT 64 (4x16), PHT 256 sets x 16 ways (4096 entries,
//     1/4 of ISCA'06), PS 16, insert queue 4 -> 26.23 KiB (40-bit VA, Rocket), 26.12 KiB (32-bit PA,
//     BOOM); PHT alone 25.0 KiB. PC-free (L2, 32-bit PA): 28.42 KiB. Bingo L1D for comparison: 30.87 KiB.
//   PC-free note: address indexing only predicts regions that recur, so a footprint shared by many
//   distinct regions (PFSim.footprint) gives no prefetches at L2; Bingo PC-free covers it with its
//   per-offset table.
//
// Deviations from the original:
//   1. No eviction notification exists at our attachment points (same as Bingo.scala, STUDY.md
//      "Bingo/Bingo+ generation timeout"): a generation ends when its region has not been accessed
//      for genTimeoutFills fills (default 512 = 32 KiB L1D), via a background scanner (one AT + one
//      FT entry per cycle), or when the AT entry is LRU-replaced. ISCA'06 ends it on the eviction or
//      invalidation of any line accessed in the generation.
//   2. PHT scaled from 16K x 16-way to 4K x 16-way (256 sets) for the 32 KiB budget; PC truncated to
//      16 bits and the key hashed into set/tag as in Bingo (exact key match, no aliasing beyond the
//      16-bit PC truncation).
//   3. Prediction registers follow ISCA'06 Sec. 3.2: a PHT hit copies region base + pattern into one
//      of several registers; each streamed line clears its bit; a register is freed when empty;
//      active registers are served round-robin; demand accesses do not clear bits. Remaining
//      differences: (a) 16 registers (ISCA'06 gives no count; its L1 allows 16 outstanding SMS stream
//      requests); when all are busy the oldest-allocated (FIFO pointer) is overwritten, and a new
//      prediction for a region already in a register replaces it (ISCA'06 does not say);
//      (b) order within a register is ours: nearest the trigger offset first, + before - (ISCA'06
//      gives none); (c) issue rate is one line per cycle into PFOutput, whose recent-line filter may
//      drop duplicates.
//   4. Trigger = first access of a generation, hit or miss (ISCA'06 Sec. 2.1/3.1 define it on L1
//      accesses, not misses), so not a deviation in itself; we just cannot see hits/misses anyway.
//   5. The PHT is a 1R1W SyncReadMem with a 2-cycle RMW pipeline; trigger lookups have priority,
//      inserts wait in a 4-entry queue (dropped if full); a lookup not started before the next
//      trigger is replaced by it; the PHT is cleared for phtSets cycles after reset.
//   6. The FT and AT are fully associative CAMs in ISCA'06 (Sec. 3.1: "two content addressable
//      memories"); here they are set-associative (FT 2 sets x 16, AT 4 x 16, XOR-folded index, true
//      LRU), shared with Bingo.scala. ISCA'06 does not name the victim policy for full tables.
// Where uMAMA's SMS departs from ISCA'06 (we follow ISCA'06):
//   - uMAMA runs SMS at L2 (we: L1D). FT 96 FIFO / AT 48 (we: 32 / 64 LRU, as Bingo).
//   - uMAMA's PHT index = (PC<<5 + offset) mod 192, with the full 64-bit PC as the tag; LRU ages
//     reset to 0 on insert (a bug-like quirk); we use true LRU.
//   - uMAMA has no eviction-ended generations at all (only AT replacement ends them); we add the
//     timeout proxy (deviation 1), as Bingo.scala.
//   - uMAMA keeps a 384-entry prefetch buffer, issues up to 4/cycle, and filters with a Bloom
//     filter shared with its other L2 prefetchers; we use 16 prediction registers + PFOutput dedup.

package barf.study

import chisel3._
import chisel3.util._

case class SMSParams(
  name: String = "SMS",
  designedFor: Set[PFLevel] = Set(PFLevel.L1D),
  regionBytes: Int = 2048,               // ISCA'06 default spatial region
  pcWidth: Int = 16,                     // as Bingo.scala
  ftSets: Int = 2, ftWays: Int = 16,     // FT 32 entries (ISCA'06)
  atSets: Int = 4, atWays: Int = 16,     // AT 64 entries (ISCA'06)
  phtSets: Int = 256, phtWays: Int = 16, // published 1024 x 16 (scaled, see header)
  psEntries: Int = 16,
  insQueueDepth: Int = 4,
  trainOnWrites: Boolean = true,
  pcFreeLongBits: Int = 26,              // PC-free index: low block-address bits
  genTimeoutFills: Int = 512,            // eviction proxy (as Bingo.scala); 0 = off
  stampBits: Int = 16
) extends StudyPrefetcherParams {
  val usesPC = true
  override def pcProxy: String =
    s"PC-free SMS 'Address' indexing: PHT key = trigger line address ($pcFreeLongBits bits), " +
    s"hashed as Bingo's PC-free long event"
  def build(g: PFGeometry) = new SMSPrefetcher(this, g)
}

class SMSPHTE(tagW: Int, patLen: Int, rankW: Int) extends Bundle {
  val valid = Bool()
  val tag   = UInt(tagW.W)
  val pat   = UInt(patLen.W)
  val rank  = UInt(rankW.W)
}

object SMSStorage {
  def apply(p: SMSParams, g: PFGeometry): BingoStorage.Est = {
    val patLen = p.regionBytes / g.blockBytes
    val offW = log2Ceil(patLen)
    val regW = g.lineBits - offW
    val pcMode = g.hasPC
    val pcFW = if (pcMode) p.pcWidth else 0
    val idxW = log2Ceil(p.phtSets)
    val rankW = log2Ceil(p.phtWays) max 1
    val tagW = if (pcMode) p.pcWidth + offW - idxW else math.min(p.pcFreeLongBits, g.lineBits) - idxW
    val stW = if (p.genTimeoutFills > 0) p.stampBits else 0
    val ft = p.ftSets * p.ftWays * (stW + 1 + regW - log2Ceil(p.ftSets) + pcFW + offW + log2Ceil(p.ftWays))
    val at = p.atSets * p.atWays * (stW + 1 + regW - log2Ceil(p.atSets) + pcFW + offW + patLen + log2Ceil(p.atWays))
    val pht = p.phtSets * p.phtWays * (1 + tagW + patLen + rankW)
    val ps = p.psEntries * (1 + regW + patLen + offW)
    val iq = p.insQueueDepth * (pcFW + g.lineBits + patLen)
    BingoStorage.Est(Seq("FT" -> ft.toLong, "AT" -> at.toLong, "PHT" -> pht.toLong,
                         "PS" -> ps.toLong, "insQ" -> iq.toLong))
  }
}

class SMSPrefetcher(p: SMSParams, g: PFGeometry) extends StudyPrefetcher(g) {
  val patLen = p.regionBytes / g.blockBytes
  val offW = log2Ceil(patLen)
  require(isPow2(patLen) && patLen >= 2)
  require(p.regionBytes <= g.pageBytes)
  require(isPow2(p.phtSets) && isPow2(p.ftSets) && isPow2(p.atSets) && isPow2(p.psEntries))
  val pcMode = g.hasPC
  val regW = g.lineBits - offW
  val pcFW = if (pcMode) p.pcWidth else 1
  val idxW = log2Ceil(p.phtSets)
  val rankW = log2Ceil(p.phtWays) max 1
  val keyW = if (pcMode) p.pcWidth + offW else math.min(p.pcFreeLongBits, g.lineBits)
  val tagW = keyW - idxW
  require(tagW > 0)

  println(s"[barf.study] ${p.name} @${g.level.name} (${if (pcMode) "PC" else "PC-free"}): storage ${SMSStorage(p, g)}")

  // ------------------------------------------------------------------ helpers (as Bingo.scala)
  def hashIndex(key: UInt, w: Int): UInt = Cat(key >> w, PCProxy.fold(key, w))
  def setOf(r: UInt, n: Int): UInt = if (n <= 1) 0.U else PCProxy.fold(r, log2Ceil(n))
  def rotR(x: UInt, n: UInt): UInt = (Cat(x, x) >> n)(patLen - 1, 0)
  def rotL(x: UInt, n: UInt): UInt = rotR(x, patLen.U((offW + 1).W) - n)
  /** (PHT set, tag) of the PC+offset key (PC mode) or of the trigger line address (PC-free). */
  def phtKey(pc: UInt, blk: UInt): (UInt, UInt) = {
    val key = if (pcMode) Cat(pc(p.pcWidth - 1, 0), blk(offW - 1, 0)) else blk.pad(keyW)(keyW - 1, 0)
    val h = hashIndex(key, idxW)
    (h(idxW - 1, 0), h(keyW - 1, idxW))
  }

  // ------------------------------------------------------------------ access decode
  val a = io.access.bits
  val train = io.access.valid && (p.trainOnWrites.B || !a.write)
  val blk = a.line
  val region = blk >> offW
  val off = blk(offW - 1, 0)
  val pc = if (pcMode) Mux(a.pcValid, a.pc.pad(p.pcWidth)(p.pcWidth - 1, 0), 0.U(p.pcWidth.W)) else 0.U(1.W)

  // ------------------------------------------------------------------ AGT: filter / accumulation tables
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
    // AT replacement ends the victim's generation: its footprint goes to the PHT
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

  // Eviction proxy (identical to Bingo.scala): a region not accessed for genTimeoutFills fills is
  // treated as evicted; AT generations go to the PHT, FT entries are discarded.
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
  val pht = SyncReadMem(p.phtSets, Vec(p.phtWays, new SMSPHTE(tagW, patLen, rankW)))
  val sweeping = RegInit(true.B)
  val sweepCnt = RegInit(0.U(idxW.W))
  // Reset sweep row; written through the same single PHT write port as training (see the end of the PHT
  // pipeline): s1 is never valid while sweeping, so the two writers never collide.
  val sweepRow = Wire(Vec(p.phtWays, new SMSPHTE(tagW, patLen, rankW)))
  for (w <- 0 until p.phtWays) {
    sweepRow(w).valid := false.B; sweepRow(w).tag := 0.U; sweepRow(w).pat := 0.U; sweepRow(w).rank := w.U
  }
  when (sweeping) {
    sweepCnt := sweepCnt + 1.U
    when (sweepCnt === (p.phtSets - 1).U) { sweeping := false.B }
  }

  def opT = new BingoOp(idxW, tagW, offW, regW, patLen)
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

  // stage 1: exact-key compare, predict, write back (LRU on lookup hit; replace/overwrite on insert)
  val m = rd.map(e => e.valid && e.tag === s1.bits.tag)
  val hit = m.reduce(_ || _)
  val hw = PriorityEncoder(m)
  val pred = rotL(VecInit(rd.map(_.pat))(hw), s1.bits.off) & ~UIntToOH(s1.bits.off, patLen)
  val psIns = s1.valid && !s1.bits.isIns && hit && pred =/= 0.U

  val ranks = rd.map(_.rank)
  val insW = Mux(hit, hw, BingoLRU.victim(rd.map(_.valid), ranks))
  val newRanks = BingoLRU.touch(ranks, insW)
  val newRow = Wire(Vec(p.phtWays, new SMSPHTE(tagW, patLen, rankW)))
  for (w <- 0 until p.phtWays) {
    newRow(w) := rd(w)
    newRow(w).rank := newRanks(w)
    when (s1.bits.isIns && insW === w.U) {
      newRow(w).valid := true.B
      newRow(w).tag := s1.bits.tag
      newRow(w).pat := rotR(s1.bits.pat, s1.bits.off)
    }
  }
  val trainWr = s1.valid && (s1.bits.isIns || hit)
  when (sweeping || trainWr) {   // one write port (1R1W PHT)
    pht.write(Mux(sweeping, sweepCnt, s1.bits.set), Mux(sweeping, sweepRow, newRow))
  }

  // ------------------------------------------------------------------ prediction registers + issue (ISCA'06 Sec. 3.2)
  // psEntries registers {region base, pattern, trigger offset}. Active registers are served
  // round-robin, one prefetch per issue; each issued line clears its bit and a register is freed
  // when its pattern is empty. Demand accesses do not touch the registers. Within a register lines go
  // nearest the trigger offset first, + before - (ISCA'06 gives no order; this is Bingo.scala's order
  // with the reference point fixed at the trigger).
  val nPS = p.psEntries
  val psW = log2Ceil(nPS) max 1
  val ps = Reg(Vec(nPS, new BingoPSE(regW, patLen, offW)))   // cur = trigger offset (fixed)
  val psV = RegInit(VecInit(Seq.fill(nPS)(false.B)))
  val rr = RegInit((nPS - 1).U(psW.W))                       // last register served
  val psPtr = RegInit(0.U(psW.W))

  val live = VecInit((0 until nPS).map(i => psV(i) && ps(i).pat =/= 0.U))
  val after = VecInit((0 until nPS).map(i => live(i) && i.U > rr))
  val act = Mux(after.asUInt.orR, PriorityEncoder(after), PriorityEncoder(live))
  val aValid = live.asUInt.orR

  val out = Module(new PFOutput(g))
  val ae = ps(act)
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

  when (out.io.in.fire) {
    rr := act
    val np = ae.pat & ~UIntToOH(tgt, patLen)
    ps(act).pat := np
    when (np === 0.U) { psV(act) := false.B }
  }
  when (psIns) {   // after the issue update: a new prediction overwrites the slot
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
  }
}
