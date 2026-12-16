// Global Berti (GBerti): Berti plus cross-IP ("column") spatial deltas (L1D).
//
// Citation: G. Posluns, M. C. Jeffrey, "Global Berti: Simultaneous Streaming and Spatial Prefetching",
//   4th Data Prefetching Championship (DPC-4, HPCA 2026), 2nd place.
// Reference sources: DPC-4 submissions/gBerti/gberti/{gberti.h,gberti.cc} (L1D prefetcher, virtual
//   prefetches) and final-versions/GBerti-final.pdf (Sec. 4).
//
// Family: Berti -> Global Berti -> BertiGO. This file is Berti.scala (our MICRO'22 Berti port) with
// exactly GBerti's published additions on top; with every addition knob off it is Berti.scala
// cycle-for-cycle. IDENTICAL to Berti.scala: IP hash (10 b, (pc>>1)^(pc>>4), page-number proxy without
// a PC), history table (8 sets x 16 ways, FIFO, misses + hits on prefetched lines, inserted at fill
// time), timeliness test and row walk, delta table (16 IPs FIFO x 16 deltas, 4-bit coverage, 2-bit
// status), thresholds L1 > 10 / L2 > 8 / L2R > 6, counter period 16, delta replacement (free slot,
// else lowest (status, coverage) R/L2R delta), prefetched-line latency shadow, training queues and
// FSM, issue FSM (L1-status deltas only, smallest |delta| first, one per cycle) and PFOutput use.
//
// GBerti additions (case-class knobs, all default on):
//   globalTrain  Column search (paper Sec. 4.1/4.2, search_for_global_deltas): on every demand access
//                whose IP has no delta-table entry or an entry with the local flag clear, read the
//                newest history entry of every history set (the table's "first column"). For each
//                such entry of a different IP that has a delta-table entry with the local flag clear,
//                insert delta = current line - that entry's line into THAT IP's delta row (no counter
//                bump; same insertion/replacement as local training). |delta| < 2^(deltaBits-1).
//   localFlag    One bit per delta-table row (has_local_delta). Rewritten on every local training of
//                the row: set iff a timely delta found by that training matches a stored delta whose
//                status is not R or whose coverage (after this increment) exceeds `localThr`. A set
//                flag disables global training both from and into the row.
//   incBit       One "coverage increment" bit per delta (paper: "increments the coverage of a delta at
//                most once per instance of the IP"). A matching insertion (global or local) adds the
//                bit to the coverage and clears it; every local training of the row sets all bits.
//   trainEmpty   A local-training event (demand-miss fill / hit on a prefetched line with a valid
//                latency) that finds no timely delta still allocates the IP's delta row if missing,
//                and on a spatial row (deviation 6) bumps its counter and resets its increment
//                bits (gberti.cc search_for_deltas does this for every event; paper: the counter
//                counts IP instances). Berti.scala only trains on events that found a timely delta.
//                Without this, an IP with no streaming pattern never owns a delta row and never
//                receives global deltas, so global training is dead. (See deviation 6 for which
//                rows count empty events.)
//   colOnAccess  The column is held in a small register mirror (newest entry per history set:
//                valid, full 10-bit IP hash, 24-bit line), updated on every demand access (gberti.cc
//                record_access records every access, at access time, after the global search). Off:
//                the mirror tracks the newest entry actually inserted into Berti's history (misses
//                and prefetched hits, at fill time), which is too late for a spatial pattern whose
//                accesses follow each other within one miss latency.
//
// Structure sizes (defaults; 40-bit VA). `GBertiParams.storageBits(g)`:
//   Berti.scala (BertiParams.storageBits)                               = 21,524 b  (history 6144+32,
//     delta table 5364, latency shadow 9984)
//   + local flag      16 x 1                                            =     16 b
//   + increment bits  16 x 16 x 1                                       =    256 b
//   + column mirror    8 x (valid1 + ipHash10 + line24)                 =    280 b
//   Total 22,076 b = ~2.7 KiB (+552 b = 69 B over Berti; paper: +264 B at its 64 x 32 delta table,
//   no mirror). Well under the 32 KiB L1D budget.
//
// PC usage: as Berti.scala (real PC at L1D; folded 4 KiB page number if !pcValid / no PC).
//
// Differences between the gBerti C++ base and our Berti.scala that are KEPT AS Berti.scala (not
// claimed by GBerti as contributions; gberti.cc enlarges/simplifies its own Berti):
//   B1. Sizes: gberti 64-set x 16-way history, 64 x 32-delta table, 12-bit DT tag, 7-bit history tag
//       with set = ip mod 64; ours 8 x 16, 16 x 16, 10-bit hash, set = hash mod 8 (so the column has
//       8 entries instead of 64).
//   B2. Thresholds/statuses: gberti >= 11 L1, >= 8 L2, >= 5 REPLACE, all non-NO_PREF deltas issued
//       (ordered by coverage, at most 12 statuses, PQ-occupancy-limited); ours L1 > 10 / L2 > 8 /
//       L2R > 6, only L1 issued, smallest |delta| first.
//   B3. History content: gberti records every demand access at access time (byte-granular addresses
//       masked to 64 B); ours records misses (at fill) and hits on prefetched lines (Berti MICRO'22).
//       The column mirror (colOnAccess) is the only place the access-time recording is used.
//   B4. Row walk: gberti takes every timely entry, up to 9 deltas; ours stops at an older access to
//       the same line, no count limit.
//   B5. Delta replacement: gberti replaces the first R/NO_PREF delta with coverage 0, else drops;
//       ours the lowest (status, coverage) R/L2R delta. Used for global insertions too.
//   B6. MSHR / in-flight filtering of candidates: gberti checks its miss/latency maps; ours PFOutput.
//
// Deviations from the original (beyond Berti.scala's own list, which applies unchanged):
//   1. Column read is a register mirror (see colOnAccess) rather than a column port on the history
//      SRAM; with colOnAccess it holds the newest DEMAND ACCESS per set, exactly gberti.cc's
//      record_access content for that slot, while the history rows keep Berti.scala's content (B3).
//      A set shared by two IPs holds whichever accessed last (same as a column read).
//   2. "Same IP" skip compares the full 10-bit IP hash; gberti.cc compares only the history tag bits
//      (ip & 0xFE0), which also skips other-set IPs sharing those bits (looks unintended).
//   3. A zero global delta (two IPs touching the same line) is not inserted; gberti.cc inserts it
//      and then never issues it (send_prefetches skips d == 0).
//   4. Global training happens one cycle after the access (s1 stage) and updates all (up to 8)
//      target rows in parallel. Since column slot c only holds IPs whose hash has set bits c, each
//      delta row r is matched against the single slot c = r.tag mod histSets (no CAM).
//      A target row that local training writes in the same cycle is
//      skipped for that access (rare: local training writes one row per cycle).
//   5. In the local parallel step the increment bit gates the match (cov += inc), and a delta that
//      appears twice in one event and is new to the row (Berti.scala's sAlloc "exist" case) is
//      not incremented again, as in gberti.cc where the first insert clears the bit.
//   6. trainEmpty counts an empty event (no timely delta) on an existing row only if the row's local
//      flag is clear AND the row received a global insertion since its last local training (one of
//      its increment bits is clear); gberti.cc counts every event on every row. Counting all empty
//      events dilutes coverage below our L1 threshold (> 10 of 16; gberti issues from >= 5) whenever
//      the IP's history holds few entries older than the latency: in our tests that cut Berti's
//      coverage (Rocket twoStrides 65% -> 42%, complex 55% -> 19%; BOOM stream 62% -> 28%), and
//      gating on the local flag alone still lost 16 points on twoStrides because the flag is
//      rewritten (and can clear) on every event. With this rule, rows that see no global traffic
//      train exactly as in Berti, and spatial rows (which get global deltas every instance) count
//      every instance, which is what the paper's counter/increment-bit scheme needs. Rows are still
//      allocated by empty events, as in gberti.cc, but with counter 0 (gberti.cc: 1), so a row
//      without global traffic starts counting at the same event as in Berti.
//   7. Local-flag threshold: gberti.cc sets the flag for a matched delta with status != NO_PREF or
//      coverage >= 5 (its lowest prefetching threshold, REPLACE). Mapped to our status scale as
//      status != R or coverage > localThr = thrL2R = 6 (the lowest threshold giving a non-R status).

package barf.study

import chisel3._
import chisel3.util._

case class GBertiParams(
  histSets: Int = 8,
  histWays: Int = 16,
  ipHashBits: Int = 10,
  histLineBits: Int = 24,
  timeBits: Int = 16,
  latBits: Int = 12,
  dtEntries: Int = 16,
  dtDeltas: Int = 16,
  deltaBits: Int = 13,
  covBits: Int = 4,
  counterMax: Int = 16,
  thrL1: Int = 10,
  thrL2: Int = 8,
  thrL2R: Int = 6,
  shadowEntries: Int = 256,
  trainQueueDepth: Int = 2,
  // ---- GBerti additions
  globalTrain: Boolean = true,
  localFlag: Boolean = true,
  localThr: Int = 6,             // "lowest prefetching threshold": cov > thrL2R (lowest non-R status)
  incBit: Boolean = true,
  trainEmpty: Boolean = true,
  colOnAccess: Boolean = true
) extends StudyPrefetcherParams {
  val name = "GBerti"
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D)
  val usesPC = true
  override val pcProxy = "folded 4 KiB page number replaces the IP (per-page local deltas, as in DPC-3 Berti)"
  def build(g: PFGeometry) = new GBertiPrefetcher(this, g)

  def storageBits(g: PFGeometry): Int = {
    val setBits = log2Ceil(histSets)
    val hist = histSets * histWays * (1 + ipHashBits - setBits + histLineBits + timeBits) + histSets * log2Ceil(histWays)
    val dt = dtEntries * (1 + ipHashBits + log2Ceil(counterMax) + dtDeltas * (1 + deltaBits + covBits + 2)) + log2Ceil(dtEntries)
    val sh = shadowEntries * (1 + (g.lineBits - log2Ceil(shadowEntries)) + latBits)
    val add = (if (localFlag) dtEntries else 0) + (if (incBit) dtEntries * dtDeltas else 0) +
      (if (globalTrain) histSets * (1 + ipHashBits + histLineBits) else 0)
    hist + dt + sh + add
  }
}

class GBertiHistEntry(tagBits: Int, lineBits: Int, timeBits: Int) extends Bundle {
  val tag  = UInt(tagBits.W)
  val line = UInt(lineBits.W)
  val time = UInt(timeBits.W)
}

class GBertiDelta(deltaBits: Int, covBits: Int) extends Bundle {
  val valid  = Bool()
  val delta  = SInt(deltaBits.W)
  val cov    = UInt(covBits.W)
  val status = UInt(2.W)
  val inc    = Bool()            // GBerti coverage-increment bit
}

class GBertiDTEntry(p: GBertiParams) extends Bundle {
  val valid  = Bool()
  val tag    = UInt(p.ipHashBits.W)
  val ctr    = UInt(log2Ceil(p.counterMax).W)
  val local  = Bool()            // GBerti has_local_delta
  val deltas = Vec(p.dtDeltas, new GBertiDelta(p.deltaBits, p.covBits))
}

class GBertiShadowEntry(tagBits: Int, latBits: Int) extends Bundle {
  val tag = UInt(tagBits.W)
  val lat = UInt(latBits.W)
}

class GBertiTrainEv(p: GBertiParams) extends Bundle {
  val tag    = UInt(p.ipHashBits.W)
  val line   = UInt(p.histLineBits.W)
  val ins    = UInt(p.timeBits.W)
  val cutoff = UInt(p.timeBits.W)
  val search = Bool()
}

class GBertiColEntry(p: GBertiParams) extends Bundle {
  val valid = Bool()
  val key   = UInt(p.ipHashBits.W)
  val line  = UInt(p.histLineBits.W)
}

class GBertiPrefetcher(p: GBertiParams, g: PFGeometry) extends StudyPrefetcher(g) {
  require(isPow2(p.histSets) && p.histSets >= 2 && isPow2(p.histWays) && isPow2(p.dtEntries) && isPow2(p.shadowEntries))
  require(isPow2(p.counterMax) && p.thrL1 < (1 << p.covBits))
  val setBits  = log2Ceil(p.histSets)
  val wayBits  = log2Ceil(p.histWays)
  val shIdx    = log2Ceil(p.shadowEntries)
  val latMax   = (1 << p.latBits) - 1
  val maxDelta = 1 << (p.deltaBits - 1)
  val R = 0.U(2.W); val L1 = 1.U(2.W); val L2 = 2.U(2.W); val L2R = 3.U(2.W)

  val t = now(p.timeBits - 1, 0)

  def ipHash(pc: UInt, pcValid: Bool, addr: UInt): UInt = {
    val proxy = PCProxy.region(addr, g.pageBytes, p.ipHashBits)
    if (g.hasPC) {
      val pcw = pc.pad(p.ipHashBits + 4)
      val h = ((pcw >> 1) ^ (pcw >> 4))(p.ipHashBits - 1, 0)
      Mux(pcValid, h, proxy)
    } else proxy
  }
  def hl(line: UInt): UInt = line.pad(p.histLineBits)(p.histLineBits - 1, 0)
  def classify(c: UInt): UInt =
    Mux(c > p.thrL1.U, L1, Mux(c > p.thrL2.U, L2, Mux(c > p.thrL2R.U, L2R, R)))
  def satInc(c: UInt): UInt = Mux(c.andR, c, c + 1.U)
  def argMin(keys: Seq[UInt]): (UInt, UInt) = {
    val l = keys.zipWithIndex.map { case (k, i) => (k, i.U(log2Ceil(keys.size max 2).W)) }
    l.reduceLeft[(UInt, UInt)] { case ((ka, ia), (kb, ib)) =>
      val b = kb < ka; (Mux(b, kb, ka), Mux(b, ib, ia)) } match { case (k, i) => (i, k) }
  }
  /** Berti.scala's replacement victim: (index, rank<<cov) of the lowest (status rank, coverage). */
  def victim(e: GBertiDTEntry): (UInt, UInt) = {
    val rank = e.deltas.map(x => Mux(x.status === R, 0.U(2.W), Mux(x.status === L2R, 1.U(2.W), 2.U(2.W))))
    argMin(rank.zip(e.deltas).map { case (r, x) => Cat(r, x.cov) })
  }

  // ------------------------------------------------------------------ state
  val histMem   = WayMem(p.histSets, Vec(p.histWays, new GBertiHistEntry(p.ipHashBits - setBits, p.histLineBits, p.timeBits)))
  val histValid = RegInit(VecInit(Seq.fill(p.histSets)(0.U(p.histWays.W))))
  val histPtr   = RegInit(VecInit(Seq.fill(p.histSets)(0.U(wayBits.W))))
  val dt        = RegInit(VecInit(Seq.fill(p.dtEntries)(0.U.asTypeOf(new GBertiDTEntry(p)))))
  val dtPtr     = RegInit(0.U(log2Ceil(p.dtEntries).W))
  val shadow    = SyncReadMem(p.shadowEntries, new GBertiShadowEntry(g.lineBits - shIdx, p.latBits))
  val shValid   = RegInit(VecInit(Seq.fill(p.shadowEntries)(false.B)))
  val col       = RegInit(VecInit(Seq.fill(p.histSets)(0.U.asTypeOf(new GBertiColEntry(p)))))

  // rows written by local training this cycle (global training skips them)
  val localWrV   = WireDefault(false.B)
  val localWrIdx = WireDefault(0.U(log2Ceil(p.dtEntries).W))

  // ------------------------------------------------------------------ access: hit-on-prefetched detection
  val a    = io.access.bits
  val aV   = io.access.valid
  val aTag = ipHash(a.pc, a.pcValid, a.addr)
  val shRd = shadow.read(a.line(shIdx - 1, 0), aV)
  val s1V    = RegNext(aV, false.B)
  val s1Line = RegEnable(a.line, aV)
  val s1Tag  = RegEnable(aTag, aV)
  val s1Time = RegEnable(t, aV)
  val s1Idx  = s1Line(shIdx - 1, 0)
  val s1PfHit = s1V && shValid(s1Idx) && shRd.tag === (s1Line >> shIdx)
  when (s1PfHit) { shValid(s1Idx) := false.B }

  val hitQ = Module(new Queue(new GBertiTrainEv(p), p.trainQueueDepth))
  hitQ.io.enq.valid := s1PfHit
  hitQ.io.enq.bits.tag := s1Tag
  hitQ.io.enq.bits.line := hl(s1Line)
  hitQ.io.enq.bits.ins := s1Time
  hitQ.io.enq.bits.cutoff := s1Time - shRd.lat
  hitQ.io.enq.bits.search := true.B

  // ------------------------------------------------------------------ fills
  val f    = io.fill.bits
  val fIdx = f.line(shIdx - 1, 0)
  val fLat = f.latency
  when (io.fill.valid) {
    when (f.prefetch) {
      val w = Wire(new GBertiShadowEntry(g.lineBits - shIdx, p.latBits))
      w.tag := f.line >> shIdx
      w.lat := Mux(fLat > latMax.U, 0.U, fLat)
      shadow.write(fIdx, w)
      shValid(fIdx) := true.B
    } .otherwise { shValid(fIdx) := false.B }
  }
  val fillQ = Module(new Queue(new GBertiTrainEv(p), p.trainQueueDepth))
  fillQ.io.enq.valid := io.fill.valid && !f.prefetch
  fillQ.io.enq.bits.tag := ipHash(f.pc, f.pcValid, f.addr)
  fillQ.io.enq.bits.line := hl(f.line)
  fillQ.io.enq.bits.ins := t - fLat(p.timeBits - 1, 0)
  fillQ.io.enq.bits.cutoff := t - (fLat << 1)(p.timeBits - 1, 0)
  fillQ.io.enq.bits.search := fLat =/= 0.U && fLat <= latMax.U

  val arb = Module(new Arbiter(new GBertiTrainEv(p), 2))
  arb.io.in(0) <> fillQ.io.deq
  arb.io.in(1) <> hitQ.io.deq

  // ------------------------------------------------------------------ local training FSM (Berti.scala)
  val sIdle :: sSearch :: sAlloc :: Nil = Enum(3)
  val st = RegInit(sIdle)
  val ev = Reg(new GBertiTrainEv(p))
  arb.io.out.ready := st === sIdle
  val row = histMem.read(arb.io.out.bits.tag(setBits - 1, 0), arb.io.out.fire)
  when (arb.io.out.fire) { ev := arb.io.out.bits; st := sSearch }

  val allocMask = RegInit(0.U(p.histWays.W))
  val allocDel  = Reg(Vec(p.histWays, SInt(p.deltaBits.W)))
  val allocEnt  = Reg(UInt(log2Ceil(p.dtEntries).W))

  when (st === sSearch) {
    val set   = ev.tag(setBits - 1, 0)
    val tagHi = ev.tag >> setBits
    val ptr   = histPtr(set)
    val vbits = histValid(set)
    val ageCut = t - ev.cutoff
    val age    = (0 until p.histWays).map(i => (ptr - 1.U - i.U)(wayBits - 1, 0))
    val timely = (0 until p.histWays).map(i => vbits(i) && row(i).tag === tagHi && (t - row(i).time) >= ageCut)
    val same   = (0 until p.histWays).map(i => timely(i) && row(i).line === ev.line)
    val stopAge = same.zip(age).map { case (s, ag) => Mux(s, ag.pad(wayBits + 1), p.histWays.U) }.reduce((x, y) => Mux(x < y, x, y))
    val dFull  = (0 until p.histWays).map(i => ev.line.zext -& row(i).line.zext)
    val sel    = (0 until p.histWays).map(i => ev.search && timely(i) && age(i) < stopAge &&
                   dFull(i) < maxDelta.S && dFull(i) > (-maxDelta).S)
    val dd     = dFull.map(_(p.deltaBits - 1, 0).asSInt)
    val anySel = sel.reduce(_ || _)

    // history insert (skip if the newest entry of the row is the same line)
    val newest = ptr - 1.U
    when (!(vbits(newest) && row(newest).line === ev.line)) {
      val ne = Wire(new GBertiHistEntry(p.ipHashBits - setBits, p.histLineBits, p.timeBits))
      ne.tag := tagHi; ne.line := ev.line; ne.time := ev.ins
      histMem.write(set, VecInit(Seq.fill(p.histWays)(ne)), UIntToOH(ptr, p.histWays).asBools)
      histValid(set) := vbits | UIntToOH(ptr, p.histWays)
      histPtr(set) := ptr + 1.U
      if (!p.colOnAccess) {
        col(set).valid := true.B; col(set).key := ev.tag; col(set).line := ev.line
      }
    }

    // delta table
    val hitVec = VecInit(dt.map(x => x.valid && x.tag === ev.tag))
    val dHit   = hitVec.asUInt.orR
    val dIdx   = OHToUInt(hitVec)
    val ent    = dt(dIdx)
    // trainEmpty: an event without timely deltas still allocates a missing row, and counts as an
    // instance of a row whose local flag is clear and that took a global insertion since its last
    // local training (some increment bit cleared); other rows keep Berti's counting (deviation 6)
    val gotGlobal = if (p.incBit) ent.deltas.map(x => x.valid && !x.inc).reduce(_ || _) else true.B
    val doTrain = if (p.trainEmpty) ev.search && (anySel || !dHit || (!ent.local && gotGlobal)) else anySel
    val eq     = Seq.tabulate(p.histWays, p.dtDeltas)((i, s) => ent.deltas(s).valid && ent.deltas(s).delta === dd(i))
    val newMask = VecInit((0 until p.histWays).map(i => sel(i) && !eq(i).reduce(_ || _))).asUInt
    st := sIdle
    when (doTrain) {
      localWrV := true.B
      localWrIdx := Mux(dHit, dIdx, dtPtr)
      when (dHit) {
        val roll = ent.ctr === (p.counterMax - 1).U
        dt(dIdx).ctr := Mux(roll, 0.U, ent.ctr + 1.U)
        val loc = Wire(Vec(p.dtDeltas, Bool()))
        for (s <- 0 until p.dtDeltas) {
          val d0 = ent.deltas(s)
          val m0 = (0 until p.histWays).map(i => sel(i) && eq(i)(s)).reduce(_ || _)
          val m  = if (p.incBit) m0 && d0.inc else m0
          val base = Mux(roll, 0.U, d0.cov)
          dt(dIdx).deltas(s).cov := Mux(m, satInc(base), base)
          when (roll) { dt(dIdx).deltas(s).status := classify(d0.cov) }
          if (p.incBit) dt(dIdx).deltas(s).inc := true.B
          loc(s) := m0 && (d0.status =/= R || Mux(m, satInc(d0.cov), d0.cov) > p.localThr.U)
        }
        if (p.localFlag) dt(dIdx).local := loc.asUInt.orR
        allocMask := newMask
        allocEnt := dIdx
        when (newMask.orR) { st := sAlloc }
      } .otherwise {
        val n = Wire(new GBertiDTEntry(p))
        n := 0.U.asTypeOf(n)
        n.valid := true.B; n.tag := ev.tag; n.ctr := Mux(anySel, 1.U, 0.U)   // empty alloc is not an instance (dev. 6)
        if (p.incBit) n.deltas.foreach(_.inc := true.B)
        dt(dtPtr) := n
        dtPtr := dtPtr + 1.U
        allocMask := VecInit(sel).asUInt
        allocEnt := dtPtr
        when (anySel) { st := sAlloc }
      }
      for (i <- 0 until p.histWays) allocDel(i) := dd(i)
    }
  }

  when (st === sAlloc) {
    localWrV := true.B
    localWrIdx := allocEnt
    val i     = PriorityEncoder(allocMask)
    val d     = allocDel(i)
    val ent   = dt(allocEnt)
    val exist = VecInit(ent.deltas.map(x => x.valid && x.delta === d))
    val free  = VecInit(ent.deltas.map(!_.valid))
    val (vIdx, vKey) = victim(ent)
    val fresh = Wire(new GBertiDelta(p.deltaBits, p.covBits))
    fresh.valid := true.B; fresh.delta := d; fresh.cov := 1.U; fresh.status := R; fresh.inc := p.incBit.B
    when (exist.asUInt.orR) {
      val ei = OHToUInt(exist)
      if (!p.incBit) dt(allocEnt).deltas(ei).cov := satInc(ent.deltas(ei).cov)
    } .elsewhen (free.asUInt.orR) {
      dt(allocEnt).deltas(PriorityEncoder(free)) := fresh
    } .elsewhen ((vKey >> p.covBits) < 2.U) {
      dt(allocEnt).deltas(vIdx) := fresh
    }
    val rest = allocMask & ~UIntToOH(i, p.histWays)
    allocMask := rest
    when (rest === 0.U) { st := sIdle }
  }

  // ------------------------------------------------------------------ GBerti: global (column) training, s1
  if (p.globalTrain) {
    val cHit   = VecInit(dt.map(x => x.valid && x.tag === s1Tag))
    val cGate  = if (p.localFlag) !cHit.asUInt.orR || !Mux1H(cHit, dt.map(_.local)) else true.B
    val curLn  = hl(s1Line)
    // per column entry: delta and validity
    val colD  = col.map(e => curLn.zext -& e.line.zext)
    val colOk = col.zip(colD).map { case (e, dF) =>
      e.valid && e.key =/= s1Tag && dF < maxDelta.S && dF > (-maxDelta).S && dF =/= 0.S }
    // Column entry c holds an IP whose hash has set bits c, so the only column entry that can
    // target delta row r is c = row r's tag set bits: one 8:1 mux per row, no CAM.
    for (r <- 0 until p.dtEntries) {
      val ent = dt(r)
      val c   = ent.tag(setBits - 1, 0)
      val e   = col(c)
      val d   = VecInit(colD.map(_(p.deltaBits - 1, 0).asSInt))(c)
      val en  = s1V && cGate && ent.valid && e.key === ent.tag && VecInit(colOk)(c) &&
                (if (p.localFlag) !ent.local else true.B) &&
                !(localWrV && localWrIdx === r.U)
      val exist = VecInit(ent.deltas.map(x => x.valid && x.delta === d))
      val free  = VecInit(ent.deltas.map(!_.valid))
      val freeOH = PriorityEncoderOH(free.asUInt)
      val (vIdx, vKey) = victim(ent)
      val canRepl = (vKey >> p.covBits) < 2.U
      for (s <- 0 until p.dtDeltas) {
        val x = ent.deltas(s)
        when (en) {
          when (exist.asUInt.orR) {
            when (exist(s)) {
              if (p.incBit) { dt(r).deltas(s).cov := Mux(x.inc, satInc(x.cov), x.cov); dt(r).deltas(s).inc := false.B }
              else dt(r).deltas(s).cov := satInc(x.cov)
            }
          } .elsewhen (Mux(free.asUInt.orR, freeOH(s), canRepl && vIdx === s.U)) {
            dt(r).deltas(s).valid := true.B; dt(r).deltas(s).delta := d; dt(r).deltas(s).cov := 1.U
            dt(r).deltas(s).status := R; dt(r).deltas(s).inc := false.B
          }
        }
      }
    }
    // record this access in the column after the search (gberti.cc: record_access last)
    if (p.colOnAccess) when (s1V) {
      val cs = s1Tag(setBits - 1, 0)
      col(cs).valid := true.B; col(cs).key := s1Tag; col(cs).line := curLn
    }
  }

  // ------------------------------------------------------------------ prediction / issue (Berti.scala)
  val aHitVec = VecInit(dt.map(x => x.valid && x.tag === aTag))
  val aEnt    = dt(OHToUInt(aHitVec))
  val aMask   = VecInit(aEnt.deltas.map(x => x.valid && x.status === L1)).asUInt
  val pend    = RegInit(false.B)
  val pendIdx = Reg(UInt(log2Ceil(p.dtEntries).W))
  val pendLn  = Reg(UInt(g.lineBits.W))
  val act     = RegInit(false.B)
  val curIdx  = Reg(UInt(log2Ceil(p.dtEntries).W))
  val curLn   = Reg(UInt(g.lineBits.W))
  val curMask = Reg(UInt(p.dtDeltas.W))

  val out  = Module(new PFOutput(g))
  val cEnt = dt(curIdx)
  val live = curMask & VecInit(cEnt.deltas.map(x => x.valid && x.status === L1)).asUInt
  val absD = cEnt.deltas.zipWithIndex.map { case (x, s) =>
    Mux(live(s), Mux(x.delta < 0.S, 0.S -& x.delta, x.delta).asUInt.pad(p.deltaBits), ((1 << p.deltaBits) - 1).U) }
  val (sIdx, _) = argMin(absD)
  val cand = (curLn.zext + cEnt.deltas(sIdx).delta).asUInt(g.lineBits - 1, 0)

  out.io.in.valid := act && live.orR
  out.io.in.bits.addr := Cat(cand, 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := act
  out.io.base.bits := Cat(curLn, 0.U(g.offBits.W))
  io.req <> out.io.out

  when (act) {
    when (!live.orR) { act := false.B }
    .elsewhen (out.io.in.ready) {
      val rest = live & ~UIntToOH(sIdx, p.dtDeltas)
      curMask := rest
      when (rest === 0.U) { act := false.B }
    }
  } .elsewhen (pend) {
    act := true.B
    curIdx := pendIdx
    curLn := pendLn
    curMask := ~0.U(p.dtDeltas.W)
    pend := false.B
  }
  when (aV && aHitVec.asUInt.orR && aMask.orR) {
    pend := true.B
    pendIdx := OHToUInt(aHitVec)
    pendLn := a.line
  }
}
