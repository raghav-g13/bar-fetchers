// Berti: an accurate local-delta data prefetcher (L1D).
//
// Citation: A. Navarro-Torres, B. Panda, J. Alastruey-Benede, P. Ibanez, V. Vinals-Yufera, A. Ros,
//   "Berti: an Accurate Local-Delta Data Prefetcher", MICRO 2022. (Original idea: DPC-3 "Berti".)
// Reference sources: the MICRO'22 design as described in the BertiGO (DPC-4) and Global Berti (DPC-4)
//   background sections, and the code base of DPC-4 submissions/BertiGO/BertiGo (a port of the
//   MICRO'22 Berti; its BertiGO-only additions -- IP-path signatures, the region bitmap filter,
//   "middle confidence" launches, enlarged tables -- are NOT ported). Parameter values are the
//   MICRO'22 ones (BertiGo_parameters.h comments: L1/L2/L2R thresholds 10/8/6, 16 x 16 delta table,
//   8 x 16 history table, 10-bit IP hash, 24-bit line, 16-bit time, 12-bit latency, 13-bit deltas).
//
// Mechanism:
//   History table (8 sets x 16 ways, FIFO per set, set = IP hash mod 8): (IP tag, line, timestamp)
//     of demand misses and of demand hits on prefetched lines.
//   Training (on a demand-miss fill, and on a demand hit to a prefetched line): with the fill latency
//     L of that line, walk the IP's history row (newest -> oldest); entries old enough that a
//     prefetch issued from them would have been on time (timestamp <= demand time - L) give timely
//     deltas = current line - entry line (|delta| < 4096). The walk stops at an older access to
//     the same line.
//   Delta table (16 IPs, FIFO; 16 deltas each with 4-bit coverage + 2-bit status): each training
//     event with timely deltas bumps the IP's 4-bit counter and each found delta's coverage; when
//     the counter reaches 16 each delta's status is set from its coverage
//       > 10 -> L1 (prefetch into L1D), > 8 -> L2, > 6 -> L2R (L2, replaceable), else R (replaceable)
//     and coverages restart. New deltas take a free slot or replace the lowest R/L2R delta.
//   Prediction: on every demand access, the IP's L1-status deltas are added to the line address
//     and issued, smallest |delta| first.
//
// Structure sizes (defaults; 40-bit VA):
//   History   128 x (valid1 + tag7 + line24 + time16)                    = 6144 b  (+ 8 x 4 b FIFO ptrs)
//   Deltas     16 x (valid1 + tag10 + ctr4 + 16 x (valid1 + delta13 + cov4 + status2)) = 5360 b (+4 b ptr)
//   Prefetched-line latency shadow  256 x (valid1 + tag(lineBits-8) + lat12) = 256 x 39 = 9984 b
//     (MICRO'22 adds a 12-bit latency field to each of the 768 L1D lines = 9216 b and a 16-bit
//     timestamp to each MSHR/PQ entry; the fill latency here comes from io.fill.bits.latency, so no
//     timestamp array is needed.)
//   Training queues 2 x 2 events, issue FSM: ~ 300 b
//   Total ~ 21.8 Kib = ~2.7 KiB (paper: 2.55 KB). `BertiParams.storageBits(g)`.
//
// PC usage: the 10-bit IP hash ((pc>>1) ^ (pc>>4), the original hash) indexes both tables. At L1D the
//   real PC is used. Without a PC (L2/LLC, or !pcValid at L1D) the IP is replaced by the folded 4 KiB
//   page number, which turns Berti into the authors' own DPC-3 formulation (timely local deltas per
//   page rather than per IP).
// Virtual addresses: at the Rocket L1D (g.virtual) deltas may cross pages, as in MICRO'22. With
//   physical addresses PFOutput drops cross-page candidates.
//
// Deviations from the original:
//   1. Only L1-status deltas are issued. L2/L2R deltas (which the original fills into L2) are not
//      issued, and the MSHR-occupancy (>= 70%) demotion of L1 prefetches to L2 is not modelled
//      (no MSHR occupancy signal). L2/L2R status still matters for delta replacement.
//   2. Demand misses are recognised by their fill (io.fill, !prefetch) because the access port does
//      not report hit/miss; the miss is inserted into the history at fill time with timestamp
//      (fill cycle - latency), i.e. its original access time. The timeliness test is identical.
//   3. Hits on prefetched lines are detected with a 256-entry direct-mapped tagged shadow of
//      prefetch fills (latency + tag) instead of a latency field in every L1D line; a demand-miss
//      fill invalidates the shadow slot (the line was evicted and refetched).
//   4. Training is a 2-cycle pipeline (history row read, then parallel coverage update) plus one
//      cycle per delta that is new to the IP's delta-table entry. Events arriving while it is busy
//      wait in two 2-entry queues (fill-triggered, hit-triggered) and are dropped if those are full.
//      A delta found twice in one event is counted once in the parallel step.
//   5. Prefetches are emitted one per cycle (smallest |delta| first); a new access's prefetch set
//      waits in a one-entry slot that newer accesses overwrite.
//   6. The original skips candidates already in the MSHR/PQ; here PFOutput's 32-line recent filter
//      plays that role.
//   7. If the fill latency exceeds 12 bits no training happens for a miss (as in the original);
//      a prefetched line whose latency overflowed is stored with latency 0 (as in the original).

package barf.study

import chisel3._
import chisel3.util._

case class BertiParams(
  histSets: Int = 8,
  histWays: Int = 16,
  ipHashBits: Int = 10,
  histLineBits: Int = 24,
  timeBits: Int = 16,
  latBits: Int = 12,
  dtEntries: Int = 16,
  dtDeltas: Int = 16,
  deltaBits: Int = 13,          // |delta| < 2^(deltaBits-1)
  covBits: Int = 4,
  counterMax: Int = 16,         // per-IP counter overflow -> recompute statuses
  thrL1: Int = 10,
  thrL2: Int = 8,
  thrL2R: Int = 6,
  shadowEntries: Int = 256,
  trainQueueDepth: Int = 2
) extends StudyPrefetcherParams {
  val name = "Berti"
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D)
  val usesPC = true
  override val pcProxy = "folded 4 KiB page number replaces the IP (per-page local deltas, as in DPC-3 Berti)"
  def build(g: PFGeometry) = new BertiPrefetcher(this, g)

  def storageBits(g: PFGeometry): Int = {
    val setBits = log2Ceil(histSets)
    val hist = histSets * histWays * (1 + ipHashBits - setBits + histLineBits + timeBits) + histSets * log2Ceil(histWays)
    val dt = dtEntries * (1 + ipHashBits + log2Ceil(counterMax) + dtDeltas * (1 + deltaBits + covBits + 2)) + log2Ceil(dtEntries)
    val sh = shadowEntries * (1 + (g.lineBits - log2Ceil(shadowEntries)) + latBits)
    hist + dt + sh
  }
}

class BertiHistEntry(tagBits: Int, lineBits: Int, timeBits: Int) extends Bundle {
  val tag  = UInt(tagBits.W)
  val line = UInt(lineBits.W)
  val time = UInt(timeBits.W)
}

class BertiDelta(deltaBits: Int, covBits: Int) extends Bundle {
  val valid  = Bool()
  val delta  = SInt(deltaBits.W)
  val cov    = UInt(covBits.W)
  val status = UInt(2.W)
}

class BertiDTEntry(p: BertiParams) extends Bundle {
  val valid  = Bool()
  val tag    = UInt(p.ipHashBits.W)
  val ctr    = UInt(log2Ceil(p.counterMax).W)
  val deltas = Vec(p.dtDeltas, new BertiDelta(p.deltaBits, p.covBits))
}

class BertiShadowEntry(tagBits: Int, latBits: Int) extends Bundle {
  val tag = UInt(tagBits.W)
  val lat = UInt(latBits.W)
}

class BertiTrainEv(p: BertiParams) extends Bundle {
  val tag    = UInt(p.ipHashBits.W)
  val line   = UInt(p.histLineBits.W)
  val ins    = UInt(p.timeBits.W)     // timestamp recorded in the history
  val cutoff = UInt(p.timeBits.W)     // entries with time <= cutoff are timely
  val search = Bool()
}

class BertiPrefetcher(p: BertiParams, g: PFGeometry) extends StudyPrefetcher(g) {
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
  /** Index and key of the minimum of `keys`. */
  def argMin(keys: Seq[UInt]): (UInt, UInt) = {
    val l = keys.zipWithIndex.map { case (k, i) => (k, i.U(log2Ceil(keys.size max 2).W)) }
    l.reduceLeft[(UInt, UInt)] { case ((ka, ia), (kb, ib)) =>
      val b = kb < ka; (Mux(b, kb, ka), Mux(b, ib, ia)) } match { case (k, i) => (i, k) }
  }

  // ------------------------------------------------------------------ state
  val histMem   = WayMem(p.histSets, Vec(p.histWays, new BertiHistEntry(p.ipHashBits - setBits, p.histLineBits, p.timeBits)))
  val histValid = RegInit(VecInit(Seq.fill(p.histSets)(0.U(p.histWays.W))))
  val histPtr   = RegInit(VecInit(Seq.fill(p.histSets)(0.U(wayBits.W))))
  val dt        = RegInit(VecInit(Seq.fill(p.dtEntries)(0.U.asTypeOf(new BertiDTEntry(p)))))
  val dtPtr     = RegInit(0.U(log2Ceil(p.dtEntries).W))
  val shadow    = SyncReadMem(p.shadowEntries, new BertiShadowEntry(g.lineBits - shIdx, p.latBits))
  val shValid   = RegInit(VecInit(Seq.fill(p.shadowEntries)(false.B)))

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

  val hitQ = Module(new Queue(new BertiTrainEv(p), p.trainQueueDepth))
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
      val w = Wire(new BertiShadowEntry(g.lineBits - shIdx, p.latBits))
      w.tag := f.line >> shIdx
      w.lat := Mux(fLat > latMax.U, 0.U, fLat)
      shadow.write(fIdx, w)
      shValid(fIdx) := true.B
    } .otherwise { shValid(fIdx) := false.B }
  }
  val fillQ = Module(new Queue(new BertiTrainEv(p), p.trainQueueDepth))
  fillQ.io.enq.valid := io.fill.valid && !f.prefetch
  fillQ.io.enq.bits.tag := ipHash(f.pc, f.pcValid, f.addr)
  fillQ.io.enq.bits.line := hl(f.line)
  fillQ.io.enq.bits.ins := t - fLat(p.timeBits - 1, 0)                 // demand access time
  fillQ.io.enq.bits.cutoff := t - (fLat << 1)(p.timeBits - 1, 0)       // access time - latency
  fillQ.io.enq.bits.search := fLat =/= 0.U && fLat <= latMax.U

  val arb = Module(new Arbiter(new BertiTrainEv(p), 2))
  arb.io.in(0) <> fillQ.io.deq
  arb.io.in(1) <> hitQ.io.deq

  // ------------------------------------------------------------------ training FSM
  val sIdle :: sSearch :: sAlloc :: Nil = Enum(3)
  val st = RegInit(sIdle)
  val ev = Reg(new BertiTrainEv(p))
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
      val ne = Wire(new BertiHistEntry(p.ipHashBits - setBits, p.histLineBits, p.timeBits))
      ne.tag := tagHi; ne.line := ev.line; ne.time := ev.ins
      histMem.write(set, VecInit(Seq.fill(p.histWays)(ne)), UIntToOH(ptr, p.histWays).asBools)
      histValid(set) := vbits | UIntToOH(ptr, p.histWays)
      histPtr(set) := ptr + 1.U
    }

    // delta table
    val hitVec = VecInit(dt.map(x => x.valid && x.tag === ev.tag))
    val dHit   = hitVec.asUInt.orR
    val dIdx   = OHToUInt(hitVec)
    val ent    = dt(dIdx)
    val eq     = Seq.tabulate(p.histWays, p.dtDeltas)((i, s) => ent.deltas(s).valid && ent.deltas(s).delta === dd(i))
    val newMask = VecInit((0 until p.histWays).map(i => sel(i) && !eq(i).reduce(_ || _))).asUInt
    st := sIdle
    when (anySel) {
      when (dHit) {
        val roll = ent.ctr === (p.counterMax - 1).U
        dt(dIdx).ctr := Mux(roll, 0.U, ent.ctr + 1.U)
        for (s <- 0 until p.dtDeltas) {
          val m = (0 until p.histWays).map(i => sel(i) && eq(i)(s)).reduce(_ || _)
          val base = Mux(roll, 0.U, ent.deltas(s).cov)
          dt(dIdx).deltas(s).cov := Mux(m, satInc(base), base)
          when (roll) { dt(dIdx).deltas(s).status := classify(ent.deltas(s).cov) }
        }
        allocMask := newMask
        allocEnt := dIdx
        when (newMask.orR) { st := sAlloc }
      } .otherwise {
        val n = Wire(new BertiDTEntry(p))
        n := 0.U.asTypeOf(n)
        n.valid := true.B; n.tag := ev.tag; n.ctr := 1.U
        dt(dtPtr) := n
        dtPtr := dtPtr + 1.U
        allocMask := VecInit(sel).asUInt
        allocEnt := dtPtr
        st := sAlloc
      }
      for (i <- 0 until p.histWays) allocDel(i) := dd(i)
    }
  }

  when (st === sAlloc) {
    val i     = PriorityEncoder(allocMask)
    val d     = allocDel(i)
    val ent   = dt(allocEnt)
    val exist = VecInit(ent.deltas.map(x => x.valid && x.delta === d))
    val free  = VecInit(ent.deltas.map(!_.valid))
    val rank  = ent.deltas.map(x => Mux(x.status === R, 0.U(2.W), Mux(x.status === L2R, 1.U(2.W), 2.U(2.W))))
    val (vIdx, vKey) = argMin(rank.zip(ent.deltas).map { case (r, x) => Cat(r, x.cov) })
    val fresh = Wire(new BertiDelta(p.deltaBits, p.covBits))
    fresh.valid := true.B; fresh.delta := d; fresh.cov := 1.U; fresh.status := R
    when (exist.asUInt.orR) {
      val ei = OHToUInt(exist)
      dt(allocEnt).deltas(ei).cov := satInc(ent.deltas(ei).cov)
    } .elsewhen (free.asUInt.orR) {
      dt(allocEnt).deltas(PriorityEncoder(free)) := fresh
    } .elsewhen ((vKey >> p.covBits) < 2.U) {
      dt(allocEnt).deltas(vIdx) := fresh
    }
    val rest = allocMask & ~UIntToOH(i, p.histWays)
    allocMask := rest
    when (rest === 0.U) { st := sIdle }
  }

  // ------------------------------------------------------------------ prediction / issue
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
