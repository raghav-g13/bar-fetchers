// Multi-Lookahead Offset Prefetcher (MLOP).
//
// Citation:
//   M. Shakerinava, M. Bakhshalipour, P. Lotfi-Kamran, H. Sarbazi-Azad, "Multi-Lookahead Offset
//   Prefetching", 3rd Data Prefetching Championship (DPC-3), 2019 (3rd place).
//
// Ported from: DPC-3 Multi-Lookahead/mlop_dpc3.l1d_pref (L1D configuration).
//
// Mechanism (as in the DPC-3 code):
//   - Access Map Table (AMT): one entry per 4 KiB zone (= page, 64 lines) holding a 2-bit state
//     per line (INIT / ACCESS / PREFETCH-to-L1 / PREFETCH-to-L2) and a queue of the zone's last
//     (degree-1) = 15 accessed offsets.
//   - On a trigger access (a miss or a prefetch hit) to a tracked zone, for every lookahead level
//     d = 0..qsize: the access map with the d most recent accesses removed votes for every offset
//     (trigger - accessed line): offsetScore[d][offset] += 1.
//   - After NUM_UPDATES = 500 updates, for d = degree-1 downto 0, every offset with the maximal
//     score of level d is selected for level d if that score >= 30% (L2) / 40% (L1) of
//     NUM_UPDATES and the offset was not already selected for a higher level; all scores reset.
//   - On every load, each selected offset is applied to the access; candidates inside the zone
//     whose AMT state is not ACCESS (and not already PREFETCH at an equal-or-closer level) are
//     issued, in order of lookahead level, and marked PREFETCH in the AMT.
//
// PC usage: none (MLOP is PC-free).
//
// Structures and storage (printed at elaboration):
//   AMT: amtSets x amtWays = 16 x 16 = 256 zones (published: 32 * cacheBlocks / 64 = 256 for a
//        32 KiB L1D). Entry = tag + 64x2b map + 15x6b queue + 4b count + valid + LRU rank.
//   Offset scores: 16 levels x 127 offsets x 9 bits (as published, 2.2 KiB).
//   Selected offsets: 127 x (valid + 4b level + fill bit).
//   Total about 10.4 KiB with a 40-bit VA (exact number printed); L1D budget 32 KiB.
//
// Deviations from the original:
//   1. Trigger detection: we do not see cache hit/miss. A trigger is an access whose line is not
//      in the ACCESS state in its zone's AMT entry (INIT = not accessed since tracking began,
//      PREFETCH = prefetched and not yet used, i.e. a prefetch hit). The original ignores
//      repeated-ACCESS triggers anyway, so this differs only for lines that hit in the cache
//      while INIT in the AMT.
//   2. No eviction notification: the original resets evicted lines to INIT (and frees empty zones).
//      Here lines stay ACCESS/PREFETCH until the zone leaves the AMT by LRU replacement.
//   3. The fill level cannot be chosen: by default only offsets selected with the L1 threshold
//      (40%) are issued; the L2-threshold (30%) offsets are still selected (so they still block
//      duplicates in lower levels) but not issued. issueL2Level = true issues both.
//   4. Score update is done by a pipelined engine over scoreBanks SyncReadMem banks (4 levels per
//      cycle -> 4+1 cycles per trigger); a trigger arriving while the engine is busy (or during the
//      ~5-cycle round-end selection) is not scored (it still updates the AMT and prefetches).
//      Updates are counted only when scored, so a round is still 500 scored triggers.
//   5. Prefetch issue: one per cycle through a small FSM (lowest lookahead level first, ascending
//      offset within a level, as in the original loop order). If the FSM still has prefetches
//      from the previous access, the new access does not prefetch (its AMT marks are not set), in
//      place of ChampSim's PQ/MSHR occupancy checks.
//   6. AMT is a 1R1W SyncReadMem with a one-entry write bypass (valid bits and LRU ranks in
//      registers); set index = XOR-fold of the zone number, full zone number as tag.
//   7. Trains on loads only by default (trainOnWrites = false), as the original.

package barf.study

import chisel3._
import chisel3.util._

case class MLOPParams(
  name: String = "MLOP",
  amtSets: Int = 16, amtWays: Int = 16,   // AMT_SIZE = 256 for a 32 KiB L1D
  degree: Int = 16,                       // PREFETCH_DEGREE (lookahead levels)
  numUpdates: Int = 500,                  // NUM_UPDATES
  l1ThreshPct: Int = 40,                  // L1D_THRESH
  l2ThreshPct: Int = 30,                  // L2C_THRESH
  issueL2Level: Boolean = false,
  scoreBanks: Int = 4,
  trainOnWrites: Boolean = false
) extends StudyPrefetcherParams {
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D)
  val usesPC = false
  def build(g: PFGeometry) = new MLOPPrefetcher(this, g)
}

class MLOPEntry(tagW: Int, z: Int, qN: Int, zW: Int, qnW: Int) extends Bundle {
  val tag = UInt(tagW.W)
  val st  = Vec(z, UInt(2.W))
  val q   = Vec(qN, UInt(zW.W))
  val qn  = UInt(qnW.W)
}

object MLOPLRU {
  def touch(r: Seq[UInt], w: UInt): Vec[UInt] = {
    val rw = VecInit(r)(w)
    VecInit(r.indices.map(i => Mux(i.U === w, 0.U, Mux(r(i) < rw, r(i) + 1.U, r(i)))))
  }
  def victim(v: Seq[Bool], r: Seq[UInt]): UInt =
    Mux(v.reduce(_ && _), PriorityEncoder(r.map(_ === (r.length - 1).U)), PriorityEncoder(v.map(!_)))
}

class MLOPPrefetcher(p: MLOPParams, g: PFGeometry) extends StudyPrefetcher(g) {
  val Z = g.pageBytes / g.blockBytes        // zone = page
  val zW = log2Ceil(Z)
  val nOff = 2 * Z - 1
  val origin = Z - 1
  val qN = p.degree - 1
  val qnW = log2Ceil(qN + 1)
  val zoneW = g.lineBits - zW
  val setW = log2Ceil(p.amtSets)
  val wayW = log2Ceil(p.amtWays) max 1
  val levW = log2Ceil(p.degree) max 1
  val scoreW = log2Ceil(p.numUpdates + 1)
  val l1T = p.numUpdates * p.l1ThreshPct / 100
  val l2T = p.numUpdates * p.l2ThreshPct / 100
  val B = p.scoreBanks
  val R = p.degree / B
  require(isPow2(p.amtSets) && isPow2(B) && p.degree % B == 0 && isPow2(p.degree))
  require(l2T <= l1T)

  locally {
    val amt = p.amtSets * p.amtWays * ((zoneW - setW) + 2 * Z + qN * zW + qnW + 1 + log2Ceil(p.amtWays))
    val sc = p.degree * (nOff - 1) * scoreW
    val off = nOff * (1 + levW + 1)
    val misc = Z * (1 + levW) + zoneW + Z + qN * zW + qnW + zW
    val tot = amt + sc + off + misc
    println(f"[barf.study] ${p.name} @${g.level.name}: storage AMT=${amt / 8192.0}%.2fKiB scores=${sc / 8192.0}%.2fKiB " +
            f"offsets=${off / 8192.0}%.2fKiB misc=${misc / 8192.0}%.2fKiB total=${tot / 8192.0}%.2fKiB")
  }

  val INIT = 0.U(2.W); val ACC = 1.U(2.W); val PF1 = 2.U(2.W); val PF2 = 3.U(2.W)

  // ------------------------------------------------------------------ selected offsets
  val offValid = RegInit(VecInit(Seq.fill(nOff)(false.B)))
  val offLevel = Reg(Vec(nOff, UInt(levW.W)))
  val offFillL1 = Reg(Vec(nOff, Bool()))

  // ------------------------------------------------------------------ AMT stage 0
  val a = io.access.bits
  val train = io.access.valid && (p.trainOnWrites.B || !a.write)
  val zone = a.line >> zW
  val set0 = if (setW == 0) 0.U else PCProxy.fold(zone, setW)
  def entT = new MLOPEntry(zoneW, Z, qN, zW, qnW)
  val amt = WayMem(p.amtSets, Vec(p.amtWays, entT))
  val amtV = RegInit(VecInit(Seq.fill(p.amtSets)(VecInit(Seq.fill(p.amtWays)(false.B)))))
  val amtR = RegInit(VecInit(Seq.fill(p.amtSets)(VecInit((0 until p.amtWays).map(_.U(wayW.W))))))
  val rd = amt.read(set0, train)

  val s1v = RegNext(train, false.B)
  val s1zone = RegNext(zone)
  val s1zo = RegNext(a.line(zW - 1, 0))
  val s1set = RegNext(set0)

  // ------------------------------------------------------------------ AMT stage 1
  val bypV = RegInit(false.B)
  val bypSet = Reg(UInt((setW max 1).W))
  val bypWay = Reg(UInt(wayW.W))
  val bypE = Reg(entT)
  val row = VecInit((0 until p.amtWays).map { w =>
    Mux(bypV && bypSet === s1set && bypWay === w.U, bypE, rd(w))
  })
  val hitV = (0 until p.amtWays).map(w => amtV(s1set)(w) && row(w).tag === s1zone)
  val hit = hitV.reduce(_ || _)
  val way = Mux(hit, PriorityEncoder(hitV), MLOPLRU.victim(amtV(s1set), amtR(s1set)))
  val fresh = Wire(entT)
  fresh.tag := s1zone
  fresh.st := VecInit(Seq.fill(Z)(INIT))
  fresh.q := VecInit(Seq.fill(qN)(0.U(zW.W)))
  fresh.qn := 0.U
  val e = Mux(hit, row(PriorityEncoder(hitV)), fresh)
  val trigger = s1v && hit && e.st(s1zo) =/= ACC

  // mark ACCESS, push the offset into the zone's history queue
  val st1 = VecInit(e.st.zipWithIndex.map { case (s, j) => Mux(s1zo === j.U, ACC, s) })
  val q1 = VecInit((0 until qN).map(i => if (i == 0) s1zo else e.q(i - 1)))
  val qn1 = Mux(e.qn === qN.U, qN.U, e.qn + 1.U)

  // prefetch candidates for this access
  val candV = Wire(Vec(Z, Bool()))
  val candL1 = Wire(Vec(Z, Bool()))
  val candLev = Wire(Vec(Z, UInt(levW.W)))
  for (j <- 0 until Z) {
    val idx = (j + origin).U((zW + 1).W) - s1zo
    val l1 = offFillL1(idx)
    val sel = offValid(idx) && (p.issueL2Level.B || l1) && s1zo =/= j.U
    val s = st1(j)
    val blocked = s === ACC || s === PF1 || (s === PF2 && !l1)
    candV(j) := sel && !blocked
    candL1(j) := l1
    candLev(j) := offLevel(idx)
  }

  // issue FSM
  val out = Module(new PFOutput(g))
  val fMask = RegInit(0.U(Z.W))
  val fLev = Reg(Vec(Z, UInt(levW.W)))
  val fZone = Reg(UInt(zoneW.W))
  val levM = (0 until Z).map(j => Mux(fMask(j), fLev(j), (p.degree - 1).U))
  val minLev = VecInit(levM).reduceTree((x, y) => Mux(x < y, x, y))
  val fSel = PriorityEncoder((0 until Z).map(j => fMask(j) && fLev(j) === minLev))
  out.io.in.valid := fMask =/= 0.U
  out.io.in.bits.addr := Cat(fZone, fSel, 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := true.B
  out.io.base.bits := Cat(fZone, 0.U((zW + g.offBits).W))
  io.req <> out.io.out
  val fRemain = fMask & ~Mux(out.io.in.fire, UIntToOH(fSel, Z), 0.U)
  fMask := fRemain
  val doPf = s1v && fRemain === 0.U && candV.asUInt =/= 0.U
  when (doPf) {
    fMask := candV.asUInt
    fLev := candLev
    fZone := s1zone
  }
  val st2 = VecInit((0 until Z).map(j => Mux(doPf && candV(j), Mux(candL1(j), PF1, PF2), st1(j))))

  // write back
  val newE = Wire(entT)
  newE.tag := s1zone
  newE.st := st2
  newE.q := q1
  newE.qn := qn1
  bypV := s1v
  when (s1v) {
    amt.write(s1set, VecInit(Seq.fill(p.amtWays)(newE)), (0 until p.amtWays).map(_.U === way))
    amtV(s1set)(way) := true.B
    amtR(s1set) := MLOPLRU.touch(amtR(s1set), way)
    bypSet := s1set
    bypWay := way
    bypE := newE
  }

  // ------------------------------------------------------------------ score engine
  val sClr :: sIdle :: sUpd :: sSel :: Nil = Enum(4)
  val state = RegInit(sClr)
  val banks = Seq.fill(B)(SyncReadMem(R, Vec(nOff, UInt(scoreW.W))))
  val cnt = RegInit(0.U(log2Ceil(R + 1).W))
  val updCnt = RegInit(0.U(scoreW.W))
  val snapMap = Reg(UInt(Z.W))
  val snapQ = Reg(Vec(qN, UInt(zW.W)))
  val snapQn = Reg(UInt(qnW.W))
  val snapZo = Reg(UInt(zW.W))
  val taken = Reg(UInt(nOff.W))

  val doRead = (state === sUpd || state === sSel) && cnt < R.U
  val rowToRead = Mux(state === sSel, (R - 1).U - cnt, cnt)
  def rIdx(r: UInt) = if (R == 1) 0.U else r(log2Ceil(R) - 1, 0)
  val rds = banks.map(_.read(rIdx(rowToRead), doRead))
  val pendV = RegNext(doRead, false.B)
  val pendRow = RegNext(rowToRead)
  when (doRead) { cnt := cnt + 1.U }
  val lastRow = pendV && cnt === R.U && !doRead

  val zeroRow = VecInit(Seq.fill(nOff)(0.U(scoreW.W)))

  when (state === sClr) {
    banks.foreach(_.write(rIdx(cnt), zeroRow))
    cnt := cnt + 1.U
    when (cnt === (R - 1).U) { state := sIdle; cnt := 0.U }
  }

  when (state === sIdle && trigger) {
    state := sUpd
    cnt := 0.U
    snapMap := VecInit(e.st.map(_ === ACC)).asUInt
    snapQ := e.q
    snapQn := e.qn
    snapZo := s1zo
  }

  when (pendV && state === sUpd) {
    for (b <- 0 until B) {
      val d = if (R == 1) b.U(levW.W) else Cat(rIdx(pendRow), b.U(log2Ceil(B).W))
      val clr = (0 until qN).map(j => Mux(j.U < d && j.U < snapQn, UIntToOH(snapQ(j), Z), 0.U(Z.W))).reduce(_ | _)
      val mapD = snapMap & ~clr
      val incAll = (Reverse(mapD) << snapZo)(nOff - 1, 0)
      val use = d <= snapQn
      val newRow = VecInit((0 until nOff).map { i =>
        val inc = if (i == origin) false.B else incAll(i) && use
        rds(b)(i) + inc.asUInt
      })
      banks(b).write(rIdx(pendRow), newRow)
    }
    when (lastRow) {
      when (updCnt === (p.numUpdates - 1).U) {
        updCnt := 0.U
        state := sSel
        cnt := 0.U
        taken := 0.U
        offValid.foreach(_ := false.B)
      } .otherwise {
        updCnt := updCnt + 1.U
        state := sIdle
      }
    }
  }

  when (pendV && state === sSel) {
    var tk = taken
    for (b <- (0 until B).reverse) {
      val d = if (R == 1) b.U(levW.W) else Cat(rIdx(pendRow), b.U(log2Ceil(B).W))
      val s = rds(b)
      val mx = s.reduceTree((x, y) => Mux(x > y, x, y))
      val ok = mx >= l2T.U
      val isL1 = mx >= l1T.U
      val best = VecInit((0 until nOff).map(i => if (i == origin) false.B else ok && s(i) === mx && !tk(i))).asUInt
      for (i <- 0 until nOff) when (best(i)) {
        offValid(i) := true.B
        offLevel(i) := d
        offFillL1(i) := isL1
      }
      tk = tk | best
      banks(b).write(rIdx(pendRow), zeroRow)
    }
    taken := tk
    when (lastRow) { state := sIdle }
  }
}
