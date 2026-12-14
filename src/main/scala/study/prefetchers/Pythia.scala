// Pythia: reinforcement-learning data prefetcher.
//
// Citation: R. Bera, K. Kanellopoulos, A. Nandigam, R. Ausavarungnirun, M. Sadrosadati, O. Mutlu,
//   "Pythia: A Customizable Hardware Prefetching Framework Using Online Reinforcement Learning",
//   MICRO 2021. Used as the DPC-4 baseline L2 prefetcher.
// Ported from: DPC4-main/submissions/BertiGO/pythia/ (pythia.cc, pythia_aux.cc, pythia_helper.{h,cc},
//   learning_engine_featurewise.cc, feature_knowledge.cc, util/util.cc, pythia_params.h). The learning
//   engine / parameters are identical to the copies in the EDP, sBerti and VIP submissions (the DPC-4
//   baseline); BertiGO's set-dueling add-on is NOT ported (see deviations).
//
// Mechanism
//   - Signature table (ST, 64 entries, LRU): per 4 KiB page, last offset, last 4 in-page deltas, a
//     64-bit "already predicted" bitmap and a 2-entry action tracker (drives dynamic degree).
//   - State = features of the current access. Each feature owns a Q-table ("vault") of
//     numTilings x numTiles x numActions Q-values; the tile index of a tiling is
//     jenkins(featureRaw ^ tilingOffset[t]) mod numTiles (hash type 2 = Jenkins in util.cc).
//     Q(s,a) of a feature = sum over its tilings; across features: max pooling (pooling_type 2).
//   - Policy: epsilon-greedy. Greedy choice uses the reference "fallback" argmax (start at max=0,
//     action index 0, strictly-greater wins), i.e. if no action has Q > 0 the agent takes index 0 (+1).
//   - Actions: prefetch offsets {1,3,4,5,10,11,12,22,23,30,32,-1,-3,-6,0} (0 = no prefetch).
//   - Evaluation queue (EQ, 256-entry FIFO, "prefetch_tracker"): every decision is recorded
//     (state, action, address). A demand to a recorded address assigns reward correct_timely (+20,
//     if the prefetch already filled) or correct_untimely (+12). No-prefetch and out-of-page actions
//     are recorded with a dummy address; out-of-page gets -12 immediately. A repeated prediction of an
//     address already in the EQ is neither recorded nor issued. When an entry leaves the EQ without a
//     reward it gets incorrect (-8) or none (-4, no-prefetch).
//   - Training: SARSA on every EQ eviction, using the previously evicted entry (S1,A1,R1) and the
//     newly evicted one (S2,A2): per tiling Q1 += alpha * (R1 + gamma*Q2 - Q1).
//   - Dynamic degree: if the chosen action is in the page's action tracker with confidence c,
//     degree = 1/2/4/6 for c <= 1/3/8/>8; extra prefetches at offset + k*action, k = 2..degree.
//
// Hardware organisation
//   - Q-tables: one SyncReadMem(numTiles, Vec(numActions, SInt(qBits))) per (feature, tiling),
//     1 write + 2 read ports (prediction / training), filled with 1/(1-gamma) by a reset sweep.
//   - Prediction pipeline: s0 register access -> s1 ST update + EQ demand-reward CAM + feature hashing +
//     Q row reads -> s2 Q pooling/argmax, EQ insert/evict, prefetch issue. Fully pipelined.
//   - Training runs in a separate 3-cycle FSM (read Q(S2,A2) rows, read Q(S1,A1) rows, write) fed by a
//     2-entry job queue; a job that finds the queue full is dropped (counted, only at > 1 access / 3 cyc).
//   - EQ addresses/flags are registers searched associatively (demand-reward, fill and dedup CAMs);
//     the per-entry state (tile indices) and action live in a SyncReadMem read one stage ahead.
//
// Storage (defaults, 32-bit physical addresses, no PC => features DeltaPath + OffsetDelta)
//   QVStore : 2 features x 3 tilings x 128 tiles x 15 actions x 16 b        = 184320 b = 22.50 KiB
//   EQ      : 256 x (26 line + valid + addrValid + filled + hasReward + 3 rewardType
//                    + 6 x 7 tile idx + 4 action)                       =  20224 b =  2.47 KiB
//   ST      : 64 x (valid + 20 page + 6 offset + 4x7 deltas + 64 bitmap + 2x(4 act + 4 conf + valid)
//                   + 6 LRU)                                            =   9024 b =  1.10 KiB
//   Total ~ 26.1 KiB (published: 25.5 KiB). `PythiaParams.storageBits(g)` prints the exact figure.
//
// PC usage / proxy  (FLAG)
//   The DPC-4 baseline configuration uses features {PC (0), PC_Delta (10)} (the MICRO'21 paper's basic
//   configuration is {PC_Delta, Delta_Path}); both need the load PC, which does not exist at L2/LLC.
//   Without a PC we use {Delta_Path (8), Offset_Delta} from the authors' own feature set:
//     - Delta_Path ("sequence of last-4 deltas" signature, SPP-style) is the paper's default second
//       feature and is PC-free; it replaces the PC feature (instruction context -> page-history context).
//     - Offset_Delta is the authors' PC_Offset_Delta feature (11) with the PC field zero, i.e.
//       raw = (pageOffset << 7) + delta; it replaces PC_Delta by keeping "last delta" and substituting
//       the page offset for the PC as context (the same substitution offset-indexed spatial
//       prefetchers make). Note PC+Delta and Delta_Path are exactly the features the Pythia paper's
//       feature-selection study found best; this keeps the delta information of both.
//   With a PC (e.g. if instantiated at L1D) the DPC-4 features {PC, PC_Delta} are used.
//
// Deviations from the original
//   1. PC-free feature set at L2/LLC (above).
//   2. No bandwidth signal: the low-bandwidth rewards are always used (+20/+12/-8/-4/-12) and the
//      high-bandwidth variants (-14 incorrect, -2 none) and do_fallback's high-BW branch are unused.
//   3. BertiGO/EDP set-dueling filter (PC-feature consensus tournament) not ported: it is a submission
//      add-on, not Pythia, and all its candidates are PC-feature based.
//   4. Fixed point: Q-values are SInt(16) with 9 fraction bits (range +/-64; the largest reachable
//      |Q| per tiling is 20/(1-gamma) = 45). alpha and gamma are constants with 20/16 fraction bits;
//      the SARSA increment is rounded to nearest, so updates with |TD error| < ~0.15 are lost.
//   5. Epsilon-greedy uses a 32-bit LFSR: explore if rnd16 < round(eps*2^16) (= 119); the random
//      action is (rnd8 * numActions) >> 8 (slightly non-uniform).
//   6. EQ matches are on line addresses (the reference compares the raw ChampSim address).
//   7. The reference's insert_action_tracker dereferences an erased iterator (UB); we implement the
//      evident intent (conf++ and move to MRU). Tracker confidence saturates at 15 (only <=8 matters).
//   8. Timing: one access per cycle is accepted; an access whose page entry is simultaneously being
//      replaced can lose its action-tracker update; training samples are dropped when the training
//      queue is full; prefetch degree candidates are emitted one per cycle and a newer decision
//      pre-empts the remaining degree candidates of an older one.
//   9. A demand reward and an EQ insertion landing on the same evicted slot in the same cycle: the
//      reward is lost (rare).
//
// Behavioural note (faithful, not a deviation): because no bandwidth signal exists, do_fallback() is
// always true, so whenever every pooled Q(s,a) <= 0 the agent takes action index 0 (+1). On
// unpredictable streams the Q-values converge negative and the DPC-4 Pythia therefore degenerates to
// next-line prefetching instead of going quiet (see the `random` rows of PythiaTest).
// `debug = true` prints per-decision and per-training-step traces.

package barf.study

import chisel3._
import chisel3.util._
import chisel3.util.random.LFSR

sealed trait PythiaFeature { def name: String; def usesPC: Boolean }
object PythiaFeature {
  case object PC          extends PythiaFeature { val name = "PC";           val usesPC = true }
  case object PCDelta     extends PythiaFeature { val name = "PC_Delta";     val usesPC = true }
  case object DeltaPath   extends PythiaFeature { val name = "Delta_Path";   val usesPC = false }
  case object OffsetDelta extends PythiaFeature { val name = "Offset_Delta"; val usesPC = false }
  case object Delta       extends PythiaFeature { val name = "Delta";        val usesPC = false }
  case object Offset      extends PythiaFeature { val name = "Offset";       val usesPC = false }
  case object Page        extends PythiaFeature { val name = "Page";         val usesPC = false }
}

case class PythiaParams(
  features: Seq[PythiaFeature] = Seq(PythiaFeature.PC, PythiaFeature.PCDelta),            // DPC-4 baseline
  noPCFeatures: Seq[PythiaFeature] = Seq(PythiaFeature.DeltaPath, PythiaFeature.OffsetDelta),
  numTilings: Int = 3,
  numTiles: Int = 128,
  actions: Seq[Int] = Seq(1, 3, 4, 5, 10, 11, 12, 22, 23, 30, 32, -1, -3, -6, 0),
  alpha: Double = 0.006508802942367162,
  gamma: Double = 0.556300959940946,
  epsilon: Double = 0.0018228444309622588,
  eqSize: Int = 256,
  stSize: Int = 64,
  rewardCorrectTimely: Int = 20,
  rewardCorrectUntimely: Int = 12,
  rewardIncorrect: Int = -8,
  rewardNone: Int = -4,
  rewardOutOfBounds: Int = -12,
  dynDegree: Boolean = true,
  confThresholds: Seq[Int] = Seq(1, 3, 8),
  degrees: Seq[Int] = Seq(1, 2, 4, 6),
  qBits: Int = 16,
  qFrac: Int = 9,
  debug: Boolean = false
) extends StudyPrefetcherParams {
  require(isPow2(numTiles) && numTilings >= 1 && numTilings <= 32)
  require(confThresholds.size == degrees.size - 1)
  require(actions.distinct.size == actions.size && actions.contains(0))
  val name = "Pythia"
  val designedFor: Set[PFLevel] = Set(PFLevel.L2)
  val usesPC = features.exists(_.usesPC)
  override val pcProxy =
    s"features {${features.map(_.name).mkString(", ")}} replaced by PC-free {${noPCFeatures.map(_.name).mkString(", ")}} " +
    "(Delta_Path = last-4 in-page delta signature; Offset_Delta = PC_Offset_Delta with PC := 0)"
  def build(g: PFGeometry) = new PythiaPrefetcher(this, g)

  def activeFeatures(g: PFGeometry): Seq[PythiaFeature] = if (g.hasPC) features else noPCFeatures
  def storageBits(g: PFGeometry): Long = {
    val nF = activeFeatures(g).size
    val aW = log2Ceil(actions.size); val tW = log2Ceil(numTiles)
    val q  = nF.toLong * numTilings * numTiles * actions.size * qBits
    val eq = eqSize.toLong * (g.lineBits + 4 + 3 + nF * numTilings * tW + aW)
    val st = stSize.toLong * (1 + g.pageNumBits + g.pageOffBits + 4 * 7 + (1 << g.pageOffBits) + 2 * (aW + 4 + 1) + log2Ceil(stSize))
    q + eq + st
  }
}

object PythiaHash {
  // tiling_offset[] from feature_knowledge.cc
  val tilingOffset: Seq[Long] = Seq(
    0xaca081b9L, 0x666a1c67L, 0xc11d6a53L, 0x8e5d97c1L, 0x0d1cad54L, 0x874f71cbL, 0x20d2fa13L, 0x73f7c4a7L,
    0x0b701f6cL, 0x8388d86dL, 0xf72ac9f2L, 0xbab16d82L, 0x524ac258L, 0xb5900302L, 0xb48ccc72L, 0x632f05bfL,
    0xe7111073L, 0xeb602af4L, 0xf3f29ebbL, 0x2a6184f2L, 0x461da5daL, 0x6693471dL, 0x62fd0138L, 0xc484efb3L,
    0x81c9eeebL, 0x860f3766L, 0x334faf86L, 0x5e81e881L, 0x14bc2195L, 0xf47671a8L, 0x75414279L, 0x357bc5e0L)
  private def m32(x: UInt): UInt = x(31, 0)
  /** HashZoo::jenkins (Robert Jenkins' 32-bit mix), hash type 2. */
  def jenkins(k0: UInt): UInt = {
    var k = m32(k0.pad(32))
    k = m32(k + (k << 12)); k = k ^ (k >> 22)
    k = m32(k + (k << 4));  k = k ^ (k >> 9)
    k = m32(k + (k << 10)); k = k ^ (k >> 2)
    k = m32(k + (k << 7));  k = k ^ (k >> 12)
    k
  }
  /** folded_xor(value, 2): 64 -> 32 bits. */
  def fold64(x: UInt): UInt = { val v = x.pad(64); v(31, 0) ^ v(63, 32) }
}

class PythiaPrefetcher(p: PythiaParams, g: PFGeometry) extends StudyPrefetcher(g) {
  val feats = p.activeFeatures(g)
  val nF = feats.size
  val nT = p.numTilings
  val nTab = nF * nT
  val nA = p.actions.size
  val aW = log2Ceil(nA)
  val tW = log2Ceil(p.numTiles)
  val qW = p.qBits
  val offW = g.pageOffBits
  val nOff = 1 << offW
  val sumW = qW + log2Ceil(nT) + 1
  println(f"[barf.study] Pythia @ ${g.level.name}: features ${feats.map(_.name).mkString(",")}, " +
    f"storage ${p.storageBits(g)} b = ${p.storageBits(g) / 8192.0}%.2f KiB")

  def fx(v: Double): Int = math.round(v * (1 << p.qFrac)).toInt
  val initQ = fx(1.0 / (1.0 - p.gamma))

  // ---------------------------------------------------------------- reset sweep of Q-tables
  val initCnt = RegInit(0.U((tW + 1).W))
  val initDone = initCnt(tW)
  when (!initDone) { initCnt := initCnt + 1.U }

  val qmem = Seq.fill(nTab)(SyncReadMem(p.numTiles, Vec(nA, SInt(qW.W)), SyncReadMem.ReadFirst))

  // ---------------------------------------------------------------- signature table
  class STEntry extends Bundle {
    val valid = Bool()
    val page = UInt(g.pageNumBits.W)
    val lastOff = UInt(offW.W)
    val deltas = Vec(4, UInt(7.W))       // encoded deltas, (3) = newest
    val bmp = UInt(nOff.W)
    val atValid = Vec(2, Bool())         // action tracker, (1) = MRU
    val atAct = Vec(2, UInt(aW.W))
    val atConf = Vec(2, UInt(4.W))
    val age = UInt(log2Ceil(p.stSize).W)
  }
  val st = RegInit(VecInit(Seq.fill(p.stSize)(0.U.asTypeOf(new STEntry))))

  // ---------------------------------------------------------------- evaluation queue
  val eqValid = RegInit(VecInit(Seq.fill(p.eqSize)(false.B)))
  val eqAddrV = Reg(Vec(p.eqSize, Bool()))
  val eqLine  = Reg(Vec(p.eqSize, UInt(g.lineBits.W)))
  val eqFilled = Reg(Vec(p.eqSize, Bool()))
  val eqHasR  = Reg(Vec(p.eqSize, Bool()))
  val eqRType = Reg(Vec(p.eqSize, UInt(3.W)))
  val eqPayload = SyncReadMem(p.eqSize, UInt((nTab * tW + aW).W))
  val eqTail = RegInit(0.U(log2Ceil(p.eqSize).W))
  val eqFull = RegInit(false.B)

  object RT { val none = 0.U(3.W); val incorrect = 1.U(3.W); val untimely = 2.U(3.W); val timely = 3.U(3.W); val oob = 4.U(3.W) }
  def rewardOf(t: UInt): SInt = MuxLookup(t, fx(p.rewardNone).S(qW.W))(Seq(
    RT.incorrect -> fx(p.rewardIncorrect).S(qW.W),
    RT.untimely  -> fx(p.rewardCorrectUntimely).S(qW.W),
    RT.timely    -> fx(p.rewardCorrectTimely).S(qW.W),
    RT.oob       -> fx(p.rewardOutOfBounds).S(qW.W)))

  // ---------------------------------------------------------------- s1: register access
  val s1Valid = RegNext(io.access.valid && initDone, false.B)
  val s1 = RegEnable(io.access.bits, io.access.valid)
  val s1Line = s1.line
  val s1Page = s1.page
  val s1Off  = s1.pageOff

  // Demand reward (pythia::reward(address)): oldest/only matching EQ entry without a reward.
  val dmHit = VecInit((0 until p.eqSize).map(i => eqValid(i) && eqAddrV(i) && eqLine(i) === s1Line))
  // fill (pythia::register_fill)
  val fLine = io.fill.bits.line
  val fHit = VecInit((0 until p.eqSize).map(i => eqValid(i) && eqAddrV(i) && eqLine(i) === fLine))

  // ST lookup / update (update_local_state)
  val stHitVec = VecInit(st.map(e => e.valid && e.page === s1Page))
  val stHit = stHitVec.asUInt.orR
  val stHitIdx = PriorityEncoder(stHitVec)
  val stInvVec = VecInit(st.map(!_.valid))
  val stVictim = Mux(stInvVec.asUInt.orR, PriorityEncoder(stInvVec),
    PriorityEncoder(VecInit(st.map(_.age === (p.stSize - 1).U))))
  val stIdx = Mux(stHit, stHitIdx, stVictim)
  val stOld = st(stHitIdx)
  val dRaw = s1Off.zext - stOld.lastOff.zext                  // -63..63
  def encDelta(d: SInt): UInt = Mux(d < 0.S, ((-d).asUInt + (1 << 6).U)(6, 0), d.asUInt(6, 0))
  val newDeltaEnc = encDelta(dRaw)
  val newDeltas = Mux(stHit, VecInit(stOld.deltas.drop(1) :+ newDeltaEnc), VecInit(Seq.fill(4)(0.U(7.W))))
  val stateDelta = newDeltas(3)    // deltas.back() (0 if none)
  val deltaSig = ((newDeltas(0) << 9) ^ (newDeltas(1) << 6) ^ (newDeltas(2) << 3) ^ newDeltas(3))(11, 0)

  // write ST (s2 may also write the action tracker of its entry this cycle: see below)
  when (s1Valid) {
    val touchedAge = Mux(stHit, stOld.age, (p.stSize - 1).U)
    for (i <- 0 until p.stSize) {
      when (st(i).valid && st(i).age < touchedAge) { st(i).age := st(i).age + 1.U }
    }
    val e = st(stIdx)
    e.age := 0.U
    e.lastOff := s1Off
    e.deltas := newDeltas
    when (!stHit) {
      e.valid := true.B
      e.page := s1Page
      e.bmp := 0.U
      e.atValid := VecInit(false.B, false.B)
    }
  }

  // features -> tile indices
  def featureRaw(f: PythiaFeature): UInt = f match {
    case PythiaFeature.PC          => PythiaHash.fold64(s1.pc)
    case PythiaFeature.PCDelta     => PythiaHash.fold64((s1.pc.pad(64) << 7)(63, 0) + stateDelta)
    case PythiaFeature.DeltaPath   => deltaSig
    case PythiaFeature.OffsetDelta => Cat(s1Off, stateDelta)
    case PythiaFeature.Delta       => stateDelta
    case PythiaFeature.Offset      => s1Off
    case PythiaFeature.Page        => PythiaHash.fold64(s1Page)
  }
  val tileIdx: Seq[UInt] = for (f <- feats; t <- 0 until nT) yield {
    val raw = featureRaw(f).pad(32)
    val k = raw ^ PythiaHash.tilingOffset(t).U(32.W)
    PythiaHash.jenkins(k)(tW - 1, 0)
  }

  // ---------------------------------------------------------------- s2 regs
  val s2Valid = RegNext(s1Valid, false.B)
  val s2Line = RegEnable(s1Line, s1Valid)
  val s2Off = RegEnable(s1Off, s1Valid)
  val s2Page = RegEnable(s1Page, s1Valid)
  val s2StIdx = RegEnable(stIdx, s1Valid)
  val s2TileIdx = RegEnable(VecInit(tileIdx), s1Valid)
  val qRows: Seq[Vec[SInt]] = qmem.zip(tileIdx).map { case (m, idx) => m.read(idx, s1Valid) }

  // EQ head payload, read one stage ahead of the s2 insertion that may evict it
  val s2Inserts = WireDefault(false.B)
  val payloadRdAddr = Mux(s2Inserts, eqTail + 1.U, eqTail)
  val evPayload = eqPayload.read(payloadRdAddr, s1Valid)

  // ---------------------------------------------------------------- s2: choose action
  val lfsr = LFSR(32)
  val qAct: Seq[SInt] = (0 until nA).map { a =>
    val perFeature = (0 until nF).map(f => (0 until nT).map(t => qRows(f * nT + t)(a).pad(sumW)).reduce(_ +& _))
    perFeature.reduce((x, y) => Mux(y >= x, y, x))           // max pooling
  }
  // argmax, first index wins ties; "fallback": nothing > 0 => index 0
  val (bestQ, bestA) = qAct.zipWithIndex.map { case (q, i) => (q, i.U(aW.W)) }
    .reduce[(SInt, UInt)] { case ((q0, i0), (q1, i1)) => (Mux(q1 > q0, q1, q0), Mux(q1 > q0, i1, i0)) }
  val greedyA = Mux(bestQ > 0.S, bestA, 0.U)
  val epsTh = math.max(1, math.round(p.epsilon * 65536).toInt)
  val explore = lfsr(15, 0) < epsTh.U
  val randA = ((lfsr(23, 16) * nA.U) >> 8)(aW - 1, 0)
  val actIdx = Mux(explore, randA, greedyA)
  val actTab = VecInit(p.actions.map(_.S(8.W)))
  val actVal = actTab(actIdx)
  val isNoPf = actVal === 0.S
  val predOff = s2Off.zext +& actVal
  val inPage = predOff >= 0.S && predOff < nOff.S
  val pfLine = Cat(s2Page, predOff.asUInt(offW - 1, 0))
  val dup = VecInit((0 until p.eqSize).map(i => eqValid(i) && eqAddrV(i) && eqLine(i) === pfLine)).asUInt.orR
  val issueNew = s2Valid && !isNoPf && inPage && !dup
  s2Inserts := s2Valid && (isNoPf || !inPage || !dup)

  // dynamic degree (get_dyn_pref_degree) from the page's action tracker
  val ste = st(s2StIdx)
  val stStill = ste.valid && ste.page === s2Page
  val atHit = VecInit((0 until 2).map(i => ste.atValid(i) && ste.atAct(i) === actIdx))
  val atConf = Mux(atHit(1), ste.atConf(1), ste.atConf(0))
  val degree = WireDefault(1.U(4.W))
  if (p.dynDegree) {
    val byConf = p.confThresholds.zip(p.degrees).foldRight(p.degrees.last.U(4.W)) { case ((th, d), rest) =>
      Mux(atConf <= th.U, d.U(4.W), rest) }
    when (stStill && atHit.asUInt.orR) { degree := byConf }
  }
  // track_in_st: update bitmap + action tracker when a new prefetch is generated
  val s1ReplacesSame = s1Valid && !stHit && stIdx === s2StIdx
  when (issueNew && stStill && !s1ReplacesSame && !ste.bmp(predOff.asUInt(offW - 1, 0))) {
    ste.bmp := ste.bmp | UIntToOH(predOff.asUInt(offW - 1, 0), nOff)
    when (atHit(1)) {
      ste.atConf(1) := Sat.inc(ste.atConf(1), 15)
    } .elsewhen (atHit(0)) {
      ste.atValid(0) := ste.atValid(1); ste.atAct(0) := ste.atAct(1); ste.atConf(0) := ste.atConf(1)
      ste.atValid(1) := true.B; ste.atAct(1) := actIdx; ste.atConf(1) := Sat.inc(ste.atConf(0), 15)
    } .otherwise {
      ste.atValid(0) := ste.atValid(1); ste.atAct(0) := ste.atAct(1); ste.atConf(0) := ste.atConf(1)
      ste.atValid(1) := true.B; ste.atAct(1) := actIdx; ste.atConf(1) := 0.U
    }
  }

  // ---------------------------------------------------------------- EQ updates
  when (io.fill.valid) {
    for (i <- 0 until p.eqSize) when (fHit(i)) { eqFilled(i) := true.B }
  }
  when (s1Valid) {
    val idx = PriorityEncoder(dmHit)
    when (dmHit.asUInt.orR && !eqHasR(idx)) {
      eqHasR(idx) := true.B
      eqRType(idx) := Mux(eqFilled(idx) || (io.fill.valid && fHit(idx)), RT.timely, RT.untimely)
    }
  }

  // eviction + SARSA job
  class TrainJob extends Bundle {
    val idx1 = Vec(nTab, UInt(tW.W)); val a1 = UInt(aW.W); val r1 = SInt(qW.W)
    val idx2 = Vec(nTab, UInt(tW.W)); val a2 = UInt(aW.W)
  }
  val jobQ = Module(new Queue(new TrainJob, 2))
  val lastEvValid = RegInit(false.B)
  val lastEvIdx = Reg(Vec(nTab, UInt(tW.W)))
  val lastEvA = Reg(UInt(aW.W))
  val lastEvR = Reg(SInt(qW.W))
  val trainDropped = RegInit(0.U(32.W))

  def unpackIdx(x: UInt): Vec[UInt] = VecInit((0 until nTab).map(i => x(aW + (i + 1) * tW - 1, aW + i * tW)))
  val evIdx = unpackIdx(evPayload)
  val evA = evPayload(aW - 1, 0)
  val evRType = Mux(eqHasR(eqTail), eqRType(eqTail), Mux(eqAddrV(eqTail), RT.incorrect, RT.none))
  val evicting = s2Inserts && eqFull

  jobQ.io.enq.valid := evicting && lastEvValid
  jobQ.io.enq.bits.idx1 := lastEvIdx
  jobQ.io.enq.bits.a1 := lastEvA
  jobQ.io.enq.bits.r1 := lastEvR
  jobQ.io.enq.bits.idx2 := evIdx
  jobQ.io.enq.bits.a2 := evA
  when (jobQ.io.enq.valid && !jobQ.io.enq.ready) { trainDropped := trainDropped + 1.U }

  when (s2Inserts) {
    when (evicting) {
      lastEvValid := true.B
      lastEvIdx := evIdx
      lastEvA := evA
      lastEvR := rewardOf(evRType)
    }
    eqValid(eqTail) := true.B
    eqAddrV(eqTail) := !isNoPf && inPage
    eqLine(eqTail) := pfLine
    eqFilled(eqTail) := false.B
    eqHasR(eqTail) := !isNoPf && !inPage
    eqRType(eqTail) := RT.oob
    eqPayload.write(eqTail, Cat(s2TileIdx.reverse :+ actIdx))
    eqTail := eqTail + 1.U
    when (eqTail === (p.eqSize - 1).U) { eqFull := true.B }
  }

  // ---------------------------------------------------------------- training FSM (SARSA)
  val tIdle :: tRd1 :: tUpd :: Nil = Enum(3)
  val tState = RegInit(tIdle)
  val job = Reg(new TrainJob)
  val q2 = Reg(Vec(nTab, SInt(qW.W)))
  jobQ.io.deq.ready := tState === tIdle && initDone
  val trRdIdx = Wire(Vec(nTab, UInt(tW.W)))
  trRdIdx := Mux(tState === tIdle, jobQ.io.deq.bits.idx2, job.idx1)
  val trRdEn = (tState === tIdle && jobQ.io.deq.fire) || tState === tRd1
  val trRows = qmem.zip(trRdIdx).map { case (m, idx) => m.read(idx, trRdEn) }

  val G = math.round(p.gamma * 65536).toInt
  val A = math.round(p.alpha * (1 << 20)).toInt
  def satQ(x: SInt): SInt = {
    val mx = (1 << (qW - 1)) - 1
    Mux(x > mx.S, mx.S(qW.W), Mux(x < (-mx).S, (-mx).S(qW.W), x(qW - 1, 0).asSInt))
  }
  val newQ = Wire(Vec(nTab, SInt(qW.W)))
  newQ := DontCare
  switch (tState) {
    is (tIdle) { when (jobQ.io.deq.fire) { job := jobQ.io.deq.bits; tState := tRd1 } }
    is (tRd1) {
      for (i <- 0 until nTab) q2(i) := trRows(i)(job.a2)
      tState := tUpd
    }
    is (tUpd) {
      for (i <- 0 until nTab) {
        val q1 = trRows(i)(job.a1)
        val gq2 = (q2(i) * G.S(18.W)) >> 16
        val err = job.r1 +& gq2 -& q1
        val d = (err * A.S(16.W) + (1 << 19).S) >> 20
        newQ(i) := satQ(q1 +& d)
      }
      tState := tIdle
    }
  }
  // single write port per table: reset sweep (training cannot start before initDone) or SARSA update
  for (i <- 0 until nTab) {
    when (!initDone || tState === tUpd) {
      qmem(i).write(Mux(initDone, job.idx1(i), initCnt(tW - 1, 0)),
        VecInit(Seq.fill(nA)(Mux(initDone, newQ(i), initQ.S(qW.W)))),
        (0 until nA).map(a => !initDone || job.a1 === a.U))
    }
  }

  if (p.debug) {
    when (s2Valid) {
      printf(p"[py] off=${s2Off} act=${actIdx} best=${bestQ} q0=${qAct(0)} q1=${qAct(1)} q14=${qAct(14)} dup=${dup} ins=${s2Inserts} ev=${evicting} deg=${degree}\n")
    }
    when (tState === tUpd) {
      printf(p"[py] train a1=${job.a1} r1=${job.r1} a2=${job.a2} idx1=${job.idx1(0)} q1=${trRows(0)(job.a1)} q2=${q2(0)} new=${newQ(0)}\n")
    }
    when (s1Valid && dmHit.asUInt.orR) { printf(p"[py] reward hit\n") }
  }

  // ---------------------------------------------------------------- issue FSM (degree)
  val out = Module(new PFOutput(g))
  val iPage = Reg(UInt(g.pageNumBits.W))
  val iOff = Reg(SInt((offW + 2).W))
  val iAct = Reg(SInt(8.W))
  val iRem = RegInit(0.U(4.W))
  val iInPage = iOff >= 0.S && iOff < nOff.S
  when (issueNew) {
    iPage := s2Page; iOff := predOff; iAct := actVal; iRem := degree
  } .elsewhen (iRem =/= 0.U && (out.io.in.fire || !iInPage)) {
    iOff := iOff + iAct
    iRem := Mux(iInPage, iRem - 1.U, 0.U)
  }
  out.io.in.valid := iRem =/= 0.U && iInPage
  out.io.in.bits.addr := Cat(iPage, iOff.asUInt(offW - 1, 0), 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := true.B
  out.io.base.bits := Cat(iPage, 0.U(g.pageBits.W))
  io.req <> out.io.out
}
