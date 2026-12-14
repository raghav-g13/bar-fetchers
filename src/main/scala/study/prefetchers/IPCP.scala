// IPCP: Instruction Pointer Classifier-based spatial Prefetcher, L1D component.
//
// Citation: S. Pakalapati and B. Panda, "Bouquet of Instruction Pointers: Instruction Pointer
//   Classifier-based Spatial Hardware Prefetching", ISCA 2020. (DPC-3 winner, "IPCP" / paper #4.)
// Reference source: DPC-3 submission Bouquet/Bouquet/ipcp.l1d_pref (ChampSim 2019 API), with the
//   structure sizes and the region-stream-table (RST) global-stream detector of the ISCA'20 paper
//   (the DPC-3 code uses a 16-entry GHB scan instead of the RST and much larger tables).
//
// Mechanism (per demand access, all in one cycle):
//   IP table (64 entries, direct mapped, 9-bit tag, valid bit used as replacement hysteresis).
//   Stride = line-offset difference within the 4 KiB page, with the original's page-boundary
//   learning (+/-64 when the 2 low page-number bits differ). Classes, in priority order:
//     GS   global stream: the accessed 2 KiB region is dense (>= 24/32 lines touched) or is
//          tentatively dense (its neighbour region was dense). Direction from the region's +/- counter.
//          Prefetch +/-1 .. +/-gsDegree lines (degree 6).
//     CS   constant stride: per-IP 2-bit confidence > 1. Prefetch stride * 1..degree (degree 3).
//     CPLX complex stride: 7-bit per-IP signature of past strides (sig = (sig<<1) ^ signmag7(stride))
//          indexes a 128-entry CSPT (delta, 2-bit conf); look ahead `degree` times along the
//          signature chain, issuing while conf > 0, stopping on delta 0 or a page boundary.
//     NL   next line: on a new/conflicting IP always; otherwise only if no other class issued and
//          the miss rate is low (misses per kilo-cycle <= 15, measured every 256 misses).
//
// Structure sizes (defaults, 4 KiB pages, 64 B lines, 40-bit addresses):
//   IP table   64 x (valid1 + tag9 + lastPage2 + lastOff6 + stride7 + conf2 + sig7 + strValid1 + strDir1) = 64 x 36 = 2304 b
//   CSPT      128 x (delta7 + conf2)                                                                       = 1152 b
//   RST         8 x (valid1 + region29 + lastOff5 + bitvec32 + posNeg6 + trained1 + tentative1 + lru3)     =  624 b
//   MPKC throttle: miss counter 8 + last-epoch cycle 32 + specNL 1                                         =   41 b
//   Issue FSM / pending trigger (not counted in the paper)                                                 ~ 130 b
//   Total ~4.25 Kib = ~530 B (paper: 740 B for L1 IPCP including a 32-entry recent-request filter; the
//   shared PFOutput's 32-entry recent-line filter plays that role here). `IPCPParams.storageBits(g)`.
//
// PC usage: the IP indexes the IP table. At L1D the real PC is used (bit 0 dropped, always 0 on
//   RISC-V). Without a PC (L2/LLC, or !pcValid at L1D) the PC is replaced by the folded 4 KiB page
//   number: each page becomes its own "IP", so CS/CPLX become per-page stride/delta-signature
//   classifiers (in the spirit of page-local delta prefetchers such as DPC-3 Berti and SPP). The
//   IPCP authors' own L2 component does not use a PC either but relies on metadata sent by L1 IPCP,
//   which this framework does not carry (so the L2 helper is not ported).
//
// Deviations from the original:
//   1. Sizes / GS detector follow the ISCA'20 paper (64-entry IP table, 128-entry CSPT with 7-bit
//      signatures, 8-entry RST of 2 KiB regions), not the DPC-3 code (1024 / 4096 / 16-entry GHB).
//      RST details are reconstructed from the paper text: a region becomes "trained" when >= 75% of
//      its lines were touched; a newly allocated region is "tentative" when region-1 (or region+1)
//      is trained, inheriting its direction counter; an IP is GS while the region it touches is
//      trained or tentative. LRU replacement.
//   2. The L2 IPCP helper (driven by L1 metadata) is not ported: no metadata path in this framework.
//   3. Prefetches are emitted one per cycle by an issue FSM; a trigger that arrives while the FSM
//      is busy waits in a one-entry slot that is overwritten by newer triggers (ChampSim queues all
//      prefetches of an access at once).
//   4. The MPKC throttle counts demand fills (misses that returned) instead of misses at lookup.
//   5. IP index uses PC bits [6:1], tag PC bits [15:7] (RISC-V PCs are 2-byte aligned).
//   6. Page boundary: like the original, prefetches stop at the 4 KiB page boundary
//      (crossPages = false). Set crossPages = true to let GS/CS/CPLX run across virtual pages at
//      the Rocket L1D (PFOutput still drops crossings when !g.virtual).
//   7. The DPC-3 multi-core settings (degree 2, threshold 5) are not used; single-core values.

package barf.study

import chisel3._
import chisel3.util._

case class IPCPParams(
  ipEntries: Int = 64,
  ipTagBits: Int = 9,
  sigBits: Int = 7,              // CSPT has 2^sigBits entries
  rstEntries: Int = 8,
  regionBytes: Int = 2048,
  denseLines: Int = 24,          // 75% of a 32-line region
  degree: Int = 3,               // CS / CPLX degree (single core)
  gsDegree: Int = 6,             // GS degree (2 x degree)
  missWindow: Int = 256,         // MPKC measured every `missWindow` misses
  specNLMpkc: Int = 15,          // NL allowed while MPKC <= this
  crossPages: Boolean = false
) extends StudyPrefetcherParams {
  val name = "IPCP"
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D)
  val usesPC = true
  override val pcProxy = "folded 4 KiB page number replaces the IP (per-page stride/signature classes)"
  def build(g: PFGeometry) = new IPCPPrefetcher(this, g)

  def storageBits(g: PFGeometry): Int = {
    val ipE = 1 + ipTagBits + 2 + g.pageOffBits + (g.pageOffBits + 1) + 2 + sigBits + 2
    val csE = (g.pageOffBits + 1) + 2
    val regLines = regionBytes / g.blockBytes
    val rsE = 1 + (g.addrBits - log2Ceil(regionBytes)) + log2Ceil(regLines) + regLines + 6 + 2 + log2Ceil(rstEntries)
    ipEntries * ipE + (1 << sigBits) * csE + rstEntries * rsE + log2Ceil(missWindow) + 32 + 1
  }
}

class IPCPIPEntry(tagBits: Int, offBits: Int, sW: Int, sigBits: Int) extends Bundle {
  val valid      = Bool()
  val tag        = UInt(tagBits.W)
  val lastPage   = UInt(2.W)
  val lastOff    = UInt(offBits.W)
  val lastStride = SInt(sW.W)
  val conf       = UInt(2.W)
  val sig        = UInt(sigBits.W)
  val strValid   = Bool()
  val strDir     = Bool()       // 1 = positive
}

class IPCPCSPTEntry(sW: Int) extends Bundle {
  val delta = SInt(sW.W)
  val conf  = UInt(2.W)
}

class IPCPRSTEntry(regNumBits: Int, regOffBits: Int, regLines: Int, ageBits: Int) extends Bundle {
  val valid     = Bool()
  val region    = UInt(regNumBits.W)
  val lastOff   = UInt(regOffBits.W)
  val bits      = UInt(regLines.W)
  val posNeg    = SInt(6.W)
  val trained   = Bool()
  val tentative = Bool()
  val age       = UInt(ageBits.W)
}

class IPCPTrig(lineBits: Int, sW: Int, sigBits: Int) extends Bundle {
  val mode = UInt(2.W)
  val line = UInt(lineBits.W)
  val step = SInt(sW.W)
  val sig  = UInt(sigBits.W)
  val nl   = Bool()                // NL fallback allowed if nothing else is issued
}

class IPCPPrefetcher(p: IPCPParams, g: PFGeometry) extends StudyPrefetcher(g) {
  require(isPow2(p.ipEntries) && isPow2(p.rstEntries) && isPow2(p.regionBytes))
  require(p.regionBytes <= g.pageBytes && g.pageNumBits >= 2)
  val idxBits    = log2Ceil(p.ipEntries)
  val keyBits    = idxBits + p.ipTagBits
  val sW         = g.pageOffBits + 1                 // signed stride within a page (+-63)
  val regLines   = p.regionBytes / g.blockBytes
  val regOffBits = log2Ceil(regLines)
  val regNumBits = g.addrBits - log2Ceil(p.regionBytes)
  val ageBits    = log2Ceil(p.rstEntries)
  val degBits    = log2Ceil((p.degree max p.gsDegree) + 1)

  val NL = 0.U(2.W); val GS = 1.U(2.W); val CS = 2.U(2.W); val CPLX = 3.U(2.W)

  def updConf(hit: Bool, c: UInt): UInt =
    Mux(hit, Mux(c === 3.U, 3.U, c + 1.U), Mux(c === 0.U, 0.U, c - 1.U))
  /** 7-bit sign-magnitude stride folded into the signature: sig = (sig << 1) ^ sm(delta). */
  def updSig(sig: UInt, delta: SInt): UInt = {
    val neg = delta < 0.S
    val mag = Mux(neg, 0.S -& delta, delta).asUInt
    val sm  = Cat(neg, mag(g.pageOffBits - 1, 0))
    ((sig << 1) ^ sm)(p.sigBits - 1, 0)
  }
  def addLine(l: UInt, d: SInt): UInt = (l.zext + d).asUInt(g.lineBits - 1, 0)

  // ------------------------------------------------------------------ state
  val ipt   = RegInit(VecInit(Seq.fill(p.ipEntries)(0.U.asTypeOf(new IPCPIPEntry(p.ipTagBits, g.pageOffBits, sW, p.sigBits)))))
  val cspt  = RegInit(VecInit(Seq.fill(1 << p.sigBits)(0.U.asTypeOf(new IPCPCSPTEntry(sW)))))
  val rstInit = (0 until p.rstEntries).map { i =>
    val w = Wire(new IPCPRSTEntry(regNumBits, regOffBits, regLines, ageBits))
    w := 0.U.asTypeOf(w); w.age := i.U; w
  }
  val rst   = RegInit(VecInit(rstInit))

  // ------------------------------------------------------------------ MPKC throttle (spec_nl)
  val missCnt   = RegInit(0.U(log2Ceil(p.missWindow).W))
  val prevCycle = RegInit(0.U(32.W))
  val specNL    = RegInit(false.B)
  val nlCycles  = (p.missWindow * 1000 + p.specNLMpkc - 1) / p.specNLMpkc   // MPKC <= thr  <=>  elapsed >= this
  when (io.fill.valid && !io.fill.bits.prefetch) {
    missCnt := missCnt + 1.U
    when (missCnt === (p.missWindow - 1).U) {
      specNL := (now - prevCycle) >= nlCycles.U
      prevCycle := now
    }
  }

  // ------------------------------------------------------------------ access: train + classify
  val a   = io.access.bits
  val aV  = io.access.valid
  val proxy = PCProxy.region(a.addr, g.pageBytes, keyBits)
  val key = (if (g.hasPC) Mux(a.pcValid, a.pc >> 1, proxy) else proxy).pad(keyBits)
  val idx = key(idxBits - 1, 0)
  val tag = key(keyBits - 1, idxBits)

  val line     = a.line
  val curOff   = a.pageOff
  val curPage2 = a.page(1, 0)
  val e        = ipt(idx)
  val tagHit   = e.tag === tag

  val rawStride = curOff.zext -& e.lastOff.zext
  val adjStride = Mux(curPage2 =/= e.lastPage,
    Mux(rawStride < 0.S, rawStride +& (1 << g.pageOffBits).S, rawStride -& (1 << g.pageOffBits).S), rawStride)
  val stride    = adjStride(sW - 1, 0).asSInt
  val strideZero = rawStride === 0.S

  // CS
  val csConf   = updConf(stride === e.lastStride, e.conf)
  val csStride = Mux(csConf === 0.U, stride, e.lastStride)
  // CPLX (train the CSPT entry of the previous signature)
  val ce       = cspt(e.sig)
  val cpConf   = updConf(stride === ce.delta, ce.conf)
  val cpDelta  = Mux(cpConf === 0.U, stride, ce.delta)
  val newSig   = updSig(e.sig, stride)

  // RST (global stream detection), updated on every access
  val region  = a.addr >> log2Ceil(p.regionBytes)
  val rOff    = (a.addr >> g.offBits)(regOffBits - 1, 0)
  val rHitVec = VecInit(rst.map(r => r.valid && r.region === region))
  val rHit    = rHitVec.asUInt.orR
  val prevTr  = VecInit(rst.map(r => r.valid && r.trained && r.region === region - 1.U))
  val nextTr  = VecInit(rst.map(r => r.valid && r.trained && r.region === region + 1.U))
  val invVec  = VecInit(rst.map(!_.valid))
  val lruVec  = VecInit(rst.map(_.age === (p.rstEntries - 1).U))
  val victim  = Mux(invVec.asUInt.orR, PriorityEncoder(invVec), PriorityEncoder(lruVec))
  val rIdx    = Mux(rHit, OHToUInt(rHitVec), victim)
  val rOld    = rst(rIdx)
  val rNew    = Wire(chiselTypeOf(rOld))
  rNew := rOld
  rNew.valid := true.B
  rNew.lastOff := rOff
  when (rHit) {
    val nb  = rOld.bits | UIntToOH(rOff, regLines)
    val dir = Mux(rOff > rOld.lastOff, 1.S, Mux(rOff < rOld.lastOff, -1.S, 0.S))
    val pn  = rOld.posNeg +& dir
    rNew.bits := nb
    rNew.posNeg := Mux(pn > 31.S, 31.S, Mux(pn < -32.S, -32.S, pn))(5, 0).asSInt
    rNew.trained := rOld.trained || PopCount(nb) >= p.denseLines.U
  } .otherwise {
    val pIdx = PriorityEncoder(prevTr); val nIdx = PriorityEncoder(nextTr)
    rNew.region := region
    rNew.bits := UIntToOH(rOff, regLines)
    rNew.trained := false.B
    rNew.tentative := prevTr.asUInt.orR || nextTr.asUInt.orR
    rNew.posNeg := Mux(prevTr.asUInt.orR, rst(pIdx).posNeg, Mux(nextTr.asUInt.orR, rst(nIdx).posNeg, 0.S))
  }
  val gsValid = rNew.trained || rNew.tentative
  val gsDir   = rNew.posNeg >= 0.S
  when (aV) {
    val oldAge = rOld.age
    for (i <- 0 until p.rstEntries) {
      when (i.U === rIdx) {
        rst(i) := rNew
        rst(i).age := 0.U
      } .elsewhen (rst(i).age < oldAge) { rst(i).age := rst(i).age + 1.U }
    }
  }

  // IP table update
  when (aV) {
    when (!tagHit) {
      when (!e.valid) {
        val n = Wire(chiselTypeOf(e))
        n := 0.U.asTypeOf(n)
        n.valid := true.B; n.tag := tag; n.lastPage := curPage2; n.lastOff := curOff
        ipt(idx) := n
      } .otherwise { ipt(idx).valid := false.B }
    } .otherwise {
      ipt(idx).valid := true.B
      when (!strideZero) {
        ipt(idx).conf := csConf
        ipt(idx).lastStride := csStride
        ipt(idx).sig := newSig
        ipt(idx).strValid := gsValid
        ipt(idx).strDir := gsDir
        ipt(idx).lastOff := curOff
        ipt(idx).lastPage := curPage2
        cspt(e.sig).conf := cpConf
        cspt(e.sig).delta := cpDelta
      }
    }
  }

  // Trigger for the issue FSM
  val trig = Wire(Valid(new IPCPTrig(g.lineBits, sW, p.sigBits)))
  trig.valid := aV && (!tagHit || !strideZero)
  trig.bits.line := line
  trig.bits.sig := newSig
  trig.bits.nl := specNL
  trig.bits.step := csStride
  trig.bits.mode := CPLX
  when (!tagHit) {
    trig.bits.mode := NL
  } .elsewhen (gsValid) {
    trig.bits.mode := GS
    trig.bits.step := Mux(gsDir, 1.S(sW.W), -1.S(sW.W))
  } .elsewhen (csConf > 1.U && csStride =/= 0.S) {
    trig.bits.mode := CS
  }

  // ------------------------------------------------------------------ issue FSM
  val out = Module(new PFOutput(g))
  val act    = RegInit(false.B)
  val cur    = Reg(new IPCPTrig(g.lineBits, sW, p.sigBits))
  val pf     = Reg(UInt(g.lineBits.W))
  val k      = Reg(UInt(degBits.W))
  val issued = Reg(Bool())
  val pend   = RegInit(false.B)
  val pendT  = Reg(new IPCPTrig(g.lineBits, sW, p.sigBits))

  val deg    = Mux(cur.mode === GS, p.gsDegree.U, p.degree.U)
  val ce2    = cspt(cur.sig)
  val step   = Mux(cur.mode === CPLX, ce2.delta, cur.step)
  val nxt    = addLine(pf, step)
  val nlLine = cur.line + 1.U
  def samePage(l: UInt): Bool = if (p.crossPages) true.B else (l >> g.pageOffBits) === (cur.line >> g.pageOffBits)
  val isNL   = cur.mode === NL
  val stop   = k === deg || !samePage(nxt) || step === 0.S
  val emit   = Mux(isNL, samePage(nlLine), !stop && (cur.mode =/= CPLX || ce2.conf > 0.U))

  out.io.in.valid := act && emit
  out.io.in.bits.addr := Cat(Mux(isNL, nlLine, nxt), 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := act
  out.io.base.bits := Cat(cur.line, 0.U(g.offBits.W))
  io.req <> out.io.out

  when (act) {
    when (isNL) {
      when (!emit || out.io.in.ready) { act := false.B }
    } .elsewhen (stop) {
      when (!issued && cur.nl) { cur.mode := NL } .otherwise { act := false.B }
    } .elsewhen (!emit || out.io.in.ready) {
      pf := nxt
      k := k + 1.U
      when (cur.mode === CPLX) { cur.sig := updSig(cur.sig, ce2.delta) }
      when (emit) { issued := true.B }
    }
  } .elsewhen (pend) {
    act := true.B
    cur := pendT
    pf := pendT.line
    k := 0.U
    issued := false.B
    pend := false.B
  }
  when (trig.valid) {
    pend := true.B
    pendT := trig.bits
  }
}
