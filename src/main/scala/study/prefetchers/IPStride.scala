// IP-stride: per-instruction constant-stride prefetcher, L1D.
//
// Citation: T.-F. Chen and J.-L. Baer, "Effective Hardware-Based Data Prefetching for
//   High-Performance Processors", IEEE Transactions on Computers 44(5), 1995 (reference
//   prediction table). Ported from the ChampSim reference implementation
//   (prefetcher/ip_stride/ip_stride.{h,cc}, new ChampSim API); cross-checked against the uMAMA
//   DPC-4 copy (submissions/uMAMA/umama/ip_stride2.h, identical apart from a Bloom filter that is
//   not part of IP-stride).
//
// Mechanism (ChampSim):
//   Tracker table, 256 sets x 4 ways, LRU, indexed and tagged by the IP. Each entry holds the last
//   line address and the last stride of its IP. On every demand access:
//     hit:  stride = line - lastLine; if stride != 0 and stride == lastStride, start a lookahead
//           (line + stride, + 2*stride, + 3*stride; degree 3). The entry is then overwritten with
//           (line, stride) -- including stride 0 when the same line is touched twice in a row.
//     miss: allocate the LRU way with (line, stride 0).
//   One active lookahead, issued one prefetch per cycle; it stops at the degree or at the first
//   prefetch that leaves the 4 KiB page (unless the cache prefetches virtually).
//   There is no confidence counter: two consecutive equal strides trigger.
//
// Family neighbour: IPCP.scala (IP-stride -> IPCP). IPCP's CS class is an IP-stride with a 2-bit
// confidence. Identical to IPCP.scala:
//   - IP key: PC >> 1 (RISC-V PCs are 2-byte aligned); index = low key bits, tag = next 9 bits
//     (IPCP: index PC[6:1], tag PC[15:7]; here with 256 sets index PC[8:1], tag PC[17:9]).
//   - PC proxy without a PC (L2/LLC, or !pcValid at L1D): the folded 4 KiB page number
//     (PCProxy.region), so each page acts as its own "IP".
//   - Stride representation: last line offset in the page (6 b) + 2 low page-number bits; stride is
//     the 7-bit signed line-offset difference with IPCP's page-boundary correction (+/-64 when
//     the 2 page bits differ). Since prefetches stop at the page boundary, strides >= 64 lines
//     can never issue anything in either design, so this is equivalent to ChampSim's full-width
//     line addresses except for aliasing of very large strides (see deviation 3).
//   - Issue FSM: one candidate per cycle into PFOutput, a one-entry pending-trigger slot that
//     newer triggers overwrite (see deviation 4 for the idle shortcut), stop at `degree` or at the page boundary (crossPages = false),
//     PFOutput.base = triggering line.
//   - Degree 3 (= IPCP CS single-core degree).
// Differences from IPCP.scala (= the published differences, what the IP-stride -> IPCP step measures):
//   - No confidence counter: trigger on 2 equal consecutive strides (IPCP CS: conf > 1, i.e. 3).
//   - Stride 0 (same line again) overwrites lastStride with 0 (ChampSim); IPCP skips the update.
//     So an IP walking a line with sub-line strides never trains here (ChampSim behaviour).
//   - Table: 256 x 4-way LRU (1024 IPs) vs IPCP's 64-entry direct-mapped table with valid-bit
//     hysteresis. `IPStrideParams.ipcpTable` gives IPCP's organisation (64 x 1, hysteresis) to
//     isolate the table-size effect.
//   - No CPLX / GS / RST / NL fallback / MPKC throttle / per-class degrees.
//   - The zero-stride test uses the page-corrected stride (IPCP.scala tests the raw offset
//     difference, which also treats a +/-4 KiB stride as zero).
//
// Structure sizes (defaults: 256 x 4, tag 9, 64 B lines, 4 KiB pages):
//   tracker entry: valid1 + tag9 + lastPage2 + lastOff6 + stride7 + lru2 = 27 b
//   tracker:   1024 x 27                                                  = 27648 b (SyncReadMem)
//   per-set "initialised" bits (replaces a reset sweep of the SRAM)        =   256 b
//   pipeline / bypass row / issue FSM / pending trigger                    ~   300 b
//   Total ~28.2 Kib = ~3.5 KiB (`IPStrideParams.storageBits(g)`); ipcpTable preset ~0.3 KiB.
//   (ChampSim stores a full IP tag, a full line address and a full stride: ~1024 x 166 b ~ 21 KiB.)
//
// PC usage: the IP indexes/tags the tracker (usesPC = true). At L2/LLC the folded page number
//   replaces it (same proxy as IPCP): IP-stride becomes a per-page stride detector.
//
// Deviations from the original (ChampSim):
//   1. Tracker is a SyncReadMem with a 2-stage read / modify-write pipeline: the trigger leaves one
//      cycle after the access. A one-row bypass forwards the previous cycle's write, so back-to-back
//      accesses to the same set see up-to-date state. Validity of a never-written set comes from a
//      per-set flop instead of an SRAM reset.
//   2. Tag: 9 bits of the PC above the index (IPCP's width) instead of the full IP; aliasing IPs
//      share an entry.
//   3. Addresses / strides: page offset + 2 page bits + 7-bit stride (IPCP's encoding) instead of full
//      line addresses. Differs from ChampSim only for strides of >= 64 lines (which never issue with
//      crossPages = false, but could alias to a small in-page stride, e.g. 64 pages + 3 lines -> 3).
//   4. Lookahead: a new trigger waits in a one-entry pending slot until the running lookahead ends
//      (IPCP.scala's FSM); ChampSim replaces the active lookahead immediately. An idle FSM takes a
//      trigger directly (IPCP.scala always goes through the slot), which cancels the extra SRAM
//      cycle: access -> first prefetch candidate is 2 cycles in both ports.
//   5. ChampSim chooses the fill level from MSHR occupancy (< 50% -> this level, else the next
//      level); here every prefetch fills this level. A full output queue stalls the FSM (ChampSim
//      retries a failed prefetch_line next cycle, same effect).
//   6. Page crossing: stops at the 4 KiB page boundary (ChampSim L1D default virtual_prefetch =
//      false). crossPages = true lets it continue on the Rocket (virtual) L1D; PFOutput still drops
//      crossings when !g.virtual.

package barf.study

import chisel3._
import chisel3.util._

case class IPStrideParams(
  sets: Int = 256,
  ways: Int = 4,
  tagBits: Int = 9,
  degree: Int = 3,
  hysteresis: Boolean = false,      // IPCP-style replacement: a valid victim is first invalidated
  skipZeroStride: Boolean = false,  // IPCP-style: a repeated line does not update the entry
  crossPages: Boolean = false
) extends StudyPrefetcherParams {
  val name = "IPStride"
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D)
  val usesPC = true
  override val pcProxy = "folded 4 KiB page number replaces the IP (per-page stride detector)"
  def build(g: PFGeometry) = new IPStridePrefetcher(this, g)

  def lruBits: Int = log2Ceil(ways) max 1
  def entryBits(g: PFGeometry): Int = 1 + tagBits + 2 + g.pageOffBits + (g.pageOffBits + 1) + lruBits
  def storageBits(g: PFGeometry): Int = {
    val tracker = sets * ways * entryBits(g)
    val pipe = 1 + log2Ceil(sets) + tagBits + 2 + g.pageOffBits + g.lineBits      // s1 registers
    val byp  = 1 + log2Ceil(sets) + ways * entryBits(g)
    val trig = g.lineBits + g.pageOffBits + 1
    val fsm  = 1 + trig + g.lineBits + log2Ceil(degree + 1) + 1 + trig            // act, cur, pf, k, pend, pendT
    tracker + sets + pipe + byp + fsm
  }
}
object IPStrideParams {
  /** IPCP's IP-table organisation (64 entries, direct mapped, valid-bit hysteresis). */
  def ipcpTable: IPStrideParams = IPStrideParams(sets = 64, ways = 1, hysteresis = true)
}

class IPStrideEntry(tagBits: Int, offBits: Int, sW: Int, lruBits: Int) extends Bundle {
  val valid      = Bool()
  val tag        = UInt(tagBits.W)
  val lastPage   = UInt(2.W)
  val lastOff    = UInt(offBits.W)
  val lastStride = SInt(sW.W)
  val lru        = UInt(lruBits.W)   // 0 = most recently used
}

class IPStrideTrig(lineBits: Int, sW: Int) extends Bundle {
  val line = UInt(lineBits.W)
  val step = SInt(sW.W)
}

class IPStridePrefetcher(p: IPStrideParams, g: PFGeometry) extends StudyPrefetcher(g) {
  require(isPow2(p.sets) && isPow2(p.ways) && p.degree >= 1 && g.pageNumBits >= 2)
  val idxBits = log2Ceil(p.sets)
  val keyBits = idxBits + p.tagBits
  val sW      = g.pageOffBits + 1                 // signed stride within a page (+-63, -64)
  def newEntry = new IPStrideEntry(p.tagBits, g.pageOffBits, sW, p.lruBits)
  def addLine(l: UInt, d: SInt): UInt = (l.zext + d).asUInt(g.lineBits - 1, 0)

  // ------------------------------------------------------------------ s0: index + read
  val a   = io.access.bits
  val proxy = PCProxy.region(a.addr, g.pageBytes, keyBits)
  val key = (if (g.hasPC) Mux(a.pcValid, a.pc >> 1, proxy) else proxy).pad(keyBits)
  val idx0 = key(idxBits - 1, 0)

  val mem   = new WayMem(p.sets, p.ways, newEntry)
  val rdRow = mem.read(idx0, io.access.valid)
  val setInit = RegInit(VecInit(Seq.fill(p.sets)(false.B)))

  // ------------------------------------------------------------------ s1: compare, train, write back
  val v1    = RegNext(io.access.valid, false.B)
  val idx1  = RegNext(idx0)
  val tag1  = RegNext(key(keyBits - 1, idxBits))
  val off1  = RegNext(a.pageOff)
  val page1 = RegNext(a.page(1, 0))
  val line1 = RegNext(a.line)
  val init1 = RegNext(setInit(idx0))

  val bypV   = RegInit(false.B)
  val bypIdx = Reg(UInt(idxBits.W))
  val bypRow = Reg(Vec(p.ways, newEntry))

  val freshRow = VecInit((0 until p.ways).map { w =>
    val e = Wire(newEntry); e := 0.U.asTypeOf(e); e.lru := w.U; e
  })
  val row = Mux(bypV && bypIdx === idx1, bypRow, Mux(init1, rdRow, freshRow))

  val hitVec = VecInit(row.map(e => e.valid && e.tag === tag1))
  val hit    = hitVec.asUInt.orR
  val invVec = VecInit(row.map(!_.valid))
  val lruVec = VecInit(row.map(_.lru === (p.ways - 1).U))
  val victim = Mux(invVec.asUInt.orR, PriorityEncoder(invVec), PriorityEncoder(lruVec))
  val way    = Mux(hit, OHToUInt(hitVec), victim)
  val e      = row(way)

  val rawStride = off1.zext -& e.lastOff.zext
  val adjStride = Mux(page1 =/= e.lastPage,
    Mux(rawStride < 0.S, rawStride +& (1 << g.pageOffBits).S, rawStride -& (1 << g.pageOffBits).S), rawStride)
  val stride     = adjStride(sW - 1, 0).asSInt
  val strideZero = stride === 0.S

  val upd = Wire(newEntry)
  upd := e
  upd.valid := true.B
  upd.tag := tag1
  upd.lastPage := page1
  upd.lastOff := off1
  upd.lastStride := Mux(hit, stride, 0.S)
  val evictOnly = (!hit && e.valid && p.hysteresis.B)       // IPCP hysteresis: invalidate, do not allocate
  val keep      = (hit && strideZero && p.skipZeroStride.B) // IPCP: repeated line leaves the entry alone
  when (evictOnly) { upd := e; upd.valid := false.B }
  when (keep) { upd := e }

  val newRow = Wire(Vec(p.ways, newEntry))
  for (w <- 0 until p.ways) {
    newRow(w) := row(w)
    when (w.U === way) {
      newRow(w) := upd
      newRow(w).lru := 0.U
    } .elsewhen (row(w).lru < e.lru) { newRow(w).lru := row(w).lru + 1.U }
  }
  when (v1) {
    mem.write(idx1, newRow, Seq.fill(p.ways)(true.B))
    setInit(idx1) := true.B
  }
  bypV := v1
  bypIdx := idx1
  bypRow := newRow

  val trig = Wire(Valid(new IPStrideTrig(g.lineBits, sW)))
  trig.valid := v1 && hit && !strideZero && stride === e.lastStride
  trig.bits.line := line1
  trig.bits.step := stride

  // ------------------------------------------------------------------ issue FSM (as IPCP.scala's CS path)
  val out = Module(new PFOutput(g))
  val act   = RegInit(false.B)
  val cur   = Reg(new IPStrideTrig(g.lineBits, sW))
  val pf    = Reg(UInt(g.lineBits.W))
  val k     = Reg(UInt(log2Ceil(p.degree + 1).W))
  val pend  = RegInit(false.B)
  val pendT = Reg(new IPStrideTrig(g.lineBits, sW))

  val nxt = addLine(pf, cur.step)
  def samePage(l: UInt): Bool = if (p.crossPages) true.B else (l >> g.pageOffBits) === (cur.line >> g.pageOffBits)
  val stop = k === p.degree.U || !samePage(nxt) || cur.step === 0.S

  out.io.in.valid := act && !stop
  out.io.in.bits.addr := Cat(nxt, 0.U(g.offBits.W))
  out.io.in.bits.write := false.B
  out.io.base.valid := act
  out.io.base.bits := Cat(cur.line, 0.U(g.offBits.W))
  io.req <> out.io.out

  when (act) {
    when (stop) { act := false.B }
      .elsewhen (out.io.in.ready) { pf := nxt; k := k + 1.U }
  } .elsewhen (pend || trig.valid) {
    // idle: start the newest trigger directly (saves the cycle the SRAM stage adds vs IPCP.scala)
    val t = Mux(trig.valid, trig.bits, pendT)
    act := true.B
    cur := t
    pf := t.line
    k := 0.U
    pend := false.B
  }
  when (act && trig.valid) {
    pend := true.B
    pendT := trig.bits
  }
}
