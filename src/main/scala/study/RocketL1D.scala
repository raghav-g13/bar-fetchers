// Rocket L1D attachment for study prefetchers.
//
// Wraps the HellaCache (like barf.HellaCachePrefetchWrapper) and additionally provides:
//   - the PC of each core load/store (rocket.HasCorePCHint, driven by RocketTile)
//   - fill events with latency, by watching the D$'s own TileLink Acquire -> Grant
// Addresses are virtual: training uses the request VA, prefetches are issued as VA prefetch
// commands (M_PFR / M_PFW) through the cache's CPU port and translated by the DTLB.
// Fills are reported with the VA of the access that missed (a small PA->VA table bridges them).

package barf.study

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.{Parameters}
import org.chipsalliance.diplomacy.lazymodule._
import freechips.rocketchip.rocket._
import freechips.rocketchip.rocket.constants.MemoryOpConstants
import freechips.rocketchip.tile.BaseTile
import freechips.rocketchip.tilelink._
import freechips.rocketchip.util._
import freechips.rocketchip.diplomacy.TransferSizes

object StudyHellaCacheWrapperFactory {
  def apply(tileIds: Option[Seq[Int]], params: StudyPrefetcherParams,
            base: BaseTile => Parameters => HellaCache) = (tile: BaseTile) => (p: Parameters) => {
    if (tileIds.forall(_.contains(tile.tileId))) new StudyHellaCachePrefetchWrapper(tile.tileId, params, base(tile))(p)
    else base(tile)(p)
  }
}

class StudyHellaCachePrefetchWrapper(tileId: Int, params: StudyPrefetcherParams, inner: Parameters => HellaCache)
    (implicit p: Parameters) extends HellaCache(tileId)(p) {
  val cache = LazyModule(inner(p))
  override val node = cache.node
  override val hartIdSinkNodeOpt = cache.hartIdSinkNodeOpt
  override val mmioAddressPrefixSinkNodeOpt = cache.mmioAddressPrefixSinkNodeOpt
  override lazy val module = new StudyHellaCachePrefetchWrapperModule(params, this)
}

class StudyHellaCachePrefetchWrapperModule(pp: StudyPrefetcherParams, outer: StudyHellaCachePrefetchWrapper)
    extends HellaCacheModule(outer) with MemoryOpConstants with HasCorePCHint {
  val corePC = IO(Input(Valid(UInt(vaddrBitsExtended.W))))

  outer.cache.module.io <> io
  val cache = outer.cache.module
  require(outer.cache.tileParams.dcache.get.nMSHRs > 0, "study L1D prefetchers need a non-blocking L1D (nMSHRs > 0)")

  val g = PFGeometry(PFLevel.L1D, addrBits = vaddrBitsExtended, pcBits = vaddrBitsExtended, virtual = true,
                     blockBytes = cacheBlockBytes)
  val pf = Module(pp.instantiate(g))
  val cycle = RegInit(0.U(32.W))
  cycle := cycle + 1.U

  // ---------------------------------------------------------------- core prefetch instructions
  // Software prefetches from the core are acknowledged and dropped, as in barf's wrapper.
  val core_prefetch = io.cpu.req.valid && isPrefetch(io.cpu.req.bits.cmd)
  when (core_prefetch) { cache.io.cpu.req.valid := false.B }
  when (ShiftRegister(core_prefetch, 2)) {
    io.cpu.resp.valid := true.B
    io.cpu.s2_nack := false.B
    val req = ShiftRegister(io.cpu.req.bits, 2)
    val resp = io.cpu.resp.bits
    resp.addr := req.addr
    resp.tag := req.tag
    resp.cmd := req.cmd
    resp.size := req.size
    resp.signed := req.signed
    resp.dprv := req.dprv
    resp.data := req.data
    resp.mask := req.mask
    resp.replay := false.B
    resp.has_data := false.B
    resp.data_word_bypass := false.B
    resp.data_raw := false.B
    resp.store_data := false.B
  }
  when (cache.io.cpu.resp.valid && isPrefetch(cache.io.cpu.resp.bits.cmd)) { io.cpu.resp.valid := false.B }

  // ---------------------------------------------------------------- training stream (s2)
  val cpu_fire = io.cpu.req.fire && !core_prefetch
  val s1_valid = RegNext(cpu_fire && !io.cpu.req.bits.phys, false.B)   // ignore PTW (physical) requests
  val s1_req = RegEnable(io.cpu.req.bits, io.cpu.req.fire)
  val s1_pc = RegEnable(corePC.bits, io.cpu.req.fire)
  val s1_pcv = RegEnable(corePC.valid, io.cpu.req.fire)
  val s2_valid = RegNext(s1_valid && !io.cpu.s1_kill, false.B)
  val s2_req = RegEnable(s1_req, s1_valid)
  val s2_pc = RegEnable(s1_pc, s1_valid)
  val s2_pcv = RegEnable(s1_pcv, s1_valid)
  val s2_train = s2_valid && !io.cpu.s2_nack && !io.cpu.s2_kill && !io.cpu.s2_xcpt.asUInt.orR &&
                 (isRead(s2_req.cmd) || isWrite(s2_req.cmd))

  pf.io.access.valid := s2_train
  pf.io.access.bits.addr := s2_req.addr
  pf.io.access.bits.pc := s2_pc
  pf.io.access.bits.pcValid := s2_pcv
  pf.io.access.bits.write := isWrite(s2_req.cmd)

  // Prefetch requests carry no PC; tag each one with the PC of the most recent training access
  // (normally its trigger), so fills of prefetches that demands merged into train under a real IP.
  val lastTrainPC = RegEnable(s2_pc, s2_train)
  val lastTrainPCv = RegEnable(s2_pcv, false.B, s2_train)

  // Fill events: map the D$'s Acquire/Grant traffic back to the VA training stream
  // The TileLink port belongs to the inner cache module; read the signals we need with taps.
  val (tlInner, tlEdge) = outer.cache.node.out(0)
  object tl {
    import chisel3.util.experimental.BoringUtils.tapAndRead
    val a = Wire(Decoupled(new TLBundleA(tlEdge.bundle)))
    a := DontCare
    a.valid := tapAndRead(tlInner.a.valid); a.ready := tapAndRead(tlInner.a.ready)
    a.bits.opcode := tapAndRead(tlInner.a.bits.opcode)
    a.bits.address := tapAndRead(tlInner.a.bits.address)
    a.bits.source := tapAndRead(tlInner.a.bits.source)
    val d = Wire(Decoupled(new TLBundleD(tlEdge.bundle)))
    d := DontCare
    d.valid := tapAndRead(tlInner.d.valid); d.ready := tapAndRead(tlInner.d.ready)
    d.bits.opcode := tapAndRead(tlInner.d.bits.opcode)
    d.bits.size := tapAndRead(tlInner.d.bits.size)
    d.bits.source := tapAndRead(tlInner.d.bits.source)
  }
  val pLineBits = paddrBits - log2Ceil(cacheBlockBytes)
  val ft = Module(new FillTracker(g, pLineBits, tlEdge.client.endSourceId))
  ft.io.record.valid := false.B
  ft.io.record.bits := DontCare
  def recordRecent(paddr: UInt, vaddr: UInt, pc: UInt, pcv: Bool, isPf: Bool): Unit = {
    ft.io.record.valid := true.B
    ft.io.record.bits.pline := paddr >> log2Ceil(cacheBlockBytes)
    ft.io.record.bits.line := vaddr >> log2Ceil(cacheBlockBytes)
    ft.io.record.bits.pc := pc
    ft.io.record.bits.pcValid := pcv
    ft.io.record.bits.prefetch := isPf
  }
  ft.io.acquire.valid := tl.a.fire && tl.a.bits.opcode.isOneOf(TLMessages.AcquireBlock, TLMessages.AcquirePerm)
  ft.io.acquire.bits.pline := tl.a.bits.address >> log2Ceil(cacheBlockBytes)
  ft.io.acquire.bits.source := tl.a.bits.source
  ft.io.grant.valid := tl.d.fire && tlEdge.first(tl.d) && tl.d.bits.opcode.isOneOf(TLMessages.Grant, TLMessages.GrantData)
  ft.io.grant.bits.source := tl.d.bits.source
  pf.io.fill := ft.io.fill

  // ---------------------------------------------------------------- prefetch issue
  val req = Queue(pf.io.req, 2)
  val in_flight = RegInit(false.B)
  req.ready := false.B
  when (!io.cpu.req.valid) {
    cache.io.cpu.req.valid := req.valid && !in_flight
    cache.io.cpu.req.bits := DontCare
    cache.io.cpu.req.bits.addr := req.bits.addr
    cache.io.cpu.req.bits.tag := 0.U
    cache.io.cpu.req.bits.cmd := Mux(req.bits.write, M_PFW, M_PFR)
    cache.io.cpu.req.bits.size := 0.U
    cache.io.cpu.req.bits.signed := false.B
    cache.io.cpu.req.bits.phys := false.B
    cache.io.cpu.req.bits.no_alloc := false.B
    cache.io.cpu.req.bits.no_xcpt := false.B
    cache.io.cpu.req.bits.no_resp := false.B
    when (cache.io.cpu.req.fire) { in_flight := true.B }
  }
  val prefetch_fire = cache.io.cpu.req.fire && isPrefetch(cache.io.cpu.req.bits.cmd) && !core_prefetch
  val pf_s1 = RegNext(prefetch_fire, false.B)
  val pf_s2 = RegNext(pf_s1, false.B)
  val pf_vaddr_s2 = ShiftRegister(req.bits.addr, 2)
  when (pf_s1) { cache.io.cpu.s1_kill := false.B }
  when (pf_s2) {
    // HellaCache ignores the DTLB prefetchable bit, so re-check legality and kill in s2
    val paddr = cache.io.cpu.s2_paddr
    val legal = cache.edge.manager.findSafe(paddr).reduce(_ || _)
    val prefetchable = cache.edge.manager.fastProperty(paddr, _.supportsAcquireT, (b: TransferSizes) => (!b.none).B)
    cache.io.cpu.s2_kill := !legal || !prefetchable
    req.ready := !cache.io.cpu.s2_nack
    in_flight := false.B
    when (!cache.io.cpu.s2_nack && legal && prefetchable) {
      recordRecent(paddr, pf_vaddr_s2, lastTrainPC, lastTrainPCv, true.B)
    }
  }
  when (ShiftRegister(!io.cpu.req.valid, 2)) { io.cpu.s2_nack := false.B }

  // demand accesses go into the recent table too (prefetch issue has priority on the same cycle)
  when (s2_train && !pf_s2) {
    recordRecent(cache.io.cpu.s2_paddr, s2_req.addr, s2_pc, s2_pcv, false.B)
  }
}
