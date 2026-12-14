// TileLink attachment for study prefetchers (L2 and LLC).
//
// A StudyTLPrefetcher sits on a master port and watches the requests that cross it:
//   - at a tile's master port it sees L1 misses and its Hints land in the next cache: the
//     cluster L2 (clustered configs) or the system cache (flat configs). This is the "L2" slot.
//   - at a cluster's master port it sees cluster-L2 misses and its Hints land in the system
//     LLC. This is the "LLC" slot.
// Addresses are physical and no PC is available, so PC-based designs run with a proxy.
//
// Source-ID handling (extra IDs per client for in-flight prefetch Hints) follows
// barf.TLPrefetcher.

package barf.study

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.{Field, Parameters}
import org.chipsalliance.diplomacy.lazymodule._
import freechips.rocketchip.diplomacy.{AddressSet, TransferSizes}
import freechips.rocketchip.tilelink._
import freechips.rocketchip.subsystem._
import freechips.rocketchip.util._

case class StudyTLPrefetcherParams(
  level: PFLevel,
  /** Picks a prefetcher per client, by the client's TileLink name. None = no prefetcher. */
  select: String => Option[StudyPrefetcherParams] = _ => None,
  prefetchIds: Int = 8
)

case object StudyTilePortPrefetcherKey extends Field[StudyTLPrefetcherParams](StudyTLPrefetcherParams(PFLevel.L2))
case object StudyClusterPortPrefetcherKey extends Field[StudyTLPrefetcherParams](StudyTLPrefetcherParams(PFLevel.LLC))

class StudyTLPrefetcher(params: StudyTLPrefetcherParams)(implicit p: Parameters) extends LazyModule {
  def mapInputIds(masters: Seq[TLMasterParameters]) = TLXbar.assignRanges(masters.map(_.sourceId.size + params.prefetchIds))

  val node = TLAdapterNode(
    clientFn = { cp => cp.v1copy(clients = (mapInputIds(cp.clients) zip cp.clients).map { case (range, c) => c.v1copy(sourceId = range) }) },
    managerFn = { mp => mp }
  )

  def trim(id: UInt, size: Int): UInt = if (size <= 1) 0.U else id(log2Ceil(size) - 1, 0)

  lazy val module = new LazyModuleImp(this) {
    (node.in zip node.out) foreach { case ((in, edgeIn), (out, edgeOut)) =>
      val clients = edgeIn.master.clients
      val nClients = clients.size
      val outIdMap = edgeOut.master.clients.map(_.sourceId)
      val inIdMap = clients.map(_.sourceId)
      val blockBytes = p(CacheBlockBytes)
      val offBits = log2Ceil(blockBytes)
      val g = PFGeometry(params.level, addrBits = edgeIn.bundle.addressBits, pcBits = 0, virtual = false,
                         blockBytes = blockBytes)
      val cycle = RegInit(0.U(32.W))
      cycle := cycle + 1.U

      def inIdAdjuster(source: UInt) = Mux1H((inIdMap zip outIdMap).map { case (i, o) =>
        i.contains(source) -> (o.start.U | (source - i.start.U)) })
      def outIdAdjuster(source: UInt) = Mux1H((inIdMap zip outIdMap).map { case (i, o) =>
        o.contains(source) -> (trim(source - o.start.U, i.size) + i.start.U) })
      def outIdIsPrefetch(source: UInt) = (inIdMap zip outIdMap).map { case (i, o) =>
        source >= (o.start + i.size).U && source < o.end.U }.reduce(_ || _)
      def outIdToPrefetchId(source: UInt) = Mux1H((inIdMap zip outIdMap).map { case (i, o) =>
        o.contains(source) -> trim(source - (o.start + i.size).U, params.prefetchIds) })
      def prefetchIdToOutId(id: UInt, client: UInt) = Mux1H((inIdMap zip outIdMap).zipWithIndex.map { case ((i, o), c) =>
        (c.U === client) -> ((o.start + i.size).U +& id) })
      def inIdToClient(source: UInt) = Mux1H(inIdMap.zipWithIndex.map { case (i, c) => i.contains(source) -> c.U })
      def outIdToClient(source: UInt) = Mux1H(outIdMap.zipWithIndex.map { case (o, c) => o.contains(source) -> c.U })

      val selected = clients.map { c => params.select(c.name) }
      val prefetchers = (clients zip selected).map { case (c, sel) =>
        val pp = sel.getOrElse(NoStudyPrefetcherParams())
        println(s"[barf.study] ${params.level.name} prefetcher for ${c.name}: ${pp.name}")
        Module(pp.instantiate(g))
      }

      // ------------------------------------------------------------ pass-through + id remap
      out <> in
      out.a.bits.source := inIdAdjuster(in.a.bits.source)
      in.b.bits.source := outIdAdjuster(out.b.bits.source)
      out.c.bits.source := inIdAdjuster(in.c.bits.source)
      val d_is_prefetch = out.d.bits.opcode === TLMessages.HintAck && outIdIsPrefetch(out.d.bits.source)
      in.d.valid := out.d.valid && !d_is_prefetch
      when (d_is_prefetch) { out.d.ready := true.B }
      in.d.bits.source := outIdAdjuster(out.d.bits.source)

      // ------------------------------------------------------------ training stream
      val a_first = edgeIn.first(in.a)
      val a_cacheable = edgeIn.manager.supportsAcquireBFast(in.a.bits.address, offBits.U)
      val a_demand = in.a.bits.opcode.isOneOf(TLMessages.AcquireBlock, TLMessages.AcquirePerm, TLMessages.Get,
                                               TLMessages.PutFullData, TLMessages.PutPartialData)
      val a_acq = in.a.bits.opcode.isOneOf(TLMessages.AcquireBlock, TLMessages.AcquirePerm)
      val a_toT = in.a.bits.param.isOneOf(TLPermissions.NtoT, TLPermissions.BtoT)
      val a_client = inIdToClient(in.a.bits.source)
      prefetchers.zipWithIndex.foreach { case (pf, i) =>
        pf.io.access.valid := in.a.fire && a_first && a_cacheable && a_demand && a_client === i.U
        pf.io.access.bits.addr := in.a.bits.address
        pf.io.access.bits.pc := 0.U
        pf.io.access.bits.pcValid := false.B
        pf.io.access.bits.write := edgeIn.hasData(in.a.bits) || (a_acq && a_toT)
      }

      // ------------------------------------------------------------ fill / latency tracking
      // Demand requests are tracked by (remapped) out-source; prefetch Hints by prefetch slot.
      val nOut = edgeOut.master.endSourceId
      val trackLine = Reg(Vec(nOut, UInt(g.lineBits.W)))
      val trackStart = Reg(Vec(nOut, UInt(32.W)))
      val trackValid = RegInit(VecInit(Seq.fill(nOut)(false.B)))
      when (out.a.fire && edgeOut.first(out.a)) {
        trackLine(out.a.bits.source) := out.a.bits.address >> offBits
        trackStart(out.a.bits.source) := cycle
        trackValid(out.a.bits.source) := out.a.bits.opcode.isOneOf(TLMessages.AcquireBlock, TLMessages.AcquirePerm,
                                                                   TLMessages.Get, TLMessages.Hint)
      }
      val d_fill = out.d.fire && edgeOut.first(out.d) &&
        out.d.bits.opcode.isOneOf(TLMessages.Grant, TLMessages.GrantData, TLMessages.AccessAckData, TLMessages.HintAck)
      val d_src = out.d.bits.source
      val lat = cycle - trackStart(d_src)
      val d_client = outIdToClient(d_src)
      prefetchers.zipWithIndex.foreach { case (pf, i) =>
        pf.io.fill.valid := d_fill && trackValid(d_src) && d_client === i.U
        pf.io.fill.bits.addr := trackLine(d_src) << offBits
        pf.io.fill.bits.pc := 0.U
        pf.io.fill.bits.pcValid := false.B
        pf.io.fill.bits.latency := Mux(lat > 0xffff.U, 0xffff.U, lat(15, 0))
        pf.io.fill.bits.prefetch := d_is_prefetch
      }
      when (d_fill) { trackValid(d_src) := false.B }

      // ------------------------------------------------------------ prefetch issue
      val tracker = RegInit(0.U(params.prefetchIds.W))           // busy prefetch slots, shared by clients
      val nextSlot = PriorityEncoder(~tracker)
      val slotFree = !tracker.andR
      val arb = Module(new RRArbiter(new PFRequest(g), nClients))
      arb.io.in <> prefetchers.map(_.io.req)

      val pfAddr = Cat(arb.io.out.bits.addr >> offBits, 0.U(offBits.W))
      val legalAddr = edgeOut.manager.findSafe(pfAddr).reduce(_ || _)
      val hintable = edgeOut.manager.supportsHintFast(pfAddr, offBits.U)
      val (legal, hint) = edgeOut.Hint(prefetchIdToOutId(nextSlot, arb.io.chosen), pfAddr, offBits.U,
        Mux(arb.io.out.bits.write, TLHints.PREFETCH_WRITE, TLHints.PREFETCH_READ))
      val canIssue = legal && legalAddr && hintable
      arb.io.out.ready := false.B
      when (!in.a.valid) {
        out.a.valid := arb.io.out.valid && slotFree && canIssue
        out.a.bits := hint
        arb.io.out.ready := out.a.ready && slotFree
      }
      when (arb.io.out.valid && !canIssue) { arb.io.out.ready := true.B }   // drop illegal prefetches

      val issued = out.a.fire && !in.a.valid
      tracker := (tracker
        & ~(Mux(out.d.fire && d_is_prefetch, UIntToOH(outIdToPrefetchId(d_src), params.prefetchIds), 0.U))
        | Mux(issued, UIntToOH(nextSlot, params.prefetchIds), 0.U))
    }
  }
}

/** Master-port wrapper that inserts a StudyTLPrefetcher. Works for tiles and clusters. */
case class StudyPrefetchingMasterPortParams(key: Field[StudyTLPrefetcherParams],
                                            base: freechips.rocketchip.subsystem.HierarchicalElementPortParamsLike)
    extends freechips.rocketchip.subsystem.HierarchicalElementPortParamsLike {
  val where = base.where
  def injectNode(context: Attachable)(implicit p: Parameters): TLNode = {
    val pf = LazyModule(new StudyTLPrefetcher(p(key)))
    pf.node :*=* base.injectNode(context)(p)
  }
}
