// Turns an L1D's TileLink Acquire/Grant traffic into PFFill events for a study prefetcher.
//
// The prefetcher trains in the address domain of the access stream (virtual for Rocket,
// physical for BOOM), while TileLink carries physical addresses. The tracker keeps a small
// table of recent accesses (physical line -> training-domain line, PC, prefetch?) and, when an
// Acquire leaves the cache, binds the request's source ID to that entry. When the first beat
// of the matching Grant returns, it reports a fill with the measured latency.

package barf.study

import chisel3._
import chisel3.util._

class FillTracker(g: PFGeometry, pLineBits: Int, nSources: Int, nRecent: Int = 16) extends Module {
  val io = IO(new Bundle {
    /** A demand access or a prefetch was looked up in the cache (record its address mapping). */
    val record = Flipped(Valid(new Bundle {
      val pline = UInt(pLineBits.W)
      val line = UInt(g.lineBits.W)        // training-domain line
      val pc = UInt(g.pcW.W)
      val pcValid = Bool()
      val prefetch = Bool()
    }))
    val acquire = Flipped(Valid(new Bundle { val pline = UInt(pLineBits.W); val source = UInt(log2Ceil(nSources max 2).W) }))
    val grant = Flipped(Valid(new Bundle { val source = UInt(log2Ceil(nSources max 2).W) }))
    val fill = Valid(new PFFill(g))
  })

  val cycle = RegInit(0.U(32.W))
  cycle := cycle + 1.U

  class Entry extends Bundle {
    val pline = UInt(pLineBits.W); val line = UInt(g.lineBits.W)
    val pc = UInt(g.pcW.W); val pcValid = Bool(); val prefetch = Bool()
  }
  val recent = Reg(Vec(nRecent, new Entry))
  val recentV = RegInit(VecInit(Seq.fill(nRecent)(false.B)))
  val ptr = RegInit(0.U(log2Ceil(nRecent).W))
  when (io.record.valid) {
    recent(ptr).pline := io.record.bits.pline
    recent(ptr).line := io.record.bits.line
    recent(ptr).pc := io.record.bits.pc
    recent(ptr).pcValid := io.record.bits.pcValid
    recent(ptr).prefetch := io.record.bits.prefetch
    recentV(ptr) := true.B
    ptr := ptr + 1.U
  }

  class Outstanding extends Bundle {
    val line = UInt(g.lineBits.W); val pc = UInt(g.pcW.W); val pcValid = Bool()
    val prefetch = Bool(); val start = UInt(32.W)
  }
  val out = Reg(Vec(nSources, new Outstanding))
  val outV = RegInit(VecInit(Seq.fill(nSources)(false.B)))

  // Prefer the most recently recorded matching entry: scan from ptr-1 backwards.
  val order = (1 to nRecent).map(i => (ptr - i.U)(log2Ceil(nRecent) - 1, 0))
  val hits = order.map(i => recentV(i) && recent(i).pline === io.acquire.bits.pline)
  val sel = PriorityMux(hits, order.map(i => recent(i)))
  when (io.acquire.valid) {
    val s = io.acquire.bits.source
    out(s).line := sel.line
    out(s).pc := sel.pc
    out(s).pcValid := sel.pcValid
    out(s).prefetch := sel.prefetch
    out(s).start := cycle
    outV(s) := hits.reduce(_ || _)
  }

  val e = out(io.grant.bits.source)
  val lat = cycle - e.start
  io.fill.valid := io.grant.valid && outV(io.grant.bits.source)
  io.fill.bits.addr := e.line << g.offBits
  io.fill.bits.pc := e.pc
  io.fill.bits.pcValid := e.pcValid
  io.fill.bits.latency := Mux(lat > 0xffff.U, 0xffff.U, lat(15, 0))
  io.fill.bits.prefetch := e.prefetch
  when (io.grant.valid) { outV(io.grant.bits.source) := false.B }
}
