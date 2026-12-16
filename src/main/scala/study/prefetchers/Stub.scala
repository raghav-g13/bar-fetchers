// Interface-superset stub, for synthesis only (chipyard vlsi/pf-study). It is not a prefetcher and
// must not be simulated: the requests it issues are a hash of its inputs.
//
// Purpose: a block that uses every PFIO input and drives every PFIO output, with a register directly
// on each pin. Synthesizing a chip with this in a slot keeps all of the logic that drives the slot
// (nothing is pruned as unused) and gives boundary timing that depends only on the surroundings:
// each input arrives at a flop, each output leaves from one.

package barf.study

import chisel3._
import chisel3.util._

case class StubParams() extends StudyPrefetcherParams {
  val name = "Stub"
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D, PFLevel.L2, PFLevel.LLC)
  val usesPC = false          // it takes the PC pins, but needs no proxy where there is none
  def build(g: PFGeometry) = new StubPrefetcher(g)
}

class StubPrefetcher(g: PFGeometry) extends StudyPrefetcher(g) {
  // One flop per input pin. Widths are explicit: PCProxy.fold needs them at elaboration time.
  val accV  = RegNext(io.access.valid, false.B)
  val accR  = Reg(UInt(io.access.bits.getWidth.W))
  val fillV = RegNext(io.fill.valid, false.B)
  val fillR = Reg(UInt(io.fill.bits.getWidth.W))
  val rdyR  = RegNext(io.req.ready, false.B)
  accR  := io.access.bits.asUInt
  fillR := io.fill.bits.asUInt

  // Every input bit reaches an output flop, so none of them (or their drivers) can be removed.
  val w = g.addrBits + 2
  val outR = Reg(UInt(w.W))
  outR := PCProxy.fold(Cat(accR, accV, fillR, fillV, rdyR), w)

  // One flop per output pin.
  io.req.valid      := outR(w - 1)
  io.req.bits.write := outR(w - 2)
  io.req.bits.addr  := outR(g.addrBits - 1, 0)
}
