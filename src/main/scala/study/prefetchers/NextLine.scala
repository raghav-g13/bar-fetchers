// Next-N-line baseline. Trains on every access (or only on misses inferred from fills) and
// prefetches the following `degree` lines. Useful as the simplest control at any level.

package barf.study

import chisel3._
import chisel3.util._

case class NextLineParams(degree: Int = 1) extends StudyPrefetcherParams {
  val name = s"NextLine(degree=$degree)"
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D, PFLevel.L2, PFLevel.LLC)
  val usesPC = false
  def build(g: PFGeometry) = new NextLinePrefetcher(this, g)
}

class NextLinePrefetcher(p: NextLineParams, g: PFGeometry) extends StudyPrefetcher(g) {
  val out = Module(new PFOutput(g))
  val base = RegInit(0.U(g.addrBits.W))
  val k = RegInit(0.U(log2Ceil(p.degree + 1).W))
  when (io.access.valid) {
    base := io.access.bits.addr
    k := 1.U
  } .elsewhen (out.io.in.fire && k =/= 0.U) {
    k := Mux(k === p.degree.U, 0.U, k + 1.U)
  }
  out.io.in.valid := k =/= 0.U
  out.io.in.bits.addr := base + (k << g.offBits)
  out.io.in.bits.write := false.B
  out.io.base.valid := true.B
  out.io.base.bits := base
  io.req <> out.io.out
}
