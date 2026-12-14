package barf.study

/** Shared sanity driver for the L1D IPCP / Berti ports (compared against NextLine). */
object L1DPortSanity {
  val l1d = PFGeometry(PFLevel.L1D, 40, 40, virtual = true)
  val l2  = PFGeometry(PFLevel.L2, 32, 0, virtual = false)

  /** Unit-stride stream with a short gap (2 cycles/access, 60-cycle latency): the prefetch
    * distance needed to be timely is ~30 lines, beyond any fixed small degree. */
  def fastStream(n: Int): Seq[PFTraceAccess] =
    (0 until n).map(i => PFTraceAccess(PFSim.base + i * 64, 0x6000, gap = 2))

  val traces = Seq(
    "stream"     -> PFSim.stream(400),
    "twoStrides" -> PFSim.twoStrides(200),
    "complex"    -> PFSim.complexStride(400),
    "footprint"  -> PFSim.footprint(60),
    "random"     -> PFSim.random(300),
    "fastStream" -> fastStream(400))

  def run(ports: Seq[(StudyPrefetcherParams, PFGeometry)], only: Seq[String]): Unit =
    for ((p, g) <- ports) {
      println(s"=== ${p.name} @ ${g.level.name}")
      for ((tn, t) <- traces if only.isEmpty || only.contains(tn)) println(f"  $tn%-11s ${PFSim.run(p, g, t)}")
    }
}

/** args: [l2] [trace names...] */
object IPCPTest extends App {
  import L1DPortSanity._
  println(s"IPCP storage = ${IPCPParams().storageBits(l1d)} bits")
  val l2run = args.contains("l2")
  run(if (l2run) Seq(IPCPParams() -> l2) else Seq(IPCPParams() -> l1d), args.filterNot(_ == "l2").toSeq)
}

object NextLineL1DTest extends App {
  L1DPortSanity.run(Seq(NextLineParams() -> L1DPortSanity.l1d), args.toSeq)
}
