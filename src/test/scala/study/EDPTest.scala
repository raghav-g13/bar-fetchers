package barf.study

/** Sanity runs for EDP at L1D (its published level), against NextLine. */
object EDPTest extends App {
  val l1 = PFGeometry(PFLevel.L1D, 40, 40, virtual = true)
  val verbose = args.contains("-v")
  /** EDP-specific: per iteration an "early" IP touches an unrelated (random) line, then, well
    * after, a second IP walks a complex delta pattern (+2,+2,+5). The early IP is a timely
    * trigger for the second one. */
  def entangled(n: Int): Seq[PFTraceAccess] = {
    val r = new scala.util.Random(7)
    val d = Seq(2, 2, 5); var a = PFSim.base + 0x200000
    (0 until n).flatMap { i =>
      val s = Seq(PFTraceAccess(PFSim.base + BigInt(r.nextInt(1 << 20)) * 64, 0xA000, gap = 6),
        PFTraceAccess(a, 0xB000, gap = 6))
      a += d(i % 3) * 64; s
    }
  }
  val traces = Seq(
    "stream"     -> PFSim.stream(400),
    "twoStrides" -> PFSim.twoStrides(200),
    "complex"    -> PFSim.complexStride(400),
    "footprint"  -> PFSim.footprint(60),
    "random"     -> PFSim.random(300),
    "stream2k"   -> PFSim.stream(2000),
    "stride5"    -> PFSim.stream(1000, stride = 320),
    "entangled"  -> entangled(600),
    "random3k"   -> PFSim.random(3000))
  val ps: Seq[StudyPrefetcherParams] = (if (args.contains("-edp")) Seq() else Seq(NextLineParams())) ++ Seq(EDPParams()) ++ (if (args.contains("-l2")) Seq(EDPParams(issueL2Deltas = true)) else Seq())
  for (p <- ps) {
    println(s"=== ${p.name}${p match { case e: EDPParams if e.issueL2Deltas => " (issueL2Deltas)"; case _ => "" }} @ L1D")
    for ((tn, t) <- traces) println(f"  $tn%-11s ${PFSim.run(p, l1, t, verbose = verbose)}")
  }
}
