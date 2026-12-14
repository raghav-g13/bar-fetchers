package barf.study

/** Sanity runs for AMPM at L2 (its published level), against NextLine. */
object AMPMTest extends App {
  val l2 = PFGeometry(PFLevel.L2, 32, 0, virtual = false)
  val r = new scala.util.Random(7)
  val traces = Seq(
    "stream"     -> PFSim.stream(400),
    "twoStrides" -> PFSim.twoStrides(200),
    "complex"    -> PFSim.complexStride(400),
    "footprint"  -> PFSim.footprint(60),
    "random"     -> PFSim.random(300),
    // AMPM-specific: order-scrambled stride-2 stream (lines shuffled within windows of 8 accesses);
    // the access map ignores ordering, delta/PC-based prefetchers do not.
    "scrambled2" -> PFSim.stream(1200, stride = 128).grouped(8).flatMap(w => r.shuffle(w)).toSeq,
    "descending" -> PFSim.stream(600, stride = -64).map(a => a.copy(addr = a.addr + 0x100000)))
  val ps: Seq[StudyPrefetcherParams] = Seq(NextLineParams(), AMPMParams())
  for (p <- ps) {
    println(s"=== ${p.name} @ L2")
    for ((tn, t) <- traces) println(f"  $tn%-11s ${PFSim.run(p, l2, t)}")
  }
}
