package barf.study

/** Sanity runs for BOP at L2 (its published level), against NextLine. */
object BOPTest extends App {
  val l2 = PFGeometry(PFLevel.L2, 32, 0, virtual = false)
  val traces = Seq(
    "stream"     -> PFSim.stream(400),
    "twoStrides" -> PFSim.twoStrides(200),
    "complex"    -> PFSim.complexStride(400),
    "footprint"  -> PFSim.footprint(60),
    "random"     -> PFSim.random(300),
    // BOP-specific (a learning phase lasts up to 46 x 100 accesses, so the short traces above
    // only see the default offset 1): a long stream, where a timely offset (>= latency/gap = 15)
    // is learnt, and a stride-3 stream, where offset 1 is useless and only a multiple of 3 that
    // is timely (>= 3 * 60/8, i.e. 24, 30, 36) scores.
    "stream4k"   -> PFSim.stream(4000),
    "stride3x3k" -> PFSim.stream(3000, stride = 192).map(_.copy(gap = 8)),
    "random3k"   -> PFSim.random(3000))
  val ps: Seq[StudyPrefetcherParams] = Seq(NextLineParams(), BOPParams())
  for (p <- ps) {
    println(s"=== ${p.name} @ L2")
    for ((tn, t) <- traces) println(f"  $tn%-11s ${PFSim.run(p, l2, t)}")
  }
}
