package barf.study

/** Sanity runs for SPP and SPP-PPF at L2 (their published level), against NextLine. */
object SPPPPFTest extends App {
  val l2 = PFGeometry(PFLevel.L2, 32, 0, virtual = false)
  val only = args.toSeq
  val traces = Seq(
    "stream"     -> PFSim.stream(400),
    "twoStrides" -> PFSim.twoStrides(200),
    "complex"    -> PFSim.complexStride(400),
    "footprint"  -> PFSim.footprint(60),
    "random"     -> PFSim.random(300),
    // SPP-specific: the same complex delta pattern (+1,+1,+3) repeated over many pages, slower
    // rate so lookahead has time to run; signatures learnt in one page are reused in the next.
    "complexSlow" -> PFSim.complexStride(1200).map(_.copy(gap = 12)),
    "random3k"   -> PFSim.random(3000))
  // also the variants that issue the low-confidence (FILL_LLC) tier as L2 prefetches
  val ps: Seq[(String, StudyPrefetcherParams)] = Seq(
    "NextLine" -> NextLineParams(),
    "SPP" -> SPPParams(),
    "SPP(issueLowTier)" -> SPPParams(SPPConfig.spp.copy(issueLowTier = true)),
    "SPP-PPF" -> SPPPPFParams(),
    "SPP-PPF(issueLowTier)" -> SPPPPFParams(SPPConfig.ppf.copy(issueLowTier = true)))
  for ((n, p) <- ps if only.isEmpty || only.exists(o => n.toLowerCase.contains(o.toLowerCase))) {
    println(s"=== $n @ L2")
    for ((tn, t) <- traces) println(f"  $tn%-11s ${PFSim.run(p, l2, t)}")
  }
}
