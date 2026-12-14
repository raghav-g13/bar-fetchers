// Sanity runs for MLOP (L1D).
//   runMain barf.study.MLOPTest

package barf.study

object MLOPTest extends App {
  val l1 = PFGeometry(PFLevel.L1D, 40, 40, virtual = true)
  // MLOP selects offsets only after a 500-trigger round, so traces are long enough for >= 2 rounds.
  val traces = Seq(
    "stream"        -> PFSim.stream(3000),
    "twoStrides"    -> PFSim.twoStrides(1500),
    "complexStride" -> PFSim.complexStride(3000),
    "footprint"     -> PFSim.footprint(400),
    "stride3"       -> PFSim.stream(3000, stride = 192),
    "random"        -> PFSim.random(3000))
  val verbose = args.contains("-v")
  val rows = for ((tn, t) <- traces) yield {
    val s = PFSim.run(MLOPParams(), l1, t, verbose = verbose)
    val n = PFSim.run(NextLineParams(), l1, t)
    (f"L1D  MLOP $tn%-14s", s, n)
  }
  println("\n==== MLOP sanity ====")
  for ((k, s, n) <- rows)
    println(f"$k cov=${s.coverage * 100}%5.1f%% acc=${s.accuracy * 100}%5.1f%% issued=${s.issued}%5d | NextLine cov=${n.coverage * 100}%5.1f%% acc=${n.accuracy * 100}%5.1f%% issued=${n.issued}%5d")
}
