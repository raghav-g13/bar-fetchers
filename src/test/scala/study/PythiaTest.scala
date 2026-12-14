package barf.study

object PythiaTest extends App {
  val l2 = PFGeometry(PFLevel.L2, 32, 0, virtual = false)
  val only = args.headOption
  val traces: Seq[(String, Seq[PFTraceAccess])] = Seq(
    "stream"        -> PFSim.stream(4000),
    "stride3"       -> PFSim.stream(4000, stride = 3 * 64),
    "twoStrides"    -> PFSim.twoStrides(2000),
    "complexStride" -> PFSim.complexStride(4000),
    "footprint"     -> PFSim.footprint(600),
    "random"        -> PFSim.random(4000),
    "random-long"   -> PFSim.random(20000)
  ).filter { case (n, _) => only.forall(_ == n) }
  val rows = for ((n, t) <- traces) yield {
    val nl = PFSim.run(NextLineParams(), l2, t)
    val py = PFSim.run(PythiaParams(), l2, t)
    (n, nl, py)
  }
  println("\n==== Pythia @ L2 (no PC) vs NextLine ====")
  for ((n, nl, py) <- rows) {
    println(f"$n%-14s NextLine: $nl")
    println(f"$n%-14s Pythia  : $py")
  }
}
