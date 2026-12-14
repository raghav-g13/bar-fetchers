// Sanity runs for Bingo (L1D, PC) and Bingo+ (LLC, PC-free).
//   runMain barf.study.BingoTest

package barf.study

object BingoTraces {
  import PFSim.base
  /** Per-region random footprints (trigger at offset 0), visited `passes` times: only the long
    * event (PC/line address) can predict these; the short event sees conflicting votes. */
  def revisit(regions: Int, passes: Int = 2, seed: Int = 7): Seq[PFTraceAccess] = {
    val r = new scala.util.Random(seed)
    val fps = (0 until regions).map(_ => (0 +: (1 until 32).filter(_ => r.nextInt(4) == 0)).sorted)
    (0 until passes).flatMap(_ => (0 until regions).flatMap { reg =>
      fps(reg).zipWithIndex.map { case (o, i) => PFTraceAccess(base + BigInt(reg) * 4096 + o * 64, 0x3000 + 4 * i) }
    })
  }
}

object BingoTest extends App {
  val l1 = PFGeometry(PFLevel.L1D, 40, 40, virtual = true)
  val llc = PFGeometry(PFLevel.LLC, 32, 0, virtual = false)
  val traces = Seq(
    "stream"        -> PFSim.stream(1500),
    "twoStrides"    -> PFSim.twoStrides(800),
    "complexStride" -> PFSim.complexStride(1500),
    "footprint"     -> PFSim.footprint(400),
    "revisit"       -> BingoTraces.revisit(300),
    "random"        -> PFSim.random(1500))
  val verbose = args.contains("-v")
  val rows = for ((g, p) <- Seq(l1 -> BingoParams(), llc -> BingoPlusParams()); (tn, t) <- traces) yield {
    val s = PFSim.run(p, g, t, verbose = verbose)
    val n = PFSim.run(NextLineParams(), g, t)
    (f"${g.level.name}%-4s ${p.name}%-7s $tn%-14s", s, n)
  }
  println("\n==== Bingo sanity ====")
  for ((k, s, n) <- rows)
    println(f"$k cov=${s.coverage * 100}%5.1f%% acc=${s.accuracy * 100}%5.1f%% issued=${s.issued}%5d | NextLine cov=${n.coverage * 100}%5.1f%% acc=${n.accuracy * 100}%5.1f%% issued=${n.issued}%5d")
}
