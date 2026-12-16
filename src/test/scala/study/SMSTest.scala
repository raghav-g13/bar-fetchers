// Sanity runs for SMS (L1D Rocket VA, L1D BOOM PA, plus PC-free at L2), compared with Bingo and
// NextLine.   runMain barf.study.SMSTest [-v] [l2]

package barf.study

object SMSTraces {
  import PFSim.base
  /** Three footprints, each with its own trigger PC and trigger offset, interleaved across regions:
    * a PC+offset-indexed PHT should learn all three. */
  def pcFootprints(regions: Int): Seq[PFTraceAccess] = {
    val fps = Seq(
      (0x7000, Seq(0, 3, 4, 9, 17, 18, 30)),
      (0x7100, Seq(5, 6, 7, 8, 20, 21)),
      (0x7200, Seq(31, 29, 27, 25, 1)))
    (0 until regions).flatMap { r =>
      val (pc, offs) = fps(r % 3)
      offs.zipWithIndex.map { case (o, i) =>
        PFTraceAccess(base + BigInt(r) * 4096 + 2048 * (r % 2) + o * 64, pc + 4 * i) }
    }
  }
}

object SMSTest extends App {
  val rocket = PFGeometry(PFLevel.L1D, 40, 40, virtual = true)
  val boom   = PFGeometry(PFLevel.L1D, 32, 40, virtual = false)
  val l2     = PFGeometry(PFLevel.L2, 32, 0, virtual = false)
  val traces = Seq(
    "stream"        -> PFSim.stream(1500),
    "twoStrides"    -> PFSim.twoStrides(800),
    "complexStride" -> PFSim.complexStride(1500),
    "footprint"     -> PFSim.footprint(400),
    "pcFootprints"  -> SMSTraces.pcFootprints(400),
    "random"        -> PFSim.random(1500))
  val verbose = args.contains("-v")
  val geoms = Seq("Rocket" -> rocket, "BOOM" -> boom) ++ (if (args.contains("l2")) Seq("L2" -> l2) else Nil)
  val only = args.filterNot(a => a == "-v" || a == "l2").toSet
  def fmt(s: PFStats) = f"cov=${s.coverage * 100}%5.1f%% acc=${s.accuracy * 100}%5.1f%% iss=${s.issued}%5d"
  val rows = for ((gn, g) <- geoms; (tn, t) <- traces if only.isEmpty || only.contains(tn)) yield {
    val s = PFSim.run(SMSParams(), g, t, verbose = verbose)
    val b = PFSim.run(BingoParams(), g, t)
    val n = PFSim.run(NextLineParams(), g, t)
    (f"$gn%-6s $tn%-14s", s, b, n)
  }
  println("\n==== SMS sanity ====")
  for ((k, s, b, n) <- rows)
    println(s"$k SMS ${fmt(s)} | Bingo ${fmt(b)} | NextLine ${fmt(n)}")
}
