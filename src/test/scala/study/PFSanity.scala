package barf.study

/** Runs every ported prefetcher on the canonical traces and prints coverage/accuracy.
  * Usage: PFSanity [name-substring ...] */
object PFSanity extends App {
  val l1d = PFGeometry(PFLevel.L1D, addrBits = 40, pcBits = 40, virtual = true)
  val l2  = PFGeometry(PFLevel.L2,  addrBits = 32, pcBits = 0,  virtual = false)
  val llc = PFGeometry(PFLevel.LLC, addrBits = 32, pcBits = 0,  virtual = false)

  val traces = Seq(
    "stream"     -> PFSim.stream(400),
    "twoStrides" -> PFSim.twoStrides(200),
    "complex"    -> PFSim.complexStride(400),
    "footprint"  -> PFSim.footprint(60),
    "random"     -> PFSim.random(300))

  val ports: Seq[(StudyPrefetcherParams, PFGeometry)] = StudyCatalog.all.flatMap { p =>
    p.designedFor.toSeq.map {
      case PFLevel.L1D => (p, l1d); case PFLevel.L2 => (p, l2); case PFLevel.LLC => (p, llc)
    }
  }
  val filter = args.toSeq
  for ((p, g) <- ports if filter.isEmpty || filter.exists(f => p.name.toLowerCase.contains(f.toLowerCase))) {
    println(s"=== ${p.name} @ ${g.level.name}")
    for ((tn, t) <- traces) println(f"  $tn%-11s ${PFSim.run(p, g, t)}")
  }
}
