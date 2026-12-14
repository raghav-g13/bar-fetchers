package barf.study

object ANeLinTest extends App {
  val llc = PFGeometry(PFLevel.LLC, 32, 0, virtual = false)
  def gap(t: Seq[PFTraceAccess], gp: Int) = t.map(_.copy(gap = gp))
  /** A +1 stream in one region interleaved with random lines elsewhere. */
  def mixed(n: Int): Seq[PFTraceAccess] = {
    val r = new scala.util.Random(7)
    (0 until n).flatMap(i => Seq(PFTraceAccess(PFSim.base + i * 64),
      PFTraceAccess(PFSim.base + 0x4000000 + BigInt(r.nextInt(1 << 18)) * 64)))
  }
  // Scaled-down learning so decisions happen within a short trace: 16 of 64 sets sampled (same 1/4 ratio),
  // 8/7-bit counters (phase 255/127 evictions instead of 16383/8191). Same logic as the default.
  val small = ANeLinParams(samplerVirtualSets = 64, samplerSets = 16, globalCounterBits = 8, ctxCounterBits = 7)
  val only = args.headOption
  val traces: Seq[(String, Seq[PFTraceAccess])] = Seq(
    "stream/g4"         -> PFSim.stream(3000),
    "stream/g40"        -> gap(PFSim.stream(3000), 40),
    "stream/g80"        -> gap(PFSim.stream(3000), 80),
    "twoStrides/g40"    -> gap(PFSim.twoStrides(1500), 40),
    "complexStride/g40" -> gap(PFSim.complexStride(3000), 40),
    "footprint/g40"     -> gap(PFSim.footprint(400), 40),
    "random/g40"        -> gap(PFSim.random(3000), 40),
    "mixed/g40"         -> gap(mixed(2000), 40)
  ).filter { case (n, _) => only.forall(_ == n) }
  val rows = for ((n, t) <- traces) yield {
    val nl = PFSim.run(NextLineParams(), llc, t)
    val an = PFSim.run(small, llc, t)
    val ad = if (n == "stream/g80") Some(PFSim.run(ANeLinParams(), llc, t)) else None
    (n, nl, an, ad)
  }
  println("\n==== ANeLin @ LLC (no PC) vs NextLine ====")
  for ((n, nl, an, ad) <- rows) {
    println(f"$n%-18s NextLine     : $nl")
    println(f"$n%-18s ANeLin(small): $an")
    ad.foreach(a => println(f"$n%-18s ANeLin(dflt) : $a"))
  }
}
