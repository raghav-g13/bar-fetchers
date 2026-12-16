package barf.study

/** BertiGO sanity tests (each PFSim.run re-verilates, ~40 s).
  * args: [rocket|boom] [v=Variant,...] [trace names...]
  * Default: both geometries; canonical traces with NextLine / Berti / GO-allOff / BertiGO; loop and
  * path additionally with each knob alone. v=... overrides the variant set for every trace; add
  * "equiv" to it to compare BertiGOParams.bertiEquivalent with Berti (needs Berti in the set).
  *  - canonical traces at Rocket (VA) and BOOM (PA) L1D, vs Berti, NextLine and BertiGO knob variants
  *  - "loop": a small array walked repeatedly (fits in the cache): the region filter should cut
  *    redundant issues while coverage holds
  *  - "path": one shared load IP whose delta depends on the calling context (the preceding IPs).
  *    Note BertiGo.cc trains a path key only on hits to prefetched lines, so a context that IP
  *    prefetching never helps cannot bootstrap its path key; extra traces pathMix/path23/pathHalf
  *    (run by name) show mixes where the path key does not help.
  *  - Berti equivalence: bertiEquivalent must give Berti's coverage, issued count within 5% (B9) */
object BertiGOTraces {
  val rocket = PFGeometry(PFLevel.L1D, 40, 40, virtual = true)
  val boom   = PFGeometry(PFLevel.L1D, 32, 40, virtual = false)
  val base   = PFSim.base

  /** `passes` walks over `lines` consecutive lines (one PC), with a scalar access in between. */
  def loop(lines: Int, passes: Int): Seq[PFTraceAccess] =
    (0 until passes).flatMap(_ => (0 until lines).map(i => PFTraceAccess(base + i * 64, 0x7000)))

  /** Shared load IP X = 0x8000 called from two contexts. Context A (3 of 4 calls) runs IPs
    * 0xA100..0xA10c then X walks array A with +1 line; context B runs 0xB200..0xB20c then X walks
    * array B with +4 lines. The context IPs touch a fixed hot line (always hits). X's per-IP deltas
    * mix both patterns; the IP-path key separates them. */
  def path(calls: Int): Seq[PFTraceAccess] = {
    var ia = 0; var ib = 0
    val hot = base + 0x7f000
    (0 until calls).flatMap { c =>
      val isA = (c % 4) != 3
      val ctx = (0 until 4).map(k => PFTraceAccess(hot, (if (isA) 0xA100 else 0xB200) + 4 * k, gap = 1))
      val x = if (isA) { val r = PFTraceAccess(base + BigInt(ia) * 64, 0x8000, gap = 2); ia += 1; r }
              else { val r = PFTraceAccess(base + 0x400000 + BigInt(ib) * 4 * 64, 0x8000, gap = 2); ib += 1; r }
      ctx :+ x
    }
  }

  /** Generalised two-context trace: X = 0x8000 after 4 context IPs; context A every call except
    * every `bEvery`-th; A walks with `sa` lines, B with `sb` lines (negative = descending). */
  def path2(calls: Int, sa: Int, sb: Int, bEvery: Int, gap: Int = 2): Seq[PFTraceAccess] = {
    var ia = 0; var ib = 0
    val hot = base + 0x7f000
    (0 until calls).flatMap { c =>
      val isA = (c % bEvery) != bEvery - 1
      val ctx = (0 until 4).map(k => PFTraceAccess(hot, (if (isA) 0xA100 else 0xB200) + 4 * k, gap = 1))
      val x = if (isA) { val r = PFTraceAccess(base + BigInt(ia) * sa * 64, 0x8000, gap = gap); ia += 1; r }
              else { val r = PFTraceAccess(base + 0x400000 + BigInt(4000 + ib * sb) * 64, 0x8000, gap = gap); ib += 1; r }
      ctx :+ x
    }
  }

  val canonical = Seq(
    "stream"     -> PFSim.stream(400),
    "twoStrides" -> PFSim.twoStrides(200),
    "complex"    -> PFSim.complexStride(400),
    "footprint"  -> PFSim.footprint(60),
    "random"     -> PFSim.random(300),
    "fastStream" -> L1DPortSanity.fastStream(400))
  /** "path": A ascends +1 (2/3 of the calls), B descends -1 (1/3). X's IP-only deltas are the
    * A ones; the path key of context B learns B's negative deltas (from B's hits on lines the IP
    * prefetched), which the IP keeps at R status. */
  val special = Seq("loop" -> loop(96, 6), "path" -> path2(600, 1, -1, 3))
  val extra = Seq(                          // other two-context mixes (reported, no check)
    "pathMix"  -> path(600),                // A +1 (3/4), B +4 (1/4)
    "path23"   -> path2(600, 2, 3, 3),      // A +2 (2/3), B +3 (1/3)
    "pathHalf" -> path2(600, 1, 3, 2))      // A +1, B +3 alternating
}

object BertiGOTest extends App {
  import BertiGOTraces._
  val geoArgs = args.filter(a => a == "rocket" || a == "boom").toSeq
  val vArg = args.find(_.startsWith("v=")).map(_.drop(2).split(",").toSet)
  val only = args.filterNot(a => a == "rocket" || a == "boom" || a.startsWith("v=")).toSeq
  val sel = if (only.isEmpty) canonical ++ special else (canonical ++ special ++ extra).filter { case (n, _) => only.contains(n) }

  val go = BertiGOParams()
  println(s"BertiGO storage (Rocket) = ${go.storageBits(rocket)} bits = ${go.storageBits(rocket) / 8192.0} KiB")
  println(s"BertiGO storage (BOOM)   = ${go.storageBits(boom)} bits = ${go.storageBits(boom) / 8192.0} KiB")

  val variants: Seq[(String, StudyPrefetcherParams)] = Seq(
    "NextLine"       -> NextLineParams(),
    "Berti"          -> BertiParams(),
    "GO-allOff"      -> BertiGOParams.allOff,
    "GO+filter"      -> BertiGOParams.allOff.copy(regionFilter = true),
    "GO+path"        -> BertiGOParams.allOff.copy(pathSignatures = true),
    "GO+middle"      -> BertiGOParams.allOff.copy(middleConfidence = true),
    "BertiGO"        -> go)
  val knobOnly = Set("GO+filter", "GO+path", "GO+middle")
  def variantsFor(tn: String) = variants.filter { case (n, _) =>
    vArg match { case Some(v) => v.contains(n); case None => !knobOnly.contains(n) || (special ++ extra).exists(_._1 == tn) } }
  val geoms = Seq("rocket" -> rocket, "boom" -> boom).filter { case (n, _) => geoArgs.isEmpty || geoArgs.contains(n) }

  var fails = 0
  for ((gn, g) <- geoms) {
    println(s"=== L1D $gn")
    val res = scala.collection.mutable.Map[(String, String), PFStats]()
    for ((tn, t) <- sel) {
      for ((vn, p) <- variantsFor(tn)) {
        val s = PFSim.run(p, g, t)
        res((tn, vn)) = s
        println(f"  $tn%-10s $vn%-10s $s")
      }
      // Berti equivalence
      if (res.contains((tn, "Berti")) && vArg.exists(_.contains("equiv"))) {
        val eq = PFSim.run(BertiGOParams.bertiEquivalent, g, t)
        val b  = res((tn, "Berti"))
        val same = eq == b
        val ok = same || (eq.coverage == b.coverage && math.abs(eq.issued - b.issued) <= b.issued / 20)
        if (!ok) fails += 1
        println(f"  $tn%-10s ${"GO=Berti?"}%-10s ${if (same) "identical" else if (ok) s"same coverage, issued ${eq.issued} vs ${b.issued}" else s"DIFFERENT: $eq"}")
      }
    }
    // checks
    def chk(name: String, c: Boolean): Unit = { println(s"  CHECK $name: ${if (c) "ok" else "FAIL"}"); if (!c) fails += 1 }
    if (res.contains(("loop", "GO-allOff")) && res.contains(("loop", "GO+filter"))) {
      val (a, b) = (res(("loop", "GO-allOff")), res(("loop", "GO+filter")))
      chk("filter cuts issues on loop", b.issued < a.issued)
      chk("filter holds coverage on loop", b.coverage >= a.coverage - 0.02)
    }
    if (res.contains(("path", "GO-allOff")) && res.contains(("path", "GO+path"))) {
      val (a, b) = (res(("path", "GO-allOff")), res(("path", "GO+path")))
      chk("path signatures raise coverage on path", b.coverage > a.coverage)
    }
    if (res.contains(("random", "BertiGO")) && res.contains(("random", "NextLine"))) {
      chk("quiet on random", res(("random", "BertiGO")).issued <= res(("random", "NextLine")).issued / 4 + 10)
    }
  }
  println(if (fails == 0) "BertiGOTest: all checks passed" else s"BertiGOTest: $fails check(s) failed")
}

/** Debug: args = variant (allOff|path|go) trace (path|loop|...). Prints the [BG] trace from the RTL. */
object BertiGODebug extends App {
  import BertiGOTraces._
  val p = args(0) match {
    case "path"  => BertiGOParams.allOff.copy(pathSignatures = true, debug = true)
    case "go"    => BertiGOParams(debug = true)
    case "filter" => BertiGOParams.allOff.copy(regionFilter = true, debug = true)
    case _       => BertiGOParams.allOff.copy(debug = true)
  }
  val t = (canonical ++ special).toMap.apply(args(1))
  println(PFSim.run(p, if (args.contains("boom")) boom else rocket, t, verbose = args.contains("v")))
}
