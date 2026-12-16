package barf.study

/** GBerti sanity: canonical L1D traces (L1DPortSanity) plus a cross-IP spatial pattern, at the Rocket
  * (virtual) and BOOM (physical) L1D geometries, against Berti and NextLine.
  * args: [boom|rocket] [nl] [berti] [gb] [ablate] [trace names...]  (default: both geometries,
  * NextLine + Berti + GBerti, all traces; compile with Berti, IPCP, NextLine, IPCPTest) */
object GBertiTest extends App {
  import L1DPortSanity._
  val boom = PFGeometry(PFLevel.L1D, 32, 40, virtual = false)

  /** Cross-IP spatial pattern with no streaming component: "nodes" at random pages (random line in
    * the page), each node touched by 4 IPs at fixed line offsets 0, +3, +7, +12 within the same page
    * (struct fields / h->data, h->next). Each IP alone sees random addresses, so Berti learns nothing;
    * the offsets between IPs are constant. */
  def structs(n: Int, seed: Int = 7, offs: Seq[Int] = Seq(0, 3, 7, 12)): Seq[PFTraceAccess] = {
    val r = new scala.util.Random(seed)
    (0 until n).flatMap { _ =>
      val node = PFSim.base + BigInt(r.nextInt(1 << 14)) * 4096 + BigInt(r.nextInt(64 - 13)) * 64
      offs.zipWithIndex.map { case (o, i) => PFTraceAccess(node + o * 64, 0x7000 + 4 * i) }
    }
  }
  /** structs interleaved with a unit-stride stream from another IP (both patterns at once). */
  def mixed(n: Int): Seq[PFTraceAccess] = {
    val s = structs(n, seed = 11)
    s.grouped(4).zipWithIndex.flatMap { case (grp, i) =>
      grp :+ PFTraceAccess(PFSim.base + 0x4000000 + i * 64, 0x6100) }.toSeq
  }
  val myTraces = traces ++ Seq("structs" -> structs(300), "mixed" -> mixed(300))

  val geos = (if (args.contains("boom")) Nil else Seq("rocket" -> l1d)) ++ (if (args.contains("rocket")) Nil else Seq("boom" -> boom))
  val sel = Set("nl", "berti", "gb").filter(args.contains)
  val only = args.filterNot(Set("boom", "rocket", "ablate", "nl", "berti", "gb")).toSeq
  val g0 = GBertiParams()
  println(s"GBerti storage = ${g0.storageBits(l1d)} bits (Berti ${BertiParams().storageBits(l1d)})")
  val ports: Seq[StudyPrefetcherParams] =
    if (args.contains("ablate")) Seq(
      BertiParams(),
      GBertiParams(globalTrain = false, localFlag = false, incBit = false, trainEmpty = false),
      GBertiParams(localFlag = false), GBertiParams(incBit = false), GBertiParams(trainEmpty = false),
      GBertiParams(colOnAccess = false), g0)
    else Seq("nl" -> NextLineParams(), "berti" -> BertiParams(), "gb" -> g0)
      .collect { case (k, p) if sel.isEmpty || sel(k) => p }
  for ((gn, g) <- geos; p <- ports) {
    val tag = p match {
      case q: GBertiParams => s"GBerti(gl=${q.globalTrain},lf=${q.localFlag},inc=${q.incBit},te=${q.trainEmpty},col=${q.colOnAccess})"
      case q => q.name
    }
    println(s"=== $tag @ $gn")
    for ((tn, t) <- myTraces if only.isEmpty || only.contains(tn)) println(f"  $tn%-11s ${PFSim.run(p, g, t)}")
  }
}
