package barf.study

/** IP-stride sanity test at the Rocket (virtual) and BOOM (physical) L1D, against IPCP and NextLine.
  * args: [only-ipstride] [trace names...]   (traces / driver in IPCPTest.scala: L1DPortSanity) */
object IPStrideTest extends App {
  import L1DPortSanity._
  val boom = PFGeometry(PFLevel.L1D, 32, 40, virtual = false)
  println(s"IPStride storage = ${IPStrideParams().storageBits(l1d)} bits (Rocket), " +
    s"${IPStrideParams().storageBits(boom)} bits (BOOM); ipcpTable preset = ${IPStrideParams.ipcpTable.storageBits(l1d)} bits")

  /** Sub-line stride (8 B): each line is touched 8 times in a row; ChampSim IP-stride stores
    * stride 0 on every repeat and never trains, IPCP skips zero strides and trains. */
  val extra = Seq(
    "subline"  -> PFSim.stream(800, stride = 8),
    "stride3"  -> PFSim.stream(300, stride = 3 * 64))

  val onlyMine = args.contains("only-ipstride")
  val names = args.filterNot(_ == "only-ipstride").toSeq
  val designs: Seq[StudyPrefetcherParams] =
    if (onlyMine) Seq(IPStrideParams(), IPStrideParams(skipZeroStride = true))
    else Seq(IPStrideParams(), IPStrideParams.ipcpTable, IPCPParams(), NextLineParams())
  for (g <- Seq(l1d, boom); d <- designs) {
    println(s"=== ${d.name}${if (d == IPStrideParams.ipcpTable) " (ipcpTable)" else if (d == IPStrideParams(skipZeroStride = true)) " (skipZeroStride)" else ""} @ L1D ${if (g.virtual) "Rocket/virtual" else "BOOM/physical"}")
    for ((tn, t) <- traces ++ extra if names.isEmpty || names.contains(tn)) println(f"  $tn%-11s ${PFSim.run(d, g, t)}")
  }
}

/** IP-stride only (default and skipZeroStride ablation), both L1D geometries. */
object IPStrideOnlyTest extends App { IPStrideTest.main(Array("only-ipstride")) }

/** The ipcpTable preset only, both L1D geometries. */
object IPStrideIpcpTableTest extends App {
  import L1DPortSanity._
  val boom = PFGeometry(PFLevel.L1D, 32, 40, virtual = false)
  val extra = Seq("subline" -> PFSim.stream(800, stride = 8), "stride3" -> PFSim.stream(300, stride = 3 * 64))
  for (g <- Seq(l1d, boom)) {
    println(s"=== IPStride (ipcpTable) @ L1D ${if (g.virtual) "Rocket/virtual" else "BOOM/physical"}")
    for ((tn, t) <- traces ++ extra) println(f"  $tn%-11s ${PFSim.run(IPStrideParams.ipcpTable, g, t)}")
  }
}
