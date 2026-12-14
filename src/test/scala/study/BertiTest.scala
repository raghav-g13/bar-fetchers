package barf.study

/** args: [l2] [trace names...]  (traces / driver in IPCPTest.scala: L1DPortSanity) */
object BertiTest extends App {
  import L1DPortSanity._
  println(s"Berti storage = ${BertiParams().storageBits(l1d)} bits")
  val l2run = args.contains("l2")
  run(if (l2run) Seq(BertiParams() -> l2) else Seq(BertiParams() -> l1d), args.filterNot(_ == "l2").toSeq)
}
