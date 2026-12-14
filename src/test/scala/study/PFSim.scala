// Stand-alone behavioural harness for study prefetchers.
//
// Drives a prefetcher with a synthetic access trace against a tiny cache model:
//   - a demand access to a line not in the model is a miss; it fills after `missLatency` cycles
//   - a prefetch inserts its line after `missLatency` cycles
//   - a demand access to a line whose prefetch has filled (or is in flight) counts as covered
// Reports coverage and accuracy, so each port can be sanity-checked on patterns it should catch.
//
// Run all checks:  sbt "barf/Test/runMain barf.study.PFSanity"

package barf.study

import chisel3._
import chisel3.simulator.EphemeralSimulator._
import scala.collection.mutable

case class PFTraceAccess(addr: BigInt, pc: BigInt = 0, write: Boolean = false, gap: Int = 4)

case class PFStats(accesses: Int, misses: Int, covered: Int, late: Int, issued: Int, useful: Int) {
  def coverage: Double = if (accesses == 0) 0 else (covered + late).toDouble / (misses + covered + late)
  def accuracy: Double = if (issued == 0) 0 else useful.toDouble / issued
  override def toString =
    f"accesses=$accesses misses=$misses covered=$covered late=$late issued=$issued useful=$useful " +
    f"coverage=${coverage * 100}%.1f%% accuracy=${accuracy * 100}%.1f%%"
}

object PFSim {
  def run(params: StudyPrefetcherParams, g: PFGeometry, trace: Seq[PFTraceAccess],
          missLatency: Int = 60, cacheLines: Int = 512, verbose: Boolean = false): PFStats = {
    var stats = PFStats(0, 0, 0, 0, 0, 0)
    simulate(params.instantiate(g)) { dut =>
      dut.reset.poke(true.B); dut.clock.step(2); dut.reset.poke(false.B)
      val lineOf = (a: BigInt) => a >> g.offBits
      val present = mutable.LinkedHashSet[BigInt]()                  // LRU-ish cache model
      val pending = mutable.Map[BigInt, (Int, Boolean, BigInt)]()   // line -> (fillCycle, isPrefetch, pc)
      val prefetchedUnused = mutable.Set[BigInt]()
      var cycle = 0
      var accesses, misses, covered, late, issued, useful = 0

      def insert(l: BigInt): Unit = {
        present -= l; present += l
        if (present.size > cacheLines) { val v = present.head; present -= v; prefetchedUnused -= v }
      }
      def step(): Unit = {
        // prefetch requests
        dut.io.req.ready.poke(true.B)
        if (dut.io.req.valid.peek().litToBoolean) {
          val l = lineOf(dut.io.req.bits.addr.peek().litValue)
          issued += 1
          if (verbose) println(s"  [$cycle] prefetch line 0x${l.toString(16)}")
          if (!present.contains(l) && !pending.contains(l)) pending(l) = (cycle + missLatency, true, 0)
        }
        // fills due this cycle (one per cycle)
        val due = pending.filter(_._2._1 <= cycle).headOption
        dut.io.fill.valid.poke(due.isDefined.B)
        due.foreach { case (l, (_, isPf, pc)) =>
          dut.io.fill.bits.addr.poke((l << g.offBits).U)
          dut.io.fill.bits.pc.poke((if (g.hasPC) pc else BigInt(0)).U)
          dut.io.fill.bits.pcValid.poke(g.hasPC.B)
          dut.io.fill.bits.latency.poke(missLatency.U)
          dut.io.fill.bits.prefetch.poke(isPf.B)
          pending -= l
          insert(l)
          if (isPf) prefetchedUnused += l
        }
        dut.clock.step()
        dut.io.access.valid.poke(false.B)
        cycle += 1
      }

      dut.io.access.valid.poke(false.B)
      dut.io.fill.valid.poke(false.B)
      dut.clock.step()
      for (a <- trace) {
        val l = lineOf(a.addr)
        accesses += 1
        if (present.contains(l)) {
          if (prefetchedUnused.contains(l)) { covered += 1; useful += 1; prefetchedUnused -= l }
          insert(l)
        } else pending.get(l) match {
          case Some((_, true, _)) => late += 1; useful += 1
            pending(l) = pending(l).copy(_2 = false)
          case Some(_) =>
          case None => misses += 1; pending(l) = (cycle + missLatency, false, a.pc)
        }
        dut.io.access.valid.poke(true.B)
        dut.io.access.bits.addr.poke(a.addr.U)
        dut.io.access.bits.pc.poke((if (g.hasPC) a.pc else BigInt(0)).U)
        dut.io.access.bits.pcValid.poke(g.hasPC.B)
        dut.io.access.bits.write.poke(a.write.B)
        step()
        for (_ <- 1 until a.gap) step()
      }
      for (_ <- 0 until 4 * missLatency) step()
      stats = PFStats(accesses, misses, covered, late, issued, useful)
    }
    stats
  }

  // ---------------------------------------------------------------- canonical traces
  val base = BigInt("80000000", 16)
  def stream(n: Int, stride: Int = 64, pc: BigInt = 0x1000): Seq[PFTraceAccess] =
    (0 until n).map(i => PFTraceAccess(base + i * stride, pc))
  /** Two interleaved strided streams from different PCs. */
  def twoStrides(n: Int): Seq[PFTraceAccess] =
    (0 until n).flatMap(i => Seq(PFTraceAccess(base + i * 128, 0x1000), PFTraceAccess(base + 0x100000 + i * 192, 0x2000)))
  /** The same sparse footprint in many 2 KiB regions (spatial pattern), one trigger PC. */
  def footprint(regions: Int, offsets: Seq[Int] = Seq(0, 3, 4, 9, 17, 18, 30)): Seq[PFTraceAccess] =
    (0 until regions).flatMap(r => offsets.map(o => PFTraceAccess(base + BigInt(r) * 4096 + o * 64, 0x3000 + 4 * offsets.indexOf(o))))
  /** Repeating complex stride: +1, +1, +3 lines. */
  def complexStride(n: Int): Seq[PFTraceAccess] = {
    val deltas = Seq(1, 1, 3); var a = base
    (0 until n).map { i => val r = PFTraceAccess(a, 0x4000); a += deltas(i % 3) * 64; r }
  }
  /** Random lines: a good prefetcher should stay quiet. */
  def random(n: Int, seed: Int = 1): Seq[PFTraceAccess] = {
    val r = new scala.util.Random(seed)
    (0 until n).map(_ => PFTraceAccess(base + BigInt(r.nextInt(1 << 20)) * 64, 0x5000 + 4 * r.nextInt(8)))
  }
}
