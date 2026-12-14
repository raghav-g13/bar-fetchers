// Common framework for the prefetcher-study ports.
//
// One interface serves every cache level:
//   access : the demand stream this cache level sees (L1D: core loads/stores; L2: L1 misses;
//            LLC: L2 misses), with the PC when the level has one.
//   fill   : a line arriving in the cache below the prefetcher's observation point, with the
//            measured request->fill latency and whether it was one of our prefetches.
//   req    : line prefetches to issue.
//
// Level-specific adapters (StudyHellaCachePrefetchWrapper, StudyTLPrefetcher, BOOM's D$ hook)
// translate their cache's signals into this interface.

package barf.study

import chisel3._
import chisel3.util._

sealed trait PFLevel { def name: String }
object PFLevel {
  case object L1D extends PFLevel { val name = "L1D" }
  case object L2  extends PFLevel { val name = "L2" }
  case object LLC extends PFLevel { val name = "LLC" }
}

/** What a prefetcher instance can see at its attachment point. */
case class PFGeometry(
  level: PFLevel,
  addrBits: Int,           // width of access / prefetch addresses
  pcBits: Int,             // 0 = no PC at this level (L2/LLC): PC-based designs must use a proxy
  virtual: Boolean,        // addresses are virtual (prefetches may cross 4 KiB pages)
  blockBytes: Int = 64,
  pageBytes: Int = 4096
) {
  require(isPow2(blockBytes) && isPow2(pageBytes))
  val offBits     = log2Ceil(blockBytes)
  val pageBits    = log2Ceil(pageBytes)
  val lineBits    = addrBits - offBits          // width of a line address
  val pageOffBits = pageBits - offBits          // line offset within a page (6 for 64B/4K)
  val pageNumBits = addrBits - pageBits
  def hasPC: Boolean = pcBits > 0
  def pcW: Int = pcBits max 1
}

class PFAccess(val g: PFGeometry) extends Bundle {
  val addr    = UInt(g.addrBits.W)
  val pc      = UInt(g.pcW.W)
  val pcValid = Bool()          // false at L2/LLC, and at L1D for non-core requesters
  val write   = Bool()
  def line    = addr >> g.offBits
  def page    = addr >> g.pageBits
  def pageOff = (addr >> g.offBits)(g.pageOffBits - 1, 0)
}

class PFFill(val g: PFGeometry) extends Bundle {
  val addr     = UInt(g.addrBits.W)   // line-aligned
  val pc       = UInt(g.pcW.W)        // PC of the access that caused the miss (if known)
  val pcValid  = Bool()
  val latency  = UInt(16.W)           // cycles from request to fill (saturating)
  val prefetch = Bool()               // fill was for one of our own prefetches
  def line     = addr >> g.offBits
}

class PFRequest(val g: PFGeometry) extends Bundle {
  val addr  = UInt(g.addrBits.W)
  val write = Bool()                  // prefetch with write intent
}

class PFIO(val g: PFGeometry) extends Bundle {
  val access = Flipped(Valid(new PFAccess(g)))
  val fill   = Flipped(Valid(new PFFill(g)))
  val req    = Decoupled(new PFRequest(g))
}

/** Every ported prefetcher is described by one of these. */
trait StudyPrefetcherParams {
  def name: String
  /** Levels the design was published for. Instantiating it elsewhere is allowed (a warning is printed). */
  def designedFor: Set[PFLevel]
  /** True if the published design uses the load/store PC as a feature. */
  def usesPC: Boolean
  /** How the design replaces the PC when instantiated without one (L2/LLC). "" = not needed. */
  def pcProxy: String = ""
  def build(g: PFGeometry): StudyPrefetcher

  final def instantiate(g: PFGeometry): StudyPrefetcher = {
    if (!designedFor.contains(g.level))
      println(s"[barf.study] WARNING: $name was designed for ${designedFor.map(_.name).mkString("/")}, instantiated at ${g.level.name}")
    if (usesPC && !g.hasPC)
      println(s"[barf.study] FLAG: $name uses the PC but none exists at ${g.level.name}; using PC proxy: $pcProxy")
    build(g)
  }
}

abstract class StudyPrefetcher(val g: PFGeometry) extends Module {
  val io = IO(new PFIO(g))
  /** Free-running cycle counter, shared idiom for timeliness bookkeeping. */
  val now: UInt = {   // eager, so it is safe to use inside when blocks; firtool removes it if unused
    val c = RegInit(0.U(32.W))
    c := c + 1.U
    c
  }
}

/** Does nothing; the default when a requester has no prefetcher configured. */
case class NoStudyPrefetcherParams() extends StudyPrefetcherParams {
  val name = "None"
  val designedFor: Set[PFLevel] = Set(PFLevel.L1D, PFLevel.L2, PFLevel.LLC)
  val usesPC = false
  def build(g: PFGeometry) = new NoStudyPrefetcher(g)
}
class NoStudyPrefetcher(g: PFGeometry) extends StudyPrefetcher(g) {
  io.req.valid := false.B
  io.req.bits := DontCare
}

/** Output stage shared by all prefetchers: a small queue plus a filter of recently issued
  * lines, so designs that emit several candidates per trigger do not flood the cache with
  * duplicates. Candidates that would cross a page are dropped unless addresses are virtual. */
class PFOutput(g: PFGeometry, depth: Int = 8, recent: Int = 32) extends Module {
  val io = IO(new Bundle {
    val in = Flipped(Decoupled(new PFRequest(g)))
    /** Optional: base address of the triggering access; used for the page-crossing check. */
    val base = Input(Valid(UInt(g.addrBits.W)))
    val out = Decoupled(new PFRequest(g))
    val dropped = Output(Bool())
  })
  val q = Module(new Queue(new PFRequest(g), depth))
  val recentLines = Reg(Vec(recent, UInt(g.lineBits.W)))
  val recentValid = RegInit(VecInit(Seq.fill(recent)(false.B)))
  val ptr = RegInit(0.U(log2Ceil(recent).W))

  val inLine = io.in.bits.addr >> g.offBits
  val dup = (recentLines zip recentValid).map { case (l, v) => v && l === inLine }.reduce(_ || _)
  val crosses = if (g.virtual) false.B else
    io.base.valid && ((io.in.bits.addr >> g.pageBits) =/= (io.base.bits >> g.pageBits))
  val drop = dup || crosses

  q.io.enq.valid := io.in.valid && !drop
  q.io.enq.bits := io.in.bits
  q.io.enq.bits.addr := Cat(inLine, 0.U(g.offBits.W))
  io.in.ready := q.io.enq.ready || drop
  io.dropped := io.in.valid && drop

  when (q.io.enq.fire) {
    recentLines(ptr) := inLine
    recentValid(ptr) := true.B
    ptr := ptr + 1.U
  }
  io.out <> q.io.deq
}

/** Helpers for building PC replacements at levels with no PC. Each prefetcher documents the
  * proxy it uses; these are the building blocks. */
object PCProxy {
  /** Fold an arbitrary value down to `w` bits with XOR. */
  def fold(x: UInt, w: Int): UInt = {
    val n = (x.getWidth + w - 1) / w
    (0 until n).map { i => x(math.min((i + 1) * w, x.getWidth) - 1, i * w) }.reduce(_ ^ _)
  }
  /** Address-region proxy: accesses in the same `regionBytes` region share a context. */
  def region(addr: UInt, regionBytes: Int, w: Int): UInt = fold(addr >> log2Ceil(regionBytes), w)
}

/** Saturating counter helpers. */
object Sat {
  def inc(x: UInt, max: Int): UInt = Mux(x >= max.U, max.U, x + 1.U)
  def dec(x: UInt): UInt = Mux(x === 0.U, 0.U, x - 1.U)
  def add(x: UInt, d: SInt, max: Int): UInt = {
    val r = x.zext +& d
    Mux(r < 0.S, 0.U, Mux(r > max.S, max.U, r.asUInt))(x.getWidth - 1, 0)
  }
}

/** A set-associative SyncReadMem whose ways are written individually. Same read/write API as
  * SyncReadMem[Vec[T]], but each way is stored as a flat UInt, so the write mask is one bit per
  * way. (A Vec of Bundles gets a bit-granular mask from firtool, which Chipyard's MacroCompiler
  * cannot handle for wide rows.) */
class WayMem[T <: Data](sets: Int, ways: Int, gen: T) {
  private val w = gen.getWidth
  private val mem = SyncReadMem(sets, Vec(ways, UInt(w.W)))
  def read(addr: UInt, en: Bool): Vec[T] = VecInit(mem.read(addr, en).map(_.asTypeOf(gen)))
  def write(addr: UInt, data: Vec[T], mask: Seq[Bool]): Unit =
    mem.write(addr, VecInit(data.map(_.asUInt)), mask)
}
object WayMem {
  def apply[T <: Data](sets: Int, gen: Vec[T]): WayMem[T] = new WayMem(sets, gen.length, gen.head)
}
