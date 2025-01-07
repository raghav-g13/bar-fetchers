package barf

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.{Field, Parameters}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.util._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.subsystem.{CacheBlockBytes}

case class BridgePrefetcherParams() extends CanInstantiatePrefetcher {
  def desc = "Bridge Prefetcher"
  def instantiate()(implicit p: Parameters) = Module(new BridgePrefetcher()(p))
}

class BridgePrefetcher(implicit p: Parameters) extends AbstractPrefetcher()(p) {
  withClockAndReset(clock, reset) {
    
    val dupl_io = Wire(new firechip.bridgeinterfaces.PrefetcherIO(p(CacheBlockBytes)))
    val impl = CustomBridge(clock, dupl_io, reset.asBool, p(CacheBlockBytes))
    
    dupl_io.snoop.valid := io.snoop.valid
    dupl_io.snoop.bits.write := io.snoop.bits.write
    dupl_io.snoop.bits.address := io.snoop.bits.address
    // dupl_io.snoop.write := io.snoop.write
    // dupl_io.snoop.address := io.snoop.address
    
    io.request.bits.write := dupl_io.request.bits.write
    io.request.bits.address := dupl_io.request.bits.address
    io.request.valid := dupl_io.request.valid
    dupl_io.request.ready := io.request.ready
    
    io.hit := dupl_io.hit

  }
}