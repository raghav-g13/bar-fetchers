package barf.study

import org.chipsalliance.cde.config.{Config}
import freechips.rocketchip.rocket.{BuildHellaCache}

/** L1D prefetcher in front of the Rocket HellaCache (trains on core loads/stores, with PC).
  * tileIds = None applies to every Rocket tile. */
class WithStudyRocketL1DPrefetcher(params: StudyPrefetcherParams, tileIds: Option[Seq[Int]] = None) extends Config((site, here, up) => {
  case BuildHellaCache => StudyHellaCacheWrapperFactory(tileIds, params, up(BuildHellaCache))
})

/** "L2" prefetcher: trains on a tile's L1D misses at the tile master port and prefetches into the
  * next cache level. Needs chipyard.config.WithStudyTilePortPrefetchers to insert the port adapters. */
class WithStudyL2Prefetcher(params: StudyPrefetcherParams) extends Config((site, here, up) => {
  case StudyTilePortPrefetcherKey => up(StudyTilePortPrefetcherKey).copy(
    select = (s: String) => if (s.contains("DCache") && !s.contains("MMIO")) Some(params) else up(StudyTilePortPrefetcherKey).select(s))
})

/** "LLC" prefetcher: trains on a cluster L2's misses at the cluster master port and prefetches into
  * the system LLC. Needs chipyard.config.WithStudyClusterPortPrefetchers. */
class WithStudyLLCPrefetcher(params: StudyPrefetcherParams) extends Config((site, here, up) => {
  case StudyClusterPortPrefetcherKey => up(StudyClusterPortPrefetcherKey).copy(
    select = (s: String) => if (s.contains("InclusiveCache")) Some(params) else up(StudyClusterPortPrefetcherKey).select(s))
})

/** L1D prefetcher inside BOOM's D$ (v3 and v4). Trains on LSU requests with physical addresses
  * and uop PCs; prefetches stay within the page. */
case object BoomStudyL1DPrefetcherKey extends org.chipsalliance.cde.config.Field[Option[StudyPrefetcherParams]](None)

class WithStudyBoomL1DPrefetcher(params: StudyPrefetcherParams) extends Config((site, here, up) => {
  case BoomStudyL1DPrefetcherKey => Some(params)
})
