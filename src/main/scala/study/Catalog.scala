package barf.study

/** Every ported prefetcher with its default parameters, for tests and sweeps. */
object StudyCatalog {
  def all: Seq[StudyPrefetcherParams] = Seq(
    NextLineParams(),
    // L1D
    IPStrideParams(),
    IPCPParams(),
    BertiParams(),
    GBertiParams(),
    BertiGOParams(),
    EDPParams(),
    SMSParams(),
    BingoParams(),
    MLOPParams(),
    // L2
    BOPParams(),
    AMPMParams(),
    SPPParams(SPPConfig.spp.copy(issueLowTier = true)),   // faithful defaults issue too little; see STUDY.md
    SPPPPFParams(),
    PythiaParams(),
    // LLC
    ANeLinParams(),
    BingoPlusParams()
  )
}
