#pragma once
#include "practical_block_episode.hpp"

namespace practical_local::tail::block {
// Actual rank quantiles from the prospectively frozen 6144-run development
// calibration split. These are prepared DATA, not fabricated calibration
// samples and not new runs. The JSON mirror/source archive is checksum-bound
// by the one-shot runner. Evaluation data were not used to choose thresholds.
inline constexpr uint64_t kReferenceSignature=4505889458552089144ULL;
inline constexpr std::array<std::array<double,3>,3> kCalibrationQuantiles{{
    {1.383647055608255,2.0801773166604249,2.0801773166604249},
    {1.554571260603625,2.5430720022460136,2.6153418809469957},
    {1.4331653500503458,2.6482562807648193,3.5710694878461777}}};
inline OutputRegions prepared(const Density& shape){
    if(shape.signature()!=kReferenceSignature)throw std::runtime_error("prepared calibration model mismatch");
    std::array<OutputRegions,3> group;
    for(size_t k=0;k<3;++k){const QuantileRecord record{kReferenceSignature,context(),JointScore::BlockMaximum,k+1,2048,1947,kCalibrationQuantiles[k]};
        group[k]=OutputRegions::restore(shape,record,context());if(!group[k].available())throw std::runtime_error("prepared calibration scope mismatch");}
    const auto result=OutputRegions::envelope(group);if(!result.available())throw std::runtime_error("prepared envelope incomplete");return result;
}
} // namespace practical_local::tail::block
