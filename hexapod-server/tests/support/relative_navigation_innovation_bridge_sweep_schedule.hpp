#pragma once
#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>
namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY foundation, not connected to PG/PGAS. Choose one offset uniformly,
// independently of data, then visit non-overlapping original four-frame blocks.
// Different offsets expose every sliding block; initial frame zero is excluded.
inline size_t innovationBridgeSweepOffsets(size_t frames){return frames<4||frames>512?0:std::min(size_t(4),frames-3);}
inline bool innovationBridgeSweepStarts(size_t frames,size_t offset,std::vector<size_t>& result){
    if(offset>=innovationBridgeSweepOffsets(frames))return false;
    std::vector<size_t> next;
    for(size_t first=1+offset;first+3<=frames;first+=4)next.push_back(first);
    result=std::move(next);return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood
