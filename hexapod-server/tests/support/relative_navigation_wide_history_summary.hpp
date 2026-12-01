#pragma once
#include "relative_navigation_wide_history_pg.hpp"
#include "relative_navigation_block_summary.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
struct WideHistoryPosterior {
    BlockPosterior state;std::vector<double> label_probability;std::vector<BlockMetric> label_diagnostics;
    bool computed{};
};
inline WideHistoryPosterior summarizeWideHistory(const std::vector<std::vector<WideHistoryPgRecord>>& chains,
        const std::vector<uint64_t>& ids){
    WideHistoryPosterior out;
    if(chains.size()<2||chains.front().size()<64)return out;
    const size_t count=chains.front().size(),total=chains.size()*count;
    std::vector<std::vector<BlockRecord>> packed(chains.size());
    for(size_t c=0;c<chains.size();++c){if(chains[c].size()!=count)return out;
        for(const auto& record:chains[c]){
            if(record.labels.ids()!=ids)return out;
            BlockRecord next;next.mean=record.mean;next.covariance=record.covariance;next.node=record.node;
            if(ids.size()<=64&&!record.labels.toBits(next.labels))return out;
            packed[c].push_back(next);
        }
    }
    // Existing exact state/model mixture arithmetic needs no fault bitmask.
    // For wide labels pack ONLY state/model fields; complete labels stay in
    // the original records and are summarized separately, never truncated.
    out.state=summarizeBlocks(std::move(packed),6,ids.size()<=64?ids.size():0);
    if(!out.state.computed)return out;
    out.label_probability.assign(ids.size(),0);out.label_diagnostics.resize(ids.size());
    for(const auto& chain:chains)for(const auto& record:chain)
        for(size_t i=0;i<ids.size();++i)out.label_probability[i]+=double(record.labels.values()[i])/total;
    for(size_t i=0;i<ids.size();++i){std::vector<std::vector<double>> values(chains.size());
        for(size_t c=0;c<chains.size();++c)for(const auto& record:chains[c])values[c].push_back(record.labels.values()[i]);
        out.label_diagnostics[i]=blockMetric(values);
    }
    out.computed=true;return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
