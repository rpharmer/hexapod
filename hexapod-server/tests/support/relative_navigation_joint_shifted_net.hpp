#pragma once
#include "relative_navigation_shared_coverage.hpp"
#include <nlohmann/json.hpp>
#include <map>
#include <set>

namespace test_local::relative_navigation::conditional_likelihood {
struct JointProposalNet {
    bool valid{};std::vector<std::vector<uint32_t>> words;
    explicit JointProposalNet(const nlohmann::json& raw){try{
        if(raw.at("schema_version")!=1||raw.at("grid_id")!="joint-Sobol-103x64-v1"||raw.at("dimensions")!=103||
           raw.at("base_points")!=64||raw.at("bits")!=30||raw.at("random_scramble")!=false)return;
        if(!raw.at("words").is_array()||raw.at("words").size()!=64)return;
        std::set<uint32_t> first;
        for(const auto& row:raw.at("words")){if(!row.is_array()||row.size()!=103)return;std::vector<uint32_t> next;
            for(const auto& word:row){if(!word.is_number_unsigned())return;const auto v=word.get<uint64_t>();
                if(v>=(uint64_t(1)<<30))return;
                next.push_back(uint32_t(v));}
            if(!first.insert(next.front()).second)return;
            words.push_back(std::move(next));}
        valid=true;
    }catch(const std::exception&){valid=false;}}
};
// Random shift is the only RNG here. Words inside a stratum's net are
// dependent, so ordinary within-stratum Monte Carlo SE is not available.
class JointShiftedNetRandom {
    const JointProposalNet* grid_{};shared_coverage::Random shift_;
    struct Stratum {std::vector<uint64_t> shifts;size_t next{};};
    std::map<size_t,Stratum> strata_;Stratum* active_{};size_t row_{},coordinate_{};
public:
    size_t words{},net_words{};static constexpr size_t maximum=1<<20;
    static constexpr bool correlated_net=true;
    JointShiftedNetRandom(const JointProposalNet& grid,uint64_t seed):grid_(&grid),shift_{seed}{}
    void beginPair(size_t component){
        if(!grid_->valid)throw std::runtime_error("invalid joint proposal net");
        auto& s=strata_[component];
        if(s.shifts.empty())for(size_t j=0;j<103;++j){if(words==maximum)throw std::runtime_error("joint net shift budget");
            ++words;s.shifts.push_back(shift_.bits()>>12);}
        if(s.next>=64)throw std::runtime_error("joint net row budget");
        active_=&s;row_=s.next++;coordinate_=0;
    }
    uint64_t bits(){
        if(!active_||coordinate_>=103)throw std::runtime_error("joint net coordinate budget");
        const uint64_t value=(uint64_t(grid_->words[row_][coordinate_])<<22)^active_->shifts[coordinate_];
        ++coordinate_;++net_words;
        return (value<<12)|(uint64_t(1)<<11); // exact midpoint of 52-bit cell
    }
    double uniform(){return double(bits()>>11)*0x1.0p-53;}
    double normal(){return std::sqrt(-2*std::log1p(-uniform()))*std::cos(2*shared_coverage::pi*uniform());}
};
} // namespace test_local::relative_navigation::conditional_likelihood
