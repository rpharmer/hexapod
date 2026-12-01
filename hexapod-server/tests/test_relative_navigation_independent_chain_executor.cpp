#include "support/relative_navigation_independent_chain_executor.hpp"
#include <atomic>
#include <barrier>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void require(bool ok,const char* reason){++checks;if(!ok)throw std::runtime_error(reason);}
struct Chain {uint64_t state{};std::vector<uint64_t> path;bool operator==(const Chain&)const=default;};
Chain chain(size_t index){Chain out;out.state=0x19281932512ULL^(index*0x9e3779b97f4a7c15ULL);
    for(size_t i=0;i<4096;++i){out.state^=out.state<<13;out.state^=out.state>>7;out.state^=out.state<<17;out.path.push_back(out.state);}
    return out;
}
}
int main(){try{
    std::array<Chain,4> serial;for(size_t i=0;i<4;++i)serial[i]=chain(i);
    for(size_t repeat=0;repeat<16;++repeat){std::array<Chain,4> parallel;
        cl::runIndependentFourChains<Chain>(chain,parallel);
        require(parallel==serial,"parallel executor changed original chain/RNG ordering");
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4096;++j)require(parallel[i].path[j]==serial[i].path[j],"parallel path changed");
    }
    std::barrier ready(4);std::array<size_t,4> ordered{};
    cl::runIndependentFourChains<size_t>([&](size_t index){ready.arrive_and_wait();return 3-index;},ordered);
    require(ordered==std::array<size_t,4>{3,2,1,0},"jobs were not concurrent/original result order changed");
    for(size_t fail=0;fail<4;++fail){std::atomic<unsigned> completed{};std::array<Chain,4> out=serial;bool rejected=false;
        try{cl::runIndependentFourChains<Chain>([&](size_t index){completed.fetch_or(1U<<index);
            if(index==fail)throw std::runtime_error("deliberate chain failure");
            return chain(index);},out);}
        catch(const std::runtime_error& error){rejected=std::string(error.what())=="deliberate chain failure";}
        require(rejected&&out==serial,"failed independent chain published partial results/lost exception");
        require(completed.load()==15,"executor failed to wait for every independent job");
    }
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"bitwise_path_comparisons\":262144,\"fusion_sampler_connected\":false,\"production_connected\":false}\n";
    return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
