#include "support/relative_navigation_original_fault_history.hpp"
#include <iostream>
#include <stdexcept>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
}
int main(){try{
    for(size_t n=0;n<=64;++n){std::vector<uint64_t> ids;for(size_t i=0;i<n;++i)ids.push_back(2*i+1);
        const uint64_t all=n==64?UINT64_MAX:(uint64_t(1)<<n)-1;
        for(uint64_t bits:std::vector<uint64_t>{0,all,all&0x5555555555555555ULL,all&0xaaaaaaaaaaaaaaaaULL}){
            cl::OriginalFaultHistory history;require(cl::OriginalFaultHistory::fromBits(ids,bits,history),"legacy history refused");
            uint64_t restored=91;require(history.toBits(restored)&&restored==bits,"legacy bit identity changed");
            for(double probability:{0.,.15,.5,1.}){double expected=0;
                for(size_t i=0;i<n;++i){const double p=(bits>>i)&1?probability:1-probability;
                    if(p==0){expected=-INFINITY;break;}expected+=std::log(p);}
                double actual=71;require(history.logPrior(probability,actual)&&actual==expected,"legacy prior arithmetic changed");}
            if(n<64){auto unchanged=history;require(!cl::OriginalFaultHistory::fromBits(ids,bits|(uint64_t(1)<<n),unchanged)&&unchanged==history,"spare high bit silently discarded");}
        }
    }
    std::vector<uint64_t> ids(512);std::vector<uint8_t> values(512);
    for(size_t i=0;i<512;++i){ids[i]=3*i+1;values[i]=i%2;}
    cl::OriginalFaultHistory reference;require(cl::OriginalFaultHistory::make(ids,values,reference),"512-label history invalid");
    uint64_t sentinel=71;require(!reference.toBits(sentinel)&&sentinel==71,"512-label conversion truncated history");
    for(size_t count:{size_t(0),size_t(1),size_t(63),size_t(64),size_t(65),size_t(255),size_t(511),size_t(512)}){
        cl::OriginalFaultHistory prefix,changed,joined;require(reference.prefix(count,prefix),"wide prefix failed");
        auto prefix_values=prefix.values();for(auto& v:prefix_values)v=1-v;
        require(cl::OriginalFaultHistory::make(prefix.ids(),prefix_values,changed)&&cl::OriginalFaultHistory::splice(changed,reference,joined),"wide suffix splice failed");
        require(joined.ids()==ids&&joined.size()==512,"wide splice lost persistent IDs");
        for(size_t i=0;i<512;++i)require(joined.values()[i]==(i<count?1-values[i]:values[i]),"wide splice lost an old or future label");
    }
    auto bad_ids=ids;bad_ids[64]=bad_ids[63];auto unchanged=reference;
    require(!cl::OriginalFaultHistory::make(bad_ids,values,unchanged)&&unchanged==reference,"duplicate identity did not reject atomically");
    auto bad_values=values;bad_values[511]=2;
    require(!cl::OriginalFaultHistory::make(ids,bad_values,unchanged)&&unchanged==reference,"non-Boolean label accepted");
    bad_ids=ids;bad_ids[0]=2;cl::OriginalFaultHistory stale,prefix;
    require(cl::OriginalFaultHistory::make(bad_ids,values,stale)&&stale.prefix(65,prefix),"stale control invalid");
    require(!cl::OriginalFaultHistory::splice(prefix,reference,unchanged)&&unchanged==reference,"stale prefix joined by index only");
    require(!reference.prefix(513,unchanged)&&unchanged==reference,"oversized prefix changed history");
    require(!cl::OriginalFaultHistory::fromBits(ids,0,unchanged)&&unchanged==reference,"wide history silently reduced to 64");
    double prior=71;require(!reference.logPrior(NAN,prior)&&prior==71,"invalid prior altered output");
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"labels_preserved\":512,\"sampler_generalized\":false,\"production_connected\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<"original fault history: "<<e.what()<<'\n';return 1;}}
