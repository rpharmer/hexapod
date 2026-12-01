#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY: identity-bound complete raw-label storage. This removes neither
// old labels nor explanations. It is not a fixed-capacity online filter.
class OriginalFaultHistory {
    std::vector<uint64_t> ids_;
    std::vector<uint8_t> values_;
public:
    size_t size()const{return ids_.size();}
    const auto& ids()const{return ids_;}
    const auto& values()const{return values_;}
    bool operator==(const OriginalFaultHistory&)const=default;
    static bool make(std::vector<uint64_t> ids,std::vector<uint8_t> values,OriginalFaultHistory& result){
        if(ids.size()!=values.size())return false;
        for(size_t i=0;i<ids.size();++i)if(!ids[i]||(i&&ids[i]<=ids[i-1])||values[i]>1)return false;
        OriginalFaultHistory next;next.ids_=std::move(ids);next.values_=std::move(values);result=std::move(next);return true;
    }
    static bool fromBits(const std::vector<uint64_t>& ids,uint64_t bits,OriginalFaultHistory& result){
        if(ids.size()>64||(ids.size()<64&&(bits>>ids.size())))return false;
        std::vector<uint8_t> values;for(size_t i=0;i<ids.size();++i)values.push_back((bits>>i)&1);
        return make(ids,std::move(values),result);
    }
    bool toBits(uint64_t& result)const{
        if(size()>64)return false;
        uint64_t bits=0;for(size_t i=0;i<size();++i)bits|=uint64_t(values_[i])<<i;result=bits;return true;
    }
    bool prefix(size_t count,OriginalFaultHistory& result)const{
        if(count>size())return false;
        return make({ids_.begin(),ids_.begin()+count},{values_.begin(),values_.begin()+count},result);
    }
    // Join a candidate's original prefix to the COMPLETE reference suffix.
    // Identities, not position alone, determine which historical labels join.
    static bool splice(const OriginalFaultHistory& prefix,const OriginalFaultHistory& reference,OriginalFaultHistory& result){
        if(prefix.size()>reference.size())return false;
        auto values=reference.values_;
        for(size_t i=0;i<prefix.size();++i){if(prefix.ids_[i]!=reference.ids_[i])return false;values[i]=prefix.values_[i];}
        return make(reference.ids_,std::move(values),result);
    }
    bool logPrior(double probability,double& result)const{
        if(!std::isfinite(probability)||probability<0||probability>1)return false;
        double value=0;
        // Preserve the legacy <=64 accumulation order and log(1-p) arithmetic.
        for(uint8_t bad:values_){const double p=bad?probability:1-probability;
            if(p==0){result=-INFINITY;return true;}value+=std::log(p);}
        if(!std::isfinite(value))return false;
        result=value;return true;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood
