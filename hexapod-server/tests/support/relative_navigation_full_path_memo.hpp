#pragma once
#include "relative_navigation_original_fault_history.hpp"
#include <algorithm>
#include <bit>
#include <vector>

namespace test_local::relative_navigation::conditional_likelihood {
enum class FullPathMemoStatus {Valid,OutsideDomain,Invalid};
struct FullPathMemoValue {FullPathMemoStatus status{FullPathMemoStatus::Invalid};double log_likelihood{};};
// TEST ONLY. Memoize COMPLETE immutable-family targets, never a prefix ratio.
// The two-entry LRU keeps the most recently evaluated reference/proposal.
// No Gaussian boundary, changed path or different owner may reuse a value.
class FullPathLikelihoodMemo {
    struct Entry {size_t model{};std::vector<double> input;OriginalFaultHistory labels;FullPathMemoValue value;};
    const void* owner_{};size_t dimension_{};std::vector<uint64_t> ids_;bool valid_{};
    std::vector<Entry> entries_;
    bool validKey(const void* owner,size_t model,const std::vector<double>& input,const OriginalFaultHistory& labels)const{
        if(!valid_||owner!=owner_||model>=6||input.size()!=dimension_||labels.ids()!=ids_)return false;
        return std::all_of(input.begin(),input.end(),[](double x){return std::isfinite(x);});
    }
    static bool sameInput(const std::vector<double>& a,const std::vector<double>& b){
        if(a.size()!=b.size())return false;
        for(size_t i=0;i<a.size();++i)if(std::bit_cast<uint64_t>(a[i])!=std::bit_cast<uint64_t>(b[i]))return false;
        return true;
    }
    size_t locate(size_t model,const std::vector<double>& input,const OriginalFaultHistory& labels)const{
        for(size_t i=0;i<entries_.size();++i)if(entries_[i].model==model&&entries_[i].labels==labels&&sameInput(entries_[i].input,input))return i;
        return entries_.size();
    }
public:
    FullPathLikelihoodMemo(const void* owner,size_t dimension,std::vector<uint64_t> ids):owner_(owner),dimension_(dimension),ids_(std::move(ids)){
        valid_=owner_&&dimension_>0;
        for(size_t i=0;i<ids_.size();++i)valid_=valid_&&ids_[i]>0&&(!i||ids_[i]>ids_[i-1]);
        entries_.reserve(2);
    }
    bool valid()const{return valid_;}
    bool find(const void* owner,size_t model,const std::vector<double>& input,const OriginalFaultHistory& labels,FullPathMemoValue& result){
        if(!validKey(owner,model,input,labels))return false;
        const size_t at=locate(model,input,labels);if(at==entries_.size())return false;
        result=entries_[at].value;std::rotate(entries_.begin(),entries_.begin()+at,entries_.begin()+at+1);return true;
    }
    bool remember(const void* owner,size_t model,const std::vector<double>& input,const OriginalFaultHistory& labels,FullPathMemoValue value){
        if(!validKey(owner,model,input,labels)||!std::isfinite(value.log_likelihood)||
           (value.status!=FullPathMemoStatus::Valid&&value.status!=FullPathMemoStatus::OutsideDomain)||
           (value.status==FullPathMemoStatus::OutsideDomain&&value.log_likelihood!=0))return false;
        const size_t at=locate(model,input,labels);
        if(at!=entries_.size()){
            const auto old=entries_[at].value;
            if(old.status!=value.status||std::bit_cast<uint64_t>(old.log_likelihood)!=std::bit_cast<uint64_t>(value.log_likelihood))return false;
            std::rotate(entries_.begin(),entries_.begin()+at,entries_.begin()+at+1);return true;
        }
        // Construct copies before modifying the cache; subsequent moves use
        // its reserved storage. A failed allocation cannot evict a valid key.
        Entry next{model,input,labels,value};
        if(entries_.size()==2)entries_.pop_back();
        entries_.insert(entries_.begin(),std::move(next));return true;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood
