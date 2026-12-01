#include "support/relative_navigation_full_path_memo.hpp"
#include <future>
#include <iostream>
#include <stdexcept>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
cl::OriginalFaultHistory labels(const std::vector<uint64_t>& ids,size_t toggle=512){
    std::vector<uint8_t> values(ids.size());for(size_t i=0;i<values.size();++i)values[i]=i%2;
    if(toggle<values.size())values[toggle]^=1;
    cl::OriginalFaultHistory out;if(!cl::OriginalFaultHistory::make(ids,values,out))throw std::runtime_error("invalid test labels");return out;
}
double target(size_t model,const std::vector<double>& input,const cl::OriginalFaultHistory& history){
    double value=-double(model);
    for(size_t i=0;i<input.size();++i)value-=(i+1)*input[i]*input[i];
    for(size_t i=0;i<history.size();++i)value-=double(i+1)*history.values()[i];
    return value;
}
size_t referenceProposalSequence(const void* owner,size_t variant){
    size_t count=0;const auto check=[&](bool ok){++count;if(!ok)throw std::runtime_error("complete reference/proposal memo sequence changed target");};
    std::vector<uint64_t> ids(512);for(size_t i=0;i<ids.size();++i)ids[i]=i+1;
    auto history=labels(ids);std::vector<double> input(1026);size_t model=variant%6;
    cl::FullPathLikelihoodMemo memo(owner,input.size(),ids);
    check(memo.remember(owner,model,input,history,{cl::FullPathMemoStatus::Valid,target(model,input,history)}));
    for(size_t stage=1;stage<=256;++stage){
        cl::FullPathMemoValue found;
        check(memo.find(owner,model,input,history,found)&&found.status==cl::FullPathMemoStatus::Valid&&found.log_likelihood==target(model,input,history));
        auto proposed=input;for(size_t i=0;i<2*stage;++i)proposed[i]=std::sin(double(i+stage+variant)*.73);
        const auto proposedLabels=labels(ids,stage-1);const size_t proposedModel=(model+1+variant)%6;
        const double value=target(proposedModel,proposed,proposedLabels);
        check(memo.remember(owner,proposedModel,proposed,proposedLabels,{cl::FullPathMemoStatus::Valid,value}));
        if(stage%2){input=std::move(proposed);history=proposedLabels;model=proposedModel;}
        check(memo.find(owner,model,input,history,found)&&found.log_likelihood==target(model,input,history));
    }
    return count;
}
}
int main(){try{
    int owner=0,other=0;std::vector<uint64_t> ids(512);for(size_t i=0;i<ids.size();++i)ids[i]=i+1;
    auto history=labels(ids);std::vector<double> input(1026);for(size_t i=0;i<input.size();++i)input[i]=double(i)*.01;
    cl::FullPathLikelihoodMemo memo(&owner,input.size(),ids);cl::FullPathMemoValue out{cl::FullPathMemoStatus::Invalid,771};
    require(memo.valid()&&!memo.find(&owner,0,input,history,out)&&out.log_likelihood==771,"empty miss mutated result");
    const cl::FullPathMemoValue value{cl::FullPathMemoStatus::Valid,-12.25};
    require(memo.remember(&owner,0,input,history,value)&&memo.find(&owner,0,input,history,out)&&out.log_likelihood==value.log_likelihood,"complete point did not hit");
    for(size_t bit:{0U,63U,64U,511U})require(!memo.find(&owner,0,input,labels(ids,bit),out),"changed raw label aliased complete point");
    auto changed=input;changed.back()=std::nextafter(changed.back(),INFINITY);
    require(!memo.find(&owner,0,changed,history,out),"changed suffix bit aliased complete point");
    changed=input;changed[0]=-0.;require(!memo.find(&owner,0,changed,history,out),"signed zero aliased bit-exact key");
    require(!memo.find(&other,0,input,history,out)&&!memo.remember(&other,0,input,history,value),"wrong immutable-family owner reused point");
    require(!memo.find(&owner,1,input,history,out),"wrong model reused point");
    require(!memo.remember(&owner,0,input,history,{cl::FullPathMemoStatus::Valid,-12.2500001})&&memo.find(&owner,0,input,history,out)&&out.log_likelihood==-12.25,"conflicting exact target overwrote prior value");
    auto stale=ids;stale.back()+=1;
    require(!memo.find(&owner,0,input,labels(stale),out),"stale raw ID aliased full history");
    auto shorter=input;shorter.pop_back();require(!memo.find(&owner,0,shorter,history,out),"prefix key reused complete target");
    require(memo.remember(&owner,1,input,history,value)&&memo.find(&owner,0,input,history,out)&&memo.remember(&owner,2,input,history,value),"LRU setup failed");
    require(!memo.find(&owner,1,input,history,out)&&memo.find(&owner,0,input,history,out)&&memo.find(&owner,2,input,history,out),"two-entry LRU evicted current reference");
    require(memo.remember(&owner,3,input,history,{cl::FullPathMemoStatus::OutsideDomain,0})&&memo.find(&owner,3,input,history,out)&&out.status==cl::FullPathMemoStatus::OutsideDomain,"domain-zero target was not retained exactly");
    for(auto invalid:{cl::FullPathMemoValue{cl::FullPathMemoStatus::Invalid,0},cl::FullPathMemoValue{cl::FullPathMemoStatus::Valid,NAN},
                     cl::FullPathMemoValue{cl::FullPathMemoStatus::OutsideDomain,1}})
        require(!memo.remember(&owner,4,input,history,invalid),"invalid target was cached");
    changed=input;changed[17]=NAN;require(!memo.remember(&owner,4,changed,history,value)&&!memo.find(&owner,4,changed,history,out),"non-finite key accepted");
    require(!memo.remember(&owner,6,input,history,value),"out-of-range root cached");
    cl::FullPathLikelihoodMemo badOwner(nullptr,input.size(),ids),badDimension(&owner,0,ids),badIds(&owner,input.size(),{1,1});
    require(!badOwner.valid()&&!badDimension.valid()&&!badIds.valid(),"malformed memo scope accepted");
    for(size_t v=0;v<8;++v)checks+=referenceProposalSequence(&owner,v);
    std::vector<std::future<size_t>> futures;
    for(size_t v=0;v<4;++v)futures.push_back(std::async(std::launch::async,[&owner,v]{return referenceProposalSequence(&owner,v);}));
    for(auto& f:futures)checks+=f.get();
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"maximum_entries\":2,\"complete_identity_only\":true,\"production_connected\":false}\n";
    return 0;
}catch(const std::exception& e){std::cerr<<"full-path memo: "<<e.what()<<'\n';return 1;}}
