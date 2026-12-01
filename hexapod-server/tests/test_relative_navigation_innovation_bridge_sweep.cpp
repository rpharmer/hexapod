#include "support/relative_navigation_innovation_bridge_sweep_schedule.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
size_t checks{};void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
constexpr size_t states=96;
using Row=std::array<double,states>;
using Kernel=std::array<Row,states>;
constexpr std::array<double,6> model_prior{.10,.20,.10,.25,.15,.20};
constexpr std::array<double,4> p{.2,.35,.6,.7};
double logLikelihood(size_t state){const size_t model=state/16,bits=state%16;double sum=0;
    for(size_t i=0;i<4;++i)sum+=(bits>>i&1)*(i+1)*.4;
    return -.3*std::pow(sum-.3*double(model+1),2)+.4*std::sin(sum*double(model+1));
}
double prior(size_t state){double value=model_prior[state/16];
    for(size_t i=0;i<4;++i)value*=state>>i&1?p[i]:1-p[i];
    return value;
}
// Exact finite analogue of composing individually corrected conditional-prior
// moves, THEN current-path model Gibbs. This does not qualify fusion likelihoods.
Kernel kernel(size_t moves,bool stale_likelihood){Kernel result{};
    for(size_t initial=0;initial<states;++initial){Row row{};row[initial]=1;
        for(size_t bit=0;bit<moves;++bit){Row next{};
            for(size_t current=0;current<states;++current)if(row[current]){
                for(size_t value=0;value<2;++value){const size_t proposed=(current&~(size_t(1)<<bit))|(value<<bit);
                    const double probability=value?p[bit]:1-p[bit];
                    const double accept=std::exp(std::min(0.,logLikelihood(proposed)-logLikelihood(stale_likelihood?initial:current)));
                    next[proposed]+=row[current]*probability*accept;next[current]+=row[current]*probability*(1-accept);
                }
            }row=next;
        }
        for(size_t current=0;current<states;++current)if(row[current]){double sum=0;std::array<double,6> conditional{};
            for(size_t model=0;model<6;++model){conditional[model]=model_prior[model]*std::exp(logLikelihood(16*model+current%16));sum+=conditional[model];}
            for(size_t model=0;model<6;++model)result[initial][16*model+current%16]+=row[current]*conditional[model]/sum;
        }
    }return result;
}
double stationaryError(const Kernel& kernel,const Row& target){Row actual{};
    for(size_t i=0;i<states;++i){double sum=0;
        for(size_t j=0;j<states;++j){require(kernel[i][j]>=0&&std::isfinite(kernel[i][j]),"invalid finite sweep transition");sum+=kernel[i][j];actual[j]+=target[i]*kernel[i][j];}
        require(std::abs(sum-1)<1e-13,"finite sweep transition not normalized");
    }
    double error=0;for(size_t j=0;j<states;++j)error=std::max(error,std::abs(actual[j]-target[j]));return error;
}
}
int main(){try{
    for(size_t frames:{4U,5U,8U,16U,512U}){std::vector<size_t> visits(frames-3),coverage(frames+1);
        for(size_t offset=0;offset<cl::innovationBridgeSweepOffsets(frames);++offset){std::vector<size_t> starts;
            require(cl::innovationBridgeSweepStarts(frames,offset,starts)&&!starts.empty(),"valid sweep schedule rejected");
            for(size_t i=0;i<starts.size();++i){const auto first=starts[i];require(first>=1&&first+3<=frames,"sweep touches initial/future coordinates");
                require(!i||first==starts[i-1]+4,"sweep contains overlapping/skipped tiling blocks");
                ++visits.at(first-1);for(size_t f=first;f<first+4;++f)++coverage.at(f);
            }
        }
        require(std::all_of(visits.begin(),visits.end(),[](size_t n){return n==1;}),"offset mixture does not expose every sliding block exactly once");
        require(coverage[0]==0&&std::all_of(coverage.begin()+1,coverage.end(),[](size_t n){return n>0;}),"sweep leaves original process coordinate unreachable");
        std::vector<size_t> sentinel{771};
        require(!cl::innovationBridgeSweepStarts(frames,cl::innovationBridgeSweepOffsets(frames),sentinel)&&sentinel==std::vector<size_t>{771},"invalid offset not transactional");
    }
    for(size_t frames:{0U,1U,3U,513U}){std::vector<size_t> sentinel{771};
        require(!cl::innovationBridgeSweepStarts(frames,0,sentinel)&&sentinel==std::vector<size_t>{771},"unsupported sweep horizon accepted");}
    Row target{};double sum=0;for(size_t i=0;i<states;++i){target[i]=prior(i)*std::exp(logLikelihood(i));sum+=target[i];}
    for(double& value:target)value/=sum;
    Kernel mixed{};double worst=0;
    for(size_t offset=0;offset<4;++offset){std::vector<size_t> starts;require(cl::innovationBridgeSweepStarts(16,offset,starts),"finite schedule invalid");
        const auto k=kernel(starts.size(),false);const double error=stationaryError(k,target);worst=std::max(worst,error);
        require(error<1e-13,"current-path sequential MH/model Gibbs changes target");
        for(size_t i=0;i<states;++i)for(size_t j=0;j<states;++j)mixed[i][j]+=k[i][j]/4;
    }
    require(stationaryError(mixed,target)<1e-13,"random-offset composition changes target");
    const double wrong=stationaryError(kernel(4,true),target);
    require(wrong>1e-5,"stale-likelihood sweep negative control failed to detect wrong target");
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"finite_states\":96,\"maximum_stationarity_error\":"<<worst
        <<",\"stale_likelihood_negative_control_error\":"<<wrong<<",\"sampler_connected\":false,\"production_connected\":false}\n";
    return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
