#include "support/relative_navigation_wide_prefix_replay.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include <fstream>
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace rn=test_local::relative_navigation;
using json=nlohmann::json;
namespace {
size_t checks{},comparisons{};void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
cl::ContinuousInputSettings settings(){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;}
void equal(const cl::WideChronologicalResult& a,const cl::WideChronologicalResult& b){++comparisons;
    require(a.status==b.status,"incremental/restart domain status mismatch");if(a.status==cl::BlockPointStatus::OutsideDomain)return;
    require(a.status==cl::BlockPointStatus::Valid&&a.log_likelihood==b.log_likelihood&&a.mean==b.mean&&a.covariance==b.covariance,
        "incremental likelihood/current Gaussian differs from complete restart");}
cl::OriginalFaultHistory labels(const std::vector<uint64_t>& ids,bool alternate){cl::OriginalFaultHistory out;
    std::vector<uint8_t> bits(ids.size());for(size_t i=0;i<bits.size();++i)bits[i]=alternate?i%2:0;
    require(cl::OriginalFaultHistory::make(ids,bits,out),"label construction invalid");return out;}
void negativeControls(const cl::WidePrefixReplay& replay,const cl::ContinuousInputSettings& s,const cl::SharedInputScenario& scenario,
        const cl::Node& node,const sc::Fixture& fixture,const std::vector<double>& input,const cl::OriginalFaultHistory& all){
    cl::WidePrefixSnapshot first,at4;require(replay.start({input.begin(),input.begin()+replay.dimensionAt(0)},first)==cl::BlockPointStatus::Valid,"negative start");
    cl::OriginalFaultHistory b4,b6;require(all.prefix(replay.idsAt(4).size(),b4)&&all.prefix(replay.idsAt(6).size(),b6),"negative labels");
    require(replay.extend(first,4,{input.begin(),input.begin()+replay.dimensionAt(4)},b4,at4)==cl::BlockPointStatus::Valid,"negative prefix");
    auto sentinel=at4;const auto expected=replay.output(sentinel);auto changed=std::vector<double>(input.begin(),input.begin()+replay.dimensionAt(6));changed[0]+=.01;
    require(replay.extend(at4,6,changed,b6,sentinel)==cl::BlockPointStatus::Invalid,"changed old inputs reused a stale cache");equal(expected,replay.output(sentinel));
    changed.assign(input.begin(),input.begin()+replay.dimensionAt(6));changed.back()=NAN;
    require(replay.extend(at4,6,changed,b6,sentinel)==cl::BlockPointStatus::Invalid,"NaN extension became domain zero");equal(expected,replay.output(sentinel));
    auto changed_bits=b6.values();changed_bits[0]=1-changed_bits[0];cl::OriginalFaultHistory stale;
    require(cl::OriginalFaultHistory::make(b6.ids(),changed_bits,stale),"stale label setup");
    require(replay.extend(at4,6,{input.begin(),input.begin()+replay.dimensionAt(6)},stale,sentinel)==cl::BlockPointStatus::Invalid,"changed folded label reused a stale cache");equal(expected,replay.output(sentinel));
    auto another_node=node;another_node.gain[0]+=.001;const cl::WidePrefixReplay other(s,scenario,another_node,fixture);
    require(other.extend(at4,6,{input.begin(),input.begin()+replay.dimensionAt(6)},b6,sentinel)==cl::BlockPointStatus::Invalid,"cache accepted by different model");equal(expected,replay.output(sentinel));
    require(other.output(at4).status==cl::BlockPointStatus::Invalid,"wrong-model cache exported as valid");
    const auto copy=replay;require(copy.extend(at4,6,{input.begin(),input.begin()+replay.dimensionAt(6)},b6,sentinel)==cl::BlockPointStatus::Valid,"immutable provider copy lost cache identity");
    auto future_fixture=fixture;future_fixture.records.back().packet.mean_rate[0]+=1000;
    const cl::WidePrefixReplay future(s,scenario,node,future_fixture);cl::WidePrefixSnapshot future_state;
    require(future.restart(4,{input.begin(),input.begin()+replay.dimensionAt(4)},b4,future_state)==cl::BlockPointStatus::Valid,"future-data control invalid");
    equal(expected,future.output(future_state));
    // Explicitly reproduce the tempting but invalid terminal-prefix cache:
    // retiring to frame 4 removes frame 3 needed by frame 5's overlap.
    require(at4.motion().knots.size()==2,"full declared frontier did not retain overlap position");
    cl::ConditionalMotionSeparator terminal,predicted;
    require(cl::retireConditionalMotionBefore(at4.motion(),sc::time(4),terminal)&&terminal.knots.size()==1,"terminal-prefix control invalid");
    std::array<double,10> noise{};require(replay.fixed().schedule().noise(5,input,noise),"control process noise");std::array<double,6> input_noise{};std::copy_n(noise.begin()+4,6,input_noise.begin());
    require(cl::advanceConditionalMotion(terminal,sc::nominal(5),input_noise,s,predicted),"control prediction");cl::ConditionalMotionExposure factor;
    require(!cl::prepareConditionalMotionExposure(predicted,node,fixture.records[4].packet,s.faults,factor),"collapsed terminal prefix unexpectedly supports the next overlapping exposure");
    // A complete old-input change is legal when replayed from its original law.
    changed.assign(input.begin(),input.begin()+replay.dimensionAt(6));changed[0]+=.01;
    require(replay.restart(6,changed,stale,sentinel)==cl::BlockPointStatus::Valid,"original-law restart incorrectly froze old uncertainty");
}
void contracts(){
    for(unsigned frames:{16U,64U,512U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps}){
        const auto fixture=sc::generate(frames,991123,profile);
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){auto s=settings();
            for(size_t k=0;k<6;++k)s.initial_motion_input_cross[0][k]=.002*sc::continuousLoading()[k][0];
            const cl::WidePrefixReplay replay(s,scenario,node,fixture);require(replay.valid(),"incremental fixture invalid");
            sc::Random random{981123};std::vector<double> input(replay.fixed().inputDimension());for(double& x:input)x=.1*random.normal();
            for(bool alternate:{false,true}){const auto all=labels(replay.fixed().ids(),alternate);cl::WidePrefixSnapshot state;
                require(replay.start({input.begin(),input.begin()+replay.dimensionAt(0)},state)==cl::BlockPointStatus::Valid,"initial Gaussian boundary invalid");
                for(size_t end=2;end<=frames;end+=2){cl::OriginalFaultHistory prefix;require(all.prefix(replay.idsAt(end).size(),prefix),"label prefix invalid");
                    const std::vector<double> u(input.begin(),input.begin()+replay.dimensionAt(end));cl::WidePrefixSnapshot next;
                    require(replay.extend(state,end,u,prefix,next)==cl::BlockPointStatus::Valid,"incremental extension invalid");
                    require(next.frame()==end&&next.input()==u&&next.labels()==prefix,"complete nonlinear/label prefix not preserved");
                    require(next.motion().knots.size()==(end==frames?1:2),"incorrect declared future frontier");
                    if(end>=4&&(frames<=64||end<=16||end==32||end==64||end==128||end==256||end==512)){
                        auto short_fixture=fixture;short_fixture.records.resize(end);const cl::WideChronologicalLikelihood restarted(s,scenario,node,short_fixture);
                        equal(restarted.evaluate(u,prefix),replay.output(next));
                        cl::WidePrefixSnapshot fresh;require(replay.restart(end,u,prefix,fresh)==cl::BlockPointStatus::Valid,"prefix restart invalid");equal(replay.output(fresh),replay.output(next));
                    }
                    state=std::move(next);
                }
                equal(replay.fixed().evaluate(input,all),replay.output(state));
                if(!alternate)negativeControls(replay,s,scenario,node,fixture,input,all);
            }
        }
    }
    std::cout<<json{{"passed",true},{"checks",checks},{"bitwise_comparisons",comparisons},{"maximum_frames",512},
        {"all_six_models_tested",true},{"overlap_loss_negative_control",true},{"sampler_connected",false},{"production_connected",false}}.dump()<<'\n';
}
void audit(const std::string& path){std::ifstream stream(path);require(bool(stream),"source unavailable");const json raw=json::parse(stream);const auto checked=cl::validatedCollapsedRecords(raw);(void)checked;
    const auto frames=cl::contextUnsigned(raw.at("steps")),seed=cl::contextUnsigned(raw.at("seed"));require(frames>=4&&frames<=64&&frames%2==0,"unsupported source horizon");
    require(raw.at("profile")=="drift"||raw.at("profile")=="missing","unsupported source profile");
    const auto fixture=sc::generate(unsigned(frames),seed,raw.at("profile")=="missing"?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);require(cl::contextMask(raw.at("stimulus_fnv1a64"))==fingerprint,"source stimulus mismatch");
    const auto s=settings();std::vector<cl::WidePrefixReplay> models;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){models.emplace_back(s,scenario,node,fixture);require(models.back().valid()&&raw.at("packet_ids")==json(models.back().fixed().ids()),"source identity mismatch");}
    size_t rows=0;
    for(const auto& chain:raw.at("temperature_traces"))for(const auto& row:chain.at("rows"))if(row.at("retained").get<bool>()){
        const auto input=row.at("cold_input_innovations").get<std::vector<double>>();const auto bits=cl::contextMask(row.at("cold_labels"));
        for(const auto& model:models){cl::OriginalFaultHistory all;require(cl::OriginalFaultHistory::fromBits(model.fixed().ids(),bits,all),"captured labels invalid");
            cl::WidePrefixSnapshot state;const auto status=model.start({input.begin(),input.begin()+model.dimensionAt(0)},state);
            if(status==cl::BlockPointStatus::OutsideDomain){require(model.fixed().evaluate(input,all).status==status,"initial domain mismatch");continue;}
            require(status==cl::BlockPointStatus::Valid,"captured initial prefix invalid");cl::BlockPointStatus last=status;
            for(size_t end=2;end<=frames;end+=2){cl::OriginalFaultHistory prefix;require(all.prefix(model.idsAt(end).size(),prefix),"captured prefix labels invalid");
                cl::WidePrefixSnapshot next;last=model.extend(state,end,{input.begin(),input.begin()+model.dimensionAt(end)},prefix,next);
                if(last==cl::BlockPointStatus::OutsideDomain)break;
                require(last==cl::BlockPointStatus::Valid,"captured extension invalid");state=std::move(next);}
            if(last==cl::BlockPointStatus::OutsideDomain)require(model.fixed().evaluate(input,all).status==last,"prediction domain mismatch");
            else equal(model.fixed().evaluate(input,all),model.output(state));
        }++rows;
    }
    std::cout<<json{{"computed",true},{"source_path",path},{"audited_retained_rows",rows},{"models_per_row",6},
        {"bitwise_comparisons",comparisons},{"production_connected",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv){try{if(argc==1)contracts();else {require(argc==3&&std::string(argv[1])=="--source","expected --source ORIGINAL_TRACE.json");audit(argv[2]);}return 0;
}catch(const std::exception& e){std::cerr<<"wide prefix replay: "<<e.what()<<'\n';return 1;}}
