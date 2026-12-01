#include "../tests/support/relative_navigation_chain_comparison.hpp"
#include "../tests/support/relative_navigation_collapsed_temperature.hpp"
#include <fstream>
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Conditional {
    std::vector<double> probability,log_likelihood;
    std::vector<std::array<double,15>> mean;
    std::vector<std::array<std::array<double,6>,6>> covariance;
    size_t likelihoods{},domain_zeros{};double maximum_oracle_error{};
};
Conditional evaluate(const std::vector<cl::BlockNode>& nodes,const std::vector<uint64_t>& ids,
                     const std::vector<double>& input,uint64_t labels){
    require(nodes.size()==6,"all six original model alternatives required");
    Conditional out;out.log_likelihood.assign(nodes.size(),-INFINITY);out.mean.resize(nodes.size());out.covariance.resize(nodes.size());
    std::vector<double> logs(nodes.size(),-INFINITY);double total=-INFINITY;
    for(size_t n=0;n<nodes.size();++n){const auto& node=nodes[n];
        require(node.probability>0&&std::isfinite(node.probability)&&input.size()==node.input_dimension,"invalid original model prior or input dimension");
        const double labelPrior=cl::blockLabelPrior(labels,ids.size(),node.faults);
        if(!std::isfinite(labelPrior))continue;
        auto built=node.build(input);
        require(built.status!=cl::BlockPointStatus::Invalid,"invalid model is not an outside-domain zero");
        if(built.status==cl::BlockPointStatus::OutsideDomain){++out.domain_zeros;continue;}
        require(cl::canonicalBlockPoint(built.point,ids)&&built.point.log_input_density_correction==0,"original global input coordinates and packet identities required");
        double fast=0;cl::MotionPrecision precision;cl::BlockMotionConditional original;
        require(cl::collapsedTemperatureEvidence(built.point,node.faults,labels,fast)&&
            precision.rebuild(built.point,node.faults,labels,true)&&original.prepare(built.point,labels,node.faults),"full-history conditional likelihood reconstruction failed");
        const double error=std::max(std::abs(fast-precision.log_likelihood),std::abs(fast-original.log_likelihood));
        require(error<=1e-8*(1+std::abs(fast)),"cached, dense and original-H evidence disagree");
        out.maximum_oracle_error=std::max(out.maximum_oracle_error,error);out.log_likelihood[n]=fast;
        out.mean[n]=built.point.baseline;
        for(size_t i=0;i<6;++i)out.mean[n][i]=original.mean[i];
        out.covariance[n]=original.covariance;++out.likelihoods;
        logs[n]=std::log(node.probability)+labelPrior+fast;total=cl::LatentTrajectory::logAdd(total,logs[n]);
    }
    require(std::isfinite(total),"empty full-history model conditional");
    double sum=0;for(double log:logs){out.probability.push_back(std::exp(log-total));sum+=out.probability.back();}
    require(std::abs(sum-1)<1e-12,"model conditional not normalized");return out;
}
cl::ContinuousInputSettings settings(){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;
}
void contracts(){size_t checks=0;std::vector<cl::BlockNode> nodes;
    for(size_t n=0;n<6;++n){cl::BlockNode node;node.probability=double(n+1)/21.;node.input_dimension=1;
        node.faults.declared=true;node.faults.probability=.2;node.faults.covariance={{{.7,.03},{.03,.9}}};
        node.build=[n](const std::vector<double>& input){cl::BlockPoint out;if(input.size()!=1)return out;
            if(input[0]>3){out.status=cl::BlockPointStatus::OutsideDomain;return out;}
            auto& p=out.point;for(auto& row:p.output_rows)row={0};p.output_rows[0]={1};
            cl::CollapsedMotionPoint::Packet packet;packet.sequence=1;packet.observed={.8,-.3};
            packet.offset={.1*double(n)+.2*input[0],.05*double(n)};packet.h={std::vector<double>{1},std::vector<double>{.25}};
            packet.camera={{{.1,.01},{.01,.2}}};p.packets.push_back(packet);
            p.joint_mean={0,0,0,0,0,0,packet.offset[0],packet.offset[1]};p.joint_covariance=cl::TrajectorySquare(8);
            const std::array<double,8> h{1,0,0,0,0,0,1,.25};
            for(size_t i=0;i<8;++i)for(size_t j=0;j<8;++j)p.joint_covariance[i][j]=h[i]*h[j];
            p.valid=true;out.status=cl::BlockPointStatus::Valid;return out;};nodes.push_back(node);
    }
    for(uint64_t mask:{0U,1U})for(double input:{-.5,0.,.5}){const auto result=evaluate(nodes,{1},{input},mask);std::array<double,6> direct{};double sum=0;
        for(size_t n=0;n<6;++n){const auto r=mask?nodes[n].faults.covariance:std::array<std::array<double,2>,2>{{{.1,.01},{.01,.2}}};
            const double a=r[0][0]+1,b=r[0][1]+.25,c=r[1][1]+.0625,det=a*c-b*b;
            const double x=.8-.1*double(n)-.2*input,y=-.3-.05*double(n);
            const double log=-std::log(2*sc::pi)-.5*std::log(det)-.5*(c*x*x-2*b*x*y+a*y*y)/det;
            require(std::abs(log-result.log_likelihood[n])<1e-12,"independent 2D Gaussian oracle mismatch");++checks;
            direct[n]=nodes[n].probability*(mask?.2:.8)*std::exp(log);sum+=direct[n];}
        for(size_t n=0;n<6;++n){require(std::abs(direct[n]/sum-result.probability[n])<1e-13,"full conditional model weighting mismatch");++checks;}
    }
    bool rejected=false;try{evaluate(nodes,{1},{4},0);}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"all-domain-zero condition must reject, not invent uniform model weights");++checks;
    rejected=false;try{evaluate(nodes,{2},{0},0);}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"changed packet identities must reject");++checks;
    std::cout<<json{{"passed",true},{"checks",checks},{"all_six_models",true},{"both_fault_branches",true},{"new_random_draws",0}}.dump()<<'\n';
}
void replay(const std::string& path){std::ifstream stream(path);require(bool(stream),"source unavailable");const json raw=json::parse(stream);
    const auto validated=cl::validatedCollapsedRecords(raw);(void)validated;
    const auto steps=cl::contextUnsigned(raw.at("steps")),seed=cl::contextUnsigned(raw.at("seed"));
    require(steps>=4&&steps<=64&&steps%2==0,"source horizon outside original replay contract");
    require(raw.at("profile")=="drift"||raw.at("profile")=="missing","unknown original fixture profile");
    const auto fixture=sc::generate(unsigned(steps),seed,raw.at("profile")=="missing"?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);
    require(cl::contextMask(raw.at("stimulus_fnv1a64"))==fingerprint,"source stimulus mismatch");
    std::vector<cl::BlockNode> nodes;std::vector<uint64_t> ids;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){cl::LatentTrajectory model(settings(),scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=steps;end+=2){require(model.declare(sc::plan(end)),"original plan failed");
            for(unsigned i=end-1;i<=end;++i)require(model.predict(sc::nominal(i)),"original prediction failed");
            for(unsigned i:{end,end-1})require(model.update(fixture.records[i-1],sc::time(end)),"original observation failed");}
        nodes.push_back(cl::originalBlockNode(model,scenario.weight*node.weight,true));
        if(ids.empty())for(const auto& record:model.records())if(record.evidence==cl::Evidence::RawRetained)ids.push_back(record.packet.sequence);
    }
    require(raw.at("packet_ids")==json(ids),"source packet identity mismatch");
    json chains=json::array();size_t count=0,likelihoods=0,domainZeros=0;double worst=0,sourceError=0,stateError=0;
    std::array<double,6> conditionalMean{},occupancy{};
    for(const auto& chain:raw.at("temperature_traces")){json rows=json::array();
        for(const auto& row:chain.at("rows")){if(!row.at("retained").get<bool>())continue;
            const auto selected=cl::contextUnsigned(row.at("cold_node"));require(selected<6,"invalid selected model");
            const auto result=evaluate(nodes,ids,row.at("cold_input_innovations").get<std::vector<double>>(),cl::contextMask(row.at("cold_labels")));
            const double log=row.at("untempered_log_evidence_by_replica")[0].get<double>();
            const double error=std::abs(log-result.log_likelihood[selected]);require(error<=1e-8*(1+std::abs(log)),"selected cold evidence does not replay");
            for(size_t i=0;i<15;++i){const double value=row.at("cold_state")[i].get<double>();
                const double delta=std::abs(value-result.mean[selected][i]);require(delta<=1e-8*(1+std::abs(value)),"selected full conditional state does not replay");stateError=std::max(stateError,delta);}
            for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j){const double value=row.at("cold_motion_covariance")[i][j].get<double>();
                const double delta=std::abs(value-result.covariance[selected][i][j]);require(delta<=1e-8*(1+std::abs(value)),"selected conditional covariance does not replay");stateError=std::max(stateError,delta);}
            sourceError=std::max(sourceError,error);worst=std::max(worst,result.maximum_oracle_error);
            likelihoods+=result.likelihoods;domainZeros+=result.domain_zeros;
            for(size_t n=0;n<6;++n){conditionalMean[n]+=result.probability[n];occupancy[n]+=n==selected;}
            rows.push_back({{"iteration",row.at("iteration")},{"model_probability",result.probability}});++count;
        }chains.push_back({{"chain",chain.at("chain")},{"rows",rows}});
    }
    require(count>0,"empty replay");for(size_t n=0;n<6;++n){conditionalMean[n]/=count;occupancy[n]/=count;}
    std::cout<<json{{"schema_version",1},{"case","full_history_model_conditional_replay"},{"computed",true},{"source_path",path},
        {"steps",steps},{"seed",seed},{"stimulus_fnv1a64",std::to_string(fingerprint)},{"packet_ids",ids},{"retained_states",count},
        {"model_candidates_evaluated",count*6},{"valid_model_likelihoods",likelihoods},{"physical_domain_zeros",domainZeros},
        {"maximum_likelihood_oracle_difference",worst},{"maximum_selected_source_difference",sourceError},{"maximum_selected_state_difference",stateError},
        {"mean_model_conditional_probability",conditionalMean},{"sampled_model_occupancy",occupancy},{"traces",chains},
        {"conditioning","original_whole_input_history_and_all_raw_labels_with_Gaussian_motion_integrated"},
        {"new_random_draws",0},{"new_truth_histories",0},{"model_occupancy_reweighted",false},{"particle_Gibbs_implemented",false},
        {"reference_qualified",false},{"confidence_qualified",false},{"control_qualified",false},{"deadline_qualified",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv){try{require(argc==2,"usage: model-conditional-replay --contracts | complete-cold-trace.json");
    if(std::string(argv[1])=="--contracts")contracts();else replay(argv[1]);return 0;
}catch(const std::exception& error){std::cerr<<"model conditional replay: "<<error.what()<<'\n';return 1;}}
