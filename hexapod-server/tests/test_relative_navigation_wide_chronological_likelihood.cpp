#include "support/relative_navigation_wide_chronological_likelihood.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include <fstream>
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace rn=test_local::relative_navigation;
using json=nlohmann::json;
namespace {
size_t checks{};void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
cl::ContinuousInputSettings settings(){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;}
cl::LatentTrajectory complete(const sc::Fixture& fixture,const cl::ContinuousInputSettings& s,const cl::SharedInputScenario& scenario,const cl::Node& node){
    cl::LatentTrajectory model(s,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=fixture.records.size();end+=2){require(model.declare(sc::plan(end)),"dense plan");
        for(unsigned i=end-1;i<=end;++i)require(model.predict(sc::nominal(i)),"dense prediction");
        for(unsigned i:{end,end-1})require(model.update(fixture.records[i-1],sc::time(end)),"dense record");}return model;
}
struct Errors {size_t comparisons{};double likelihood{},mean{},covariance{};};
void compare(const cl::ChronologicalLikelihoodResult& old,const cl::WideChronologicalResult& next,Errors& errors){
    ++errors.comparisons;require(old.status==next.status,"wide/legacy domain status differs");
    if(old.status==cl::BlockPointStatus::OutsideDomain)return;
    require(old.status==cl::BlockPointStatus::Valid,"valid source rejected");
    const double error=std::abs(old.log_likelihood-next.log_likelihood);errors.likelihood=std::max(errors.likelihood,error);
    require(error<=1e-8*(1+std::abs(old.log_likelihood)),"wide evidence differs");
    for(size_t i=0;i<15;++i){const double e=std::abs(old.record.mean[i]-next.mean[i]);errors.mean=std::max(errors.mean,e);require(e<1e-9,"wide mean differs");}
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j){const double e=std::abs(old.record.covariance[i][j]-next.covariance[i][j]);errors.covariance=std::max(errors.covariance,e);require(e<1e-10,"wide covariance differs");}
}
// Independent full-batch Gaussian oracle. It never calls the chronological
// Gaussian transition/update/retirement routines. Use displacement increments,
// not subtracting large accumulated position covariances at short exposures.
struct Feature {char kind;size_t axis{},frame{};double coefficient{1};};
struct FullBatchOracle {
    cl::WideChronologicalResult value;
    FullBatchOracle(const cl::WideChronologicalLikelihood& replay,const cl::ContinuousInputSettings& s,const cl::Node& node,
            const sc::Fixture& fixture,const std::vector<double>& input,const cl::OriginalFaultHistory& labels,const cl::WideChronologicalResult& path){
        require(path.status==cl::BlockPointStatus::Valid&&path.input_path.size()==fixture.records.size()+1,"missing original nonlinear path");
        const auto initial=replay.initial().point({input.begin(),input.begin()+replay.initial().inputDimension()},false,true);
        require(initial.valid,"original initial Gaussian invalid");
        constexpr double dt=.02;const double total=dt*fixture.records.size(),q=s.acceleration_density*s.acceleration_density;
        for(size_t i=0;i<2;++i){require(initial.joint_mean[i]==0,"oracle assumes original deterministic initial position");
            for(size_t j=0;j<6;++j)require(initial.joint_covariance[i][j]==0,"oracle assumes original deterministic initial position");}
        const auto covariance=[&](const Feature& a,const Feature& b){
            const auto axis=[](const Feature& x){return (x.kind=='B'?4:2)+x.axis;};
            const auto scale=[&](const Feature& x){return x.kind=='P'?total:x.kind=='D'?dt:1.;};
            double result=scale(a)*scale(b)*initial.joint_covariance[axis(a)][axis(b)];
            if(a.axis!=b.axis||a.kind=='B'||b.kind=='B')return result;
            double process=0;
            if(a.kind=='D'&&b.kind=='D')process=dt*dt*dt*(a.frame==b.frame?double(a.frame)-2./3:double(std::min(a.frame,b.frame))-.5);
            else if(a.kind=='P'&&b.kind=='P')process=total*total*total/3;
            else if(a.kind=='V'&&b.kind=='V')process=total;
            else if((a.kind=='P'&&b.kind=='V')||(a.kind=='V'&&b.kind=='P'))process=total*total/2;
            else {
                const auto& d=a.kind=='D'?a:b;const auto& other=a.kind=='D'?b:a;const double start=(d.frame-1)*dt,end=d.frame*dt;
                if(other.kind=='V')process=dt*start+dt*dt/2;
                else if(other.kind=='P')process=dt*(total*start-start*start/2)+(total-end)*dt*dt/2+dt*dt*dt/3;
                else throw std::runtime_error("unknown Gaussian feature pair");
            }
            return result+q*process;
        };
        std::vector<cl::Pair> increments(fixture.records.size()+1);cl::Pair position{initial.joint_mean[0],initial.joint_mean[1]},velocity{initial.joint_mean[2],initial.joint_mean[3]};
        for(size_t i=1;i<increments.size();++i){std::array<double,10> noise{};require(replay.schedule().noise(i,input,noise),"original mean innovation missing");
            const auto k=sc::nominal(unsigned(i));for(size_t a=0;a<2;++a){const double acceleration=a?k.known_world_acceleration.y:k.known_world_acceleration.x;
                increments[i][a]=dt*velocity[a]+.5*dt*dt*acceleration+noise[a];position[a]+=increments[i][a];velocity[a]+=dt*acceleration+noise[2+a];}}
        std::vector<std::vector<Feature>> rows;std::vector<double> residual;
        for(const auto& record:fixture.records){if(record.evidence!=cl::Evidence::RawRetained)continue;const auto& packet=record.packet;
            const size_t end=packet.sequence,begin=end>1?end-2:0;
            std::array<std::vector<Feature>,2> h;cl::Pair mean{-initial.joint_mean[4],-initial.joint_mean[5]};
            for(size_t i=begin+1;i<=end;++i){const auto& a=path.input_path[i-1];const auto& b=path.input_path[i];
                cl::LatentTrajectory::State xa{},xb{};for(size_t j=0;j<6;++j){xa[5+j]=a.error[j];xb[5+j]=b.error[j];}
                rn::ExposureKnot ka,kb;require(cl::LatentTrajectory::correctPhysicalInput(a.nominal,xa,ka)&&cl::LatentTrajectory::correctPhysicalInput(b.nominal,xb,kb),"oracle domain");
                rn::ExposureMotion ma{},mb{};ma[4]=a.yaw;mb[4]=b.yaw;cl::Pair offset{};require(rn::ExposureFilter::imageSlice(ka,kb,ma,mb,{},offset),"oracle geometry");
                const double weight=1./(end-begin);
                for(size_t axis=0;axis<2;++axis)mean[axis]+=weight*(1-node.gain[axis])*offset[axis];
                for(size_t direction=0;direction<2;++direction){auto displaced=mb;displaced[direction]=dt;cl::Pair projected{};
                    require(rn::ExposureFilter::imageSlice(ka,kb,ma,displaced,{},projected),"oracle affine projection");
                    for(size_t axis=0;axis<2;++axis){const double coefficient=weight*(1-node.gain[axis])*(projected[axis]-offset[axis])/dt;
                        h[axis].push_back({'D',direction,i,coefficient});mean[axis]+=coefficient*increments[i][direction];}}
            }
            for(size_t axis=0;axis<2;++axis){h[axis].push_back({'B',axis,0,-1});rows.push_back(h[axis]);residual.push_back(packet.mean_rate[axis]-mean[axis]);}
        }
        const size_t n=rows.size();cl::TrajectorySquare g(n);
        const auto rowCov=[&](const auto& a,const auto& b){long double result=0;
            for(const auto& x:a)for(const auto& y:b)result+=static_cast<long double>(x.coefficient)*y.coefficient*covariance(x,y);
            return double(result);};
        size_t raw=0;std::vector<rn::Noise> noises;
        for(const auto& record:fixture.records)if(record.evidence==cl::Evidence::RawRetained)noises.push_back(labels.values()[raw++]?s.faults.covariance:record.packet.camera_noise);
        for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j){double v=rowCov(rows[i],rows[j]);if(i/2==j/2)v+=noises[i/2][i%2][j%2];g[i][j]=g[j][i]=v;}
        const cl::FaultBlockFactor factor(g,true);require(factor.valid,"independent full-batch factor invalid");
        value.log_likelihood=factor.logDensity(residual);const auto dual=factor.solve(residual);
        std::array<Feature,6> output{{{'P',0},{'P',1},{'V',0},{'V',1},{'B',0},{'B',1}}};
        std::array<std::vector<double>,6> cross,solved;value.mean=path.mean;
        value.mean[0]=position[0];value.mean[1]=position[1];value.mean[2]=velocity[0];value.mean[3]=velocity[1];
        value.mean[4]=initial.joint_mean[4];value.mean[5]=initial.joint_mean[5];
        for(size_t i=0;i<6;++i){cross[i].resize(n);for(size_t j=0;j<n;++j)cross[i][j]=rowCov(std::array<Feature,1>{output[i]},rows[j]);
            solved[i]=factor.solve(cross[i]);for(size_t j=0;j<n;++j)value.mean[i]+=cross[i][j]*dual[j];}
        for(size_t i=0;i<6;++i)for(size_t j=0;j<=i;++j){long double v=covariance(output[i],output[j]);
            for(size_t k=0;k<n;++k)v-=static_cast<long double>(cross[i][k])*solved[j][k];
            value.covariance[i][j]=value.covariance[j][i]=double(v);}
        value.status=cl::BlockPointStatus::Valid;
    }
};
json report(const Errors& e){return {{"comparisons",e.comparisons},{"maximum_log_likelihood_error",e.likelihood},{"maximum_mean_error",e.mean},{"maximum_covariance_error",e.covariance}};}
void contracts(){Errors errors;
    for(unsigned frames:{4U,16U,64U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps}){
        const auto fixture=sc::generate(frames,991123,profile);
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){auto s=settings();
            for(size_t k=0;k<6;++k)s.initial_motion_input_cross[0][k]=.002*sc::continuousLoading()[k][0];
            const cl::LatentTrajectory initial(s,scenario,node,sc::nominal(0));const auto original=complete(fixture,s,scenario,node);
            const cl::ChronologicalLikelihood old(original,initial,s);const cl::WideChronologicalLikelihood wide(s,scenario,node,fixture);
            require(old.valid()&&wide.valid()&&old.ids()==wide.ids(),"wide original fixture invalid");
            sc::Random random{981123};std::vector<double> input(wide.inputDimension());for(double& x:input)x=.2*random.normal();
            const uint64_t all=wide.ids().size()==64?UINT64_MAX:(uint64_t(1)<<wide.ids().size())-1;
            for(uint64_t bits:std::array<uint64_t,3>{0,all,all&0x5555555555555555ULL}){cl::OriginalFaultHistory labels;
                require(cl::OriginalFaultHistory::fromBits(wide.ids(),bits,labels),"legacy label conversion failed");
                const auto value=wide.evaluate(input,labels,true);compare(old.evaluate(input,bits,old.ids()),value,errors);
                const FullBatchOracle oracle(wide,s,node,fixture,input,labels,value);
                cl::ChronologicalLikelihoodResult dense;dense.status=oracle.value.status;dense.log_likelihood=oracle.value.log_likelihood;
                dense.record.mean=oracle.value.mean;dense.record.covariance=oracle.value.covariance;compare(dense,value,errors);
            }
        }
    }
    // Extend the SAME open algebra history, not the sealed coverage histories.
    for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        const auto fixture=sc::generate(512,991123,profile);auto s=settings();
        for(size_t k=0;k<6;++k)s.initial_motion_input_cross[0][k]=.002*sc::continuousLoading()[k][0];
        const cl::WideChronologicalLikelihood wide(s,scenario,node,fixture);require(wide.valid(),"long original fixture invalid");
        std::vector<double> input(wide.inputDimension());sc::Random random{981123};for(double& x:input)x=.1*random.normal();
        double all_good_log=0;
        for(unsigned trial=0;trial<3;++trial){std::vector<uint8_t> values(wide.ids().size());
            for(size_t i=0;i<values.size();++i)values[i]=trial==1?i%2:0;
            if(trial==2)values.at(values.size()-1)=1;
            cl::OriginalFaultHistory labels;require(cl::OriginalFaultHistory::make(wide.ids(),values,labels),"wide label fixture invalid");
            const auto value=wide.evaluate(input,labels,true);require(value.status==cl::BlockPointStatus::Valid&&value.observations==values.size()&&value.predictions==512&&value.maximum_knots<=4,"long replay lost evidence or exceeded clone bound");
            if(trial==0)all_good_log=value.log_likelihood;
            if(trial==2)require(std::abs(value.log_likelihood-all_good_log)>1e-6,"late label beyond bit 64 has no likelihood effect");
            const FullBatchOracle oracle(wide,s,node,fixture,input,labels,value);cl::ChronologicalLikelihoodResult dense;
            dense.status=oracle.value.status;dense.log_likelihood=oracle.value.log_likelihood;dense.record.mean=oracle.value.mean;dense.record.covariance=oracle.value.covariance;compare(dense,value,errors);
        }
        cl::OriginalFaultHistory labels;require(cl::OriginalFaultHistory::make(wide.ids(),std::vector<uint8_t>(wide.ids().size()),labels),"negative control labels");
        auto stale=wide.ids();stale.back()+=1;cl::OriginalFaultHistory bad;require(cl::OriginalFaultHistory::make(stale,labels.values(),bad),"stale identity setup");
        require(wide.evaluate(input,bad).status==cl::BlockPointStatus::Invalid,"stale long identity accepted");
        input.back()=NAN;require(wide.evaluate(input,labels).status==cl::BlockPointStatus::Invalid,"late NaN input became domain zero");
    }
    auto out=report(errors);out.update({{"passed",true},{"checks",checks},{"maximum_tested_frames",512},{"long_batch_oracle_comparisons",36},
        {"all_six_models_tested",true},{"long_sampler_tested",false},{"production_connected",false}});std::cout<<out.dump()<<'\n';
}
void audit(const std::string& path){std::ifstream stream(path);require(bool(stream),"source unavailable");const json raw=json::parse(stream);const auto checked=cl::validatedCollapsedRecords(raw);(void)checked;
    const auto frames=cl::contextUnsigned(raw.at("steps")),seed=cl::contextUnsigned(raw.at("seed"));require(frames>=4&&frames<=64&&frames%2==0,"unsupported source horizon");
    require(raw.at("profile")=="drift"||raw.at("profile")=="missing","unsupported source profile");
    const auto fixture=sc::generate(unsigned(frames),seed,raw.at("profile")=="missing"?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift);
    uint64_t fingerprint=14695981039346656037ULL;sc::hashFixture(fingerprint,fixture);require(cl::contextMask(raw.at("stimulus_fnv1a64"))==fingerprint,"source stimulus mismatch");
    const auto s=settings();std::vector<cl::ChronologicalLikelihood> old;std::vector<cl::WideChronologicalLikelihood> wide;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){const cl::LatentTrajectory initial(s,scenario,node,sc::nominal(0));const auto model=complete(fixture,s,scenario,node);
        old.emplace_back(model,initial,s);wide.emplace_back(s,scenario,node,fixture);require(old.back().valid()&&wide.back().valid()&&raw.at("packet_ids")==json(wide.back().ids()),"source adapters invalid");}
    Errors errors;size_t rows=0;
    for(const auto& chain:raw.at("temperature_traces"))for(const auto& row:chain.at("rows"))if(row.at("retained").get<bool>()){
        const auto input=row.at("cold_input_innovations").get<std::vector<double>>();const auto bits=cl::contextMask(row.at("cold_labels"));
        for(size_t n=0;n<6;++n){cl::OriginalFaultHistory labels;require(cl::OriginalFaultHistory::fromBits(wide[n].ids(),bits,labels),"raw label identity mismatch");compare(old[n].evaluate(input,bits,old[n].ids()),wide[n].evaluate(input,labels),errors);}++rows;
    }
    auto out=report(errors);out.update({{"computed",true},{"source_path",path},{"audited_retained_rows",rows},{"models_per_row",6},{"production_connected",false}});std::cout<<out.dump()<<'\n';
}
}
int main(int argc,char** argv){try{if(argc==1)contracts();else {require(argc==3&&std::string(argv[1])=="--source","expected --source ORIGINAL_TRACE.json");audit(argv[2]);}return 0;
}catch(const std::exception& e){std::cerr<<"wide chronological likelihood: "<<e.what()<<'\n';return 1;}}
