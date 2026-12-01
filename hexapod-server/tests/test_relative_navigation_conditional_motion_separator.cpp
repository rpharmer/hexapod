#include "support/relative_navigation_conditional_motion_separator.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
void storageAndPsdControls(){
    cl::InlineMotionBuffer<double,2> buffer;buffer.push_back(1);buffer.push_back(2);
    bool refused=false;try{buffer.push_back(3);}catch(const std::length_error&){refused=true;}
    check(refused&&buffer.size()==2&&buffer.back()==2,"capacity overflow refuses without truncation");
    auto copied=buffer;buffer.erase(buffer.begin());check(copied.size()==2&&buffer.size()==1&&buffer.front()==2,"inline copy owns logical storage");
    buffer.resize(2);check(buffer.front()==2&&buffer.back()==0,"growing inline scratch value-initializes only new elements");
    refused=false;try{buffer.resize(3);}catch(const std::length_error&){refused=true;}
    check(refused&&buffer.size()==2&&buffer.front()==2,"oversized inline resize refuses atomically");
    sc::Random random{7819231};
    for(size_t n=1;n<=16;++n)for(unsigned trial=0;trial<48;++trial){
        cl::TrajectorySquare source(n);std::vector<double> root(n*n);
        for(double& value:root)value=random.normal();
        const size_t rank=trial%3==0?n/2:n;
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)for(size_t k=0;k<rank;++k)source[i][j]+=root[i*n+k]*root[j*n+k];
        if(trial%8==0)source[0][0]=-1;
        if(trial%8==1)source[0][0]=std::numeric_limits<double>::quiet_NaN();
        if(trial%8==2&&n>1)source[0][1]+=.001;
        if(trial%8==3){source=cl::TrajectorySquare(n);source[0][0]=-5e-13;}
        if(trial%8==4){source=cl::TrajectorySquare(n);source[0][0]=-2e-12;}
        cl::InlineMotionSquare inline_source;inline_source=source;
        auto oracle=source;const bool expected=test_local::relative_navigation::detail::covariancePsdInPlace(oracle,n);
        const bool actual=test_local::relative_navigation::detail::covariancePsdInPlace(inline_source,n);
        check(expected==actual,"inline PSD decision equals unchanged dynamic oracle");
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)
            check((std::isnan(oracle[i][j])&&std::isnan(inline_source[i][j]))||oracle[i][j]==inline_source[i][j],"inline PSD scratch arithmetic equals oracle exactly");
    }
    cl::InlineMotionSquare malformed(2);check(!test_local::relative_navigation::detail::covariancePsdInPlace(malformed,3),"inline PSD refuses malformed shape");
}
void compare(unsigned frames,sc::Profile profile,bool frontier=false){const auto fixture=sc::generate(frames,991123,profile);auto settings=cl::matchedCandidateSettings(false);
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        cl::LatentTrajectory original(settings,scenario,node,sc::nominal(0)),initial=original;
        for(unsigned end=2;end<=frames;end+=2){check(original.declare(sc::plan(end)),"oracle plan");
            for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"oracle process");
            for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"oracle record");}
        const cl::CollapsedMotionModel batch(original),first(initial);check(batch.valid()&&first.valid(),"conditional motion models valid");
        sc::Random random{frames+uint64_t(node.gain[0]*1000+1000)};std::vector<double> input(batch.inputDimension());
        for(double& x:input)x=.4*random.normal();
        std::vector<double> full;
        check(batch.expand(input,full),"original orthogonal input expansion");cl::LatentTrajectory::Evaluation path;
        check(original.evaluate(full,path,false),"nonlinear oracle path in original domain");
        const auto point=batch.point(input,false,true);check(point.valid,"dense affine conditional point");
        std::vector<double> initial_input(input.begin(),input.begin()+first.inputDimension());
        const unsigned masks=frames==4?16:4;
        for(unsigned trial=0;trial<masks;++trial){const uint64_t mask=frames==4?trial:(trial==0?0:trial==1?UINT64_MAX:trial==2?0x5555555555555555ULL:0xaaaaaaaaaaaaaaaaULL);
            cl::ConditionalMotionSeparator separator;check(cl::startConditionalMotion(first,initial_input,separator),"bounded conditional initial prior");
            cl::MotionBranch dense{point.joint_mean,point.joint_covariance,0,0};size_t raw=0;
            for(unsigned end=2;end<=frames;end+=2){for(unsigned frame=end-1;frame<=end;++frame){std::array<double,6> noise{};
                    for(size_t j=0;j<6;++j)noise[j]=path.path[frame][5+j]-path.path[frame-1][5+j];
                    cl::ConditionalMotionSeparator predicted;
                    check(cl::advanceConditionalMotion(separator,sc::nominal(frame),noise,settings,predicted),"conditional exact clone prediction");separator=std::move(predicted);
                    check(separator.knots.size()<=6&&separator.mean.size()<=16,"compact physical storage independent of history");
                    check(std::abs(separator.knots.back().yaw-path.path[frame][4])<1e-12,"sampled nonlinear yaw matches original process");}
                for(unsigned index=end-1;index<=end;++index){const auto& record=fixture.records[index-1];
                    if(record.evidence==cl::Evidence::ExogenousMissing){separator.last_sequence=record.packet.sequence;continue;}
                    cl::ConditionalMotionExposure factor;check(cl::prepareConditionalMotionExposure(separator,node,record.packet,settings.faults,factor),"conditional affine exposure");
                    cl::ConditionalMotionExposure cached;check(cl::prepareConditionalMotionExposure(separator,node,record.packet,settings.faults,cached,&factor,&separator),"shared nonlinear geometry reused");
                    check(cached.h==factor.h&&cached.offset==factor.offset&&cached.ph==factor.ph&&cached.log_mass==factor.log_mass,"cached geometry leaves Gaussian likelihood arithmetic unchanged");
                    auto changed=separator;changed.knots.back().yaw+=.001;
                    check(!cl::prepareConditionalMotionExposure(changed,node,record.packet,settings.faults,cached,&factor,&separator),"different nonlinear path cannot reuse a geometry cache");
                    changed=separator;changed.mean.back()+=.001;cl::ConditionalMotionExposure direct;
                    check(cl::prepareConditionalMotionExposure(changed,node,record.packet,settings.faults,direct)&&
                        cl::prepareConditionalMotionExposure(changed,node,record.packet,settings.faults,cached,&factor,&separator)&&cached.residual==direct.residual&&cached.log_mass==direct.log_mass,
                        "same inputs but different analytic motion posterior recomputes its own likelihood");
                    const bool bad=(mask>>raw)&1;cl::ConditionalMotionSeparator updated;
                    check(cl::applyConditionalMotionLabel(separator,factor,bad?settings.faults.covariance:record.packet.camera_noise,updated),"known label update");
                    check(!cl::applyConditionalMotionLabel(updated,factor,record.packet.camera_noise,separator),"duplicate factor rejected atomically");
                    separator=std::move(updated);cl::MotionBranch next;
                    check(cl::conditionMotionPacket(point,dense,raw,bad?settings.faults.covariance:record.packet.camera_noise,next),"independent complete-batch Gaussian update");dense=std::move(next);++raw;}
                if(frontier){cl::ConditionalMotionSeparator selected;
                    check(cl::retireConditionalMotionBefore(separator,sc::plan(end+2).slots.front().start_us,selected),"declared acquisition frontier retires only unused positions");
                    check(selected.knots.size()==2&&selected.mean.size()==8,"frontier boundary keeps two positions and current velocity/bias");
                    separator=std::move(selected);}}
            check(std::abs(separator.log_likelihood-dense.log_weight)<1e-7,"bounded predictive evidence equals full-batch evidence");
            cl::SharedTrajectoryPart output;check(cl::conditionalMotionOutput(separator,node,output),"conditional output covariance valid");
            for(size_t i=0;i<6;++i){check(std::abs(output.mean[i]-dense.mean[i])<1e-9,"bounded motion mean equals full-batch mean");
                for(size_t j=0;j<6;++j)check(std::abs(output.covariance[i][j]-dense.covariance[i][j])<1e-10,"retirement preserves complete output covariance");}
            check(separator.retired_knots==size_t(frontier?frames-1:(frames+1>6?frames+1-6:0)),"expected physical knot retirement");
            const auto unchanged=separator.mean;auto invalid=sc::nominal(frames+1);invalid.height_m=.01;cl::ConditionalMotionSeparator rejected=separator;
            check(!cl::advanceConditionalMotion(separator,invalid,{},settings,rejected)&&rejected.mean==unchanged,"invalid domain does not corrupt state");}}
}
}
int main(){try{storageAndPsdControls();for(unsigned frames:{4U,8U,16U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})for(bool frontier:{false,true})compare(frames,profile,frontier);
    std::cout<<json{{"case","conditional_motion_separator_contracts"},{"checks",checks},{"passed",true},
        {"maximum_motion_dimension",16},{"maximum_knots",6},{"production_connected",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"conditional motion separator: "<<e.what()<<'\n';return 1;}}
