#include "support/relative_navigation_fixed_node_reference.hpp"
#include "support/relative_navigation_gaussian_fault_cavity.hpp"
#include <iostream>
#include <sstream>
#include <stdexcept>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace {
size_t checks{};
void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
cl::ContinuousInputSettings settings(){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;
}
void firstFixtureExposure(){
    namespace rn=test_local::relative_navigation;
    std::vector<cl::Node> nodes;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)nodes.push_back(node);
    require(nodes.size()==6,"model nodes are not the six-model family");
    const std::array<double,6> input_noise{.02,-.01,.015,.005,-.02,.01};
    for(unsigned frames:{4U,8U,16U}){
        const auto fixture=sc::generate(frames,991123,sc::Profile::StochasticDrift);
        const cl::WideHistoryPgFamily family(settings(),fixture);
        require(family.valid(),"fixture family invalid");
        for(size_t model=0;model<6;++model){
            const auto& replay=*family.model(model).replay;
            cl::WidePrefixSnapshot started;
            require(replay.start(std::vector<double>(replay.dimensionAt(0)),started)==cl::BlockPointStatus::Valid,"fixture replay did not start");
            cl::ConditionalMotionSeparator advanced;
            require(cl::advanceConditionalMotion(started.motion(),sc::nominal(1),input_noise,settings(),advanced),"fixture knot advance rejected");
            const auto& packet=fixture.records[0].packet;
            require(packet.start_us==advanced.knots[0].nominal.acquisition_us&&packet.end_us==advanced.knots[1].nominal.acquisition_us,"first fixture record is not the first nominal interval");
            cl::ConditionalMotionExposure factor;
            require(cl::prepareConditionalMotionExposure(advanced,nodes[model],packet,family.faults(model),factor),"fixture exposure rejected");
            const size_t n=advanced.mean.size();
            rn::VariableFaultCavity cavity;cavity.mean.assign(advanced.mean.begin(),advanced.mean.end());
            cavity.covariance.assign(n,std::vector<double>(n));
            for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)cavity.covariance[i][j]=advanced.covariance[i][j];
            cavity.observation.resize(2);cavity.observation_mean.assign(2,0);cavity.observation_covariance.assign(2,std::vector<double>(2));
            cavity.cross_covariance.assign(n,std::vector<double>(2));
            for(size_t axis=0;axis<2;++axis){cavity.observation[axis]=factor.residual[axis];
                for(size_t i=0;i<n;++i){cavity.observation[axis]+=factor.h[axis][i]*advanced.mean[i];cavity.observation_mean[axis]+=factor.h[axis][i]*advanced.mean[i];
                    for(size_t j=0;j<n;++j)cavity.cross_covariance[i][axis]+=cavity.covariance[i][j]*factor.h[axis][j];}}
            for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)cavity.observation_covariance[a][b]+=factor.h[a][i]*cavity.cross_covariance[i][b];
            cavity.fault_probability={family.faults(model).probability};cavity.good_noise={packet.camera_noise};cavity.fault_noise={family.faults(model).covariance};
            rn::VariableFaultResult mixture;
            require(rn::evaluateVariableFaultCavity(cavity,mixture)&&mixture.components.size()==2,"fixture cavity dropped a label");
            const std::array<size_t,6> axes{2,3,4,5,6,7};
            for(unsigned bit=0;bit<2;++bit){
                cl::ConditionalMotionSeparator updated;
                require(cl::applyConditionalMotionLabel(advanced,factor,bit?family.faults(model).covariance:packet.camera_noise,updated),"fixture label update rejected");
                struct Part{std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};};
                Part published;
                require(cl::conditionalMotionOutput(updated,nodes[model],published),"fixture publication rejected");
                for(size_t i=0;i<6;++i){
                    require(std::abs(published.mean[i]-mixture.components[bit].mean[axes[i]])<1e-7,"fixture restart motion differs from the cavity");
                    for(size_t j=0;j<6;++j)require(std::abs(published.covariance[i][j]-mixture.components[bit].covariance[axes[i]][axes[j]])<1e-7,"fixture restart covariance differs from the cavity");
                }
            }
        }
    }
}
void replayPrefixMatchesCavity(){
    namespace rn=test_local::relative_navigation;
    using ExposureFilter=rn::ExposureFilter;
    using ExposureMotion=rn::ExposureMotion;
    using ExposureKnot=rn::ExposureKnot;
    std::vector<cl::Node> nodes;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)nodes.push_back(node);
    require(nodes.size()==6,"prefix nodes are not the six-model family");
    for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})for(unsigned frames:{4U,8U,16U}){
        if(profile==sc::Profile::StochasticDriftGaps&&frames==4)continue;
        const auto fixture=sc::generate(frames,991123,profile);
        const cl::WideHistoryPgFamily family(settings(),fixture);
        require(family.valid(),"prefix family invalid");
        size_t missing=0,labeled=0;
        for(size_t model=0;model<6;++model){
            const auto& replay=*family.model(model).replay;
            const auto& node=nodes[model];
            std::vector<uint8_t> initial_bits(replay.idsAt(frames).size(),0);
            cl::OriginalFaultHistory initial_labels;
            require(cl::OriginalFaultHistory::make(replay.idsAt(frames),initial_bits,initial_labels),"prefix seed labels invalid");
            cl::WideHistoryPgState before,sampled;
            require(cl::makeWideHistoryPgState(family,model,std::vector<double>(replay.dimensionAt(frames)),initial_labels,before),"prefix seed state invalid");
            sc::Random rng{0x51A11ED00ULL^(uint64_t(frames)<<8)^model^(profile==sc::Profile::StochasticDriftGaps?0x10000ULL:0ULL)};
            cl::FixedNodeHistoryPgAudit audit;
            require(cl::scanFixedNodeHistoryPg(family,4,before,rng,sampled,audit,true,false,false,false,false,true),"prefix sample rejected");
            require(sampled.model==model&&sampled.input.size()==replay.dimensionAt(frames),"prefix sample left its model or input width");
            cl::WidePrefixSnapshot restarted;
            require(replay.restart(frames,sampled.input,sampled.labels,restarted)==cl::BlockPointStatus::Valid,"prefix restart failed");
            std::vector<uint64_t> suffix(fixture.records.size()+1,UINT64_MAX);
            for(size_t i=fixture.records.size();i-->0;)suffix[i]=std::min(fixture.records[i].packet.start_us,suffix[i+1]);
            cl::WidePrefixSnapshot started;
            require(replay.start({sampled.input.begin(),sampled.input.begin()+replay.dimensionAt(0)},started)==cl::BlockPointStatus::Valid,"prefix start failed");
            std::vector<double> full(replay.fixed().inputDimension(),0);
            std::copy(sampled.input.begin(),sampled.input.end(),full.begin());
            cl::ConditionalMotionSeparator motion=started.motion();
            size_t raw=0;
            for(size_t frame=1;frame<=frames;++frame){
                std::array<double,10> noise{};
                require(replay.fixed().schedule().noise(frame,full,noise),"prefix noise rejected");
                cl::LatentTrajectory::State a{},b{};a[4]=motion.knots.back().yaw;
                for(size_t i=0;i<6;++i)a[5+i]=motion.knots.back().error[i];
                b=a;for(size_t i=0;i<6;++i)b[5+i]+=noise[4+i];
                const auto nominal=sc::nominal(unsigned(frame));ExposureKnot ka,kb;
                require(cl::LatentTrajectory::correctPhysicalInput(motion.knots.back().nominal,a,ka)&&
                    cl::LatentTrajectory::correctPhysicalInput(nominal,b,kb),"prefix physical input rejected");
                std::array<double,6> input_noise{};std::copy_n(noise.begin()+4,6,input_noise.begin());
                cl::ConditionalMotionSeparator predicted;
                require(cl::advanceConditionalMotion(motion,nominal,input_noise,settings(),predicted),"prefix advance rejected");
                const size_t count=predicted.knots.size();
                for(size_t i=0;i<2;++i){predicted.mean[2*(count-1)+i]+=noise[i];predicted.mean[2*count+i]+=noise[2+i];}
                ExposureMotion ma{},mb{};ma[4]=a[4];mb[4]=predicted.knots.back().yaw;cl::Pair slice{};
                require(ExposureFilter::imageSlice(ka,kb,ma,mb,{},slice),"prefix overlap slice rejected");
                const auto& record=fixture.records[frame-1];
                if(record.evidence==cl::Evidence::ExogenousMissing){predicted.last_sequence=record.packet.sequence;++missing;}
                else {
                    cl::ConditionalMotionExposure factor;
                    require(cl::prepareConditionalMotionExposure(predicted,node,record.packet,family.faults(model),factor),"prefix exposure rejected");
                    const size_t width=predicted.mean.size();
                    require(width<=16,"prefix motion exceeded the cavity width");
                    rn::VariableFaultCavity cavity;cavity.mean.assign(predicted.mean.begin(),predicted.mean.end());
                    cavity.covariance.assign(width,std::vector<double>(width));
                    for(size_t i=0;i<width;++i)for(size_t j=0;j<width;++j)cavity.covariance[i][j]=predicted.covariance[i][j];
                    cavity.observation.assign(2,0);cavity.observation_mean.assign(2,0);cavity.observation_covariance.assign(2,std::vector<double>(2));
                    cavity.cross_covariance.assign(width,std::vector<double>(2));
                    for(size_t axis=0;axis<2;++axis){cavity.observation[axis]=factor.residual[axis];
                        for(size_t i=0;i<width;++i){cavity.observation[axis]+=factor.h[axis][i]*predicted.mean[i];cavity.observation_mean[axis]+=factor.h[axis][i]*predicted.mean[i];
                            for(size_t j=0;j<width;++j)cavity.cross_covariance[i][axis]+=cavity.covariance[i][j]*factor.h[axis][j];}}
                    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<width;++i)cavity.observation_covariance[a][b]+=factor.h[a][i]*cavity.cross_covariance[i][b];
                    cavity.fault_probability={family.faults(model).probability};cavity.good_noise={record.packet.camera_noise};cavity.fault_noise={family.faults(model).covariance};
                    rn::VariableFaultResult mixture;
                    require(rn::evaluateVariableFaultCavity(cavity,mixture)&&mixture.components.size()==2,"prefix cavity dropped a label");
                    require(std::abs(mixture.components[0].probability+mixture.components[1].probability-1)<1e-12,"prefix branch probabilities do not sum to one");
                    const std::array<size_t,6> axes{2*(count-1),2*(count-1)+1,2*count,2*count+1,2*count+2,2*count+3};
                    const bool selected=sampled.labels.values()[raw];
                    cl::ConditionalMotionSeparator carried;
                    for(unsigned bit=0;bit<2;++bit){
                        cl::ConditionalMotionSeparator updated;
                        require(cl::applyConditionalMotionLabel(predicted,factor,bit?family.faults(model).covariance:record.packet.camera_noise,updated),"prefix label rejected");
                        const auto& chosen=mixture.components[bit];
                        const double branch_prior=bit?family.faults(model).probability:1-family.faults(model).probability;
                        require(std::abs((updated.log_likelihood-predicted.log_likelihood)-(chosen.log_kernel-std::log(branch_prior)))<1e-6,"prefix evidence differs from the cavity");
                        for(size_t i=0;i<width;++i){
                            require(std::abs(updated.mean[i]-chosen.mean[i])<1e-6,"prefix label mean differs from the cavity");
                            for(size_t j=0;j<width;++j)require(std::abs(updated.covariance[i][j]-chosen.covariance[i][j])<1e-6,"prefix label covariance differs from the cavity");
                        }
                        struct Part{std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};};
                        Part published;
                        require(cl::conditionalMotionOutput(updated,node,published),"prefix publication rejected");
                        for(size_t i=0;i<6;++i){
                            require(std::abs(published.mean[i]-chosen.mean[axes[i]])<1e-6,"published prefix motion differs from the cavity");
                            for(size_t j=0;j<6;++j)require(std::abs(published.covariance[i][j]-chosen.covariance[axes[i]][axes[j]])<1e-6,"published prefix covariance differs from the cavity");
                        }
                        require(std::abs(published.mean[6]-predicted.knots.back().yaw)<1e-12,"label changed the knot yaw");
                        for(size_t j=0;j<6;++j)require(published.mean[7+j]==predicted.knots.back().error[j],"label changed a knot error");
                        require(published.mean[13]==node.gain[0]&&published.mean[14]==node.gain[1],"label changed an image gain");
                        if(bool(bit)==selected)carried=std::move(updated);
                    }
                    predicted=std::move(carried);++raw;++labeled;
                }
                const uint64_t frontier=std::min(nominal.acquisition_us,suffix[frame]);
                cl::ConditionalMotionSeparator selected_motion;
                require(cl::retireConditionalMotionBefore(predicted,frontier,selected_motion),"prefix retirement rejected");
                motion=std::move(selected_motion);
            }
            require(raw==sampled.labels.size(),"prefix walk consumed a different label count than the restart");
            require(std::abs(motion.log_likelihood-restarted.logLikelihood())<1e-6,"prefix evidence differs from the restart");
            require(motion.mean.size()==restarted.motion().mean.size(),"prefix walk length differs from the restart");
            for(size_t i=0;i<motion.mean.size();++i){
                require(std::abs(motion.mean[i]-restarted.motion().mean[i])<1e-6,"prefix walk differs from the restart");
                for(size_t j=0;j<motion.mean.size();++j)require(std::abs(motion.covariance[i][j]-restarted.motion().covariance[i][j])<1e-6,"prefix walk covariance differs from the restart");
            }
            struct Part{std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};};
            Part walked,official;
            require(cl::conditionalMotionOutput(motion,node,walked)&&cl::conditionalMotionOutput(restarted.motion(),node,official),"prefix restart publication rejected");
            for(size_t i=0;i<15;++i)require(std::abs(walked.mean[i]-official.mean[i])<1e-6,"published prefix mean differs from the restart");
            for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)require(std::abs(walked.covariance[i][j]-official.covariance[i][j])<1e-6,"published prefix covariance differs from the restart");
        }
        require(labeled>0,"prefix contained no labeled packet");
        if(profile==sc::Profile::StochasticDriftGaps)require(missing>0,"gap prefix contained no missing record");
    }
}
struct BlockForecast{double within_trace{},between_trace{};std::array<uint64_t,2> ids{};};
void jointPrefixBlock(sc::Profile profile,unsigned frames,size_t model,size_t skip_labeled,bool expect_gap,size_t packet_count,BlockForecast* forecast=nullptr){
    require(packet_count>=2&&packet_count<=4,"joint-block packet count is outside 2..4");
    namespace rn=test_local::relative_navigation;
    using ExposureFilter=rn::ExposureFilter;
    using ExposureMotion=rn::ExposureMotion;
    using ExposureKnot=rn::ExposureKnot;
    std::vector<cl::Node> nodes;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)nodes.push_back(node);
    const auto fixture=sc::generate(frames,991123,profile);
    const cl::WideHistoryPgFamily family(settings(),fixture);
    require(family.valid()&&nodes.size()==6,"joint-block family invalid");
    const auto& node=nodes[model];
    const auto& replay=*family.model(model).replay;
    std::vector<uint8_t> initial_bits(replay.idsAt(frames).size(),0);
    cl::OriginalFaultHistory initial_labels;
    require(cl::OriginalFaultHistory::make(replay.idsAt(frames),initial_bits,initial_labels),"joint-block seed labels invalid");
    cl::WideHistoryPgState before,sampled;
    require(cl::makeWideHistoryPgState(family,model,std::vector<double>(replay.dimensionAt(frames)),initial_labels,before),"joint-block seed state invalid");
    sc::Random rng{0x71B10C000ULL^(uint64_t(frames)<<8)^model^(profile==sc::Profile::StochasticDriftGaps?0x10000ULL:0ULL)};
    cl::FixedNodeHistoryPgAudit audit;
    require(cl::scanFixedNodeHistoryPg(family,4,before,rng,sampled,audit,true,false,false,false,false,true),"joint-block sample rejected");
    std::vector<uint64_t> suffix(fixture.records.size()+1,UINT64_MAX);
    for(size_t i=fixture.records.size();i-->0;)suffix[i]=std::min(fixture.records[i].packet.start_us,suffix[i+1]);
    cl::WidePrefixSnapshot started;
    require(replay.start({sampled.input.begin(),sampled.input.begin()+replay.dimensionAt(0)},started)==cl::BlockPointStatus::Valid,"joint-block start failed");
    std::vector<double> full(replay.fixed().inputDimension(),0);
    std::copy(sampled.input.begin(),sampled.input.end(),full.begin());
    const auto predict=[&](const cl::ConditionalMotionSeparator& motion,size_t frame){
        std::array<double,10> noise{};
        require(replay.fixed().schedule().noise(frame,full,noise),"joint-block noise rejected");
        cl::LatentTrajectory::State prior_state{},stepped{};prior_state[4]=motion.knots.back().yaw;
        for(size_t i=0;i<6;++i)prior_state[5+i]=motion.knots.back().error[i];
        stepped=prior_state;for(size_t i=0;i<6;++i)stepped[5+i]+=noise[4+i];
        const auto nominal=sc::nominal(unsigned(frame));ExposureKnot ka,kb;
        require(cl::LatentTrajectory::correctPhysicalInput(motion.knots.back().nominal,prior_state,ka)&&
            cl::LatentTrajectory::correctPhysicalInput(nominal,stepped,kb),"joint-block physical input rejected");
        std::array<double,6> input_noise{};std::copy_n(noise.begin()+4,6,input_noise.begin());
        cl::ConditionalMotionSeparator predicted;
        require(cl::advanceConditionalMotion(motion,nominal,input_noise,settings(),predicted),"joint-block advance rejected");
        const size_t count=predicted.knots.size();
        for(size_t i=0;i<2;++i){predicted.mean[2*(count-1)+i]+=noise[i];predicted.mean[2*count+i]+=noise[2+i];}
        ExposureMotion ma{},mb{};ma[4]=prior_state[4];mb[4]=predicted.knots.back().yaw;cl::Pair slice{};
        require(ExposureFilter::imageSlice(ka,kb,ma,mb,{},slice),"joint-block overlap slice rejected");
        return predicted;
    };
    const auto retire_at=[&](const cl::ConditionalMotionSeparator& motion,size_t frame){
        const uint64_t frontier=std::min(sc::nominal(unsigned(frame)).acquisition_us,suffix[frame]);
        cl::ConditionalMotionSeparator selected;
        require(cl::retireConditionalMotionBefore(motion,frontier,selected),"joint-block retirement rejected");
        return selected;
    };
    const auto transport_retire=[&](const cl::ConditionalMotionSeparator& prior,size_t frame,const std::vector<std::vector<double>>& cross){
        const size_t count=prior.knots.size(),n=prior.mean.size();
        const uint64_t frontier=std::min(sc::nominal(unsigned(frame)).acquisition_us,suffix[frame]);
        size_t first=count;for(size_t i=0;i<count;++i)if(prior.knots[i].nominal.acquisition_us==frontier){first=i;break;}
        require(first<count&&cross.size()==n&&!cross.empty(),"joint-block cross retirement missed the frontier");
        const size_t columns=cross[0].size(),m=2*(count-first)+4;std::vector<size_t> axes;
        for(size_t i=2*first;i<2*count;++i)axes.push_back(i);
        for(size_t i=2*count;i<n;++i)axes.push_back(i);
        require(axes.size()==m,"joint-block cross retirement width changed");
        std::vector<std::vector<double>> out(m,std::vector<double>(columns));
        for(size_t i=0;i<m;++i)for(size_t column=0;column<columns;++column)out[i][column]=cross[axes[i]][column];
        return out;
    };
    const auto transport_advance=[&](const cl::ConditionalMotionSeparator& before,size_t frame,const std::vector<std::vector<double>>& cross){
        const auto next=sc::nominal(unsigned(frame));
        const size_t count=before.knots.size(),skip=count==6?2:0,new_count=count+(skip?0:1),m=2*new_count+4;
        const size_t position=2*(new_count-1),velocity=2*new_count,bias=velocity+2,old_position=2*(count-1),old_velocity=2*count,old_bias=old_velocity+2;
        const double dt=(next.acquisition_us-before.knots.back().nominal.acquisition_us)*1e-6;
        struct Term{size_t index;double value;};
        std::array<std::vector<Term>,16> rows;
        for(size_t i=0;i<position;++i)rows[i].push_back({skip+i,1});
        for(size_t axis=0;axis<2;++axis){rows[position+axis].push_back({old_position+axis,1});rows[position+axis].push_back({old_velocity+axis,dt});
            rows[velocity+axis].push_back({old_velocity+axis,1});rows[bias+axis].push_back({old_bias+axis,1});}
        require(cross.size()==before.mean.size()&&!cross.empty(),"joint-block cross advance width changed");
        const size_t columns=cross[0].size();
        std::vector<std::vector<double>> out(m,std::vector<double>(columns));
        for(size_t i=0;i<m;++i)for(size_t column=0;column<columns;++column){double value=0;for(const auto& term:rows[i])value+=term.value*cross[term.index][column];out[i][column]=value;}
        return out;
    };
    struct Held{
        cl::ConditionalMotionSeparator predicted;cl::ConditionalMotionExposure factor;size_t frame{};
        std::array<double,2> observation{},mean{};std::array<std::array<double,2>,2> variance{},noise{};
    };
    const auto descend=[&](cl::ConditionalMotionSeparator cursor,size_t frame,std::vector<std::vector<double>> cross,size_t& missing_between){
        struct Arrival{cl::ConditionalMotionSeparator predicted;cl::ConditionalMotionExposure factor;std::vector<std::vector<double>> cross;size_t frame{};};
        while(frame<frames){
            cross=transport_retire(cursor,frame,cross);cursor=retire_at(cursor,frame);++frame;
            cross=transport_advance(cursor,frame,cross);auto predicted=predict(cursor,frame);
            require(cross.size()==predicted.mean.size(),"transported cross width differs from the predicted state");
            const auto& record=fixture.records[frame-1];
            if(record.evidence==cl::Evidence::ExogenousMissing){predicted.last_sequence=record.packet.sequence;++missing_between;cursor=std::move(predicted);continue;}
            cl::ConditionalMotionExposure factor;
            require(cl::prepareConditionalMotionExposure(predicted,node,record.packet,family.faults(model),factor),"joint-block next exposure rejected");
            return Arrival{std::move(predicted),std::move(factor),std::move(cross),frame};
        }
        require(false,"joint-block ran out of packets");return Arrival{};
    };
    size_t applied=0;auto motion=started.motion();std::vector<Held> held;
    std::vector<std::vector<double>> cross,observation_covariance;size_t missing_between=0;
    for(size_t frame=1;frame<=frames&&held.empty();++frame){
        auto predicted=predict(motion,frame);const auto& record=fixture.records[frame-1];
        if(record.evidence==cl::Evidence::ExogenousMissing){predicted.last_sequence=record.packet.sequence;motion=retire_at(predicted,frame);continue;}
        cl::ConditionalMotionExposure factor;
        require(cl::prepareConditionalMotionExposure(predicted,node,record.packet,family.faults(model),factor),"joint-block exposure rejected");
        if(applied==skip_labeled){
            Held first;first.predicted=predicted;first.factor=factor;first.frame=frame;first.noise=record.packet.camera_noise;
            const size_t width=predicted.mean.size();cross.assign(width,std::vector<double>(2));
            for(size_t axis=0;axis<2;++axis){first.observation[axis]=factor.residual[axis];
                for(size_t i=0;i<width;++i){first.observation[axis]+=factor.h[axis][i]*predicted.mean[i];first.mean[axis]+=factor.h[axis][i]*predicted.mean[i];
                    for(size_t j=0;j<width;++j)cross[i][axis]+=predicted.covariance[i][j]*factor.h[axis][j];}}
            for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<width;++i)first.variance[a][b]+=factor.h[a][i]*cross[i][b];
            observation_covariance.assign(2,std::vector<double>(2));
            for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)observation_covariance[a][b]=first.variance[a][b];
            held.push_back(std::move(first));break;
        }
        const bool fault=sampled.labels.values()[applied];
        cl::ConditionalMotionSeparator updated;
        require(cl::applyConditionalMotionLabel(predicted,factor,fault?family.faults(model).covariance:record.packet.camera_noise,updated),"joint-block outside label rejected");
        ++applied;motion=retire_at(updated,frame);
    }
    require(held.size()==1,"joint-block start packet was not in the prefix");
    while(held.size()<packet_count){
        const auto arrival=descend(held.back().predicted,held.back().frame,cross,missing_between);
        const size_t width=arrival.predicted.mean.size(),previous=observation_covariance.size();
        require(arrival.cross.size()==width&&arrival.cross[0].size()==previous,"transported block changed column count");
        Held next;next.predicted=arrival.predicted;next.factor=arrival.factor;next.frame=arrival.frame;next.noise=fixture.records[arrival.frame-1].packet.camera_noise;
        std::vector<std::vector<double>> added(width,std::vector<double>(2));
        for(size_t axis=0;axis<2;++axis){next.observation[axis]=arrival.factor.residual[axis];
            for(size_t i=0;i<width;++i){next.observation[axis]+=arrival.factor.h[axis][i]*arrival.predicted.mean[i];next.mean[axis]+=arrival.factor.h[axis][i]*arrival.predicted.mean[i];
                for(size_t j=0;j<width;++j)added[i][axis]+=arrival.predicted.covariance[i][j]*arrival.factor.h[axis][j];}}
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<width;++i)next.variance[a][b]+=arrival.factor.h[a][i]*added[i][b];
        std::vector<std::vector<double>> grown(previous+2,std::vector<double>(previous+2)),wider(width,std::vector<double>(previous+2));
        for(size_t i=0;i<previous;++i)for(size_t j=0;j<previous;++j)grown[i][j]=observation_covariance[i][j];
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)grown[previous+a][previous+b]=next.variance[a][b];
        for(size_t column=0;column<previous;++column)for(size_t axis=0;axis<2;++axis){double value=0;
            for(size_t i=0;i<width;++i)value+=arrival.factor.h[axis][i]*arrival.cross[i][column];
            grown[column][previous+axis]=grown[previous+axis][column]=value;}
        for(size_t i=0;i<width;++i){for(size_t column=0;column<previous;++column)wider[i][column]=arrival.cross[i][column];
            for(size_t axis=0;axis<2;++axis)wider[i][previous+axis]=added[i][axis];}
        observation_covariance=std::move(grown);cross=std::move(wider);held.push_back(std::move(next));
    }
    if(expect_gap)require(missing_between>0,"gap block did not cross a missing record");
    else require(missing_between==0,"adjacent block crossed a missing record");
    for(size_t packet=0;packet+1<packet_count;++packet){double shared=0;
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)shared=std::max(shared,std::abs(observation_covariance[2*packet+a][2*(packet+1)+b]));
        require(shared>1e-8,"shared motion did not create cross-packet covariance");}
    const auto& final_state=held.back().predicted;const size_t width=final_state.mean.size();
    require(width<=16&&cross.size()==width&&observation_covariance.size()==2*packet_count,"joint block exceeds the cavity width");
    rn::VariableFaultCavity cavity;cavity.mean.assign(final_state.mean.begin(),final_state.mean.end());
    cavity.covariance.assign(width,std::vector<double>(width));
    for(size_t i=0;i<width;++i)for(size_t j=0;j<width;++j)cavity.covariance[i][j]=final_state.covariance[i][j];
    cavity.observation.assign(2*packet_count,0);cavity.observation_mean.assign(2*packet_count,0);
    cavity.observation_covariance=observation_covariance;cavity.cross_covariance=cross;
    cavity.fault_probability.resize(packet_count);cavity.good_noise.resize(packet_count);cavity.fault_noise.resize(packet_count);
    const double probability=family.faults(model).probability;
    for(size_t packet=0;packet<packet_count;++packet){for(size_t axis=0;axis<2;++axis){cavity.observation[2*packet+axis]=held[packet].observation[axis];cavity.observation_mean[2*packet+axis]=held[packet].mean[axis];}
        cavity.fault_probability[packet]=probability;cavity.good_noise[packet]=held[packet].noise;cavity.fault_noise[packet]=family.faults(model).covariance;}
    rn::VariableFaultResult mixture;
    require(rn::evaluateVariableFaultCavity(cavity,mixture)&&mixture.components.size()==(size_t(1)<<packet_count),"joint prefix cavity dropped a branch");
    double mass=0;for(const auto& component:mixture.components)mass+=component.probability;
    require(std::abs(mass-1)<1e-12,"joint branch probabilities do not sum to one");
    const size_t count=final_state.knots.size();
    const std::array<size_t,6> axes{2*(count-1),2*(count-1)+1,2*count,2*count+1,2*count+2,2*count+3};
    for(unsigned bits=0;bits<(1U<<packet_count);++bits){
        auto cursor=held.front().predicted;size_t frame=held.front().frame;size_t seen=0;cl::ConditionalMotionSeparator finished;double prior=0;
        for(size_t packet=0;packet<packet_count;++packet){
            cl::ConditionalMotionSeparator at=cursor;cl::ConditionalMotionExposure factor=held[packet].factor;
            if(packet){
                std::vector<std::vector<double>> scratch(cursor.mean.size(),std::vector<double>(2));
                const auto arrival=descend(cursor,frame,scratch,seen);
                require(arrival.frame==held[packet].frame,"label changed which packet came next");
                at=arrival.predicted;factor=arrival.factor;frame=arrival.frame;
                for(size_t axis=0;axis<2;++axis)for(size_t i=0;i<at.mean.size();++i)require(factor.h[axis][i]==held[packet].factor.h[axis][i],"label changed later exposure geometry");
            }
            const bool fault=(bits>>packet)&1;prior+=std::log(fault?probability:1-probability);
            require(cl::applyConditionalMotionLabel(at,factor,fault?family.faults(model).covariance:held[packet].noise,finished),"joint-block label rejected");
            cursor=finished;
        }
        require(seen==missing_between,"label changed the missing-record path");
        const auto& chosen=mixture.components[bits];
        require(std::abs((finished.log_likelihood-held.front().predicted.log_likelihood)-(chosen.log_kernel-prior))<1e-6,"joint prefix evidence differs from sequential labels");
        require(finished.mean.size()==width,"joint prefix width differs from the cavity");
        for(size_t i=0;i<width;++i){require(std::abs(finished.mean[i]-chosen.mean[i])<1e-6,"joint prefix mean differs from sequential labels");
            for(size_t j=0;j<width;++j)require(std::abs(finished.covariance[i][j]-chosen.covariance[i][j])<1e-6,"joint prefix covariance differs from sequential labels");}
        struct Part{std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};};
        Part published;
        require(cl::conditionalMotionOutput(finished,node,published),"joint-block publication rejected");
        for(size_t i=0;i<6;++i){require(std::abs(published.mean[i]-chosen.mean[axes[i]])<1e-6,"published joint motion differs from the cavity");
            for(size_t j=0;j<6;++j)require(std::abs(published.covariance[i][j]-chosen.covariance[axes[i]][axes[j]])<1e-6,"published joint covariance differs from the cavity");}
        require(std::abs(published.mean[6]-final_state.knots.back().yaw)<1e-12,"joint label changed the knot yaw");
        for(size_t j=0;j<6;++j)require(published.mean[7+j]==final_state.knots.back().error[j],"joint label changed a knot error");
        require(published.mean[13]==node.gain[0]&&published.mean[14]==node.gain[1],"joint label changed an image gain");
    }
    if(forecast){
        std::array<double,6> mean{};forecast->within_trace=forecast->between_trace=0;
        for(const auto& component:mixture.components)for(size_t i=0;i<6;++i){mean[i]+=component.probability*component.mean[axes[i]];
            forecast->within_trace+=component.probability*component.covariance[axes[i]][axes[i]];}
        for(const auto& component:mixture.components)for(size_t i=0;i<6;++i){const double delta=component.mean[axes[i]]-mean[i];forecast->between_trace+=component.probability*delta*delta;}
        for(size_t packet=0;packet<held.size()&&packet<forecast->ids.size();++packet)forecast->ids[packet]=fixture.records[held[packet].frame-1].packet.sequence;
    }
}
void jointPrefixBlocks(){
    for(size_t model=0;model<6;++model){
        for(unsigned packets=2;packets<=4;++packets)jointPrefixBlock(sc::Profile::StochasticDrift,4,model,0,false,packets);
        for(unsigned packets=3;packets<=4;++packets)jointPrefixBlock(sc::Profile::StochasticDrift,8,model,0,false,packets);
        jointPrefixBlock(sc::Profile::StochasticDrift,8,model,2,false,4);
        jointPrefixBlock(sc::Profile::StochasticDrift,8,model,4,false,4);
        jointPrefixBlock(sc::Profile::StochasticDrift,16,model,0,false,3);
        for(unsigned skip=0;skip<=12;++skip)jointPrefixBlock(sc::Profile::StochasticDrift,16,model,skip,false,4);
        jointPrefixBlock(sc::Profile::StochasticDriftGaps,16,model,3,true,4);
        jointPrefixBlock(sc::Profile::StochasticDriftGaps,16,model,4,true,4);
        jointPrefixBlock(sc::Profile::StochasticDriftGaps,16,model,5,true,3);
        jointPrefixBlock(sc::Profile::StochasticDriftGaps,16,model,5,true,4);
        jointPrefixBlock(sc::Profile::StochasticDriftGaps,16,model,5,true,2);
    }
    for(unsigned skip=0;skip<=5;++skip)jointPrefixBlock(sc::Profile::StochasticDrift,8,0,skip,false,3);
}
void cavityNegativeContracts(){
    namespace rn=test_local::relative_navigation;
    using ExposureKnot=rn::ExposureKnot;
    using ExposureMotion=rn::ExposureMotion;
    using ExposureFilter=rn::ExposureFilter;
    std::vector<cl::Node> nodes;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)nodes.push_back(node);
    require(nodes.size()==6,"negative-contract nodes are not the six-model family");
    const unsigned frames=70;
    const auto fixture=sc::generate(frames,991123,sc::Profile::StochasticDrift);
    const cl::WideHistoryPgFamily family(settings(),fixture);
    require(family.valid(),"negative-contract family invalid");
    for(size_t model=0;model<6;++model){
        const auto& replay=*family.model(model).replay;
        const auto& node=nodes[model];
        std::vector<double> full(replay.fixed().inputDimension(),0);
        require(replay.dimensionAt(64)<replay.dimensionAt(65)&&replay.dimensionAt(65)<=full.size(),"late packet has no input coordinates");
        const std::vector<double> at64(full.begin(),full.begin()+replay.dimensionAt(64));
        cl::OriginalFaultHistory labels;
        require(cl::OriginalFaultHistory::make(replay.idsAt(64),std::vector<uint8_t>(replay.idsAt(64).size()),labels),"late labels invalid");
        cl::WidePrefixSnapshot restarted;
        require(replay.restart(64,at64,labels,restarted)==cl::BlockPointStatus::Valid,"late prefix restart failed");
        const auto& packet=fixture.records[64].packet;
        require(packet.sequence>64,"late packet id is not above 64");
        std::array<double,10> noise{};
        require(replay.fixed().schedule().noise(65,full,noise),"late noise rejected");
        auto motion=restarted.motion();
        cl::LatentTrajectory::State prior_state{},stepped{};prior_state[4]=motion.knots.back().yaw;
        for(size_t i=0;i<6;++i)prior_state[5+i]=motion.knots.back().error[i];
        stepped=prior_state;for(size_t i=0;i<6;++i)stepped[5+i]+=noise[4+i];
        const auto nominal=sc::nominal(65);ExposureKnot ka,kb;
        require(cl::LatentTrajectory::correctPhysicalInput(motion.knots.back().nominal,prior_state,ka)&&
            cl::LatentTrajectory::correctPhysicalInput(nominal,stepped,kb),"late physical input rejected");
        std::array<double,6> input_noise{};std::copy_n(noise.begin()+4,6,input_noise.begin());
        cl::ConditionalMotionSeparator predicted;
        require(cl::advanceConditionalMotion(motion,nominal,input_noise,settings(),predicted),"late advance rejected");
        const size_t count=predicted.knots.size();
        for(size_t i=0;i<2;++i){predicted.mean[2*(count-1)+i]+=noise[i];predicted.mean[2*count+i]+=noise[2+i];}
        ExposureMotion ma{},mb{};ma[4]=prior_state[4];mb[4]=predicted.knots.back().yaw;cl::Pair slice{};
        require(ExposureFilter::imageSlice(ka,kb,ma,mb,{},slice),"late overlap slice rejected");
        cl::ConditionalMotionExposure factor;
        require(cl::prepareConditionalMotionExposure(predicted,node,packet,family.faults(model),factor),"late exposure rejected");
        const size_t width=predicted.mean.size();
        rn::VariableFaultCavity cavity;cavity.mean.assign(predicted.mean.begin(),predicted.mean.end());
        cavity.covariance.assign(width,std::vector<double>(width));
        for(size_t i=0;i<width;++i)for(size_t j=0;j<width;++j)cavity.covariance[i][j]=predicted.covariance[i][j];
        cavity.observation.assign(2,0);cavity.observation_mean.assign(2,0);cavity.observation_covariance.assign(2,std::vector<double>(2));
        cavity.cross_covariance.assign(width,std::vector<double>(2));
        for(size_t axis=0;axis<2;++axis){cavity.observation[axis]=factor.residual[axis];
            for(size_t i=0;i<width;++i){cavity.observation[axis]+=factor.h[axis][i]*predicted.mean[i];cavity.observation_mean[axis]+=factor.h[axis][i]*predicted.mean[i];
                for(size_t j=0;j<width;++j)cavity.cross_covariance[i][axis]+=cavity.covariance[i][j]*factor.h[axis][j];}}
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<width;++i)cavity.observation_covariance[a][b]+=factor.h[a][i]*cavity.cross_covariance[i][b];
        const double probability=family.faults(model).probability;
        cavity.fault_probability={probability};cavity.good_noise={packet.camera_noise};cavity.fault_noise={family.faults(model).covariance};
        rn::VariableFaultResult mixture;
        require(rn::evaluateVariableFaultCavity(cavity,mixture)&&mixture.components.size()==2,"late cavity dropped a label");
        rn::CavitySourceIdentity identity;
        identity.owner=1;identity.frontier_us=packet.end_us;identity.model=model;
        identity.block_ids={packet.sequence};identity.outside_ids={packet.sequence+1};
        require(rn::cavitySourceIdentityAccepted(identity),"id above 64 was rejected for its own model");
        identity.model=6;require(!rn::cavitySourceIdentityAccepted(identity),"late packet accepted a seventh model");
        struct Part{std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};};
        const std::array<size_t,6> axes{2*(count-1),2*(count-1)+1,2*count,2*count+1,2*count+2,2*count+3};
        for(unsigned bit=0;bit<2;++bit){
            cl::ConditionalMotionSeparator updated;
            require(cl::applyConditionalMotionLabel(predicted,factor,bit?family.faults(model).covariance:packet.camera_noise,updated),"late label rejected");
            const auto& chosen=mixture.components[bit];
            const double prior=std::log(bit?probability:1-probability);
            require(std::abs((updated.log_likelihood-predicted.log_likelihood)-(chosen.log_kernel-prior))<1e-6,"late evidence differs from the cavity");
            for(size_t i=0;i<width;++i){require(std::abs(updated.mean[i]-chosen.mean[i])<1e-6,"late mean differs from the cavity");
                for(size_t j=0;j<width;++j)require(std::abs(updated.covariance[i][j]-chosen.covariance[i][j])<1e-6,"late covariance differs from the cavity");}
            Part published,borrowed;
            require(cl::conditionalMotionOutput(updated,node,published),"late publication rejected");
            require(published.mean[13]==node.gain[0]&&published.mean[14]==node.gain[1],"late publication borrowed another model's gains");
            for(size_t i=0;i<6;++i)require(std::abs(published.mean[i]-chosen.mean[axes[i]])<1e-6,"late published motion differs from the cavity");
            if(model==0&&bit==0){
                require(cl::conditionalMotionOutput(updated,nodes[1],borrowed),"borrowed-model publication rejected");
                require(borrowed.mean[13]==nodes[1].gain[0]&&borrowed.mean[14]==nodes[1].gain[1],"borrowed publication did not carry that model's gains");
                require(borrowed.mean[13]!=published.mean[13]||borrowed.mean[14]!=published.mean[14],"models do not have distinct gains");
                for(size_t i=0;i<6;++i)require(borrowed.mean[i]==published.mean[i],"borrowed node changed the conditional motion");
            }
        }
        rn::VariableFaultResult kept;kept.log_kernel=3.5;rn::VariableFaultComponent marker;marker.log_kernel=1.25;marker.mean={0.5};kept.components.push_back(marker);
        auto broken=cavity;broken.mean[0]=NAN;
        require(!rn::evaluateVariableFaultCavity(broken,kept),"non-finite cavity was published");
        require(kept.log_kernel==3.5&&kept.components.size()==1&&kept.components[0].mean.size()==1&&kept.components[0].mean[0]==0.5,"invalid cavity replaced a previous result");
    }
    const auto short_fixture=sc::generate(4,991123,sc::Profile::StochasticDrift);
    const cl::WideHistoryPgFamily short_family(settings(),short_fixture);
    const auto& replay=*short_family.model(0).replay;
    cl::WidePrefixSnapshot kept;
    require(replay.start(std::vector<double>(replay.dimensionAt(0)),kept)==cl::BlockPointStatus::Valid,"domain sentinel did not start");
    std::vector<double> saved(kept.motion().mean.begin(),kept.motion().mean.end());
    cl::OriginalFaultHistory short_labels;
    require(cl::OriginalFaultHistory::make(replay.idsAt(4),std::vector<uint8_t>(replay.idsAt(4).size()),short_labels),"domain labels invalid");
    bool domain_zero=false;
    for(double scale:{1e2,1e3,1e4,1e6}){
        std::vector<double> input(replay.dimensionAt(4),scale);
        auto after=kept;
        const auto status=replay.restart(4,input,short_labels,after);
        if(status!=cl::BlockPointStatus::OutsideDomain)continue;
        require(after.motion().mean.size()==saved.size(),"domain failure replaced the previous state");
        for(size_t i=0;i<saved.size();++i)require(after.motion().mean[i]==saved[i],"domain failure wrote a partial cavity state");
        domain_zero=true;break;
    }
    require(domain_zero,"no finite input produced an exact domain zero");
    std::vector<double> bad(replay.dimensionAt(4),0);bad.back()=NAN;auto rolled=kept;
    require(replay.restart(4,bad,short_labels,rolled)==cl::BlockPointStatus::Invalid,"non-finite restart was classified as a domain zero");
    for(size_t i=0;i<saved.size();++i)require(rolled.motion().mean[i]==saved[i],"invalid restart wrote a partial state");
    auto timestep=sc::nominal(1);timestep.acquisition_us=kept.motion().knots.back().nominal.acquisition_us+60000;
    const std::array<double,6> zero_noise{};
    auto poisoned=kept.motion();poisoned.mean[0]=42;
    require(!cl::advanceConditionalMotion(kept.motion(),timestep,zero_noise,settings(),poisoned),"timestep above 50 ms was accepted");
    require(poisoned.mean[0]==42,"rejected timestep replaced the previous state");
    poisoned.mean[0]=42;
    require(!cl::retireConditionalMotionBefore(kept.motion(),kept.motion().knots.back().nominal.acquisition_us+1,poisoned),"unmatched frontier was accepted");
    require(poisoned.mean[0]==42,"rejected frontier replaced the previous state");
}
struct ForecastSummary{bool justifies=false;bool fourfold=false;double max_between_share{};std::array<uint64_t,2> ids{};std::array<double,6> between{},within{};};
ForecastSummary frozenBlockForecast(){
    namespace rn=test_local::relative_navigation;
    std::vector<uint64_t> probe;
    require(rn::selectCommonObservationBlock({32,1,2},rn::kFrozenCommonBlockSize,probe)&&probe.size()==2&&probe[0]==1&&probe[1]==2,"forecast selector hard-coded packet 32");
    const auto fixture=sc::generate(16,991123,sc::Profile::StochasticDrift);
    const cl::WideHistoryPgFamily family(settings(),fixture);
    require(family.valid(),"forecast family invalid");
    const auto ids=family.model(0).replay->idsAt(16);
    std::vector<uint64_t> expected;
    require(rn::selectCommonObservationBlock(ids,rn::kFrozenCommonBlockSize,expected)&&expected.size()==2,"common block rejected the retained 16-frame ids");
    ForecastSummary out;out.ids={expected[0],expected[1]};out.justifies=true;
    for(size_t model=0;model<6;++model){
        std::vector<uint64_t> block;
        require(rn::selectCommonObservationBlock(family.model(model).replay->idsAt(16),rn::kFrozenCommonBlockSize,block)&&block==expected,"model received a different block");
        BlockForecast forecast;
        jointPrefixBlock(sc::Profile::StochasticDrift,16,model,ids.size()-rn::kFrozenCommonBlockSize,false,rn::kFrozenCommonBlockSize,&forecast);
        require(forecast.ids[0]==expected[0]&&forecast.ids[1]==expected[1],"walked packets are not the frozen tail block");
        require(std::isfinite(forecast.between_trace)&&std::isfinite(forecast.within_trace),"forecast traces are not finite");
        out.between[model]=forecast.between_trace;out.within[model]=forecast.within_trace;
        const double total=forecast.between_trace+forecast.within_trace;
        require(total>0,"forecast trace total is zero");
        const double share=forecast.between_trace/total;
        if(share>out.max_between_share)out.max_between_share=share;
        if(!rn::frozenBlockCostJustified(forecast.between_trace,forecast.within_trace,rn::kFrozenCommonBlockSize))out.justifies=false;
    }
    // Practical plan §7, frozen before this score: variance×CPU must fall at
    // least fourfold on both long contexts. Adapter cost cannot be negative, so
    // an unchanged CPU is the optimistic case. Removing the between-branch share
    // cannot reduce variance by more than that share.
    out.fourfold=out.max_between_share>=.75;
    return out;
}
void contracts(){size_t unused_changes=0,scans=0;bool model_specific_path_output=false;
    firstFixtureExposure();
    replayPrefixMatchesCavity();
    jointPrefixBlocks();
    cavityNegativeContracts();
    const auto forecast=frozenBlockForecast();
    for(unsigned frames:{4U,16U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps}){
        const auto fixture=sc::generate(frames,991123,profile);const cl::WideHistoryPgFamily family(settings(),fixture);
        require(family.valid(),"fixed-node family invalid");const auto& provider=*family.model(0).replay;
        for(size_t model=0;model<6;++model)for(bool mh:{false,true})for(bool bridge:{false,true}){
            cl::OriginalFaultHistory labels;
            std::vector<uint8_t> bits(provider.fixed().ids().size());for(size_t i=0;i<bits.size();++i)bits[i]=(i+model)%2;
            require(cl::OriginalFaultHistory::make(provider.fixed().ids(),bits,labels),"fixed-node labels invalid");
            cl::WideHistoryPgState before;
            require(cl::makeWideHistoryPgState(family,model,std::vector<double>(provider.dimensionAt(frames)),labels,before),"fixed-node initial state invalid");
            sc::Random original{83711ULL^((model+6*size_t(mh)+12*size_t(bridge))*0x9e3779b97f4a7c15ULL)},fixed=original;
            cl::WideHistoryPgState auxiliary,after;cl::WideHistoryPgAudit raw;cl::FixedNodeHistoryPgAudit audit;
            require(cl::scanWideHistoryPg(family,4,before,original,auxiliary,raw,true,mh,mh,bridge,bridge,bridge,false,mh),"underlying fixed-node control failed");
            require(cl::scanFixedNodeHistoryPg(family,4,before,fixed,after,audit,true,mh,mh,bridge,bridge,true),"conditional node scan failed");
            ++scans;unused_changes+=auxiliary.model!=model;
            require(original.state==fixed.state&&after.model==model&&after.input==auxiliary.input&&after.labels==auxiliary.labels,"conditional adapter changed within-model path/RNG or used discarded node");
            require(audit.conditioned_model==model&&audit.unused_terminal_model==auxiliary.model&&audit.cross_density_replays==6,"conditional model/cross-density ownership wrong");
            require(audit.underlying.common.model_probability==raw.common.model_probability&&audit.underlying.common.reference_log_increments==raw.common.reference_log_increments&&
                audit.underlying.mh_proposals==raw.mh_proposals&&audit.underlying.bridge.proposals==raw.bridge.proposals,"conditional adapter changed underlying transition");
            std::array<double,6> logs{};double normalizer=-INFINITY;
            for(size_t n=0;n<6;++n){const auto& point=audit.density[n];cl::WidePrefixSnapshot snapshot;
                const auto& oracle=*family.model(n).replay;
                require(point.status==cl::FixedNodeDensityStatus::Valid&&oracle.restart(frames,after.input,after.labels,snapshot)==cl::BlockPointStatus::Valid,"conditional cross-density omitted original node");
                const auto value=oracle.output(snapshot);double prior=0;
                require(after.labels.logPrior(family.faults(n).probability,prior)&&point.log_label_prior==prior&&point.log_likelihood==snapshot.logLikelihood()&&
                    point.log_kernel==prior+snapshot.logLikelihood(),"cross density has wrong prior/model or double root prior");
                require(point.conditional.node==n&&point.conditional.labels==after.labels&&point.conditional.mean==value.mean&&point.conditional.covariance==value.covariance,"cross-node Gaussian output stale/wrong owner");
                logs[n]=std::log(family.model(n).probability)+point.log_kernel;normalizer=cl::LatentTrajectory::logAdd(normalizer,logs[n]);
            }
            for(size_t n=0;n<6;++n)require(std::abs(std::exp(logs[n]-normalizer)-raw.common.model_probability[n])<1e-12,"conditional kernels do not reconstruct original joint model probabilities");
            for(size_t n=1;n<6;++n)for(size_t i=6;i<13;++i)if(std::abs(audit.density[n].conditional.mean[i]-audit.density[0].conditional.mean[i])>1e-6)model_specific_path_output=true;
            for(size_t n=0;n<6;++n)require(std::isfinite(audit.density[n].conditional.mean[13])&&std::isfinite(audit.density[n].conditional.mean[14]),"restart image gains missing");
            test_local::relative_navigation::ConditionalReferenceRow mapped;
            const auto probe=audit.density[model].conditional.mean;
            require(cl::fixedNodeReferenceRow(audit,0,0,probe,mapped),"fixed-node functional map invalid");
            for(size_t n=0;n<6;++n){const auto& point=audit.density[n];const auto& f=mapped.value[n];
                require(mapped.density.origin==model&&mapped.density.log_kernel[n]==point.log_kernel&&f.size()==cl::conditional_reference_functions,"functional density has wrong origin/root prior");
                for(size_t i=0;i<15;++i){require(f[i]==point.conditional.mean[i],"functional reused auxiliary mean");
                    if(i>=6&&n==model)require(f[cl::conditional_reference_left_begin+i]==0&&f[cl::conditional_reference_right_begin+i]==1,"deterministic CDF atom erased");}
                require(f[15]==point.conditional.mean[0]*point.conditional.mean[0]+point.conditional.covariance[0][0],"conditional variance omitted from total second moment");
                require(f[cl::conditional_reference_model_begin+n]==1,"model indicator wrong");
            }
            auto broken_audit=audit;broken_audit.density[model].conditional.node=(model+1)%6;mapped.sequence=771;
            require(!cl::fixedNodeReferenceRow(broken_audit,0,0,probe,mapped)&&mapped.sequence==771,"wrong-owner functional map did not withhold transaction");
            broken_audit=audit;broken_audit.density[model].conditional.covariance[0][0]=-1;
            require(!cl::fixedNodeReferenceRow(broken_audit,0,0,probe,mapped)&&mapped.sequence==771,"negative conditional variance accepted");
            cl::WideHistoryPgRecord record;
            require(after.log_likelihood==audit.density[model].log_likelihood&&cl::wideHistoryPgRecord(family,after,record)&&record.mean==audit.density[model].conditional.mean,"conditioned target kept auxiliary model's state");
            const auto saved=fixed.state;auto sentinel=after;auto broken=before;broken.input.back()=NAN;
            audit.conditioned_model=771;
            require(!cl::scanFixedNodeHistoryPg(family,4,broken,fixed,sentinel,audit,true,mh,mh,bridge,bridge,true)&&fixed.state==saved&&
                sentinel.input==after.input&&audit.conditioned_model==771,"invalid conditional scan did not roll state/RNG/audit back");
        }
    }
    require(unused_changes>0&&scans==96,"contracts did not exercise discarded terminal model changes");
    require(model_specific_path_output,"restart knot errors were identical across models; do not assume that without a new measurement");
    for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps}){
        const auto fixture=sc::generate(512,991123,profile);const cl::WideHistoryPgFamily family(settings(),fixture);const auto& provider=*family.model(2).replay;
        cl::OriginalFaultHistory labels;require(cl::OriginalFaultHistory::make(provider.fixed().ids(),std::vector<uint8_t>(provider.fixed().ids().size()),labels),"long conditional labels invalid");
        cl::WideHistoryPgState before,after;require(cl::makeWideHistoryPgState(family,2,std::vector<double>(provider.dimensionAt(512)),labels,before),"long conditional start invalid");
        sc::Random rng{849711};cl::FixedNodeHistoryPgAudit audit;
        // Long original representation/cross-density plumbing only. Full MH
        // ancestry already has its separate frozen f512 restart contracts.
        require(cl::scanFixedNodeHistoryPg(family,2,before,rng,after,audit,false,false),"long conditional adapter failed");
        require(after.model==2&&after.input.size()==1026&&after.labels.ids()==provider.fixed().ids()&&after.labels.size()>64&&
            audit.density[2].status==cl::FixedNodeDensityStatus::Valid&&audit.density[2].conditional.labels==after.labels,"long conditional state/label map truncated");
    }
    const auto traces=[&](const std::array<double,6>& values){std::ostringstream out;out.precision(16);for(size_t i=0;i<values.size();++i){if(i)out<<',';out<<values[i];}return out.str();};
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"paired_short_scans\":"<<scans<<",\"ancillary_terminal_draw_changes\":"<<unused_changes
             <<",\"all_six_cross_densities\":true,\"conditional_target_only\":true,\"restart_path_outputs_are_model_specific\":true,\"first_fixture_exposure_matches_cavity\":true,\"sampled_prefix_restart_matches_cavity\":true,\"two_packet_prefix_block_matches_sequential\":true,\"four_packet_prefix_block_matches_sequential\":true,\"eight_and_sixteen_frame_blocks_match_sequential\":true,\"sixteen_frame_windows_and_gap_blocks_match_sequential\":true,\"cavity_negative_contracts\":true,\"frozen_common_block_size\":2,\"frozen_block_ids\":["<<forecast.ids[0]<<","<<forecast.ids[1]<<"],\"forecast_between_trace\":["<<traces(forecast.between)<<"],\"forecast_within_trace\":["<<traces(forecast.within)<<"],\"variance_forecast_ran\":true,\"variance_forecast_justifies_cost\":"<<(forecast.justifies?"true":"false")<<",\"max_between_share\":"<<forecast.max_between_share<<",\"fourfold_variance_cost_forecast_passes\":"<<(forecast.fourfold?"true":"false")<<",\"long_plumbing_scans\":2,\"long_campaign_admitted\":false,\"uncertainty_qualified\":false,\"production_connected\":false}\n";
}
}
int main(){try{contracts();return 0;}catch(const std::exception& e){std::cerr<<"fixed-node history PG: "<<e.what()<<'\n';return 1;}}
