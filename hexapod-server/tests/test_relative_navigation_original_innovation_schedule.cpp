#include "support/relative_navigation_original_innovation_schedule.hpp"
#include "support/relative_navigation_collapsed_motion.hpp"
#include "support/relative_navigation_shared_coverage.hpp"
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace {
size_t checks{};void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
cl::ContinuousInputSettings settings(){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=a[i][k]*a[j][k];s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;}
}
int main(){try{
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)for(unsigned frames:{4U,16U,64U}){
        auto s=settings();for(size_t k=0;k<6;++k)s.initial_motion_input_cross[0][k]=.002*sc::continuousLoading()[k][0];
        cl::LatentTrajectory original(s,scenario,node,sc::nominal(0));
        for(unsigned i=1;i<=frames;++i)require(original.predict(sc::nominal(i)),"original process invalid");
        // There are no observation slots in this algebra test, so the model is
        // complete and its untouched dense Gaussian split remains the oracle.
        const cl::CollapsedMotionModel batch(original);
        const cl::OriginalInnovationSchedule schedule(s,scenario,node,sc::nominal(0),sc::nominal(1),sc::nominal(2),frames);
        require(batch.valid()&&schedule.valid()&&schedule.blocks()==original.inputInnovationBlocks(),"innovation provenance differs");
        require(schedule.dimension()==batch.inputDimension()&&schedule.originalDimension()==original.dimension(),"original Gaussian dimensions differ");
        sc::Random random{881123};
        for(size_t trial=0;trial<4;++trial){std::vector<double> input(schedule.dimension());for(double& x:input)x=.2*random.normal();
            std::vector<double> expected,actual;require(batch.expand(input,expected)&&schedule.expand(input,actual)&&expected==actual,"original-coordinate expansion is not bitwise identical");
            cl::LatentTrajectory::Evaluation path;require(original.evaluate(expected,path,false),"original algebra input outside domain");
            for(size_t frame=1;frame<=frames;++frame){std::array<double,10> noise{};require(schedule.noise(frame,input,noise),"scheduled noise invalid");
                for(size_t k=0;k<6;++k)require(std::abs(path.path[frame][5+k]-(path.path[frame-1][5+k]+noise[4+k]))<1e-14,"original process innovation changed");}
        }
        const cl::OriginalInnovationSchedule long_schedule(s,scenario,node,sc::nominal(0),sc::nominal(1),sc::nominal(2),512);
        require(long_schedule.valid()&&long_schedule.blocks().size()==513,"long schedule lost an original block");
        require(long_schedule.blocks()[frames]==schedule.blocks().back(),"long original prefix coordinates changed");
        std::vector<double> input(long_schedule.dimension());input.back()=1;std::array<double,10> noise{};
        require(long_schedule.noise(512,input,noise),"last independent innovation missing");
        double magnitude=0;for(double x:noise)magnitude+=std::abs(x);require(magnitude>0,"last original innovation erased");
        require(long_schedule.noise(511,input,noise),"penultimate innovation invalid");for(double x:noise)require(x==0,"future innovation leaked backward");
        std::vector<double> expanded;require(long_schedule.expand(input,expanded)&&expanded.size()==long_schedule.originalDimension(),"full long Gaussian coordinates truncated");
        input.back()=NAN;const auto untouched=expanded;require(!long_schedule.expand(input,expanded)&&expanded==untouched,"invalid expansion changed output");
    }
    const auto scenario=sc::prior()[1];const auto node=scenario.conditional_prior[0];auto second=sc::nominal(2);++second.acquisition_us;
    require(!cl::OriginalInnovationSchedule(settings(),scenario,node,sc::nominal(0),sc::nominal(1),second,512).valid(),"variable cadence silently reuses a constant-cadence basis");
    auto s=settings();s.walk_density_covariance={};const cl::OriginalInnovationSchedule no_walk(s,scenario,node,sc::nominal(0),sc::nominal(1),sc::nominal(2),512);
    require(no_walk.valid()&&no_walk.blocks().back().begin==no_walk.blocks().back().end,"zero-rank process invented inputs");
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"original_blocks_preserved\":513,\"sampler_generalized\":false,\"production_connected\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<"original innovation schedule: "<<e.what()<<'\n';return 1;}}
