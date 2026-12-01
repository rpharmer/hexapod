#include "support/relative_navigation_gaussian_fault_cavity.hpp"
#include "support/relative_navigation_conditional_likelihood.hpp"
#include "support/relative_navigation_conditional_motion_separator.hpp"
#include <iostream>
#include <stdexcept>
namespace rn=test_local::relative_navigation;
namespace {
size_t checks{};
void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
rn::GaussianFaultCavity fixture(size_t count,size_t model){rn::GaussianFaultCavity c;c.outside_log_kernel=-3000+.125*double(model);
    for(size_t i=0;i<6;++i)c.covariance[i][i]=1;
    const size_t d=2*count;c.observation.resize(d);c.observation_mean.resize(d);c.observation_covariance.assign(d,std::vector<double>(d));
    for(auto& row:c.cross_covariance)row.resize(d);
    for(size_t i=0;i<d;++i){const double h=i%2?1.:.5;c.cross_covariance[0][i]=h;c.observation[i]=i%2?2.:1.5;
        for(size_t j=0;j<d;++j)c.observation_covariance[i][j]=h*(j%2?1.:.5)+.25*double(i==j);}
    for(size_t p=0;p<count;++p){c.fault_probability.push_back(.05+.025*double(model+p));
        c.good_noise.push_back({{{.0625,0},{0,.0625}}});c.fault_noise.push_back({{{1.,0},{0,1.}}});}
    return c;}
void exact(){double maximum_shape_difference=0;
    for(size_t packets=1;packets<=4;++packets)for(size_t model=0;model<6;++model){const auto c=fixture(packets,model);rn::GaussianFaultCavityResult result;
        require(rn::evaluateGaussianFaultCavity(c,result),"Gaussian cavity rejected valid joint Gaussian");
        require(result.components.size()==size_t(1)<<packets,"fault branch omitted");double peak=-INFINITY;
        std::vector<double> log(result.components.size()),means(log.size()),variance(log.size());
        // Independent rank-one conjugate-Gaussian oracle: determinant lemma
        // and scalar posterior precision, NOT the cavity matrix factor/solve.
        for(size_t bits=0;bits<log.size();++bits){double precision=1,linear=0,quadratic=0,logdet=0,prior=0;
            for(size_t p=0;p<packets;++p){const bool fault=(bits>>p)&1;const double r=.25+(fault?1.:.0625);
                prior+=std::log(fault?c.fault_probability[p]:1-c.fault_probability[p]);
                for(size_t j=0;j<2;++j){const size_t i=2*p+j;const double h=j?1.:.5,y=c.observation[i];
                    precision+=h*h/r;linear+=h*y/r;quadratic+=y*y/r;logdet+=std::log(r);}}
            variance[bits]=1/precision;means[bits]=linear/precision;
            log[bits]=c.outside_log_kernel+prior-.5*(double(2*packets)*std::log(2*3.14159265358979323846)+logdet+std::log(precision)+quadratic-linear*linear/precision);
            peak=std::max(peak,log[bits]);
            const auto& branch=result.components[bits];
            require(branch.bits==bits&&!branch.prior_zero&&std::abs(branch.log_kernel-log[bits])<1e-10,"cavity likelihood or original fault prior differs from scalar integral");
            require(std::abs(branch.mean[0]-means[bits])<1e-12&&std::abs(branch.covariance[0][0]-variance[bits])<1e-12,"cavity Schur conditional moments differ from conjugate precision oracle");
            for(size_t i=1;i<6;++i)require(branch.mean[i]==0&&branch.covariance[i][i]==1,"unobserved motion state was spuriously conditioned");
        }
        double sum=0;for(double x:log)sum+=std::exp(x-peak);
        require(std::abs(result.log_kernel-(peak+std::log(sum)))<1e-10,"fault marginal integral wrong");
        double total_mean=0,total_second=0;
        for(size_t bits=0;bits<log.size();++bits){const double w=std::exp(log[bits]-peak)/sum;
            require(std::abs(result.components[bits].probability-w)<1e-12,"branch posterior mass wrong");
            total_mean+=w*means[bits];total_second+=w*(variance[bits]+means[bits]*means[bits]);}
        double shape_difference=0;
        for(int step=-8;step<=16;++step){const double x=.25*step;double expected=0,value=-1;
            for(size_t bits=0;bits<log.size();++bits)expected+=result.components[bits].probability*.5*std::erfc((means[bits]-x)/std::sqrt(2*variance[bits]));
            require(rn::gaussianFaultCavityCdf(result,0,x,false,value)&&std::abs(value-expected)<1e-12,"mixture CDF replaced by one Gaussian or wrong fault weights");
            const double wrong=.5*std::erfc((total_mean-x)/std::sqrt(2*(total_second-total_mean*total_mean)));
            shape_difference=std::max(shape_difference,std::abs(wrong-expected));
        }
        maximum_shape_difference=std::max(maximum_shape_difference,shape_difference);
    }
    require(maximum_shape_difference>1e-3,"moment-matched-Gaussian negative control did not distinguish mixture shape");
}
void onePacketMatchesConditionalUpdate(){
    namespace cl=rn::conditional_likelihood;
    std::array<double,6> mean{};mean[0]=.2;mean[1]=-.1;
    std::array<std::array<double,6>,6> covariance{};for(size_t i=0;i<6;++i)covariance[i][i]=.5;
    std::array<std::array<double,6>,2> rows{};rows[0][0]=1;rows[1][1]=1;
    const std::array<double,2> observation{.5,-.25};
    std::array<std::array<double,2>,2> good{},fault{};good[0][0]=.04;good[1][1]=.04;fault[0][0]=1;fault[1][1]=1;
    rn::GaussianFaultCavity cavity;
    require(rn::fillNoiseFreeOnePacketCavity(mean,covariance,rows,observation,.2,good,fault,-1.5,cavity),"noise-free one-packet cavity rejected");
    rn::GaussianFaultCavityResult mixture;
    require(rn::evaluateGaussianFaultCavity(cavity,mixture)&&mixture.components.size()==2,"one-packet cavity did not keep both fault branches");
    for(unsigned bit=0;bit<2;++bit){
        std::vector<double> updated(mean.begin(),mean.end());
        auto P=covariance;
        std::array<std::array<double,6>,2> h=rows;
        cl::Pair residual{observation[0]-(h[0][0]*mean[0]),observation[1]-(h[1][1]*mean[1])};
        const auto direct=cl::conditionGaussian(updated,P,h,residual,bit?fault:good,6);
        require(direct.valid,"original conditional update rejected the one-packet Gaussian");
        const auto& branch=mixture.components[bit];
        for(size_t i=0;i<6;++i){
            require(std::abs(branch.mean[i]-updated[i])<1e-9,"cavity conditional mean differs from conditionGaussian");
            for(size_t j=0;j<6;++j)require(std::abs(branch.covariance[i][j]-P[i][j])<1e-9,"cavity conditional covariance differs from conditionGaussian");
        }
        const double prior=std::log(bit?.2:.8);
        require(std::abs(branch.log_kernel-(-1.5+prior+direct.log_likelihood))<1e-8,"cavity evidence differs from the original conditional likelihood");
    }
}
void twoKnotStateIsConditioned(){
    namespace cl=rn::conditional_likelihood;
    constexpr size_t n=10;
    rn::VariableFaultCavity cavity;cavity.outside_log_kernel=-1;
    cavity.mean.assign(n,0);cavity.mean[0]=.2;cavity.mean[4]=-.1;
    cavity.covariance.assign(n,std::vector<double>(n));for(size_t i=0;i<n;++i)cavity.covariance[i][i]=.3;
    cavity.observation={.4,-.2};cavity.observation_mean.assign(2,0);
    cavity.observation_covariance.assign(2,std::vector<double>(2));
    cavity.cross_covariance.assign(n,std::vector<double>(2));
    std::array<std::array<double,n>,2> h{};
    h[0][0]=-.2;h[0][4]=.2;h[0][8]=-1;h[1][1]=-.1;h[1][5]=.1;h[1][9]=-1;
    for(size_t a=0;a<2;++a)for(size_t i=0;i<n;++i)cavity.observation_mean[a]+=h[a][i]*cavity.mean[i];
    for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a)for(size_t j=0;j<n;++j)cavity.cross_covariance[i][a]+=cavity.covariance[i][j]*h[a][j];
    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)cavity.observation_covariance[a][b]+=h[a][i]*cavity.cross_covariance[i][b];
    cavity.fault_probability={.25};
    std::array<std::array<double,2>,2> good{},fault{};good[0][0]=.05;good[1][1]=.05;fault[0][0]=1;fault[1][1]=1;
    cavity.good_noise={good};cavity.fault_noise={fault};
    rn::VariableFaultResult mixture;
    require(rn::evaluateVariableFaultCavity(cavity,mixture)&&mixture.components.size()==2,"two-knot state cavity dropped a branch");
    for(unsigned bit=0;bit<2;++bit){
        std::vector<double> updated=cavity.mean;auto P=cavity.covariance;
        cl::Pair residual{cavity.observation[0]-cavity.observation_mean[0],cavity.observation[1]-cavity.observation_mean[1]};
        const auto direct=cl::conditionGaussian(updated,P,h,residual,bit?fault:good,n);
        require(direct.valid,"conditional update rejected the two-knot state");
        require(std::abs(mixture.components[bit].mean[0]-cavity.mean[0])>1e-6,"previous knot was left unchanged");
        for(size_t i=0;i<n;++i)require(std::abs(mixture.components[bit].mean[i]-updated[i])<1e-8,"two-knot cavity mean differs from conditionGaussian");
        const double prior=std::log(bit?.25:.75);
        require(std::abs(mixture.components[bit].log_kernel-(-1+prior+direct.log_likelihood))<1e-7,"two-knot cavity evidence differs from conditionGaussian");
    }
}
void twoKnotExposureDoesNotFitTerminalSix(){
    std::vector<double> x(10),y(10);
    x[0]=-.2;x[4]=.2;y[1]=-.1;y[5]=.1;x[8]=-1;y[9]=-1;
    require(!rn::projectionFitsTerminalSix(x,y),"two-knot exposure was treated as terminal-six");
    std::vector<double> only_new(10);
    only_new[4]=.2;only_new[8]=-1;
    std::vector<double> only_new_y(10);only_new_y[5]=.1;only_new_y[9]=-1;
    require(rn::projectionFitsTerminalSix(only_new,only_new_y),"terminal-six support was rejected");
    require(!rn::projectionFitsTerminalSix(std::vector<double>{1,0,0,0,0},only_new_y),"short projection was padded");
}
void sixStateExposureMatchesConditionalUpdate(){
    namespace cl=rn::conditional_likelihood;
    std::array<double,6> mean{};mean[0]=.3;mean[4]=.02;mean[5]=-.01;
    std::array<std::array<double,6>,6> covariance{};for(size_t i=0;i<6;++i)covariance[i][i]=.4;
    std::array<double,6> projection_x{},projection_y{};
    projection_x[0]=.8;projection_x[4]=.2;projection_y[1]=.7;projection_y[5]=.3;
    const std::array<double,2> gain{.25,.5},offset{.1,-.05},rate{.4,-.2};
    std::array<std::array<double,2>,2> good{},fault{};good[0][0]=.04;good[1][1]=.04;fault[0][0]=1;fault[1][1]=1;
    rn::GaussianFaultCavity cavity;
    require(rn::fillSixStateExposureCavity(mean,covariance,projection_x,projection_y,gain,offset,rate,.2,good,fault,-.5,cavity),"six-state exposure cavity rejected");
    require(cavity.observation_mean.size()==2&&std::abs(cavity.cross_covariance[4][0]+covariance[4][4])<1e-12,"bias axis was scaled instead of fixed at -1");
    rn::GaussianFaultCavityResult mixture;
    require(rn::evaluateGaussianFaultCavity(cavity,mixture)&&mixture.components.size()==2,"six-state exposure dropped a fault branch");
    std::array<std::array<double,6>,2> h{};
    for(size_t axis=0;axis<2;++axis){const auto& projection=axis?projection_y:projection_x;const double scale=1-gain[axis];
        for(size_t i=0;i<6;++i)h[axis][i]=projection[i]*scale;
        h[axis][4+axis]=-1;}
    for(unsigned bit=0;bit<2;++bit){
        std::vector<double> updated(mean.begin(),mean.end());auto P=covariance;
        cl::Pair residual{};
        for(size_t axis=0;axis<2;++axis){double predicted=(1-gain[axis])*offset[axis];for(size_t i=0;i<6;++i)predicted+=h[axis][i]*mean[i];residual[axis]=rate[axis]-predicted;}
        const auto direct=cl::conditionGaussian(updated,P,h,residual,bit?fault:good,6);
        require(direct.valid,"conditional update rejected the six-state exposure");
        const auto& branch=mixture.components[bit];
        for(size_t i=0;i<6;++i)require(std::abs(branch.mean[i]-updated[i])<1e-8,"six-state cavity mean differs from the trajectory row update");
        const double prior=std::log(bit?.2:.8);
        require(std::abs(branch.log_kernel-(-.5+prior+direct.log_likelihood))<1e-7,"six-state cavity evidence differs from the trajectory row update");
    }
}
void twoPacketsMatchSequentialUpdates(){
    namespace cl=rn::conditional_likelihood;
    std::array<double,6> mean{};mean[0]=.2;mean[1]=-.1;
    std::array<std::array<double,6>,6> covariance{};
    for(size_t i=0;i<6;++i)covariance[i][i]=.5;
    covariance[0][1]=covariance[1][0]=.1;
    rn::NoiseFreePacket packets[2]{};
    packets[0].rows[0][0]=1;packets[0].rows[1][1]=1;packets[0].observation={.4,-.2};packets[0].fault_probability=.2;
    packets[0].good_noise[0][0]=.04;packets[0].good_noise[1][1]=.04;packets[0].fault_noise[0][0]=1;packets[0].fault_noise[1][1]=1;
    packets[1].rows[0][0]=.5;packets[1].rows[0][1]=.25;packets[1].rows[1][1]=1;packets[1].observation={.1,.3};packets[1].fault_probability=.3;
    packets[1].good_noise[0][0]=.09;packets[1].good_noise[1][1]=.09;packets[1].fault_noise[0][0]=1.5;packets[1].fault_noise[1][1]=1.5;
    rn::GaussianFaultCavity cavity;
    require(rn::fillNoiseFreePacketCavity(mean,covariance,packets,2,-2.5,cavity),"two-packet noise-free cavity rejected");
    require(std::abs(cavity.observation_covariance[0][2])>1e-6,"shared motion did not create cross-packet covariance");
    rn::GaussianFaultCavityResult mixture;
    require(rn::evaluateGaussianFaultCavity(cavity,mixture)&&mixture.components.size()==4,"two-packet cavity dropped a fault branch");
    for(unsigned bits=0;bits<4;++bits){
        std::vector<double> updated(mean.begin(),mean.end());
        auto P=covariance;double likelihood=0;
        for(size_t p=0;p<2;++p){
            std::array<std::array<double,6>,2> h=packets[p].rows;
            cl::Pair predicted{},residual;
            for(size_t a=0;a<2;++a){for(size_t i=0;i<6;++i)predicted[a]+=h[a][i]*updated[i];residual[a]=packets[p].observation[a]-predicted[a];}
            const bool fault=(bits>>p)&1;
            const auto direct=cl::conditionGaussian(updated,P,h,residual,fault?packets[p].fault_noise:packets[p].good_noise,6);
            require(direct.valid,"sequential conditional update rejected a two-packet branch");
            likelihood+=direct.log_likelihood;
        }
        const auto& branch=mixture.components[bits];
        for(size_t i=0;i<6;++i){
            require(std::abs(branch.mean[i]-updated[i])<1e-8,"joint cavity mean differs from sequential conditionGaussian");
            for(size_t j=0;j<6;++j)require(std::abs(branch.covariance[i][j]-P[i][j])<1e-8,"joint cavity covariance differs from sequential conditionGaussian");
        }
        const double prior=std::log((bits&1)?.2:.8)+std::log((bits&2)?.3:.7);
        require(std::abs(branch.log_kernel-(-2.5+prior+likelihood))<1e-7,"joint cavity evidence differs from sequential conditional likelihood");
    }
}
void outsideLabelConditionsBeforeTheBlock(){
    namespace cl=rn::conditional_likelihood;
    std::array<double,6> mean{};mean[0]=.2;mean[1]=-.1;
    std::array<std::array<double,6>,6> covariance{};
    for(size_t i=0;i<6;++i)covariance[i][i]=.5;
    covariance[0][1]=covariance[1][0]=.1;
    rn::NoiseFreePacket packets[2]{};
    packets[0].rows[0][0]=1;packets[0].rows[1][1]=1;packets[0].observation={.4,-.2};packets[0].fault_probability=.2;
    packets[0].good_noise[0][0]=.04;packets[0].good_noise[1][1]=.04;packets[0].fault_noise[0][0]=1;packets[0].fault_noise[1][1]=1;
    packets[1].rows[0][0]=.5;packets[1].rows[0][1]=.25;packets[1].rows[1][1]=1;packets[1].observation={.1,.3};packets[1].fault_probability=.3;
    packets[1].good_noise[0][0]=.09;packets[1].good_noise[1][1]=.09;packets[1].fault_noise[0][0]=1.5;packets[1].fault_noise[1][1]=1.5;
    rn::GaussianFaultCavity joint;
    require(rn::fillNoiseFreePacketCavity(mean,covariance,packets,2,-2.5,joint),"outside-label joint cavity rejected");
    rn::GaussianFaultCavityResult joint_mixture;
    require(rn::evaluateGaussianFaultCavity(joint,joint_mixture)&&joint_mixture.components.size()==4,"outside-label joint dropped a branch");
    std::vector<double> conditioned(mean.begin(),mean.end());auto conditioned_covariance=covariance;
    cl::Pair predicted{},residual;
    for(size_t a=0;a<2;++a){for(size_t i=0;i<6;++i)predicted[a]+=packets[0].rows[a][i]*mean[i];residual[a]=packets[0].observation[a]-predicted[a];}
    const auto outside=cl::conditionGaussian(conditioned,conditioned_covariance,packets[0].rows,residual,packets[0].good_noise,6);
    require(outside.valid,"outside good label was rejected");
    std::array<double,6> conditioned_mean{};for(size_t i=0;i<6;++i)conditioned_mean[i]=conditioned[i];
    const double outside_log=-2.5+std::log(.8)+outside.log_likelihood;
    rn::GaussianFaultCavity block;
    require(rn::fillNoiseFreeOnePacketCavity(conditioned_mean,conditioned_covariance,packets[1].rows,packets[1].observation,packets[1].fault_probability,
        packets[1].good_noise,packets[1].fault_noise,outside_log,block),"block cavity after the outside label rejected");
    rn::GaussianFaultCavityResult block_mixture;
    require(rn::evaluateGaussianFaultCavity(block,block_mixture)&&block_mixture.components.size()==2,"outside label was summed inside the block");
    const size_t joint_bits[2]={0,2};
    for(size_t branch=0;branch<2;++branch){
        const auto& kept=joint_mixture.components[joint_bits[branch]];const auto& reduced=block_mixture.components[branch];
        for(size_t i=0;i<6;++i){
            require(std::abs(reduced.mean[i]-kept.mean[i])<1e-8,"outside label changed the block conditional mean");
            for(size_t j=0;j<6;++j)require(std::abs(reduced.covariance[i][j]-kept.covariance[i][j])<1e-8,"outside label changed the block conditional covariance");
        }
        require(std::abs(reduced.log_kernel-kept.log_kernel)<1e-7,"outside evidence was not copied exactly");
    }
}
void separatorLabelMatchesCavity(){
    namespace cl=rn::conditional_likelihood;
    cl::ConditionalMotionSeparator state;
    for(unsigned i=0;i<2;++i){cl::ConditionalMotionSeparator::Knot knot;
        knot.nominal.stream=1;knot.nominal.sequence=i+2;knot.nominal.acquisition_us=1000000+uint64_t(i)*10000;knot.nominal.calibration_revision=7;
        knot.nominal.mount.configured=knot.nominal.acquisition_qualified=true;knot.nominal.mount.position_m={.03,-.015,.01};
        knot.nominal.height_m=.17;knot.nominal.body_gyro={0,0,.12};knot.nominal.known_world_acceleration={.15,-.1,0};
        knot.yaw=.01*i;knot.error[0]=.001*i;state.knots.push_back(knot);}
    state.mean.resize(8);state.mean[4]=.12;state.mean[5]=-.04;state.mean[6]=.003;state.mean[7]=-.002;
    state.covariance=cl::InlineMotionSquare(8);for(size_t i=0;i<8;++i)state.covariance[i][i]=.2;
    cl::Node node;node.gain={.1,.2};
    cl::FaultModel faults;faults.declared=true;faults.probability=.2;faults.covariance={{{.01,0},{0,.01}}};
    rn::FlowExposure packet;packet.stream=2;packet.sequence=1;packet.start_us=state.knots[0].nominal.acquisition_us;packet.end_us=state.knots[1].nominal.acquisition_us;
    packet.calibration_revision=7;packet.interval_qualified=packet.independent_camera_noise=true;packet.mean_rate={.4,-.2};
    packet.camera_noise={{{.000009,0},{0,.000009}}};
    cl::ConditionalMotionExposure factor;
    require(cl::prepareConditionalMotionExposure(state,node,packet,faults,factor),"separator exposure was rejected");
    const size_t n=state.mean.size();
    rn::VariableFaultCavity cavity;cavity.outside_log_kernel=0;cavity.mean.assign(state.mean.begin(),state.mean.end());
    cavity.covariance.assign(n,std::vector<double>(n));
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)cavity.covariance[i][j]=state.covariance[i][j];
    cavity.observation.resize(2);cavity.observation_mean.assign(2,0);cavity.observation_covariance.assign(2,std::vector<double>(2));
    cavity.cross_covariance.assign(n,std::vector<double>(2));
    for(size_t axis=0;axis<2;++axis){cavity.observation[axis]=factor.residual[axis];
        for(size_t i=0;i<n;++i){cavity.observation[axis]+=factor.h[axis][i]*state.mean[i];cavity.observation_mean[axis]+=factor.h[axis][i]*state.mean[i];
            for(size_t j=0;j<n;++j)cavity.cross_covariance[i][axis]+=cavity.covariance[i][j]*factor.h[axis][j];}}
    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)cavity.observation_covariance[a][b]+=factor.h[a][i]*cavity.cross_covariance[i][b];
    cavity.fault_probability={faults.probability};cavity.good_noise={packet.camera_noise};cavity.fault_noise={faults.covariance};
    rn::VariableFaultResult mixture;
    require(rn::evaluateVariableFaultCavity(cavity,mixture)&&mixture.components.size()==2,"separator cavity dropped a label");
    const std::array<size_t,6> axes{2,3,4,5,6,7};
    std::array<double,9> first_fixed{};
    for(unsigned bit=0;bit<2;++bit){
        cl::ConditionalMotionSeparator updated;
        require(cl::applyConditionalMotionLabel(state,factor,bit?faults.covariance:packet.camera_noise,updated),"separator label update rejected");
        for(size_t i=0;i<n;++i)require(std::abs(updated.mean[i]-mixture.components[bit].mean[i])<1e-8,"separator label mean differs from the cavity");
        struct Part{std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};};
        Part published;
        require(cl::conditionalMotionOutput(updated,node,published),"separator publication rejected");
        for(size_t i=0;i<6;++i){
            require(std::abs(published.mean[i]-mixture.components[bit].mean[axes[i]])<1e-8,"published six motion coordinates differ from the cavity");
            for(size_t j=0;j<6;++j)require(std::abs(published.covariance[i][j]-mixture.components[bit].covariance[axes[i]][axes[j]])<1e-8,"published six-motion covariance differs from the cavity");
        }
        std::array<double,9> fixed{};
        require(rn::fixedPathNine(updated.knots.back().yaw,updated.knots.back().error,node.gain,fixed),"separator fixed path rejected");
        for(size_t i=0;i<9;++i)require(published.mean[6+i]==fixed[i],"published fixed outputs differ from the separator knot");
        if(bit==0)first_fixed=fixed;else for(size_t i=0;i<9;++i)require(fixed[i]==first_fixed[i],"fault label changed the fixed-path outputs");
    }
}
void nineFixedOutputsStayOnThePath(){
    const auto cavity=fixture(1,0);rn::GaussianFaultCavityResult mixture;
    require(rn::evaluateGaussianFaultCavity(cavity,mixture)&&mixture.components.size()==2,"fixed-output fixture dropped a branch");
    require(std::abs(mixture.components[0].mean[0]-mixture.components[1].mean[0])>1e-6,"fault branches did not move the motion mean");
    const std::array<double,9> fixed{1,2,3,4,5,6,7,8,9};
    std::array<double,15> first{},second{};
    require(rn::assembleBranchMean(mixture.components[0].mean,fixed,first)&&rn::assembleBranchMean(mixture.components[1].mean,fixed,second),"nonfinite branch mean was assembled");
    for(size_t i=0;i<9;++i)require(first[6+i]==fixed[i]&&second[6+i]==fixed[i],"fixed-path output changed with the fault branch");
    require(first[0]!=second[0],"motion mean was copied into both branches unchanged");
    namespace cl=rn::conditional_likelihood;
    cl::ConditionalMotionSeparator state;cl::ConditionalMotionSeparator::Knot knot;
    knot.yaw=.31;knot.error={.1,-.2,.01,.02,-.03,.04};state.knots.push_back(knot);
    state.mean.resize(6);state.mean[0]=.2;state.mean[1]=-.1;state.mean[2]=.05;state.mean[3]=-.04;state.mean[4]=.01;state.mean[5]=-.02;
    state.covariance=cl::InlineMotionSquare(6);for(size_t i=0;i<6;++i)state.covariance[i][i]=.2;
    cl::Node published;published.gain={.11,-.07};
    struct Part{std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};};
    Part record;
    require(cl::conditionalMotionOutput(state,published,record),"conditional motion output rejected the fixed path");
    std::array<double,9> published_nine{};std::array<double,6> published_motion{};
    for(size_t i=0;i<6;++i)published_motion[i]=record.mean[i];
    require(rn::fixedPathNine(knot.yaw,knot.error,published.gain,published_nine),"fixed path nine rejected the published knot");
    std::array<double,15> published_mean{};
    require(rn::assembleBranchMean(published_motion,published_nine,published_mean),"published branch mean was rejected");
    for(size_t i=0;i<15;++i)require(published_mean[i]==record.mean[i],"fixed path nine does not match conditionalMotionOutput");
    std::array<double,9> bad{};bad[0]=NAN;std::array<double,15> unused{};
    require(!rn::assembleBranchMean(mixture.components[0].mean,bad,unused),"nonfinite fixed-path output was published");
}
void identity(){
    std::vector<uint64_t> block;
    require(rn::selectCommonObservationBlock({1,2,3,4},rn::kFrozenCommonBlockSize,block)&&block.size()==2&&block[0]==3&&block[1]==4,"tail block is not the latest two ids");
    require(rn::selectCommonObservationBlock({32,1,2},rn::kFrozenCommonBlockSize,block)&&block[0]==1&&block[1]==2,"selector hard-coded packet 32");
    require(rn::selectCommonObservationBlock({30,31,32,33},rn::kFrozenCommonBlockSize,block)&&block[0]==32&&block[1]==33,"latest ids were replaced");
    require(!rn::selectCommonObservationBlock({1,2,3,4},4,block),"unfrozen block size accepted");
    require(!rn::selectCommonObservationBlock({},rn::kFrozenCommonBlockSize,block),"empty raw list accepted");
    require(!rn::selectCommonObservationBlock({1,0},rn::kFrozenCommonBlockSize,block),"zero packet id accepted");
    require(!rn::selectCommonObservationBlock({5,5},rn::kFrozenCommonBlockSize,block),"duplicate tail id accepted");
    require(rn::frozenBlockCostJustified(1,3,2)&&!rn::frozenBlockCostJustified(.5,3,2),"cost rule does not compare between-branch trace with within-trace over 2^|B|");
    require(!rn::frozenBlockCostJustified(1,0,2)&&!rn::frozenBlockCostJustified(1,1,5),"degenerate cost inputs were accepted");
    rn::CavitySourceIdentity id; id.owner=7; id.frontier_us=1000; id.model=3; id.block_ids={2,9,70}; id.outside_ids={1,8};
    require(rn::cavitySourceIdentityAccepted(id),"ordered ids above 64 were rejected");
    id.owner=0; require(!rn::cavitySourceIdentityAccepted(id),"missing owner accepted"); id.owner=7;
    id.frontier_us=0; require(!rn::cavitySourceIdentityAccepted(id),"missing frontier accepted"); id.frontier_us=1000;
    id.model=6; require(!rn::cavitySourceIdentityAccepted(id),"seventh model accepted"); id.model=3;
    id.block_ids={9,2}; require(!rn::cavitySourceIdentityAccepted(id),"unordered block accepted"); id.block_ids={2,9,70};
    id.outside_ids={9}; require(!rn::cavitySourceIdentityAccepted(id),"block id reused as outside accepted");
    id.outside_ids={1,1}; require(!rn::cavitySourceIdentityAccepted(id),"duplicate outside id accepted");
    id.block_ids.clear(); require(!rn::cavitySourceIdentityAccepted(id),"empty block accepted");
}
void failures(){const auto c=fixture(4,0);rn::GaussianFaultCavityResult sentinel;sentinel.log_kernel=771;
    const auto fail=[&](const auto& input){auto output=sentinel;require(!rn::evaluateGaussianFaultCavity(input,output)&&output.log_kernel==771&&output.components.empty(),"invalid cavity published partial mixture");};
    auto bad=c;bad.cross_covariance[0].pop_back();fail(bad);
    bad=c;bad.observation_covariance[0][1]=NAN;fail(bad);
    bad=c;bad.cross_covariance[0][0]=20;fail(bad);
    bad=c;bad.covariance[0][0]=-1;fail(bad);
    bad=c;bad.good_noise[0][0][0]=0;fail(bad);
    bad=c;bad.fault_probability[0]=1.01;fail(bad);
    bad=c;bad.fault_probability[0]=NAN;fail(bad);
    bad=c;bad.outside_log_kernel=INFINITY;fail(bad);
    bad=c;bad.observation[0]=NAN;fail(bad);
    bad=c;bad.observation_mean.pop_back();fail(bad);
    bad=c;bad.observation_covariance[0].pop_back();fail(bad);
    bad=c;bad.fault_probability.push_back(.1);fail(bad);
    bad=c;bad.fault_probability[0]=0;bad.fault_probability[1]=1;rn::GaussianFaultCavityResult result;
    require(rn::evaluateGaussianFaultCavity(bad,result)&&result.components.size()==16,"exact prior zeros should remain explicit branches");
    size_t zeros=0;for(const auto& component:result.components)if(component.prior_zero){++zeros;require(component.probability==0,"zero-prior branch received posterior mass");}
    require(zeros==12,"wrong support under exact zero/one fault probabilities");
    // Exact deterministic coordinate: retain left/right CDF atom semantics.
    auto atom=fixture(1,0);atom.covariance[5][5]=0;
    require(rn::evaluateGaussianFaultCavity(atom,result),"valid deterministic cavity coordinate rejected");double left=-1,right=-1;
    require(rn::gaussianFaultCavityCdf(result,5,0,false,left)&&rn::gaussianFaultCavityCdf(result,5,0,true,right)&&left==0&&std::abs(right-1)<1e-12,"deterministic CDF atom lost");
}
}
int main(){try{exact();onePacketMatchesConditionalUpdate();sixStateExposureMatchesConditionalUpdate();twoKnotExposureDoesNotFitTerminalSix();twoKnotStateIsConditioned();twoPacketsMatchSequentialUpdates();outsideLabelConditionsBeforeTheBlock();separatorLabelMatchesCavity();nineFixedOutputsStayOnThePath();identity();failures();std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"exact_scalar_Gaussian_oracle\":true,\"all_fault_branches_summed\":true,\"cavity_identity_bound\":true,\"one_packet_matches_condition_gaussian\":true,\"six_state_exposure_matches_trajectory_row\":true,\"two_knot_exposure_rejected\":true,\"two_knot_state_matches_condition_gaussian\":true,\"two_packet_cross_covariance_matches_sequential_updates\":true,\"outside_label_conditions_before_block\":true,\"separator_label_matches_cavity\":true,\"published_six_motion_matches_cavity\":true,\"nine_fixed_outputs_unchanged\":true,\"original_model_adapter_connected\":false,\"reference_qualified\":false,\"production_connected\":false}\n";return 0;}
catch(const std::exception& e){std::cerr<<"Gaussian fault cavity: "<<e.what()<<'\n';return 1;}}
