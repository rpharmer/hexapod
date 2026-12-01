#include "support/relative_navigation_shared_trajectory.hpp"
#include "support/relative_navigation_managed_fixture.hpp"
#include <iostream>

namespace {
namespace cl=test_local::relative_navigation::conditional_likelihood;using namespace test_local::relative_navigation;unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
std::vector<cl::SharedInputScenario> scenarios(bool deterministic=false){std::vector<cl::SharedInputScenario> result;
    for(unsigned i=0;i<2;++i){cl::SharedInputScenario s;s.id=i+1;s.weight=.5;s.error[3]=i?-.01:.01;cl::Node n;n.weight=1;n.mean[0]=.1;
        if(!deterministic){n.covariance[0][0]=n.covariance[1][1]=.0016;n.covariance[2][2]=n.covariance[3][3]=.0001;n.gain[0]=i?-.02:.02;}
        s.conditional_prior.push_back(n);result.push_back(s);}return result;
}
ExposureKnot flat(unsigned i){cl::ManagedReplayFixture f;auto k=f.knot(i);k.roll=k.pitch=0;k.height_m=.17;k.body_gyro={};k.known_world_acceleration={};return k;}
void analytic(){cl::ManagedReplayFixture f;auto options=f.settings();options.acceleration_density=0;options.faults.probability=0;
    cl::SharedTrajectoryBank bank(options);check(bank.start(flat(0),scenarios(true),true),"finite joint input prior initialization");
    std::array<double,2> log_likelihood{};
    constexpr double variance=.01;
    for(unsigned i=1;i<=12;++i){auto r=f.record(i);r.packet.mean_rate={.1/.17,0};r.packet.camera_noise={{{variance,0},{0,variance}}};
        check(bank.beginWindow(f.plan(i))&&bank.predict(flat(i))&&bank.update(r,f.time(i)),"height hypotheses condition on identical raw exposure");
        for(size_t node=0;node<2;++node){const double predicted=.1/(node?.19:.17),error=r.packet.mean_rate[0]-predicted;
            log_likelihood[node]+=-std::log(2*std::acos(-1.))-.5*(std::log(variance*variance)+error*error/variance);}
        const double expected=1/(1+std::exp(log_likelihood[1]-log_likelihood[0]));const auto p=bank.posterior(f.time(i));
        check(p.computed&&std::abs(p.scenario_probability[0]-expected)<1e-10,"joint hypothesis evidence agrees with independent deterministic raw Gaussian likelihood");
        check(!p.control_qualified&&!p.confidence_qualified&&p.approximate_uncertified,"finite posterior is not physical confidence");}
    const auto before=bank.posterior(f.time(12));auto duplicate=f.record(12);duplicate.packet.mean_rate={.1/.17,0};duplicate.packet.camera_noise={{{variance,0},{0,variance}}};
    check(bank.update(duplicate,f.time(12))&&bank.posterior(f.time(12)).scenario_probability==before.scenario_probability,"duplicate cannot multiply accumulated scenario evidence twice");
}
void sharedMomentsAndOrder(){cl::ManagedReplayFixture f;auto prior=scenarios();prior[0].error[0]=.004;prior[0].error[1]=-.005;prior[0].error[2]=.01;prior[0].error[4]=.005;prior[0].error[5]=-.006;
    for(size_t j=0;j<6;++j)if(j!=3)prior[1].error[j]=-prior[0].error[j];
    cl::SharedTrajectoryBank a(f.settings()),b(f.settings());auto reverse=prior;std::reverse(reverse.begin(),reverse.end());
    check(a.start(f.knot(0),prior,true)&&b.start(f.knot(0),reverse,true),"canonical joint-node ordering");
    for(unsigned i=1;i<=16;++i){auto r=f.record(i);r.packet.camera_noise={{{.0001,0},{0,.0001}}};
        check(a.beginWindow(f.plan(i))&&b.beginWindow(f.plan(i))&&a.predict(f.knot(i))&&b.predict(f.knot(i))&&a.update(r,f.time(i))&&b.update(r,f.time(i)),"persistent joint input hypotheses survive retirement");
        const auto x=a.posterior(f.time(i)),y=b.posterior(f.time(i));check(x.computed&&x.mean==y.mean&&x.covariance==y.covariance&&x.scenario_probability==y.scenario_probability,"scenario order does not change joint posterior");
        check(detail::covariancePsd(x.covariance,15),"joint motion/input/gain covariance PSD");}
    const auto p=a.posterior(f.time(16));check(p.covariance[2][2]>0&&std::abs(p.covariance[2][10])>1e-8,"height uncertainty remains correlated with inferred velocity");
    check(p.covariance[6][6]>0&&std::abs(p.covariance[6][9])>1e-10,"same persistent gyro error propagates relative-yaw uncertainty");
    check(std::abs(p.covariance[10][13])>1e-8,"conditional flow-gain prior preserves correlation with shared height error");
    check(!a.posterior(f.time(16)+50001).computed,"joint bank does not loosen raw freshness");
}
void faults(){cl::ManagedReplayFixture f;for(unsigned fault=0;fault<4;++fault){auto prior=scenarios();if(fault==0)prior[1].id=prior[0].id;
    if(fault==1)prior[0].error[0]=NAN;
    if(fault==2)prior[0].weight=.7;
    if(fault==3)prior[0].error[3]=.2;
    cl::SharedTrajectoryBank b(f.settings());check(!b.start(f.knot(0),prior,true)&&!b.posterior(f.time(0)).computed,"invalid node cannot be pruned and remaining prior renormalized");}
    cl::SharedTrajectoryBank b(f.settings());check(!b.start(f.knot(0),scenarios(),false),"no implicit independent input prior");
    cl::SharedTrajectoryBank live(f.settings());check(live.start(f.knot(0),scenarios(),true),"failure fence setup");auto gap=f.knot(1);gap.acquisition_us+=100000;
    check(!live.predict(gap)&&!live.posterior(gap.acquisition_us).computed&&!live.start(f.knot(0),scenarios(),true),"unknown gyro gap cannot reset shared input prior");
}
void knownInputsReduction(){cl::ManagedReplayFixture f;cl::SharedInputScenario known;known.id=1;known.weight=1;known.conditional_prior=f.prior();
    cl::SharedTrajectoryBank bank(f.settings());cl::ConditionalTrajectory reference(f.settings());
    check(bank.start(f.knot(0),{known},true)&&reference.start(f.knot(0),f.prior()),"known-input limiting case");
    for(unsigned i=1;i<=16;++i){const auto r=f.record(i);
        check(bank.beginWindow(f.plan(i))&&reference.beginWindow(f.plan(i))&&bank.predict(f.knot(i))&&reference.predict(f.knot(i))&&bank.update(r,f.time(i))&&reference.update(r,f.time(i)),"known-input reference replay");
        const auto a=bank.posterior(f.time(i));const auto b=reference.posterior(f.time(i));check(a.computed&&b.computed,"known input remains available");
        // The public trajectory summary has FOUR coordinates (p,v), not six.
        for(size_t j=0;j<4;++j){check(std::abs(a.mean[j]-b.mean[j])<1e-14,"zero shared uncertainty reduces to original conditional mean");
            for(size_t k=0;k<4;++k)check(std::abs(a.covariance[j][k]-b.covariance[j][k])<1e-14,"zero shared uncertainty reduces to original conditional covariance");}
        // Independently aggregate all six Gaussian coordinates by raw second
        // moments, rather than the bank's within/between covariance formula.
        std::array<long double,6> mean{};std::array<std::array<long double,6>,6> second{};
        for(const auto& c:reference.audit().components){const size_t last=c.mean.size()-6;const long double w=std::exp(c.log_weight);
            for(size_t j=0;j<6;++j){mean[j]+=w*c.mean[last+j];
                for(size_t k=0;k<6;++k)second[j][k]+=w*(c.covariance[last+j][last+k]+static_cast<long double>(c.mean[last+j])*c.mean[last+k]);}}
        for(size_t j=0;j<6;++j){check(std::abs(a.mean[j]-mean[j])<1e-14,"known-input full six-coordinate mean");
            for(size_t k=0;k<6;++k)check(std::abs(a.covariance[j][k]-(second[j][k]-mean[j]*mean[k]))<1e-14,"known-input six-coordinate covariance against raw moments");}
        const double yaw=reference.audit().knots.back().yaw;
        const double roundoff=4*std::numeric_limits<double>::epsilon()*reference.audit().components.size()*std::max(1.,std::abs(yaw));
        check(std::abs(a.mean[6]-yaw)<=roundoff&&a.covariance[6][6]<=roundoff*roundoff&&a.scenario_probability[0]==1,
            "known gyro has only floating-point mixture summation error, no artificial yaw noise");
    }
    std::vector<cl::SharedInputScenario> too_many(10,known);cl::SharedTrajectoryBank bounded(f.settings());
    check(!bounded.start(f.knot(0),too_many,true),"persistent hypothesis count is explicitly bounded");
}
}
int main(){try{analytic();sharedMomentsAndOrder();faults();knownInputsReduction();std::cout<<"{\"case\":\"finite_shared_input_trajectory\",\"checks\":"<<checks<<",\"persistent_scenarios\":2,\"joint_dimension\":15,\"qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
