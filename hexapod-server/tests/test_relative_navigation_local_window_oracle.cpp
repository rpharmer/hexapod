#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_local_window_oracle.hpp"
#include <fstream>
#include <iostream>
#include <chrono>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace rn=test_local::relative_navigation;
using json=nlohmann::json;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
void close(double a,double b,double tolerance,const char* why){
    if(!std::isfinite(a)||!std::isfinite(b)||std::abs(a-b)>tolerance)std::cerr<<why<<": "<<a<<" vs "<<b<<", tolerance "<<tolerance<<'\n';
    check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tolerance,why);}
void contracts() {
    for(unsigned order:{1U,3U,5U,7U,9U}) {
        const auto rule=cl::normalQuadrature(order);check(rule.valid&&rule.nodes.size()==order,"normal rule exists");
        double moment=1;
        for(unsigned power=0;power<2*order;++power) {
            double value=0;for(size_t i=0;i<order;++i){check(rule.weights[i]>0,"quadrature weights positive");value+=rule.weights[i]*std::pow(rule.nodes[i],power);}
            if(power&&power%2==0)moment*=power-1;
            close(value,power%2?0:moment,1e-11*std::max(1.,moment),"independent Gaussian polynomial moments");
        }
    }
    cl::TrajectorySquare covariance(2);covariance[0][0]=1;covariance[1][1]=.5;covariance[0][1]=covariance[1][0]=.4;
    const std::vector<double> prior{.2,-.1};const rn::Noise noise{{{2.,.1},{.1,3.}}};
    const auto domain=[](const auto&){return true;};
    const auto affine=[](const auto& x,cl::Pair& y){y={x[0]+x[1],x[0]-2*x[1]};return true;};
    const auto split=cl::splitLocalGaussian(covariance,{});
    check(split.valid&&split.nonlinear.empty()&&split.affine.size()==2,"entire correlated affine prior retained");
    const auto result=cl::integrateLocalWindow(prior,split,{.7,-.3},noise,3,domain,affine);
    check(result.valid&&result.points==1,"no-input affine integral needs no numerical integration");
    auto m=prior;auto p=covariance;std::array<std::vector<double>,2> h{{{1,1},{1,-2}}};
    const auto exact=cl::conditionGaussian(m,p,h,cl::Pair{.6,-.7},noise,2);
    check(exact.valid,"direct affine Gaussian oracle valid");close(result.log_evidence,exact.log_likelihood,1e-13,"exact affine evidence");
    for(size_t i=0;i<2;++i){close(result.mean[i],m[i],1e-13,"exact affine mean");for(size_t j=0;j<2;++j)close(result.covariance[i][j],p[i][j],1e-13,"exact correlated affine covariance");}
    const auto partial=cl::splitLocalGaussian(covariance,{0});
    check(partial.valid&&partial.nonlinear.size()==1&&partial.affine.size()==1&&partial.nonlinear_null_error<1e-14,"nonlinear/affine split preserves conditional correlation");
    // The original 9-point control missed 2e-6 evidence accuracy. Retain that
    // failure as a resolution negative control, not a looser acceptance band.
    const auto coarse=cl::integrateLocalWindow(prior,partial,{.7,-.3},noise,9,domain,affine);
    check(coarse.valid&&std::abs(coarse.log_evidence-exact.log_likelihood)>2e-6,"finite low-order rule is not an accuracy certificate");
    const auto numerical=cl::integrateLocalWindow(prior,partial,{.7,-.3},noise,33,domain,affine);
    check(numerical.valid,"partially integrated affine control available");
    close(numerical.log_evidence,exact.log_likelihood,2e-10,"quadrature affine normalizer control");
    for(size_t i=0;i<2;++i)close(numerical.mean[i],m[i],2e-10,"quadrature affine posterior control");
    cl::TrajectorySquare scalar(1);scalar[0][0]=1;const auto nonlinear=cl::splitLocalGaussian(scalar,{0});
    const auto function=[](const auto& x,cl::Pair& y){y={.1*x[0]*x[0],0};return true;};
    const rn::Noise broad{{{1,0},{0,1}}};
    const auto integral=cl::integrateLocalWindow(std::vector<double>{0},nonlinear,{.2,0},broad,33,domain,function);
    check(integral.valid,"nonlinear scalar integral valid");
    // Independent composite Simpson, not Hermite nodes or conditional Gaussian
    // machinery: integrate unnormalized scalar density on [-10,10].
    double z=0,first=0,second=0;constexpr unsigned panels=20000;constexpr double dx=20./panels;
    for(unsigned i=0;i<=panels;++i){const double x=-10+i*dx,residual=.2-.1*x*x;
        const double w=dx/3*(i==0||i==panels?1:i%2?4:2)*std::exp(-.5*(x*x+residual*residual))/std::pow(2*sc::pi,1.5);
        z+=w;first+=w*x;second+=w*x*x;}
    close(integral.log_evidence,std::log(z),2e-5,"independent nonlinear evidence integral");
    close(integral.mean[0],first/z,1e-12,"nonlinear symmetric mean");
    close(integral.covariance[0][0],second/z-std::pow(first/z,2),2e-4,"independent nonlinear variance integral");
    const auto half=[](const auto& x){return x[0]>0;};
    const auto constant=[](const auto&,cl::Pair& y){y={0,0};return true;};
    const auto truncated=cl::integrateLocalWindow(std::vector<double>{0},nonlinear,{0,0},broad,3,half,constant);
    check(truncated.valid&&truncated.domain_zero_points>0,"unsupported physical input is zero density, not a failed draw");
    close(truncated.prior_mass,1,1e-14,"all original quadrature mass accounted");
    close(std::exp(truncated.log_evidence),1/(2*sc::pi)*(1-truncated.domain_zero_prior_mass),1e-14,"no renormalization of valid prior points");
    const auto bad=cl::integrateLocalWindow(std::vector<double>{0},cl::splitLocalGaussian(scalar,{}),{.2,0},broad,3,domain,function);
    check(!bad.valid&&std::string(bad.reason)=="non_affine_motion_complement","wrong nonlinear partition rejected, not silently linearized");
    const auto cubic=cl::integrateLocalWindow(std::vector<double>{0},cl::splitLocalGaussian(scalar,{}),{0,0},broad,3,domain,
        [](const auto& x,cl::Pair& y){y={x[0]*x[0]*x[0],0};return true;});
    check(!cubic.valid&&std::string(cubic.reason)=="non_affine_motion_complement","odd nonlinearity cannot pass axis midpoint probe alone");
    cl::TrajectorySquare independent(2);independent[0][0]=independent[1][1]=1;
    const auto cross=cl::integrateLocalWindow(std::vector<double>(2),cl::splitLocalGaussian(independent,{}),{0,0},broad,3,domain,
        [](const auto& x,cl::Pair& y){y={x[0]*x[1],0};return true;});
    check(!cross.valid&&std::string(cross.reason)=="non_affine_motion_complement","joint nonlinearity cannot hide in individually affine axes");
    const auto numerical_failure=cl::integrateLocalWindow(std::vector<double>{0},nonlinear,{0,0},broad,3,domain,
        [](const auto&,cl::Pair&){return false;});
    check(!numerical_failure.valid&&std::string(numerical_failure.reason)=="local_prediction_failed","numerical failure not counted as domain-zero");
    check(!cl::splitLocalGaussian(covariance,{0,0}).valid&&!cl::splitLocalGaussian(covariance,{2}).valid,"invalid rows rejected");
    check(!cl::normalQuadrature(0).valid&&!cl::normalQuadrature(34).valid,"quadrature order bounded");
    cl::TrajectorySquare large(5);for(size_t i=0;i<5;++i)large[i][i]=1;
    const auto over_rank=cl::integrateLocalWindow(std::vector<double>(5),cl::splitLocalGaussian(large,{0,1,2,3,4}),{0,0},broad,3,domain,constant);
    check(!over_rank.valid&&over_rank.points==0,"input rank cap cannot discard a direction to proceed");
    cl::TrajectorySquare four(4);for(size_t i=0;i<4;++i)four[i][i]=1;
    const auto over_points=cl::integrateLocalWindow(std::vector<double>(4),cl::splitLocalGaussian(four,{0,1,2,3}),{0,0},broad,33,domain,constant);
    check(!over_points.valid&&over_points.points==0&&std::string(over_points.reason)=="local_point_budget","tensor budget checked before evaluation");
    auto nonfinite=nonlinear;nonfinite.nonlinear[0][0]=NAN;
    check(!cl::integrateLocalWindow(std::vector<double>{0},nonfinite,{0,0},broad,3,domain,constant).valid,"nonfinite direction is a failure, not unsupported domain");
    std::cout<<json{{"case","fixed_local_prior_oracle_contracts"},{"checks",checks},{"passed",true},{"qualified",false}}.dump()<<'\n';
}
struct Frozen {
    cl::ContinuousInputTrajectory::Gaussian prior,after;
    cl::TrajectoryRecord record;rn::Noise noise;cl::GaussianUpdate update;std::vector<rn::ExposureKnot> knots;
};
json experiment(const json& raw) {
    const auto start=std::chrono::steady_clock::now();const auto fixture=cl::matchedCandidateFixture(raw);
    const auto settings=cl::matchedCandidateSettings(true);cl::ContinuousInputTrajectory bank(settings);std::vector<Frozen> frozen;
    bank.observeUpdates([&](const auto& prior,const auto& after,const auto& record,const auto& noise,const auto& update,const auto& knots,const auto&,const auto&){
        if(record.packet.sequence==1)frozen.push_back({prior,after,record,noise,update,knots});});
    check(bank.start(sc::nominal(0),sc::prior(),true)&&bank.beginWindow(sc::plan(2)),"first original window initialization");
    for(unsigned i:{1U,2U})check(bank.predict(sc::nominal(i)),"first original prediction");
    for(unsigned i:{2U,1U})check(bank.update(fixture.records[i-1],sc::time(2)),"first original raw update");
    check(frozen.size()==12,"every prior/gain node and both fault branches captured");json branches=json::array();
    for(const auto& f:frozen) {
        check(f.knots.size()==2&&f.prior.mean.size()==24,"fixed first-update clone layout");
        std::vector<size_t> rows;for(size_t knot=0;knot<f.knots.size();++knot)for(size_t i=4;i<=10;++i)rows.push_back(11*knot+i);
        const auto split=cl::splitLocalGaussian(f.prior.covariance,rows);check(split.valid,"original local prior split");
        const auto domain=[&](const std::vector<double>& x){
            for(size_t at=0;at<f.knots.size();++at){const auto& k=f.knots[at];const size_t j=11*at;
                const double height=k.height_m-x[j+8],roll=k.roll-x[j+9],pitch=k.pitch-x[j+10];
                const double gx=k.body_gyro.x-x[j+5],gy=k.body_gyro.y-x[j+6],gz=k.body_gyro.z-x[j+7];
                if(height<.08||height>6||std::abs(roll)>.3||std::abs(pitch)>.3||gx*gx+gy*gy+gz*gz>.25)return false;}
            return true;};
        const auto predict=[&](const auto& x,cl::Pair& value){return cl::ContinuousInputTrajectory::frozenImage(f.prior,x,f.record.packet,f.knots,value);};
        json orders=json::array();
        for(unsigned order:{3U,5U,7U,9U}) {
            const auto value=cl::integrateLocalWindow(f.prior.mean,split,f.record.packet.mean_rate,f.noise,order,domain,predict);
            orders.push_back({{"order",order},{"computed",value.valid},{"reason",value.reason},{"points",value.points},
                {"prior_mass",value.prior_mass},{"domain_zero_points",value.domain_zero_points},{"domain_zero_prior_mass",value.domain_zero_prior_mass},
                {"log_evidence",value.valid?json(value.log_evidence):json(nullptr)},
                {"mean",value.valid?json(value.mean):json(nullptr)},{"covariance",value.valid?json(value.covariance.values):json(nullptr)},
                {"maximum_affine_probe_error",value.maximum_affine_probe_error}});
        }
        const bool fault=f.noise==settings.faults.covariance;
        json knots=json::array();for(const auto& k:f.knots)knots.push_back({{"acquisition_us",k.acquisition_us},
            {"roll",k.roll},{"pitch",k.pitch},{"height_m",k.height_m},
            {"body_gyro",{k.body_gyro.x,k.body_gyro.y,k.body_gyro.z}}});
        branches.push_back({{"node",f.prior.node},{"fault",fault},{"branch_prior_probability",fault?settings.faults.probability:1-settings.faults.probability},
            {"node_log_prior_weight",f.prior.log_weight},{"prior_mean",f.prior.mean},{"prior_covariance",f.prior.covariance.values},
            {"prior_dimension",f.prior.mean.size()},{"covariance_storage","row-major"},{"clone_stride",11},
            {"nominal_knots",knots},{"gain",f.prior.gain},{"observed_mean_rate",f.record.packet.mean_rate},{"noise",f.noise},
            {"input_rank",split.nonlinear.size()},{"affine_rank",split.affine.size()},{"root_error",split.root_error},
            {"split_reconstruction_error",split.reconstruction_error},{"nonlinear_null_error",split.nonlinear_null_error},
            {"chronological_log_evidence",f.update.log_likelihood},{"chronological_mean",f.after.mean},
            {"chronological_covariance",f.after.covariance.values},{"orders",orders}});
    }
    return {{"schema_version",1},{"case","fixed_local_prior_first_update_oracle"},{"seed",raw.at("seed")},{"profile",raw.at("profile")},
        {"stimulus_fnv1a64",raw.at("stimulus_fnv1a64")},{"packet_id",1},{"branches",branches},{"new_sampling_draws",0},{"new_truth_histories",0},
        {"prior_is_supplied_local_Gaussian_not_exact_nonlinear_prediction",true},{"pending_future_input_predicate_is_not_target_density",true},
        {"quadrature_order_agreement_is_not_certificate",true},{"confidence_qualified",false},{"control_qualified",false},
        {"wall_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()}};
}
}
int main(int argc,char** argv) {
    try {
        if(argc==1){contracts();return 0;}
        check(argc==3&&std::string(argv[1])=="--source","usage: test_relative_navigation_local_window_oracle --source reference.json");
        std::ifstream file(argv[2]);check(bool(file),"reference source unavailable");std::cout<<experiment(json::parse(file)).dump()<<'\n';return 0;
    }catch(const std::exception& error){std::cerr<<"local oracle failed: "<<error.what()<<'\n';return 1;}
}
