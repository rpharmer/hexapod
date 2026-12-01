#include "support/relative_navigation_measurement_subspace.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include <iostream>
#include <fstream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};double worst_mean{},worst_cov{},worst_log{};
void check(bool pass,const char* what){++checks;if(!pass)throw std::runtime_error(what);}
void gram(cl::CollapsedMotionPoint& p){
    std::vector<std::vector<double>> rows(p.output_rows.begin(),p.output_rows.end());
    p.joint_mean.assign(p.baseline.begin(),p.baseline.begin()+6);
    for(const auto& packet:p.packets)for(size_t a=0;a<2;++a){rows.push_back(packet.h[a]);p.joint_mean.push_back(packet.offset[a]);}
    check(cl::orderedColumnMotionGram(rows,p.output_rows[0].size(),p.joint_covariance),"synthetic Gram built");p.valid=true;
}
void compare(const cl::CollapsedMotionPoint& p,const cl::FaultModel& law){
    const auto basis=cl::measurementSubspace(p);
    check(basis.valid,"orthogonal measurement chart valid");
    check(basis.retained_dimension<=2*p.packets.size()&&basis.retained_dimension<=basis.motion_dimension,"conservative dimension upper bound");
    std::vector<double> z(basis.retained_dimension),t(basis.motion_dimension-basis.retained_dimension),m(basis.motion_dimension);
    for(size_t j=0;j<z.size();++j)z[j]=.3*std::sin(double(j+1));
    for(size_t j=0;j<t.size();++j)t[j]=.7*std::cos(double(j+1));
    for(size_t j=0;j<m.size();++j){for(size_t k=0;k<z.size();++k)m[j]+=basis.rotation[j][k]*z[k];
        for(size_t k=0;k<t.size();++k)m[j]+=basis.rotation[j][z.size()+k]*t[k];}
    const auto norm=[](const auto& v){double x=0;for(double a:v)x+=a*a;return x;};
    check(std::abs(norm(m)-norm(z)-norm(t))<1e-11,"orthogonal original prior with unit absolute Jacobian");
    const auto evaluated=cl::evaluateMeasurementSubspace(basis,law,z);check(evaluated.valid,"local original-law mixture evaluated");
    double likelihood=0;
    for(size_t i=0;i<p.packets.size();++i){const auto& packet=p.packets[i];cl::Pair predicted=packet.offset;
        for(size_t a=0;a<2;++a)for(size_t j=0;j<m.size();++j)predicted[a]+=packet.h[a][j]*m[j];
        for(size_t a=0;a<2;++a)check(std::abs(predicted[a]-evaluated.predictions[i][a])<1e-10,"original prediction independent of integrated nullspace");
        const auto mixture=cl::localMixture({predicted[0]-packet.observed[0],predicted[1]-packet.observed[1]},packet.camera,law.covariance,law.probability);
        likelihood+=mixture.log_density;
        check(std::abs(mixture.bad_probability-evaluated.fault_responsibilities[i])<1e-10,"conditional label responsibilities retained");}
    check(std::abs(likelihood-evaluated.log_likelihood)<1e-8,"reduced exact local-mixture likelihood equals original");
    if(p.packets.size()<=4){double exhaustive=-INFINITY;
        for(uint64_t mask=0;mask<(uint64_t(1)<<p.packets.size());++mask){double log=0;
            for(size_t i=0;i<p.packets.size();++i){const bool bad=(mask>>i)&1;const double probability=bad?law.probability:1-law.probability;
                const cl::Pair error{evaluated.predictions[i][0]-p.packets[i].observed[0],evaluated.predictions[i][1]-p.packets[i].observed[1]};
                log+=std::log(probability)+cl::LatentTrajectory::gaussianLog(error,bad?law.covariance:p.packets[i].camera);}
            exhaustive=cl::LatentTrajectory::logAdd(exhaustive,log);}
        check(std::abs(exhaustive-evaluated.log_likelihood)<1e-10,"local sums equal full shared-two-axis label enumeration");}
    // Independent elimination order: first integrate unobserved motion, then
    // condition reduced z for a fixed label history. Compare the old full
    // joint covariance/conditioning oracle, including cross-output covariance.
    auto reconstructed=p;reconstructed.joint_covariance=cl::TrajectorySquare(p.joint_covariance.n);
    std::vector<std::vector<double>> rows(basis.output_rows.begin(),basis.output_rows.end());
    rows.insert(rows.end(),basis.measurement_rows.begin(),basis.measurement_rows.end());
    check(cl::orderedColumnMotionGram(rows,z.size(),reconstructed.joint_covariance),"reduced Gram built");
    for(size_t a=0;a<6;++a)for(size_t b=0;b<6;++b)reconstructed.joint_covariance[a][b]+=basis.null_covariance[a][b];
    for(size_t a=0;a<rows.size();++a)for(size_t b=0;b<rows.size();++b)
        check(std::abs(p.joint_covariance[a][b]-reconstructed.joint_covariance[a][b])<1e-10,"joint prior/output/measurement cross-covariance preserved");
    const uint64_t all=p.packets.size()==64?UINT64_MAX:(uint64_t(1)<<p.packets.size())-1;
    for(uint64_t mask:std::array<uint64_t,3>{0,all,all&0x5555555555555555ULL}){
        cl::MotionBranch a{p.joint_mean,p.joint_covariance,0,mask},b{p.joint_mean,reconstructed.joint_covariance,0,mask};
        for(size_t i=0;i<p.packets.size();++i){cl::MotionBranch next_a,next_b;const auto& noise=(mask>>i)&1?law.covariance:p.packets[i].camera;
            check(cl::conditionMotionPacket(p,a,i,noise,next_a)&&cl::conditionMotionPacket(reconstructed,b,i,noise,next_b),"both elimination orders condition");a=std::move(next_a);b=std::move(next_b);}
        worst_log=std::max(worst_log,std::abs(a.log_weight-b.log_weight));
        check(std::abs(a.log_weight-b.log_weight)<1e-8,"Gaussian evidence agrees under independent elimination order");
        for(size_t i=0;i<6;++i){worst_mean=std::max(worst_mean,std::abs(a.mean[i]-b.mean[i]));check(std::abs(a.mean[i]-b.mean[i])<1e-8,"conditional output mean preserved");
            for(size_t j=0;j<6;++j){worst_cov=std::max(worst_cov,std::abs(a.covariance[i][j]-b.covariance[i][j]));
                check(std::abs(a.covariance[i][j]-b.covariance[i][j])<1e-10,"conditional full output covariance preserved");}}}
    check(!cl::evaluateMeasurementSubspace(basis,law,std::vector<double>(z.size()+1)).valid,"dimension mismatch rejected");
    if(!z.empty()){z[0]=NAN;check(!cl::evaluateMeasurementSubspace(basis,law,z).valid,"nonfinite coordinate rejected");}
}
void synthetic(){
    cl::CollapsedMotionPoint p;for(size_t a=0;a<6;++a){p.output_rows[a]=std::vector<double>(4);p.output_rows[a][a%4]=.1*(a+1);}
    const auto law=cl::matchedCandidateSettings(false).faults;
    gram(p);compare(p,law);const auto empty=cl::measurementSubspace(p);
    check(empty.retained_dimension==0&&empty.null_covariance[3][3]>.1,"no measurement keeps ALL prior output uncertainty");
    cl::CollapsedMotionPoint::Packet packet;packet.sequence=11;packet.observed={.1,-.2};packet.camera={{{.03,.002},{.002,.04}}};
    packet.h={std::vector<double>{1,2,0,0},std::vector<double>{0,0,1,0}};p.packets.push_back(packet);gram(p);compare(p,law);
    for(double probability:{0.,1.}){auto pure=law;pure.probability=probability;compare(p,pure);}
    auto deficient=p;deficient.packets[0].h[1]=deficient.packets[0].h[0];gram(deficient);compare(deficient,law);
    const auto conservative=cl::measurementSubspace(deficient);
    check(conservative.retained_dimension==2,"dependent rows retain extra coordinate instead of guessing a rank cutoff");
    auto near=deficient;near.packets[0].h[1][2]=1e-14;gram(near);compare(near,law);
    check(cl::measurementSubspace(near).retained_dimension==2,"tiny nonzero physical direction not discarded");
    auto full=p;packet.sequence=12;packet.h={std::vector<double>{0,1,0,0},std::vector<double>{0,0,0,1}};full.packets.push_back(packet);gram(full);compare(full,law);
    const auto full_basis=cl::measurementSubspace(full);check(full_basis.retained_dimension==4&&full_basis.null_covariance[0][0]==0,"full-rank case has no integrated null covariance");
    auto duplicate=full;duplicate.packets[1].sequence=11;check(!cl::measurementSubspace(duplicate).valid,"duplicate IDs rejected");
    auto dimension=p;dimension.output_rows[2].pop_back();check(!cl::measurementSubspace(dimension).valid,"row dimension mismatch rejected");
    auto nonfinite=p;nonfinite.packets[0].h[0][0]=NAN;check(!cl::measurementSubspace(nonfinite).valid,"nonfinite row rejected");
    auto reversed=full;std::reverse(reversed.packets.begin(),reversed.packets.end());gram(reversed);compare(reversed,law);
    const auto reverse_basis=cl::measurementSubspace(reversed);check(reverse_basis.retained_dimension==full_basis.retained_dimension,"packet order does not change retained width");
}
void quadrature(){
    cl::CollapsedMotionPoint point;for(auto& row:point.output_rows)row=std::vector<double>(3);
    point.output_rows[0]={1,0,2};cl::CollapsedMotionPoint::Packet packet;packet.sequence=17;
    packet.observed={.4,-.15};packet.camera={{{.3,0},{0,.2}}};packet.h={std::vector<double>{1,0,0},std::vector<double>{0,0,0}};
    point.packets.push_back(packet);gram(point);auto law=cl::matchedCandidateSettings(false).faults;law.probability=.25;law.covariance={{{1.4,0},{0,.8}}};
    const auto basis=cl::measurementSubspace(point);check(basis.valid&&basis.retained_dimension==2,"rank-deficient quadrature chart retains harmless Gaussian coordinate");
    double evidence=0,mean=0,second=0,cdf=0;
    for(bool bad:{false,true}){const auto& noise=bad?law.covariance:packet.camera;auto covariance=noise;covariance[0][0]+=1;
        const double w=(bad?law.probability:1-law.probability)*std::exp(cl::LatentTrajectory::gaussianLog(packet.observed,covariance));
        const double m=packet.observed[0]/(1+noise[0][0]),v=noise[0][0]/(1+noise[0][0])+4;
        evidence+=w;mean+=w*m;second+=w*(v+m*m);cdf+=w*.5*std::erfc((m-.2)/std::sqrt(2*v));}
    std::array<long double,5> integrated{};
    for(unsigned i=0;i<40000;++i){const double x=-10+(i+.5)/2000.;const auto e=cl::evaluateMeasurementSubspace(basis,law,{x,0});
        check(e.valid,"quadrature evaluation");const double w=std::exp(e.log_likelihood-.5*x*x)/std::sqrt(2*sc::pi)/2000.;
        integrated[0]+=w;integrated[1]+=w*e.mean[0];integrated[2]+=w*(e.mean[0]*e.mean[0]+e.covariance[0][0]);
        integrated[3]+=w*.5*std::erfc((e.mean[0]-.2)/std::sqrt(2*e.covariance[0][0]));integrated[4]+=w*double(e.mean[0]<=.2);}
    check(std::abs(double(integrated[0])-evidence)<1e-10,"independent closed-form mixture evidence agrees with subspace quadrature");
    check(std::abs(double(integrated[1])-mean)<1e-10&&std::abs(double(integrated[2])-second)<1e-10,"independent mixture moments include null uncertainty");
    check(std::abs(double(integrated[3])-cdf)<1e-10,"independent full-mixture CDF agrees with null-integrated quadrature");
    check(std::abs(double(integrated[4]-integrated[3]))>.001,"discarded null covariance changes the CDF and is detected");
    check(std::abs(double(integrated[0])*std::sqrt(2*sc::pi)-evidence)>.01,"missing Gaussian density normalizer is detected");
}
void fixture(const sc::Fixture& fixture){
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        cl::LatentTrajectory model(cl::matchedCandidateSettings(false),scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=fixture.records.size();end+=2){check(model.declare(sc::plan(end)),"plan");
            for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"process");
            for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"record");}
        const cl::CollapsedMotionModel collapsed(model);
        for(double amplitude:{0.,.3}){std::vector<double> input(collapsed.inputDimension());for(size_t i=0;i<input.size();++i)input[i]=amplitude*std::sin(double(i+1));
            const auto point=collapsed.point(input,false,true);check(point.valid,"original domain input admitted");compare(point,model.faultModel());}
    }
}
}
int main(int argc,char** argv){try{
    synthetic();quadrature();
    if(argc==3&&std::string(argv[1])=="--source"){std::ifstream file(argv[2]);check(bool(file),"source readable");fixture(cl::matchedCandidateFixture(json::parse(file)));}
    else {check(argc==1,"usage: [--source frozen-reference.json]");for(unsigned count:{4U,8U,16U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})fixture(sc::generate(count,991019,profile));}
    std::cout<<json{{"case","measurement_subspace_algebra_contracts"},{"checks",checks},{"passed",true},
        {"worst_conditional_mean_difference",worst_mean},{"worst_conditional_covariance_difference",worst_cov},{"worst_conditional_log_evidence_difference",worst_log},
        {"rank_truncation",false},{"posterior_inference_tested",false},{"confidence_qualified",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"measurement subspace: "<<e.what()<<'\n';return 1;}}
