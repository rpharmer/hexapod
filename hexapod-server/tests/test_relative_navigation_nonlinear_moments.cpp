// Software-only nonlinear reference. No runtime, sensors or worker linkage.
#include "support/relative_navigation_continuous_inputs.hpp"
#include "support/relative_navigation_shared_coverage.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <chrono>
#include <fstream>
#include <set>
#include <numeric>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
using Noise=test_local::relative_navigation::Noise;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
void contracts(){
    const std::vector<double> mean{.2,-.1,.3,0};cl::TrajectorySquare p(4);
    const std::array<std::array<double,2>,4> l{{{.3,0},{.1,.2},{0,.4},{0,0}}};
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)for(size_t k=0;k<2;++k)p[i][j]+=l[i][k]*l[j][k];
    const std::array<std::vector<double>,2> h{{{1,2,0,3},{0,-1,2,0}}};
    const auto affine=[&](const auto& x,auto& y){y={.7,-.2};for(size_t a=0;a<2;++a)for(size_t i=0;i<4;++i)y[a]+=h[a][i]*x[i];return true;};
    const auto m=cl::gaussianMoments(mean,p,2,affine);check(m.valid&&m.rank==2,"singular full-correlation cubature root");
    for(size_t a=0;a<2;++a){double expected=a==0?.7:-.2;for(size_t i=0;i<4;++i)expected+=h[a][i]*mean[i];check(std::abs(m.mean[a]-expected)<1e-14,"affine transformed mean");
        for(size_t b=0;b<2;++b){double v=0;for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)v+=h[a][i]*p[i][j]*h[b][j];check(std::abs(m.covariance[a][b]-v)<1e-14,"affine transformed covariance");}}
    const Noise noise{{{.01,.002},{.002,.02}}};const cl::Pair observed{1.,-.3},residual{observed[0]-m.mean[0],observed[1]-m.mean[1]};
    auto exact=mean;auto pe=p;const auto eu=cl::conditionGaussian(exact,pe,h,residual,noise,4);
    std::vector<double> approximate;cl::TrajectorySquare pa;const auto au=cl::conditionMoments(mean,p,m,observed,noise,approximate,pa);
    check(eu.valid&&au.valid&&std::abs(eu.log_likelihood-au.log_likelihood)<1e-12,"normalized affine evidence oracle including correlated camera noise");
    for(size_t i=0;i<4;++i){check(std::abs(exact[i]-approximate[i])<1e-13,"affine posterior mean oracle");for(size_t j=0;j<4;++j)check(std::abs(pe[i][j]-pa[i][j])<1e-13,"affine posterior covariance oracle");}
    cl::TrajectorySquare invalid=p;invalid[0][0]=-1;check(!cl::gaussianMoments(mean,invalid,2,affine).valid,"indefinite prior rejected without jitter");
    cl::TrajectorySquare zero(4);const auto atom=cl::gaussianMoments(mean,zero,2,affine);check(atom.valid&&atom.rank==0&&std::abs(atom.mean[0]-m.mean[0])<1e-14&&std::abs(atom.mean[1]-m.mean[1])<1e-14,"zero-covariance atom has no artificial uncertainty");
    // Independent scalar quadrature: a Gaussian tangent through a bounded map.
    // Deliberately wide enough to expose why decode(mean) != E[decode(delta)].
    std::vector<double> anchor(13);const auto k=sc::nominal(0);cl::InputRetraction chart(anchor,{k},{});
    cl::TrajectorySquare scalar(13);scalar[8][8]=.02*.02;
    const auto cm=cl::gaussianMoments(anchor,scalar,13,[&](const auto& d,auto& x){return chart.decode(d,x);});check(cm.valid,"bounded scalar cubature moments");
    double mass=0,first=0,second=0;constexpr unsigned panels=100000;constexpr double limit=9;
    for(unsigned i=0;i<=panels;++i){const double z=-limit+2*limit*i/panels;auto delta=anchor;delta[8]=.02*z;std::vector<double> physical;check(chart.decode(delta,physical),"quadrature bounded map");
        const double w=(i==0||i==panels?1:i%2?4:2)*std::exp(-z*z/2);mass+=w;first+=w*physical[8];second+=w*physical[8]*physical[8];}
    first/=mass;second=second/mass-first*first;
    check(std::abs(first)>1e-3&&std::abs(cm.mean[8]-first)<.0001,"independent quadrature detects mapped-center mean error");
    auto scale_anchor=anchor;scale_anchor[2]=.1;auto scale_delta=anchor;scale_delta[8]=.02;scale_delta[2]=-(.1/(k.height_m+.01))*.02;
    const cl::InputRetraction separate(scale_anchor,{k},{}),joint(scale_anchor,{k},{},true);
    std::vector<double> separate_value,joint_value;check(separate.decode(scale_delta,separate_value)&&joint.decode(scale_delta,joint_value),"scale-line mapping probes");
    const double alpha=.1/(k.height_m+.01);
    check(std::abs(separate_value[2]/(k.height_m+.01-separate_value[8])-alpha)>1e-4,"negative control: coordinatewise retraction bends the unobservable scale line");
    check(std::abs(joint_value[2]/(k.height_m+.01-joint_value[8])-alpha)<1e-14,"joint ray retraction preserves the exact scale line");
    // Third-degree cubature is not exact for fourth-order moments; report its
    // error, rather than treating this comparator as a certified reference.
    std::cout<<json{{"case","nonlinear_moment_contracts"},{"checks",checks},{"scalar_reference_mean",first},{"scalar_reference_variance",second},
        {"scalar_cubature_mean",cm.mean[8]},{"scalar_cubature_variance",cm.covariance[8][8]},{"qualified",false}}.dump()<<'\n';
}
double logNoise(cl::Pair residual,const Noise& r){const double det=r[0][0]*r[1][1]-r[0][1]*r[1][0];return -std::log(2*sc::pi)-.5*std::log(det)-.5*(residual[0]*residual[0]*r[1][1]-(r[0][1]+r[1][0])*residual[0]*residual[1]+r[0][0]*residual[1]*residual[1])/det;}
// Independent fixed-budget importance integration of the ORIGINAL nonlinear
// likelihood in the stated tangent prior. Proposal is its affine conditional;
// A fixed 50:50 mixture of that proposal and the original prior protects
// nonlinear tails. Correct by the EXACT mixture proposal density, not an
// approximate Gaussian posterior density or another use of the observation.
json reference(const cl::ContinuousInputTrajectory::Gaussian& parent,const cl::ContinuousInputTrajectory::Gaussian& candidate,
    const cl::TrajectoryRecord& record,const Noise& noise,const std::vector<test_local::relative_navigation::ExposureKnot>& knots,
    const std::vector<test_local::relative_navigation::ExposureKnot>& pending,const std::function<bool(const std::vector<double>&,cl::Pair&)>& image,
    unsigned draws,uint64_t seed){
    const size_t n=parent.mean.size();const cl::InputRetraction chart(parent.mean,knots,pending);check(chart.valid(),"reference chart anchor");
    const std::vector<double> zero(n);const auto predict=[&](const auto& delta,cl::Pair& value){std::vector<double> physical;return chart.decode(delta,physical)&&image(physical,value);};
    const auto domain=[&](const auto& delta){cl::Pair unused{};return predict(delta,unused);};
    const auto linearize=[&](const auto& at,cl::Pair,auto& rows){for(size_t i=0;i<n;++i){auto lo=at,hi=at;lo[i]-=1e-6;hi[i]+=1e-6;cl::Pair x{},y{};
            if(!predict(lo,x)||!predict(hi,y))return false;
            for(size_t axis=0;axis<2;++axis)rows[axis][i]=(y[axis]-x[axis])/2e-6;}return true;};
    // Fit only the INTEGRATION PROPOSAL near the mode. Importance correction
    // still targets the original prior and actual normalized likelihood.
    auto mode=zero;auto mode_covariance=parent.covariance;cl::NonlinearUpdateAudit mode_audit;
    const auto mode_update=cl::conditionIteratedMode(zero,parent.covariance,record.packet.mean_rate,noise,n,domain,predict,linearize,mode,mode_covariance,mode_audit);
    if(!mode_update.valid)return {{"valid",false},{"reason",mode_audit.reason},{"stage","reference_proposal_fit"},{"qualified",false}};
    cl::Pair predicted{};check(predict(mode,predicted),"reference mode image");
    std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};check(linearize(mode,predicted,h),"reference independent finite differences");
    for(size_t axis=0;axis<2;++axis)for(size_t i=0;i<n;++i)predicted[axis]-=h[axis][i]*mode[i];
    auto proposal=zero;auto covariance=parent.covariance;const cl::Pair residual{record.packet.mean_rate[0]-predicted[0],record.packet.mean_rate[1]-predicted[1]};
    const auto update=cl::conditionGaussian(proposal,covariance,h,residual,noise,n);check(update.valid,"reference proposal");
    std::vector<std::vector<double>> columns,prior_columns;double reconstruction=0,prior_reconstruction=0;check(cl::momentRoot(covariance,columns,reconstruction)&&cl::momentRoot(parent.covariance,prior_columns,prior_reconstruction),"reference proposal covariance square root");
    sc::Random random{seed};std::vector<std::vector<double>> samples;std::vector<double> weights;double maximum=-INFINITY;unsigned unsupported=0;
    for(unsigned draw=0;draw<draws;++draw){const bool prior_draw=random.uniform()<.5;auto tangent=prior_draw?zero:proposal;for(const auto& column:prior_draw?prior_columns:columns){const double z=random.normal();for(size_t i=0;i<n;++i)tangent[i]+=column[i]*z;}
        std::vector<double> physical;cl::Pair actual{};if(!chart.decode(tangent,physical)||!image(physical,actual)){++unsupported;continue;}
        auto affine=predicted;for(size_t axis=0;axis<2;++axis)for(size_t i=0;i<n;++i)affine[axis]+=h[axis][i]*tangent[i];
        const double a=logNoise({record.packet.mean_rate[0]-affine[0],record.packet.mean_rate[1]-affine[1]},noise)-update.log_likelihood;
        const double maximum_density=std::max(0.,a),denominator=maximum_density+std::log(.5*std::exp(-maximum_density)+.5*std::exp(a-maximum_density));
        const double weight=logNoise({record.packet.mean_rate[0]-actual[0],record.packet.mean_rate[1]-actual[1]},noise)-denominator;
        maximum=std::max(maximum,weight);weights.push_back(weight);samples.push_back(std::move(physical));}
    // An undefined sample is NOT silently removed and renormalized.
    if(unsupported)return {{"valid",false},{"unsupported_draws",unsupported},{"draws",draws},{"qualified",false}};
    std::vector<double> mean(n),variance(n),standard_error(n);double sum=0,sum2=0;
    for(size_t s=0;s<samples.size();++s){weights[s]=std::exp(weights[s]-maximum);sum+=weights[s];sum2+=weights[s]*weights[s];for(size_t i=0;i<n;++i)mean[i]+=weights[s]*samples[s][i];}
    for(auto& v:mean)v/=sum;
    for(size_t s=0;s<samples.size();++s)for(size_t i=0;i<n;++i){const double d=samples[s][i]-mean[i];variance[i]+=weights[s]*d*d;standard_error[i]+=weights[s]*weights[s]*d*d;}
    for(size_t i=0;i<n;++i){variance[i]/=sum;standard_error[i]=std::sqrt(standard_error[i])/sum;}
    json axes=json::object();const size_t last=11*(knots.size()-1);
    for(const auto& [name,index]:std::vector<std::pair<std::string,size_t>>{{"px",last},{"vx",last+2},{"relative_yaw",last+4},{"height_error",last+8},{"pitch_error",last+10}})
        axes[name]={{"reference_mean",mean[index]},{"reference_variance",variance[index]},{"mean_monte_carlo_se_diagnostic",standard_error[index]},
            {"candidate_mean",candidate.mean[index]},{"candidate_variance",candidate.covariance[index][index]}};
    return {{"valid",true},{"draws",draws},{"seed",seed},{"unsupported_draws",unsupported},{"effective_sample_size_diagnostic",sum*sum/sum2},
        {"log_evidence",maximum+std::log(sum/draws)},{"linear_proposal_log_evidence",update.log_likelihood},
        {"log_evidence_monte_carlo_se_diagnostic",std::sqrt(sum2/(sum*sum)-1./draws)},{"proposal","fixed_half_mode_affine_conditional_half_original_tangent_prior"},
        {"proposal_fit_iterations",mode_audit.iterations},
        {"proposal_reconstruction_error",reconstruction},{"axes",axes},{"qualified",false}};
}
cl::ContinuousInputSettings settings(){auto s=cl::ContinuousInputSettings{};s.declared=true;s.faults=sc::settings().faults;s.domain_safe_nonlinear_update=s.bounded_input_chart=true;
    const auto initial=sc::continuousLoading(),walk=sc::driftLoading();for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){s.initial_covariance[i][j]+=initial[i][k]*initial[j][k];s.walk_density_covariance[i][j]+=walk[i][k]*walk[j][k];}
    return s;
}
// Rao-Blackwell reference for the COORDINATEWISE chart: conditional on all
// yaw/input errors, the image is affine in position and static camera bias.
// Integrate that Gaussian motion analytically, then sample only the remaining
// prior yaw/input variables. This is not a proposed runtime filter.
json conditionalReference(const cl::ContinuousInputTrajectory::Gaussian& parent,const cl::ContinuousInputTrajectory::Gaussian& candidate,
    const cl::TrajectoryRecord& record,const Noise& noise,const std::vector<test_local::relative_navigation::ExposureKnot>& knots,
    const std::vector<test_local::relative_navigation::ExposureKnot>& pending,const std::function<bool(const std::vector<double>&,cl::Pair&)>& image,unsigned draws,uint64_t seed,bool joint_output=false){
    const size_t n=parent.mean.size(),last=11*(knots.size()-1);const std::array<size_t,5> selected{last,last+2,last+4,last+8,last+10};
    std::vector<size_t> outputs(selected.begin(),selected.end());if(joint_output){outputs.resize(n);std::iota(outputs.begin(),outputs.end(),0);}
    const size_t count=outputs.size();
    const std::array<const char*,5> names{"px","vx","relative_yaw","height_error","pitch_error"};
    std::vector<size_t> inputs,motion;for(size_t k=0;k<knots.size();++k){for(size_t j=4;j<11;++j)inputs.push_back(11*k+j);motion.push_back(11*k);motion.push_back(11*k+1);}motion.push_back(n-2);motion.push_back(n-1);
    // Orthogonal decomposition in the standard-normal root space avoids
    // subtractive Schur cancellation on nearly redundant cloned inputs.
    std::vector<std::vector<double>> root;double reconstruction=0;if(!cl::momentRoot(parent.covariance,root,reconstruction))return {{"valid",false},{"reason","prior_root"},{"qualified",false}};
    const size_t rank=root.size();std::vector<std::vector<double>> rows,basis,input_columns;
    double row_scale=0;for(size_t i:inputs){std::vector<double> row(rank);double norm=0;for(size_t j=0;j<rank;++j){row[j]=root[j][i];norm+=row[j]*row[j];}row_scale=std::max(row_scale,std::sqrt(norm));rows.push_back(std::move(row));}
    const double tolerance=64*n*std::numeric_limits<double>::epsilon()*row_scale;
    for(size_t iteration=0;iteration<rank;++iteration){size_t pivot=0;double maximum=0;
        for(size_t i=0;i<rows.size();++i){for(unsigned pass=0;pass<2;++pass)for(const auto& q:basis){double dot=0;for(size_t j=0;j<rank;++j)dot+=rows[i][j]*q[j];for(size_t j=0;j<rank;++j)rows[i][j]-=dot*q[j];}
            double norm=0;for(double value:rows[i])norm+=value*value;if(norm>maximum){maximum=norm;pivot=i;}}
        if(std::sqrt(maximum)<=tolerance)break;
        auto q=rows[pivot];for(double& value:q)value/=std::sqrt(maximum);basis.push_back(q);
        std::vector<double> column(n);for(size_t i=0;i<n;++i)for(size_t j=0;j<rank;++j)column[i]+=root[j][i]*q[j];input_columns.push_back(std::move(column));}
    std::vector<std::vector<double>> motion_columns= root;
    for(size_t j=0;j<rank;++j)for(size_t i=0;i<n;++i)for(size_t k=0;k<basis.size();++k)motion_columns[j][i]-=input_columns[k][i]*basis[k][j];
    cl::TrajectorySquare conditional(n);for(const auto& column:motion_columns)for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)conditional[i][j]+=column[i]*column[j];
    double null_error=0;for(size_t i:inputs)for(const auto& column:motion_columns)null_error=std::max(null_error,std::abs(column[i]));
    if(null_error>4*tolerance)return {{"valid",false},{"reason","conditional_input_reconstruction"},{"residual",null_error},{"qualified",false}};
    // Inputs have zero conditional variance analytically. Record the numerical
    // Schur/root reconstruction error; do not add diagonal noise or drop nodes.
    // Input coordinates are fixed in this conditional distribution; the tiny
    // root residual above is audited rather than interpreted as random input
    // motion through a nonlinear chart. All affine motion cross terms survive.
    for(size_t i:inputs)for(size_t j=0;j<n;++j)conditional[i][j]=conditional[j][i]=0;
    const cl::InputRetraction chart(parent.mean,knots,pending);sc::Random random{seed};
    struct Sample{std::vector<double> mean;std::vector<cl::Pair> gain,cross;double log_weight{};};std::vector<Sample> samples;samples.reserve(draws);double maximum=-INFINITY;unsigned unsupported=0;
    for(unsigned draw=0;draw<draws;++draw){std::vector<double> delta(n),physical;for(const auto& column:input_columns){const double z=random.normal();for(size_t i=0;i<n;++i)delta[i]+=column[i]*z;}
        cl::Pair predicted{};if(!chart.decode(delta,physical)||!image(physical,predicted)){++unsupported;continue;}
        std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};
        for(size_t j:motion){auto probe=physical;probe[j]+=1;cl::Pair value{};check(image(probe,value),"conditional reference affine motion probe");for(size_t a=0;a<2;++a)h[a][j]=value[a]-predicted[a];}
        std::vector<cl::Pair> cross(n);for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a)for(size_t j:motion)cross[i][a]+=conditional[i][j]*h[a][j];
        Noise innovation=noise;for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t j:motion)innovation[a][b]+=h[a][j]*cross[j][b];
        check(cl::positiveNoise(innovation),"conditional reference innovation");
        const cl::Pair error{record.packet.mean_rate[0]-predicted[0],record.packet.mean_rate[1]-predicted[1]};Sample sample;sample.log_weight=logNoise(error,innovation);maximum=std::max(maximum,sample.log_weight);
        const double det=innovation[0][0]*innovation[1][1]-innovation[0][1]*innovation[1][0];
        sample.mean.resize(count);sample.gain.resize(count);sample.cross.resize(count);
        for(size_t axis=0;axis<count;++axis){const size_t i=outputs[axis];const cl::Pair c=cross[i];
            const cl::Pair gain{(c[0]*innovation[1][1]-c[1]*innovation[0][1])/det,(c[1]*innovation[0][0]-c[0]*innovation[1][0])/det};
            sample.mean[axis]=physical[i]+gain[0]*error[0]+gain[1]*error[1];sample.gain[axis]=gain;sample.cross[axis]=c;
            check(conditional[i][i]-gain[0]*c[0]-gain[1]*c[1]>=0,"conditional variance without clipping");}
        samples.push_back(sample);
    }
    if(unsupported)return {{"valid",false},{"unsupported_draws",unsupported},{"draws",draws},{"qualified",false}};
    double sum=0,sum2=0;std::vector<double> first(count),se(count);cl::TrajectorySquare covariance(count),covariance_se(count);
    for(const auto& sample:samples){const double w=std::exp(sample.log_weight-maximum);sum+=w;sum2+=w*w;for(size_t i=0;i<count;++i)first[i]+=w*sample.mean[i];}
    for(auto& value:first)value/=sum;
    const auto conditionalCovariance=[&](const Sample& sample,size_t i,size_t j){return conditional[outputs[i]][outputs[j]]-sample.gain[i][0]*sample.cross[j][0]-sample.gain[i][1]*sample.cross[j][1];};
    for(const auto& sample:samples){const double w=std::exp(sample.log_weight-maximum);for(size_t i=0;i<count;++i){const double di=sample.mean[i]-first[i];se[i]+=w*w*di*di;
            for(size_t j=i;j<count;++j)covariance[i][j]+=w*(conditionalCovariance(sample,i,j)+di*(sample.mean[j]-first[j]))/sum;}}
    for(size_t i=0;i<count;++i)for(size_t j=i;j<count;++j)covariance[j][i]=covariance[i][j];
    for(const auto& sample:samples){const double w=std::exp(sample.log_weight-maximum);for(size_t i=0;i<count;++i)for(size_t j=i;j<count;++j){
            const double influence=conditionalCovariance(sample,i,j)+(sample.mean[i]-first[i])*(sample.mean[j]-first[j])-covariance[i][j];covariance_se[i][j]+=w*w*influence*influence;}}
    for(size_t i=0;i<count;++i){se[i]=std::sqrt(se[i])/sum;for(size_t j=i;j<count;++j)covariance_se[j][i]=covariance_se[i][j]=std::sqrt(covariance_se[i][j])/sum;}
    check(test_local::relative_navigation::detail::covariancePsd(covariance,count),"full conditional mixture covariance PSD without repair");
    json axes=json::object();for(size_t a=0;a<5;++a){const size_t i=joint_output?selected[a]:a;axes[names[a]]={{"reference_mean",first[i]},{"reference_variance",covariance[i][i]},
        {"mean_monte_carlo_se_diagnostic",se[i]},{"variance_monte_carlo_se_diagnostic",covariance_se[i][i]},{"candidate_mean",candidate.mean[selected[a]]},{"candidate_variance",candidate.covariance[selected[a]][selected[a]]}};}
    double weight_deviation=0;for(const auto& sample:samples)weight_deviation+=std::pow(std::exp(sample.log_weight-maximum)-sum/draws,2);
    json result={{"valid",true},{"method","conditional_motion_analytic_input_prior_integration"},{"draws",draws},{"seed",seed},{"input_rank",input_columns.size()},{"motion_rank",rank-basis.size()},
        {"conditional_input_null_error",null_error},{"conditional_root_reconstruction_error",reconstruction},{"unsupported_draws",unsupported},{"log_evidence",maximum+std::log(sum/draws)},
        {"log_evidence_monte_carlo_se_diagnostic",std::sqrt(weight_deviation)/sum},{"effective_sample_size_diagnostic",sum*sum/sum2},{"axes",axes},{"qualified",false}};
    if(joint_output){result["joint_dimension"]=count;result["joint_indices"]=outputs;result["joint_mean"]=first;result["joint_covariance_row_major"]=covariance.values;
        result["joint_mean_monte_carlo_se_diagnostic"]=se;result["joint_covariance_monte_carlo_se_diagnostic_row_major"]=covariance_se.values;
        result["covariance_uncertainty_method"]="self_normalized_ratio_influence_with_conditional_second_moment_not_confidence_bound";}
    return result;
}
void conditionalContracts(){cl::ContinuousInputTrajectory::Gaussian parent;parent.mean.resize(13);parent.covariance=cl::TrajectorySquare(13);
    parent.covariance[0][0]=.01;parent.covariance[1][1]=.02;parent.covariance[2][2]=.03;parent.covariance[11][11]=.004;
    parent.covariance[0][2]=parent.covariance[2][0]=.005;
    const auto image=[](const auto& x,cl::Pair& value){value={.7+x[0]+2*x[1]+3*x[11],-.2-x[1]};return true;};
    const std::array<std::vector<double>,2> h{{{1,2,0,0,0,0,0,0,0,0,0,3,0},{0,-1,0,0,0,0,0,0,0,0,0,0,0}}};
    cl::TrajectoryRecord record;record.packet.mean_rate={1.,-.3};const Noise noise{{{.01,.002},{.002,.02}}};auto exact=parent;
    const auto update=cl::conditionGaussian(exact.mean,exact.covariance,h,cl::Pair{.3,-.1},noise,13);check(update.valid,"conditional-reference affine oracle setup");
    const auto result=conditionalReference(parent,exact,record,noise,{sc::nominal(0)},{},image,64,519071);
    check(result.at("valid").get<bool>()&&result.at("input_rank")==0,"zero input uncertainty integrates motion without sampling noise");
    check(std::abs(result.at("log_evidence").get<double>()-update.log_likelihood)<1e-12,"conditional reference normalized affine evidence");
    for(const auto& [name,index]:std::vector<std::pair<std::string,size_t>>{{"px",0},{"vx",2}}){const auto& axis=result.at("axes").at(name);
        check(std::abs(axis.at("reference_mean").get<double>()-exact.mean[index])<1e-12,"conditional-reference analytic posterior mean");
        check(std::abs(axis.at("reference_variance").get<double>()-exact.covariance[index][index])<1e-12,"conditional-reference analytic posterior covariance");}
    const auto joint=conditionalReference(parent,exact,record,noise,{sc::nominal(0)},{},image,64,519071,true);
    const auto means=joint.at("joint_mean").get<std::vector<double>>(),cov=joint.at("joint_covariance_row_major").get<std::vector<double>>(),cov_se=joint.at("joint_covariance_monte_carlo_se_diagnostic_row_major").get<std::vector<double>>();
    for(size_t i=0;i<13;++i){check(std::abs(means[i]-exact.mean[i])<1e-12,"full conditional-reference mean oracle");for(size_t j=0;j<13;++j){
            check(std::abs(cov[13*i+j]-exact.covariance[i][j])<1e-12,"full conditional-reference cross covariance oracle");
            check(cov_se[13*i+j]<1e-15,"analytic conditional covariance has no sampling variance");}}
    auto cloned=parent;cloned.mean.resize(24);cloned.covariance=cl::TrajectorySquare(24);
    for(size_t i=0;i<13;++i)for(size_t j=0;j<13;++j){const size_t a=i>=11?i+11:i,b=j>=11?j+11:j;cloned.covariance[a][b]=parent.covariance[i][j];}
    // Retain a genuinely correlated second-time position and velocity.
    for(size_t i=0;i<24;++i){cloned.covariance[11][i]=cloned.covariance[i][11]=cloned.covariance[0][i];cloned.covariance[13][i]=cloned.covariance[i][13]=cloned.covariance[2][i];}
    cloned.covariance[11][11]=cloned.covariance[0][0];cloned.covariance[13][13]=cloned.covariance[2][2];cloned.covariance[11][13]=cloned.covariance[13][11]=cloned.covariance[0][2];
    const auto two_image=[](const auto& x,cl::Pair& value){value={x[11]+x[22],x[0]-x[11]+x[1]};return true;};
    std::array<std::vector<double>,2> two_h{std::vector<double>(24),std::vector<double>(24)};two_h[0][11]=two_h[0][22]=1;two_h[1][0]=two_h[1][1]=1;two_h[1][11]=-1;
    auto two_exact=cloned;const auto two_update=cl::conditionGaussian(two_exact.mean,two_exact.covariance,two_h,record.packet.mean_rate,noise,24);check(two_update.valid,"cross-time affine oracle setup");
    const auto two=conditionalReference(cloned,two_exact,record,noise,{sc::nominal(0),sc::nominal(1)},{},two_image,64,519073,true);
    const auto two_cov=two.at("joint_covariance_row_major").get<std::vector<double>>();for(size_t i=0;i<24;++i)for(size_t j=0;j<24;++j)check(std::abs(two_cov[24*i+j]-two_exact.covariance[i][j])<1e-12,"independent cross-time and static bias covariance oracle");
    std::cout<<json{{"case","conditional_reference_contracts"},{"checks",checks},{"qualified",false}}.dump()<<std::endl;
}
void jointFrozen(const std::string& path){
    std::ifstream input(path);check(bool(input),"cannot open frozen joint-reference source");std::string line;std::set<unsigned> frames;
    const auto fixture=sc::generate(64,990901,sc::Profile::StochasticDrift);uint64_t hash=14695981039346656037ULL;sc::hashFixture(hash,fixture);
    while(std::getline(input,line)){auto row=json::parse(line);const unsigned frame=row.at("frame");const size_t n=row.at("dimension"),node=row.at("prior_node");
        check(row.at("case")=="frozen_nonlinear_update_reference"&&row.at("history_seed")==990901&&row.at("stimulus_fnv1a64")==std::to_string(hash),"joint-reference source identity mismatch");
        check((frame==4||frame==12||frame==32||frame==64)&&frames.insert(frame).second&&n==46&&node<6,"joint-reference source layout/frame/node mismatch");
        cl::ContinuousInputTrajectory::Gaussian parent;parent.node=node;parent.mean=row.at("prior_mean").get<std::vector<double>>();parent.covariance=cl::TrajectorySquare(n);parent.covariance.values=row.at("prior_covariance_row_major").get<std::vector<double>>();
        check(parent.mean.size()==n&&parent.covariance.values.size()==n*n,"joint-reference prior dimension mismatch");for(double value:parent.mean)check(std::isfinite(value),"nonfinite joint-reference prior mean");
        check(test_local::relative_navigation::detail::covariancePsd(parent.covariance,n),"invalid joint-reference prior covariance");parent.gain=sc::prior()[node/2].conditional_prior[node%2].gain;
        auto record=fixture.records[frame-1];record.packet.mean_rate=row.at("observed").get<cl::Pair>();const Noise noise=row.at("noise").get<Noise>();
        check(record.packet.mean_rate==fixture.records[frame-1].packet.mean_rate&&noise==record.packet.camera_noise&&cl::positiveNoise(noise),"changed joint-reference raw measurement/noise");
        std::vector<test_local::relative_navigation::ExposureKnot> knots;for(unsigned i=frame-3;i<=frame;++i)knots.push_back(sc::nominal(i));const cl::InputRetraction chart(parent.mean,knots,{});check(chart.valid(),"invalid joint-reference chart");
        const auto image=[&](const auto& physical,cl::Pair& value){return cl::ContinuousInputTrajectory::frozenImage(parent,physical,record.packet,knots,value);};
        const auto predict=[&](const auto& delta,cl::Pair& value){std::vector<double> physical;return chart.decode(delta,physical)&&image(physical,value);};
        const std::vector<double> zero(n);cl::Pair predicted{};check(predict(zero,predicted),"joint-reference anchor image");std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};
        for(size_t j=0;j<n;++j){if(j<44&&(j%11==2||j%11==3))continue;auto lo=zero,hi=zero;lo[j]=-1e-5;hi[j]=1e-5;cl::Pair a{},b{};check(predict(lo,a)&&predict(hi,b),"joint-reference original Jacobian");for(size_t axis=0;axis<2;++axis)h[axis][j]=(b[axis]-a[axis])/2e-5;}
        auto tangent=zero;auto covariance=parent.covariance;const auto u=cl::conditionGaussian(tangent,covariance,h,{record.packet.mean_rate[0]-predicted[0],record.packet.mean_rate[1]-predicted[1]},noise,n);
        check(u.valid&&std::abs(u.log_likelihood-row.at("candidate_log_evidence").get<double>())<1e-10,"joint-reference original evidence reconstruction");
        auto candidate=parent;cl::TrajectorySquare derivative;check(chart.decode(tangent,candidate.mean,&derivative),"joint-reference original summary");candidate.covariance=cl::InputRetraction::transport(covariance,derivative);
        row["schema_version"]=2;row["joint_reference"]=true;row["reference_prior_convention"]="unchanged_original_coordinatewise_chart_no_reanchoring";row["references"]=json::array();
        for(uint64_t seed:{821007ULL,912851ULL}){auto reference=conditionalReference(parent,candidate,record,noise,knots,{},image,65536,seed+frame,true);check(reference.at("valid").get<bool>(),"invalid frozen joint-reference integral");row["references"].push_back(std::move(reference));}
        std::cout<<row.dump()<<std::endl;
    }
    check(frames.size()==4,"all four frozen joint-reference states required");
}
void propagationReference(){const auto s=settings();cl::ContinuousInputTrajectory filter(s);check(filter.start(sc::nominal(0),sc::prior(),true),"no-observation propagation prior");
    const auto fixture=sc::generate(64,990901,sc::Profile::StochasticDrift);std::vector<std::array<double,15>> means(3),variances(3);
    for(unsigned end=2;end<=64;end+=2){check(filter.beginWindow(sc::plan(end)),"propagation reference capture");for(unsigned i=end-1;i<=end;++i){auto record=fixture.records[i-1];record.evidence=cl::Evidence::ExogenousMissing;record.exogenous_missing_qualified=true;
            check(filter.predict(sc::nominal(i))&&filter.update(record,sc::time(i)),"propagation reference missing raw");}
        if(end!=4&&end!=12&&end!=64)continue;
        const size_t at=end==4?0:end==12?1:2,last=11*(filter.audit().knots.size()-1),bias=11*filter.audit().knots.size();
        const std::array<size_t,13> map{last,last+1,last+2,last+3,bias,bias+1,last+4,last+5,last+6,last+7,last+8,last+9,last+10};
        for(const auto& c:filter.audit().components){const double w=std::exp(c.log_weight);for(size_t i=0;i<13;++i)means[at][i]+=w*c.mean[map[i]];for(size_t i=13;i<15;++i)means[at][i]+=w*c.gain[i-13];}
        for(const auto& c:filter.audit().components){const double w=std::exp(c.log_weight);for(size_t i=0;i<13;++i)variances[at][i]+=w*(c.covariance[map[i]][map[i]]+std::pow(c.mean[map[i]]-means[at][i],2));for(size_t i=13;i<15;++i)variances[at][i]+=w*std::pow(c.gain[i-13]-means[at][i],2);}
    }
    constexpr unsigned draws=16384;std::array<std::array<double,15>,3> first{},second{};
    for(unsigned run=0;run<draws;++run){const auto f=sc::generate(64,1900901+run,sc::Profile::StochasticDrift);for(size_t at=0;at<3;++at){const auto& x=f.truth[at==0?4:at==1?12:64];for(size_t axis=0;axis<15;++axis){first[at][axis]+=x[axis]/draws;second[at][axis]+=x[axis]*x[axis]/draws;}}}
    json rows=json::array();for(size_t at=0;at<3;++at){json axes=json::object();for(size_t axis=0;axis<15;++axis){const double variance=second[at][axis]-first[at][axis]*first[at][axis];axes[sc::names[axis]]={{"predicted_mean",means[at][axis]},{"predicted_variance",variances[at][axis]},{"reference_mean",first[at][axis]},{"reference_variance",variance}};}
        rows.push_back({{"frame",at==0?4:at==1?12:64},{"axes",axes}});}
    std::cout<<json{{"case","independent_no_observation_propagation_reference"},{"draws",draws},{"seed",1900901},{"endpoints",rows},{"qualified",false}}.dump()<<std::endl;
}
void audit(bool conditional=false){auto s=settings();
    cl::ContinuousInputTrajectory filter(s);constexpr uint64_t seed=990901;const auto fixture=sc::generate(64,seed,sc::Profile::StochasticDrift);uint64_t hash=14695981039346656037ULL;sc::hashFixture(hash,fixture);
    filter.observeUpdates([&](const auto& parent,const auto& candidate,const auto& record,const auto& noise,const auto& update,const auto& knots,const auto& pending,const auto& image){
        if(noise!=record.packet.camera_noise||(record.packet.sequence!=4&&record.packet.sequence!=12&&record.packet.sequence!=32&&record.packet.sequence!=64))return;
        const auto& components=filter.audit().components;const auto winner=std::max_element(components.begin(),components.end(),[](const auto& a,const auto& b){return a.log_weight<b.log_weight;});
        if(parent.node!=winner->node||parent.recent!=winner->recent)return;
        json report={{"case","frozen_nonlinear_update_reference"},{"history_seed",seed},{"stimulus_fnv1a64",std::to_string(hash)},{"frame",record.packet.sequence},
            {"prior_node",parent.node},{"recent_fault_mask",parent.recent},{"prior_log_weight",parent.log_weight},{"dimension",parent.mean.size()},
            {"candidate_log_evidence",update.log_likelihood},{"prior_mean",parent.mean},{"prior_covariance_row_major",parent.covariance.values},
            {"observed",record.packet.mean_rate},{"noise",noise},{"references",json::array()},{"qualified",false}};
        for(uint64_t reference_seed:{821007ULL,912851ULL})report["references"].push_back(conditional?conditionalReference(parent,candidate,record,noise,knots,pending,image,65536,reference_seed+record.packet.sequence):reference(parent,candidate,record,noise,knots,pending,image,262144,reference_seed+record.packet.sequence));
        std::cout<<report.dump()<<std::endl;
    });
    check(filter.start(sc::nominal(0),sc::prior(),true),"frozen audit initialization");for(unsigned end=2;end<=64;end+=2){check(filter.beginWindow(sc::plan(end)),"frozen audit capture");for(unsigned i=end-1;i<=end;++i)check(filter.predict(sc::nominal(i))&&filter.update(fixture.records[i-1],sc::time(i)),"frozen audit raw replay");}
}
}
int main(int argc,char** argv){try{if(argc==3&&std::string(argv[1])=="--joint-reference")jointFrozen(argv[2]);else if(argc==2&&std::string(argv[1])=="--frozen-audit")audit();else if(argc==2&&std::string(argv[1])=="--conditional-reference")audit(true);else if(argc==2&&std::string(argv[1])=="--propagation-reference")propagationReference();else{check(argc==1,"unsupported moment-reference option");contracts();conditionalContracts();}}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
