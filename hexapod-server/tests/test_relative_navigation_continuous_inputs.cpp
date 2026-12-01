#include "support/relative_navigation_continuous_inputs.hpp"
#include "support/relative_navigation_shared_coverage.hpp"
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
cl::ContinuousInputSettings settings(bool residual=false,bool drift=false){cl::ContinuousInputSettings s;s.declared=true;s.faults=sc::settings().faults;
    const auto a=sc::continuousLoading(),b=sc::driftLoading();
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k){if(residual)s.initial_covariance[i][j]+=a[i][k]*a[j][k];if(drift)s.walk_density_covariance[i][j]+=b[i][k]*b[j][k];}
    return s;}
auto flat(unsigned i){auto k=sc::nominal(i);k.roll=k.pitch=0;k.body_gyro={0,0,.12};k.known_world_acceleration={};return k;}
void analytic(){for(bool drift:{false,true}){auto s=settings();s.acceleration_density=0;s.initial_covariance[2][2]=.0001;s.initial_covariance[3][3]=.000025;
    s.initial_covariance[2][3]=s.initial_covariance[3][2]=.00003;if(drift)s.walk_density_covariance[2][2]=.0004;
    auto prior=sc::prior();prior.resize(1);prior[0].weight=1;prior[0].error={};prior[0].conditional_prior.resize(1);prior[0].conditional_prior[0].weight=1;
    cl::ContinuousInputTrajectory filter(s);check(filter.start(flat(0),prior,true)&&filter.beginWindow(sc::plan(2)),"analytic correlated prior");
    const auto fixture=sc::generate(2,971901,sc::Profile::Matched);
    for(unsigned i=1;i<=2;++i){auto r=fixture.records[i-1];r.evidence=cl::Evidence::ExogenousMissing;r.exogenous_missing_qualified=true;
        check(filter.predict(flat(i))&&filter.update(r,sc::time(i)),"analytic propagation without flow evidence");}
    const auto& g=filter.audit().components.front();const size_t last=22;const double dt=20000.*1e-6,q=drift?.0004:0;
    check(std::abs(g.covariance[last+4][last+4]-(4*dt*dt*.0001+5*dt*dt*dt*q))<1e-15,"same gyro random walk drives yaw variance, including previous-interval covariance");
    check(std::abs(g.covariance[last+4][last+7]-(-2*dt*.0001-3*dt*dt*q))<1e-15,"yaw/gyro covariance exact discrete-time oracle");
    check(std::abs(g.covariance[last+4][last+8]+2*dt*.00003)<1e-15,"initial gyro/height cross covariance survives propagation");
    check(!filter.posterior(sc::time(2)).computed,"prediction/missingness cannot create raw evidence");
}}
void reductionAndCopy(bool nonlinear=false,bool cubature=false,bool joint=false){const auto f=sc::generate(24,971903,sc::Profile::Matched);cl::SharedTrajectoryBank reference(sc::settings());auto s=settings();s.domain_safe_nonlinear_update=nonlinear;s.bounded_input_chart=nonlinear;s.cubature_measurement=cubature;s.joint_input_chart=joint;cl::ContinuousInputTrajectory filter(s);
    check(reference.start(sc::nominal(0),sc::prior(),true)&&filter.start(sc::nominal(0),sc::prior(),true),"known-input reduction setup");
    for(unsigned end=2;end<=24;end+=2){check(reference.beginWindow(sc::plan(end))&&filter.beginWindow(sc::plan(end)),"reduction capture");auto copy=filter;
        for(unsigned i=end-1;i<=end;++i)check(reference.predict(sc::nominal(i))&&reference.update(f.records[i-1],sc::time(i))&&filter.predict(sc::nominal(i))&&filter.update(f.records[i-1],sc::time(i))&&copy.predict(sc::nominal(i)),"reduce prediction/update");
        check(copy.update(f.records[end-1],sc::time(end))&&copy.update(f.records[end-2],sc::time(end)),"reversed delivery buffered until chronological commit");
        const auto a=filter.posterior(sc::time(end)),b=reference.posterior(sc::time(end)),c=copy.posterior(sc::time(end));
        check(a.computed&&b.computed&&a.parts==c.parts&&a.covariance==c.covariance,"complete mixture/covariance exact across pending copy and raw arrival order");
        for(size_t i=0;i<15;++i){check(std::abs(a.mean[i]-b.mean[i])<2e-7,"zero continuous noise reduces to known-input means");
            for(size_t j=0;j<15;++j)check(std::abs(a.covariance[i][j]-b.covariance[i][j])<2e-7,"zero continuous noise reduces to known-input covariance");}
        check(filter.audit().knots.size()<=4&&filter.audit().components.size()<=96&&filter.audit().components.front().mean.size()<=46,"clones/components remain bounded");
    }const auto before=filter.posterior(sc::time(24));const auto evidence=filter.audit().log_evidence;
    check(filter.update(f.records.back(),sc::time(24))&&filter.posterior(sc::time(24)).parts==before.parts&&filter.audit().log_evidence==evidence,"duplicate cannot recondition or recount evidence");
    check(!filter.posterior(sc::time(24)+50001).computed,"unchanged raw freshness");
}
void faults(bool nonlinear=false){for(unsigned fault=0;fault<6;++fault){auto s=settings(true);s.domain_safe_nonlinear_update=nonlinear;auto prior=sc::prior();
    if(fault==0)s.declared=false;
    if(fault==1)s.initial_covariance[0][0]=NAN;
    if(fault==2)s.walk_density_covariance[1][1]=-.001;
    if(fault==3)s.initial_motion_input_cross[0][0]=1;
    if(fault==4)prior[1].id=prior[0].id;
    if(fault==5)prior[0].conditional_prior[0].gain[0]=NAN;
    cl::ContinuousInputTrajectory filter(s);check(!filter.start(sc::nominal(0),prior,true)&&!filter.posterior(sc::time(0)).computed&&!filter.start(sc::nominal(0),sc::prior(),true),"invalid joint prior cannot prune, repair covariance or reset");}
    auto s=settings(true,true);s.domain_safe_nonlinear_update=nonlinear;cl::ContinuousInputTrajectory filter(s);check(filter.start(sc::nominal(0),sc::prior(),true)&&filter.beginWindow(sc::plan(2)),"gap setup");auto k=sc::nominal(1);k.acquisition_us+=100000;
    check(!filter.predict(k)&&!filter.posterior(k.acquisition_us).computed&&!filter.start(sc::nominal(0),sc::prior(),true),"unknown gyro gap stays fenced");
}
void unobservable(bool nonlinear=false,bool cubature=false,bool additive=false,bool joint=false){auto s=settings();s.domain_safe_nonlinear_update=nonlinear;s.bounded_input_chart=nonlinear;s.cubature_measurement=cubature;s.additive_measurement=additive;s.joint_input_chart=joint;s.acceleration_density=0;s.faults.probability=0;const double alpha=.1/.18,var=.0001;
    s.initial_covariance[3][3]=var;s.initial_motion_input_cross[0][3]=-alpha*var;
    cl::SharedInputScenario prior;prior.id=1;prior.weight=1;cl::Node node;node.weight=1;node.mean[0]=.1;node.covariance[0][0]=alpha*alpha*var;prior.conditional_prior={node};
    auto k=[](unsigned i){auto v=flat(i);v.height_m=.17;v.body_gyro={};return v;};
    cl::ContinuousInputTrajectory filter(s);check(filter.start(k(0),{prior},true),"continuous scale-ambiguity joint prior");const auto f=sc::generate(12,971901,sc::Profile::Matched);
    for(unsigned i=1;i<=12;++i){if(i%2)check(filter.beginWindow(sc::plan(i+1)),"continuous ambiguity capture");auto r=f.records[i-1];r.packet.mean_rate={alpha,0};
        check(filter.predict(k(i))&&filter.update(r,sc::time(i)),"continuous ambiguity observation");
        if(i%2==0){const auto p=filter.posterior(sc::time(i));check(p.computed&&std::abs(p.covariance[10][10]-var)<1e-12&&std::abs(p.mean[10])<1e-12,
            "flow cannot collapse continuous height/velocity scale ambiguity");}}
}
void continuousHistories(bool joint=false){for(auto profile:{sc::Profile::ContinuousPrior,sc::Profile::ContinuousGaps,sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps}){
    const auto f=sc::generate(24,972017,profile);auto s=settings(true,sc::drifting(profile));s.domain_safe_nonlinear_update=s.bounded_input_chart=s.cubature_measurement=s.joint_input_chart=joint;cl::ContinuousInputTrajectory filter(s);
    check(filter.start(sc::nominal(0),sc::prior(),true),"continuous raw history prior");
    for(unsigned end=2;end<=24;end+=2){check(filter.beginWindow(sc::plan(end)),"continuous raw capture");auto copy=filter;
        for(unsigned i=end-1;i<=end;++i)check(filter.predict(sc::nominal(i))&&copy.predict(sc::nominal(i)),"continuous buffered prediction");
        check(filter.update(f.records[end-2],sc::time(end))&&filter.update(f.records[end-1],sc::time(end))&&
            copy.update(f.records[end-1],sc::time(end))&&copy.update(f.records[end-2],sc::time(end)),"continuous nonlinear chronological update");
        const auto a=filter.posterior(sc::time(end)),b=copy.posterior(sc::time(end));
        check(a.computed==b.computed&&a.parts==b.parts&&a.covariance==b.covariance&&filter.audit().log_evidence==copy.audit().log_evidence,
            "nonzero continuous uncertainty and pending copies are independent of packet order");
        check(a.computed==(!sc::delayed(profile)||end<10||end>12),"only declared raw outage withholds continuous posterior");
        check(!a.confidence_qualified&&!a.control_qualified,"continuous coverage grants no authority");
        const auto& g=filter.audit().components.front();const size_t last=11*(filter.audit().knots.size()-1);
        check(filter.audit().components.size()<=96&&g.mean.size()<=46&&test_local::relative_navigation::detail::covariancePsd(g.covariance,g.mean.size()),"continuous joint state stays bounded and PSD");
        check(g.covariance[last+4][last+4]>0&&g.covariance[last+8][last+8]>0,"yaw and height keep within-component continuous variance");
    }
    const auto before=filter.posterior(sc::time(24));check(filter.update(f.records.back(),sc::time(24))&&filter.posterior(sc::time(24)).parts==before.parts,
        "duplicate continuous raw packet cannot narrow covariance");
    check(!filter.posterior(sc::time(24)+50001).computed,"continuous estimate expires under unchanged freshness rule");
}}
void knownDomainFence(){for(auto seed:{980918u,981049u,990901u}){const unsigned steps=seed==990901?64:24;const auto f=sc::generate(steps,seed,sc::Profile::StochasticDrift);
    cl::ContinuousInputTrajectory filter(settings(true,true));check(filter.start(sc::nominal(0),sc::prior(),true),"known domain-fence history prior");bool failed=false;
    for(unsigned end=2;end<=steps&&!failed;end+=2){check(filter.beginWindow(sc::plan(end)),"known domain-fence capture");
        for(unsigned i=end-1;i<=end&&!failed;++i)failed=!(filter.predict(sc::nominal(i))&&filter.update(f.records[i-1],sc::time(i)));
        if(!failed)continue;
        const auto p=filter.posterior(sc::time(end));const auto& why=filter.predictionFailure();const auto at=unsigned((why.acquisition_us-sc::time(0))/20000);
        check(!p.computed&&p.reason=="unsafe_continuous_prediction_mean"&&why.recorded,"unsupported Gaussian mean fences complete posterior, not just a component");
        check(why.height_m<.08||std::abs(why.roll)>.3||std::abs(why.pitch)>.3||why.gyro_norm>.5,"record actual model-domain violation");
        check(std::isfinite(why.log_weight)&&why.log_weight<-100,"tiny incompatible branch is not silently pruned or rounded to zero");
        check(at<f.true_knots.size()&&f.true_knots[at].height_m>.08&&std::abs(f.true_knots[at].roll)<.3&&std::abs(f.true_knots[at].pitch)<.3&&vecNorm(f.true_knots[at].body_gyro)<.5,
            "known failure is a conditional-branch domain problem, not unsafe generated truth");
        check(!filter.start(sc::nominal(0),sc::prior(),true),"unsupported branch cannot trigger a prior reset");
    }check(failed,"known domain-fence limitation must stay visible until model is changed and requalified");
}}
void nonlinearKernel(){using Mean=std::vector<double>;using Rows=std::array<Mean,2>;
    const Mean prior{.17,.4};cl::TrajectorySquare p(2);p[0][0]=.0016;p[0][1]=p[1][0]=-.0008;p[1][1]=.0004;
    const test_local::relative_navigation::Noise noise{{{.01,0},{0,.01}}};const cl::Pair observation{10,0};
    const auto domain=[](const Mean& x){return x[0]>=.08&&x[0]<=6&&std::isfinite(x[1]);};
    const auto predict=[](const Mean& x,cl::Pair& y){y={1/x[0],0};return true;};
    const auto linear=[](const Mean& x,cl::Pair,Rows& h){h[0][0]=-1/(x[0]*x[0]);return true;};
    auto mean=prior;auto cov=p;cl::NonlinearUpdateAudit audit;
    const auto result=cl::conditionIteratedMode(prior,p,observation,noise,2,domain,predict,linear,mean,cov,audit);
    check(result.valid&&audit.backtracks>0&&audit.iterations>1,"nonlinear inverse-range update backtracks instead of crossing geometry floor");
    double lo=.08,hi=.17;for(unsigned i=0;i<100;++i){const double x=.5*(lo+hi),gradient=(x-prior[0])/p[0][0]-(1/x-observation[0])/(noise[0][0]*x*x);if(gradient<0)lo=x;else hi=x;}
    const double mode=.5*(lo+hi),variance=1/(1/p[0][0]+1/(noise[0][0]*std::pow(mode,4)));
    check(std::abs(mean[0]-mode)<1e-9&&std::abs(cov[0][0]-variance)<1e-10,"nonlinear mode/covariance agree with independent scalar derivative oracle");
    check(std::abs(mean[1]-prior[1]+.5*(mean[0]-prior[0]))<1e-12&&std::abs(cov[0][1]+.5*cov[0][0])<1e-12,"singular correlated prior retains exact null direction without jitter or rank truncation");
    const double objective=.5*(std::pow(mode-prior[0],2)/p[0][0]+std::pow(1/mode-observation[0],2)/noise[0][0]);
    const double logdet=std::log((noise[0][0]+p[0][0]/std::pow(mode,4))*noise[1][1]);
    check(std::abs(result.log_likelihood-(-std::log(2*std::acos(-1.0))-.5*logdet-objective))<1e-8,"mode evidence includes original prior displacement and nonlinear residual only once");
    auto rejected=prior;auto rejected_cov=p;const auto impossible=cl::conditionIteratedMode(prior,p,cl::Pair{20,0},noise,2,domain,predict,linear,rejected,rejected_cov,audit);
    check(!impossible.valid&&rejected==prior&&rejected_cov.values==p.values,"nonconvergent boundary approach cannot masquerade as converged clipped posterior");
    const auto affine=[](const Mean& x,cl::Pair& y){y={2*x[0]+x[1],x[0]-x[1]};return true;};
    const auto affine_h=[](const Mean&,cl::Pair,Rows& h){h={Mean{2,1},Mean{1,-1}};return true;};
    auto reference_mean=prior;auto reference_cov=p;Rows h{Mean{2,1},Mean{1,-1}};cl::Pair predicted{};affine(prior,predicted);
    const auto reference=cl::conditionGaussian(reference_mean,reference_cov,h,cl::Pair{.8-predicted[0],-.2-predicted[1]},noise,2);
    const auto affine_result=cl::conditionDomainSafe(prior,p,cl::Pair{.8,-.2},noise,2,domain,affine,affine_h,mean,cov,audit);
    check(reference.valid&&affine_result.valid&&std::abs(reference.log_likelihood-affine_result.log_likelihood)<1e-10,"affine nonlinear solver reduces to exact Gaussian evidence");
    for(size_t i=0;i<2;++i){check(std::abs(mean[i]-reference_mean[i])<1e-12,"affine mean exact");for(size_t j=0;j<2;++j)check(std::abs(cov[i][j]-reference_cov[i][j])<1e-12,"affine covariance exact");}
    check(audit.likelihood_fraction==1,"fractional likelihood consumes the full observation, not a softened substitute");
    rejected=prior;rejected_cov=p;const auto blocked=cl::conditionDomainSafe(prior,p,cl::Pair{20,0},noise,2,domain,predict,linear,rejected,rejected_cov,audit);
    check(!blocked.valid&&audit.likelihood_fraction<1&&rejected==prior&&rejected_cov.values==p.values,"incomplete progressive likelihood cannot be published or clamp a boundary mean");
    auto correlated=noise;correlated[0][1]=correlated[1][0]=.002;reference_mean=prior;reference_cov=p;
    const auto correlated_reference=cl::conditionGaussian(reference_mean,reference_cov,h,cl::Pair{.8-predicted[0],-.2-predicted[1]},correlated,2);
    const auto correlated_result=cl::conditionDomainSafe(prior,p,cl::Pair{.8,-.2},correlated,2,domain,affine,affine_h,mean,cov,audit);
    check(correlated_reference.valid&&correlated_result.valid&&std::abs(correlated_reference.log_likelihood-correlated_result.log_likelihood)<1e-10,
        "fractional likelihood normalization also holds for correlated two-axis camera noise");
}
void nonlinearReference(){using Mean=std::vector<double>;using Rows=std::array<Mean,2>;Mean m{.17,.4};cl::TrajectorySquare p(2);p[0][0]=.0016;p[0][1]=p[1][0]=-.0008;p[1][1]=.0004;
    const test_local::relative_navigation::Noise noise{{{.01,0},{0,.01}}};
    const auto domain=[](const Mean& x){return x[0]>=.08&&x[0]<=6;};const auto image=[](const Mean& x,cl::Pair& y){y={1/x[0],0};return true;};
    const auto rows=[](const Mean& x,cl::Pair,Rows& h){h[0][0]=-1/(x[0]*x[0]);return true;};
    auto mean=m;auto cov=p;cl::NonlinearUpdateAudit a;const auto result=cl::conditionDomainSafe(m,p,cl::Pair{10,0},noise,2,domain,image,rows,mean,cov,a,.125);
    check(result.valid&&a.likelihood_fraction==1,"supported inverse-range progressive update completes");
    // Independent scalar Simpson quadrature; no filter Jacobian or posterior
    // sample generates this reference. Wide-prior challenge, not a fitted gate.
    constexpr unsigned n=100000;constexpr double lo=.08,hi=.30,dx=(hi-lo)/n;double mass=0,first=0,second=0;
    for(unsigned i=0;i<=n;++i){const double x=lo+i*dx,w=(i==0||i==n?1:i%2?4:2)*std::exp(-.5*((x-.17)*(x-.17)/.0016+std::pow(1/x-10,2)/.01));mass+=w;first+=w*x;second+=w*x*x;}
    const double reference_mean=first/mass,reference_variance=second/mass-reference_mean*reference_mean;
    const double reference_log_evidence=std::log(dx*mass/3)-1.5*std::log(2*std::acos(-1.0))-.5*std::log(.0016)-std::log(.01);
    std::cout.precision(17);std::cout<<"{\"case\":\"nonlinear_wide_prior_quadrature_challenge\",\"approximate_mean\":"<<mean[0]<<",\"reference_mean\":"<<reference_mean
        <<",\"approximate_variance\":"<<cov[0][0]<<",\"reference_variance\":"<<reference_variance<<",\"approximate_log_evidence\":"<<result.log_likelihood
        <<",\"reference_log_evidence\":"<<reference_log_evidence<<",\"qualified\":false}\n";
}
void domainSafeHistories(bool joint=false){for(auto seed:{980918u,981049u,990901u}){const unsigned steps=seed==990901?64:24;const auto f=sc::generate(steps,seed,sc::Profile::StochasticDrift);
    auto s=settings(true,true);s.domain_safe_nonlinear_update=true;s.bounded_input_chart=true;s.cubature_measurement=s.joint_input_chart=joint;cl::ContinuousInputTrajectory filter(s);check(filter.start(sc::nominal(0),sc::prior(),true),"domain-safe history prior");
    for(unsigned end=2;end<=steps;end+=2){check(filter.beginWindow(sc::plan(end)),"domain-safe capture");auto copy=filter;
        for(unsigned i=end-1;i<=end;++i){const bool ok=filter.predict(sc::nominal(i))&&filter.update(f.records[i-1],sc::time(i))&&copy.predict(sc::nominal(i));
            if(!ok)std::cerr<<"nonlinear seed="<<seed<<" end="<<end<<" reason="<<filter.posterior(sc::time(end)).reason<<'\n';
            check(ok,"domain-safe nonlinear update must resolve the recorded conditional-mean failures");}
        check(copy.update(f.records[end-1],sc::time(end))&&copy.update(f.records[end-2],sc::time(end)),"nonlinear reverse receipt capture");
        const auto p=filter.posterior(sc::time(end)),q=copy.posterior(sc::time(end));check(p.computed&&!p.confidence_qualified&&!p.control_qualified,"supported nonlinear posterior remains observation only");
        check(p.parts==q.parts&&p.covariance==q.covariance&&filter.audit().log_evidence==copy.audit().log_evidence,"nonzero continuous nonlinear posterior/evidence exact across pending copies and receipt order");
        if(end>=4){check(filter.audit().components.size()==96,"all six prior/gain nodes and all sixteen recent fault histories survive");
            for(const auto& g:filter.audit().components)check(std::isfinite(g.log_weight),"tiny branch retains finite log mass, not a probability cutoff");}
    }
    check(filter.audit().nonlinear_solves>0&&!filter.predictionFailure().recorded,"all existing fault hypotheses solved without domain-fence bypass");
}}
void chartContracts(bool joint=false){const size_t n=46;std::vector<double> anchor(n);std::vector<test_local::relative_navigation::ExposureKnot> knots;
    for(unsigned i=0;i<4;++i)knots.push_back(sc::nominal(i));
    cl::InputRetraction chart(anchor,knots,{sc::nominal(4)},joint);check(chart.valid(),"bounded-input chart anchor");
    std::vector<double> zero(n),physical;cl::TrajectorySquare jacobian;
    check(chart.decode(zero,physical,&jacobian)&&physical==anchor,"zero chart increment preserves anchor exactly");
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)check(std::abs(jacobian[i][j]-(i==j?1.:0.))<1e-12,"chart tangent is identity at anchor including correlated gyro block");
    sc::Random random{979701};
    for(unsigned trial=0;trial<32;++trial){auto delta=zero;for(auto& v:delta)v=.2*random.normal();check(chart.decode(delta,physical,&jacobian),"finite nonlinear chart decode");
        for(size_t i=0;i<4;++i){const auto& k=knots[i];const size_t at=11*i;
            const Vec3 g{k.body_gyro.x-physical[at+5],k.body_gyro.y-physical[at+6],k.body_gyro.z-physical[at+7]};
            check(vecNorm(g)<=.5&&k.height_m-physical[at+8]>=.08&&k.height_m-physical[at+8]<=6&&std::abs(k.roll-physical[at+9])<=.3&&std::abs(k.pitch-physical[at+10])<=.3,
                "nonlinear coordinates keep original gyro sphere and scalar domain without clipping");}
        if(trial<4)for(size_t j=0;j<n;++j){auto lo=delta,hi=delta;lo[j]-=1e-6;hi[j]+=1e-6;std::vector<double> a,b;check(chart.decode(lo,a)&&chart.decode(hi,b),"chart derivative probes");
            for(size_t i=0;i<n;++i)check(std::abs((b[i]-a[i])/2e-6-jacobian[i][j])<1e-7,"analytic chart derivative agrees with independent central differences");}
        cl::TrajectorySquare covariance(n);for(size_t i=0;i<n;++i)covariance[i][i]=.0001;covariance[5][8]=covariance[8][5]=.00002;
        const auto transported=cl::InputRetraction::transport(covariance,jacobian);check(test_local::relative_navigation::detail::covariancePsd(transported,n),"full correlated covariance survives nonlinear coordinate transport");
        double cross=0;for(size_t a=0;a<n;++a)for(size_t b=0;b<n;++b)cross+=jacobian[5][a]*covariance[a][b]*jacobian[8][b];
        check(std::abs(transported[5][8]-cross)<1e-14,"gyro/height covariance is transported, not zeroed or added to independent camera noise");
    }
    auto invalid=zero;invalid[8]=NAN;check(!chart.decode(invalid,physical),"nonfinite tangent cannot be clamped into a valid state");
}
void chartFailureReason(){auto s=settings(true,true);s.domain_safe_nonlinear_update=s.bounded_input_chart=true;
    cl::SharedInputScenario prior;prior.id=1;prior.weight=1;cl::Node node;node.weight=1;prior.conditional_prior={node};
    const auto k=[](unsigned i){auto out=flat(i);out.height_m=.08;return out;};
    cl::ContinuousInputTrajectory filter(s);check(filter.start(k(0),{prior},true)&&filter.beginWindow(sc::plan(2)),"inclusive-domain boundary accepted before unsupported chart anchor");
    const auto fixture=sc::generate(2,979701,sc::Profile::Matched);check(filter.predict(k(1))&&filter.update(fixture.records[0],sc::time(1))&&filter.predict(k(2)),"unsupported chart capture remains buffered");
    check(!filter.update(fixture.records[1],sc::time(2))&&!filter.posterior(sc::time(2)).computed&&filter.posterior(sc::time(2)).reason=="invalid_input_chart_anchor",
        "chart-specific failure reason must survive outer update fencing");
}
void physicalCubatureFence(){auto s=settings(true,true);s.domain_safe_nonlinear_update=s.bounded_input_chart=s.cubature_measurement=s.additive_measurement=true;
    cl::ContinuousInputTrajectory filter(s);const auto f=sc::generate(64,990901,sc::Profile::StochasticDrift);check(filter.start(sc::nominal(0),sc::prior(),true),"physical cubature negative control prior");bool ok=true;unsigned last=0;
    for(unsigned end=2;end<=64&&ok;end+=2){ok=filter.beginWindow(sc::plan(end));for(unsigned i=end-1;i<=end&&ok;++i)ok=filter.predict(sc::nominal(i))&&filter.update(f.records[i-1],sc::time(i));last=end;}
    check(!ok&&!filter.posterior(sc::time(last)).computed&&filter.posterior(sc::time(last)).reason=="unsupported_physical_cubature_point",
        "unsupported physical integration point rejects all output, without point clipping/deletion or fallback");
}
}
int main(int argc,char** argv){try{if(argc==2&&(std::string(argv[1])=="--cubature-contracts"||std::string(argv[1])=="--physical-cubature-contracts"||std::string(argv[1])=="--joint-chart-contracts")){const bool joint=std::string(argv[1])=="--joint-chart-contracts";reductionAndCopy(true,true,joint);unobservable(true,true,std::string(argv[1])=="--physical-cubature-contracts",joint);if(joint){chartContracts(true);continuousHistories(true);domainSafeHistories(true);}}else{check(argc==1,"unsupported continuous contract option");physicalCubatureFence();chartFailureReason();analytic();reductionAndCopy();reductionAndCopy(true);faults();faults(true);unobservable();unobservable(true);continuousHistories();knownDomainFence();nonlinearKernel();nonlinearReference();chartContracts();domainSafeHistories();}std::cout<<"{\"case\":\"continuous_correlated_input_contracts\",\"checks\":"<<checks<<",\"qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
