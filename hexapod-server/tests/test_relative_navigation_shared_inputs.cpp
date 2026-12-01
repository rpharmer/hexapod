#include "support/relative_navigation_shared_inputs.hpp"
#include <iostream>

namespace {
using namespace test_local::relative_navigation;unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
struct Fixture {SharedInputBatch batch;size_t latent{10};std::vector<double> loading,white;};
Fixture fixture(unsigned count=4){Fixture f;f.batch.joint_input_model_declared=true;f.batch.epoch=1;f.batch.calibration_revision=7;
    const size_t n=9*count;f.loading.resize(n*f.latent);f.white.resize(n);f.batch.covariance=SharedSquare(n);
    for(unsigned i=0;i<count;++i){SharedCapture c;c.flow_stream=2;c.gyro_stream=1;c.flow_sequence=c.gyro_sequence=i+1;c.end_us=1020000+20000*i;c.propagation_s=.02;
        c.input.mount.configured=c.input.acquisition_interval_qualified=c.input.constant_motion_over_interval=true;c.input.mount.position_m={.03,-.015,.01};
        c.input.value={.55+.01*i,.13-.003*i,.02,.03,.12,.17+.001*i,.03,-.04,.01};f.batch.captures.push_back(c);
        const size_t a=9*i;auto set=[&](size_t input,size_t latent,double value){f.loading[(a+input)*f.latent+latent]=value;};
        set(4,0,.01);set(5,1,.008);set(6,2,.006);set(7,3,.006);set(0,4,.003);set(1,5,.003);
        set(0,6,.025*c.input.value[0]);set(1,7,.025*c.input.value[1]);set(3,8,.003);set(6,8,.002);set(1,8,-.001);
        set(5,9,.004);set(0,9,-.02*c.input.value[0]);
        for(size_t k=0;k<9;++k)f.white[a+k]=k<2?.001:(k==5?.001:.0005);
    }
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){double value=i==j?f.white[i]*f.white[i]:0;
        for(size_t k=0;k<f.latent;++k)value+=f.loading[i*f.latent+k]*f.loading[j*f.latent+k];
        f.batch.covariance[i][j]=value;}return f;
}
std::vector<double> nonlinear(const SharedInputBatch& batch){std::vector<double> result;double yaw=0;
    for(const auto& c:batch.captures){SensorProjection p;std::string why;check(projectSensor(c.input,p,why),"nonlinear perturbation remains inside projection envelope");
        yaw+=c.propagation_s*p.yaw_rate;result.insert(result.end(),{p.level_body_velocity[0],p.level_body_velocity[1],yaw});}return result;
}
void primitiveOracle(){for(unsigned count:{1u,4u,8u}){const auto f=fixture(count);SharedInputProjection p;check(projectSharedInputs(f.batch,p),"full shared-input projection");
    const size_t n=9*count,m=3*count;std::vector<double> b(m*f.latent);
    for(size_t i=0;i<m;++i)for(size_t k=0;k<f.latent;++k)for(size_t a=0;a<n;++a)b[i*f.latent+k]+=p.jacobian[i*n+a]*f.loading[a*f.latent+k];
    for(size_t i=0;i<m;++i)for(size_t j=0;j<m;++j){double expected=0;for(size_t k=0;k<f.latent;++k)expected+=b[i*f.latent+k]*b[j*f.latent+k];
        for(size_t a=0;a<n;++a)expected+=p.jacobian[i*n+a]*p.jacobian[j*n+a]*f.white[a]*f.white[a];
        check(std::abs(expected-p.covariance[i][j])<1e-13,"joint covariance equals independent primitive-noise construction including yaw reuse");}
    check(!p.control_qualified&&!p.confidence_qualified&&std::abs(p.covariance[0][m-1])>1e-10,"gyro/attitude reuse creates flow/propagation cross covariance, not control confidence");
}}
void temporalAndCorrelation(){auto f=fixture();const size_t n=f.batch.covariance.n;
    for(auto& c:f.batch.captures){c.input.value={.7,.2,0,0,0,.17,0,0,0};}
    f.batch.covariance=SharedSquare(n);for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)f.batch.covariance[9*i+5][9*j+5]=.0001;
    SharedInputProjection common,independent;check(projectSharedInputs(f.batch,common),"persistent common height covariance supported");
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)if(i!=j)f.batch.covariance[i][j]=0;
    check(projectSharedInputs(f.batch,independent),"independent-redraw negative control");double a=0,b=0;
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j){a+=common.covariance[3*i][3*j]/16;b+=independent.covariance[3*i][3*j]/16;}
    check(std::abs(a/b-4)<1e-8,"persistent height error cannot disappear by averaging four exposures");
    auto single=fixture(1);single.batch.covariance=SharedSquare(9);SensorProjection projection;std::string reason;check(projectSensor(single.batch.captures[0].input,projection,reason),"correlated cancellation setup");
    const double height=.01,flow=-.5*projection.velocity_jacobian[0][5]*height/projection.velocity_jacobian[0][0];
    single.batch.covariance[5][5]=height*height;single.batch.covariance[0][0]=flow*flow;single.batch.covariance[0][5]=single.batch.covariance[5][0]=flow*height;
    check(projectSharedInputs(single.batch,common),"cross-sensor common primitive");single.batch.covariance[0][5]=single.batch.covariance[5][0]=0;
    check(projectSharedInputs(single.batch,independent)&&common.covariance[0][0]<.3*independent.covariance[0][0],"shared covariance can cancel error; arbitrary independent noise inflation is not equivalent");
}
void nonlinearConvergence(){const auto f=fixture();SharedInputProjection p;check(projectSharedInputs(f.batch,p),"linearization reference");
    const size_t n=f.batch.covariance.n,m=p.mean.size(),primitives=n+f.latent;double previous=0;
    for(double scale:{.2,.1}){std::vector<std::vector<double>> samples;std::vector<double> mean(m);
        for(size_t axis=0;axis<primitives;++axis)for(double sign:{-1.,1.}){auto batch=f.batch;const double weight=sign*scale*std::sqrt(double(primitives));
            for(size_t a=0;a<n;++a){const double loading=axis<f.latent?f.loading[a*f.latent+axis]:(axis-f.latent==a?f.white[a]:0);
                batch.captures[a/9].input.value[a%9]+=weight*loading;}
            auto result=nonlinear(batch);for(size_t i=0;i<m;++i)mean[i]+=result[i]/(2*primitives);samples.push_back(std::move(result));}
        double error=0,reference=0;
        for(size_t i=0;i<m;++i)for(size_t j=0;j<m;++j){double covariance=0;for(const auto& sample:samples)covariance+=(sample[i]-mean[i])*(sample[j]-mean[j])/samples.size();
            error=std::max(error,std::abs(covariance-scale*scale*p.covariance[i][j]));reference=std::max(reference,scale*scale*std::abs(p.covariance[i][j]));}
        check(error/reference<.002,"small-error nonlinear covariance approaches first-order joint oracle");
        if(previous)check(error<previous*.35,"halving input perturbations reduces absolute covariance linearization error");
        previous=error;
    }
}
void invalid(){const auto original=fixture();for(unsigned fault=0;fault<10;++fault){auto batch=original.batch;
    if(fault==0)batch.joint_input_model_declared=false;
    if(fault==1)batch.covariance.n--;
    if(fault==2)batch.covariance.values.pop_back();
    if(fault==3)batch.covariance[0][0]=NAN;
    if(fault==4)batch.covariance[0][1]+=.1;
    if(fault==5){batch.covariance[0][1]=batch.covariance[1][0]=1;}
    if(fault==6)batch.captures[1].gyro_sequence=batch.captures[0].gyro_sequence;
    if(fault==7)batch.captures[1].flow_stream++;
    if(fault==8)batch.captures[1].propagation_s=.03;
    if(fault==9)batch.captures[0].input.value[5]=-.2;
    SharedInputProjection out;out.computed=true;out.mean={123};check(!projectSharedInputs(batch,out)&&!out.computed&&out.mean.empty(),"invalid covariance/source/time/geometry clears stale projection");}
}
}
int main(){try{primitiveOracle();temporalAndCorrelation();nonlinearConvergence();invalid();
    std::cout<<"{\"case\":\"shared_input_uncertainty_oracle\",\"checks\":"<<checks<<",\"maximum_captures\":8,\"first_order_only\":true,\"qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
