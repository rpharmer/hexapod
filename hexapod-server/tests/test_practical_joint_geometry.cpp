#include "support/practical_joint_estimator.hpp"
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace j = practical_local::joint;
namespace {
unsigned checks{};
void check(bool ok, const char* why) { ++checks; if (!ok) throw std::runtime_error(why); }
void near(double a, double b, double tolerance, const char* why) {
    check(std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tolerance, why);
}
using V = j::Vector;
V cross(V a, V b) { return {a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]}; }
double dot(V a, V b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
// Independent quaternion rotation, rather than the implementation's Euler chain.
V rotate(V v, double r, double p, double y) {
    const double cr=std::cos(r/2),sr=std::sin(r/2),cp=std::cos(p/2),sp=std::sin(p/2),cy=std::cos(y/2),sy=std::sin(y/2);
    const double w=cr*cp*cy+sr*sp*sy;
    const V q{sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy};
    const auto a=cross(q,v),b=cross(q,a);
    for(size_t i=0;i<3;++i)v[i]+=2*(w*a[i]+b[i]);
    return v;
}
V inverseRotate(V v,double r,double p,double y) {
    // Orthogonal matrix columns obtained through the independent quaternion.
    return {dot(rotate({1,0,0},r,p,y),v),dot(rotate({0,1,0},r,p,y),v),dot(rotate({0,0,1},r,p,y),v)};
}
j::Bundle fixture(bool changing=false, V velocity={.08,-.04,.03}) {
    j::Bundle b;
    b.sequence=1;b.exposure_end_us=2000000;b.segment_count=changing?8:1;
    b.mean[j::Roll]=.12;b.mean[j::Pitch]=-.1;b.mean[j::Yaw]=.4;
    b.mean[j::GyroX]=.05;b.mean[j::GyroY]=-.08;b.mean[j::GyroZ]=.15;
    b.mean[j::VerticalVelocity]=velocity[2];b.mean[j::ScaleX]=b.mean[j::ScaleY]=1;
    b.mean[j::SonarX]=-.02;b.mean[j::SonarY]=.01;b.mean[j::SonarZ]=.09;
    b.mean[j::CameraX]=.04;b.mean[j::CameraY]=-.03;b.mean[j::CameraZ]=.08;
    b.sonar_axis={.04,0,-std::sqrt(1-.04*.04)};
    b.camera_x=rotate({1,0,0},.02,.03,.3);b.camera_y=rotate({0,-1,0},.02,.03,.3);
    const V beam=cross(b.camera_x,b.camera_y);
    const V sonar_position{b.mean[j::SonarX],b.mean[j::SonarY],b.mean[j::SonarZ]};
    const V camera_position{b.mean[j::CameraX],b.mean[j::CameraY],b.mean[j::CameraZ]};
    double flow_x=0,flow_y=0;
    for(size_t k=0;k<b.segment_count;++k) {
        auto& s=b.segments[k];s.duration_us=changing?5000:10000;
        const double t=changing?(double(k)+.5)*.005:0;
        const double h=changing?.16+.015*std::sin(4*3.141592653589793*t):.16;
        const double r=b.mean[j::Roll]+.05*t,p=b.mean[j::Pitch]-.08*t,y=b.mean[j::Yaw]+.15*t;
        s.offset[1]=r-b.mean[j::Roll];s.offset[2]=p-b.mean[j::Pitch];s.offset[3]=y-b.mean[j::Yaw];
        const double vz=changing?.015*4*3.141592653589793*std::cos(4*3.141592653589793*t):velocity[2];
        s.offset[7]=vz-b.mean[j::VerticalVelocity];
        const double range=(-h-rotate(sonar_position,r,p,y)[2])/rotate(b.sonar_axis,r,p,y)[2];
        if(k==0)b.mean[j::Range]=range;
        s.offset[0]=range-b.mean[j::Range];
        const double depth=(-h-rotate(camera_position,r,p,y)[2])/rotate(beam,r,p,y)[2];
        const V omega{b.mean[j::GyroX],b.mean[j::GyroY],b.mean[j::GyroZ]};
        const auto translated=inverseRotate({velocity[0],velocity[1],vz},r,p,y);
        const auto lever=cross(omega,camera_position),spin=cross(omega,beam);
        // Stationary world feature: negative normalized image velocity is the
        // simulator's declared native flow convention.
        V point_velocity{};
        for(size_t i=0;i<3;++i)point_velocity[i]=-translated[i]-lever[i]-depth*spin[i];
        flow_x+=-dot(point_velocity,b.camera_x)/depth/double(b.segment_count);
        flow_y+=-dot(point_velocity,b.camera_y)/depth/double(b.segment_count);
    }
    b.mean[j::FlowX]=flow_x;b.mean[j::FlowY]=flow_y;
    const j::InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
    for(size_t i=0;i<j::kInputs;++i)b.covariance[i][i]=sd[i]*sd[i];
    b.covariance[j::Range][j::GyroY]=b.covariance[j::GyroY][j::Range]=.3*sd[j::Range]*sd[j::GyroY];
    b.covariance[j::Roll][j::FlowX]=b.covariance[j::FlowX][j::Roll]=-.2*sd[j::Roll]*sd[j::FlowX];
    return b;
}

void geometry() {
    for(bool changing:{false,true}) {
        const auto b=fixture(changing);
        const auto expected=j::project(b);
        check(expected.valid,"nominal joint projection rejected");
        double h=0;
        for(size_t k=0;k<b.segment_count;++k) {
            const double t=changing?(double(k)+.5)*.005:0;
            h+=(changing?.16+.015*std::sin(4*3.141592653589793*t):.16)/double(b.segment_count);
        }
        near(expected.mean[0],h,1e-13,"clearance confused with world elevation or mount height");
        near(expected.mean[1],.08,1e-13,"world X velocity geometry");
        near(expected.mean[2],-.04,1e-13,"world Y velocity geometry");
        check(expected.time_us==b.exposure_end_us-expected.exposure_us/2,"exposure average relabelled as endpoint");
        check(std::abs(expected.covariance[0][1])+std::abs(expected.covariance[0][2])>1e-7,"shared height/velocity cross terms lost");
        std::array<j::InputVector,3> finite{};
        for(size_t k=0;k<j::kInputs;++k) {
            auto plus=b,minus=b;
            constexpr double epsilon=1e-6;
            plus.mean[k]+=epsilon;minus.mean[k]-=epsilon;
            const auto a=j::project(plus),c=j::project(minus);
            check(a.valid&&c.valid,"derivative control left domain");
            for(size_t i=0;i<3;++i) {
                finite[i][k]=(a.mean[i]-c.mean[i])/(2*epsilon);
                near(finite[i][k],expected.jacobian[i][k],2e-8,"automatic derivative differs from independent perturbation");
            }
        }
        for(size_t i=0;i<3;++i)for(size_t l=0;l<3;++l) {
            double covariance=0;
            for(size_t a=0;a<j::kInputs;++a)for(size_t c=0;c<j::kInputs;++c)
                covariance+=finite[i][a]*b.covariance[a][c]*finite[l][c];
            near(covariance,expected.covariance[i][l],1e-11,"joint covariance differs from independent Jacobian");
        }
        if(changing) {
            auto endpoint=b;endpoint.segment_count=1;endpoint.segments[0]=b.segments[b.segment_count-1];
            const auto wrong=j::project(endpoint);
            check(wrong.valid,"endpoint negative control invalid");
            check(std::hypot(wrong.mean[1]-.08,wrong.mean[2]+.04)>1e-4,"endpoint negative control did not expose finite exposure error");
        }
    }
    const auto spin=j::project(fixture(false,{0,0,0}));
    check(spin.valid,"pure rotation rejected");near(spin.mean[1],0,1e-13,"rotation invented translation");near(spin.mean[2],0,1e-13,"lever invented translation");
    auto bad=fixture();bad.covariance[0][0]=-1;
    check(!j::project(bad).valid,"negative input variance accepted");
    bad=fixture();bad.covariance[0][1]=1;bad.covariance[1][0]=1;
    check(!j::project(bad).valid,"indefinite covariance accepted");
    bad=fixture();bad.mean[j::Range]=std::numeric_limits<double>::quiet_NaN();
    check(!j::project(bad).valid,"NaN input accepted");
    bad=fixture();bad.sonar_axis={0,0,1};check(!j::project(bad).valid,"upward beam accepted");
    bad=fixture();bad.segment_count=17;check(!j::project(bad).valid,"unbounded exposure accepted");
    bad=fixture();bad.segments[0].duration_us=40001;check(!j::project(bad).valid,"overlong exposure accepted");
}

void intersection() {
    const auto original=j::project(fixture());
    auto mean=original.mean;auto covariance=original.covariance;
    for(unsigned i=0;i<1000;++i) {
        check(j::intersect(mean,covariance,original.mean,original.covariance,mean,covariance),"CI duplicate control rejected");
        for(size_t a=0;a<3;++a) {
            near(mean[a],original.mean[a],1e-11,"identical evidence changed mean");
            for(size_t b=0;b<3;++b)near(covariance[a][b],original.covariance[a][b],1e-13,"identical evidence collapsed uncertainty");
        }
    }
    for(double rho:{-1.,-.5,0.,.5,1.}) {
        j::Covariance a{},b{},result{};V out{};
        for(size_t i=0;i<3;++i) {a[i][i]=.001*(i+1);b[i][i]=.002*(i+1);}
        check(j::intersect({0,0,0},a,{0,0,0},b,out,result),"correlation control rejected");
        for(size_t i=0;i<3;++i) {
            const double wa=.5*result[i][i]/a[i][i],wb=.5*result[i][i]/b[i][i];
            const double true_variance=wa*wa*a[i][i]+wb*wb*b[i][i]+2*wa*wb*rho*std::sqrt(a[i][i]*b[i][i]);
            check(result[i][i]+1e-14>=true_variance,"CI underbounded known correlation");
        }
    }
    j::Covariance bad=original.covariance;bad[0][0]=-1;
    const auto before=mean;const auto before_cov=covariance;
    check(!j::intersect(mean,covariance,mean,bad,mean,covariance),"invalid CI covariance accepted");
    check(mean==before&&covariance==before_cov,"CI failed transaction partially committed");
}

void localHistoryUncertainty() {
    auto b=fixture(true);
    const auto base=j::project(b);
    check(base.valid,"local history base invalid");
    for(size_t k=0;k<b.segment_count;++k)for(size_t i=0;i<8;++i)
        b.segments[k].covariance[i][i]=1e-6;
    b.independent_segment_errors=true;const auto independent=j::project(b);
    b.independent_segment_errors=false;const auto conservative=j::project(b);
    check(independent.valid&&conservative.valid,"local history covariance rejected");
    for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k)
        near(conservative.covariance[i][k]-base.covariance[i][k],
             double(b.segment_count)*(independent.covariance[i][k]-base.covariance[i][k]),1e-14,
             "unknown-correlation Cauchy bound incorrect");
    for(size_t segment:{size_t(0),b.segment_count-1})for(size_t coordinate=0;coordinate<8;++coordinate) {
        auto plus=b,minus=b;
        plus.segments[segment].offset[coordinate]+=1e-6;minus.segments[segment].offset[coordinate]-=1e-6;
        const auto a=j::project(plus),c=j::project(minus);
        check(a.valid&&c.valid,"local derivative control rejected");
        for(size_t i=0;i<3;++i)near((a.mean[i]-c.mean[i])/(2e-6),base.segment_jacobian[i][segment][coordinate],2e-8,"local derivative mismatch");
    }
    for(unsigned pattern=0;pattern<16;++pattern) {
        std::array<std::array<double,8>,3> sum{};
        for(size_t k=0;k<b.segment_count;++k)for(size_t i=0;i<3;++i)for(size_t a=0;a<8;++a)
            sum[i][a]+=((pattern>>(k%4))&1?1:-1)*base.segment_jacobian[i][k][a]*.001;
        j::Covariance difference{};
        for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k) {
            difference[i][k]=conservative.covariance[i][k]-base.covariance[i][k];
            for(size_t a=0;a<8;++a)difference[i][k]-=sum[i][a]*sum[k][a];
        }
        check(test_local::relative_navigation::detail::covariancePsd(difference,3),"unknown correlation underbounds a signed common error");
    }
    b.segments[0].covariance[0][0]=-1;
    check(!j::project(b).valid,"invalid local covariance accepted");
}

void streaming() {
    auto b=fixture();
    b.exposure_end_us=1000000;b.sequence=1;
    j::Estimator chronological;
    j::Estimate reference;
    for(uint64_t i=0;i<6;++i) {
        b.sequence=i+1;b.exposure_end_us=1000000+i*2000;
        b.mean[j::FlowX]+=.003;
        reference=chronological.update(b,1011000,b.exposure_end_us-10000);
        check(reference.replay_count<=16,"joint replay exceeded budget");
    }
    std::array<uint64_t,5> order{1,2,3,4,5};
    do {
        j::Estimator permuted;
        auto first=fixture();first.sequence=1;first.exposure_end_us=1000000;first.mean[j::FlowX]+=.003;
        permuted.update(first,1011000,990000);
        j::Estimate final;
        for(auto i:order) {
            auto sample=fixture();sample.sequence=i+1;sample.exposure_end_us=1000000+i*2000;sample.mean[j::FlowX]+=.003*double(i+1);
            final=permuted.update(sample,1011000,sample.exposure_end_us-10000);
        }
        check(final.available,"joint order permutation became unavailable");
        for(size_t i=0;i<3;++i) {
            near(final.mean[i],reference.mean[i],1e-12,"joint delivery order changed mean");
            for(size_t k=0;k<3;++k)near(final.covariance[i][k],reference.covariance[i][k],1e-13,"joint delivery order changed covariance");
        }
    } while(std::next_permutation(order.begin(),order.end()));

    j::Estimator bounded;
    j::Estimate state;
    for(uint64_t i=0;i<1000;++i) {
        auto sample=fixture();sample.sequence=i+1;sample.exposure_end_us=2000000+i*1000;
        state=bounded.update(sample,sample.exposure_end_us+1000,sample.exposure_end_us-10000);
        check(state.retained<=16&&state.replay_count<=16,"joint session history grew");
        if(i>2)check(state.available&&!state.control_authority&&!state.uncertainty_qualified,"joint observation authority or availability");
    }
    const auto stale=bounded.snapshot(state.estimate_time_us+100000);
    check(!stale.available,"snapshot renewed old sensor evidence");
    auto invalid=fixture();invalid.sequence=1001;invalid.exposure_end_us=3001000;invalid.mean[j::Range]=std::numeric_limits<double>::quiet_NaN();
    check(!bounded.update(invalid,3002000,2991000).available,"invalid geometry remained available");
    for(uint64_t i=0;i<3;++i) {
        auto sample=fixture();sample.sequence=1002+i;sample.exposure_end_us=3003000+i*2000;
        const auto recovered=bounded.update(sample,sample.exposure_end_us+1000,sample.exposure_end_us-10000);
        check(recovered.available==(i==2),"joint recovery skipped three samples");
    }
    auto epoch=fixture();epoch.sequence=1;epoch.epoch=1;epoch.exposure_end_us=3020000;
    check(!bounded.update(epoch,3021000,3010000).available,"new epoch retained old confidence");
    epoch.epoch=0;epoch.exposure_end_us=3022000;
    check(!bounded.update(epoch,3023000,3012000).available,"retired epoch accepted");
}

double lowerBound(unsigned covered) {
    constexpr double n=200,z=1.6448536269514722;
    const double p=double(covered)/n;
    return (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);
}
void coverage() {
    const auto clean=fixture();
    j::InputCovariance lower{};
    for(size_t i=0;i<j::kInputs;++i)for(size_t k=0;k<=i;++k) {
        double value=clean.covariance[i][k];
        for(size_t a=0;a<k;++a)value-=lower[i][a]*lower[k][a];
        lower[i][k]=i==k?std::sqrt(value):value/lower[k][k];
        check(std::isfinite(lower[i][k]),"test input covariance not positive definite");
    }
    for(unsigned regime=0;regime<3;++regime) {
        unsigned height_covered=0,velocity_covered=0,available=0,total=0;
        double height_squared=0,velocity_squared=0;
        std::vector<double> height_errors,velocity_errors;
        for(unsigned trial=0;trial<200;++trial) {
            std::mt19937_64 rng(427819008ULL+regime*10000+trial);
            std::normal_distribution<double> normal;
            j::InputVector persistent{};
            for(double& value:persistent)value=normal(rng);
            j::Estimator estimator;
            j::Estimate out;
            for(uint64_t k=0;k<120;++k) {
                auto sample=clean;
                sample.sequence=k+1;sample.exposure_end_us=1000000+k*20000;
                j::InputVector independent{},latent{};
                for(double& value:independent)value=normal(rng);
                for(size_t i=0;i<j::kInputs;++i)
                    latent[i]=regime==0?independent[i]:regime==1?(persistent[i]+independent[i])/std::sqrt(2.):persistent[i];
                for(size_t i=0;i<j::kInputs;++i)for(size_t a=0;a<=i;++a)sample.mean[i]+=lower[i][a]*latent[a];
                out=estimator.update(sample,sample.exposure_end_us+1000,sample.exposure_end_us-10000);
                if(k>=3) {++total;if(out.available)++available;}
            }
            const double eh=out.mean[0]-.16,ex=out.mean[1]-.08,ey=out.mean[2]+.04;
            height_squared+=eh*eh;velocity_squared+=ex*ex+ey*ey;
            height_errors.push_back(std::abs(eh));velocity_errors.push_back(std::hypot(ex,ey));
            if(out.available&&std::abs(eh)<=1.959963984540054*std::sqrt(out.covariance[0][0]))++height_covered;
            const double a=out.covariance[1][1],c=out.covariance[1][2],d=out.covariance[2][2],det=a*d-c*c;
            if(out.available&&det>0&&(d*ex*ex-2*c*ex*ey+a*ey*ey)/det<=5.991464547107979)++velocity_covered;
        }
        std::sort(height_errors.begin(),height_errors.end());std::sort(velocity_errors.begin(),velocity_errors.end());
        const double hrmse=std::sqrt(height_squared/200),vrmse=std::sqrt(velocity_squared/200);
        const double hlower=lowerBound(height_covered),vlower=lowerBound(velocity_covered);
        std::cout<<"{\"role\":\"joint_ci_development\",\"temporal_regime\":"<<regime
                 <<",\"height_rmse_m\":"<<hrmse<<",\"height_p95_m\":"<<height_errors[189]
                 <<",\"velocity_rmse_m_s\":"<<vrmse<<",\"velocity_p95_m_s\":"<<velocity_errors[189]
                 <<",\"height_coverage_lower\":"<<hlower<<",\"velocity_coverage_lower\":"<<vlower
                 <<",\"availability\":"<<double(available)/total<<",\"software_admission_passed\":false}\n";
        check(hrmse<=.01&&height_errors[189]<=.02,"joint height accuracy failed");
        check(vrmse<=.03&&velocity_errors[189]<=.06,"joint velocity accuracy failed");
        check(hlower>=.9&&vlower>=.9&&double(available)/total>=.95,"joint uncertainty/availability failed");
    }
}
} // namespace
int main() {
    try {
        geometry();intersection();localHistoryUncertainty();streaming();coverage();
        std::cout<<"{\"test_contracts_passed\":true,\"software_admission_passed\":false,\"control_authority\":false,\"checks\":"<<checks<<"}\n";
        return 0;
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
