#include "support/relative_navigation_covariance.hpp"
#include "support/relative_navigation_product_bounds.hpp"
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

// Restricted exact-second-moment oracle, NOT a runtime navigator. Geometry,
// yaw, gyro/lever image motion and exposure boundaries are known. Motion is
// linear integrated acceleration noise, independent of persistent gain/bias.
// Measurement: z_a=(1-g_a)*(T_a*average_velocity+d_a)-b_a+camera_noise.
// All gains for g, b and g*motion are ZERO: this does not self-calibrate them.
namespace {
namespace bounds=test_local::relative_navigation::product_bounds;
constexpr size_t n=16,joint=2*n;
using Vector=std::array<double,n>;
using Matrix=std::array<std::array<double,n>,n>;
using JointMatrix=std::array<std::array<double,joint>,joint>;
using Motion=std::array<double,4>;
using MotionMatrix=std::array<std::array<double,4>,4>;
using Pair=std::array<double,2>;
using PairMatrix=std::array<std::array<double,2>,2>;
using Projection=std::array<std::array<double,2>,2>;
using Gain=std::array<std::array<double,2>,n>;
unsigned checks=0;
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
void near(double a,double b,double tolerance,const char* why){check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tolerance,why);}
constexpr size_t product(size_t axis,size_t motion){return 8+4*axis+motion;}

enum class Model { Exact,FirstOrder,WhiteProduct,MissingProductProcess,WorldAxisGain,OmitGainOffset,EndpointVelocity };
struct Settings {
    Motion mean{0,0,.10,.04};
    MotionMatrix motion{},parameter{},lower{}; // parameter order: gain XY, bias XY.
    double acceleration_density=.12;
};
Settings settings(bool bias=true,double gain_std=.10){
    Settings s;s.motion[2][2]=s.motion[3][3]=.06*.06;
    s.lower[0][0]=gain_std;s.lower[1][0]=.25*gain_std;s.lower[1][1]=.8*gain_std;
    if(bias){s.lower[2][0]=.06*gain_std;s.lower[2][2]=.015;s.lower[3][1]=-.04*gain_std;s.lower[3][3]=.02;}
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)for(size_t k=0;k<4;++k)
        s.parameter[i][j]+=s.lower[i][k]*s.lower[j][k];
    return s;
}
struct Step {
    double dt=.02;
    Pair acceleration{},offset{};
    Projection t{};
    PairMatrix camera{{{9e-6,0},{0,9e-6}}};
    bool observe=true;
};
std::vector<Step> schedule(double dt,bool turning,bool dropout=false,bool variable=false){
    std::vector<Step> steps;double elapsed=0;
    for(unsigned i=0;elapsed<1.2-1e-12;++i){
        Step s;s.dt=std::min(1.2-elapsed,variable?std::array<double,3>{.005,.02,.01}[i%3]:dt);
        const double time=elapsed+.5*s.dt;elapsed+=s.dt;
        // Acceleration, deceleration and reversal, not a constant-velocity test.
        s.acceleration={.65*std::cos(5*time),-.45*std::sin(4*time)};
        const double yaw=turning?1.2*time+.2*std::sin(3*time):0;
        const double mount=turning?.3:0;
        const double range=turning?.18+.02*std::sin(4*time):.17;
        const double angle=yaw+mount,c=std::cos(angle),q=std::sin(angle);
        s.t={{{c/range,q/range},{q/range,-c/range}}};
        if(turning){
            const double omega=1.2+.6*std::cos(3*time),vx=omega*.015,vy=omega*.03;
            // Known lever-arm translation, then known angular image motion.
            s.offset={(std::cos(mount)*vx+std::sin(mount)*vy)/range+.04*std::cos(2*time),
                      (std::sin(mount)*vx-std::cos(mount)*vy)/range-.025*std::sin(2*time)};
        }
        if(dropout&&time>.4&&time<.6)s.observe=false;
        steps.push_back(s);
    }
    return steps;
}
Motion input(const Step& s){return {.5*s.dt*s.dt*s.acceleration[0],.5*s.dt*s.dt*s.acceleration[1],
                                  s.dt*s.acceleration[0],s.dt*s.acceleration[1]};}
MotionMatrix process(const Settings& s,double dt){
    MotionMatrix q{};const double d=s.acceleration_density*s.acceleration_density;
    for(size_t a=0;a<2;++a){q[a][a]=d*dt*dt*dt/3;q[a][a+2]=q[a+2][a]=d*dt*dt/2;q[a+2][a+2]=d*dt;}
    return q;
}
struct Result {
    Gain gain{};
    std::array<std::array<double,joint>,2> h{};
    PairMatrix innovation{};
    Matrix covariance{};
};
struct Reference {
    Settings s;Model model;Vector mean{};Matrix p{};
    Motion unconditional_mean{};MotionMatrix unconditional_covariance{};
    explicit Reference(const Settings& settings,Model kind=Model::Exact):s(settings),model(kind),
        unconditional_mean(s.mean),unconditional_covariance(s.motion){
        for(size_t i=0;i<4;++i){mean[i]=s.mean[i];for(size_t j=0;j<4;++j){p[i][j]=s.motion[i][j];p[4+i][4+j]=s.parameter[i][j];}}
        for(size_t a=0;a<2;++a)for(size_t i=0;i<4;++i){
            for(size_t b=0;b<4;++b)p[product(a,i)][4+b]=p[4+b][product(a,i)]=s.parameter[a][b]*s.mean[i];
            for(size_t b=0;b<2;++b)for(size_t j=0;j<4;++j)
                p[product(a,i)][product(b,j)]=s.parameter[a][b]*(s.mean[i]*s.mean[j]+
                    ((model==Model::FirstOrder||model==Model::WhiteProduct)?0:s.motion[i][j]));
        }
        check(test_local::relative_navigation::detail::covariancePsd(p,n),"initial product covariance PSD");
    }
    Result step(const Step& step,const Pair& observation={}){
        Matrix f{},q{};for(size_t i=0;i<n;++i)f[i][i]=1;
        const auto u=input(step);const auto motion_q=process(s,step.dt);
        f[0][2]=f[1][3]=step.dt;
        for(size_t a=0;a<2;++a){
            f[product(a,0)][product(a,2)]=f[product(a,1)][product(a,3)]=step.dt;
            for(size_t i=0;i<4;++i)f[product(a,i)][4+a]=u[i];
        }
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j){
            q[i][j]=motion_q[i][j];
            if(model!=Model::FirstOrder&&model!=Model::WhiteProduct&&model!=Model::MissingProductProcess)
                for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)
                    q[product(a,i)][product(b,j)]=s.parameter[a][b]*motion_q[i][j];
        }
        // Clone the preceding exposure endpoint. Its cross covariance with the
        // new endpoint preserves observation/process correlation, including g*w.
        Matrix fp{};for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)for(size_t k=0;k<n;++k)fp[i][j]+=f[i][k]*p[k][j];
        JointMatrix predicted{};std::array<double,joint> x{};
        for(size_t i=0;i<n;++i){
            x[i]=mean[i];for(size_t k=0;k<n;++k)x[n+i]+=f[i][k]*mean[k];if(i<4)x[n+i]+=u[i];
            for(size_t j=0;j<n;++j){predicted[i][j]=p[i][j];predicted[n+i][j]=predicted[j][n+i]=fp[i][j];}
            for(size_t j=i;j<n;++j){double value=q[i][j];for(size_t k=0;k<n;++k)value+=fp[i][k]*f[j][k];
                predicted[n+i][n+j]=predicted[n+j][n+i]=value;}
        }
        Result result;auto& h=result.h;
        for(size_t a=0;a<2;++a){
            h[a][n+6+a]=-1;h[a][n+4+a]=model==Model::OmitGainOffset?0:-step.offset[a];
            for(size_t j=0;j<2;++j){
                if(model==Model::EndpointVelocity){h[a][n+2+j]+=step.t[a][j];h[a][n+product(a,2+j)]-=step.t[a][j];}
                else {
                    const double coefficient=step.t[a][j]/step.dt;
                    h[a][n+j]+=coefficient;h[a][j]-=coefficient;
                    const size_t gain_axis=model==Model::WorldAxisGain?j:a;
                    h[a][n+product(gain_axis,j)]-=coefficient;h[a][product(gain_axis,j)]+=coefficient;
                }
            }
        }
        auto r=step.camera;
        if(model==Model::WhiteProduct){
            // Deliberately wrong control: add the missing product's SAME-TIME
            // variance to camera R, losing its persistence and process cross.
            for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j){
                const double avg=unconditional_covariance[2+i][2+j]+(i==j?s.acceleration_density*s.acceleration_density*step.dt/3:0);
                r[a][b]+=s.parameter[a][b]*step.t[a][i]*avg*step.t[b][j];
            }
        }
        std::array<std::array<double,2>,joint> ph{};
        for(size_t i=0;i<joint;++i)for(size_t a=0;a<2;++a)for(size_t j=0;j<joint;++j)ph[i][a]+=predicted[i][j]*h[a][j];
        result.innovation=r;
        for(size_t a=0;a<2;++a)for(size_t b=a;b<2;++b){double value=r[a][b];
            for(size_t j=0;j<joint;++j)value+=h[a][j]*ph[j][b];
            result.innovation[a][b]=result.innovation[b][a]=value;}
        const auto& v=result.innovation;const double det=v[0][0]*v[1][1]-v[0][1]*v[1][0];
        check(det>0&&std::isfinite(det),"positive innovation determinant");
        if(step.observe)for(size_t i=0;i<4;++i){
            result.gain[i][0]=(ph[n+i][0]*v[1][1]-ph[n+i][1]*v[1][0])/det;
            result.gain[i][1]=(ph[n+i][1]*v[0][0]-ph[n+i][0]*v[0][1])/det;
        }
        Pair residual=observation;
        for(size_t a=0;a<2;++a){residual[a]-=step.offset[a];for(size_t j=0;j<joint;++j)residual[a]-=h[a][j]*x[j];}
        std::array<std::array<double,joint>,n> transform{},ap{};
        for(size_t i=0;i<n;++i){
            mean[i]=x[n+i]+result.gain[i][0]*residual[0]+result.gain[i][1]*residual[1];
            // Full Joseph form, not a subtractive covariance downdate. Retain
            // the endpoint/process cross blocks without symmetry/PSD repair.
            transform[i][n+i]=1;
            for(size_t j=0;j<joint;++j)for(size_t a=0;a<2;++a)transform[i][j]-=result.gain[i][a]*h[a][j];
        }
        for(size_t i=0;i<n;++i)for(size_t j=0;j<joint;++j)for(size_t k=0;k<joint;++k)ap[i][j]+=transform[i][k]*predicted[k][j];
        p={};
        // Evaluate each symmetric bilinear form once; no post-hoc averaging,
        // eigenvalue clipping or diagonal jitter.
        for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){
            for(size_t k=0;k<joint;++k)p[i][j]+=ap[i][k]*transform[j][k];
            for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)p[i][j]+=result.gain[i][a]*r[a][b]*result.gain[j][b];
            p[j][i]=p[i][j];
        }
        check(test_local::relative_navigation::detail::covariancePsd(p,n),"product propagation/update covariance PSD");
        for(size_t i=4;i<n;++i)near(mean[i],0,0,"persistent nuisance means cannot be learned");
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)near(p[4+i][4+j],s.parameter[i][j],0,"parameter prior remains immutable");
        MotionMatrix next_q=motion_q;
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j){
            next_q[i][j]+=unconditional_covariance[i][j];
            if(i<2)next_q[i][j]+=step.dt*unconditional_covariance[i+2][j];
            if(j<2)next_q[i][j]+=step.dt*unconditional_covariance[i][j+2];
            if(i<2&&j<2)next_q[i][j]+=step.dt*step.dt*unconditional_covariance[i+2][j+2];
        }
        for(size_t i=0;i<2;++i)unconditional_mean[i]+=step.dt*unconditional_mean[i+2];
        for(size_t i=0;i<4;++i)unconditional_mean[i]+=u[i];
        unconditional_covariance=next_q;result.covariance=p;return result;
    }
};

// Independent dense oracle in an ORIGINAL primitive basis. Linear independent
// normal variables and products (gain primitive * motion primitive) are mutually
// orthonormal because the two primitive groups are independent. Construct true
// motion and raw readings directly, then subtract the estimator's coefficient
// weights. No recursive covariance or F/Q/Joseph calculation is used here.
struct PrimitiveOracle {
    Settings s;size_t motion_count,dimension;
    std::array<std::vector<double>,4> motion,estimate;
    std::array<std::vector<double>,4> error_coefficients;
    Motion true_mean{},estimate_mean{};
    unsigned frame=0;
    PrimitiveOracle(const Settings& settings,size_t frames):s(settings),motion_count(2+4*frames),
        dimension(4+motion_count+4*motion_count+2*frames),true_mean(s.mean),estimate_mean(s.mean){
        for(size_t i=0;i<4;++i){motion[i].resize(motion_count);estimate[i].resize(dimension);}
        // This fixture's initial position is exactly the relative origin, with
        // independent velocity uncertainty. General correlated starts are OUT.
        motion[2][0]=std::sqrt(s.motion[2][2]);motion[3][1]=std::sqrt(s.motion[3][3]);
    }
    size_t linear(size_t index)const{return 4+index;}
    size_t quadratic(size_t gain,size_t index)const{return 4+motion_count+gain*motion_count+index;}
    std::array<std::vector<double>,n> truth()const{
        std::array<std::vector<double>,n> rows;for(auto& row:rows)row.resize(dimension);
        for(size_t i=0;i<4;++i){
            for(size_t k=0;k<motion_count;++k)rows[i][linear(k)]=motion[i][k];
            for(size_t k=0;k<4;++k)rows[4+i][k]=s.lower[i][k];
        }
        for(size_t a=0;a<2;++a)for(size_t i=0;i<4;++i)for(size_t g=0;g<4;++g){
            rows[product(a,i)][g]=s.lower[a][g]*true_mean[i];
            for(size_t k=0;k<motion_count;++k)rows[product(a,i)][quadratic(g,k)]=s.lower[a][g]*motion[i][k];
        }
        return rows;
    }
    Matrix step(const Step& step,const Result& result,bool require_unbiased){
        const auto previous=truth();const Motion old_mean=true_mean;
        const double sigma=s.acceleration_density*std::sqrt(step.dt);const auto u=input(step);
        for(size_t a=0;a<2;++a){
            true_mean[a]+=step.dt*true_mean[a+2];estimate_mean[a]+=step.dt*estimate_mean[a+2];
            for(size_t k=0;k<motion_count;++k)motion[a][k]+=step.dt*motion[a+2][k];
            for(size_t k=0;k<dimension;++k)estimate[a][k]+=step.dt*estimate[a+2][k];
            const size_t w=2+4*frame+2*a;
            motion[a][w]+=.5*step.dt*sigma;motion[a][w+1]+=step.dt*sigma/std::sqrt(12.0);motion[a+2][w]+=sigma;
        }
        for(size_t i=0;i<4;++i){true_mean[i]+=u[i];estimate_mean[i]+=u[i];}
        const auto current=truth();
        std::array<std::vector<double>,2> reading;for(auto& row:reading)row.resize(dimension);
        Pair reading_mean=step.offset;
        for(size_t a=0;a<2;++a){
            reading[a][4+5*motion_count+2*frame+a]=std::sqrt(step.camera[a][a]);
            for(size_t k=0;k<dimension;++k){reading[a][k]-=current[6+a][k]+step.offset[a]*current[4+a][k];
                for(size_t j=0;j<2;++j)reading[a][k]+=step.t[a][j]/step.dt*(
                    current[j][k]-previous[j][k]-current[product(a,j)][k]+previous[product(a,j)][k]);}
            for(size_t j=0;j<2;++j)reading_mean[a]+=step.t[a][j]*(true_mean[j]-old_mean[j])/step.dt;
        }
        // Predicted reading comes from the estimator's motion before/after the
        // interval; all nuisance estimates are zero by construction.
        std::array<std::vector<double>,2> residual=reading;Pair residual_mean{};
        for(size_t a=0;a<2;++a){
            residual_mean[a]=reading_mean[a]-step.offset[a];
            for(size_t j=0;j<2;++j){
                const double avg_mean=estimate_mean[j+2]-.5*u[j+2];
                // Estimated pre-step position coefficients are available by
                // undoing deterministic prediction (no process noise estimated).
                residual_mean[a]-=step.t[a][j]*avg_mean;
                for(size_t k=0;k<dimension;++k)residual[a][k]-=step.t[a][j]*estimate[j+2][k];
            }
        }
        // For deliberately wrong endpoint/world-frame models use its H on the
        // estimate. Only endpoint changes the predicted nominal velocity here.
        for(size_t a=0;a<2;++a)if(result.h[a][n+2]!=0||result.h[a][n+3]!=0){
            residual_mean[a]=reading_mean[a]-step.offset[a];
            for(size_t j=0;j<2;++j)residual_mean[a]-=step.t[a][j]*estimate_mean[j+2];
        }
        for(size_t i=0;i<4;++i){
            for(size_t a=0;a<2;++a){estimate_mean[i]+=result.gain[i][a]*residual_mean[a];
                for(size_t k=0;k<dimension;++k)estimate[i][k]+=result.gain[i][a]*residual[a][k];}
        }
        std::array<std::vector<double>,n> error=current;Vector mean_error{};
        for(size_t i=0;i<4;++i){
            if(require_unbiased)near(estimate_mean[i],true_mean[i],1e-10,"exact model has zero ensemble mean error");
            mean_error[i]=true_mean[i]-estimate_mean[i];
            for(size_t k=0;k<dimension;++k)error[i][k]-=estimate[i][k];}
        Matrix p{};for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){p[i][j]=mean_error[i]*mean_error[j];
            for(size_t k=0;k<dimension;++k)p[i][j]+=error[i][k]*error[j][k];}
        for(size_t i=0;i<4;++i)error_coefficients[i]=std::move(error[i]);
        ++frame;return p;
    }
    bounds::Marginal marginal(size_t axis)const{
        const auto& e=error_coefficients.at(axis);check(e.size()==dimension,"completed primitive error coefficients required");
        bounds::Marginal out;out.c={e[0],e[1]};out.v0=e[2]*e[2]+e[3]*e[3];
        for(size_t k=0;k<motion_count;++k){out.v0+=e[linear(k)]*e[linear(k)];
            for(size_t a=0;a<2;++a){out.cross[a]+=e[quadratic(a,k)]*e[linear(k)];
                for(size_t b=0;b<2;++b)out.gram[a][b]+=e[quadratic(a,k)]*e[quadratic(b,k)];}
            for(size_t a=2;a<4;++a)near(e[quadratic(a,k)],0,0,"only two independent gain primitives supported");
        }
        for(size_t k=4+5*motion_count;k<dimension;++k)out.v0+=e[k]*e[k];
        check(out.valid(),"compressed conditional-Gaussian marginal valid");
        // Independent squared-factor check, rather than the compressed
        // v0+2*cross*z+z'gram*z expression used by the bound implementation.
        for(const Pair& z:{Pair{0,0},Pair{1.2,-.7},Pair{-2,1.5}}){
            double variance=e[2]*e[2]+e[3]*e[3];
            for(size_t k=0;k<motion_count;++k){const double v=e[linear(k)]+z[0]*e[quadratic(0,k)]+z[1]*e[quadratic(1,k)];variance+=v*v;}
            for(size_t k=4+5*motion_count;k<dimension;++k)variance+=e[k]*e[k];
            near(static_cast<double>(bounds::conditionalVariance(out,z[0],z[1])),variance,1e-12,"conditional variance vs original squared factors");
        }
        return out;
    }
};

MotionMatrix inverse(MotionMatrix a){
    MotionMatrix b{};for(size_t i=0;i<4;++i)b[i][i]=1;
    for(size_t k=0;k<4;++k){
        size_t pivot=k;for(size_t i=k+1;i<4;++i)if(std::abs(a[i][k])>std::abs(a[pivot][k]))pivot=i;
        check(std::abs(a[pivot][k])>1e-18,"motion covariance invertible");std::swap(a[k],a[pivot]);std::swap(b[k],b[pivot]);
        const double d=a[k][k];for(size_t j=0;j<4;++j){a[k][j]/=d;b[k][j]/=d;}
        for(size_t i=0;i<4;++i)if(i!=k){const double f=a[i][k];for(size_t j=0;j<4;++j){a[i][j]-=f*a[k][j];b[i][j]-=f*b[k][j];}}
    }
    return b;
}
MotionMatrix motionBlock(const Matrix& p){MotionMatrix out{};for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)out[i][j]=p[i][j];return out;}
double quadratic(const Motion& x,const MotionMatrix& p){double v=0;for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)v+=x[i]*p[i][j]*x[j];return v;}
using Quadrature=std::vector<std::pair<long double,long double>>;
Quadrature quadrature(unsigned count){
    Quadrature rule;constexpr long double extent=8;
    const long double pi=std::acos(-1.L);
    auto polynomial=[&](long double x){long double p=1,previous=0;
        for(unsigned k=1;k<=count;++k){const long double next=((2*k-1)*x*p-(k-1)*previous)/k;previous=p;p=next;}
        return std::pair<long double,long double>{p,count*(x*p-previous)/(x*x-1)};};
    for(unsigned i=0;i<count;++i){long double x=std::cos(pi*(i+.75L)/(count+.5L));
        for(unsigned iteration=0;iteration<40;++iteration){const auto [p,d]=polynomial(x);const long double step=p/d;x-=step;
            if(std::abs(step)<5e-19L)break;
            check(iteration<39,"independent Legendre roots converge");}
        const auto [p,d]=polynomial(x);(void)p;
        const long double z=extent*x,weight=2*extent/((1-x*x)*d*d)*std::exp(-z*z/2)/std::sqrt(2*pi);
        rule.push_back({z,weight});
    }
    return rule;
}
// Numerical integration is an independent diagnostic, NOT the certificate.
// The certificate is the cell supremum + analytic exterior mass, above.
long double integrated(const bounds::Marginal& m,const Quadrature& rule,long double argument,int sign,bool mgf=false){
    long double sum=0;
    for(const auto& [x,wx]:rule)for(const auto& [y,wy]:rule){
        const long double mean=m.c[0]*x+m.c[1]*y;
        const long double variance=m.v0+2*(m.cross[0]*x+m.cross[1]*y)+m.gram[0][0]*x*x+2*m.gram[0][1]*x*y+m.gram[1][1]*y*y;
        check(variance>=0,"conditional quadrature variance nonnegative");
        const long double value=mgf?std::exp(sign*argument*mean+argument*argument*variance/2):
            (variance==0?(sign*mean>argument?1:0):.5L*std::erfc((argument-sign*mean)/std::sqrt(2*variance)));
        sum+=wx*wy*value;
    }
    return sum;
}
struct BoundAudit {double mgf_error=0,quadrature_tail_change=0,minimum_envelope_margin=1,refinement_width_ratio=0;};
BoundAudit probabilityAudit(){
    BoundAudit audit;const auto coarse_rule=quadrature(96),fine_rule=quadrature(160);
    bounds::Marginal gaussian;gaussian.v0=.7;gaussian.c={.2,-.1};
    bounds::Marginal product;product.gram[0][0]=1;
    bounds::Marginal mixed;mixed.v0=1;mixed.c={.7,-.2};mixed.cross={.2,.1};mixed.gram={{{.4,.05},{.05,.25}}};
    for(const auto& m:{gaussian,product,mixed}){
        check(m.valid(),"analytic probability test model valid");const auto b=bounds::interval(m);
        check(b.valid,"non-Gaussian probability interval valid");
        for(int sign:{-1,1}){
            const double radius=sign==1?b.upper:-b.lower;
            const long double first=integrated(m,coarse_rule,radius,sign),second=integrated(m,fine_rule,radius,sign);
            audit.quadrature_tail_change=std::max(audit.quadrature_tail_change,static_cast<double>(std::abs(second-first)));
            const double certificate=sign==1?b.upper_tail:b.lower_tail;
            audit.minimum_envelope_margin=std::min(audit.minimum_envelope_margin,certificate-static_cast<double>(second));
            check(second<=certificate+1e-9,"independent mixture tail stays below conservative envelope");
            const auto cher=bounds::chernoff(m,.05/8,sign);
            check(cher.valid,"Chernoff bound valid");
            check(bounds::logMgf(m,sign*cher.t)-cher.t*cher.radius<=std::log(.05L/8)+1e-12L,"independent analytic MGF tail certificate");
            for(long double factor:{.2L,.45L}){const long double t=factor/std::sqrt(m.variance());
                const long double numeric=integrated(m,fine_rule,t,sign,true),analytic=std::exp(bounds::logMgf(m,sign*t));
                audit.mgf_error=std::max(audit.mgf_error,static_cast<double>(std::abs(numeric-analytic)));
                near(static_cast<double>(numeric),static_cast<double>(analytic),2e-10,"analytic MGF vs independent conditional integral");}
        }
    }
    check(audit.quadrature_tail_change<1e-7,"independent probability integration converges");
    near(static_cast<double>(bounds::logMgf(product,.5)),static_cast<double>(-.5L*std::log(.75L)),1e-14,"product-of-two-normals analytic MGF");
    check(!std::isfinite(bounds::logMgf(product,1)),"MGF finite-domain boundary rejected");
    // Gaussian limit uses its actual normal tail, not a product approximation.
    const auto normal=bounds::interval(gaussian);near(normal.upper/std::sqrt(.75),2.49770547441237,1e-10,"Bonferroni Gaussian limit");
    // A normal-marginal threshold does not cover a product-normal tail budget.
    check(integrated(product,fine_rule,2.49770547441237L,1)>.05/8,"wrong Gaussian marginal tail rejected");
    auto flipped=mixed;for(auto& c:flipped.c)c=-c;
    const auto original=bounds::interval(mixed),reverse=bounds::interval(flipped);
    near(original.upper,-reverse.lower,1e-10,"asymmetric tail signs preserved");
    auto scaled=mixed;scaled.v0*=9;for(auto& c:scaled.c)c*=3;for(auto& c:scaled.cross)c*=9;
    for(auto& row:scaled.gram)for(auto& g:row)g*=9;
    const auto scale=bounds::interval(scaled);near(scale.upper,3*original.upper,1e-10,"probability bounds preserve units");
    const auto rough=bounds::interval(mixed,.05,4,32),fine=bounds::interval(mixed,.05,4,128);
    check(fine.valid&&rough.valid&&fine.upper<=original.upper&&original.upper<=rough.upper,"nested envelope refinement never widens an upper bound");
    audit.refinement_width_ratio=(fine.upper-fine.lower)/(rough.upper-rough.lower);
    bounds::Marginal zero;const auto exact=bounds::interval(zero);check(exact.valid&&exact.lower==0&&exact.upper==0,"deterministic zero error bound");
    bounds::Marginal tiny;tiny.c[0]=1e-200;const auto tiny_bound=bounds::interval(tiny);
    check(tiny_bound.valid&&tiny_bound.upper>0,"underflow in double variance cannot produce false certainty");
    near(tiny_bound.upper/1e-200,2.49770547441237,1e-10,"small model preserves probability/units in extended precision");
    tiny.c[0]=1e-320;check(!bounds::interval(tiny).valid,"unrepresentable certificate exponent fails closed");
    for(double risk:{0.,1.,-1.,std::numeric_limits<double>::quiet_NaN()})check(!bounds::interval(mixed,risk).valid,"invalid risk fails closed");
    check(!bounds::interval(mixed,.05,0).valid&&!bounds::interval(mixed,.05,4097).valid,"invalid family size fails closed");
    check(!bounds::interval(mixed,.05,4,7).valid&&!bounds::interval(mixed,.05,4,257).valid,"unbounded/invalid cell allocation rejected");
    check(!bounds::interval(mixed,1e-18).valid,"gain exterior mass cannot be hidden below requested risk");
    auto invalid=mixed;invalid.gram[0][1]+=.01;check(!bounds::interval(invalid).valid,"asymmetric primitive Gram rejected");
    invalid=mixed;invalid.v0=1e-20;check(!bounds::interval(invalid).valid,"tiny invalid joint covariance cannot exploit absolute PSD tolerance");
    invalid=mixed;invalid.c[0]=std::numeric_limits<double>::infinity();check(!bounds::interval(invalid).valid,"nonfinite conditional mean rejected");
    // Reusing a pointwise 5% budget six times is not a 5% trajectory budget.
    check(6*4*(original.lower_tail+original.upper_tail)>.05,"reusing actual pointwise tail certificates overspends the trajectory risk budget");return audit;
}
struct Audit {double worst{},expected_nees{};};
Audit audit(const Settings& s,const std::vector<Step>& steps,Model model=Model::Exact){
    Reference filter(s,model);PrimitiveOracle oracle(s,steps.size());Audit out;Matrix actual{};
    for(const auto& step:steps){const auto result=filter.step(step);actual=oracle.step(step,result,model==Model::Exact);
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)out.worst=std::max(out.worst,std::abs(actual[i][j]-filter.p[i][j]));}
    const auto precision=inverse(motionBlock(filter.p));
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)out.expected_nees+=precision[i][j]*actual[j][i];
    if(model==Model::Exact){check(out.worst<1e-10,"changing-motion primitive-basis covariance mismatch");near(out.expected_nees,4,1e-7,"exact unconditional expected NEES");}
    return out;
}
struct ProbabilityScore {
    std::array<bounds::Interval,4> intervals{};
    double coverage=0,coverage_se=0,certified_union_risk=0;
};
struct Checkpoint {
    size_t frame=0;double time=0;std::array<bounds::Interval,4> intervals{};
};
struct FamilyScore {std::vector<Checkpoint> checkpoints;double coverage=0,coverage_se=0,certified_union_risk=0;};
struct Score {double nees{},se{},coverage{},coverage_se{},covariance_z{},position_rmse{};ProbabilityScore probability;FamilyScore family;};
void meanAudit(const Settings& s,const std::vector<Step>& steps){
    Reference reference(s);Motion independent=s.mean;
    for(size_t frame=0;frame<steps.size();++frame){const auto& step=steps[frame];const auto u=input(step);
        const Pair reading{.4+.1*std::sin(frame*.7),-.2+.05*std::cos(frame*.4)};
        Pair prediction=step.offset;
        for(size_t a=0;a<2;++a)for(size_t j=0;j<2;++j)prediction[a]+=step.t[a][j]*(independent[j+2]+.5*u[j+2]);
        const auto result=reference.step(step,reading);
        for(size_t i=0;i<2;++i)independent[i]+=step.dt*independent[i+2];
        for(size_t i=0;i<4;++i){independent[i]+=u[i];
            for(size_t a=0;a<2;++a)independent[i]+=result.gain[i][a]*(reading[a]-prediction[a]);
            near(reference.mean[i],independent[i],1e-10,"finite-exposure mean vs independent velocity calculation");}
    }
}
Score ensemble(const Settings& s,const std::vector<Step>& steps,unsigned seeds){
    Reference planning(s);PrimitiveOracle oracle(s,steps.size());std::vector<Result> gains;
    Score score;double elapsed=0;
    constexpr unsigned looks=6;
    for(size_t frame=0;frame<steps.size();++frame){const auto& step=steps[frame];
        gains.push_back(planning.step(step));oracle.step(step,gains.back(),true);elapsed+=step.dt;
        const size_t look=score.family.checkpoints.size()+1;
        if(look<=looks&&frame==(look*steps.size()+looks-1)/looks-1){
            Checkpoint checkpoint;checkpoint.frame=frame;checkpoint.time=elapsed;
            for(size_t axis=0;axis<4;++axis){auto& b=checkpoint.intervals[axis];b=bounds::interval(oracle.marginal(axis),.05,4*looks);
                check(b.valid,"finite space-time family bound available");score.family.certified_union_risk+=b.lower_tail+b.upper_tail;}
            score.family.checkpoints.push_back(checkpoint);
        }
    }
    check(score.family.checkpoints.size()==looks&&score.family.certified_union_risk<=.05,"one risk budget over coordinates AND preselected times");
    const auto precision=inverse(motionBlock(planning.p));double square=0,position_square=0;
    for(size_t axis=0;axis<4;++axis){const auto m=oracle.marginal(axis);near(m.variance(),planning.p[axis][axis],1e-10,"marginal variance vs exact reference");
        auto& interval=score.probability.intervals[axis];interval=bounds::interval(m);
        check(interval.valid&&interval.lower_tail<=.05/8&&interval.upper_tail<=.05/8,"both tails have model-based certificates");
        score.probability.certified_union_risk+=interval.lower_tail+interval.upper_tail;
    }
    check(score.probability.certified_union_risk<=.05,"joint union bound does not assume coordinate independence");
    Motion sum{};MotionMatrix outer{},outer_square{};
    for(unsigned seed=0;seed<seeds;++seed){
        std::mt19937 random(431000+seed);std::normal_distribution<double> normal(0,1);
        Motion parameter{},primitive{};for(auto& v:primitive)v=normal(random);
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)parameter[i]+=s.lower[i][j]*primitive[j];
        Motion truth=s.mean,estimate=s.mean;bool inside_family=true;size_t next_look=0;
        truth[2]+=std::sqrt(s.motion[2][2])*normal(random);truth[3]+=std::sqrt(s.motion[3][3])*normal(random);
        for(size_t index=0;index<steps.size();++index){const auto& step=steps[index];const auto u=input(step);const auto before=truth;
            const double sigma=s.acceleration_density*std::sqrt(step.dt);
            for(size_t a=0;a<2;++a){const double w=normal(random),bridge=normal(random);
                truth[a]+=step.dt*truth[a+2]+u[a]+sigma*step.dt*(.5*w+bridge/std::sqrt(12.0));truth[a+2]+=u[a+2]+sigma*w;}
            Pair prediction=step.offset,observation{};
            for(size_t a=0;a<2;++a){double ideal=step.offset[a];for(size_t j=0;j<2;++j){
                    ideal+=step.t[a][j]*(truth[j]-before[j])/step.dt;
                    prediction[a]+=step.t[a][j]*(estimate[j+2]+.5*u[j+2]);}
                observation[a]=(1-parameter[a])*ideal-parameter[2+a]+std::sqrt(step.camera[a][a])*normal(random);}
            for(size_t i=0;i<2;++i)estimate[i]+=step.dt*estimate[i+2];
            for(size_t i=0;i<4;++i){estimate[i]+=u[i];for(size_t a=0;a<2;++a)estimate[i]+=gains[index].gain[i][a]*(observation[a]-prediction[a]);}
            if(next_look<score.family.checkpoints.size()&&index==score.family.checkpoints[next_look].frame){
                const auto& look=score.family.checkpoints[next_look++];
                for(size_t i=0;i<4;++i){const double error=truth[i]-estimate[i];inside_family=inside_family&&error>=look.intervals[i].lower&&error<=look.intervals[i].upper;}
            }
        }
        check(next_look==looks,"every preselected time checked without reseeding or selecting trials");
        score.family.coverage+=inside_family?1:0;
        Motion error{};for(size_t i=0;i<4;++i){error[i]=truth[i]-estimate[i];sum[i]+=error[i];}
        bool inside=true;for(size_t i=0;i<4;++i){const auto& b=score.probability.intervals[i];inside=inside&&error[i]>=b.lower&&error[i]<=b.upper;}
        score.probability.coverage+=inside?1:0;
        const double value=quadratic(error,precision);score.nees+=value;square+=value*value;score.coverage+=value<=9.48772903678?1:0;
        position_square+=error[0]*error[0]+error[1]*error[1];
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j){const double v=error[i]*error[j];outer[i][j]+=v;outer_square[i][j]+=v*v;}
    }
    score.nees/=seeds;score.se=std::sqrt((square/seeds-score.nees*score.nees)/(seeds-1));
    score.coverage/=seeds;score.coverage_se=std::sqrt(score.coverage*(1-score.coverage)/seeds);score.position_rmse=std::sqrt(position_square/seeds);
    score.probability.coverage/=seeds;
    score.probability.coverage_se=std::sqrt(score.probability.coverage*(1-score.probability.coverage)/seeds);
    check(score.probability.coverage>=.95-3*std::sqrt(.95*.05/seeds),"independent trials do not contradict >=95% model bound");
    score.family.coverage/=seeds;score.family.coverage_se=std::sqrt(score.family.coverage*(1-score.family.coverage)/seeds);
    check(score.family.coverage>=.95-3*std::sqrt(.95*.05/seeds),"joint time-family coverage vs independent trials");
    check(std::abs(score.nees-4)<4*score.se,"changing-motion all-trial mean NEES vs empirical non-Gaussian SE");
    for(size_t i=0;i<4;++i){check(std::abs(sum[i]/seeds)<5*std::sqrt(planning.p[i][i]/seeds),"ensemble unbiased within 5SE");
        for(size_t j=0;j<4;++j){const double mean=outer[i][j]/seeds,se=std::sqrt((outer_square[i][j]/seeds-mean*mean)/(seeds-1));
            score.covariance_z=std::max(score.covariance_z,std::abs(mean-planning.p[i][j])/se);}}
    check(score.covariance_z<5,"all motion covariance elements vs independent-trial empirical SE");return score;
}
void print(const char* name,const Score& s){std::cout<<",\""<<name<<"\":{\"mean_nees_4d\":"<<s.nees<<",\"nees_empirical_se\":"<<s.se
    <<",\"nominal_95_ellipse_coverage\":"<<s.coverage<<",\"coverage_empirical_se\":"<<s.coverage_se
    <<",\"maximum_covariance_element_z\":"<<s.covariance_z<<",\"position_rmse_m\":"<<s.position_rmse
    <<",\"non_gaussian_joint_bound\":{\"claimed_coverage_minimum\":0.95,\"observed_coverage\":"<<s.probability.coverage
    <<",\"coverage_empirical_se\":"<<s.probability.coverage_se<<",\"certified_union_risk\":"<<s.probability.certified_union_risk<<",\"intervals\":[";
    for(size_t i=0;i<4;++i){if(i)std::cout<<',';const auto& b=s.probability.intervals[i];
        std::cout<<"{\"lower\":"<<b.lower<<",\"upper\":"<<b.upper<<",\"lower_tail_bound\":"<<b.lower_tail
            <<",\"upper_tail_bound\":"<<b.upper_tail<<",\"chernoff_lower_radius\":"<<b.chernoff_lower
            <<",\"chernoff_upper_radius\":"<<b.chernoff_upper<<'}';}
    std::cout<<"]},\"preselected_time_family\":{\"claimed_coverage_minimum\":0.95,\"observed_coverage\":"<<s.family.coverage
        <<",\"coverage_empirical_se\":"<<s.family.coverage_se<<",\"certified_union_risk\":"<<s.family.certified_union_risk
        <<",\"coordinate_count\":4,\"look_count\":6,\"per_tail_risk\":"<<.05/48<<",\"times_s\":[";
    for(size_t i=0;i<s.family.checkpoints.size();++i){if(i)std::cout<<',';std::cout<<s.family.checkpoints[i].time;}
    std::cout<<"],\"intervals_by_time\":[";
    for(size_t i=0;i<s.family.checkpoints.size();++i){if(i)std::cout<<',';std::cout<<'[';
        for(size_t j=0;j<4;++j){if(j)std::cout<<',';const auto& b=s.family.checkpoints[i].intervals[j];std::cout<<'['<<b.lower<<','<<b.upper<<']';}
        std::cout<<']';}
    std::cout<<"],\"arbitrary_or_continuous_time_coverage\":false}}";}
}
int main(){try{
    const auto probability=probabilityAudit();
    double worst=0;for(double dt:{.005,.01,.02})for(bool turning:{false,true}){
        // A short dense oracle at each cadence, including missing measurements.
        auto steps=schedule(dt,turning);steps.resize(24);
        for(size_t i=8;i<=12;++i)steps[i].observe=false;
        worst=std::max(worst,audit(settings(),steps).worst);
    }
    const auto varied=schedule(.02,true,true,true);
    worst=std::max(worst,audit(settings(),varied).worst);
    meanAudit(settings(),varied);
    const auto steps=schedule(.02,true,true);const auto s=settings(false);
    const auto full=audit(s,steps),first=audit(s,steps,Model::FirstOrder),white=audit(s,steps,Model::WhiteProduct);
    worst=std::max(worst,full.worst);
    check(first.expected_nees>1.2*full.expected_nees,"dropping changing-motion products must fail independent oracle");
    check(white.expected_nees>1.2*full.expected_nees,"whitening products must fail independent oracle");
    const auto missing_process=audit(s,steps,Model::MissingProductProcess);
    const auto wrong_frame=audit(s,steps,Model::WorldAxisGain),wrong_offset=audit(s,steps,Model::OmitGainOffset);
    const auto endpoint=audit(s,steps,Model::EndpointVelocity);
    // Mapping defects are diagnosed by covariance disagreement, not necessarily
    // overconfidence: a wrong map can also be conservative in some directions.
    check(wrong_frame.worst>1e-7,"sensor-axis gain must rotate with both world components");
    check(wrong_offset.worst>1e-7,"gain must also multiply known lever/gyro image motion");
    check(missing_process.worst>1e-7,"gain times new acceleration noise must propagate, not freeze at initialization");
    check(endpoint.worst>1e-7,"an exposure average is not its endpoint velocity");
    constexpr unsigned seeds=4096;
    const auto changing=ensemble(settings(false),schedule(.02,false),seeds);
    const auto turning=ensemble(settings(false),schedule(.02,true),seeds);
    const auto mixed=ensemble(settings(),schedule(.02,true),seeds);
    const auto dropout=ensemble(settings(),steps,seeds);
    const auto variable=ensemble(settings(),varied,seeds);
    const auto bias_only=ensemble(settings(true,0),schedule(.02,true),seeds);
    check(std::abs(bias_only.coverage-.95)<3*std::sqrt(.95*.05/seeds),"zero-gain linear Gaussian coverage control");
    check(changing.coverage<.95-3*std::sqrt(.95*.05/seeds),"exact product covariance must not be mistaken for Gaussian confidence");
    std::cout<<std::setprecision(12)<<"{\"status\":\"passed\",\"scope\":\"test_local_exact_changing_motion_product_moments\",\"checks\":"<<checks
        <<",\"seeds_per_case\":"<<seeds<<",\"dense_primitive_oracle_max_error\":"<<worst
        <<",\"expected_nees_4d\":{\"exact\":"<<full.expected_nees<<",\"wrong_first_order\":"<<first.expected_nees
        <<",\"wrong_white_product\":"<<white.expected_nees<<",\"wrong_world_axis_gain\":"<<wrong_frame.expected_nees
        <<",\"wrong_omitted_gain_offset\":"<<wrong_offset.expected_nees<<",\"wrong_missing_product_process\":"<<missing_process.expected_nees
        <<",\"wrong_endpoint_velocity\":"<<endpoint.expected_nees<<'}'
        <<",\"negative_control_max_covariance_errors\":{\"first_order\":"<<first.worst<<",\"white_product\":"<<white.worst
        <<",\"missing_product_process\":"<<missing_process.worst<<",\"world_axis_gain\":"<<wrong_frame.worst
        <<",\"omitted_gain_offset\":"<<wrong_offset.worst<<",\"endpoint_velocity\":"<<endpoint.worst<<'}'
        <<",\"conditional_gaussian_confidence_qualified\":false,\"uncertain_geometry_qualified\":false,\"guarded_uncertainty_qualified\":false"
        <<",\"confidence_candidate_decision\":\"reject_gaussian_ellipse_for_gain_products\""
        <<",\"declared_model_unconditional_rectangle_bound\":true,\"posterior_confidence_qualified\":false"
        <<",\"probability_audit\":{\"analytic_mgf_integral_max_error\":"<<probability.mgf_error
        <<",\"quadrature_tail_refinement_max_change\":"<<probability.quadrature_tail_change
        <<",\"minimum_cell_envelope_margin\":"<<probability.minimum_envelope_margin
        <<",\"fine_to_coarse_interval_width_ratio\":"<<probability.refinement_width_ratio<<'}'
        <<",\"exposure_filter_integrated\":false,\"shadow_integrated\":false,\"control_qualified\":false";
    print("changing_velocity_gain_only",changing);print("turning_known_geometry_gain_only",turning);
    print("turning_correlated_bias_gain",mixed);print("same_error_across_dropout",dropout);
    print("variable_timestep",variable);print("zero_gain_bias_only_gaussian_control",bias_only);std::cout<<"}\n";
}catch(const std::exception& error){std::cerr<<error.what()<<" after "<<checks<<" checks\n";return 1;}}
