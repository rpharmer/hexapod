#pragma once
// Independent development forward model. Standard library only: no estimator,
// interval kernel, simulator dynamics or historical qualification generator.
// Recorded poses/twists DEFINE a new C2 interpolated trajectory, not unrecorded
// intersample truth. In particular a step-averaged simulated IMU is not reused
// as an instantaneous measurement. This model has no physical admission.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace native_gait_forward {
using V=std::array<double,3>;
using Q=std::array<double,4>; // scalar first, world-from-body
using M=std::array<V,3>;
inline void require(bool b,const char* message){if(!b)throw std::invalid_argument(message);}
template<size_t N> inline std::array<double,N> add(std::array<double,N> a,const std::array<double,N>& b){for(size_t i=0;i<N;++i)a[i]+=b[i];return a;}
template<size_t N> inline std::array<double,N> scale(std::array<double,N> a,double k){for(auto& x:a)x*=k;return a;}
template<size_t N> inline double dot(const std::array<double,N>& a,const std::array<double,N>& b){double x=0;for(size_t i=0;i<N;++i)x+=a[i]*b[i];return x;}
inline V cross(V a,V b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline Q conjugate(Q q){return {q[0],-q[1],-q[2],-q[3]};}
inline Q product(Q a,Q b){return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};}
inline Q axis(V a,double angle){const double s=std::sin(angle/2);return {std::cos(angle/2),a[0]*s,a[1]*s,a[2]*s};}
inline Q fromRpy(V a){return product(product(axis({0,0,1},a[2]),axis({0,1,0},a[1])),axis({1,0,0},a[0]));}
inline M matrix(Q q){return {{{1-2*(q[2]*q[2]+q[3]*q[3]),2*(q[1]*q[2]-q[0]*q[3]),2*(q[1]*q[3]+q[0]*q[2])},
    {2*(q[1]*q[2]+q[0]*q[3]),1-2*(q[1]*q[1]+q[3]*q[3]),2*(q[2]*q[3]-q[0]*q[1])},
    {2*(q[1]*q[3]-q[0]*q[2]),2*(q[2]*q[3]+q[0]*q[1]),1-2*(q[1]*q[1]+q[2]*q[2])}}};}
inline V rotate(M r,V x,bool transpose=false){V y{};for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)y[i]+=(transpose?r[j][i]:r[i][j])*x[j];return y;}
struct Knot {uint64_t time_us{},sequence{};V position{},velocity{},omega{},acceleration{},alpha{};Q quaternion{1,0,0,0};};
struct State {V position{},velocity{},acceleration{},omega{},alpha{};Q quaternion{};};
struct Geometry {
    V imu_origin{.04,-.025,.04},sonar_origin{.02,-.01,.015},camera_origin{.035,.01,.04};
    Q body_from_imu{1,0,0,0},body_from_sonar{1,0,0,0},body_from_camera{0,1,0,0};
    double gravity{9.80665},range_bias{.005},raw_to_integral{.001};
};
struct MotionEnvelope {double planar_component_acceleration{},force_rate{},gyro_rate{},attitude_rate{},range_rate{},min_height{1e9},max_height{-1e9};};
class Trajectory {
    template<size_t N> static std::array<std::array<double,N>,6> coefficients(
        const std::array<double,N>& p0,const std::array<double,N>& v0,const std::array<double,N>& a0,
        const std::array<double,N>& p1,const std::array<double,N>& v1,const std::array<double,N>& a1,double dt){
        std::array<std::array<double,N>,6> c{};for(size_t k=0;k<N;++k){c[0][k]=p0[k];c[1][k]=dt*v0[k];c[2][k]=.5*dt*dt*a0[k];
            const double d=p1[k]-c[0][k]-c[1][k]-c[2][k],v=dt*v1[k]-c[1][k]-2*c[2][k],a=dt*dt*a1[k]-2*c[2][k];
            c[3][k]=10*d-4*v+.5*a;c[4][k]=-15*d+7*v-a;c[5][k]=6*d-3*v+.5*a;}return c;
    }
    template<size_t N> static std::array<std::array<double,N>,3> evaluate(const std::array<std::array<double,N>,6>& c,double u,double dt){
        std::array<std::array<double,N>,3> x{};for(size_t k=0;k<N;++k){
            x[0][k]=c[0][k]+u*(c[1][k]+u*(c[2][k]+u*(c[3][k]+u*(c[4][k]+u*c[5][k]))));
            x[1][k]=(c[1][k]+u*(2*c[2][k]+u*(3*c[3][k]+u*(4*c[4][k]+u*5*c[5][k]))))/dt;
            x[2][k]=(2*c[2][k]+u*(6*c[3][k]+u*(12*c[4][k]+u*20*c[5][k])))/(dt*dt);}return x;
    }
    static double choose(unsigned n,unsigned k){double v=1;for(unsigned j=1;j<=k;++j)v=v*double(n+1-j)/j;return v;}
    template<size_t N> static std::vector<std::array<double,N>> bezier(const std::array<std::array<double,N>,6>& power){
        std::vector<std::array<double,N>> b(6);for(unsigned j=0;j<6;++j)for(unsigned k=0;k<=j;++k)b[j]=add(b[j],scale(power[k],choose(j,k)/choose(5,k)));return b;
    }
    template<size_t N> static std::vector<std::array<double,N>> derivative(const std::vector<std::array<double,N>>& b,double dt){
        std::vector<std::array<double,N>> d(b.size()-1);for(size_t k=0;k<d.size();++k)d[k]=scale(add(b[k+1],scale(b[k],-1)),double(d.size())/dt);return d;
    }
    template<size_t N> static double normBound(const std::vector<std::array<double,N>>& b){double r=0;for(const auto& v:b)r=std::max(r,std::sqrt(dot(v,v)));return r;}
public:
    explicit Trajectory(std::vector<Knot> knots):knots_(std::move(knots)){
        require(knots_.size()>=2,"at least two trajectory knots required");
        for(size_t i=0;i<knots_.size();++i){auto& k=knots_[i];
            require(k.time_us&&k.sequence&&std::abs(dot(k.quaternion,k.quaternion)-1)<1e-10,"bad trajectory identity/quaternion");
            for(const auto v:{k.position,k.velocity,k.omega})for(double x:v)require(std::isfinite(x),"nonfinite trajectory vector");
            for(double x:k.quaternion)require(std::isfinite(x),"nonfinite trajectory quaternion");
            if(i){require(k.time_us>knots_[i-1].time_us&&k.sequence>knots_[i-1].sequence,"trajectory identity not increasing");
                if(dot(k.quaternion,knots_[i-1].quaternion)<0)k.quaternion=scale(k.quaternion,-1);}
        }
        // Derivative estimates define interpolation endpoint conditions, not
        // extra sensor observations. C2 prevents artificial acceleration/force
        // jumps that a cubic position/quaternion interpolation would create.
        for(size_t i=0;i<knots_.size();++i){const auto l=i?i-1:i,r=i+1<knots_.size()?i+1:i;
            const double dt=double(knots_[r].time_us-knots_[l].time_us)*1e-6;
            knots_[i].acceleration=scale(add(knots_[r].velocity,scale(knots_[l].velocity,-1)),1/dt);
            knots_[i].alpha=scale(add(knots_[r].omega,scale(knots_[l].omega,-1)),1/dt);}
    }
    const std::vector<Knot>& knots()const{return knots_;}
    // E12 read-only export of the SAME coefficient/evaluation path as at().
    // The independent auditor, not this accessor, supplies arithmetic bounds.
    auto positionPowerForAudit(size_t j)const{
        require(j>0&&j<knots_.size(),"invalid position audit segment");
        const auto& a=knots_[j-1];const auto& b=knots_[j];
        return coefficients(a.position,a.velocity,a.acceleration,b.position,b.velocity,b.acceleration,
            double(b.time_us-a.time_us)*1e-6);
    }
    auto positionEvaluationForAudit(size_t j,double u)const{
        require(std::isfinite(u)&&u>=0&&u<=1,"invalid audit parameter");
        const auto c=positionPowerForAudit(j);
        return evaluate(c,u,double(knots_[j].time_us-knots_[j-1].time_us)*1e-6);
    }
    auto orientationPowerForAudit(size_t j)const{
        require(j>0&&j<knots_.size(),"invalid orientation audit segment");
        const auto& a=knots_[j-1];const auto& b=knots_[j];
        const auto qa=scale(product(a.quaternion,{0,a.omega[0],a.omega[1],a.omega[2]}),.5);
        const auto qb=scale(product(b.quaternion,{0,b.omega[0],b.omega[1],b.omega[2]}),.5);
        const auto qaa=scale(add(product(qa,{0,a.omega[0],a.omega[1],a.omega[2]}),
            product(a.quaternion,{0,a.alpha[0],a.alpha[1],a.alpha[2]})),.5);
        const auto qbb=scale(add(product(qb,{0,b.omega[0],b.omega[1],b.omega[2]}),
            product(b.quaternion,{0,b.alpha[0],b.alpha[1],b.alpha[2]})),.5);
        return coefficients(a.quaternion,qa,qaa,b.quaternion,qb,qbb,
            double(b.time_us-a.time_us)*1e-6);
    }
    double start()const{return double(knots_.front().time_us)*1e-6;}
    double end()const{return double(knots_.back().time_us)*1e-6;}
    State at(double time)const{
        require(std::isfinite(time)&&time>=start()-1e-12&&time<=end()+1e-12,"no trajectory extrapolation");
        auto next=std::upper_bound(knots_.begin(),knots_.end(),time,[](double t,const Knot& k){return t<double(k.time_us)*1e-6;});
        const size_t j=next==knots_.end()?knots_.size()-1:std::max<size_t>(1,size_t(next-knots_.begin()));
        const auto& a=knots_[j-1];const auto& b=knots_[j];const double dt=double(b.time_us-a.time_us)*1e-6;
        const double u=std::clamp((time-double(a.time_us)*1e-6)/dt,0.,1.);
        State s;const auto position=evaluate(coefficients(a.position,a.velocity,a.acceleration,b.position,b.velocity,b.acceleration,dt),u,dt);
        s.position=position[0];s.velocity=position[1];s.acceleration=position[2];
        const auto qa=scale(product(a.quaternion,{0,a.omega[0],a.omega[1],a.omega[2]}),.5);
        const auto qb=scale(product(b.quaternion,{0,b.omega[0],b.omega[1],b.omega[2]}),.5);
        const auto qaa=scale(add(product(qa,{0,a.omega[0],a.omega[1],a.omega[2]}),product(a.quaternion,{0,a.alpha[0],a.alpha[1],a.alpha[2]})),.5);
        const auto qbb=scale(add(product(qb,{0,b.omega[0],b.omega[1],b.omega[2]}),product(b.quaternion,{0,b.alpha[0],b.alpha[1],b.alpha[2]})),.5);
        const auto orientation=evaluate(coefficients(a.quaternion,qa,qaa,b.quaternion,qb,qbb,dt),u,dt);
        const auto q=orientation[0],qd=orientation[1],qdd=orientation[2];
        const double n=std::sqrt(dot(q,q));require(n>.5,"quaternion interpolant singular");
        const double nd=dot(q,qd)/n,ndd=(dot(qd,qd)+dot(q,qdd)-nd*nd)/n;
        const auto normal_d=add(scale(qd,1/n),scale(q,-nd/(n*n)));
        const auto normal_dd=add(add(scale(qdd,1/n),scale(qd,-2*nd/(n*n))),scale(q,2*nd*nd/(n*n*n)-ndd/(n*n)));
        s.quaternion=scale(q,1/n);const auto w=scale(product(conjugate(s.quaternion),normal_d),2);
        const auto alpha=scale(add(product(conjugate(normal_d),normal_d),product(conjugate(s.quaternion),normal_dd)),2);
        for(size_t k=0;k<3;++k){s.omega[k]=w[k+1];s.alpha[k]=alpha[k+1];}return s;
    }
    V meanVelocity(double start_time,double end_time)const{
        require(end_time>start_time,"positive exposure required");return scale(add(at(end_time).position,scale(at(start_time).position,-1)),1/(end_time-start_time));
    }
    // Bernstein convex-hull bound for the DEFINED quintic-position interpolant:
    // acceleration is cubic. Not a certified arithmetic bound or robot bound.
    double componentAccelerationBound(double start_time,double end_time)const{
        require(end_time>=start_time,"reversed bound interval");(void)at(start_time);(void)at(end_time);double bound=0;
        for(size_t j=1;j<knots_.size();++j){const double l=std::max(start_time,double(knots_[j-1].time_us)*1e-6),r=std::min(end_time,double(knots_[j].time_us)*1e-6);
            if(r<=l)continue;
            const auto& a=knots_[j-1];const auto& b=knots_[j];const double dt=double(b.time_us-a.time_us)*1e-6;
            const auto c=coefficients(a.position,a.velocity,a.acceleration,b.position,b.velocity,b.acceleration,dt);
            for(size_t k=0;k<2;++k)for(double value:{2*c[2][k],2*c[2][k]+2*c[3][k],2*c[2][k]+4*c[3][k]+4*c[4][k],2*c[2][k]+6*c[3][k]+12*c[4][k]+20*c[5][k]})bound=std::max(bound,std::abs(value)/(dt*dt));}
        return bound;
    }
    MotionEnvelope envelope(const Geometry& g)const{
        MotionEnvelope out;
        for(size_t j=1;j<knots_.size();++j){const auto& a=knots_[j-1];const auto& b=knots_[j];const double dt=double(b.time_us-a.time_us)*1e-6;
            const auto p=bezier(coefficients(a.position,a.velocity,a.acceleration,b.position,b.velocity,b.acceleration,dt));
            const auto v=derivative(p,dt),acc=derivative(v,dt),jerk=derivative(acc,dt);
            for(const auto& point:p){out.min_height=std::min(out.min_height,point[2]);out.max_height=std::max(out.max_height,point[2]);}
            for(const auto& x:acc)out.planar_component_acceleration=std::max({out.planar_component_acceleration,std::abs(x[0]),std::abs(x[1])});
            const auto qa=scale(product(a.quaternion,{0,a.omega[0],a.omega[1],a.omega[2]}),.5),qb=scale(product(b.quaternion,{0,b.omega[0],b.omega[1],b.omega[2]}),.5);
            const auto qaa=scale(add(product(qa,{0,a.omega[0],a.omega[1],a.omega[2]}),product(a.quaternion,{0,a.alpha[0],a.alpha[1],a.alpha[2]})),.5);
            const auto qbb=scale(add(product(qb,{0,b.omega[0],b.omega[1],b.omega[2]}),product(b.quaternion,{0,b.alpha[0],b.alpha[1],b.alpha[2]})),.5);
            const auto q=bezier(coefficients(a.quaternion,qa,qaa,b.quaternion,qb,qbb,dt));const auto q1=derivative(q,dt),q2=derivative(q1,dt),q3=derivative(q2,dt);
            double m=1;for(const auto& x:q)m=std::min(m,dot(a.quaternion,x));require(m>.5,"cannot bound quaternion normalization");
            const double d1=normBound(q1)/m,d2=normBound(q2)/m+3*d1*d1;
            // Conservative norm envelopes for normalized r/|r| derivatives.
            const double d3=normBound(q3)/m+20*normBound(q1)*normBound(q2)/(m*m)+40*d1*d1*d1;
            const double w=2*d1,alpha=2*d2,alpha_dot=2*(d1*d2+d3),ri=std::sqrt(dot(g.imu_origin,g.imu_origin));
            out.gyro_rate=std::max(out.gyro_rate,alpha);out.attitude_rate=std::max(out.attitude_rate,w);
            out.force_rate=std::max(out.force_rate,normBound(jerk)+w*(normBound(acc)+g.gravity)+alpha_dot*ri+2*w*alpha*ri);
            const auto beam=rotate(matrix(a.quaternion),rotate(matrix(g.body_from_sonar),{0,0,-1}));const double down=-beam[2]-w*dt;
            require(down>.1,"cannot bound downward sonar ray");const double rs=std::sqrt(dot(g.sonar_origin,g.sonar_origin));
            double height=0;for(const auto& x:p)height=std::max(height,std::abs(x[2]));
            out.range_rate=std::max(out.range_rate,(normBound(v)+w*rs)/down+(height+rs)*w/(down*down));
        }return out;
    }
    // Read-only numerical hull-tightness diagnostic for the DEFINED
    // acceleration polynomial. Does NOT replace envelope(), certify floating
    // arithmetic, generate packets or claim unrecorded physical motion.
    double refinedAccelerationHullDiagnostic(unsigned depth)const{
        require(depth<=8,"diagnostic hull depth too large");double result=0;
        const auto visit=[&](auto&& self,const std::vector<V>& control,unsigned remaining)->void{
            if(!remaining){for(const auto& x:control)result=std::max({result,std::abs(x[0]),std::abs(x[1])});return;}
            auto layer=control;std::vector<V> left(control.size()),right(control.size());
            left.front()=layer.front();right.back()=layer.back();
            for(size_t level=1;level<control.size();++level){for(size_t k=0;k<control.size()-level;++k)layer[k]=scale(add(layer[k],layer[k+1]),.5);
                left[level]=layer.front();right[control.size()-1-level]=layer[control.size()-1-level];}
            self(self,left,remaining-1);self(self,right,remaining-1);};
        for(size_t j=1;j<knots_.size();++j){const auto& a=knots_[j-1];const auto& b=knots_[j];const double dt=double(b.time_us-a.time_us)*1e-6;
            const auto p=bezier(coefficients(a.position,a.velocity,a.acceleration,b.position,b.velocity,b.acceleration,dt));
            visit(visit,derivative(derivative(p,dt),dt),depth);}
        return result;
    }
private:std::vector<Knot> knots_;
};
inline V force(const State& s,const Geometry& g){auto a=s.acceleration;a[2]+=g.gravity;
    const auto body=add(rotate(matrix(s.quaternion),a,true),add(cross(s.alpha,g.imu_origin),cross(s.omega,cross(s.omega,g.imu_origin))));
    return rotate(matrix(g.body_from_imu),body,true);
}
inline double range(const State& s,const Geometry& g){const auto r=matrix(s.quaternion);const auto origin=rotate(r,g.sonar_origin),beam=rotate(r,rotate(matrix(g.body_from_sonar),{0,0,-1}));
    require(beam[2]<-.1,"sonar is not pointing at the ground plane");const double d=(s.position[2]+origin[2])/(-beam[2]);require(d>0,"nonpositive sonar distance");return d+g.range_bias;
}
inline std::array<double,2> imageRate(const State& s,const Geometry& g){const auto r=matrix(s.quaternion),camera=matrix(g.body_from_camera);
    const auto body_velocity=add(rotate(r,s.velocity,true),cross(s.omega,g.camera_origin));
    const auto origin=rotate(r,g.camera_origin),beam=rotate(r,rotate(camera,{0,0,1}));
    require(beam[2]<-.1,"camera is not pointing at the ground plane");const double depth=(s.position[2]+origin[2])/(-beam[2]);require(depth>0,"nonpositive camera depth");
    const auto v=rotate(camera,body_velocity,true),w=rotate(camera,s.omega,true);
    return {v[0]/depth+w[1],v[1]/depth-w[0]};
}
inline std::array<double,2> flow(const Trajectory& path,const Geometry& g,double start,double end,unsigned panels_per_segment=16){
    require(end>start&&panels_per_segment>0,"positive flow integration required");(void)path.at(start);(void)path.at(end);std::array<double,2> sum{};
    for(size_t j=1;j<path.knots().size();++j){const double l=std::max(start,double(path.knots()[j-1].time_us)*1e-6),u=std::min(end,double(path.knots()[j].time_us)*1e-6);if(u<=l)continue;
        const double h=(u-l)/panels_per_segment;for(unsigned k=0;k<panels_per_segment;++k){
            // Two-point Gauss-Legendre per panel, split at every knot.
            const double mid=l+(k+.5)*h,delta=h/std::sqrt(12.);
            for(double t:{mid-delta,mid+delta}){const auto rate=imageRate(path.at(t),g);for(size_t i=0;i<2;++i)sum[i]+=rate[i]*h*.5;}}}
    return sum;
}
} // namespace native_gait_forward
