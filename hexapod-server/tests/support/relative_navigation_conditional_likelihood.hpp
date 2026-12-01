#pragma once
#include "relative_navigation_exposure.hpp"
#include "relative_navigation_covariance.hpp"
#include <algorithm>
#include <numeric>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE ORACLE ONLY. Given persistent image gains g, x=[v0x,v0y,bx,by]
// is Gaussian. For a known trajectory input/projection, raw z is
// (1-g_a)*(T_a*v0+d_a)-b_a+eta_a. Sum over g and packet fault indicators;
// do not fit a Gaussian to that mixture or turn its covariance into confidence.
using Pair=std::array<double,2>;
using Vector=std::array<double,4>;
using Matrix=std::array<Vector,4>;
using Projection=std::array<Pair,2>;
struct Node {double weight{};Pair gain{};Vector mean{};Matrix covariance{};};
enum class Evidence { RawRetained,ExogenousMissing,GateOnlyCensored };
struct Record {
    uint64_t epoch{};FlowExposure packet;Projection projection{};Pair offset{};
    Evidence evidence{Evidence::RawRetained};
    bool exogenous_missing_qualified{false};
    // Annotation from the existing guard, not a latent fault label. Once the
    // raw value is retained, a deterministic gate adds no further observation.
    bool guard_rejected{false};
};
struct FaultModel {
    bool declared{false};
    // Independent Bernoulli indicator per packet, shared by its two axes.
    // Symmetric zero-mean Gaussian faults ONLY, not arbitrary bias/bursts.
    double probability{};
    Noise covariance{{{.0225,0},{0,.0225}}};
};
struct CaptureSlot {uint64_t sequence{},start_us{},end_us{};};
struct CapturePlan {
    uint64_t epoch{},stream{},calibration_revision{};
    // Fixed BEFORE seeing the raw values/gate decisions. Every planned slot
    // must be represented, even if missing or censored. This is a declaration,
    // not authentication or a physical acquisition-timing qualification.
    std::vector<CaptureSlot> slots;
};
struct Component {double weight{};Vector mean{};Matrix covariance{};unsigned faults{};};
struct Posterior {
    bool computed{false},confidence_qualified{false},control_qualified{false};
    std::string reason{"uncomputed"};
    uint64_t epoch{},calibration_revision{},stream{},last_acquisition_us{};
    size_t raw_records{},missing_records{};
    std::array<uint64_t,4> raw_sequences{};
    double log_evidence{};Vector mean{};Matrix covariance{};
    // Test-only retained-subdensity approximation. Zero on exact references.
    // This bounds ANY posterior event (total variation), not moment error.
    double approximation_error_upper{};
    // A separate, explicitly approximate contract. Nominal mixture CDFs and
    // quantiles may be evaluated; no retained-mass/TV certificate is implied.
    bool approximate_uncertified{false};
    bool log_evidence_is_retained_lower{false};
    std::array<double,4> fault_probability{};
    std::vector<Component> components;
    // CDF of the normalized retained mixture. With approximation error >0,
    // use cdfBounds, not this nominal CDF alone, for an event probability.
    double cdf(size_t coordinate,double value)const{
        if(!computed||coordinate>=4||!std::isfinite(value))return std::numeric_limits<double>::quiet_NaN();
        double sum=0;for(const auto& c:components){const double v=c.covariance[coordinate][coordinate];
            sum+=c.weight*(v==0?(value>=c.mean[coordinate]?1:0):.5*std::erfc((c.mean[coordinate]-value)/std::sqrt(2*v)));}
        return sum;
    }
    Pair cdfBounds(size_t coordinate,double value)const{
        if(approximate_uncertified||!std::isfinite(approximation_error_upper))return {NAN,NAN};
        const double f=cdf(coordinate,value);if(!std::isfinite(f))return {NAN,NAN};
        return {std::max(0.,f-approximation_error_upper),std::min(1.,f+approximation_error_upper)};
    }
    // Equal-tail quantiles of the MIXTURE, not mean +/- Gaussian sigma.
    double quantile(size_t coordinate,double probability)const{
        if(!computed||coordinate>=4||!std::isfinite(probability)||probability<=0||probability>=1)return std::numeric_limits<double>::quiet_NaN();
        double lo=std::numeric_limits<double>::infinity(),hi=-lo;
        for(const auto& c:components){const double radius=12*std::sqrt(c.covariance[coordinate][coordinate]);
            lo=std::min(lo,c.mean[coordinate]-radius);hi=std::max(hi,c.mean[coordinate]+radius);}
        if(cdf(coordinate,lo)>probability){
            // A zero-variance component can put an atom exactly at lo. Its
            // left limit, rather than inclusive CDF, determines the bracket.
            if(cdf(coordinate,std::nextafter(lo,-INFINITY))<=probability)return lo;
            return std::numeric_limits<double>::quiet_NaN();
        }
        if(cdf(coordinate,hi)<probability)return std::numeric_limits<double>::quiet_NaN();
        for(unsigned i=0;i<64;++i){const double mid=.5*(lo+hi);if(cdf(coordinate,mid)<probability)lo=mid;else hi=mid;}
        return hi;
    }
    Pair boundedInterval(size_t coordinate,double joint_risk=.05)const{
        const double tail=joint_risk/8-approximation_error_upper;
        if(!computed||approximate_uncertified||!std::isfinite(approximation_error_upper)||!std::isfinite(joint_risk)||joint_risk<=0||joint_risk>=1||tail<=0)return {NAN,NAN};
        return {quantile(coordinate,tail),quantile(coordinate,1-tail)};
    }
};
inline bool positiveNoise(const Noise& r){
    return detail::covariancePsd(r,2)&&r[0][0]>0&&r[1][1]>0&&r[0][0]*r[1][1]-r[0][1]*r[1][0]>0;
}
inline bool sameRecord(const Record& a,const Record& b){
    const auto& p=a.packet;const auto& q=b.packet;
    return a.epoch==b.epoch&&p.stream==q.stream&&p.sequence==q.sequence&&p.start_us==q.start_us&&p.end_us==q.end_us&&
        p.calibration_revision==q.calibration_revision&&p.mean_rate==q.mean_rate&&p.camera_noise==q.camera_noise&&
        p.interval_qualified==q.interval_qualified&&p.independent_camera_noise==q.independent_camera_noise&&
        a.projection==b.projection&&a.offset==b.offset&&a.evidence==b.evidence&&a.exogenous_missing_qualified==b.exogenous_missing_qualified&&
        (a.evidence==Evidence::RawRetained||a.guard_rejected==b.guard_rejected);
}
struct GaussianUpdate {bool valid=false;double log_likelihood{},nis{};};
// Shared bounded Gaussian kernel for the static and cloned conditional oracles.
// Rank-two expansion of Joseph; no jitter, clipping or parameter-gain freezing.
template<class Mean,class Covariance,class Rows>
GaussianUpdate conditionGaussian(Mean& mean,Covariance& covariance,const Rows& h,Pair residual,const Noise& noise,size_t n,bool defer_psd_audit=false){
    std::vector<Pair> ph(n),gain(n);Noise s=noise;
    for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a)for(size_t j=0;j<n;++j)ph[i][a]+=covariance[i][j]*h[a][j];
    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)s[a][b]+=h[a][i]*ph[i][b];
    const double det=s[0][0]*s[1][1]-s[0][1]*s[1][0];if(!positiveNoise(s)||!std::isfinite(det))return {};
    const double nis=(s[1][1]*residual[0]*residual[0]-(s[0][1]+s[1][0])*residual[0]*residual[1]+s[0][0]*residual[1]*residual[1])/det;
    const double log_likelihood=-std::log(2*std::acos(-1.0))-.5*(std::log(det)+nis);
    if(!std::isfinite(log_likelihood)||!std::isfinite(nis)||nis<0)return {};
    auto next_mean=mean;auto next=covariance;
    for(size_t i=0;i<n;++i){gain[i]={(ph[i][0]*s[1][1]-ph[i][1]*s[0][1])/det,(ph[i][1]*s[0][0]-ph[i][0]*s[1][0])/det};
        next_mean[i]+=gain[i][0]*residual[0]+gain[i][1]*residual[1];if(!std::isfinite(next_mean[i]))return {};}
    for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){double v=covariance[i][j];
        for(size_t a=0;a<2;++a){v-=gain[i][a]*ph[j][a]+ph[i][a]*gain[j][a];
            for(size_t b=0;b<2;++b)v+=gain[i][a]*s[a][b]*gain[j][b];}
        if(!std::isfinite(v))return {};
        next[i][j]=next[j][i]=v;
    }
    for(size_t i=0;i<n;++i)if(next[i][i]<0)return {};
    // Approximate trajectory replay may audit every complete live/anchor
    // mixture before committing, rather than each transient Joseph update.
    // Default callers retain the original full per-update PSD audit. This
    // option changes no arithmetic, adds no jitter and must not bypass the
    // caller's mandatory pre-publication full covariance validation.
    if(!defer_psd_audit&&!detail::covariancePsd(next,n))return {};
    mean=std::move(next_mean);covariance=std::move(next);return {true,log_likelihood,nis};
}
// Same Joseph arithmetic as the allocating reference above. P*H' is prepared
// once per parent Gaussian and reused by both noise branches. Outputs and gain
// scratch are owned/resized by the caller and must not alias the input state.
template<class Mean,class Covariance,class Rows,class Cross,class Gain>
GaussianUpdate conditionGaussianPrepared(const Mean& mean,const Covariance& covariance,const Rows& h,Pair residual,const Noise& noise,size_t n,
                                        const Cross& ph,Gain& gain,Mean& next_mean,Covariance& next,bool defer_psd_audit=false){
    if(&mean==&next_mean||&covariance==&next)return {};
    Noise s=noise;
    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)s[a][b]+=h[a][i]*ph[i][b];
    const double det=s[0][0]*s[1][1]-s[0][1]*s[1][0];if(!positiveNoise(s)||!std::isfinite(det))return {};
    const double nis=(s[1][1]*residual[0]*residual[0]-(s[0][1]+s[1][0])*residual[0]*residual[1]+s[0][0]*residual[1]*residual[1])/det;
    const double log_likelihood=-std::log(2*std::acos(-1.0))-.5*(std::log(det)+nis);
    if(!std::isfinite(log_likelihood)||!std::isfinite(nis)||nis<0)return {};
    for(size_t i=0;i<n;++i){gain[i]={(ph[i][0]*s[1][1]-ph[i][1]*s[0][1])/det,(ph[i][1]*s[0][0]-ph[i][0]*s[1][0])/det};
        next_mean[i]=mean[i];next_mean[i]+=gain[i][0]*residual[0]+gain[i][1]*residual[1];if(!std::isfinite(next_mean[i]))return {};}
    for(size_t i=0;i<n;++i){const auto gi=gain[i],pi=ph[i];for(size_t j=i;j<n;++j){double v=covariance[i][j];const auto gj=gain[j],pj=ph[j];
        for(size_t a=0;a<2;++a){v-=gi[a]*pj[a]+pi[a]*gj[a];
            for(size_t b=0;b<2;++b)v+=gi[a]*s[a][b]*gj[b];}
        if(!std::isfinite(v))return {};
        next[i][j]=next[j][i]=v;
    }}
    for(size_t i=0;i<n;++i)if(next[i][i]<0)return {};
    if(!defer_psd_audit&&!detail::covariancePsd(next,n))return {};
    return {true,log_likelihood,nis};
}
inline Posterior infer(std::vector<Record> records,const std::vector<Node>& nodes,const FaultModel& model,const CapturePlan& plan){
    Posterior out;auto fail=[](const char* why){Posterior failed;failed.reason=why;return failed;};
    if(records.empty()||records.size()>8||nodes.empty()||nodes.size()>1089)return fail("allocation_bound");
    if(!plan.epoch||!plan.stream||!plan.calibration_revision||plan.slots.empty()||plan.slots.size()>4)return fail("capture_plan_bound");
    for(size_t i=0;i<plan.slots.size();++i){const auto& slot=plan.slots[i];
        if(!slot.sequence||!slot.start_us||slot.end_us<=slot.start_us||slot.end_us-slot.start_us>40000||
           (i&&(slot.sequence<=plan.slots[i-1].sequence||slot.end_us<=plan.slots[i-1].end_us)))return fail("invalid_capture_plan");}
    if(!model.declared||!std::isfinite(model.probability)||model.probability<0||model.probability>1||!positiveNoise(model.covariance))return fail("fault_model_required");
    std::sort(records.begin(),records.end(),[](const auto& a,const auto& b){return a.packet.end_us<b.packet.end_us;});
    std::vector<Record> raw,unique;double mass=0;
    for(const auto& node:nodes){
        if(!std::isfinite(node.weight)||node.weight<=0||!detail::covariancePsd(node.covariance,4))return fail("invalid_prior");
        for(double v:node.gain)if(!std::isfinite(v))return fail("invalid_prior");
        for(double v:node.mean)if(!std::isfinite(v))return fail("invalid_prior");
        for(size_t i=0;i<4;++i)if(node.covariance[i][i]<0)return fail("invalid_prior");
        mass+=node.weight;
    }
    if(!std::isfinite(mass)||std::abs(mass-1)>1e-12)return fail("unnormalized_prior");
    out.epoch=plan.epoch;out.stream=plan.stream;out.calibration_revision=plan.calibration_revision;
    for(const auto& r:records){const auto& p=r.packet;
        if(!r.epoch||!p.stream||!p.sequence||!p.calibration_revision||!p.start_us||p.end_us<=p.start_us||p.end_us-p.start_us>40000||
           r.epoch!=out.epoch||p.stream!=out.stream||p.calibration_revision!=out.calibration_revision)return fail("identity_or_epoch_mismatch");
        bool duplicate=false;for(const auto& old:unique){
            if(old.packet.sequence==p.sequence){if(!sameRecord(old,r))return fail("altered_identity");duplicate=true;break;}
            if((old.packet.sequence<p.sequence)!=(old.packet.end_us<p.end_us))return fail("sequence_time_mismatch");
        }
        if(duplicate)continue;
        if(std::none_of(plan.slots.begin(),plan.slots.end(),[&](const auto& slot){return slot.sequence==p.sequence&&slot.start_us==p.start_us&&slot.end_us==p.end_us;}))return fail("unexpected_capture_slot");
        unique.push_back(r);if(unique.size()>4)return fail("factor_bound");
        if(r.evidence==Evidence::GateOnlyCensored)return fail("censored_likelihood_required");
        if(r.evidence==Evidence::ExogenousMissing){
            if(r.guard_rejected)return fail("censored_likelihood_required");
            if(!r.exogenous_missing_qualified)return fail("missingness_model_required");
            ++out.missing_records;continue;
        }
        if(r.evidence!=Evidence::RawRetained)return fail("unknown_evidence_kind");
        if(!p.interval_qualified||!p.independent_camera_noise||!positiveNoise(p.camera_noise))return fail("raw_noise_or_interval_unqualified");
        for(double v:p.mean_rate)if(!std::isfinite(v))return fail("invalid_raw_value");
        for(const auto& row:r.projection)for(double v:row)if(!std::isfinite(v))return fail("invalid_projection");
        for(double v:r.offset)if(!std::isfinite(v))return fail("invalid_projection");
        out.raw_sequences[raw.size()]=p.sequence;raw.push_back(r);out.last_acquisition_us=std::max(out.last_acquisition_us,p.end_us);
    }
    if(unique.size()!=plan.slots.size())return fail("incomplete_capture_schedule");
    if(raw.empty())return fail("raw_evidence_required");
    out.raw_records=raw.size();const unsigned patterns=1U<<raw.size();
    for(const auto& node:nodes)for(unsigned pattern=0;pattern<patterns;++pattern){
        Component c;c.mean=node.mean;c.covariance=node.covariance;c.faults=pattern;
        double log_weight=std::log(node.weight);bool possible=true;
        for(size_t step=0;step<raw.size();++step){const auto& r=raw[step];const bool fault=(pattern>>step)&1;
            const double probability=fault?model.probability:1-model.probability;
            if(probability==0){possible=false;break;}
            log_weight+=std::log(probability);const auto& noise=fault?model.covariance:r.packet.camera_noise;
            std::array<Vector,2> h{};Pair residual{};
            for(size_t a=0;a<2;++a){const double scale=1-node.gain[a];
                h[a][0]=scale*r.projection[a][0];h[a][1]=scale*r.projection[a][1];h[a][2+a]=-1;
                residual[a]=r.packet.mean_rate[a]-scale*r.offset[a];
                for(size_t i=0;i<4;++i)residual[a]-=h[a][i]*c.mean[i];}
            const auto result=conditionGaussian(c.mean,c.covariance,h,residual,noise,4);
            if(!result.valid)return fail("invalid_conditional_update");
            log_weight+=result.log_likelihood;
            if(!std::isfinite(log_weight))return fail("nonfinite_likelihood");
        }
        if(possible){c.weight=log_weight;out.components.push_back(c);}
    }
    if(out.components.empty())return fail("zero_evidence");
    double maximum=-std::numeric_limits<double>::infinity(),normalizer=0;
    for(const auto& c:out.components)maximum=std::max(maximum,c.weight);
    for(auto& c:out.components){c.weight=std::exp(c.weight-maximum);normalizer+=c.weight;}
    out.log_evidence=maximum+std::log(normalizer);
    if(!std::isfinite(out.log_evidence)||normalizer<=0)return fail("invalid_evidence");
    for(auto& c:out.components){c.weight/=normalizer;for(size_t i=0;i<4;++i)out.mean[i]+=c.weight*c.mean[i];
        for(size_t j=0;j<raw.size();++j)if((c.faults>>j)&1)out.fault_probability[j]+=c.weight;}
    for(const auto& c:out.components)for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)
        out.covariance[i][j]+=c.weight*(c.covariance[i][j]+(c.mean[i]-out.mean[i])*(c.mean[j]-out.mean[j]));
    if(!detail::covariancePsd(out.covariance,4))return fail("invalid_mixture_covariance");
    out.computed=true;out.reason="offline_conditional_model_only";return out;
}
// Probabilists' Gaussian quadrature from the symmetric Hermite Jacobi matrix.
// Used as an approximation to a continuous Gaussian gain prior; convergence is
// diagnostic, NOT a quadrature-error certificate. Never silently truncate nodes.
inline std::vector<Pair> gaussianNodes(unsigned order){
    if(order<3||order>33||order%2==0)return {};
    std::vector<std::vector<double>> a(order,std::vector<double>(order)),v=a;
    for(unsigned i=0;i<order;++i){v[i][i]=1;if(i)a[i-1][i]=a[i][i-1]=std::sqrt(double(i));}
    bool converged=false;
    for(unsigned sweep=0;sweep<60;++sweep){double largest=0;
        for(unsigned p=0;p<order;++p)for(unsigned q=p+1;q<order;++q){const double b=a[p][q];largest=std::max(largest,std::abs(b));if(std::abs(b)<1e-15)continue;
            const double tau=(a[q][q]-a[p][p])/(2*b),t=std::copysign(1.,tau)/(std::abs(tau)+std::hypot(1.,tau)),c=1/std::sqrt(1+t*t),s=t*c;
            a[p][p]-=t*b;a[q][q]+=t*b;a[p][q]=a[q][p]=0;
            for(unsigned k=0;k<order;++k)if(k!=p&&k!=q){const double x=a[k][p],y=a[k][q];a[k][p]=a[p][k]=c*x-s*y;a[k][q]=a[q][k]=s*x+c*y;}
            for(unsigned k=0;k<order;++k){const double x=v[k][p],y=v[k][q];v[k][p]=c*x-s*y;v[k][q]=s*x+c*y;}
        }
        if(largest<1e-13){converged=true;break;}
    }
    if(!converged)return {};
    std::vector<Pair> out;for(unsigned i=0;i<order;++i)out.push_back({a[i][i],v[0][i]*v[0][i]});
    std::sort(out.begin(),out.end(),[](auto x,auto y){return x[0]<y[0];});return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood
