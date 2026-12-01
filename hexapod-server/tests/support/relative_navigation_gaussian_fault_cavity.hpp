#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace test_local::relative_navigation {
// TEST ONLY. Joint Gaussian (terminal motion, selected NOISE-FREE camera
// observations), conditioned on all OUTSIDE-block observations/labels and the
// original nonlinear path/model. The original model adapter must supply this
// cavity exactly; it is NOT a fitted Gaussian approximation to that path.
struct GaussianFaultCavity {
    double outside_log_kernel{}; // original outside-label prior + outside L; NO root-model prior
    std::array<double,6> mean{};
    std::array<std::array<double,6>,6> covariance{};
    std::vector<double> observation,observation_mean,fault_probability;
    std::vector<std::vector<double>> observation_covariance;
    std::array<std::vector<double>,6> cross_covariance;
    std::vector<std::array<std::array<double,2>,2>> good_noise,fault_noise;
};
struct GaussianFaultCavityComponent {
    size_t bits{};
    bool prior_zero{};
    double probability{},log_kernel{};
    std::array<double,6> mean{};
    std::array<std::array<double,6>,6> covariance{};
};
struct GaussianFaultCavityResult {
    double log_kernel{};
    std::vector<GaussianFaultCavityComponent> components;
};
namespace gaussian_fault_cavity_detail {
using Matrix=std::vector<std::vector<double>>;
inline bool factor(const Matrix& a,Matrix& lower,bool semidefinite=false){
    const size_t d=a.size();if(!d)return false;
    for(const auto& row:a)if(row.size()!=d)return false;
    lower.assign(d,std::vector<double>(d));
    for(size_t i=0;i<d;++i)for(size_t j=0;j<=i;++j){
        if(!std::isfinite(a[i][j])||!std::isfinite(a[j][i])||std::abs(a[i][j]-a[j][i])>1e-12)return false;
        double value=a[i][j];for(size_t k=0;k<j;++k)value-=lower[i][k]*lower[j][k];
        if(i==j){
            if(!std::isfinite(value))return false;
            // A noise-free linear image of the state makes the joint singular.
            // Only a roundoff-sized negative pivot is treated as zero.
            if(value<0){if(!semidefinite||value<-1e-12*(1+std::abs(a[i][i])))return false;value=0;}
            if(!semidefinite&&value==0)return false;
            lower[i][j]=std::sqrt(value);
        }
        else if(lower[j][j]>0)lower[i][j]=value/lower[j][j];
        else if(semidefinite&&std::abs(value)<=1e-12*(1+std::abs(a[i][j])))lower[i][j]=0;
        else if(value!=0)return false;
    }
    return true;
}
inline bool solve(const Matrix& lower,const std::vector<double>& rhs,std::vector<double>& result){
    const size_t d=lower.size();std::vector<double> forward(d);result.assign(d,0);
    for(size_t i=0;i<d;++i){double value=rhs[i];for(size_t j=0;j<i;++j)value-=lower[i][j]*forward[j];forward[i]=value/lower[i][i];}
    for(size_t i=d;i-->0;){double value=forward[i];for(size_t j=i+1;j<d;++j)value-=lower[j][i]*result[j];result[i]=value/lower[i][i];if(!std::isfinite(result[i]))return false;}
    return true;
}
} // namespace gaussian_fault_cavity_detail

inline bool evaluateGaussianFaultCavity(const GaussianFaultCavity& cavity,GaussianFaultCavityResult& result){
    using namespace gaussian_fault_cavity_detail;
    const size_t packets=cavity.fault_probability.size(),d=2*packets;
    if(!packets||packets>4||!std::isfinite(cavity.outside_log_kernel)||cavity.observation.size()!=d||cavity.observation_mean.size()!=d||
       cavity.observation_covariance.size()!=d||cavity.good_noise.size()!=packets||cavity.fault_noise.size()!=packets)return false;
    for(double x:cavity.mean)if(!std::isfinite(x))return false;
    for(double x:cavity.observation)if(!std::isfinite(x))return false;
    for(double x:cavity.observation_mean)if(!std::isfinite(x))return false;
    for(const auto& row:cavity.observation_covariance)if(row.size()!=d)return false;
    for(const auto& row:cavity.cross_covariance){if(row.size()!=d)return false;for(double x:row)if(!std::isfinite(x))return false;}
    Matrix joint(6+d,std::vector<double>(6+d)),lower;
    for(size_t i=0;i<6;++i){for(size_t j=0;j<6;++j)joint[i][j]=cavity.covariance[i][j];
        for(size_t j=0;j<d;++j)joint[i][6+j]=joint[6+j][i]=cavity.cross_covariance[i][j];}
    for(size_t i=0;i<d;++i)for(size_t j=0;j<d;++j)joint[6+i][6+j]=cavity.observation_covariance[i][j];
    // Strict validation/withholding: no ridge, variance clamp or changed law.
    if(!factor(joint,lower,true))return false;
    for(size_t p=0;p<packets;++p){if(!std::isfinite(cavity.fault_probability[p])||cavity.fault_probability[p]<0||cavity.fault_probability[p]>1)return false;
        for(const auto* noise:{&cavity.good_noise[p],&cavity.fault_noise[p]}){
            Matrix a(2,std::vector<double>(2));for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)a[i][j]=(*noise)[i][j];if(!factor(a,lower))return false;}}
    GaussianFaultCavityResult next;next.components.resize(size_t(1)<<packets);double peak=-INFINITY;
    std::vector<double> residual(d);for(size_t i=0;i<d;++i)residual[i]=cavity.observation[i]-cavity.observation_mean[i];
    for(size_t bits=0;bits<next.components.size();++bits){auto& component=next.components[bits];component.bits=bits;double prior=0;Matrix a=cavity.observation_covariance;
        for(size_t p=0;p<packets;++p){const bool fault=(bits>>p)&1;const double probability=fault?cavity.fault_probability[p]:1-cavity.fault_probability[p];
            if(probability==0){component.prior_zero=true;break;}prior+=std::log(probability);
            const auto& r=fault?cavity.fault_noise[p]:cavity.good_noise[p];for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)a[2*p+i][2*p+j]+=r[i][j];}
        if(component.prior_zero)continue;
        if(!factor(a,lower))return false;
        std::vector<double> solved;if(!solve(lower,residual,solved))return false;
        double quadratic=0,logdet=0;for(size_t i=0;i<d;++i){quadratic+=residual[i]*solved[i];logdet+=2*std::log(lower[i][i]);}
        component.log_kernel=cavity.outside_log_kernel+prior-.5*(double(d)*std::log(2*3.14159265358979323846)+logdet+quadratic);
        if(!std::isfinite(component.log_kernel))return false;
        component.mean=cavity.mean;component.covariance=cavity.covariance;
        std::array<std::vector<double>,6> cross_solved;
        for(size_t i=0;i<6;++i){if(!solve(lower,cavity.cross_covariance[i],cross_solved[i]))return false;
            for(size_t j=0;j<d;++j)component.mean[i]+=cavity.cross_covariance[i][j]*solved[j];}
        Matrix check(6,std::vector<double>(6));
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j){for(size_t k=0;k<d;++k)component.covariance[i][j]-=cavity.cross_covariance[i][k]*cross_solved[j][k];check[i][j]=component.covariance[i][j];}
        if(!factor(check,lower,true))return false;
        for(double x:component.mean)if(!std::isfinite(x))return false;
        peak=std::max(peak,component.log_kernel);
    }
    if(!std::isfinite(peak))return false;
    double sum=0;for(auto& c:next.components)if(!c.prior_zero){c.probability=std::exp(c.log_kernel-peak);sum+=c.probability;}
    if(!std::isfinite(sum)||sum<=0)return false;
    for(auto& c:next.components)c.probability/=sum;
    next.log_kernel=peak+std::log(sum);if(!std::isfinite(next.log_kernel))return false;
    result=std::move(next);return true;
}
// Same fault marginalization for a longer motion state. A two-knot exposure is
// 10 coordinates (two knots of four, plus two image biases). Older coefficients
// stay in the state and are conditioned; they are not dropped to fit six.
struct VariableFaultCavity {
    double outside_log_kernel{};
    std::vector<double> mean,observation,observation_mean,fault_probability;
    std::vector<std::vector<double>> covariance,observation_covariance,cross_covariance;
    std::vector<std::array<std::array<double,2>,2>> good_noise,fault_noise;
};
struct VariableFaultComponent {
    size_t bits{};bool prior_zero{};double probability{},log_kernel{};
    std::vector<double> mean;std::vector<std::vector<double>> covariance;
};
struct VariableFaultResult {double log_kernel{};std::vector<VariableFaultComponent> components;};
inline bool evaluateVariableFaultCavity(const VariableFaultCavity& cavity,VariableFaultResult& result){
    using namespace gaussian_fault_cavity_detail;
    const size_t n=cavity.mean.size(),packets=cavity.fault_probability.size(),d=2*packets;
    if(n<1||n>16||!packets||packets>4||!std::isfinite(cavity.outside_log_kernel))return false;
    if(cavity.covariance.size()!=n||cavity.cross_covariance.size()!=n||cavity.observation.size()!=d||cavity.observation_mean.size()!=d)return false;
    if(cavity.observation_covariance.size()!=d||cavity.good_noise.size()!=packets||cavity.fault_noise.size()!=packets)return false;
    for(double x:cavity.mean)if(!std::isfinite(x))return false;
    for(const auto& row:cavity.covariance){if(row.size()!=n)return false;for(double x:row)if(!std::isfinite(x))return false;}
    for(const auto& row:cavity.cross_covariance){if(row.size()!=d)return false;for(double x:row)if(!std::isfinite(x))return false;}
    for(const auto& row:cavity.observation_covariance)if(row.size()!=d)return false;
    Matrix joint(n+d,std::vector<double>(n+d)),lower;
    for(size_t i=0;i<n;++i){for(size_t j=0;j<n;++j)joint[i][j]=cavity.covariance[i][j];
        for(size_t j=0;j<d;++j)joint[i][n+j]=joint[n+j][i]=cavity.cross_covariance[i][j];}
    for(size_t i=0;i<d;++i)for(size_t j=0;j<d;++j)joint[n+i][n+j]=cavity.observation_covariance[i][j];
    if(!factor(joint,lower,true))return false;
    for(size_t p=0;p<packets;++p){if(!std::isfinite(cavity.fault_probability[p])||cavity.fault_probability[p]<0||cavity.fault_probability[p]>1)return false;
        for(const auto* noise:{&cavity.good_noise[p],&cavity.fault_noise[p]}){
            Matrix a(2,std::vector<double>(2));for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)a[i][j]=(*noise)[i][j];if(!factor(a,lower))return false;}}
    VariableFaultResult next;next.components.resize(size_t(1)<<packets);double peak=-INFINITY;
    std::vector<double> residual(d);for(size_t i=0;i<d;++i)residual[i]=cavity.observation[i]-cavity.observation_mean[i];
    for(size_t bits=0;bits<next.components.size();++bits){auto& component=next.components[bits];component.bits=bits;double prior=0;Matrix a=cavity.observation_covariance;
        for(size_t p=0;p<packets;++p){const bool fault=(bits>>p)&1;const double probability=fault?cavity.fault_probability[p]:1-cavity.fault_probability[p];
            if(probability==0){component.prior_zero=true;break;}prior+=std::log(probability);
            const auto& r=fault?cavity.fault_noise[p]:cavity.good_noise[p];for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)a[2*p+i][2*p+j]+=r[i][j];}
        if(component.prior_zero)continue;
        if(!factor(a,lower))return false;
        std::vector<double> solved;if(!solve(lower,residual,solved))return false;
        double quadratic=0,logdet=0;for(size_t i=0;i<d;++i){quadratic+=residual[i]*solved[i];logdet+=2*std::log(lower[i][i]);}
        component.log_kernel=cavity.outside_log_kernel+prior-.5*(double(d)*std::log(2*3.14159265358979323846)+logdet+quadratic);
        if(!std::isfinite(component.log_kernel))return false;
        component.mean=cavity.mean;component.covariance=cavity.covariance;
        std::vector<std::vector<double>> cross_solved(n);
        for(size_t i=0;i<n;++i){if(!solve(lower,cavity.cross_covariance[i],cross_solved[i]))return false;
            for(size_t j=0;j<d;++j)component.mean[i]+=cavity.cross_covariance[i][j]*solved[j];}
        Matrix check(n,std::vector<double>(n));
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){for(size_t k=0;k<d;++k)component.covariance[i][j]-=cavity.cross_covariance[i][k]*cross_solved[j][k];check[i][j]=component.covariance[i][j];}
        if(!factor(check,lower,true))return false;
        for(double x:component.mean)if(!std::isfinite(x))return false;
        peak=std::max(peak,component.log_kernel);
    }
    if(!std::isfinite(peak))return false;
    double sum=0;for(auto& c:next.components)if(!c.prior_zero){c.probability=std::exp(c.log_kernel-peak);sum+=c.probability;}
    if(!std::isfinite(sum)||sum<=0)return false;
    for(auto& c:next.components)c.probability/=sum;
    next.log_kernel=peak+std::log(sum);if(!std::isfinite(next.log_kernel))return false;
    result=std::move(next);return true;
}
// Up to four selected packets and six motion coordinates. Each packet's rows
// are the gain-scaled projection. Shared motion creates cross-packet covariance.
// This does not read a trajectory, outside evidence, or the other nine outputs.
struct NoiseFreePacket {
    std::array<std::array<double,6>,2> rows{};
    std::array<double,2> observation{};
    double fault_probability{};
    std::array<std::array<double,2>,2> good_noise{};
    std::array<std::array<double,2>,2> fault_noise{};
};
inline bool fillNoiseFreePacketCavity(const std::array<double,6>& mean,const std::array<std::array<double,6>,6>& covariance,
    const NoiseFreePacket* packets,size_t count,double outside_log_kernel,GaussianFaultCavity& cavity){
    if(!packets||!count||count>4||!std::isfinite(outside_log_kernel))return false;
    for(double x:mean)if(!std::isfinite(x))return false;
    for(const auto& row:covariance)for(double x:row)if(!std::isfinite(x))return false;
    const size_t d=2*count;
    GaussianFaultCavity next;next.outside_log_kernel=outside_log_kernel;next.mean=mean;next.covariance=covariance;
    next.observation.resize(d);next.observation_mean.assign(d,0);next.observation_covariance.assign(d,std::vector<double>(d));
    for(auto& row:next.cross_covariance)row.assign(d,0);
    for(size_t p=0;p<count;++p){
        const auto& packet=packets[p];
        if(!std::isfinite(packet.fault_probability)||!std::isfinite(packet.observation[0])||!std::isfinite(packet.observation[1]))return false;
        for(const auto& row:packet.rows)for(double x:row)if(!std::isfinite(x))return false;
        for(size_t a=0;a<2;++a){const size_t at=2*p+a;next.observation[at]=packet.observation[a];
            for(size_t i=0;i<6;++i)next.observation_mean[at]+=packet.rows[a][i]*mean[i];
            for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)next.cross_covariance[i][at]+=covariance[i][j]*packet.rows[a][j];}
        next.fault_probability.push_back(packet.fault_probability);
        next.good_noise.push_back(packet.good_noise);next.fault_noise.push_back(packet.fault_noise);
    }
    for(size_t a=0;a<d;++a)for(size_t b=0;b<d;++b)for(size_t i=0;i<6;++i){
        const auto& row=packets[a/2].rows[a%2];next.observation_covariance[a][b]+=row[i]*next.cross_covariance[i][b];}
    cavity=std::move(next);return true;
}
// A trajectory exposure touches the newest knot and the knot before it, plus
// the two image-bias coordinates. The fixed six-state cavity can take that row
// only when every older coefficient is zero. A nonzero older coefficient is
// not dropped.
inline bool projectionFitsTerminalSix(const std::vector<double>& projection_x,const std::vector<double>& projection_y){
    if(projection_x.size()<6||projection_x.size()!=projection_y.size())return false;
    for(size_t i=0;i+6<projection_x.size();++i)if(projection_x[i]!=0||projection_y[i]!=0)return false;
    return true;
}
// Six-state exposure row used by one trajectory knot: scale the image projection
// by (1-gain), then put the image-bias coordinate on its own axis at -1.
// The returned observation has the known offset removed. Not a live trajectory.
inline bool fillSixStateExposureCavity(const std::array<double,6>& mean,const std::array<std::array<double,6>,6>& covariance,
    const std::array<double,6>& projection_x,const std::array<double,6>& projection_y,const std::array<double,2>& gain,
    const std::array<double,2>& offset,const std::array<double,2>& mean_rate,double fault_probability,
    const std::array<std::array<double,2>,2>& good_noise,const std::array<std::array<double,2>,2>& fault_noise,
    double outside_log_kernel,GaussianFaultCavity& cavity){
    for(double x:gain)if(!std::isfinite(x))return false;
    for(double x:offset)if(!std::isfinite(x))return false;
    for(double x:mean_rate)if(!std::isfinite(x))return false;
    NoiseFreePacket packet;
    const std::array<const std::array<double,6>*,2> projection{&projection_x,&projection_y};
    for(size_t axis=0;axis<2;++axis){const double scale=1-gain[axis];
        for(size_t i=0;i<6;++i)packet.rows[axis][i]=(*projection[axis])[i]*scale;
        packet.rows[axis][4+axis]=-1;
        packet.observation[axis]=mean_rate[axis]-scale*offset[axis];}
    packet.fault_probability=fault_probability;packet.good_noise=good_noise;packet.fault_noise=fault_noise;
    return fillNoiseFreePacketCavity(mean,covariance,&packet,1,outside_log_kernel,cavity);
}
inline bool fillNoiseFreeOnePacketCavity(const std::array<double,6>& mean,const std::array<std::array<double,6>,6>& covariance,
    const std::array<std::array<double,6>,2>& rows,const std::array<double,2>& observation,double fault_probability,
    const std::array<std::array<double,2>,2>& good_noise,const std::array<std::array<double,2>,2>& fault_noise,
    double outside_log_kernel,GaussianFaultCavity& cavity){
    NoiseFreePacket packet;packet.rows=rows;packet.observation=observation;packet.fault_probability=fault_probability;
    packet.good_noise=good_noise;packet.fault_noise=fault_noise;
    return fillNoiseFreePacketCavity(mean,covariance,&packet,1,outside_log_kernel,cavity);
}
// The reference row is 15 means: six conditional motion coordinates, then nine
// fixed-path outputs. Those nine are copied, not taken from another branch.
inline bool fixedPathNine(double yaw,const std::array<double,6>& knot_error,const std::array<double,2>& gain,std::array<double,9>& out){
    if(!std::isfinite(yaw))return false;
    for(double x:knot_error)if(!std::isfinite(x))return false;
    for(double x:gain)if(!std::isfinite(x))return false;
    out[0]=yaw;for(size_t i=0;i<6;++i)out[1+i]=knot_error[i];out[7]=gain[0];out[8]=gain[1];return true;
}
inline bool assembleBranchMean(const std::array<double,6>& motion,const std::array<double,9>& fixed_path,std::array<double,15>& out){
    for(double x:motion)if(!std::isfinite(x))return false;
    for(double x:fixed_path)if(!std::isfinite(x))return false;
    for(size_t i=0;i<6;++i)out[i]=motion[i];
    for(size_t i=0;i<9;++i)out[6+i]=fixed_path[i];
    return true;
}
// Frozen before any variance measurement. The common block is the latest two
// raw packet ids, then sorted into increasing order. Every model receives that
// same list. There is no per-model score, no truth input, and no fixed packet
// number. A passing selection does not build a cavity.
inline constexpr size_t kFrozenCommonBlockSize=2;
inline bool selectCommonObservationBlock(const std::vector<uint64_t>& raw_ids_in_order,size_t block_size,std::vector<uint64_t>& block){
    if(block_size!=kFrozenCommonBlockSize||raw_ids_in_order.size()<block_size)return false;
    for(uint64_t id:raw_ids_in_order)if(!id)return false;
    std::vector<uint64_t> chosen(raw_ids_in_order.end()-static_cast<std::ptrdiff_t>(block_size),raw_ids_in_order.end());
    std::sort(chosen.begin(),chosen.end());
    for(size_t i=1;i<chosen.size();++i)if(chosen[i]<=chosen[i-1])return false;
    block=std::move(chosen);return true;
}
// Also frozen before the measurement. Exact summation costs 2^|B| conditionals.
// It is kept only when the between-branch trace of the six published motion
// coordinates exceeds the mean within-branch trace divided by that cost.
inline bool frozenBlockCostJustified(double between_trace,double within_trace,size_t block_size){
    if(!(between_trace>=0)||!(within_trace>0)||block_size<1||block_size>4)return false;
    return between_trace>within_trace/double(size_t(1)<<block_size);
}
// Identity gate for a future original-model adapter. A passing identity does not
// build a GaussianFaultCavity and is not evidence the original model was cloned.
struct CavitySourceIdentity {
    uint64_t owner{};
    uint64_t frontier_us{};
    uint64_t model{};
    std::vector<uint64_t> block_ids;
    std::vector<uint64_t> outside_ids;
};
inline bool cavitySourceIdentityAccepted(const CavitySourceIdentity& id) {
    if (!id.owner || !id.frontier_us || id.model >= 6) return false;
    if (id.block_ids.empty() || id.block_ids.size() > 4) return false;
    auto ordered = [](const std::vector<uint64_t>& ids) {
        for (size_t i = 0; i < ids.size(); ++i) {
            if (!ids[i]) return false;
            if (i && ids[i] <= ids[i - 1]) return false;
        }
        return true;
    };
    if (!ordered(id.block_ids) || !ordered(id.outside_ids)) return false;
    for (uint64_t block : id.block_ids) for (uint64_t outside : id.outside_ids) if (block == outside) return false;
    return true;
}
// Preserve the mixture for CDFs: moment-matching it into a single Gaussian
// would undo the exact fault marginalization and lose multimodal/atom shape.
inline bool gaussianFaultCavityCdf(const GaussianFaultCavityResult& mixture,size_t axis,double point,bool inclusive,double& result){
    if(axis>=6||!std::isfinite(point)||mixture.components.empty())return false;
    double next=0,total=0;
    for(const auto& c:mixture.components){if(!std::isfinite(c.probability)||c.probability<0)return false;if(c.prior_zero){if(c.probability!=0)return false;continue;}
        const double variance=c.covariance[axis][axis],mean=c.mean[axis];if(!std::isfinite(variance)||variance<0||!std::isfinite(mean))return false;
        const double value=variance>0?.5*std::erfc((mean-point)/std::sqrt(2*variance)):double(inclusive?mean<=point:mean<point);
        next+=c.probability*value;total+=c.probability;
    }
    if(std::abs(total-1)>1e-12||!std::isfinite(next))return false;
    result=next;return true;
}
} // namespace test_local::relative_navigation
