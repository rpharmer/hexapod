#pragma once
#include "practical_tail_episode.hpp"

namespace practical_local::tail {
enum class JointScore:uint8_t { Density,BlockMaximum };
// Next-candidate foundation ONLY. The old Gaussian marginals remain unchanged.
// These are explicitly calibrated prediction sets, not Gaussian confidence
// intervals or a proof that native noise obeys a synthetic calibration law.
struct OutputScores {
    std::array<double,3> values{}; // |height|/sd, planar marginal radius, joint density score
    uint64_t density_signature{};
    CalibrationContext context{};
    JointScore method{JointScore::Density};
};
// Prepared calibration data, not an authority certificate. A caller must bind
// it to an independently frozen source/manifest checksum. No native admission.
struct QuantileRecord {
    uint64_t density_signature{};CalibrationContext context{};JointScore method{JointScore::Density};
    uint64_t group{};size_t samples{},rank{};std::array<double,3> thresholds{};
};
inline std::optional<OutputScores> outputScores(const Density& shape,const Vector& error,const Matrix& c,CalibrationContext context,JointScore method=JointScore::Density){
    if(!context.synthetic_exchangeable||!context.geometry||!context.noise_law||!context.source_epoch||
       c[0][0]>.02*.02||c[1][1]>.06*.06||c[2][2]>.06*.06)return std::nullopt;
    if(!shape.valid()||!standardizedError(error,c)||uint8_t(method)>1)return std::nullopt;
    // The planar marginal uses C_vv, not the last two components of a joint
    // whitening (which would condition on height and report a different set).
    const double l11=std::sqrt(c[1][1]),l21=c[2][1]/l11,remainder=c[2][2]-l21*l21;
    if(!(remainder>0)||!std::isfinite(remainder))return std::nullopt;
    const double x=error[1]/l11,y=(error[2]-l21*x)/std::sqrt(remainder);
    OutputScores out{{std::abs(error[0])/std::sqrt(c[0][0]),std::hypot(x,y),0},shape.signature(),context,method};
    if(method==JointScore::Density){const auto joint=episodeScore(shape,error,c);if(!joint)return std::nullopt;out.values[2]=*joint;}
    else out.values[2]=std::max(out.values[0],out.values[1]);
    for(double value:out.values)if(!std::isfinite(value))return std::nullopt;return out;
}
class OutputRegions {
public:
    static OutputRegions restore(const Density& shape,const QuantileRecord& record,CalibrationContext expected){
        OutputRegions out;
        if(!shape.valid()||record.density_signature!=shape.signature()||record.context!=expected||!expected.synthetic_exchangeable||
           !expected.geometry||!expected.noise_law||!expected.source_epoch||record.samples<19||record.samples>kMaxCalibration||
           record.rank!=(95*(record.samples+1)+99)/100||record.group<1||record.group>3||uint8_t(record.method)>1){
            out.reason_="invalid_frozen_quantile_record";return out;}
        for(double q:record.thresholds)if(!std::isfinite(q)){out.reason_="invalid_frozen_quantile";return out;}
        if(record.thresholds[0]<0||record.thresholds[1]<0||
           (record.method==JointScore::BlockMaximum&&record.thresholds[2]<std::max(record.thresholds[0],record.thresholds[1]))){
            out.reason_="invalid_frozen_region_shape";return out;}
        out.signature_=record.density_signature;out.context_=record.context;out.method_=record.method;out.group_=record.group;
        out.samples_=record.samples;out.rank_=record.rank;out.thresholds_=record.thresholds;out.available_=true;
        out.reason_="restored_test_local_quantile_record";return out;
    }
    static OutputRegions fit(const Density& shape,const std::vector<OutputScores>& samples,CalibrationContext context,uint64_t group=0){
        OutputRegions out;out.context_=context;out.signature_=shape.signature();out.samples_=samples.size();
        out.group_=group;
        if(!shape.valid()||samples.empty()||samples.size()>kMaxCalibration||!context.synthetic_exchangeable||
           !context.geometry||!context.noise_law||!context.source_epoch){out.reason_="invalid_calibration_contract";return out;}
        out.rank_=(95*(samples.size()+1)+99)/100;
        out.method_=samples.front().method;if(uint8_t(out.method_)>1){out.reason_="invalid_score_method";return out;}
        if(out.rank_>samples.size()){out.reason_="finite_95_percent_rank_unavailable";return out;}
        std::array<std::vector<double>,3> scores;
        for(const auto& sample:samples){
            if(sample.density_signature!=out.signature_||!(sample.context==context)||sample.method!=out.method_||sample.values[0]<0||sample.values[1]<0||
               (out.method_==JointScore::BlockMaximum&&(sample.values[2]!=std::max(sample.values[0],sample.values[1])))){
                out.reason_="mixed_or_invalid_calibration_scores";return out;}
            for(size_t k=0;k<3;++k){if(!std::isfinite(sample.values[k])){out.reason_="nonfinite_calibration_score";return out;}scores[k].push_back(sample.values[k]);}
        }
        for(size_t k=0;k<3;++k){std::sort(scores[k].begin(),scores[k].end());out.thresholds_[k]=scores[k][out.rank_-1];}
        out.available_=true;out.reason_="test_local_calibrated_output_regions";return out;
    }
    // Fixed conservative union over ALL three prospectively declared groups.
    // No runtime truth/noise-class selector and no pooled average hiding a miss.
    static OutputRegions envelope(const std::array<OutputRegions,3>& groups){
        OutputRegions out=groups[0];out.available_=false;unsigned mask=0;
        for(const auto& group:groups){
            if(!group.available_||group.group_<1||group.group_>3||(mask&(1U<<group.group_))||group.groups_!=1||
               group.signature_!=out.signature_||group.context_!=out.context_||group.method_!=out.method_||
               group.samples_!=out.samples_||group.rank_!=out.rank_){out.reason_="incomplete_or_mixed_envelope";return out;}
            mask|=1U<<group.group_;for(size_t k=0;k<3;++k)out.thresholds_[k]=std::max(out.thresholds_[k],group.thresholds_[k]);
        }
        out.available_=mask==14;out.groups_=3;out.group_=0;out.reason_="fixed_three_group_calibration_envelope";return out;
    }
    std::optional<std::array<bool,3>> contains(const Density& shape,const Vector& error,const Matrix& c,CalibrationContext context)const{
        if(!available_||shape.signature()!=signature_||!(context==context_))return std::nullopt;
        const auto score=outputScores(shape,error,c,context,method_);if(!score)return std::nullopt;
        std::array<bool,3> result{};for(size_t k=0;k<3;++k)result[k]=score->values[k]<=thresholds_[k];return result;
    }
    bool available()const{return available_;}
    bool matches(const Density& shape,CalibrationContext context)const{
        return available_&&shape.valid()&&shape.signature()==signature_&&context==context_;
    }
    const char* reason()const{return reason_;}
    const std::array<double,3>& thresholds()const{return thresholds_;}
    size_t rank()const{return rank_;}
    size_t samples()const{return samples_;}
    size_t groups()const{return groups_;}
    JointScore method()const{return method_;}
    static constexpr bool control_authority=false,uncertainty_qualified=false;
private:
    std::array<double,3> thresholds_{};CalibrationContext context_{};uint64_t signature_{};
    size_t rank_{},samples_{},groups_{1};uint64_t group_{};JointScore method_{JointScore::Density};
    bool available_{};const char* reason_{"uninitialized"};
};
struct RegionExtent {std::array<double,6> half_width{};bool useful{};};
// Exact coordinate-projection extents of the height band, planar ellipse and
// joint cylinder. Caps are derived from the OLD maximum Gaussian-region
// extents at the unchanged 20mm / 60mm/s per-axis standard-deviation limits.
inline std::optional<RegionExtent> blockExtent(const OutputRegions& region,const Matrix& c){
    if(!region.available()||region.method()!=JointScore::BlockMaximum||!standardizedError({},c)||
       c[0][0]>.02*.02||c[1][1]>.06*.06||c[2][2]>.06*.06)return std::nullopt;
    const auto& q=region.thresholds();RegionExtent out;
    out.half_width={q[0]*std::sqrt(c[0][0]),q[1]*std::sqrt(c[1][1]),q[1]*std::sqrt(c[2][2]),
                    q[2]*std::sqrt(c[0][0]),q[2]*std::sqrt(c[1][1]),q[2]*std::sqrt(c[2][2])};
    const std::array<double,6> caps{1.959963984540054*.02,std::sqrt(5.991464547107979)*.06,std::sqrt(5.991464547107979)*.06,
        std::sqrt(7.814727903251179)*.02,std::sqrt(7.814727903251179)*.06,std::sqrt(7.814727903251179)*.06};
    out.useful=true;for(size_t k=0;k<6;++k)if(!std::isfinite(out.half_width[k])||out.half_width[k]<0||out.half_width[k]>caps[k])out.useful=false;
    return out;
}
} // namespace practical_local::tail
