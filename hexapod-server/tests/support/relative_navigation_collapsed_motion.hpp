#pragma once
#include "relative_navigation_latent_integral.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE ONLY. Condition on original orthogonal input-history coordinates;
// integrate the remaining ORIGINAL Gaussian motion coordinates analytically.
// There is no nonlinear Gaussian re-anchoring or likelihood surrogate here.
struct CollapsedMotionPoint {
    struct Packet {uint64_t sequence{};Pair observed{},offset{};Noise camera{};std::array<std::vector<double>,2> h;};
    bool valid{};std::string reason{"not_constructed"};
    std::array<double,15> baseline{};std::vector<Packet> packets;
    std::array<std::vector<double>,6> output_rows;
    std::vector<double> joint_mean;TrajectorySquare joint_covariance;
    double log_input_density_correction{},input_null_error{};
};
// Batch independent rows, never the reduction dimension. Every Gram entry
// still receives exactly the original increasing-k multiply/add sequence.
inline bool orderedColumnMotionGram(const std::vector<std::vector<double>>& rows,size_t rank,TrajectorySquare& result) {
    const size_t n=rows.size();for(const auto& row:rows)if(row.size()!=rank)return false;
    TrajectorySquare next(n);std::vector<double> columns(rank*n);
    for(size_t k=0;k<rank;++k)for(size_t j=0;j<n;++j)columns[k*n+j]=rows[j][k];
    size_t i=0;
    for(;i+4<=n;i+=4) {
        auto* a=next[i];auto* b=next[i+1];auto* c=next[i+2];auto* d=next[i+3];
        for(size_t k=0;k<rank;++k) {
            const double x=rows[i][k],y=rows[i+1][k],z=rows[i+2][k],w=rows[i+3][k];const auto* column=columns.data()+k*n;
            // The small triangular head precedes the common rectangular tail.
            for(size_t j=i;j<i+4;++j){a[j]+=x*column[j];if(j>=i+1)b[j]+=y*column[j];if(j>=i+2)c[j]+=z*column[j];if(j>=i+3)d[j]+=w*column[j];}
            #if defined(__GNUC__)
            #pragma GCC ivdep
            #endif
            for(size_t j=i+4;j<n;++j){const double value=column[j];a[j]+=x*value;b[j]+=y*value;c[j]+=z*value;d[j]+=w*value;}
        }
    }
    for(;i<n;++i) {
        auto* target=next[i];
        for(size_t k=0;k<rank;++k){const double value=rows[i][k];const auto* column=columns.data()+k*n;
            #if defined(__GNUC__)
            #pragma GCC ivdep
            #endif
            for(size_t j=i;j<n;++j)target[j]+=value*column[j];}
    }
    for(size_t a=0;a<n;++a)for(size_t b=a+1;b<n;++b)next[b][a]=next[a][b];
    result=std::move(next);return true;
}
class CollapsedMotionModel {
    LatentTrajectory model_;LatentTrajectory::GaussianSplit split_;
    std::vector<LatentTrajectory::MotionResponse> response_;double null_error_{};bool valid_{};
    std::vector<long double> feature_covariance_;size_t feature_count_{};
    bool prepareFeatures() {
        // Exact prior contraction, cached once per model. Features are final
        // motion(6), then camera bias(2) and XY displacement increment(2) at
        // EVERY knot. Retaining knot-specific bias avoids a constant-bias
        // assumption. No feature is conditioned, discarded or inverted here.
        const size_t n=6+4*model_.grid().size(),rank=response_.size();
        std::vector<std::vector<double>> rows(n,std::vector<double>(rank));
        for(size_t k=0;k<rank;++k) {
            for(size_t a=0;a<6;++a)rows[a][k]=response_[k].back()[a];
            for(size_t i=0;i<model_.grid().size();++i)for(size_t a=0;a<2;++a){rows[6+4*i+a][k]=response_[k][i][4+a];if(i)rows[8+4*i+a][k]=response_[k][i][a]-response_[k][i-1][a];}
        }
        feature_count_=n;feature_covariance_.assign(n*n,0);
        // Contraction changes association. Retain guard digits in this small
        // cached algebra, not rounded double covariance differences; otherwise
        // long, tightly conditioned histories amplify its Gram roundoff.
        for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){long double value=0;for(size_t k=0;k<rank;++k)value+=static_cast<long double>(rows[i][k])*rows[j][k];if(!std::isfinite(value))return false;feature_covariance_[i*n+j]=feature_covariance_[j*n+i]=value;}
        return true;
    }
public:
    explicit CollapsedMotionModel(const LatentTrajectory& model,bool cache_features=false):model_(model),split_(model.gaussianSplit()){
        if(!model_.complete()||!split_.valid)return;
        for(const auto& direction:split_.motion){LatentTrajectory::MotionResponse path;double error=0;if(!model_.motionResponse(direction,path,error))return;null_error_=std::max(null_error_,error);response_.push_back(std::move(path));}
        if(cache_features&&!prepareFeatures())return;
        valid_=true;
    }
    bool valid()const{return valid_;}size_t inputDimension()const{return split_.inputs.size();}size_t motionDimension()const{return split_.motion.size();}
    const auto& model()const{return model_;}const auto& split()const{return split_;}
    bool expand(const std::vector<double>& input,std::vector<double>& full)const{
        if(!valid_||input.size()!=inputDimension())return false;
        std::vector<double> next(model_.dimension());for(size_t j=0;j<input.size();++j){if(!std::isfinite(input[j]))return false;for(size_t i=0;i<next.size();++i)next[i]+=split_.inputs[j][i]*input[j];}full=std::move(next);return true;
    }
    CollapsedMotionPoint point(const std::vector<double>& raw_input,bool transport=true,bool column_gram=false,bool feature_gram=false)const{
        if(feature_gram&&(column_gram||feature_count_!=6+4*model_.grid().size())){CollapsedMotionPoint invalid;invalid.reason="invalid_feature_gram_contract";return invalid;}
        CollapsedMotionPoint out;std::vector<double> full;if(!expand(raw_input,full)){out.reason="invalid_input_coordinates";return out;}
        auto physical=full;double determinant=0;if(transport&&!model_.transport(std::vector<double>(model_.dimension()),full,physical,determinant)){out.reason="input_transport_failed";return out;}
        out.log_input_density_correction=determinant;for(size_t i=0;i<full.size();++i)out.log_input_density_correction+=.5*(full[i]*full[i]-physical[i]*physical[i]);
        LatentTrajectory::Evaluation value;if(!model_.evaluate(physical,value,false)){out.reason="unsupported_conditional_input_path";return out;}
        const auto& last=value.path.back();for(size_t i=0;i<4;++i)out.baseline[i]=last[i];out.baseline[4]=last[11];out.baseline[5]=last[12];out.baseline[6]=last[4];for(size_t i=0;i<6;++i)out.baseline[7+i]=last[5+i];out.baseline[13]=model_.node().gain[0];out.baseline[14]=model_.node().gain[1];
        for(size_t axis=0;axis<6;++axis){out.output_rows[axis].resize(response_.size());for(size_t j=0;j<response_.size();++j)out.output_rows[axis][j]=response_[j].back()[axis];}
        const auto& grid=model_.grid();std::vector<std::array<Pair,2>> velocity_rows(grid.size());
        const auto corrected=[](ExposureKnot k,const auto& x){k.body_gyro.x-=x[5];k.body_gyro.y-=x[6];k.body_gyro.z-=x[7];k.height_m-=x[8];k.roll-=x[9];k.pitch-=x[10];return k;};
        for(size_t i=1;i<grid.size();++i){const double dt=(grid[i].acquisition_us-grid[i-1].acquisition_us)*1e-6;const auto a=corrected(grid[i-1],value.path[i-1]),b=corrected(grid[i],value.path[i]);
            ExposureMotion qa{},qb{};qa[4]=value.path[i-1][4];qb[4]=value.path[i][4];Pair offset{};if(!ExposureFilter::imageSlice(a,b,qa,qb,{},offset)){out.reason="unsupported_motion_projection";return out;}
            for(size_t direction=0;direction<2;++direction){auto displaced=qb;displaced[direction]=dt;Pair projected{};if(!ExposureFilter::imageSlice(a,b,qa,displaced,{},projected)){out.reason="unsupported_affine_motion_probe";return out;}for(size_t axis=0;axis<2;++axis)velocity_rows[i][axis][direction]=projected[axis]-offset[axis];}}
        const auto index=[&](uint64_t stamp){for(size_t i=0;i<grid.size();++i)if(grid[i].acquisition_us==stamp)return i;return grid.size();};
        using Coefficient=std::pair<size_t,long double>;std::vector<std::vector<Coefficient>> features;
        if(feature_gram)for(size_t a=0;a<6;++a)features.push_back({{a,1}});
        for(size_t record_index=0;record_index<model_.records().size();++record_index){const auto& record=model_.records()[record_index];if(record.evidence!=Evidence::RawRetained)continue;
            CollapsedMotionPoint::Packet packet;packet.sequence=record.packet.sequence;packet.observed=record.packet.mean_rate;packet.offset=value.predicted[record_index];packet.camera=record.packet.camera_noise;
            const size_t begin=index(record.packet.start_us),end=index(record.packet.end_us);for(size_t axis=0;axis<2;++axis){packet.h[axis].resize(response_.size());for(size_t j=0;j<response_.size();++j){double h=-response_[j][end][4+axis];
                    for(size_t i=begin+1;i<=end;++i){const double weight=double(grid[i].acquisition_us-grid[i-1].acquisition_us)/(record.packet.end_us-record.packet.start_us),dt=(grid[i].acquisition_us-grid[i-1].acquisition_us)*1e-6;
                        for(size_t direction=0;direction<2;++direction)h+=weight*(1-model_.node().gain[axis])*velocity_rows[i][axis][direction]*(response_[j][i][direction]-response_[j][i-1][direction])/dt;}
                    if(!std::isfinite(h)){out.reason="nonfinite_motion_row";return out;}packet.h[axis][j]=h;}}
            if(feature_gram)for(size_t a=0;a<2;++a) {
                std::vector<Coefficient> row{{6+4*end+a,-1}};
                for(size_t i=begin+1;i<=end;++i){const double weight=double(grid[i].acquisition_us-grid[i-1].acquisition_us)/(record.packet.end_us-record.packet.start_us),dt=(grid[i].acquisition_us-grid[i-1].acquisition_us)*1e-6;
                    for(size_t d=0;d<2;++d)row.push_back({8+4*i+d,static_cast<long double>(weight)*(1-model_.node().gain[a])*velocity_rows[i][a][d]/dt});}
                features.push_back(std::move(row));
            }
            out.packets.push_back(std::move(packet));}
        const size_t n=6+2*out.packets.size();std::vector<std::vector<double>> rows(out.output_rows.begin(),out.output_rows.end());out.joint_mean.assign(out.baseline.begin(),out.baseline.begin()+6);
        for(const auto& packet:out.packets)for(size_t axis=0;axis<2;++axis){rows.push_back(packet.h[axis]);out.joint_mean.push_back(packet.offset[axis]);}
        if(feature_gram) {
            out.joint_covariance=TrajectorySquare(n);
            // B Cov(features) B': preserves all temporal/output/packet cross
            // terms, including overlapping exposures and initial correlation.
            // The original full motion H rows remain for independent oracles.
            for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){long double value=0;for(const auto& a:features[i])for(const auto& b:features[j])value+=a.second*b.second*feature_covariance_[a.first*feature_count_+b.first];out.joint_covariance[i][j]=out.joint_covariance[j][i]=static_cast<double>(value);}
        }
        else if(column_gram) {
            if(!orderedColumnMotionGram(rows,response_.size(),out.joint_covariance)){out.reason="invalid_ordered_gram_rows";return out;}
        }
        else {out.joint_covariance=TrajectorySquare(n);for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){double covariance=0;for(size_t k=0;k<response_.size();++k)covariance+=rows[i][k]*rows[j][k];out.joint_covariance[i][j]=out.joint_covariance[j][i]=covariance;}}
        out.input_null_error=null_error_;out.valid=true;out.reason="original_conditional_affine_motion";return out;
    }
};
struct CollapsedGaussian {
    std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};
    double log_weight{};uint64_t fault_mask{};size_t node{},group{};
};
struct MotionBranch {std::vector<double> mean;TrajectorySquare covariance;double log_weight{};uint64_t fault_mask{};};
inline bool validMotionPoint(const CollapsedMotionPoint& point){
    const size_t n=6+2*point.packets.size();if(!point.valid||point.packets.size()>64||point.joint_mean.size()!=n||point.joint_covariance.n!=n||point.joint_covariance.values.size()!=n*n)return false;
    const size_t rank=point.output_rows[0].size();if(rank>512)return false;
    for(const auto& row:point.output_rows){if(row.size()!=rank)return false;for(double x:row)if(!std::isfinite(x))return false;}
    for(double x:point.baseline)if(!std::isfinite(x))return false;
    for(double x:point.joint_mean)if(!std::isfinite(x))return false;
    for(double x:point.joint_covariance.values)if(!std::isfinite(x))return false;
    for(const auto& packet:point.packets){if(!positiveNoise(packet.camera))return false;for(double x:packet.observed)if(!std::isfinite(x))return false;
        for(double x:packet.offset)if(!std::isfinite(x))return false;
        for(const auto& row:packet.h){if(row.size()!=rank)return false;for(double x:row)if(!std::isfinite(x))return false;}}
    return true;
}
inline bool conditionMotionPacket(const CollapsedMotionPoint& point,const MotionBranch& old,size_t at,const Noise& noise,MotionBranch& next){
    const size_t n=old.mean.size(),a=6+2*at,b=a+1;if(at>=point.packets.size()||n!=point.joint_mean.size())return false;
    std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};h[0][a]=h[1][b]=1;std::vector<Pair> cross(n),gain(n);for(size_t j=0;j<n;++j)cross[j]={old.covariance[j][a],old.covariance[j][b]};
    next.mean.resize(n);next.covariance=TrajectorySquare(n);const auto& observed=point.packets[at].observed;
    const auto update=conditionGaussianPrepared(old.mean,old.covariance,h,Pair{observed[0]-old.mean[a],observed[1]-old.mean[b]},noise,n,cross,gain,next.mean,next.covariance,true);
    if(!update.valid)return false;
    next.log_weight=old.log_weight+update.log_likelihood;next.fault_mask=old.fault_mask;return true;
}
inline bool extractMotionGaussian(const CollapsedMotionPoint& point,const MotionBranch& state,CollapsedGaussian& result){
    if(state.mean.size()<6||state.covariance.n!=state.mean.size()||state.covariance.values.size()!=state.mean.size()*state.mean.size())return false;
    CollapsedGaussian next;next.mean=point.baseline;next.log_weight=state.log_weight;next.fault_mask=state.fault_mask;
    for(size_t i=0;i<6;++i){next.mean[i]=state.mean[i];for(size_t j=0;j<6;++j)next.covariance[i][j]=state.covariance[i][j];}
    for(double value:next.mean)if(!std::isfinite(value))return false;
    for(size_t i=0;i<6;++i)if(!std::isfinite(next.covariance[i][i])||next.covariance[i][i]<0)return false;
    if(!detail::covariancePsd(next.covariance,6))return false;
    result=std::move(next);return true;
}
struct ExactMotionMixture {bool valid{};std::string reason{"not_solved"};double log_evidence{};std::vector<CollapsedGaussian> components;};
inline ExactMotionMixture enumerateMotionFaults(const CollapsedMotionPoint& point,const FaultModel& faults,unsigned maximum_raw=4){
    ExactMotionMixture out;if(!validMotionPoint(point)||!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!positiveNoise(faults.covariance)||maximum_raw>12||point.packets.size()>maximum_raw){out.reason="invalid_or_exhausted_exact_motion_contract";return out;}
    std::vector<MotionBranch> bank{{point.joint_mean,point.joint_covariance,0,0}};
    for(size_t at=0;at<point.packets.size();++at){std::vector<MotionBranch> next;
        for(const auto& old:bank)for(unsigned fault=0;fault<2;++fault){const double probability=fault?faults.probability:1-faults.probability;if(probability==0)continue;MotionBranch branch;
            if(!conditionMotionPacket(point,old,at,fault?faults.covariance:point.packets[at].camera,branch)){out.reason="conditional_motion_update_failed";return out;}
            branch.log_weight+=std::log(probability);if(fault)branch.fault_mask|=uint64_t(1)<<at;next.push_back(std::move(branch));}bank=std::move(next);}
    double evidence=-INFINITY;for(const auto& branch:bank){CollapsedGaussian component;if(!extractMotionGaussian(point,branch,component)){out.reason="invalid_conditional_motion_covariance";return out;}evidence=LatentTrajectory::logAdd(evidence,component.log_weight);out.components.push_back(std::move(component));}
    out.valid=std::isfinite(evidence);out.log_evidence=evidence;out.reason="all_conditional_fault_histories_exact";return out;
}
struct SampledMotionPath {bool valid{};std::string reason{"not_sampled"};CollapsedGaussian component;double log_proposal_probability{};};
template<class Random>SampledMotionPath sampleMotionFaultPath(const CollapsedMotionPoint& point,const FaultModel& faults,Random& random){
    SampledMotionPath out;if(!validMotionPoint(point)||!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!positiveNoise(faults.covariance)){out.reason="invalid_sampled_motion_contract";return out;}
    MotionBranch current{point.joint_mean,point.joint_covariance,0,0};double importance=0;
    for(size_t at=0;at<point.packets.size();++at){std::array<double,2> log_probability{-INFINITY,-INFINITY};const size_t a=6+2*at,b=a+1;
        for(unsigned fault=0;fault<2;++fault){const double prior=fault?faults.probability:1-faults.probability;if(prior==0)continue;Noise innovation=fault?faults.covariance:point.packets[at].camera;
            innovation[0][0]+=current.covariance[a][a];innovation[0][1]+=current.covariance[a][b];innovation[1][0]+=current.covariance[b][a];innovation[1][1]+=current.covariance[b][b];
            if(!positiveNoise(innovation)){out.reason="invalid_conditional_motion_innovation";return out;}log_probability[fault]=std::log(prior)+LatentTrajectory::gaussianLog(Pair{point.packets[at].observed[0]-current.mean[a],point.packets[at].observed[1]-current.mean[b]},innovation);}
        const double normalizer=LatentTrajectory::logAdd(log_probability[0],log_probability[1]);if(!std::isfinite(normalizer)){out.reason="nonfinite_fault_proposal";return out;}
        const bool fault=std::log(std::ldexp(double(random.bits()>>12)+.5,-52))<log_probability[1]-normalizer;
        MotionBranch next;if(!conditionMotionPacket(point,current,at,fault?faults.covariance:point.packets[at].camera,next)){out.reason="conditional_motion_update_failed";return out;}
        if(fault)next.fault_mask|=uint64_t(1)<<at;
        out.log_proposal_probability+=log_probability[fault]-normalizer;importance+=normalizer;current=std::move(next);}
    current.log_weight=importance;if(!extractMotionGaussian(point,current,out.component)){out.reason="invalid_sampled_motion_covariance";return out;}
    out.valid=true;out.reason="predictive_fault_proposal_with_exact_importance_correction_no_resampling";return out;
}
}
