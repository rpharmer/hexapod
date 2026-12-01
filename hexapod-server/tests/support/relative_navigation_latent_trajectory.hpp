#pragma once
#include "relative_navigation_latent_law.hpp"
#include "relative_navigation_continuous_inputs.hpp"
#include "relative_navigation_posterior_update.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE full-history likelihood reference. The original additive Gaussian
// initial/process law is retained, not replaced by exported physical moments.
// All packet fault labels are summed analytically INSIDE each likelihood.
// No old-regime moment merge, raw gating, point deletion or runtime linkage.
class LatentTrajectory {
public:
    using State=std::array<double,13>; // clone(11), persistent camera bias(2)
    struct Evaluation {std::vector<State> path;std::vector<Pair> predicted;double log_likelihood{};};
    struct Failure {size_t frame{};const char* reason{"none"};double height{},roll{},pitch{},gyro_norm{};};
private:
    struct Step {size_t offset{};std::vector<std::vector<double>> root;};
    struct InputSubspace {size_t offset{};std::vector<std::vector<double>> basis;};
    std::vector<InputSubspace> input_subspaces_;
    size_t constrained_dimension_{};
    ContinuousInputSettings settings_;Node node_;PersistentLatentLaw initial_;
    std::vector<ExposureKnot> grid_;std::vector<Step> steps_;
    std::vector<CaptureSlot> slots_;std::vector<TrajectoryRecord> records_;
    uint64_t epoch_{},flow_stream_{},last_host_{},last_raw_{};size_t dimension_{};bool valid_{};
    static TrajectorySquare initialCovariance(const ContinuousInputSettings& s,const Node& node){
        TrajectorySquare p(13);constexpr std::array<size_t,4> map{2,3,11,12};
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)p[map[i]][map[j]]=node.covariance[i][j];
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)p[5+i][5+j]=s.initial_covariance[i][j];
        for(size_t i=0;i<4;++i)for(size_t j=0;j<6;++j)p[map[i]][5+j]=p[5+j][map[i]]=s.initial_motion_input_cross[i][j];
        return p;
    }
    static std::vector<double> anchor(const SharedInputScenario& scenario,const Node& node){
        std::vector<double> out(13);out[2]=node.mean[0];out[3]=node.mean[1];out[11]=node.mean[2];out[12]=node.mean[3];for(size_t i=0;i<6;++i)out[5+i]=scenario.error[i];return out;
    }
    static ExposureKnot correct(ExposureKnot k,const State& x){k.body_gyro.x-=x[5];k.body_gyro.y-=x[6];k.body_gyro.z-=x[7];k.height_m-=x[8];k.roll-=x[9];k.pitch-=x[10];return k;}
    static bool safe(const ExposureKnot& k){
        for(double x:{k.roll,k.pitch,k.height_m,k.vertical_velocity_mps,k.body_gyro.x,k.body_gyro.y,k.body_gyro.z,k.known_world_acceleration.x,k.known_world_acceleration.y,k.known_world_acceleration.z})if(!std::isfinite(x))return false;
        return k.stream&&k.sequence&&k.acquisition_us&&k.calibration_revision&&k.acquisition_qualified&&k.mount.configured&&hexapod_bridge::flow::valid_mount(k.mount)&&
            std::abs(k.roll)<=.3&&std::abs(k.pitch)<=.3&&k.height_m>=.08&&k.height_m<=6&&std::abs(k.vertical_velocity_mps)<=.5&&vecNorm(k.body_gyro)<=.5&&vecNorm(k.known_world_acceleration)<=1&&k.known_world_acceleration.z==0;
    }
    static bool same(const TrajectoryRecord& a,const TrajectoryRecord& b){Record x,y;x.packet=a.packet;y.packet=b.packet;x.evidence=a.evidence;y.evidence=b.evidence;
        x.exogenous_missing_qualified=a.exogenous_missing_qualified;y.exogenous_missing_qualified=b.exogenous_missing_qualified;x.guard_rejected=a.guard_rejected;y.guard_rejected=b.guard_rejected;return sameRecord(x,y);}
    size_t index(uint64_t time)const{for(size_t i=0;i<grid_.size();++i)if(grid_[i].acquisition_us==time)return i;return grid_.size();}
    void retainInputSubspace(size_t offset,const std::vector<std::vector<double>>& rows){
        InputSubspace block;block.offset=offset;
        for(auto row:rows){double original=0;for(double x:row)original+=x*x;if(!original)continue;
            for(unsigned pass=0;pass<2;++pass)for(const auto& old:block.basis){double dot=0;for(size_t j=0;j<row.size();++j)dot+=row[j]*old[j];for(size_t j=0;j<row.size();++j)row[j]-=dot*old[j];}
            double norm=0;for(double x:row)norm+=x*x;if(norm<=1e-24*original)continue;
            for(double& x:row)x/=std::sqrt(norm);
            block.basis.push_back(std::move(row));}
        constrained_dimension_+=block.basis.size();input_subspaces_.push_back(std::move(block));
    }
public:
    // Shared test-local domain/correction contract for physical separators.
    static bool correctPhysicalInput(const ExposureKnot& nominal,const State& state,ExposureKnot& corrected){
        corrected=correct(nominal,state);return safe(corrected);
    }
    LatentTrajectory(ContinuousInputSettings settings,const SharedInputScenario& scenario,const Node& node,const ExposureKnot& initial):settings_(settings),node_(node),
        initial_(initialCovariance(settings,node),[a=anchor(scenario,node)](const auto& d,auto& x){x=a;for(size_t i=0;i<x.size();++i)x[i]+=d[i];return true;},13,{512,128,256,64}){
        if(!settings.declared||!settings.faults.declared||!std::isfinite(settings.faults.probability)||settings.faults.probability<0||settings.faults.probability>1||!positiveNoise(settings.faults.covariance)||!std::isfinite(settings.acceleration_density)||settings.acceleration_density<0||!initial_.valid()||!safe(initial))return;
        for(double g:node.gain)if(!std::isfinite(g))return;
        std::vector<double> zero(initial_.latentDimension()),x;double ignored{};if(!initial_.evaluate(zero,x,ignored))return;State state{};std::copy(x.begin(),x.end(),state.begin());if(!safe(correct(initial,state)))return;
        grid_.push_back(initial);dimension_=initial_.latentDimension();valid_=true;
        std::vector<std::vector<double>> rows(6,std::vector<double>(dimension_));
        for(size_t j=0;j<dimension_;++j){auto unit=zero;unit[j]=1;std::vector<double> displaced;if(!initial_.evaluate(unit,displaced,ignored)){valid_=false;return;}for(size_t k=0;k<6;++k)rows[k][j]=displaced[5+k]-x[5+k];}
        retainInputSubspace(0,rows);
    }
    bool valid()const{return valid_;}size_t dimension()const{return dimension_;}size_t frames()const{return steps_.size();}
    struct GaussianSplit {std::vector<std::vector<double>> inputs,motion;double orthogonality_error{};bool valid{};};
    struct InputInnovationBlock {size_t frame{},begin{},end{};bool operator==(const InputInnovationBlock&)const=default;};
    // Read-only provenance in GaussianSplit::inputs coordinates. Initial and
    // independent process roots are not inferred from a hard-coded rank/order.
    std::vector<InputInnovationBlock> inputInnovationBlocks()const {
        std::vector<InputInnovationBlock> out;if(!valid_)return out;size_t begin=0;
        for(size_t i=0;i<input_subspaces_.size();++i){const size_t end=begin+input_subspaces_[i].basis.size();out.push_back({i,begin,end});begin=end;}
        return out;
    }
    // Original-z ownership by acquisition knot / process root (D0 sparse batch).
    struct ProcessBlock {size_t knot{},begin{},end{};bool operator==(const ProcessBlock&)const=default;};
    std::vector<ProcessBlock> processBlocks()const{
        std::vector<ProcessBlock> out;if(!valid_)return out;
        for(size_t i=0;i<input_subspaces_.size();++i){
            const size_t begin=input_subspaces_[i].offset;
            const size_t end=i+1<input_subspaces_.size()?input_subspaces_[i+1].offset:dimension_;
            if(end<begin||end>dimension_)return {};
            out.push_back({i,begin,end});
        }
        return out;
    }
    // Orthogonal coordinates of the ORIGINAL standard-normal prior, not a
    // Schur approximation in exported physical moments. Complements are local
    // to each independent initial/process block. Correlated initial motion /
    // inputs are supported: conditional motion means then depend on inputs.
    GaussianSplit gaussianSplit()const{
        GaussianSplit out;if(!valid_)return out;
        for(size_t block_index=0;block_index<input_subspaces_.size();++block_index){const auto& block=input_subspaces_[block_index];
            const size_t width=block_index+1<input_subspaces_.size()?input_subspaces_[block_index+1].offset-block.offset:dimension_-block.offset;
            auto basis=block.basis;for(const auto& local: basis){std::vector<double> q(dimension_);for(size_t j=0;j<width;++j)q[block.offset+j]=local[j];out.inputs.push_back(std::move(q));}
            for(size_t axis=0;axis<width;++axis){std::vector<double> q(width);q[axis]=1;
                for(unsigned pass=0;pass<2;++pass)for(const auto& old:basis){double dot=0;for(size_t j=0;j<width;++j)dot+=old[j]*q[j];for(size_t j=0;j<width;++j)q[j]-=dot*old[j];}
                double norm=0;for(double x:q)norm+=x*x;if(norm<=std::pow(64*width*std::numeric_limits<double>::epsilon(),2))continue;
                for(double& x:q)x/=std::sqrt(norm);
                basis.push_back(q);std::vector<double> full(dimension_);for(size_t j=0;j<width;++j)full[block.offset+j]=q[j];out.motion.push_back(std::move(full));}
            if(basis.size()!=width)return out;
            for(size_t i=0;i<width;++i)for(size_t j=0;j<width;++j){double value=0;for(const auto& q:basis)value+=q[i]*q[j];out.orthogonality_error=std::max(out.orthogonality_error,std::abs(value-double(i==j)));}}
        out.valid=out.inputs.size()+out.motion.size()==dimension_&&out.inputs.size()==constrained_dimension_&&out.orthogonality_error<=64*dimension_*std::numeric_limits<double>::epsilon();return out;
    }
    using MotionResponse=std::vector<std::array<double,6>>; // px py vx vy bx by
    bool motionResponse(const std::vector<double>& direction,MotionResponse& result,double& input_null_error)const{
        if(!valid_||direction.size()!=dimension_)return false;
        std::vector<double> zero(initial_.latentDimension()),first(direction.begin(),direction.begin()+initial_.latentDimension()),a,b;double ignored=0;
        if(!initial_.evaluate(zero,a,ignored)||!initial_.evaluate(first,b,ignored))return false;
        constexpr std::array<size_t,6> axes{0,1,2,3,11,12};MotionResponse out(grid_.size());input_null_error=0;
        for(size_t j=0;j<6;++j){out[0][j]=b[axes[j]]-a[axes[j]];input_null_error=std::max(input_null_error,std::abs(b[5+j]-a[5+j]));}
        for(size_t i=1;i<grid_.size();++i){const auto& step=steps_[i-1];std::array<double,10> noise{};for(size_t j=0;j<step.root.size();++j)for(size_t k=0;k<10;++k)noise[k]+=step.root[j][k]*direction[step.offset+j];
            const double dt=(grid_[i].acquisition_us-grid_[i-1].acquisition_us)*1e-6;out[i]=out[i-1];for(size_t axis=0;axis<2;++axis){out[i][axis]+=dt*out[i-1][axis+2]+noise[axis];out[i][axis+2]+=noise[axis+2];}
            for(size_t j=4;j<10;++j)input_null_error=std::max(input_null_error,std::abs(noise[j]));}
        if(input_null_error>128*dimension_*std::numeric_limits<double>::epsilon())return false;
        result=std::move(out);return true;
    }
    const auto& records()const{return records_;}const auto& grid()const{return grid_;}const auto& node()const{return node_;}
    const auto& faultModel()const{return settings_.faults;}
    static double gaussianLog(Pair error,const Noise& r){const double det=r[0][0]*r[1][1]-r[0][1]*r[1][0];return -std::log(2*std::acos(-1.))-.5*(std::log(det)+posteriorQuadratic(error,r));}
    static double logAdd(double a,double b){if(a==-INFINITY)return b;if(b==-INFINITY)return a;const double m=std::max(a,b);return m+std::log(std::exp(a-m)+std::exp(b-m));}
    double packetLog(const Pair& observed,const Pair& predicted,const Noise& camera)const{
        const Pair error{observed[0]-predicted[0],observed[1]-predicted[1]};const double p=settings_.faults.probability;
        return logAdd(p<1?std::log1p(-p)+gaussianLog(error,camera):-INFINITY,p>0?std::log(p)+gaussianLog(error,settings_.faults.covariance):-INFINITY);
    }
    bool declare(const CapturePlan& plan){
        if(!valid_||!plan.epoch||!plan.stream||plan.calibration_revision!=grid_[0].calibration_revision||plan.slots.empty()||slots_.size()+plan.slots.size()>64||
           (epoch_&&(epoch_!=plan.epoch||flow_stream_!=plan.stream)))return false;
        uint64_t sequence=slots_.empty()?0:slots_.back().sequence,end=slots_.empty()?grid_[0].acquisition_us:slots_.back().end_us;
        for(const auto& slot:plan.slots){if(slot.sequence<=sequence||slot.end_us<=end||slot.start_us>=slot.end_us||slot.start_us<grid_[0].acquisition_us)return false;sequence=slot.sequence;end=slot.end_us;}
        slots_.insert(slots_.end(),plan.slots.begin(),plan.slots.end());epoch_=plan.epoch;flow_stream_=plan.stream;return true;
    }
    bool predict(const ExposureKnot& k){
        if(!valid_||steps_.size()>=64||!safe(k)||k.stream!=grid_[0].stream||k.calibration_revision!=grid_[0].calibration_revision||k.sequence<=grid_.back().sequence||k.acquisition_us<=grid_.back().acquisition_us)return false;
        const double dt=(k.acquisition_us-grid_.back().acquisition_us)*1e-6;if(dt>.05)return false;
        TrajectorySquare q(10);const double density=settings_.acceleration_density*settings_.acceleration_density;
        for(size_t a=0;a<2;++a){q[a][a]=density*dt*dt*dt/3;q[a][a+2]=q[a+2][a]=density*dt*dt/2;q[a+2][a+2]=density*dt;}
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)q[4+i][4+j]=dt*settings_.walk_density_covariance[i][j];
        Step step;step.offset=dimension_;double error=0;if(!momentRoot(q,step.root,error)||dimension_+step.root.size()>512)return false;
        std::vector<std::vector<double>> rows(6,std::vector<double>(step.root.size()));for(size_t i=0;i<6;++i)for(size_t j=0;j<step.root.size();++j)rows[i][j]=step.root[j][4+i];
        retainInputSubspace(dimension_,rows);dimension_+=step.root.size();steps_.push_back(std::move(step));grid_.push_back(k);return true;
    }
    bool update(const TrajectoryRecord& record,uint64_t host){
        const auto& p=record.packet;if(!valid_||host<last_host_||p.stream!=flow_stream_||p.calibration_revision!=grid_[0].calibration_revision||!p.interval_qualified||!p.independent_camera_noise||p.arrival_us>host||p.end_us>host||!positiveNoise(p.camera_noise))return false;
        for(double v:p.mean_rate)if(!std::isfinite(v))return false;
        if((record.evidence!=Evidence::RawRetained&&record.evidence!=Evidence::ExogenousMissing)||(record.evidence==Evidence::ExogenousMissing&&!record.exogenous_missing_qualified))return false;
        const auto slot=std::find_if(slots_.begin(),slots_.end(),[&](const auto& s){return s.sequence==p.sequence&&s.start_us==p.start_us&&s.end_us==p.end_us;});
        if(slot==slots_.end()||index(p.start_us)>=index(p.end_us)||index(p.end_us)==grid_.size())return false;
        for(const auto& old:records_)if(old.packet.sequence==p.sequence){if(!same(old,record))return false;last_host_=host;return true;}
        records_.push_back(record);std::sort(records_.begin(),records_.end(),[](const auto& a,const auto& b){return a.packet.sequence<b.packet.sequence;});last_host_=host;if(record.evidence==Evidence::RawRetained)last_raw_=std::max(last_raw_,p.end_us);return true;
    }
    bool complete()const{return valid_&&slots_.size()==records_.size();}
    bool eligible(uint64_t host)const{return complete()&&last_raw_&&host>=last_host_&&host>=grid_.back().acquisition_us&&host-last_raw_<=50000&&host-grid_.back().acquisition_us<=50000;}
    // Density-corrected PROPOSAL transport, not a bounded replacement prior.
    // The INPUT envelope is convex: affine scalar bounds and gyro balls on
    // cumulative input errors. This is NOT the additional image projection
    // domain (beam angle/range), which evaluate still checks independently.
    // This ray map is a bijection R^r -> interior(D_input) on the input-error
    // subspace only. Unconstrained
    // orthogonal motion directions remain IDENTICAL. det J = s^(r+2), not
    // s^(n+2); shrinking irrelevant motion latents destroys proposal overlap.
    bool transport(const std::vector<double>& center,const std::vector<double>& raw,std::vector<double>& mapped,double& log_determinant)const{
        if(center.size()!=dimension_||raw.size()!=dimension_)return false;
        const auto inputs=[&](const auto& z,std::vector<std::array<double,6>>& out){std::vector<double> first(z.begin(),z.begin()+initial_.latentDimension()),x;double ignored=0;if(!initial_.evaluate(first,x,ignored))return false;
            out.resize(grid_.size());for(size_t j=0;j<6;++j)out[0][j]=x[5+j];for(size_t i=1;i<grid_.size();++i){out[i]=out[i-1];const auto& step=steps_[i-1];for(size_t j=0;j<step.root.size();++j)for(size_t k=0;k<6;++k)out[i][k]+=step.root[j][4+k]*z[step.offset+j];}return true;};
        std::vector<std::array<double,6>> a,b;if(!inputs(center,a)||!inputs(raw,b))return false;double gauge=0;
        for(size_t i=0;i<grid_.size();++i){const auto& k=grid_[i];const std::array<double,3> g{k.body_gyro.x-a[i][0],k.body_gyro.y-a[i][1],k.body_gyro.z-a[i][2]};double norm=0,d2=0,dot=0;
            for(size_t j=0;j<3;++j){const double d=a[i][j]-b[i][j];norm+=g[j]*g[j];d2+=d*d;dot+=g[j]*d;}if(norm>=.25)return false;
            if(d2){const double root=std::sqrt(dot*dot+d2*(.25-norm));const double reciprocal=dot>=0?(root+dot)/(.25-norm):d2/(root-dot);gauge=std::max(gauge,reciprocal);}
            for(size_t j=0;j<3;++j){const double nominal=j==0?k.height_m:j==1?k.roll:k.pitch,lo=j==0?.08:-.3,hi=j==0?6:.3,value=nominal-a[i][3+j],d=a[i][3+j]-b[i][3+j];
                if(value<=lo||value>=hi)return false;
                gauge=std::max(gauge,d>=0?d/(hi-value):-d/(value-lo));}}
        const double scale=1/std::sqrt(1+gauge*gauge);if(!std::isfinite(scale)||scale<=0)return false;auto value=raw;
        for(const auto& block:input_subspaces_)for(const auto& direction:block.basis){double dot=0;for(size_t j=0;j<direction.size();++j)dot+=direction[j]*(raw[block.offset+j]-center[block.offset+j]);for(size_t j=0;j<direction.size();++j)value[block.offset+j]+=(scale-1)*dot*direction[j];}
        log_determinant=(constrained_dimension_+2)*std::log(scale);mapped=std::move(value);return true;
    }
    bool evaluate(const std::vector<double>& z,Evaluation& result,bool likelihood=true,Failure* failure=nullptr)const{
        if(!valid_||z.size()!=dimension_)return false;
        for(double value:z)if(!std::isfinite(value))return false;
        Evaluation next;next.path.resize(grid_.size());std::vector<double> initial_z(z.begin(),z.begin()+initial_.latentDimension()),initial_state;double ignored{};
        if(!initial_.evaluate(initial_z,initial_state,ignored))return false;
        std::copy(initial_state.begin(),initial_state.end(),next.path[0].begin());
        const auto reject=[&](size_t frame,const char* why,const ExposureKnot& k){if(failure)*failure={frame,why,k.height_m,k.roll,k.pitch,vecNorm(k.body_gyro)};return false;};
        std::vector<ExposureKnot> corrected(grid_.size());corrected[0]=correct(grid_[0],next.path[0]);if(!safe(corrected[0]))return reject(0,"initial_input_out_of_domain",corrected[0]);std::vector<Pair> slices(grid_.size());
        for(size_t i=1;i<grid_.size();++i){const auto& step=steps_[i-1];std::array<double,10> noise{};for(size_t j=0;j<step.root.size();++j)for(size_t k=0;k<10;++k)noise[k]+=step.root[j][k]*z[step.offset+j];
            const auto& old=next.path[i-1];auto& x=next.path[i];x=old;for(size_t j=0;j<6;++j)x[5+j]+=noise[4+j];corrected[i]=correct(grid_[i],x);if(!safe(corrected[i]))return reject(i,"predicted_input_out_of_domain",corrected[i]);
            const double dt=(grid_[i].acquisition_us-grid_[i-1].acquisition_us)*1e-6;
            for(size_t a=0;a<2;++a){const double acceleration=a?grid_[i].known_world_acceleration.y:grid_[i].known_world_acceleration.x;
                x[a]+=dt*old[a+2]+.5*dt*dt*acceleration+noise[a];x[a+2]+=dt*acceleration+noise[a+2];}
            const double r=.5*(corrected[i-1].roll+corrected[i].roll),p=.5*(corrected[i-1].pitch+corrected[i].pitch);
            x[4]=principalAngleRad(old[4]+dt*(std::sin(r)*corrected[i].body_gyro.y+std::cos(r)*corrected[i].body_gyro.z)/std::cos(p));
            ExposureMotion a{},b{};for(size_t j=0;j<5;++j){a[j]=old[j];b[j]=x[j];}if(!ExposureFilter::imageSlice(corrected[i-1],corrected[i],a,b,{},slices[i]))return reject(i,"exposure_projection_out_of_domain",corrected[i]);
            for(double value:x)if(!std::isfinite(value))return false;
        }
        for(const auto& record:records_){const auto& packet=record.packet;const size_t begin=index(packet.start_us),end=index(packet.end_us);Pair predicted{-next.path[end][11],-next.path[end][12]};
            for(size_t i=begin+1;i<=end;++i){const double weight=double(grid_[i].acquisition_us-grid_[i-1].acquisition_us)/(packet.end_us-packet.start_us);for(size_t axis=0;axis<2;++axis)predicted[axis]+=weight*(1-node_.gain[axis])*slices[i][axis];}
            next.predicted.push_back(predicted);if(likelihood&&record.evidence==Evidence::RawRetained)next.log_likelihood+=packetLog(packet.mean_rate,predicted,packet.camera_noise);
        }
        if(!std::isfinite(next.log_likelihood))return false;
        result=std::move(next);return true;
    }
};
}
