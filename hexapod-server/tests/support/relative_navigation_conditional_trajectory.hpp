#pragma once
#include "relative_navigation_conditional_likelihood.hpp"
#include "relative_navigation_gaussian_family.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// TEST-LOCAL KNOWN-GEOMETRY conditional counterpart of ExposureFilter. Each
// component conditions on a persistent gain node; cloned p/v and static image
// bias remain jointly Gaussian. All process/exposure cross-time terms survive.
struct TrajectorySettings {
    bool known_geometry_model_declared{false};
    double acceleration_density{.05};
    size_t maximum_knots{6},maximum_components{128};uint64_t history_us{200000};
    // Explicit OFFLINE approximation opt-in. Default zero preserves the exact
    // branch-bound failure. No dropped mass is forgotten on future observations.
    double maximum_posterior_error{};
    bool conditional_covariance_error_bound{false};
    bool conditional_mean_error_bound{false};
    // Auxiliary error envelopes, NOT posterior components. Zero keeps the
    // global per-node family reference; nonzero anchors recent omitted branches.
    size_t maximum_error_families{};
    // TEST-LOCAL approximate Gaussian-sum path. Keep all gain nodes and recent
    // packet regimes; moment-project older histories within each such group.
    // Mutually exclusive with the retained-subdensity/TV certificate settings.
    bool approximate_fixed_lag{false};size_t recent_fault_slots{4};
    bool audit_every_intermediate_covariance{false}; // Approximate-path audit comparator; commits always fully audited.
    bool cache_approximate_predictions{true}; // Ignored by strict modes.
    bool cache_chronological_updates{false}; // Explicit approximate-only current-time optimization; canonical anchor/journal retained.
    bool reuse_approximate_workspace{true}; // Test-local implementation optimization; false retains the allocating oracle. Strict modes ignore it.
    FaultModel faults;
};
struct TrajectoryRecord {
    FlowExposure packet;Evidence evidence{Evidence::RawRetained};
    bool exogenous_missing_qualified{false},guard_rejected{false};
};
struct TrajectorySquare {
    size_t n{};std::vector<double> values;
    explicit TrajectorySquare(size_t count=0):n(count),values(n*n){}
    double* operator[](size_t i){return values.data()+i*n;}
    const double* operator[](size_t i)const{return values.data()+i*n;}
};
struct TrajectoryComponent {
    double log_weight{};Pair gain{};size_t node{};unsigned window_faults{};
    unsigned recent_faults{};
    std::vector<double> mean;TrajectorySquare covariance;
};
struct TrajectoryKnot {ExposureKnot input;double yaw{};};
struct TrajectoryErrorFamily {
    TrajectoryComponent floor,ceiling;double log_odds{},min_nis{},max_nis{};
};
struct TrajectoryState {
    std::vector<TrajectoryKnot> knots;std::vector<TrajectoryComponent> components;
    std::vector<TrajectoryComponent> covariance_floors;
    std::vector<TrajectoryComponent> covariance_ceilings;
    std::vector<double> cumulative_min_nis,cumulative_max_nis;
    std::vector<double> log_error_odds_by_node;
    std::vector<TrajectoryErrorFamily> error_families;
    double log_evidence{};
    double log_error_odds{-INFINITY};uint64_t pruned_components{};
    std::vector<uint64_t> recent_raw_sequences;uint64_t moment_merges{};
};
struct TrajectoryDiagnostics {
    std::string reason{"epoch_required"};uint64_t accepted{},folded{},replay_passes{},factor_applications{};
    size_t pending{},anchor_knots{},peak_workspace_knots{},components{};
    uint64_t pruned_components{};double approximation_error_upper{};
    size_t auxiliary_models{};
    double staged_old_error{},staged_new_drop_error{},staged_total_error{};
    double staged_global_error{},staged_anchored_error{};
    bool approximate_uncertified{};uint64_t moment_merges{},merge_evaluations{};
    uint64_t shared_gaussian_projections{};
    size_t peak_workspace_components{};uint64_t cached_updates{},canonical_updates{},anchor_audits{},anchor_audit_reuses{};
};
struct IndependentTrajectoryPrior {
    EpochPriorSource source{EpochPriorSource::Unknown};
    uint64_t evidence_id{},acquisition_us{};
    Pair velocity{};Noise covariance{};
    // A synthetic joint-model assertion, NOT physical authentication. In
    // particular, velocity inferred from this flow history is not independent.
    bool independent_of_retained_nuisance{},no_unrepresented_capture_evidence{};
};
class ConditionalTrajectory {
    struct Factor {TrajectoryRecord record;uint64_t window{};size_t slot{};};
    TrajectorySettings settings_;TrajectoryState live_,anchor_;
    std::vector<Factor> pending_;std::vector<TrajectoryRecord> seen_;
    CapturePlan plan_;uint64_t epoch_{},window_{},last_raw_us_{},last_plan_sequence_{},last_plan_end_{};
    bool valid_{false},window_reordered_{};size_t initial_node_count_{},cached_update_chain_{};uint64_t last_independent_prior_id_{};TrajectoryDiagnostics diagnostics_;
    // Per-instance scratch only: never shared across workers or exposed as a
    // committed state. Dimensions/component counts inherit existing bounds.
    struct Workspace {
        TrajectoryState rebuilding,anchor;
        std::vector<TrajectoryComponent> branches,groups;
        std::vector<size_t> group_index;
        std::array<std::vector<double>,2> h;
        std::vector<Pair> ph,gain;
        std::vector<double> transport_mean,merge_mean;
        TrajectorySquare transport_covariance,merge_covariance,psd;
    } workspace_;
    bool reuseWorkspace()const{return settings_.approximate_fixed_lag&&settings_.reuse_approximate_workspace;}
    void reserveNumeric(std::vector<double>& mean,TrajectorySquare& covariance)const{
        if(!reuseWorkspace())return;
        const size_t bound=4*(2*settings_.maximum_knots+1)+2;
        mean.reserve(bound);covariance.values.reserve(bound*bound);
    }
    bool auditCovariance(const TrajectorySquare& covariance,size_t n){
        if(!reuseWorkspace())return detail::covariancePsd(covariance,n);
        const size_t bound=4*(2*settings_.maximum_knots+1)+2;workspace_.psd.values.reserve(bound*bound);
        workspace_.psd=covariance;
        return detail::covariancePsdInPlace(workspace_.psd,n);
    }
    static bool sameMount(const hexapod_bridge::flow::Mount& a,const hexapod_bridge::flow::Mount& b){
        return a.configured==b.configured&&a.position_m==b.position_m&&a.x==b.x&&a.y==b.y;
    }
    static bool sameKnot(const ExposureKnot& a,const ExposureKnot& b){
        return a.stream==b.stream&&a.sequence==b.sequence&&a.acquisition_us==b.acquisition_us&&a.calibration_revision==b.calibration_revision&&
            a.roll==b.roll&&a.pitch==b.pitch&&a.height_m==b.height_m&&a.vertical_velocity_mps==b.vertical_velocity_mps&&
            a.body_gyro.x==b.body_gyro.x&&a.body_gyro.y==b.body_gyro.y&&a.body_gyro.z==b.body_gyro.z&&
            a.known_world_acceleration.x==b.known_world_acceleration.x&&a.known_world_acceleration.y==b.known_world_acceleration.y&&
            a.known_world_acceleration.z==b.known_world_acceleration.z&&a.acquisition_qualified==b.acquisition_qualified&&sameMount(a.mount,b.mount);
    }
    static bool sameRecord(const TrajectoryRecord& a,const TrajectoryRecord& b){
        Record x,y;x.packet=a.packet;y.packet=b.packet;x.evidence=a.evidence;y.evidence=b.evidence;
        x.exogenous_missing_qualified=a.exogenous_missing_qualified;y.exogenous_missing_qualified=b.exogenous_missing_qualified;
        x.guard_rejected=a.guard_rejected;y.guard_rejected=b.guard_rejected;return conditional_likelihood::sameRecord(x,y);
    }
    static bool validKnot(const ExposureKnot& k){
        if(!k.stream||!k.sequence||!k.acquisition_us||!k.calibration_revision||!k.acquisition_qualified||!k.mount.configured||!hexapod_bridge::flow::valid_mount(k.mount))return false;
        for(double v:{k.roll,k.pitch,k.height_m,k.vertical_velocity_mps,k.body_gyro.x,k.body_gyro.y,k.body_gyro.z,
                     k.known_world_acceleration.x,k.known_world_acceleration.y,k.known_world_acceleration.z})if(!std::isfinite(v))return false;
        return std::abs(k.roll)<=.3&&std::abs(k.pitch)<=.3&&k.height_m>=.08&&k.height_m<=6&&std::abs(k.vertical_velocity_mps)<=.5&&
            vecNorm(k.body_gyro)<=.5&&vecNorm(k.known_world_acceleration)<=1&&k.known_world_acceleration.z==0;
    }
    bool reject(const char* why,bool fence=false){diagnostics_.reason=why;if(fence)valid_=false;return false;}
    static double logAdd(double a,double b){
        if(a==-INFINITY)return b;
        if(b==-INFINITY)return a;
        const double m=std::max(a,b);return m+std::log(std::exp(a-m)+std::exp(b-m));
    }
    static double errorUpper(const TrajectoryState& s){
        if(s.log_error_odds==-INFINITY)return 0;
        const double probability=s.log_error_odds>=0?1/(1+std::exp(-s.log_error_odds)):std::exp(s.log_error_odds)/(1+std::exp(s.log_error_odds));
        return std::nextafter(probability,1.);
    }
    template<class Action>static bool eachGaussian(TrajectoryState& state,Action action){
        for(auto* group:{&state.components,&state.covariance_floors,&state.covariance_ceilings})for(auto& c:*group)if(!action(c))return false;
        for(auto& family:state.error_families)for(auto* c:{&family.floor,&family.ceiling})if(!action(*c))return false;
        return true;
    }
    void removeOldest(TrajectoryState& state){
        eachGaussian(state,[&](auto& c){const size_t n=c.mean.size()-4;TrajectorySquare local_p;std::vector<double> local_mean;
            auto& p=reuseWorkspace()?workspace_.transport_covariance:local_p;auto& mean=reuseWorkspace()?workspace_.transport_mean:local_mean;
            reserveNumeric(c.mean,c.covariance);reserveNumeric(mean,p);
            p.n=n;p.values.resize(n*n);mean.resize(n);
            for(size_t i=0;i<n;++i){mean[i]=c.mean[i+4];for(size_t j=0;j<n;++j)p[i][j]=c.covariance[i+4][j+4];}
            c.mean.swap(mean);std::swap(c.covariance,p);return true;});
        state.knots.erase(state.knots.begin());
    }
    bool append(TrajectoryState& state,const ExposureKnot& k){
        const auto& previous=state.knots.back();const double dt=(k.acquisition_us-previous.input.acquisition_us)*1e-6;
        const double roll=.5*(k.roll+previous.input.roll),pitch=.5*(k.pitch+previous.input.pitch);
        const double yaw=principalAngleRad(previous.yaw+dt*(std::sin(roll)*k.body_gyro.y+std::cos(roll)*k.body_gyro.z)/std::cos(pitch));
        const size_t active=4*state.knots.size(),last=active-4;
        const std::array<std::array<double,4>,4> f{{{1,0,dt,0},{0,1,0,dt},{0,0,1,0},{0,0,0,1}}};
        std::array<std::array<double,4>,4> q{};const double density=settings_.acceleration_density*settings_.acceleration_density;
        for(size_t axis=0;axis<2;++axis){q[axis][axis]=density*dt*dt*dt/3;q[axis][axis+2]=q[axis+2][axis]=density*dt*dt/2;q[axis+2][axis+2]=density*dt;}
        const std::array<double,4> u{.5*dt*dt*k.known_world_acceleration.x,.5*dt*dt*k.known_world_acceleration.y,dt*k.known_world_acceleration.x,dt*k.known_world_acceleration.y};
        if(!eachGaussian(state,[&](auto& c){const size_t n=c.mean.size();std::vector<double> local_mean;TrajectorySquare local_p;
            auto& mean=reuseWorkspace()?workspace_.transport_mean:local_mean;auto& p=reuseWorkspace()?workspace_.transport_covariance:local_p;
            reserveNumeric(c.mean,c.covariance);reserveNumeric(mean,p);
            mean.assign(n+4,0);p.n=n+4;p.values.assign(p.n*p.n,0);
            const auto map=[&](size_t i){return i<active?i:i+4;};
            for(size_t i=0;i<n;++i){mean[map(i)]=c.mean[i];for(size_t j=0;j<n;++j)p[map(i)][map(j)]=c.covariance[i][j];}
            for(size_t i=0;i<4;++i){mean[active+i]=u[i];for(size_t j=0;j<4;++j)mean[active+i]+=f[i][j]*c.mean[last+j];
                for(size_t j=0;j<n;++j){double v=0;for(size_t t=0;t<4;++t)v+=f[i][t]*c.covariance[last+t][j];p[active+i][map(j)]=p[map(j)][active+i]=v;}}
            for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j){double v=q[i][j];for(size_t t=0;t<4;++t)v+=p[active+i][last+t]*f[j][t];p[active+i][active+j]=v;}
            if((!settings_.approximate_fixed_lag||settings_.audit_every_intermediate_covariance)&&!detail::covariancePsd(p,p.n))return false;
            for(double v:mean)if(!std::isfinite(v))return false;
            c.mean.swap(mean);std::swap(c.covariance,p);
            return true;
        }))return false;
        state.knots.push_back({k,yaw});return true;
    }
    bool apply(TrajectoryState& state,const Factor& factor){
        const auto& packet=factor.record.packet;const size_t count=state.knots.size(),active=4*count,n=active+2;
        const auto index=[&](uint64_t t){for(size_t i=0;i<count;++i)if(state.knots[i].input.acquisition_us==t)return i;return count;};
        const size_t begin=index(packet.start_us),end=index(packet.end_us);if(begin==count||end==count)return reject("unsupported_replay_grid");
        std::array<std::vector<double>,2> projection{std::vector<double>(n),std::vector<double>(n)};Pair offset{};
        const double span=(packet.end_us-packet.start_us)*1e-6;
        for(size_t i=begin+1;i<=end;++i){const auto& a=state.knots[i-1];const auto& b=state.knots[i];
            const double dt=(b.input.acquisition_us-a.input.acquisition_us)*1e-6,weight=dt/span;
            ExposureMotion xa{},xb{};xa[4]=a.yaw;xb[4]=b.yaw;Pair d{};
            if(!ExposureFilter::imageSlice(a.input,b.input,xa,xb,{},d))return reject("unsafe_projection");
            for(size_t axis=0;axis<2;++axis)offset[axis]+=weight*d[axis];
            for(size_t j=0;j<2;++j){xb[j]=dt;Pair unit{};if(!ExposureFilter::imageSlice(a.input,b.input,xa,xb,{},unit))return reject("unsafe_projection");xb[j]=0;
                for(size_t axis=0;axis<2;++axis){const double value=weight*(unit[axis]-d[axis])/dt;projection[axis][4*i+j]+=value;projection[axis][4*(i-1)+j]-=value;}}
        }
        const bool branch=settings_.faults.probability>0&&settings_.faults.probability<1;
        double anchored_old_evidence=-INFINITY;
        std::vector<double> floor_peaks(initial_node_count_,-INFINITY),dropped_by_node(initial_node_count_,-INFINITY);
        if(settings_.conditional_covariance_error_bound){
            const auto symmetric=[](const Noise& r){return r[0][1]==r[1][0];};
            if((settings_.faults.probability<1&&!symmetric(packet.camera_noise))||
               (settings_.faults.probability>0&&!symmetric(settings_.faults.covariance)))return reject("asymmetric_family_noise");
            Noise difference{};for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)difference[a][b]=settings_.faults.covariance[a][b]-packet.camera_noise[a][b];
            // No tolerance that admits an indefinite noise difference: the
            // family proof needs Loewner order, not just positive diagonals.
            const double determinant=difference[0][0]*difference[1][1]-difference[0][1]*difference[1][0];
            if(branch&&(!std::isfinite(determinant)||difference[0][0]<0||difference[1][1]<0||determinant<0))return reject("unordered_fault_camera_noise");
            const auto& low_noise=settings_.faults.probability==1?settings_.faults.covariance:packet.camera_noise;
            const auto& high_noise=settings_.faults.probability==0?packet.camera_noise:settings_.faults.covariance;
            for(auto& floor:state.covariance_floors){auto h=projection;
                for(size_t a=0;a<2;++a){for(double& v:h[a])v*=1-floor.gain[a];h[a][active+a]=-1;}
                const double p=settings_.faults.probability;double peak=-INFINITY;
                for(unsigned fault=0;fault<2;++fault){const double probability=fault?p:1-p;if(!probability)continue;auto m=floor.mean;auto covariance=floor.covariance;
                    auto update=conditionGaussian(m,covariance,h,{},fault?settings_.faults.covariance:packet.camera_noise,n);
                    if(!update.valid)return reject("invalid_covariance_floor");
                    if(settings_.conditional_mean_error_bound){Pair bias{};for(size_t a=0;a<2;++a)bias[a]=(1-floor.gain[a])*offset[a];
                        const double minimum=state.cumulative_min_nis[floor.node],maximum=state.cumulative_max_nis[floor.node],roundoff=1e-10*(1+minimum+maximum);
                        if(minimum<maximum-roundoff)return reject("invalid_auxiliary_mahalanobis_order");
                        const double difference=std::max(0.,minimum-maximum)+roundoff;
                        if(!gaussian_family::ellipsoidPeak(floor,state.covariance_ceilings[floor.node],h,packet.mean_rate,bias,fault?settings_.faults.covariance:packet.camera_noise,difference,update.log_likelihood))return reject("invalid_gaussian_family_bound");}
                    peak=logAdd(peak,std::log(probability)+update.log_likelihood);}
                floor_peaks[floor.node]=peak;
                // Covariance conditioning is independent of raw value. All-
                // camera-noise conditioning is the Loewner lower covariance
                // for EVERY fault pattern, given this persistent gain node.
                Pair raw=packet.mean_rate;for(size_t a=0;a<2;++a)raw[a]-=(1-floor.gain[a])*offset[a];
                Pair residual=raw;for(size_t a=0;a<2;++a)for(size_t i=0;i<n;++i)residual[a]-=h[a][i]*floor.mean[i];
                const auto floor_update=conditionGaussian(floor.mean,floor.covariance,h,residual,low_noise,n);
                if(!floor_update.valid)return reject("invalid_covariance_floor");
                if(settings_.conditional_mean_error_bound){auto& ceiling=state.covariance_ceilings[floor.node];
                    residual=raw;for(size_t a=0;a<2;++a)for(size_t i=0;i<n;++i)residual[a]-=h[a][i]*ceiling.mean[i];
                    const auto ceiling_update=conditionGaussian(ceiling.mean,ceiling.covariance,h,residual,high_noise,n);
                    if(!ceiling_update.valid)return reject("invalid_covariance_ceiling");
                    state.cumulative_min_nis[floor.node]+=floor_update.nis;state.cumulative_max_nis[floor.node]+=ceiling_update.nis;
                    if(!std::isfinite(state.cumulative_min_nis[floor.node])||!std::isfinite(state.cumulative_max_nis[floor.node]))return reject("nonfinite_auxiliary_mahalanobis");
                }
            }
            // Each anchored family starts at an EXACT omitted Gaussian. Only
            // subsequent fault labels are unknown. Its parameter spread does
            // not include unrelated outliers before that branch was omitted.
            for(auto& family:state.error_families){auto h=projection;Pair bias{},raw=packet.mean_rate;
                for(size_t a=0;a<2;++a){for(double& v:h[a])v*=1-family.floor.gain[a];h[a][active+a]=-1;bias[a]=(1-family.floor.gain[a])*offset[a];raw[a]-=bias[a];}
                const double roundoff=1e-10*(1+family.min_nis+family.max_nis);
                if(family.min_nis<family.max_nis-roundoff)return reject("invalid_anchored_mahalanobis_order");
                const double delta=std::max(0.,family.min_nis-family.max_nis)+roundoff;double peak=-INFINITY;
                for(unsigned fault=0;fault<2;++fault){const double probability=fault?settings_.faults.probability:1-settings_.faults.probability;if(!probability)continue;double bound=0;
                    if(!gaussian_family::ellipsoidPeak(family.floor,family.ceiling,h,packet.mean_rate,bias,fault?settings_.faults.covariance:packet.camera_noise,delta,bound))return reject("invalid_anchored_family_bound");
                    peak=logAdd(peak,std::log(probability)+bound);}
                family.log_odds+=peak;anchored_old_evidence=logAdd(anchored_old_evidence,family.log_odds);
                for(auto* c:{&family.floor,&family.ceiling}){auto residual=raw;for(size_t a=0;a<2;++a)for(size_t i=0;i<n;++i)residual[a]-=h[a][i]*c->mean[i];
                    const auto result=conditionGaussian(c->mean,c->covariance,h,residual,c==&family.floor?low_noise:high_noise,n);
                    if(!result.valid)return reject("invalid_anchored_family_update");
                    (c==&family.floor?family.min_nis:family.max_nis)+=result.nis;}
                if(!std::isfinite(family.min_nis)||!std::isfinite(family.max_nis))return reject("nonfinite_anchored_mahalanobis");
            }
        }
        if(!settings_.approximate_fixed_lag&&!settings_.maximum_posterior_error&&state.components.size()>(settings_.maximum_components/(branch?2:1)))return reject("mixture_component_bound");
        std::vector<TrajectoryComponent> local_next;
        auto& next=reuseWorkspace()?workspace_.branches:local_next;
        if(reuseWorkspace())next.resize(state.components.size()*(branch?2:1));else next.reserve(state.components.size()*(branch?2:1));
        const auto correct=[&](const std::vector<TrajectoryComponent>& input,std::vector<TrajectoryComponent>& output){
        if(reuseWorkspace()){
            auto& h=workspace_.h;auto& ph=workspace_.ph;auto& gain=workspace_.gain;size_t used=0;
            const size_t bound=4*(2*settings_.maximum_knots+1)+2;
            for(auto& row:h){row.reserve(bound);}ph.reserve(bound);gain.reserve(bound);
            gain.resize(n);
            for(const auto& old:input){Pair residual{};
                for(size_t axis=0;axis<2;++axis){h[axis]=projection[axis];for(double& v:h[axis])v*=1-old.gain[axis];h[axis][active+axis]=-1;
                    residual[axis]=packet.mean_rate[axis]-(1-old.gain[axis])*offset[axis];for(size_t i=0;i<n;++i)residual[axis]-=h[axis][i]*old.mean[i];}
                ph.resize(n);
                for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a){double value=0;for(size_t j=0;j<n;++j)value+=old.covariance[i][j]*h[a][j];ph[i][a]=value;}
                ++diagnostics_.shared_gaussian_projections;
                for(unsigned fault=0;fault<2;++fault){const double probability=fault?settings_.faults.probability:1-settings_.faults.probability;if(probability==0)continue;
                    auto& c=output[used++];reserveNumeric(c.mean,c.covariance);c.mean.resize(n);c.covariance.n=n;c.covariance.values.resize(n*n);
                    const auto result=conditionGaussianPrepared(old.mean,old.covariance,h,residual,fault?settings_.faults.covariance:packet.camera_noise,n,
                                                               ph,gain,c.mean,c.covariance,!settings_.audit_every_intermediate_covariance);
                    if(!result.valid)return reject("invalid_conditional_update");
                    c.node=old.node;c.gain=old.gain;c.log_weight=old.log_weight;c.window_faults=old.window_faults;c.recent_faults=old.recent_faults;
                    c.log_weight+=std::log(probability)+result.log_likelihood;
                    if(!std::isfinite(c.log_weight))return reject("nonfinite_component_weight");
                    if(factor.window==window_&&fault)c.window_faults|=1U<<factor.slot;
                    c.recent_faults=((c.recent_faults<<1)|fault)&((1U<<settings_.recent_fault_slots)-1);
                }
            }
            return used==output.size();
        }
        for(const auto& old:input)for(unsigned fault=0;fault<2;++fault){
            const double probability=fault?settings_.faults.probability:1-settings_.faults.probability;if(probability==0)continue;
            auto c=old;auto h=projection;Pair residual{};
            for(size_t axis=0;axis<2;++axis){for(double& v:h[axis])v*=1-c.gain[axis];h[axis][active+axis]=-1;
                residual[axis]=packet.mean_rate[axis]-(1-c.gain[axis])*offset[axis];for(size_t i=0;i<n;++i)residual[axis]-=h[axis][i]*c.mean[i];}
            const auto result=conditionGaussian(c.mean,c.covariance,h,residual,fault?settings_.faults.covariance:packet.camera_noise,n,settings_.approximate_fixed_lag&&!settings_.audit_every_intermediate_covariance);
            if(!result.valid)return reject("invalid_conditional_update");
            c.log_weight+=std::log(probability)+result.log_likelihood;
            if(!std::isfinite(c.log_weight))return reject("nonfinite_component_weight");
            if(factor.window==window_&&fault)c.window_faults|=1U<<factor.slot;
            if(settings_.approximate_fixed_lag)c.recent_faults=((c.recent_faults<<1)|fault)&((1U<<settings_.recent_fault_slots)-1);
            output.push_back(std::move(c));
        }
        return true;};
        if(!correct(state.components,next))return false;
        std::vector<TrajectoryComponent>* completed=&next;
        if(settings_.approximate_fixed_lag){
            diagnostics_.peak_workspace_components=std::max(diagnostics_.peak_workspace_components,next.size());
            state.recent_raw_sequences.push_back(packet.sequence);
            if(state.recent_raw_sequences.size()>settings_.recent_fault_slots)state.recent_raw_sequences.erase(state.recent_raw_sequences.begin());
            // No pruning and no gain-node merging. Every recent regime pattern
            // survives; older alternatives become one moment-matched Gaussian
            // per (persistent gain node, recent regime pattern). Thus all full
            // clone/bias cross moments survive this projection, but not higher
            // moments or a total-variation certificate for later conditioning.
            std::vector<TrajectoryComponent> local_groups;std::vector<size_t> local_index;
            auto& groups=reuseWorkspace()?workspace_.groups:local_groups;auto& index=reuseWorkspace()?workspace_.group_index:local_index;
            index.assign(initial_node_count_*(1U<<settings_.recent_fault_slots),SIZE_MAX);size_t group_count=0;
            for(auto& c:next){const size_t key=c.node*(1U<<settings_.recent_fault_slots)+c.recent_faults;auto& at=index[key];
                if(at==SIZE_MAX){at=group_count++;
                    if(reuseWorkspace()){if(at==groups.size())groups.emplace_back();std::swap(groups[at],c);}
                    else groups.push_back(std::move(c));
                    continue;}
                auto& a=groups[at];if(a.window_faults!=c.window_faults)return reject("incompatible_recent_fault_projection");
                const double combined=logAdd(a.log_weight,c.log_weight),wa=std::exp(a.log_weight-combined),wb=std::exp(c.log_weight-combined);
                std::vector<double> local_mean;TrajectorySquare local_covariance;
                auto& mean=reuseWorkspace()?workspace_.merge_mean:local_mean;auto& covariance=reuseWorkspace()?workspace_.merge_covariance:local_covariance;
                reserveNumeric(mean,covariance);
                mean.resize(n);covariance.n=n;covariance.values.resize(n*n);
                for(size_t i=0;i<n;++i)mean[i]=wa*a.mean[i]+wb*c.mean[i];
                for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){const double value=
                    wa*(a.covariance[i][j]+(a.mean[i]-mean[i])*(a.mean[j]-mean[j]))+
                    wb*(c.covariance[i][j]+(c.mean[i]-mean[i])*(c.mean[j]-mean[j]));covariance[i][j]=covariance[j][i]=value;}
                if(!std::isfinite(combined)||(settings_.audit_every_intermediate_covariance&&!detail::covariancePsd(covariance,n)))return reject("invalid_moment_projection");
                for(double x:mean)if(!std::isfinite(x))return reject("invalid_moment_projection");
                a.log_weight=combined;a.mean.swap(mean);std::swap(a.covariance,covariance);++state.moment_merges;++diagnostics_.merge_evaluations;
            }
            groups.resize(group_count);if(groups.size()>settings_.maximum_components)return reject("approximate_component_bound");
            if(reuseWorkspace())completed=&groups;else next=std::move(groups);
        }
        auto& posterior=*completed;
        double maximum=-std::numeric_limits<double>::infinity(),sum=0;for(const auto& c:posterior)maximum=std::max(maximum,c.log_weight);
        for(const auto& c:posterior)sum+=std::exp(c.log_weight-maximum);
        const double evidence=maximum+std::log(sum);
        if(!std::isfinite(evidence)||!std::isfinite(state.log_evidence+evidence))return reject("nonfinite_evidence");
        double retained=evidence,log_discarded=-INFINITY;
        if(posterior.size()>settings_.maximum_components){
            std::stable_sort(posterior.begin(),posterior.end(),[](const auto& a,const auto& b){return a.log_weight>b.log_weight;});
            retained=-INFINITY;
            for(size_t i=0;i<posterior.size();++i){if(i<settings_.maximum_components)retained=logAdd(retained,posterior[i].log_weight);else{log_discarded=logAdd(log_discarded,posterior[i].log_weight);
                    if(i-settings_.maximum_components<settings_.maximum_error_families)state.error_families.push_back({posterior[i],posterior[i],posterior[i].log_weight,0,0});
                    else dropped_by_node[posterior[i].node]=logAdd(dropped_by_node[posterior[i].node],posterior[i].log_weight);}}
            state.pruned_components+=posterior.size()-settings_.maximum_components;
            posterior.resize(settings_.maximum_components);
        }
        if(settings_.conditional_covariance_error_bound){
            // Bound auxiliary storage too. Evicted families move into the
            // global node envelope with ALL their upper mass, never vanish.
            std::stable_sort(state.error_families.begin(),state.error_families.end(),[](const auto& a,const auto& b){return a.log_odds>b.log_odds;});
            for(size_t i=settings_.maximum_error_families;i<state.error_families.size();++i){const auto& f=state.error_families[i];dropped_by_node[f.floor.node]=logAdd(dropped_by_node[f.floor.node],f.log_odds);}
            if(state.error_families.size()>settings_.maximum_error_families)state.error_families.resize(settings_.maximum_error_families);
            state.log_error_odds=-INFINITY;double old_contribution=anchored_old_evidence-retained;
            for(size_t node=0;node<initial_node_count_;++node){const double old=state.log_error_odds_by_node[node];
                old_contribution=logAdd(old_contribution,old+floor_peaks[node]-retained);
                state.log_error_odds_by_node[node]=logAdd(old+floor_peaks[node],dropped_by_node[node])-retained;
                state.log_error_odds=logAdd(state.log_error_odds,state.log_error_odds_by_node[node]);}
            diagnostics_.staged_global_error=errorUpper(state);double anchored_odds=-INFINITY;
            for(auto& family:state.error_families){family.log_odds-=retained;anchored_odds=logAdd(anchored_odds,family.log_odds);state.log_error_odds=logAdd(state.log_error_odds,family.log_odds);}
            TrajectoryState anchored_diagnostic;anchored_diagnostic.log_error_odds=anchored_odds;diagnostics_.staged_anchored_error=errorUpper(anchored_diagnostic);
            TrajectoryState diagnostic;diagnostic.log_error_odds=old_contribution;diagnostics_.staged_old_error=errorUpper(diagnostic);
        }else if(state.log_error_odds!=-INFINITY||log_discarded!=-INFINITY){
            const auto peak=[](const Noise& r){return -std::log(2*std::acos(-1.))-.5*std::log(r[0][0]*r[1][1]-r[0][1]*r[1][0]);};
            const double p=settings_.faults.probability;
            const double log_max=logAdd(p<1?std::log1p(-p)+peak(packet.camera_noise):-INFINITY,p>0?std::log(p)+peak(settings_.faults.covariance):-INFINITY);
            TrajectoryState diagnostic;diagnostic.log_error_odds=state.log_error_odds+log_max-retained;diagnostics_.staged_old_error=errorUpper(diagnostic);
            // Exact posterior = retained subdensity + unknown discarded part.
            // Old omitted evidence is at most old_error_odds * L_max; the
            // newly dropped subdensity has exactly log_discarded evidence.
            // Divide BOTH by retained evidence. Never reset odds at retirement.
            state.log_error_odds=logAdd(state.log_error_odds+log_max,log_discarded)-retained;
        }
        {TrajectoryState diagnostic;diagnostic.log_error_odds=log_discarded-retained;diagnostics_.staged_new_drop_error=errorUpper(diagnostic);diagnostics_.staged_total_error=errorUpper(state);}
        if(state.log_error_odds!=-INFINITY){const double budget=settings_.maximum_posterior_error;
            if(!budget||!std::isfinite(state.log_error_odds)||state.log_error_odds>std::log(budget)-std::log1p(-budget))return reject("posterior_error_budget");}
        if(!std::isfinite(state.log_evidence+retained))return reject("nonfinite_retained_evidence");
        for(auto& c:posterior)c.log_weight-=retained;
        state.log_evidence+=retained;
        if(reuseWorkspace())state.components.swap(posterior);else state.components=std::move(posterior);
        return true;
    }
    bool rebuild(const ExposureKnot* prediction,const Factor* addition){
        const bool cached_prediction=prediction&&settings_.approximate_fixed_lag&&settings_.cache_approximate_predictions;
        const bool cached_update=addition&&settings_.approximate_fixed_lag&&settings_.cache_chronological_updates&&!window_reordered_&&
            cached_update_chain_<settings_.recent_fault_slots&&addition->record.packet.end_us>last_raw_us_&&addition->record.packet.end_us==live_.knots.back().input.acquisition_us;
        TrajectoryState local_state;auto& state=reuseWorkspace()?workspace_.rebuilding:local_state;
        if(reuseWorkspace()){state.knots.reserve(2*settings_.maximum_knots+1);state.recent_raw_sequences.reserve(settings_.recent_fault_slots+1);}
        state=cached_update?live_:anchor_;auto factors=pending_;if(addition)factors.push_back(*addition);
        if(factors.size()>128)return reject("factor_journal_bound",true);
        std::sort(factors.begin(),factors.end(),[](const auto& a,const auto& b){return a.record.packet.end_us<b.record.packet.end_us;});
        if(prediction&&!append(state,*prediction))return reject("prediction_failed",true);
        const size_t peak=state.knots.size();if(peak>2*settings_.maximum_knots+1)return reject("anchor_bound",true);
        auto public_knots=live_.knots;if(prediction)public_knots.push_back(state.knots.back());
        while(public_knots.size()>settings_.maximum_knots||(public_knots.size()>2&&public_knots.back().input.acquisition_us-public_knots[1].input.acquisition_us>settings_.history_us))public_knots.erase(public_knots.begin());
        const uint64_t cutoff=public_knots.front().input.acquisition_us;size_t folded=0;
        if(prediction){
            while(folded<factors.size()&&factors[folded].record.packet.end_us<cutoff){if(!apply(state,factors[folded])){valid_=false;return false;}++folded;}
            factors.erase(factors.begin(),factors.begin()+folded);
            uint64_t first_needed=cutoff;for(const auto& factor:factors)first_needed=std::min(first_needed,factor.record.packet.start_us);
            while(state.knots.front().input.acquisition_us<first_needed)removeOldest(state);
        }
        // Raw updates never modify the canonical anchor. Keep the validated
        // object itself instead of deep-copying and auditing an identical one.
        TrajectoryState local_anchor;auto& anchor=reuseWorkspace()?workspace_.anchor:local_anchor;
        if(prediction){if(reuseWorkspace()){anchor.knots.reserve(2*settings_.maximum_knots+1);anchor.recent_raw_sequences.reserve(settings_.recent_fault_slots+1);}anchor=state;}
        if(cached_prediction){
            // The canonical anchor/fold schedule above is unchanged. A pure
            // prediction can propagate the already conditioned live mixture
            // without re-applying every pending factor. The canonical anchor
            // remains independent of this cache for delayed-factor replay.
            state=live_;if(!append(state,*prediction))return reject("prediction_failed",true);
        }else if(cached_update){
            // Only a strictly new current-time factor can condition the live
            // mixture directly. No factor is discarded; anchor and full sorted
            // journal above are unchanged. A delayed/reordered window uses the
            // canonical path instead, including its final commit.
            if(!apply(state,*addition)){valid_=false;return false;}
        }else for(const auto& factor:factors)if(!apply(state,factor)){valid_=false;return false;}
        while(state.knots.front().input.acquisition_us<cutoff)removeOldest(state);
        if(settings_.approximate_fixed_lag){
            const auto* next_anchor=prediction?&anchor:&anchor_;
            for(const auto* complete:std::array<const TrajectoryState*,2>{&state,next_anchor}){
                if(complete==next_anchor&&!prediction&&!settings_.audit_every_intermediate_covariance){++diagnostics_.anchor_audit_reuses;continue;}
                for(const auto& c:complete->components){
                    if(!std::isfinite(c.log_weight)||!auditCovariance(c.covariance,c.mean.size()))return reject("invalid_approximate_committed_covariance",true);
                    for(double x:c.mean)if(!std::isfinite(x))return reject("invalid_approximate_committed_covariance",true);
                }
                if(complete==next_anchor)++diagnostics_.anchor_audits;
            }
        }
        if(reuseWorkspace()){std::swap(live_,state);if(prediction)std::swap(anchor_,anchor);}
        else{live_=std::move(state);if(prediction)anchor_=std::move(anchor);}
        pending_=std::move(factors);
        ++diagnostics_.replay_passes;diagnostics_.factor_applications+=folded+(cached_prediction?0:(cached_update?1:pending_.size()));diagnostics_.folded+=folded;
        if(addition){if(cached_update){++diagnostics_.cached_updates;++cached_update_chain_;}else{++diagnostics_.canonical_updates;cached_update_chain_=0;}}
        diagnostics_.pending=pending_.size();diagnostics_.anchor_knots=anchor_.knots.size();diagnostics_.peak_workspace_knots=std::max(diagnostics_.peak_workspace_knots,peak);
        diagnostics_.components=live_.components.size();diagnostics_.pruned_components=live_.pruned_components;
        diagnostics_.auxiliary_models=live_.covariance_floors.size()+live_.covariance_ceilings.size()+2*live_.error_families.size();
        diagnostics_.moment_merges=live_.moment_merges;
        diagnostics_.approximation_error_upper=settings_.approximate_fixed_lag?NAN:errorUpper(live_);return true;
    }
public:
    explicit ConditionalTrajectory(TrajectorySettings settings):settings_(settings){}
    bool reacquire(const ExposureKnot& k,const IndependentTrajectoryPrior& prior,uint64_t epoch,uint64_t host_now){
        // Only a complete, valid old likelihood may be carried forward. Known
        // gate-only censoring, missing planned slots and mixture exhaustion are
        // not erased by declaring a new motion prior.
        if(!valid_)return false; // Keep the original quarantine/failure cause.
        if(live_.knots.empty()||!window_||seen_.size()!=plan_.slots.size())return reject("complete_joint_history_required");
        const auto& old=live_.knots.back().input;
        if(prior.source!=EpochPriorSource::IndependentSyntheticOracle||!prior.evidence_id||prior.evidence_id<=last_independent_prior_id_||
           !prior.independent_of_retained_nuisance||!prior.no_unrepresented_capture_evidence)return reject("independent_joint_epoch_prior_required");
        if(!epoch||epoch<=epoch_||!validKnot(k)||k.stream!=old.stream||k.sequence<=old.sequence||k.calibration_revision!=old.calibration_revision||
           !sameMount(k.mount,old.mount)||k.acquisition_us<=old.acquisition_us||prior.acquisition_us!=k.acquisition_us||host_now<k.acquisition_us||host_now-k.acquisition_us>50000)return reject("invalid_epoch_prior_identity");
        if(!detail::covariancePsd(prior.covariance,2)||prior.covariance[0][0]<0||prior.covariance[1][1]<0||
           !std::isfinite(prior.velocity[0])||!std::isfinite(prior.velocity[1]))return reject("invalid_epoch_prior");
        TrajectoryState state;state.knots.push_back({k,0});state.log_evidence=live_.log_evidence;
        state.log_error_odds=live_.log_error_odds;state.pruned_components=live_.pruned_components;state.moment_merges=live_.moment_merges;
        state.log_error_odds_by_node=live_.log_error_odds_by_node;
        state.cumulative_min_nis=live_.cumulative_min_nis;state.cumulative_max_nis=live_.cumulative_max_nis;
        const size_t bias=4*live_.knots.size();
        const auto transform=[&](TrajectoryComponent& c){auto old=c;c.mean=std::vector<double>(6);c.covariance=TrajectorySquare(6);c.window_faults=0;c.recent_faults=0;
            for(size_t a=0;a<2;++a){c.mean[2+a]=prior.velocity[a];c.mean[4+a]=old.mean[bias+a];for(size_t b=0;b<2;++b){c.covariance[2+a][2+b]=prior.covariance[a][b];c.covariance[4+a][4+b]=old.covariance[bias+a][bias+b];}}
            return detail::covariancePsd(c.covariance,6);};
        state.error_families=live_.error_families;for(auto& family:state.error_families)if(!transform(family.floor)||!transform(family.ceiling))return reject("invalid_anchored_epoch_prior");
        for(const auto* group:{&live_.components,&live_.covariance_floors,&live_.covariance_ceilings})for(const auto& c:*group){auto next=c;next.mean=std::vector<double>(6);next.covariance=TrajectorySquare(6);next.window_faults=0;next.recent_faults=0;
            for(size_t a=0;a<2;++a){next.mean[2+a]=prior.velocity[a];next.mean[4+a]=c.mean[bias+a];
                for(size_t b=0;b<2;++b){next.covariance[2+a][2+b]=prior.covariance[a][b];next.covariance[4+a][4+b]=c.covariance[bias+a][bias+b];}}
            // Persistent gain/node probabilities and the CONDITIONAL bias
            // marginal survive. Resetting to an unconditional marginal prior
            // here would silently forget precisely the old calibration data.
            if(!detail::covariancePsd(next.covariance,6))return reject("invalid_joint_epoch_prior");
            if(group==&live_.components)state.components.push_back(std::move(next));else if(group==&live_.covariance_floors)state.covariance_floors.push_back(std::move(next));else state.covariance_ceilings.push_back(std::move(next));}
        diagnostics_.folded+=pending_.size();pending_.clear();seen_.clear();cached_update_chain_=0;epoch_=epoch;window_=0;last_raw_us_=0;
        last_independent_prior_id_=prior.evidence_id;plan_.epoch=epoch;plan_.slots.clear();
        live_=state;anchor_=std::move(state);diagnostics_.pending=0;diagnostics_.anchor_knots=1;
        diagnostics_.reason="independent_motion_prior_persistent_nuisance_retained";return true;
    }
    bool start(const ExposureKnot& k,const std::vector<Node>& nodes,uint64_t epoch=1){
        if(epoch_)return reject("independent_joint_epoch_prior_required");
        if(!epoch||!validKnot(k)||!settings_.known_geometry_model_declared||settings_.maximum_knots<4||settings_.maximum_knots>12||
           settings_.history_us<40000||settings_.history_us>200000||settings_.maximum_components<1||settings_.maximum_components>((settings_.maximum_posterior_error||settings_.approximate_fixed_lag)?1024:128)||
           !std::isfinite(settings_.maximum_posterior_error)||settings_.maximum_posterior_error<0||settings_.maximum_posterior_error>.05||
           (settings_.conditional_covariance_error_bound&&!settings_.maximum_posterior_error)||
           (settings_.conditional_mean_error_bound&&!settings_.conditional_covariance_error_bound)||
           settings_.maximum_error_families>128||(settings_.maximum_error_families&&!settings_.conditional_mean_error_bound)||
           !std::isfinite(settings_.acceleration_density)||settings_.acceleration_density<0||settings_.acceleration_density>1||
           !settings_.faults.declared||!std::isfinite(settings_.faults.probability)||settings_.faults.probability<0||settings_.faults.probability>1||
           !positiveNoise(settings_.faults.covariance)||nodes.empty()||nodes.size()>settings_.maximum_components)return reject("invalid_initialization");
        if(settings_.approximate_fixed_lag&&(settings_.maximum_posterior_error||settings_.conditional_covariance_error_bound||settings_.conditional_mean_error_bound||settings_.maximum_error_families||
           settings_.recent_fault_slots<4||settings_.recent_fault_slots>6||nodes.size()*(1U<<settings_.recent_fault_slots)>settings_.maximum_components))return reject("invalid_approximate_contract");
        TrajectoryState state;state.knots.push_back({k,0});double mass=0;
        const std::array<size_t,4> index{2,3,4,5};
        for(size_t u=0;u<nodes.size();++u){const auto& node=nodes[u];
            if(!std::isfinite(node.weight)||node.weight<=0||!detail::covariancePsd(node.covariance,4))return reject("invalid_prior");
            for(double v:node.gain)if(!std::isfinite(v))return reject("invalid_prior");
            for(size_t i=0;i<4;++i)if(!std::isfinite(node.mean[i])||node.covariance[i][i]<0)return reject("invalid_prior");
            TrajectoryComponent c;c.node=u;c.log_weight=std::log(node.weight);c.gain=node.gain;c.mean.resize(6);c.covariance=TrajectorySquare(6);
            for(size_t i=0;i<4;++i){c.mean[index[i]]=node.mean[i];for(size_t j=0;j<4;++j)c.covariance[index[i]][index[j]]=node.covariance[i][j];}
            mass+=node.weight;state.components.push_back(std::move(c));
        }
        if(std::abs(mass-1)>1e-12)return reject("unnormalized_prior");
        if(settings_.conditional_covariance_error_bound){state.covariance_floors=state.components;state.log_error_odds_by_node.resize(nodes.size(),-INFINITY);}
        if(settings_.conditional_mean_error_bound){state.covariance_ceilings=state.components;state.cumulative_min_nis.resize(nodes.size());state.cumulative_max_nis.resize(nodes.size());}
        epoch_=epoch;valid_=true;initial_node_count_=nodes.size();live_=state;anchor_=std::move(state);diagnostics_.reason="conditional_epoch_started";diagnostics_.anchor_knots=diagnostics_.peak_workspace_knots=1;
        diagnostics_.components=nodes.size();diagnostics_.approximate_uncertified=settings_.approximate_fixed_lag;
        if(settings_.approximate_fixed_lag)diagnostics_.approximation_error_upper=NAN;
        return true;
    }
    bool beginWindow(const CapturePlan& plan){
        if(!valid_)return reject("epoch_required");
        if(window_&&seen_.size()!=plan_.slots.size())return reject("incomplete_capture_schedule");
        if(plan.epoch!=epoch_||plan.calibration_revision!=live_.knots.back().input.calibration_revision||!plan.stream||(plan_.stream&&plan.stream!=plan_.stream))return reject("source_or_epoch_changed",true);
        if(plan.slots.empty()||plan.slots.size()>4)return reject("capture_plan_bound");
        for(size_t i=0;i<plan.slots.size();++i){const auto& s=plan.slots[i];
            if(!s.sequence||!s.start_us||s.end_us<=s.start_us||s.end_us-s.start_us>40000||s.sequence<=last_plan_sequence_||s.end_us<=last_plan_end_||
               (i&&(s.sequence<=plan.slots[i-1].sequence||s.end_us<=plan.slots[i-1].end_us)))return reject("invalid_capture_plan");}
        plan_=plan;seen_.clear();window_reordered_=false;++window_;last_plan_sequence_=plan.slots.back().sequence;last_plan_end_=plan.slots.back().end_us;
        for(auto& c:live_.components)c.window_faults=0;
        for(auto& c:anchor_.components)c.window_faults=0;
        diagnostics_.reason="capture_window_started";return true;
    }
    bool predict(const ExposureKnot& k){
        if(!valid_)return reject("epoch_required");
        const auto& previous=live_.knots.back().input;
        if(k.stream!=previous.stream||k.calibration_revision!=previous.calibration_revision||!sameMount(k.mount,previous.mount))return reject("source_or_calibration_changed",true);
        if(sameKnot(k,previous)){diagnostics_.reason="duplicate_gyro";return true;}
        if(!validKnot(k)||k.sequence<=previous.sequence||k.acquisition_us<=previous.acquisition_us||k.acquisition_us-previous.acquisition_us>50000)return reject("invalid_gyro_or_gap",true);
        if(!rebuild(&k,nullptr))return false;
        diagnostics_.reason="predicted";return true;
    }
    bool update(const TrajectoryRecord& record,uint64_t host_now){
        if(!valid_||!window_)return reject("capture_window_required");
        const auto& p=record.packet;const auto newest=live_.knots.back().input.acquisition_us;
        if(host_now<newest||host_now-newest>50000)return reject("gyro_history_stale");
        if(p.stream!=plan_.stream||p.calibration_revision!=plan_.calibration_revision)return reject("source_or_calibration_changed",true);
        const auto slot=std::find_if(plan_.slots.begin(),plan_.slots.end(),[&](const auto& s){return s.sequence==p.sequence&&s.start_us==p.start_us&&s.end_us==p.end_us;});
        if(slot==plan_.slots.end())return reject("unexpected_capture_slot");
        for(const auto& old:seen_)if(old.packet.sequence==p.sequence){if(!sameRecord(old,record))return reject("altered_identity",true);diagnostics_.reason="duplicate_record";return true;}
        if(p.arrival_us<p.end_us||p.arrival_us>host_now)return reject("invalid_receipt");
        if(p.end_us>newest)return reject("awaiting_gyro_history");
        if(p.start_us<live_.knots.front().input.acquisition_us||host_now-p.end_us>settings_.history_us)return reject("expired_exposure");
        if(record.evidence==Evidence::GateOnlyCensored||(record.evidence==Evidence::ExogenousMissing&&record.guard_rejected))return reject("censored_likelihood_required",true);
        if(record.evidence==Evidence::ExogenousMissing){if(!record.exogenous_missing_qualified)return reject("missingness_model_required");seen_.push_back(record);diagnostics_.reason="exogenous_missing";return true;}
        if(record.evidence!=Evidence::RawRetained)return reject("unknown_evidence_kind");
        if(!p.interval_qualified||!p.independent_camera_noise||!positiveNoise(p.camera_noise))return reject("raw_noise_or_interval_unqualified");
        for(double v:p.mean_rate)if(!std::isfinite(v))return reject("invalid_raw_value");
        for(uint64_t time:{p.start_us,p.end_us})if(std::none_of(live_.knots.begin(),live_.knots.end(),[&](const auto& k){return k.input.acquisition_us==time;}))return reject("unsupported_acquisition_grid");
        window_reordered_|=p.end_us<=last_raw_us_||p.end_us<newest;
        const Factor factor{record,window_,size_t(slot-plan_.slots.begin())};if(!rebuild(nullptr,&factor))return false;
        seen_.push_back(record);++diagnostics_.accepted;last_raw_us_=std::max(last_raw_us_,p.end_us);diagnostics_.reason="accepted_raw_likelihood";return true;
    }
    Posterior posterior(uint64_t host_now)const{
        Posterior out;out.epoch=epoch_;out.stream=plan_.stream;out.last_acquisition_us=last_raw_us_;
        out.approximate_uncertified=settings_.approximate_fixed_lag;
        if(settings_.approximate_fixed_lag)out.approximation_error_upper=NAN;
        if(!valid_||live_.knots.empty()){out.reason=diagnostics_.reason;return out;}
        out.calibration_revision=live_.knots.back().input.calibration_revision;
        if(!window_||seen_.size()!=plan_.slots.size()){out.reason="incomplete_capture_schedule";return out;}
        const uint64_t newest=live_.knots.back().input.acquisition_us;
        if(host_now<newest||host_now-newest>50000||!last_raw_us_||host_now-last_raw_us_>50000){out.reason="raw_evidence_stale_or_missing";return out;}
        for(const auto& record:seen_){const auto slot=std::find_if(plan_.slots.begin(),plan_.slots.end(),[&](const auto& s){return s.sequence==record.packet.sequence;});
            if(record.evidence==Evidence::RawRetained){++out.raw_records;out.raw_sequences[size_t(slot-plan_.slots.begin())]=record.packet.sequence;}else ++out.missing_records;}
        const size_t last=4*(live_.knots.size()-1);
        for(const auto& c:live_.components){Component part;part.weight=std::exp(c.log_weight);part.faults=c.window_faults;
            for(size_t i=0;i<4;++i){part.mean[i]=c.mean[last+i];for(size_t j=0;j<4;++j)part.covariance[i][j]=c.covariance[last+i][last+j];out.mean[i]+=part.weight*part.mean[i];}
            for(size_t j=0;j<plan_.slots.size();++j)if((c.window_faults>>j)&1)out.fault_probability[j]+=part.weight;
            out.components.push_back(part);}
        for(const auto& c:out.components)for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)out.covariance[i][j]+=c.weight*(c.covariance[i][j]+(c.mean[i]-out.mean[i])*(c.mean[j]-out.mean[j]));
        for(double v:out.mean)if(!std::isfinite(v)){Posterior failed;failed.reason="nonfinite_summary";failed.approximate_uncertified=settings_.approximate_fixed_lag;if(settings_.approximate_fixed_lag)failed.approximation_error_upper=NAN;return failed;}
        if(!detail::covariancePsd(out.covariance,4)){Posterior failed;failed.reason="invalid_summary_covariance";failed.approximate_uncertified=settings_.approximate_fixed_lag;if(settings_.approximate_fixed_lag)failed.approximation_error_upper=NAN;return failed;}
        out.log_evidence=live_.log_evidence;
        if(settings_.approximate_fixed_lag){out.computed=true;out.reason="test_only_fixed_lag_moment_approximation";return out;}
        out.approximation_error_upper=errorUpper(live_);out.log_evidence_is_retained_lower=out.approximation_error_upper>0;
        out.computed=true;out.reason=out.approximation_error_upper>0?"offline_error_bounded_retained_trajectory_only":"offline_conditional_trajectory_only";return out;
    }
    const TrajectoryState& audit()const{return live_;}
    const TrajectoryState& canonicalAnchorAudit()const{return anchor_;}
    size_t workspaceStorageBytes()const{
        size_t bytes=0;
        const auto matrix=[&](const auto& p){bytes+=p.values.capacity()*sizeof(double);};
        const auto components=[&](const auto& group){bytes+=group.capacity()*sizeof(TrajectoryComponent);for(const auto& c:group){bytes+=c.mean.capacity()*sizeof(double);matrix(c.covariance);}};
        for(const auto* state:{&workspace_.rebuilding,&workspace_.anchor}){components(state->components);bytes+=state->knots.capacity()*sizeof(TrajectoryKnot);}
        components(workspace_.branches);components(workspace_.groups);
        for(const auto& h:workspace_.h)bytes+=h.capacity()*sizeof(double);
        bytes+=(workspace_.ph.capacity()+workspace_.gain.capacity())*sizeof(Pair)+workspace_.group_index.capacity()*sizeof(size_t);
        bytes+=(workspace_.transport_mean.capacity()+workspace_.merge_mean.capacity())*sizeof(double);
        matrix(workspace_.transport_covariance);matrix(workspace_.merge_covariance);matrix(workspace_.psd);return bytes;
    }
    const TrajectoryDiagnostics& diagnostics()const{return diagnostics_;}
};
} // namespace test_local::relative_navigation::conditional_likelihood
