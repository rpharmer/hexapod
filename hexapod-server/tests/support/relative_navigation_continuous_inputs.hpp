#pragma once
#include "relative_navigation_shared_trajectory.hpp"
#include "relative_navigation_nonlinear_update.hpp"
#include "relative_navigation_input_chart.hpp"
#include "relative_navigation_gaussian_moments.hpp"
#include <functional>
#include <limits>
#include <map>

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY: bounded cloned nonlinear Gaussian sum, not a certified posterior.
// Per clone: pXY,vXY,yaw,nominal-minus-true gyroXYZ/height/roll/pitch. Static
// image bias remains joint; gains and recent raw fault regimes remain a mixture.
// No extra camera R is added for the input errors reused by flow and yaw.
using InputCovariance=std::array<std::array<double,6>,6>;
struct ContinuousInputSettings {
    bool declared{};InputCovariance initial_covariance{},walk_density_covariance{};
    std::array<std::array<double,6>,4> initial_motion_input_cross{};
    double acceleration_density{.05};FaultModel faults{};
    bool domain_safe_nonlinear_update{}; // Explicit test-only comparator; no runtime switch.
    double maximum_likelihood_fraction{1}; // 1 retains a supported original full update; .125 is the rejected offline comparator.
    bool bounded_input_chart{};
    bool cubature_measurement{},cubature_summary{}; // Independent offline ablations, never automatic recovery.
    bool additive_measurement{}; // Physical-prior cubature; unsupported integration points fence the whole update.
    bool joint_input_chart{}; // One ray through the full correlated state: preserves affine null spaces.
    unsigned recent_fault_slots{4}; // Offline memory comparator: retain MORE histories, never prune nodes.
    // Sliding knot retention (default 4). Phase-L online probes may raise this
    // to the scored prefix length plus the origin knot (≤32); not a sobol
    // capacity-budget change.
    size_t maximum_knots{4};
    // Retired noise-inflation experiment; only zero is supported. Genuine LM
    // damps a trajectory step, not physical measurement covariance.
    double ieks_measurement_lambda{0};
};
class ContinuousInputTrajectory {
public:
    struct Gaussian {size_t node{};unsigned recent{};double log_weight{};Pair gain{};std::vector<double> mean;TrajectorySquare covariance;};
    struct Audit {std::vector<Gaussian> components;std::vector<ExposureKnot> knots;double log_evidence{};uint64_t merges{},raw_updates{};
        uint64_t nonlinear_solves{},nonlinear_iterations{},nonlinear_backtracks{};NonlinearUpdateAudit last_nonlinear;};
    // Diagnostic only: even a tiny incompatible branch currently fences the
    // whole model. Recording its mass is not permission to prune that mass.
    struct PredictionFailure {bool recorded{};size_t node{};unsigned recent{};uint64_t acquisition_us{};double log_weight{},height_m{},roll{},pitch{},gyro_norm{};};
    using UpdateObserver=std::function<void(const Gaussian&,const Gaussian&,const TrajectoryRecord&,const Noise&,const GaussianUpdate&,
        const std::vector<ExposureKnot>&,const std::vector<ExposureKnot>&,const std::function<bool(const std::vector<double>&,Pair&)>&)>;
private:
    static constexpr size_t stride=11,max_nodes=9;
    ContinuousInputSettings settings_;Audit state_;PredictionFailure prediction_failure_;std::vector<uint64_t> scenario_ids_;std::vector<size_t> node_scenario_;
    CapturePlan plan_;std::vector<ExposureKnot> pending_;std::vector<TrajectoryRecord> received_,committed_;
    uint64_t revision_{},gyro_stream_{},last_sequence_{},last_end_{},last_raw_{},last_host_{};
    bool started_{},valid_{},complete_{};std::string reason_{"continuous_joint_input_prior_required"};
    UpdateObserver update_observer_; // Explicit offline audit hook; empty in all existing paths.
    // Optional IEKS external linearization points (physical means). When set and
    // matching the current state size, predict/update Jacobians are evaluated at
    // these anchors (Bell IEKS / GN outer iteration). Empty => linearize about
    // the filter mean (ordinary EKF). Measurement residual becomes
    // y - h(x*) - H(x_prior - x*) when the measurement anchor is armed.
    std::vector<double> measurement_linearization_anchor_;
    std::vector<double> process_linearization_anchor_;
    // Full previous-iteration joint mean; left-aligned prefixes are applied
    // automatically at each append/apply so mid-window sizes stay consistent.
    std::vector<double> ieks_path_;
    bool ieks_process_relin_{true};
    double ieks_path_blend_{1}; // 1 = full Bell about path; (0,1) softens toward filter mean
    // Chronological RTS research: per-knot predicted/filtered newest-block
    // snapshots (Rauch–Tung–Striebel / Särkkä). Not production.
    bool rts_recording_{};
    using KnotF=std::array<std::array<double,stride>,stride>;
    struct RtsNodeSnap {
        size_t node{};double log_weight{};Pair gain{};
        std::vector<double> pred_mean,filt_mean;
        TrajectorySquare pred_cov,filt_cov;KnotF F{};
    };
    struct RtsKnotEpoch {
        uint64_t acquisition_us{};
        std::vector<double> mix_pred_mean,mix_filt_mean;
        TrajectorySquare mix_pred_cov,mix_filt_cov;KnotF mix_F{};
        std::vector<RtsNodeSnap> nodes;
    };
    std::vector<RtsKnotEpoch> rts_epochs_;
    std::vector<KnotF> rts_append_F_; // parallel to components after last append
    std::vector<double> rts_smoothed_joint_; // reconstructed [knots|gain] after RTS
    bool fail(const char* why){valid_=false;reason_=why;return false;}
    static bool extractNewestKnot(const Gaussian& c,size_t knot_count,std::vector<double>& mean,TrajectorySquare& cov){
        if(knot_count==0||c.mean.size()!=stride*knot_count+2)return false;
        const size_t last=stride*(knot_count-1);
        mean.assign(stride,0);cov=TrajectorySquare(stride);
        for(size_t i=0;i<stride;++i){mean[i]=c.mean[last+i];
            for(size_t j=0;j<stride;++j)cov[i][j]=c.covariance[last+i][last+j];}
        return detail::covariancePsd(cov,stride);
    }
    static bool mixtureNewestKnot(const std::vector<Gaussian>& comps,size_t knot_count,
            std::vector<double>& mean,TrajectorySquare& cov,KnotF* F_out,const std::vector<KnotF>* Fs){
        if(comps.empty())return false;
        double peak=-std::numeric_limits<double>::infinity();
        for(const auto& c:comps)peak=std::max(peak,c.log_weight);
        mean.assign(stride,0);cov=TrajectorySquare(stride);double mass=0;size_t best=0;double best_w=-INFINITY;
        std::vector<std::vector<double>> means;std::vector<double> weights;
        for(size_t ci=0;ci<comps.size();++ci){
            std::vector<double> m;TrajectorySquare p;
            if(!extractNewestKnot(comps[ci],knot_count,m,p))return false;
            const double w=std::exp(comps[ci].log_weight-peak);mass+=w;
            for(size_t i=0;i<stride;++i)mean[i]+=w*m[i];
            means.push_back(std::move(m));weights.push_back(w);
            if(w>best_w){best_w=w;best=ci;}
        }
        if(!(mass>0))return false;
        for(double& v:mean)v/=mass;
        for(size_t ci=0;ci<comps.size();++ci){
            const double w=weights[ci]/mass;
            TrajectorySquare p;std::vector<double> m;extractNewestKnot(comps[ci],knot_count,m,p);
            for(size_t i=0;i<stride;++i)for(size_t j=0;j<stride;++j)
                cov[i][j]+=w*(p[i][j]+(m[i]-mean[i])*(m[j]-mean[j]));
        }
        if(F_out&&Fs&&Fs->size()==comps.size())*F_out=(*Fs)[best];
        return detail::covariancePsd(cov,stride);
    }
    static bool choleskySolve(const TrajectorySquare& a,const std::vector<double>& b,std::vector<double>& x){
        const size_t n=a.n;if(b.size()!=n)return false;
        // Copy with a tiny ridge so near-singular predicted covs still admit a gain
        // (research RTS only; not a production covariance repair).
        TrajectorySquare A=a;double scale=0;for(size_t i=0;i<n;++i)scale=std::max(scale,std::abs(A[i][i]));
        const double ridge=1e-12*(1+scale);
        for(size_t i=0;i<n;++i)A[i][i]+=ridge;
        TrajectorySquare L(n);
        for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j){
            double s=A[i][j];for(size_t k=0;k<j;++k)s-=L[i][k]*L[j][k];
            if(i==j){if(!(s>0))return false;L[i][j]=std::sqrt(s);}else L[i][j]=s/L[j][j];
        }
        std::vector<double> y(n);x.assign(n,0);
        for(size_t i=0;i<n;++i){double s=b[i];for(size_t j=0;j<i;++j)s-=L[i][j]*y[j];y[i]=s/L[i][i];}
        for(size_t i=n;i--;){double s=y[i];for(size_t j=i+1;j<n;++j)s-=L[j][i]*x[j];x[i]=s/L[i][i];}
        for(double v:x)if(!std::isfinite(v))return false;
        return true;
    }
    // Classic RTS on newest-knot marginals. Fs[k] maps epoch k-1 → k (identity at 0).
    // mean_only: update means only (hold forward P); avoids fragile PSD rebuilds.
    static bool rtsBackward(std::vector<std::vector<double>>& filt_m,std::vector<TrajectorySquare>& filt_p,
            const std::vector<std::vector<double>>& pred_m,const std::vector<TrajectorySquare>& pred_p,
            const std::vector<KnotF>& Fs,bool mean_only=true){
        const size_t T=filt_m.size();
        if(T<2||filt_p.size()!=T||pred_m.size()!=T||pred_p.size()!=T||Fs.size()!=T)return false;
        for(size_t k=T-1;k--;){
            // G = P_f F^T P_{k+1|k}^{-1}
            TrajectorySquare M(stride);
            for(size_t i=0;i<stride;++i)for(size_t j=0;j<stride;++j){
                double v=0;for(size_t t=0;t<stride;++t)v+=filt_p[k][i][t]*Fs[k+1][j][t];
                M[i][j]=v;
            }
            KnotF G{};
            for(size_t i=0;i<stride;++i){
                std::vector<double> row(stride);for(size_t j=0;j<stride;++j)row[j]=M[i][j];
                std::vector<double> z;
                if(!choleskySolve(pred_p[k+1],row,z))return false;
                for(size_t j=0;j<stride;++j)G[i][j]=z[j];
            }
            std::vector<double> delta(stride);
            for(size_t i=0;i<stride;++i)
                delta[i]=i==4?principalAngleRad(filt_m[k+1][i]-pred_m[k+1][i]):(filt_m[k+1][i]-pred_m[k+1][i]);
            for(size_t i=0;i<stride;++i){
                double c=0;for(size_t j=0;j<stride;++j)c+=G[i][j]*delta[j];
                if(!std::isfinite(c))return false;
                filt_m[k][i]+=c;
            }
            filt_m[k][4]=principalAngleRad(filt_m[k][4]);
            if(mean_only)continue;
            TrajectorySquare dP(stride);
            for(size_t i=0;i<stride;++i)for(size_t j=0;j<stride;++j)
                dP[i][j]=filt_p[k+1][i][j]-pred_p[k+1][i][j];
            for(size_t i=0;i<stride;++i)for(size_t j=0;j<stride;++j){
                double v=0;for(size_t a=0;a<stride;++a)for(size_t b=0;b<stride;++b)v+=G[i][a]*dP[a][b]*G[j][b];
                filt_p[k][i][j]+=v;
            }
            // Symmetrize; if still not PSD, keep the forward P (mean still smoothed).
            for(size_t i=0;i<stride;++i)for(size_t j=i+1;j<stride;++j){
                const double s=.5*(filt_p[k][i][j]+filt_p[k][j][i]);filt_p[k][i][j]=filt_p[k][j][i]=s;}
            if(!detail::covariancePsd(filt_p[k],stride)){
                // revert P for this epoch
                for(size_t i=0;i<stride;++i)for(size_t j=0;j<stride;++j){
                    double v=0;for(size_t a=0;a<stride;++a)for(size_t b=0;b<stride;++b)v+=G[i][a]*dP[a][b]*G[j][b];
                    filt_p[k][i][j]-=v;
                }
            }
        }
        return true;
    }
    bool snapshotRtsPredicted(){
        if(!rts_recording_||state_.knots.empty())return true;
        RtsKnotEpoch ep;ep.acquisition_us=state_.knots.back().acquisition_us;
        if(!mixtureNewestKnot(state_.components,state_.knots.size(),ep.mix_pred_mean,ep.mix_pred_cov,&ep.mix_F,&rts_append_F_))
            return fail("invalid_rts_predict_snapshot");
        // Group by scenario node (component-wise lineage ignores recent-fault bits).
        std::map<size_t,std::vector<size_t>> by_node;
        for(size_t i=0;i<state_.components.size();++i)by_node[state_.components[i].node].push_back(i);
        for(const auto& [node,idxs]:by_node){
            RtsNodeSnap snap;snap.node=node;snap.log_weight=-INFINITY;
            double peak=-INFINITY;for(size_t i:idxs)peak=std::max(peak,state_.components[i].log_weight);
            double mass=0;snap.pred_mean.assign(stride,0);snap.pred_cov=TrajectorySquare(stride);
            std::vector<std::vector<double>> means;std::vector<TrajectorySquare> covs;std::vector<double> ws;
            size_t best=idxs.front();double best_w=-INFINITY;
            for(size_t i:idxs){
                std::vector<double> m;TrajectorySquare p;
                if(!extractNewestKnot(state_.components[i],state_.knots.size(),m,p))return fail("invalid_rts_node_predict");
                const double w=std::exp(state_.components[i].log_weight-peak);mass+=w;
                for(size_t a=0;a<stride;++a)snap.pred_mean[a]+=w*m[a];
                means.push_back(std::move(m));covs.push_back(std::move(p));ws.push_back(w);
                snap.log_weight=logAdd(snap.log_weight,state_.components[i].log_weight);
                if(w>best_w){best_w=w;best=i;}
            }
            if(!(mass>0))return fail("invalid_rts_node_mass");
            for(double& v:snap.pred_mean)v/=mass;
            for(size_t t=0;t<idxs.size();++t){const double w=ws[t]/mass;
                for(size_t a=0;a<stride;++a)for(size_t b=0;b<stride;++b)
                    snap.pred_cov[a][b]+=w*(covs[t][a][b]+(means[t][a]-snap.pred_mean[a])*(means[t][b]-snap.pred_mean[b]));}
            snap.gain=state_.components[best].gain;
            if(rts_append_F_.size()==state_.components.size())snap.F=rts_append_F_[best];
            else{for(size_t i=0;i<stride;++i)snap.F[i][i]=1;}
            if(!detail::covariancePsd(snap.pred_cov,stride))return fail("invalid_rts_node_predict_cov");
            ep.nodes.push_back(std::move(snap));
        }
        rts_epochs_.push_back(std::move(ep));
        return true;
    }
    bool snapshotRtsFiltered(){
        if(!rts_recording_||rts_epochs_.empty())return true;
        auto& ep=rts_epochs_.back();
        if(!mixtureNewestKnot(state_.components,state_.knots.size(),ep.mix_filt_mean,ep.mix_filt_cov,nullptr,nullptr))
            return fail("invalid_rts_filter_snapshot");
        for(auto& snap:ep.nodes){
            std::vector<size_t> idxs;
            for(size_t i=0;i<state_.components.size();++i)if(state_.components[i].node==snap.node)idxs.push_back(i);
            if(idxs.empty())return fail("invalid_rts_node_filter_missing");
            double peak=-INFINITY;for(size_t i:idxs)peak=std::max(peak,state_.components[i].log_weight);
            double mass=0;snap.filt_mean.assign(stride,0);snap.filt_cov=TrajectorySquare(stride);
            std::vector<std::vector<double>> means;std::vector<TrajectorySquare> covs;std::vector<double> ws;
            for(size_t i:idxs){
                std::vector<double> m;TrajectorySquare p;
                if(!extractNewestKnot(state_.components[i],state_.knots.size(),m,p))return fail("invalid_rts_node_filter");
                const double w=std::exp(state_.components[i].log_weight-peak);mass+=w;
                for(size_t a=0;a<stride;++a)snap.filt_mean[a]+=w*m[a];
                means.push_back(std::move(m));covs.push_back(std::move(p));ws.push_back(w);
            }
            if(!(mass>0))return fail("invalid_rts_node_filter_mass");
            for(double& v:snap.filt_mean)v/=mass;
            for(size_t t=0;t<idxs.size();++t){const double w=ws[t]/mass;
                for(size_t a=0;a<stride;++a)for(size_t b=0;b<stride;++b)
                    snap.filt_cov[a][b]+=w*(covs[t][a][b]+(means[t][a]-snap.filt_mean[a])*(means[t][b]-snap.filt_mean[b]));}
            if(!detail::covariancePsd(snap.filt_cov,stride))return fail("invalid_rts_node_filter_cov");
        }
        return true;
    }
    Noise dampedNoise(const Noise& noise)const{
        return noise; // start() fences the old noise-inflation experiment.
    }
    bool syncIeksAnchors(size_t n){
        if(ieks_path_.empty()){
            measurement_linearization_anchor_.clear();
            process_linearization_anchor_.clear();
            return true;
        }
        // Joint layout is [knot_0|...|knot_{m-1}|gain0|gain1]. Intermediate
        // size n=stride*k+2 must take the first k knot blocks from the path and
        // the path's trailing gain — not a naive left-aligned n-prefix (that
        // would mis-read the next knot as gain and wreck Bell IEKS).
        if(n<2||ieks_path_.size()<n||(n-2)%stride!=0||(ieks_path_.size()-2)%stride!=0)return false;
        const size_t knots= (n-2)/stride;
        const size_t path_knots=(ieks_path_.size()-2)/stride;
        if(knots>path_knots)return false;
        std::vector<double> prefix(n);
        for(size_t i=0;i<stride*knots;++i)prefix[i]=ieks_path_[i];
        prefix[n-2]=ieks_path_[ieks_path_.size()-2];
        prefix[n-1]=ieks_path_[ieks_path_.size()-1];
        if(!supportedMean(prefix))return false;
        measurement_linearization_anchor_=std::move(prefix);
        if(ieks_process_relin_)process_linearization_anchor_=measurement_linearization_anchor_;
        else process_linearization_anchor_.clear();
        return true;
    }
    // Soft IEKS: x*_used = (1-β)·x_prior + β·path_prefix (yaw wrapped).
    std::vector<double> blendedAnchor(const std::vector<double>& prior,const std::vector<double>& anchor)const{
        if(ieks_path_blend_>=1||anchor.size()!=prior.size())return anchor;
        if(ieks_path_blend_<=0)return prior;
        std::vector<double> out(prior.size());
        const size_t knot_count=state_.knots.size();
        for(size_t i=0;i<prior.size();++i){
            const double d=stateDelta(i,knot_count,anchor[i],prior[i]);
            out[i]=prior[i]+ieks_path_blend_*d;
        }
        wrapYawMeans(out,knot_count);
        return out;
    }
    static double logAdd(double a,double b){const double m=std::max(a,b);return m+std::log(std::exp(a-m)+std::exp(b-m));}
    static ExposureKnot correct(ExposureKnot k,const std::vector<double>& mean,size_t at){
        k.body_gyro.x-=mean[at+5];k.body_gyro.y-=mean[at+6];k.body_gyro.z-=mean[at+7];
        k.height_m-=mean[at+8];k.roll-=mean[at+9];k.pitch-=mean[at+10];return k;
    }
    static bool safe(const ExposureKnot& k){return k.stream&&k.sequence&&k.acquisition_us&&k.calibration_revision&&k.acquisition_qualified&&
        k.mount.configured&&hexapod_bridge::flow::valid_mount(k.mount)&&std::isfinite(k.roll)&&std::isfinite(k.pitch)&&std::isfinite(k.height_m)&&
        std::isfinite(k.vertical_velocity_mps)&&std::isfinite(k.body_gyro.x)&&std::isfinite(k.body_gyro.y)&&std::isfinite(k.body_gyro.z)&&
        std::isfinite(k.known_world_acceleration.x)&&std::isfinite(k.known_world_acceleration.y)&&k.known_world_acceleration.z==0&&
        std::abs(k.roll)<=.3&&std::abs(k.pitch)<=.3&&k.height_m>=.08&&k.height_m<=6&&std::abs(k.vertical_velocity_mps)<=.5&&
        vecNorm(k.body_gyro)<=.5&&vecNorm(k.known_world_acceleration)<=1;}
    static bool good(const Gaussian& g){for(double v:g.mean)if(!std::isfinite(v))return false;
        for(size_t i=0;i<g.mean.size();++i)if(g.covariance[i][i]<0)return false;
        return std::isfinite(g.log_weight)&&detail::covariancePsd(g.covariance,g.mean.size());}
    // Yaw lives at stride index 4 in each knot block; IEKS state deltas must wrap.
    static double stateDelta(size_t j,size_t knot_count,double x,double xstar){
        if(j<stride*knot_count&&(j%stride==4))return principalAngleRad(x-xstar);
        return x-xstar;
    }
    static void wrapYawMeans(std::vector<double>& mean,size_t knot_count){
        for(size_t i=0;i<knot_count;++i)mean[stride*i+4]=principalAngleRad(mean[stride*i+4]);
    }
    bool append(const ExposureKnot& k){
        if(state_.knots.size()==settings_.maximum_knots){
            for(auto& c:state_.components){const size_t n=c.mean.size()-stride;std::vector<double> m(n);TrajectorySquare p(n);
                for(size_t i=0;i<n;++i){m[i]=c.mean[i+stride];for(size_t j=0;j<n;++j)p[i][j]=c.covariance[i+stride][j+stride];}
                c.mean=std::move(m);c.covariance=std::move(p);}
            state_.knots.erase(state_.knots.begin());
            // Truncation breaks left-aligned IEKS path prefixes.
            process_linearization_anchor_.clear();
            measurement_linearization_anchor_.clear();
            ieks_path_.clear();
        }
        const size_t active=stride*state_.knots.size(),last=active-stride;
        const double dt=double(k.acquisition_us-state_.knots.back().acquisition_us)*1e-6;
        if(rts_recording_)rts_append_F_.assign(state_.components.size(),KnotF{});
        for(size_t ci=0;ci<state_.components.size();++ci){auto& c=state_.components[ci];
            const size_t n=c.mean.size();
            if(!ieks_path_.empty()&&!syncIeksAnchors(n))return fail("invalid_ieks_process_path_prefix");
            // Bell IEKS process linearization: evaluate f,F about x* when armed.
            const std::vector<double> process_blended=
                (process_linearization_anchor_.size()==n&&supportedMean(process_linearization_anchor_))
                ?blendedAnchor(c.mean,process_linearization_anchor_):std::vector<double>{};
            const bool use_process_anchor=!process_blended.empty()&&supportedMean(process_blended)&&ieks_path_blend_>0;
            const auto& xlin=use_process_anchor?process_blended:c.mean;
            const auto a=correct(state_.knots.back(),xlin,last),b=correct(k,xlin,last);if(!safe(a)||!safe(b)){
                const auto& rejected=!safe(a)?a:b;
                prediction_failure_={true,c.node,c.recent,rejected.acquisition_us,c.log_weight,rejected.height_m,rejected.roll,rejected.pitch,vecNorm(rejected.body_gyro)};
                return fail("unsafe_continuous_prediction_mean");}
            const double r=.5*(a.roll+b.roll),p=.5*(a.pitch+b.pitch),sr=std::sin(r),cr=std::cos(r),cp=std::cos(p);
            const double rate=(sr*b.body_gyro.y+cr*b.body_gyro.z)/cp,dr=(cr*b.body_gyro.y-sr*b.body_gyro.z)/cp,dp=rate*std::tan(p);
            std::array<std::array<double,stride>,stride> f{};
            for(size_t i=0;i<stride;++i)f[i][i]=1;
            f[0][2]=f[1][3]=dt;f[4][6]=-dt*sr/cp;f[4][7]=-dt*cr/cp;f[4][9]=-dt*dr;f[4][10]=-dt*dp;
            std::array<std::array<double,6>,stride> g{};
            for(size_t i=0;i<6;++i)g[5+i][i]=1;
            g[4]={0,-dt*sr/cp,-dt*cr/cp,0,-.5*dt*dr,-.5*dt*dp};
            const auto map=[&](size_t i){return i<active?i:i+stride;};
            std::vector<double> mean(n+stride);TrajectorySquare cov(n+stride);
            std::array<std::vector<double>,stride> cross;
            for(size_t i=0;i<stride;++i){cross[i].resize(n);for(size_t j=0;j<n;++j)for(size_t t=0;t<stride;++t)cross[i][j]+=f[i][t]*c.covariance[last+t][j];}
            for(size_t i=0;i<n;++i){mean[map(i)]=c.mean[i];for(size_t j=0;j<n;++j)cov[map(i)][map(j)]=c.covariance[i][j];}
            // New-block mean: f(x*) + F(x*)(x - x*) (collapses to f(x) when x*=x).
            for(size_t i=0;i<stride;++i){double block=xlin[last+i];
                for(size_t t=0;t<stride;++t)block+=f[i][t]*stateDelta(last+t,state_.knots.size(),c.mean[last+t],xlin[last+t]);
                mean[active+i]=block;
                for(size_t j=0;j<n;++j)cov[active+i][map(j)]=cov[map(j)][active+i]=cross[i][j];
                for(size_t j=0;j<stride;++j){double v=0;for(size_t t=0;t<stride;++t)v+=cross[i][last+t]*f[j][t];
                    for(size_t u=0;u<6;++u)for(size_t v0=0;v0<6;++v0)v+=dt*g[i][u]*settings_.walk_density_covariance[u][v0]*g[j][v0];
                    cov[active+i][active+j]=v;}}
            mean[active]+=dt*xlin[last+2]+.5*dt*dt*k.known_world_acceleration.x;
            mean[active+1]+=dt*xlin[last+3]+.5*dt*dt*k.known_world_acceleration.y;
            // Velocity/accel driven terms already include F*delta via f[0][2],f[1][3];
            // world accel is exogenous. Yaw: principalAngle(x*_yaw + dt*rate + F_yaw·delta).
            mean[active+2]+=dt*k.known_world_acceleration.x;mean[active+3]+=dt*k.known_world_acceleration.y;
            mean[active+4]=principalAngleRad(mean[active+4]+dt*rate);
            const double density=settings_.acceleration_density*settings_.acceleration_density;
            for(size_t axis=0;axis<2;++axis){cov[active+axis][active+axis]+=density*dt*dt*dt/3;
                cov[active+axis][active+axis+2]+=density*dt*dt/2;cov[active+axis+2][active+axis]+=density*dt*dt/2;cov[active+axis+2][active+axis+2]+=density*dt;}
            if(rts_recording_&&ci<rts_append_F_.size())rts_append_F_[ci]=f;
            c.mean=std::move(mean);c.covariance=std::move(cov);if(!good(c))return fail("invalid_continuous_prediction_covariance");
        }state_.knots.push_back(k);return true;
    }
    static bool imageAt(const Gaussian& c,const std::vector<double>& mean,const FlowExposure& packet,const std::vector<ExposureKnot>& knots,Pair& result){
        if(knots.empty()||mean.size()!=stride*knots.size()+2)return false;
        const auto index=[&](uint64_t t){for(size_t i=0;i<knots.size();++i)if(knots[i].acquisition_us==t)return i;return knots.size();};
        const size_t begin=index(packet.start_us),end=index(packet.end_us);if(begin>=end||end==knots.size())return false;
        result={-mean[mean.size()-2],-mean[mean.size()-1]};const double span=double(packet.end_us-packet.start_us)*1e-6;
        for(size_t i=begin+1;i<=end;++i){const auto a=correct(knots[i-1],mean,stride*(i-1)),b=correct(knots[i],mean,stride*i);
            if(!safe(a)||!safe(b))return false;
            ExposureMotion xa{},xb{};for(size_t j=0;j<5;++j){xa[j]=mean[stride*(i-1)+j];xb[j]=mean[stride*i+j];}
            Pair raw{};if(!ExposureFilter::imageSlice(a,b,xa,xb,{},raw))return false;
            const double weight=double(b.acquisition_us-a.acquisition_us)*1e-6/span;
            for(size_t axis=0;axis<2;++axis)result[axis]+=weight*(1-c.gain[axis])*raw[axis];
        }return std::isfinite(result[0])&&std::isfinite(result[1]);
    }
    bool image(const Gaussian& c,const std::vector<double>& mean,const FlowExposure& packet,Pair& result)const{return imageAt(c,mean,packet,state_.knots,result);}
    bool supportedMean(const std::vector<double>& mean)const{
        for(size_t i=0;i<state_.knots.size();++i)if(!safe(correct(state_.knots[i],mean,stride*i)))return false;
        // Known later inputs in this capture, not later raw evidence. A mode
        // must also support unchanged-error prediction to that input grid.
        const size_t last=stride*(state_.knots.size()-1);
        for(const auto& k:pending_)if(k.acquisition_us>state_.knots.back().acquisition_us&&!safe(correct(k,mean,last)))return false;
        return true;
    }
    // Bell IEKF measurement update in physical coordinates. When
    // measurement_linearization_anchor_ matches state size, Jacobians and h(·)
    // are evaluated at that anchor and the residual is
    // y - h(x*) - H(x_prior - x*) (IEKS outer-iteration linearization).
    bool bellIekfApply(const Gaussian& c,const TrajectoryRecord& record,const Noise& noise,Gaussian& next,GaussianUpdate& result){
        const size_t n=c.mean.size();
        const bool have_anchor=measurement_linearization_anchor_.size()==n&&supportedMean(measurement_linearization_anchor_);
        const std::vector<double> blended=have_anchor?blendedAnchor(c.mean,measurement_linearization_anchor_):std::vector<double>{};
        const bool use_anchor=have_anchor&&!blended.empty()&&supportedMean(blended)&&(ieks_path_blend_>0);
        const auto& xlin=use_anchor?blended:c.mean;
        if(!supportedMean(c.mean)||!supportedMean(xlin))return fail("invalid_ieks_linearization_domain");
        Pair h_at_lin{};
        if(!image(c,xlin,record.packet,h_at_lin))return fail("invalid_ieks_linearization_image");
        std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};
        for(size_t j=0;j<n;++j){
            if(j<stride*state_.knots.size()&&(j%stride==2||j%stride==3))continue;
            constexpr double epsilon=1e-6;
            auto lo=xlin,hi=xlin;lo[j]-=epsilon;hi[j]+=epsilon;Pair a{},b{};
            const bool left=supportedMean(lo)&&image(c,lo,record.packet,a);
            const bool right=supportedMean(hi)&&image(c,hi,record.packet,b);
            if(!left&&!right)return fail("invalid_ieks_linearization");
            for(size_t axis=0;axis<2;++axis)
                h[axis][j]=left&&right?(b[axis]-a[axis])/(2*epsilon):left?(h_at_lin[axis]-a[axis])/epsilon:(b[axis]-h_at_lin[axis])/epsilon;
        }
        Pair residual{record.packet.mean_rate[0]-h_at_lin[0],record.packet.mean_rate[1]-h_at_lin[1]};
        if(use_anchor)for(size_t axis=0;axis<2;++axis)for(size_t j=0;j<n;++j)
            residual[axis]-=h[axis][j]*stateDelta(j,state_.knots.size(),c.mean[j],xlin[j]);
        std::vector<Pair> ph(n),gain(n);
        for(size_t i=0;i<n;++i)for(size_t axis=0;axis<2;++axis)for(size_t j=0;j<n;++j)ph[i][axis]+=c.covariance[i][j]*h[axis][j];
        const Noise meas=dampedNoise(noise);
        result=conditionGaussianPrepared(c.mean,c.covariance,h,residual,meas,n,ph,gain,next.mean,next.covariance,true);
        if(result.valid)wrapYawMeans(next.mean,state_.knots.size());
        NonlinearUpdateAudit audit;audit.iterations=1;audit.likelihood_fraction=1;
        audit.reason=result.valid?(use_anchor?"ieks_bell_iekf_update":"physical_iekf_update"):"invalid_ieks_bell_iekf_update";
        ++state_.nonlinear_solves;++state_.nonlinear_iterations;state_.last_nonlinear=audit;
        return result.valid;
    }
    bool nonlinearApply(const Gaussian& c,const TrajectoryRecord& record,const Noise& noise,Gaussian& next,GaussianUpdate& result){
        const size_t n=c.mean.size();
        // IEKS outer iterations: always use Bell physical IEKF about the
        // external anchor (or prior mean). Chart/cubature remain the default
        // single-pass path when no IEKS anchor is armed.
        if(!measurement_linearization_anchor_.empty()||settings_.ieks_measurement_lambda>0){
            if(measurement_linearization_anchor_.empty()||measurement_linearization_anchor_.size()==n)
                return bellIekfApply(c,record,noise,next,result);
        }
        if(settings_.bounded_input_chart){
            const InputRetraction chart(c.mean,state_.knots,pending_,settings_.joint_input_chart);if(!chart.valid())return fail("invalid_input_chart_anchor");
            const auto predict=[&](const auto& delta,Pair& value){std::vector<double> physical;return chart.decode(delta,physical)&&supportedMean(physical)&&image(c,physical,record.packet,value);};
            const auto domain=[&](const auto& delta){std::vector<double> physical;return chart.decode(delta,physical)&&supportedMean(physical);};
            const auto linearize=[&](const auto& delta,Pair base,auto& h){
                for(size_t j=0;j<n;++j){if(j<stride*state_.knots.size()&&(j%stride==2||j%stride==3))continue;
                    constexpr double epsilon=1e-5;auto lo=delta,hi=delta;lo[j]-=epsilon;hi[j]+=epsilon;Pair a{},b{};
                    const bool left=predict(lo,a),right=predict(hi,b);if(!left&&!right)return false;
                    for(size_t axis=0;axis<2;++axis)h[axis][j]=left&&right?(b[axis]-a[axis])/(2*epsilon):left?(base[axis]-a[axis])/epsilon:(b[axis]-base[axis])/epsilon;
                }return true;
            };
            const std::vector<double> zero(n);auto tangent=zero;auto covariance=c.covariance;NonlinearUpdateAudit audit;Pair predicted{};
            std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};
            if(!domain(zero)||!predict(zero,predicted)||!linearize(zero,predicted,h))return fail("invalid_input_chart_linearization");
            std::vector<Pair> ph(n),gain(n);for(size_t i=0;i<n;++i)for(size_t axis=0;axis<2;++axis)for(size_t j=0;j<n;++j)ph[i][axis]+=c.covariance[i][j]*h[axis][j];
            const Noise meas=dampedNoise(noise);
            if(settings_.cubature_measurement){bool unsupported_point=false;const auto moments=gaussianMoments(zero,c.covariance,2,[&](const auto& delta,auto& value){Pair p{};
                    if(settings_.additive_measurement){auto physical=c.mean;for(size_t i=0;i<n;++i)physical[i]+=delta[i];if(!supportedMean(physical)||!image(c,physical,record.packet,p)){unsupported_point=true;return false;}
                    }else if(!predict(delta,p)){unsupported_point=true;return false;}
                    value={p[0],p[1]};return true;});
                if(unsupported_point)return fail(settings_.additive_measurement?"unsupported_physical_cubature_point":"unsupported_chart_cubature_point");
                result=conditionMoments(zero,c.covariance,moments,record.packet.mean_rate,meas,tangent,covariance);
            }else result=conditionGaussianPrepared(zero,c.covariance,h,Pair{record.packet.mean_rate[0]-predicted[0],record.packet.mean_rate[1]-predicted[1]},meas,n,ph,gain,tangent,covariance,true);
            audit.iterations=1;audit.likelihood_fraction=1;audit.reason=result.valid?"chart_gaussian_update":"invalid_chart_gaussian_update";
            ++state_.nonlinear_solves;++state_.nonlinear_iterations;state_.last_nonlinear=audit;
            if(!result.valid)return false;
            TrajectorySquare derivative;if(!chart.decode(tangent,next.mean,&derivative))return fail("invalid_input_chart_decode");
            if(settings_.cubature_summary){const auto summary=gaussianMoments(tangent,covariance,n,[&](const auto& delta,auto& physical){return chart.decode(delta,physical)&&supportedMean(physical);});
                if(!summary.valid)return fail("invalid_chart_moment_summary");
                next.mean=summary.mean;next.covariance=summary.covariance;
            }else next.covariance=InputRetraction::transport(covariance,derivative);
            return true;
        }
        const auto domain=[&](const auto& mean){return supportedMean(mean);};
        const auto predict=[&](const auto& mean,Pair& value){return image(c,mean,record.packet,value);};
        const auto linearize=[&](const auto& mean,Pair base,auto& h){
            for(size_t j=0;j<n;++j){if(j<stride*state_.knots.size()&&(j%stride==2||j%stride==3))continue;
                constexpr double epsilon=1e-6;auto lo=mean,hi=mean;lo[j]-=epsilon;hi[j]+=epsilon;Pair a{},b{};
                const bool left=domain(lo)&&predict(lo,a),right=domain(hi)&&predict(hi,b);
                if(!left&&!right)return false;
                for(size_t axis=0;axis<2;++axis)h[axis][j]=left&&right?(b[axis]-a[axis])/(2*epsilon):left?(base[axis]-a[axis])/epsilon:(b[axis]-base[axis])/epsilon;
            }return true;
        };
        NonlinearUpdateAudit audit;result=conditionDomainSafe(c.mean,c.covariance,record.packet.mean_rate,dampedNoise(noise),n,domain,predict,linearize,next.mean,next.covariance,audit,settings_.maximum_likelihood_fraction);
        ++state_.nonlinear_solves;state_.nonlinear_iterations+=audit.iterations;state_.nonlinear_backtracks+=audit.backtracks;state_.last_nonlinear=audit;
        return result.valid;
    }
    bool merge(){
        double total=-INFINITY;for(const auto& c:state_.components)total=std::isfinite(total)?logAdd(total,c.log_weight):c.log_weight;
        if(!std::isfinite(total))return fail("invalid_continuous_normalizer");
        state_.log_evidence+=total;
        for(auto& c:state_.components)c.log_weight-=total;
        std::sort(state_.components.begin(),state_.components.end(),[](const auto& a,const auto& b){return std::pair{a.node,a.recent}<std::pair{b.node,b.recent};});
        std::vector<Gaussian> grouped;
        for(size_t at=0;at<state_.components.size();){size_t end=at+1;
            while(end<state_.components.size()&&state_.components[end].node==state_.components[at].node&&state_.components[end].recent==state_.components[at].recent)++end;
            if(end==at+1)grouped.push_back(std::move(state_.components[at]));
            else{auto group=state_.components[at];const size_t n=group.mean.size();double mass=group.log_weight;
                for(size_t j=at+1;j<end;++j)mass=logAdd(mass,state_.components[j].log_weight);
                std::fill(group.mean.begin(),group.mean.end(),0);group.covariance=TrajectorySquare(n);group.log_weight=mass;
                for(size_t j=at;j<end;++j){const auto& c=state_.components[j];const double w=std::exp(c.log_weight-mass);for(size_t a=0;a<n;++a)group.mean[a]+=w*c.mean[a];}
                for(size_t j=at;j<end;++j){const auto& c=state_.components[j];const double w=std::exp(c.log_weight-mass);
                    for(size_t a=0;a<n;++a)for(size_t b=0;b<n;++b)group.covariance[a][b]+=w*(c.covariance[a][b]+(c.mean[a]-group.mean[a])*(c.mean[b]-group.mean[b]));}
                if(!good(group))return fail("invalid_continuous_moment_projection");
                grouped.push_back(std::move(group));state_.merges+=end-at-1;
            }at=end;
        }state_.components=std::move(grouped);return state_.components.size()<=max_nodes*(1u<<settings_.recent_fault_slots)||fail("continuous_component_bound");
    }
    bool apply(const TrajectoryRecord& record){
        if(record.evidence==Evidence::ExogenousMissing)return true;
        if(!state_.components.empty()&&!ieks_path_.empty()&&!syncIeksAnchors(state_.components.front().mean.size()))
            return fail("invalid_ieks_measurement_path_prefix");
        std::vector<Gaussian> branches;
        // IEKS outer iterations arm an external linearization anchor and must
        // take the Bell IEKF path even when the default single-linearization
        // settings leave domain_safe_nonlinear_update false.
        if(settings_.domain_safe_nonlinear_update||!measurement_linearization_anchor_.empty()||settings_.ieks_measurement_lambda>0){
            for(const auto& c:state_.components)for(unsigned fault=0;fault<2;++fault){const double p=fault?settings_.faults.probability:1-settings_.faults.probability;if(p==0)continue;
                auto next=c;GaussianUpdate u;
                if(!nonlinearApply(c,record,fault?settings_.faults.covariance:record.packet.camera_noise,next,u)){
                    if(!valid_)return false; // Preserve a chart-specific failure already latched by the callee.
                    return fail(state_.last_nonlinear.reason);
                }
                if(update_observer_)update_observer_(c,next,record,fault?settings_.faults.covariance:record.packet.camera_noise,u,state_.knots,pending_,[&](const auto& physical,Pair& value){return supportedMean(physical)&&image(c,physical,record.packet,value);});
                next.log_weight+=std::log(p)+u.log_likelihood;next.recent=((c.recent<<1)|fault)&((1u<<settings_.recent_fault_slots)-1);
                if(!good(next)||!supportedMean(next.mean))return fail("invalid_nonlinear_committed_state");
                branches.push_back(std::move(next));
            }
            state_.components=std::move(branches);if(!merge())return false;last_raw_=record.packet.end_us;++state_.raw_updates;return true;
        }
        for(const auto& c:state_.components){const size_t n=c.mean.size();Pair predicted{};if(!image(c,c.mean,record.packet,predicted))return fail("unsafe_continuous_image_mean");
            std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};
            for(size_t j=0;j<n;++j){if(j<stride*state_.knots.size()&&(j%stride==2||j%stride==3))continue;
                const double epsilon=1e-6;auto lo=c.mean,hi=c.mean;lo[j]-=epsilon;hi[j]+=epsilon;Pair a{},b{};
                if(!image(c,lo,record.packet,a)||!image(c,hi,record.packet,b))return fail("unsafe_continuous_image_linearization");
                for(size_t axis=0;axis<2;++axis)h[axis][j]=(b[axis]-a[axis])/(2*epsilon);}
            std::vector<Pair> ph(n),gain(n);for(size_t i=0;i<n;++i)for(size_t axis=0;axis<2;++axis)for(size_t j=0;j<n;++j)ph[i][axis]+=c.covariance[i][j]*h[axis][j];
            for(unsigned fault=0;fault<2;++fault){const double p=fault?settings_.faults.probability:1-settings_.faults.probability;if(p==0)continue;
                auto next=c;const Pair residual{record.packet.mean_rate[0]-predicted[0],record.packet.mean_rate[1]-predicted[1]};
                const auto u=conditionGaussianPrepared(c.mean,c.covariance,h,residual,fault?settings_.faults.covariance:record.packet.camera_noise,n,ph,gain,next.mean,next.covariance,true);
                if(!u.valid)return fail("invalid_continuous_gaussian_update");
                next.log_weight+=std::log(p)+u.log_likelihood;next.recent=((c.recent<<1)|fault)&((1u<<settings_.recent_fault_slots)-1);
                if(!good(next))return fail("invalid_continuous_updated_covariance");
                branches.push_back(std::move(next));
            }
        }state_.components=std::move(branches);if(!merge())return false;last_raw_=record.packet.end_us;++state_.raw_updates;return true;
    }
    bool flush(){
        if(received_.size()!=plan_.slots.size()||pending_.empty()||pending_.back().acquisition_us!=plan_.slots.back().end_us)return true;
        std::sort(received_.begin(),received_.end(),[](const auto& a,const auto& b){return a.packet.end_us<b.packet.end_us;});size_t next=0;
        for(const auto& k:pending_){
            if(!append(k))return false;
            if(rts_recording_&&!snapshotRtsPredicted())return false;
            while(next<received_.size()&&received_[next].packet.end_us==k.acquisition_us){
                if(!apply(received_[next]))return false;
                committed_.push_back(received_[next++]);if(committed_.size()>16)committed_.erase(committed_.begin());
            }
            if(rts_recording_&&!snapshotRtsFiltered())return false;
        }
        if(next!=received_.size())return fail("unsupported_continuous_capture_grid");
        pending_.clear();complete_=true;return true;
    }
public:
    explicit ContinuousInputTrajectory(ContinuousInputSettings settings):settings_(settings){}
    void enableRtsRecording(bool on=true){rts_recording_=on;if(!on){rts_epochs_.clear();rts_append_F_.clear();}}
    void clearMeasurementLinearizationAnchor(){measurement_linearization_anchor_.clear();}
    void clearProcessLinearizationAnchor(){process_linearization_anchor_.clear();}
    void clearIeksPath(){ieks_path_.clear();measurement_linearization_anchor_.clear();process_linearization_anchor_.clear();}
    bool setMeasurementLinearizationAnchor(const std::vector<double>& mean){
        if(mean.empty()||!supportedMean(mean)){measurement_linearization_anchor_.clear();return false;}
        measurement_linearization_anchor_=mean;return true;
    }
    bool setProcessLinearizationAnchor(const std::vector<double>& mean){
        if(mean.empty()||!supportedMean(mean)){process_linearization_anchor_.clear();return false;}
        process_linearization_anchor_=mean;return true;
    }
    // Full previous-iteration joint mean for Bell IEKS outer iterations.
    // Append/apply take left-aligned prefixes at the live state size.
    // process_relin=false ⇒ measurement-only IEKS (process stays EKF-about-filter).
    // path_blend∈(0,1] softens linearization toward the live prior (line-search).
    bool setIeksPath(const std::vector<double>& path,bool process_relin=true,double path_blend=1){
        if(path.empty()||!supportedMean(path)||!std::isfinite(path_blend)||path_blend<0||path_blend>1){
            clearIeksPath();return false;}
        ieks_path_=path;ieks_process_relin_=process_relin;ieks_path_blend_=path_blend;return true;
    }
    bool start(const ExposureKnot& k,std::vector<SharedInputScenario> prior,bool declared){
        if(started_)return fail("independent_joint_reacquisition_required");
        started_=true;clearIeksPath();rts_epochs_.clear();rts_append_F_.clear();
        if(settings_.ieks_measurement_lambda!=0)
            return fail("retired_measurement_noise_inflation_is_not_LM");
        if(!declared||!settings_.declared||!safe(k)||prior.empty()||prior.size()>9||settings_.recent_fault_slots<4||settings_.recent_fault_slots>6||
           settings_.maximum_knots<4||settings_.maximum_knots>32||
           ((settings_.cubature_measurement||settings_.cubature_summary)&&(!settings_.domain_safe_nonlinear_update||!settings_.bounded_input_chart))||
           (settings_.additive_measurement&&!settings_.cubature_measurement)||
           (settings_.joint_input_chart&&(!settings_.bounded_input_chart||!settings_.domain_safe_nonlinear_update))||
           !std::isfinite(settings_.maximum_likelihood_fraction)||settings_.maximum_likelihood_fraction<=0||settings_.maximum_likelihood_fraction>1||!detail::covariancePsd(settings_.initial_covariance,6)||
           !detail::covariancePsd(settings_.walk_density_covariance,6)||!std::isfinite(settings_.acceleration_density)||settings_.acceleration_density<0||settings_.acceleration_density>1||
           !std::isfinite(settings_.ieks_measurement_lambda)||settings_.ieks_measurement_lambda<0||settings_.ieks_measurement_lambda>1e3||
           !settings_.faults.declared||!std::isfinite(settings_.faults.probability)||settings_.faults.probability<0||settings_.faults.probability>1||!positiveNoise(settings_.faults.covariance))return fail("invalid_continuous_input_contract");
        for(size_t j=0;j<6;++j)if(settings_.initial_covariance[j][j]<0||settings_.walk_density_covariance[j][j]<0)return fail("invalid_continuous_input_covariance");
        std::sort(prior.begin(),prior.end(),[](const auto& a,const auto& b){return a.id<b.id;});double mass=0;
        for(size_t s=0;s<prior.size();++s){const auto& scenario=prior[s];if(!scenario.id||(s&&scenario.id==prior[s-1].id)||!std::isfinite(scenario.weight)||scenario.weight<=0||scenario.conditional_prior.empty())return fail("invalid_continuous_prior");
            scenario_ids_.push_back(scenario.id);double conditional=0;
            for(const auto& node:scenario.conditional_prior){if(state_.components.size()==max_nodes||!std::isfinite(node.weight)||node.weight<=0)return fail("continuous_node_bound");
                Gaussian g;g.node=state_.components.size();g.log_weight=std::log(scenario.weight)+std::log(node.weight);g.gain=node.gain;g.mean.resize(stride+2);g.covariance=TrajectorySquare(stride+2);
                constexpr std::array<size_t,4> map{2,3,11,12};for(size_t i=0;i<4;++i){g.mean[map[i]]=node.mean[i];for(size_t j=0;j<4;++j)g.covariance[map[i]][map[j]]=node.covariance[i][j];
                    for(size_t j=0;j<6;++j)g.covariance[map[i]][5+j]=g.covariance[5+j][map[i]]=settings_.initial_motion_input_cross[i][j];}
                for(size_t i=0;i<6;++i){g.mean[5+i]=scenario.error[i];for(size_t j=0;j<6;++j)g.covariance[5+i][5+j]=settings_.initial_covariance[i][j];}
                for(double v:g.gain)if(!std::isfinite(v))return fail("invalid_continuous_gain");
                if(!good(g)||!safe(correct(k,g.mean,0)))return fail("invalid_continuous_joint_prior");
                state_.components.push_back(std::move(g));node_scenario_.push_back(s);conditional+=node.weight;
            }if(std::abs(conditional-1)>1e-12)return fail("unnormalized_continuous_prior");mass+=scenario.weight;
        }if(!std::isfinite(mass)||std::abs(mass-1)>1e-12)return fail("unnormalized_continuous_prior");
        state_.knots.push_back(k);revision_=k.calibration_revision;gyro_stream_=k.stream;started_=valid_=true;reason_.clear();
        if(rts_recording_){
            // Epoch 0: prior is both predicted and filtered; F = I.
            rts_append_F_.assign(state_.components.size(),KnotF{});
            for(auto& F:rts_append_F_)for(size_t i=0;i<stride;++i)F[i][i]=1;
            if(!snapshotRtsPredicted())return false;
            if(!snapshotRtsFiltered())return false;
        }
        return true;
    }
    // Chronological RTS on newest-knot marginals (Rauch–Tung–Striebel).
    // component_wise=true: one RTS chain per scenario node; else mixture chain.
    // Writes the smoothed final knot block (+cov) back into live components.
    // RTS on newest-knot marginals, then rebuild a joint IEKS path from the
    // smoothed knot sequence (+ trailing gain). Final-time marginal equals the
    // filter, so scoring impact requires a subsequent IEKS re-filter about this path.
    bool smoothPrefixRts(bool=true,bool=true){
        // Node-level moment snapshots are not branch-aware RTS states:
        // static bias/cross-covariance and historical fault ancestry are lost.
        // Never manufacture one common smoothed mean for every component.
        return fail("retired_rts_requires_unmerged_joint_trajectory_solver");
    }
    const std::vector<double>& rtsSmoothedJointPath()const{return rts_smoothed_joint_;}
    bool beginWindow(const CapturePlan& p){if(!valid_||(!complete_&&!plan_.slots.empty()))return fail("incomplete_continuous_capture");
        if(p.epoch!=1||p.calibration_revision!=revision_||!p.stream||(plan_.stream&&p.stream!=plan_.stream)||p.slots.empty()||p.slots.size()>2)return fail("invalid_continuous_capture_plan");
        uint64_t seq=last_sequence_,end=last_end_;
        for(const auto& slot:p.slots){if(!slot.sequence||slot.sequence<=seq||slot.end_us<=end||!slot.start_us||slot.end_us<=slot.start_us||slot.end_us-slot.start_us>40000)return fail("invalid_continuous_capture_plan");seq=slot.sequence;end=slot.end_us;}
        last_sequence_=seq;last_end_=end;plan_=p;pending_.clear();received_.clear();complete_=false;return true;
    }
    bool predict(const ExposureKnot& k){if(!valid_||plan_.slots.empty()||complete_||!safe(k))return fail("invalid_continuous_prediction");
        const auto& previous=pending_.empty()?state_.knots.back():pending_.back();
        // Pending bound is the capture-window fence (pair plans), not sliding knot retention.
        if(pending_.size()==4||k.stream!=gyro_stream_||k.calibration_revision!=revision_||k.sequence<=previous.sequence||k.acquisition_us<=previous.acquisition_us||
           k.acquisition_us-previous.acquisition_us>40000||k.acquisition_us>plan_.slots.back().end_us||k.mount.position_m!=previous.mount.position_m||k.mount.x!=previous.mount.x||k.mount.y!=previous.mount.y)return fail("unknown_continuous_gyro_history");
        pending_.push_back(k);return flush();
    }
    bool update(const TrajectoryRecord& r,uint64_t host){if(!valid_)return false;
        Record candidate;candidate.epoch=1;candidate.packet=r.packet;candidate.evidence=r.evidence;candidate.exogenous_missing_qualified=r.exogenous_missing_qualified;candidate.guard_rejected=r.guard_rejected;
        const auto identical=[&](const TrajectoryRecord& prior){Record other;other.epoch=1;other.packet=prior.packet;other.evidence=prior.evidence;other.exogenous_missing_qualified=prior.exogenous_missing_qualified;other.guard_rejected=prior.guard_rejected;return sameRecord(candidate,other);};
        if(!host||host<last_host_||r.packet.arrival_us>host||r.packet.arrival_us<r.packet.end_us)return fail("continuous_receipt_clock_invalid");
        last_host_=host;
        for(const auto& previous:committed_)if(previous.packet.sequence==r.packet.sequence&&previous.packet.stream==r.packet.stream)return identical(previous)||fail("continuous_duplicate_conflict");
        for(const auto& previous:received_)if(previous.packet.sequence==r.packet.sequence)return identical(previous)||fail("continuous_duplicate_conflict");
        if(complete_||r.packet.stream!=plan_.stream||r.packet.calibration_revision!=revision_)return fail("continuous_capture_identity_invalid");
        const auto slot=std::find_if(plan_.slots.begin(),plan_.slots.end(),[&](const auto& s){return s.sequence==r.packet.sequence&&s.start_us==r.packet.start_us&&s.end_us==r.packet.end_us;});
        if(slot==plan_.slots.end())return fail("continuous_capture_identity_invalid");
        if(r.evidence==Evidence::RawRetained){if(!r.packet.interval_qualified||!r.packet.independent_camera_noise||!positiveNoise(r.packet.camera_noise))return fail("continuous_raw_noise_unqualified");
            for(double v:r.packet.mean_rate)if(!std::isfinite(v))return fail("continuous_raw_nonfinite");}
        else if(r.evidence!=Evidence::ExogenousMissing||!r.exogenous_missing_qualified||r.guard_rejected)return fail("continuous_missingness_unqualified");
        received_.push_back(r);return flush();
    }
    SharedTrajectoryPosterior posterior(uint64_t host)const{
        SharedTrajectoryPosterior out;out.reason=reason_;
        if(!valid_)return out;
        if(!complete_){out.reason="incomplete_capture_schedule";return out;}
        const auto newest=state_.knots.back().acquisition_us;
        if(host<newest||host<last_host_||!last_raw_||host-last_raw_>50000||host-newest>50000){out.reason="raw_evidence_stale_or_missing";return out;}
        out.scenario_ids=scenario_ids_;out.scenario_probability.resize(scenario_ids_.size());out.last_raw_us=last_raw_;const size_t last=stride*(state_.knots.size()-1),bias=stride*state_.knots.size();
        const std::array<size_t,13> map{last,last+1,last+2,last+3,bias,bias+1,last+4,last+5,last+6,last+7,last+8,last+9,last+10};
        for(const auto& c:state_.components){SharedTrajectoryPart part;part.weight=std::exp(c.log_weight);
            for(size_t i=0;i<13;++i){part.mean[i]=c.mean[map[i]];for(size_t j=0;j<13;++j)part.covariance[i][j]=c.covariance[map[i]][map[j]];}
            part.mean[13]=c.gain[0];part.mean[14]=c.gain[1];for(size_t i=0;i<15;++i)out.mean[i]+=part.weight*part.mean[i];
            out.scenario_probability[node_scenario_[c.node]]+=part.weight;out.parts.push_back(part);}
        for(const auto& part:out.parts)for(size_t i=0;i<15;++i)for(size_t j=0;j<15;++j)out.covariance[i][j]+=part.weight*(part.covariance[i][j]+(part.mean[i]-out.mean[i])*(part.mean[j]-out.mean[j]));
        if(!detail::covariancePsd(out.covariance,15)){out={};out.reason="invalid_continuous_summary_covariance";return out;}
        for(double v:out.mean)if(!std::isfinite(v)){out={};out.reason="invalid_continuous_summary_mean";return out;}
        out.computed=true;out.conditional_components=out.parts.size();out.reason="test_only_correlated_continuous_input_gaussian_sum";return out;
    }
    const Audit& audit()const{return state_;}
    // Prefix batch re-linearization (Phase-L'' research): IEKS/Gauss–Newton
    // style refinement on the frozen chronological knot grid (Bell 1994;
    // Särkkä & Svensson LM-IEKS). After the forward filter, re-linearize every
    // committed raw packet still supported on the retained grid in physical
    // coordinates. `mean_only` holds the forward covariance fixed (GN mean
    // step); otherwise each factor also updates P (IEKF-on-grid). LM damping
    // via inflated R plus backtracking. Mixture weights unchanged.
    bool refinePrefixBatch(unsigned,double=1e-2,bool=true){
        // Old likelihoods cannot be re-applied to their own posterior.
        // Retired historical fault labels cannot be recovered from recent&1.
        return fail("retired_prefix_refine_requires_original_prior_and_fault_history");
    }
    // IPLS/IPLF-style prefix refine (García-Fernández / Svensson / Särkkä): for
    // each committed raw factor, iterate linearization of h(·) about the current
    // posterior mean, then re-apply the Kalman update to that factor's prior
    // (state before the local step). FD Jacobian stands in for cubature SLR at
    // prefix joint dimension (~200), where full-rank cubature is intractable.
    // `height_local` accepts only height/roll/pitch (+ image-bias) mean steps.
    // Default holds forward P fixed (mean-only). Not scored unless dual-seed clears.
    bool refinePrefixIpls(unsigned,unsigned=2,bool=false,bool=false,double=0,double=1){
        // FD re-updating is not posterior statistical linear regression.
        return fail("retired_ipls_requires_original_prior_and_fault_history");
    }
    static bool frozenImage(const Gaussian& c,const std::vector<double>& mean,const FlowExposure& packet,const std::vector<ExposureKnot>& knots,Pair& result){return imageAt(c,mean,packet,knots,result);}
    void observeUpdates(UpdateObserver observer){update_observer_=std::move(observer);}
    const PredictionFailure& predictionFailure()const{return prediction_failure_;}
};
} // namespace test_local::relative_navigation::conditional_likelihood
