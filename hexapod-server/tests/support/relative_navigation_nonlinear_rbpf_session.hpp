#pragma once
#include "relative_navigation_compact_rbpf_output.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY. Persistent sampled bank, never connected to live aiding/control.
// A complete declared pending/future capture set may permit exact retirement.
// Without it keep the wider six-position separator; never guess a frontier.
template<class Posterior=SharedTrajectoryPosterior>class BasicNonlinearRbpfSession {
public:
    using PosteriorType=Posterior;
    using Clock=std::chrono::steady_clock;
    struct Frontier {bool complete{};std::vector<CapturePlan> unconsumed;};
    struct Admission {bool committed{};std::string reason;double processing_seconds{};size_t committed_windows{};};
    struct Publication {
        bool publishable{},confidence_qualified{},control_qualified{};
        std::string reason;double raw_age_seconds{NAN},processing_and_wait_seconds{},acquisition_age_seconds{NAN},summary_seconds{};
        Posterior posterior;
    };
private:
    BoundaryIdentity identity_;ExposureKnot last_knot_;
    std::vector<BoundedNonlinearNode> nodes_;
    std::shared_ptr<RbpfNodePool> pool_;
    std::vector<CaptureSlot> declared_pending_;
    bool started_{},fenced_{true},parallel_summary_{};uint64_t sequence_{},highest_host_{},last_host_{},last_raw_{};
    unsigned analytic_labels_,evidence_replicas_;bool coupled_model_streams_{},indexed_streams_{},coupled_resampling_{},path_rejuvenation_{};
    size_t committed_{};Clock::time_point admission_start_{};
public:
    explicit BasicNonlinearRbpfSession(bool parallel_summary=false,size_t node_workers=0,unsigned analytic_labels=2,bool coupled_model_streams=false,bool indexed_streams=false,bool coupled_resampling=false,bool path_rejuvenation=false,unsigned evidence_replicas=2):
        pool_(node_workers?std::make_shared<RbpfNodePool>(node_workers):nullptr),parallel_summary_(parallel_summary),analytic_labels_(analytic_labels),evidence_replicas_(evidence_replicas),coupled_model_streams_(coupled_model_streams),indexed_streams_(indexed_streams),coupled_resampling_(coupled_resampling),path_rejuvenation_(path_rejuvenation){
        if(analytic_labels!=1&&analytic_labels!=2)throw std::invalid_argument("analytic label budget");
        if(evidence_replicas_!=2&&evidence_replicas_!=8)throw std::invalid_argument("evidence replica budget");
        if(indexed_streams_&&coupled_resampling_)throw std::invalid_argument("indexed streams and coupled resampling are separate experiments");
        if(path_rejuvenation_&&(indexed_streams_||coupled_resampling_||evidence_replicas_!=2))throw std::invalid_argument("path rejuvenation is a separate experiment");
        if(evidence_replicas_!=2&&(coupled_model_streams_||indexed_streams_||coupled_resampling_))throw std::invalid_argument("evidence replicas are not a coupling experiment");}
    bool start(const std::vector<SharedInputScenario>& prior,const ExposureKnot& initial,const BoundaryIdentity& identity,uint64_t stream_seed){
        if(started_||!identity.epoch||!identity.stream||!identity.calibration_revision||identity.calibration_revision!=initial.calibration_revision)return false;
        double mass=0;size_t index=0;std::vector<BoundedNonlinearNode> next;
        for(const auto& scenario:prior)for(const auto& node:scenario.conditional_prior){++index;
            if(!(scenario.weight>0)||!(node.weight>0)||!std::isfinite(scenario.weight*node.weight))return false;
            mass+=scenario.weight*node.weight;
            for(unsigned replica=0;replica<evidence_replicas_;++replica){auto computational_prior=scenario;computational_prior.weight/=evidence_replicas_;
                BoundedNonlinearNode bank;
                // Replicas are independent evidence estimators pooled by
                // unnormalized evidence. Replica 0/1 keep the historical seeds.
                // This is not equal averaging of normalized replica posteriors.
                const uint64_t replica_mix=replica?0xd1b54a32d192ed03ULL*replica:0;
                const uint64_t seed=stream_seed^(coupled_model_streams_?0:0x9e3779b97f4a7c15ULL*index)^replica_mix;
                // Resampling base is the session stream plus replica, never the
                // model index. Process/label seeds stay model-specific unless
                // the separate common-start flag is also set.
                const uint64_t resampling_base=stream_seed^(replica?0xd1b54a32d192ed03ULL:0);
                if(!bank.start(computational_prior,node,initial,identity,seed,nullptr,true,false,false,false,true,analytic_labels_,indexed_streams_,coupled_resampling_,resampling_base,path_rejuvenation_))return false;
                next.push_back(std::move(bank));}}
        if(index!=6||std::abs(mass-1)>1e-12)return false;
        nodes_=std::move(next);identity_=identity;last_knot_=initial;started_=true;return true;
    }
    Admission admit(const CapturePlan& plan,const std::vector<ExposureKnot>& knots,const std::vector<TrajectoryRecord>& records,
                    uint64_t host,const Frontier* frontier=nullptr,std::stop_token cancellation={}){
        const auto began=Clock::now();Admission out;out.committed_windows=committed_;fenced_=true;
        const bool regressed=host<highest_host_;highest_host_=std::max(highest_host_,host);
        auto reject=[&](const char* why){out.reason=why;out.processing_seconds=std::chrono::duration<double>(Clock::now()-began).count();return out;};
        if(cancellation.stop_requested())return reject("cancelled_before_admission");
        if(!started_||regressed||plan.epoch!=identity_.epoch||plan.stream!=identity_.stream||plan.calibration_revision!=identity_.calibration_revision||
           knots.size()!=2||records.size()!=2||plan.slots.size()!=2)return reject("identity_window_or_clock_order");
        auto sameSlot=[](const CaptureSlot& a,const CaptureSlot& b){return a.sequence==b.sequence&&a.start_us==b.start_us&&a.end_us==b.end_us;};
        auto remaining=declared_pending_;
        if(!remaining.empty()){
            if(remaining.size()<2||!sameSlot(remaining[0],plan.slots[0])||!sameSlot(remaining[1],plan.slots[1]))return reject("changed_predeclared_capture");
            remaining.erase(remaining.begin(),remaining.begin()+2);
        }
        auto previous=last_knot_;uint64_t sequence=sequence_,raw=last_raw_;
        for(size_t i=0;i<2;++i){const auto& k=knots[i];const auto& r=records[i];const auto& p=r.packet;const auto& slot=plan.slots[i];
            if(k.stream!=previous.stream||k.sequence!=previous.sequence+1||k.calibration_revision!=identity_.calibration_revision||
               k.acquisition_us<=previous.acquisition_us||k.acquisition_us>host||k.acquisition_us-previous.acquisition_us>50000||
               p.sequence!=sequence+1||p.sequence!=slot.sequence||p.start_us!=slot.start_us||p.end_us!=slot.end_us||p.end_us!=k.acquisition_us||
               p.stream!=identity_.stream||p.calibration_revision!=identity_.calibration_revision||p.start_us>=p.end_us||p.end_us-p.start_us>40000||
               p.arrival_us<p.end_us||p.arrival_us>host||p.end_us>host||
               host-p.end_us>50000||!p.interval_qualified||!p.independent_camera_noise||!positiveNoise(p.camera_noise)||r.guard_rejected)
                return reject("invalid_duplicate_stale_or_undeclared_capture");
            for(double value:p.mean_rate)if(!std::isfinite(value))return reject("nonfinite_raw_capture");
            if(r.evidence==Evidence::RawRetained)raw=std::max(raw,p.end_us);
            else if(r.evidence!=Evidence::ExogenousMissing||!r.exogenous_missing_qualified)return reject("missingness_or_censoring_law_required");
            previous=k;sequence=p.sequence;
        }
        uint64_t earliest=UINT64_MAX;
        std::vector<CaptureSlot> next_declared;
        if(frontier){
            if(!frontier->complete||frontier->unconsumed.empty()||frontier->unconsumed.size()>4)return reject("incomplete_or_unbounded_frontier");
            uint64_t pending_sequence=sequence,pending_end=knots.back().acquisition_us;
            for(const auto& pending:frontier->unconsumed){
                if(pending.epoch!=identity_.epoch||pending.stream!=identity_.stream||pending.calibration_revision!=identity_.calibration_revision||
                   pending.slots.empty()||pending.slots.size()>4)return reject("frontier_identity_or_bound");
                for(const auto& slot:pending.slots){
                    if(slot.sequence!=pending_sequence+1||!slot.start_us||slot.start_us>=slot.end_us||slot.end_us<=pending_end)
                        return reject("frontier_capture_order");
                    earliest=std::min(earliest,slot.start_us);pending_sequence=slot.sequence;pending_end=slot.end_us;}
                next_declared.insert(next_declared.end(),pending.slots.begin(),pending.slots.end());
            }
            if(next_declared.size()<remaining.size()||!std::equal(remaining.begin(),remaining.end(),next_declared.begin(),sameSlot))
                return reject("forgotten_or_changed_pending_declaration");
            if(earliest>knots.back().acquisition_us)return reject("frontier_not_yet_represented");
        }
        bool ok=true;std::vector<BoundedNonlinearNode> next;
        if(pool_){next.resize(nodes_.size());
            ok=pool_->run(next.size(),[&](size_t index){auto& scratch=next[index];
                scratch=nodes_[index]; // Owned copy overlaps independent worker work; no shared mutation.
                bool valid=scratch.windowInOwnedScratch(knots,records,host);
                if(valid&&frontier)valid=scratch.retireDeclaredFrontier(earliest);
                return valid;},cancellation);
        }else{
        std::vector<std::future<std::pair<bool,BoundedNonlinearNode>>> jobs;
        for(const auto& node:nodes_)jobs.push_back(std::async(std::launch::async,[&,scratch=node]() mutable {
            bool ok=scratch.windowInOwnedScratch(knots,records,host);
            if(ok&&frontier)ok=scratch.retireDeclaredFrontier(earliest);
            return std::make_pair(ok,std::move(scratch));}));
        next.reserve(nodes_.size());
        for(auto& job:jobs){auto candidate=job.get();ok=ok&&candidate.first;next.push_back(std::move(candidate.second));}
        }
        if(cancellation.stop_requested())return reject("cancelled_no_partial_commit");
        if(!ok)return reject("numerical_or_frontier_failure_no_partial_commit");
        nodes_=std::move(next);last_knot_=knots.back();sequence_=sequence;last_host_=host;last_raw_=raw;
        declared_pending_=frontier?std::move(next_declared):std::move(remaining);
        admission_start_=began;fenced_=false;++committed_;out.committed=true;out.committed_windows=committed_;
        out.processing_seconds=std::chrono::duration<double>(Clock::now()-began).count();out.reason="test_only_bank_committed_not_authority";return out;
    }
    Publication publication()const{
        Publication out;
        if(!started_||!committed_||!last_raw_||fenced_){out.reason="no_current_committed_raw_evidence";return out;}
        out.raw_age_seconds=(last_host_-last_raw_)*1e-6;
        auto updateAge=[&]{out.processing_and_wait_seconds=std::chrono::duration<double>(Clock::now()-admission_start_).count();
            out.acquisition_age_seconds=out.raw_age_seconds+out.processing_and_wait_seconds;};
        updateAge();if(out.acquisition_age_seconds>.05){out.reason="expired_before_summary_bank_retained";return out;}
        const auto began=Clock::now();bool computed;
        if constexpr(std::is_same_v<Posterior,CompactRbpfPosterior>)computed=summarizeBoundedNonlinearNodes(nodes_,out.posterior,parallel_summary_,pool_.get());
        else computed=summarizeBoundedNonlinearNodes(nodes_,out.posterior,parallel_summary_);
        out.summary_seconds=std::chrono::duration<double>(Clock::now()-began).count();updateAge();
        out.publishable=computed&&std::isfinite(out.acquisition_age_seconds)&&out.acquisition_age_seconds<=.05;
        out.reason=out.publishable?"test_only_timely_approximate_posterior":"expired_or_invalid_summary_bank_retained";
        if(!out.publishable)out.posterior={};
        return out;
    }
    const auto& nodes()const{return nodes_;}size_t committedWindows()const{return committed_;}
    size_t nodeWorkers()const{return pool_?pool_->workers():0;}
    bool diagnosticPosterior(Posterior& out)const{
        if constexpr(std::is_same_v<Posterior,CompactRbpfPosterior>)return summarizeBoundedNonlinearNodes(nodes_,out,parallel_summary_,pool_.get());
        else return summarizeBoundedNonlinearNodes(nodes_,out,parallel_summary_);
    }
};
using NonlinearRbpfSession=BasicNonlinearRbpfSession<>;
using CompactNonlinearRbpfSession=BasicNonlinearRbpfSession<CompactRbpfPosterior>;
} // namespace test_local::relative_navigation::conditional_likelihood
