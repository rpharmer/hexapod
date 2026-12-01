#pragma once
#include "native_vertical_set.hpp"

namespace practical_native {
struct NativeVerticalSeed {
    Evidence evidence{};
    uint64_t profile_revision{},source_epoch{},time_us{};
    hexapod_bridge::timing::Id clock_domain{};
    NativeEnclosure height_m{},vertical_speed_mps{};
};
struct NativeVerticalSettings {
    Descriptor descriptor{};NativeVerticalSeed initial{};Evidence provider_evidence{};
    Hash geometry_sha256{},temporal_sha256{},inertial_sha256{};
    bool reuse_unchanged_prefix{true}; // false is the test-local full-replay oracle
};
enum class VerticalStatus:uint8_t {Ready,NoProfile,InitialUnavailable,MissingAcceleration,RangeStale,FastStale,
    Inconsistent,ReplayLimit,ClockReversed,SourceFault,TooLate,InvalidInput,GeometryDomain};
struct NativeVerticalView {
    std::array<NativeEnclosure,2> state{}; // height, vertical speed; joint set retained internally
    uint64_t time_us{},epoch{},latest_raw_us{},latest_attitude_us{},latest_range_us{},revision{};
    size_t replay_boundaries{},retained_accelerations{},retained_heights{};
    size_t reused_boundaries{};
    VerticalStatus status{VerticalStatus::NoProfile};bool available{},feasible{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
// Bounded replay of already certified physical enclosures. Analysis boundaries
// are NOT synthetic acquisition timestamps. A height proof over [lo,hi] can
// constrain h(hi); it does not assert the sonar acquired its value exactly at hi.
class NativeVerticalProvider {
    using I=NativeEnclosure;
    struct Checkpoint {uint64_t time{};NativeVerticalSet set{};I acceleration_from_previous{};std::array<I,2> bounds{};};
    static constexpr size_t kCapacity=32,kBoundaries=64;
public:
    static constexpr uint64_t kLagUs=200000,kStepUs=10000;
    explicit NativeVerticalProvider(NativeVerticalSettings settings):settings_(settings){
        using namespace geometry_detail;const auto& d=settings.descriptor;const auto& s=settings.initial;
        if(!assessNativeOutput(d,NativeOutput::VerticalState).prerequisites_supported||!physical_detail::supported(settings.provider_evidence)||
           !nonzero(settings.geometry_sha256)||!nonzero(settings.temporal_sha256)||!nonzero(settings.inertial_sha256))return;
        terminal_=VerticalStatus::InitialUnavailable;
        if(!physical_detail::supported(s.evidence)||!physical_detail::modelIdentity(d,s.profile_revision,s.source_epoch,s.clock_domain)||
           !s.time_us||!valid(s.height_m)||!valid(s.vertical_speed_mps)||s.height_m.lower<=0)return;
        base_=NativeVerticalSet(s.height_m,s.vertical_speed_mps);base_time_=s.time_us;
        if(base_.available())terminal_=VerticalStatus::Ready;
    }
    VerticalStatus addHeight(const NativeHeightObservation& observation,uint64_t admitted_us){
        if(terminal_!=VerticalStatus::Ready)return terminal_;
        if(!admitClock(admitted_us))return terminal_;
        const auto& d=settings_.descriptor;
        if(!observation.available||observation.epoch!=d.source_epoch||!geometry_detail::valid(observation.height_m)||
           observation.geometry_sha256!=settings_.geometry_sha256||observation.temporal_sha256!=settings_.temporal_sha256||
           !nativeStamp(d,observation.evidence[0],0,d.source_epoch,admitted_us)||!nativeStamp(d,observation.evidence[1],2,d.source_epoch,admitted_us)||
           observation.earliest_us!=observation.evidence[0].earliest_end_us||observation.latest_us!=observation.evidence[0].latest_end_us||
           !observation.evaluated_us||observation.evaluated_us>admitted_us||admitted_us-observation.earliest_us>150000)
            return fail(VerticalStatus::InvalidInput);
        for(size_t i=0;i<height_count_;++i)if(heights_[i].evidence[0].sequence==observation.evidence[0].sequence){
            if(!sameTiming(heights_[i].evidence[0],observation.evidence[0]))return fail(VerticalStatus::SourceFault);
            // The owning raw history chooses canonical context. Replace this
            // proof; do not retain an arrival-dependent set of intermediate
            // contexts as extra independent measurements.
            const auto& old=heights_[i];bool same=old.height_m.lower==observation.height_m.lower&&old.height_m.upper==observation.height_m.upper;
            for(size_t k=0;k<2;++k)same=same&&sameTiming(old.evidence[k],observation.evidence[k]);
            if(!same)dirty(observation.latest_us);
            heights_[i]=observation;completed_us_=0;return VerticalStatus::Ready;
        }
        if(observation.latest_us<=base_time_)return VerticalStatus::TooLate;
        if(height_count_==kCapacity)return fail(VerticalStatus::ReplayLimit);
        heights_[height_count_++]=observation;dirty(observation.latest_us);latest_range_=std::max(latest_range_,observation.earliest_us);return VerticalStatus::Ready;
    }
    VerticalStatus addAcceleration(const NativeAccelerationObservation& observation,uint64_t admitted_us,EvidenceUse use=EvidenceUse::CurrentObservation){
        if(terminal_!=VerticalStatus::Ready)return terminal_;
        if(!admitClock(admitted_us))return terminal_;
        const auto& d=settings_.descriptor;
        if(!observation.available||observation.epoch!=d.source_epoch||!observation.earliest_us||observation.latest_us<=observation.earliest_us||
           observation.latest_us>admitted_us||observation.latest_us-observation.earliest_us>50000||
           !observation.evaluated_us||observation.evaluated_us>admitted_us||
           observation.inertial_sha256!=settings_.inertial_sha256||observation.geometry_sha256!=settings_.geometry_sha256||observation.temporal_sha256!=settings_.temporal_sha256||
           !nativeStamp(d,observation.evidence[0],1,d.source_epoch,admitted_us)||!nativeStamp(d,observation.evidence[1],2,d.source_epoch,admitted_us)||
           !physical_detail::freshSupport(HistorySample{observation.evidence[0]},observation.earliest_us,observation.latest_us,admitted_us,use)||
           !physical_detail::freshSupport(HistorySample{observation.evidence[1]},observation.earliest_us,observation.latest_us,admitted_us,use))
            return fail(VerticalStatus::InvalidInput);
        for(auto x:observation.acceleration_local_mps2)if(!geometry_detail::valid(x))return fail(VerticalStatus::InvalidInput);
        for(size_t i=0;i<acceleration_count_;++i){const auto& old=accelerations_[i];
            if(old.earliest_us==observation.earliest_us&&observation.latest_us>old.latest_us&&
               observation.latest_us-observation.earliest_us<=kStepUs&&use==EvidenceUse::CurrentObservation){
                // Extend the current fixed-grid tail with one certified proof
                // over its WHOLE new interval. Do not accumulate a new record
                // per asynchronous arrival or intersect arrival-dependent tails.
                accelerations_[i]=observation;dirty(observation.earliest_us);return VerticalStatus::Ready;
            }
            if(old.earliest_us==observation.earliest_us&&old.latest_us==observation.latest_us){
                if(old.evidence[0].sequence!=observation.evidence[0].sequence||old.evidence[1].sequence!=observation.evidence[1].sequence){
                    // Canonical support revision REPLACES this analysis-span
                    // proof. It is not another independent acceleration input.
                    accelerations_[i]=observation;dirty(observation.earliest_us);return VerticalStatus::Ready;
                }
                bool equal=sameTiming(old.evidence[0],observation.evidence[0])&&sameTiming(old.evidence[1],observation.evidence[1]);
                for(size_t k=0;k<3;++k)equal=equal&&old.acceleration_local_mps2[k].lower==observation.acceleration_local_mps2[k].lower&&old.acceleration_local_mps2[k].upper==observation.acceleration_local_mps2[k].upper;
                return equal?VerticalStatus::Ready:fail(VerticalStatus::SourceFault);
            }
        }
        // Retrospective context may only revise an already admitted span. Its
        // source records must come from the owner's validated retained history;
        // this is not a fresh source sample or an extension of current ages.
        if(use!=EvidenceUse::CurrentObservation)return fail(VerticalStatus::InvalidInput);
        if(observation.latest_us<=base_time_)return VerticalStatus::TooLate;
        if(acceleration_count_==kCapacity)return fail(VerticalStatus::ReplayLimit);
        accelerations_[acceleration_count_++]=observation;dirty(observation.earliest_us);
        return VerticalStatus::Ready;
    }
    void sourceFault(){fail(VerticalStatus::SourceFault);}
    size_t accelerationCount()const{return acceleration_count_;}
    uint64_t replayStart()const{return base_time_;}
    std::optional<std::array<uint64_t,2>> accelerationSpan(size_t i)const{
        if(i>=acceleration_count_)return {};
        return std::array<uint64_t,2>{accelerations_[i].earliest_us,accelerations_[i].latest_us};
    }
    NativeVerticalView advance(uint64_t now){
        NativeVerticalView out;out.epoch=settings_.descriptor.source_epoch;out.time_us=now;out.latest_range_us=latest_range_;out.latest_raw_us=latest_raw_;out.latest_attitude_us=latest_attitude_;
        out.revision=++revision_;out.retained_accelerations=acceleration_count_;out.retained_heights=height_count_;
        const auto reject=[&](VerticalStatus status){out.status=status;return out;};
        if(terminal_!=VerticalStatus::Ready)return reject(terminal_);
        const bool can_reuse=settings_.reuse_unchanged_prefix&&cache_ready_;
        const auto old_checkpoints=checkpoints_;const size_t old_count=checkpoint_count_;
        completed_us_=0;checkpoint_count_=0;usable_=false;cache_ready_=false;
        if(!now||now<last_advance_||now<base_time_||now<last_admission_)return reject(fail(VerticalStatus::ClockReversed));
        last_advance_=now;std::array<uint64_t,kBoundaries> times{};size_t count=0;
        const auto insert=[&](uint64_t time){if(time<=base_time_||time>now)return true;
            for(size_t k=0;k<count;++k)if(times[k]==time)return true;
            if(count==times.size())return false;
            times[count++]=time;return true;};
        // A huge clock jump never starts an unbounded catch-up loop.
        if(now-base_time_>kStepUs*kBoundaries)return reject(VerticalStatus::ReplayLimit);
        for(uint64_t at=base_time_;at<now;){at+=std::min(kStepUs,now-at);if(!insert(at))return reject(VerticalStatus::ReplayLimit);}
        for(size_t k=0;k<height_count_;++k)if(!insert(heights_[k].latest_us))return reject(VerticalStatus::ReplayLimit);
        for(size_t k=0;k<acceleration_count_;++k)if(!insert(accelerations_[k].earliest_us)||!insert(accelerations_[k].latest_us))return reject(VerticalStatus::ReplayLimit);
        std::sort(times.begin(),times.begin()+count);
        checkpoint_count_=1;checkpoints_[0]={base_time_,base_,{},base_.bounds()};auto state=base_;uint64_t previous=base_time_;
        for(size_t k=0;k<count;++k){const auto time=times[k];std::optional<I> acceleration;
            bool reused=false;
            if(can_reuse&&time<dirty_from_)for(size_t old=1;old<old_count;++old){
                if(old_checkpoints[old].time==time&&old_checkpoints[old-1].time==previous){
                    state=old_checkpoints[old].set;checkpoints_[checkpoint_count_++]=old_checkpoints[old];previous=time;
                    ++out.reused_boundaries;reused=true;break;}}
            if(reused)continue;
            uint64_t raw_support=UINT64_MAX,attitude_support=UINT64_MAX;
            for(size_t a=0;a<acceleration_count_;++a){const auto& input=accelerations_[a];
                if(input.earliest_us<=previous&&input.latest_us>=time){const auto x=input.acceleration_local_mps2[2];
                    acceleration=acceleration?I{std::max(acceleration->lower,x.lower),std::min(acceleration->upper,x.upper)}:x;
                    raw_support=std::min(raw_support,input.evidence[0].earliest_end_us);attitude_support=std::min(attitude_support,input.evidence[1].earliest_end_us);}}
            if(!acceleration)return reject(VerticalStatus::MissingAcceleration);
            if(!geometry_detail::valid(*acceleration))return reject(fail(VerticalStatus::Inconsistent));
            if(!state.predict(time-previous,*acceleration))return reject(fail(VerticalStatus::Inconsistent));
            for(size_t h=0;h<height_count_;++h)if(heights_[h].latest_us==time){
                if(!state.constrainHeight(heights_[h].height_m))return reject(fail(VerticalStatus::Inconsistent));
                // An additional valid constraint, NOT independent information:
                // v(t2)=(h(t2)-h(t1))/T + integral((s-t1)*a(s),ds)/T.
                // Each H is proven over its full acquisition interval and thus
                // at its end boundary. Integrate the positive time weight over
                // each certified segment instead of using one worst-case A
                // for the whole interval. No independence/constant-a premise.
                for(size_t older=0;older<height_count_;++older){const auto& first=heights_[older];
                    if(first.latest_us<base_time_||first.latest_us>=time)continue;
                    const double seconds=double(time-first.latest_us)/1000000.;
                    const I duration{geometry_detail::down(seconds),geometry_detail::up(seconds)};
                    I weighted_acceleration{};
                    const auto accumulate=[&](uint64_t start,uint64_t end,I a){
                        start=std::max(start,first.latest_us);if(end<=start)return;
                        const double l=double(start-first.latest_us)/1000000.,u=double(end-first.latest_us)/1000000.;
                        const I lower{geometry_detail::down(l),geometry_detail::up(l)},upper{geometry_detail::down(u),geometry_detail::up(u)};
                        weighted_acceleration=weighted_acceleration+(upper*upper-lower*lower)/(I{2,2}*duration)*a;
                    };
                    for(size_t cp=1;cp<checkpoint_count_;++cp)accumulate(checkpoints_[cp-1].time,checkpoints_[cp].time,checkpoints_[cp].acceleration_from_previous);
                    accumulate(previous,time,*acceleration);
                    const auto speed=(heights_[h].height_m-first.height_m)/duration+weighted_acceleration;
                    if(!state.constrainSpeed(speed))return reject(fail(VerticalStatus::Inconsistent));
                }
            }
            checkpoints_[checkpoint_count_++]={time,state,*acceleration,state.bounds()};previous=time;
            if(time==now){latest_raw_=raw_support;latest_attitude_=attitude_support;out.latest_raw_us=raw_support;out.latest_attitude_us=attitude_support;}
        }
        out.state=checkpoints_[checkpoint_count_-1].bounds;out.feasible=true;out.replay_boundaries=count;
        dirty_from_=UINT64_MAX;
        if(now>kLagUs){size_t retire=0;while(retire+1<checkpoint_count_&&checkpoints_[retire+1].time<=now-kLagUs)++retire;
            if(retire){base_time_=checkpoints_[retire].time;base_=checkpoints_[retire].set;
                size_t keep=0;for(size_t k=0;k<height_count_;++k)if(heights_[k].latest_us>base_time_)heights_[keep++]=heights_[k];
                // Retired height pairs must not survive only in cached future
                // states: preserve exact equivalence with full replay.
                if(keep!=height_count_)dirty_from_=base_time_;
                height_count_=keep;
                keep=0;for(size_t k=0;k<acceleration_count_;++k)if(accelerations_[k].latest_us>base_time_)accelerations_[keep++]=accelerations_[k];acceleration_count_=keep;}}
        completed_us_=now;
        if(!geometry_detail::valid(out.state[0])||!geometry_detail::valid(out.state[1])||out.state[0].lower<=0)return reject(VerticalStatus::GeometryDomain);
        if(!latest_raw_||!latest_attitude_||now-latest_raw_>50000||now-latest_attitude_>50000)return reject(VerticalStatus::FastStale);
        if(!latest_range_||now-latest_range_>150000)return reject(VerticalStatus::RangeStale);
        out.available=true;usable_=cache_ready_=true;out.status=VerticalStatus::Ready;return out;
    }
    NativeVerticalMotion exposure(uint64_t start,uint64_t end,uint64_t now)const{
        NativeVerticalMotion out;const auto& d=settings_.descriptor;
        if(terminal_!=VerticalStatus::Ready||!usable_||!start||end<start||now!=completed_us_||end>now||start<base_time_||
           !latest_raw_||!latest_attitude_||!latest_range_||now-latest_raw_>50000||now-latest_attitude_>50000||now-latest_range_>150000)return out;
        I speed{std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};
        bool covered=false;
        for(size_t k=1;k<checkpoint_count_;++k){const auto& a=checkpoints_[k-1];const auto& b=checkpoints_[k];
            if(b.time<start||a.time>end)continue;
            const double duration=double(b.time-a.time)/1000000.;
            const auto range=a.bounds[1]+I{0,geometry_detail::up(duration)}*b.acceleration_from_previous;
            speed.lower=std::min(speed.lower,range.lower);speed.upper=std::max(speed.upper,range.upper);covered=true;}
        if(!covered||!geometry_detail::valid(speed))return out;
        out.evidence=settings_.provider_evidence;out.profile_revision=d.profile_revision;out.source_epoch=d.source_epoch;out.clock_domain=d.clock_domain;
        out.earliest_start_us=start;out.latest_end_us=end;out.local_vertical_velocity_mps=speed;return out;
    }
    NativeExposureHeight exposureHeight(uint64_t start,uint64_t end,uint64_t now)const{
        NativeExposureHeight out;const auto velocity=exposure(start,end,now);
        if(!physical_detail::supported(velocity.evidence))return out;
        I height{std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};
        for(size_t k=1;k<checkpoint_count_;++k){const auto& a=checkpoints_[k-1];const auto& b=checkpoints_[k];
            if(b.time<start||a.time>end)continue;
            const auto state=a.bounds;const I dt{0,geometry_detail::up(double(b.time-a.time)/1000000.)};
            const auto range=state[0]+dt*state[1]+I{.5,.5}*dt*dt*b.acceleration_from_previous;
            height.lower=std::min(height.lower,range.lower);height.upper=std::max(height.upper,range.upper);}
        if(!geometry_detail::valid(height))return out;
        out.evidence=velocity.evidence;out.geometry_sha256=settings_.geometry_sha256;out.profile_revision=velocity.profile_revision;
        out.source_epoch=velocity.source_epoch;out.clock_domain=velocity.clock_domain;out.earliest_start_us=start;out.latest_end_us=end;out.body_height_m=height;return out;
    }
private:
    void dirty(uint64_t time){dirty_from_=std::min(dirty_from_,time);completed_us_=0;}
    VerticalStatus fail(VerticalStatus status){terminal_=status;completed_us_=0;usable_=cache_ready_=false;return status;}
    bool admitClock(uint64_t time){if(!time||time<last_admission_){fail(VerticalStatus::ClockReversed);return false;}last_admission_=time;return true;}
    const NativeVerticalSettings settings_;
    NativeVerticalSet base_{};uint64_t base_time_{},last_admission_{},last_advance_{},completed_us_{},revision_{};
    uint64_t latest_range_{},latest_raw_{},latest_attitude_{};
    VerticalStatus terminal_{VerticalStatus::NoProfile};
    bool usable_{},cache_ready_{};uint64_t dirty_from_{};
    std::array<NativeHeightObservation,kCapacity> heights_{};size_t height_count_{};
    std::array<NativeAccelerationObservation,kCapacity> accelerations_{};size_t acceleration_count_{};
    std::array<Checkpoint,kBoundaries+1> checkpoints_{};size_t checkpoint_count_{};
};
} // namespace practical_native
