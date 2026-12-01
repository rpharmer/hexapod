#pragma once
#include "practical_joint_worker.hpp"
#include "optical_flow_observation.hpp"
#include <span>

namespace practical_local::joint {

// Replay-only bridge from actual native flow packet units to a complete worker
// event. There is deliberately no physical timing-qualification switch. Native
// age bounds and sensor_ms do not identify an exposure interval on the host.
enum class TimingOrigin { Unknown, SyntheticExact };
struct ExposureTiming {
    std::array<uint8_t,16> stream{};
    uint64_t flow_sequence{},begin_us{},end_us{};
    TimingOrigin origin{TimingOrigin::Unknown};
};
struct EvidenceKey {
    std::array<uint8_t,16> stream{};
    uint64_t sequence{},acquired_us{};
    bool operator==(const EvidenceKey&) const = default;
};
// Values are range, body RPY, BODY gyro XYZ and WORLD vertical velocity at
// the segment midpoint. These are explicit synthetic/replay contexts, NOT
// decoded Yahboom sensor-frame values or commanded kinematics as measurements.
// Any uncertainty/correlation assumptions remain in the supplied WorkerModel.
struct ExposureContext {
    std::array<double,8> mean{};
    // Quaternion attitude and raw gyro are independently sampled channels.
    EvidenceKey range{},attitude{},gyro{},vertical_prior{};
    uint64_t begin_us{},end_us{},oldest_input_us{},source_epoch{},calibration_revision{};
    bool simulated{true};
};
struct JoinCalibration {
    hexapod_bridge::flow::Mount flow{};
    hexapod_bridge::sonar::Mount sonar{};
    double scale_x{1},scale_y{1};
    uint64_t revision{};
};
struct JoinResult {
    Event event{};
    bool joined{};
    const char* reason{"uninitialized"};
    bool control_authority{false},uncertainty_qualified{false};
};

// Bounded, deterministic assembly, no interpolation, device clock conversion,
// extrapolation or hidden averaging. This initial profile requires successive
// exposures not to overlap. Call on the observation worker side, not from the
// control loop. Epochs are monotonic session ordinals owned by caller.
class ExposureJoiner {
public:
    explicit ExposureJoiner(JoinCalibration calibration) : calibration_(calibration) {}
    JoinResult join(const hexapod_bridge::flow::View& flow,const ExposureTiming& timing,
                    std::span<const ExposureContext> contexts,uint64_t epoch,uint64_t now) {
        const auto reject=[](const char* reason){JoinResult r;r.reason=reason;return r;};
        if(timing.origin==TimingOrigin::Unknown)return reject("missing_exposure_timing");
        if(timing.origin!=TimingOrigin::SyntheticExact||!flow.simulated||
           flow.sample.protocol!=hexapod_bridge::flow::Protocol::IdealSim)
            return reject("physical_context_not_qualified");
        if(!calibration_.revision||!calibration_.flow.configured||!calibration_.sonar.configured||
           !hexapod_bridge::flow::valid_mount(calibration_.flow)||
           !hexapod_bridge::sonar::valid_mount(calibration_.sonar)||
           !std::isfinite(calibration_.scale_x)||!std::isfinite(calibration_.scale_y)||
           calibration_.scale_x<.25||calibration_.scale_x>4||calibration_.scale_y<.25||calibration_.scale_y>4)
            return reject("invalid_join_calibration");
        if(!flow.mount.configured||flow.mount.position_m!=calibration_.flow.position_m||
           flow.mount.x!=calibration_.flow.x||flow.mount.y!=calibration_.flow.y)
            return reject("mount_revision_mismatch");
        if(!hexapod_bridge::flow::valid(flow.sample)||flow.health!="fresh_unqualified"||
           !flow.flow_fresh||!flow.flow_age_upper_us||flow.sample.quality<20)
            return reject("flow_unavailable");
        if(!epoch||!timing.flow_sequence||timing.stream!=flow.sample.stream||
           timing.flow_sequence!=flow.sample.flow_sequence)
            return reject("flow_identity_mismatch");
        if(!timing.begin_us||timing.end_us<=timing.begin_us||timing.end_us>now||
           timing.end_us-timing.begin_us>40000||*flow.flow_age_upper_us>50000||
           *flow.flow_age_upper_us>now||now-timing.end_us>*flow.flow_age_upper_us)
            return reject("invalid_exposure_time");
        if(seen_&&(epoch<epoch_||(epoch==epoch_&&flow.sample.stream!=stream_)))
            return reject("source_session_mismatch");
        if(seen_&&epoch==epoch_&&(timing.flow_sequence<=sequence_||timing.end_us<=end_us_))
            return reject("duplicate_or_old_flow");
        if(seen_&&epoch==epoch_&&timing.begin_us<end_us_)return reject("overlapping_flow_exposures");
        if(contexts.empty()||contexts.size()>16)return reject("context_capacity");
        std::array<size_t,16> order{};
        for(size_t i=0;i<contexts.size();++i)order[i]=i;
        std::sort(order.begin(),order.begin()+contexts.size(),[&](size_t a,size_t b){
            return contexts[a].begin_us<contexts[b].begin_us;
        });
        Event event;
        auto fences=epoch==epoch_?fences_:std::array<Fence,4>{};
        event.sequence=timing.flow_sequence;event.epoch=epoch;event.exposure_end_us=timing.end_us;
        event.oldest_input_us=std::min(timing.begin_us,now-*flow.flow_age_upper_us);
        event.context_count=static_cast<uint8_t>(contexts.size());event.quality=flow.sample.quality;
        uint64_t cursor=timing.begin_us;
        const auto& base=contexts[order[0]].mean;
        for(size_t k=0;k<contexts.size();++k){
            const auto& c=contexts[order[k]];
            if(!c.simulated)return reject("physical_context_not_qualified");
            if(c.source_epoch!=epoch||c.calibration_revision!=calibration_.revision)
                return reject("context_revision_mismatch");
            if(c.begin_us!=cursor||c.end_us<=c.begin_us||c.end_us>timing.end_us)
                return reject("exposure_history_gap_or_overlap");
            if(!c.oldest_input_us||c.oldest_input_us>c.begin_us||now-c.oldest_input_us>50000)
                return reject("stale_supporting_input");
            if(!validKey(c.range,c,now)||!validKey(c.attitude,c,now)||!validKey(c.gyro,c,now)||!validKey(c.vertical_prior,c,now))
                return reject("invalid_context_identity");
            for(double x:c.mean)if(!std::isfinite(x))return reject("nonfinite_context");
            // Repeated evidence is allowed (CI does not assume independence),
            // but a repeated ID cannot change its time or measured values.
            if(!advance(fences[0],c.range,c.mean,0,1)||!advance(fences[1],c.attitude,c.mean,1,4)||
               !advance(fences[2],c.gyro,c.mean,4,7)||!advance(fences[3],c.vertical_prior,c.mean,7,8))
                return reject("mutated_or_old_context_identity");
            event.contexts[k].duration_us=static_cast<uint32_t>(c.end_us-c.begin_us);
            for(size_t i=0;i<8;++i)event.contexts[k].offset[i]=c.mean[i]-base[i];
            event.oldest_input_us=std::min(event.oldest_input_us,c.oldest_input_us);
            cursor=c.end_us;
        }
        if(cursor!=timing.end_us)return reject("exposure_history_gap_or_overlap");
        for(size_t i=0;i<8;++i)event.mean[i]=base[i];
        // Native Micolink/ideal-sim cm/s-at-1m units -> normalized rate, NOT
        // premultiplied by the independently biased onboard ToF distance.
        event.mean[FlowX]=flow.sample.raw_x/100.0;event.mean[FlowY]=flow.sample.raw_y/100.0;
        event.mean[ScaleX]=calibration_.scale_x;event.mean[ScaleY]=calibration_.scale_y;
        for(size_t i=0;i<3;++i){
            event.mean[SonarX+i]=calibration_.sonar.position_m[i];
            event.mean[CameraX+i]=calibration_.flow.position_m[i];
        }
        epoch_=epoch;sequence_=timing.flow_sequence;end_us_=timing.end_us;stream_=timing.stream;
        fences_=fences;seen_=true;
        JoinResult out;out.event=event;out.joined=true;out.reason="joined_synthetic_exposure";return out;
    }
    WorkerModel withMounts(WorkerModel model) const {
        model.sonar_axis=calibration_.sonar.beam_axis;
        model.camera_x=calibration_.flow.x;model.camera_y=calibration_.flow.y;return model;
    }
private:
    struct Fence { EvidenceKey key{};std::array<double,8> value{}; };
    static bool validKey(const EvidenceKey& key,const ExposureContext& context,uint64_t now){
        return key.sequence&&key.acquired_us&&key.acquired_us<=context.end_us&&key.acquired_us<=now&&
            context.oldest_input_us<=key.acquired_us&&
            std::any_of(key.stream.begin(),key.stream.end(),[](uint8_t b){return b!=0;});
    }
    static bool advance(Fence& fence,const EvidenceKey& key,const std::array<double,8>& value,size_t begin,size_t end){
        if(fence.key.sequence){
            if(key.stream!=fence.key.stream||key.sequence<fence.key.sequence||key.acquired_us<fence.key.acquired_us)
                return false;
            if(key.sequence==fence.key.sequence){
                if(key.acquired_us!=fence.key.acquired_us)return false;
                for(size_t i=begin;i<end;++i)if(value[i]!=fence.value[i])return false;
            }
        }
        fence.key=key;fence.value=value;return true;
    }
    JoinCalibration calibration_;
    std::array<uint8_t,16> stream_{};
    std::array<Fence,4> fences_{};
    uint64_t epoch_{},sequence_{},end_us_{};
    bool seen_{};
};
} // namespace practical_local::joint
