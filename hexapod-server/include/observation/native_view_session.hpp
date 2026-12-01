#pragma once
#include "native_history_views.hpp"
#include "native_history_worker.hpp"

namespace practical_native::async {
struct Delivery {
    DecodedNativeHistory decoded{};
    std::array<server_shadow::Submission,5> submissions{};
    size_t submitted{};
    uint8_t repeated_mask{};
    bool source_fenced{};
};
// Explicitly owned, observation-only software session. This is NOT registered
// with RobotRuntime or a source factory and accepts no actuator/control hook.
// A new epoch requires a new session. One producer owns observe()/lifetime.
class NativeViewSession {
public:
    explicit NativeViewSession(Model model,server_shadow::WorkerSettings settings={})
        :descriptor_(model.descriptor),worker_(std::make_unique<Processor>(model,settings.clock),settings){}
    Delivery observe(const hexapod_bridge::sonar::View& range,const hexapod_bridge::body_imu::View& imu,
        const hexapod_bridge::flow::View& flow,const std::array<hexapod_bridge::timing::Evidence,4>& timing,
        uint64_t epoch,uint64_t original_host_us) {
        Delivery out;out.decoded=decodeNativeHistoryViews(descriptor_,range,imu,flow,timing);
        if(fenced_.load(std::memory_order_acquire)){out.source_fenced=true;return out;}
        const auto send=[&](const Input& input){const auto status=worker_.submit(input,original_host_us);out.submissions[out.submitted++]=status;return status;};
        bool fault=epoch!=descriptor_.source_epoch||out.decoded.source_fault_mask;
        for(auto error:out.decoded.errors)fault=fault||error==DecodeError::SyntheticProvenance||error==DecodeError::TimingIdentity||error==DecodeError::InvalidPayload;
        for(size_t r=0;r<4;++r)if((out.decoded.present_mask&(1<<r))&&seen_[r]&&
            out.decoded.samples[r].timing.sequence==last_submitted_[r].timing.sequence&&
            !sameSample(out.decoded.samples[r],last_submitted_[r]))fault=true;
        if(fault){
            // Fence synchronously; a fault must not wait behind work while a
            // previous successful result remains visible. requestStop does not
            // wait for processing/join or run a cancellation callback here.
            fenced_.store(true,std::memory_order_release);worker_.requestStop();out.source_fenced=true;return out;
        }
        for(size_t r=0;r<4;++r)if(out.decoded.present_mask&(1<<r)){
            const auto& value=out.decoded.samples[r];
            if(seen_[r]&&sameSample(value,last_submitted_[r])){out.repeated_mask|=uint8_t(1<<r);continue;}
            const auto status=send({value,epoch,Kind::Evidence});
            if(status==server_shadow::Submission::Accepted||status==server_shadow::Submission::RetainedUnderPressure){seen_[r]=true;last_submitted_[r]=value;}
            // Generic worker explicitly retains one overflow input. A further
            // unretainable input fences the session; nothing is silently shed.
        }
        if(!out.submitted)send({{},epoch,Kind::Tick});
        return out;
    }
    View snapshot(){
        View out;
        if(fenced_.load(std::memory_order_acquire)){out.reason=server_shadow::WorkerReason::SourceFault;return out;}
        out=async::snapshot(worker_);
        if(fenced_.load(std::memory_order_acquire)){out={};out.reason=server_shadow::WorkerReason::SourceFault;}
        return out;
    }
    Worker::Statistics statistics()const{return worker_.statistics();}
    void requestStop(){worker_.requestStop();}
    void join(){worker_.join();}
private:
    const Descriptor descriptor_;Worker worker_;
    std::atomic<bool> fenced_{};
    std::array<HistorySample,4> last_submitted_{};std::array<bool,4> seen_{};
};
} // namespace practical_native::async
