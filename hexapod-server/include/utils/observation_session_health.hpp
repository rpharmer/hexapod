#pragma once
#include "utils/observation_worker.hpp"
#include <cstdint>
#include <sstream>
#include <string>

namespace server_shadow {
// Diagnostics only; deliberately contains no pose, RobotState or control hook.
enum class SessionSource { None, Synthetic, QualifiedReplay, LiveUnsupported };
enum class SessionState { Disabled, AwaitingEvidence, Running, Faulted, Stopped, Busy };
enum class SessionFault { None, WorkerFault, InputHistoryLost, JournalFull,
    ClockReversed, CheckpointUnavailable, ReplayRejected, LifecycleException };
struct SessionHealth {
    bool enabled{},computed{},confidence_qualified{},control_qualified{};
    SessionState state{SessionState::Disabled};SessionSource source{SessionSource::None};
    SessionFault fault{SessionFault::None};WorkerReason worker_reason{WorkerReason::NoEstimate};
    uint64_t manifest_id{},generation{},checkpoint_sequence{},last_event_sequence{};
    uint64_t recovery_attempts{},recoveries{},rejected_recoveries{},checkpoints{},replayed_events{};
    uint64_t journal_size{},journal_capacity{},processed{},publications{},overloads{},lost{},stale_completions{};
    uint64_t result_sequence{},source_time_us{},age_us{},max_processing_us{};
    bool history_complete{true},pending_retry{},affinity_applied{};
    // Optional lifecycle-manager diagnostics. No pose or authority.
    bool managed{};uint64_t ingress_admitted{},ingress_forwarded{},ingress_queued{},ingress_peak{},ingress_lost{},ingress_capacity{};
    uint64_t manager_phase{},manager_checkpoints{},manager_recoveries{},max_checkpoint_us{};
};
class IObservationSessionHealthSource {
public:
    virtual ~IObservationSessionHealthSource()=default;
    virtual SessionHealth snapshotHealth()=0; // Nonwaiting; Busy is unavailable.
};
inline const char* sessionStateName(SessionState s){
    switch(s){case SessionState::Disabled:return "disabled";case SessionState::AwaitingEvidence:return "awaiting_evidence";
    case SessionState::Running:return "running";case SessionState::Faulted:return "faulted";
    case SessionState::Stopped:return "stopped";case SessionState::Busy:return "busy";}return "invalid";
}
inline const char* sessionSourceName(SessionSource s){
    switch(s){case SessionSource::None:return "none";case SessionSource::Synthetic:return "synthetic";
    case SessionSource::QualifiedReplay:return "qualified_replay";case SessionSource::LiveUnsupported:return "live_unsupported";}return "invalid";
}
inline const char* sessionFaultName(SessionFault f){
    switch(f){case SessionFault::None:return "none";case SessionFault::WorkerFault:return "worker_fault";
    case SessionFault::InputHistoryLost:return "input_history_lost";case SessionFault::JournalFull:return "journal_full";
    case SessionFault::ClockReversed:return "clock_reversed";case SessionFault::CheckpointUnavailable:return "checkpoint_unavailable";
    case SessionFault::ReplayRejected:return "replay_rejected";case SessionFault::LifecycleException:return "lifecycle_exception";}return "invalid";
}
inline std::string sessionHealthJson(const SessionHealth& h){
    // Authority flags are literals, not supplied by an external health source.
    std::ostringstream o;o<<"{\"enabled\":"<<(h.enabled?"true":"false")
        <<",\"computed\":"<<(h.computed?"true":"false")<<",\"confidence_qualified\":false,\"control_qualified\":false"
        <<",\"state\":\""<<sessionStateName(h.state)<<"\",\"source\":\""<<sessionSourceName(h.source)
        <<"\",\"fault\":\""<<sessionFaultName(h.fault)<<"\",\"worker_reason\":"<<int(h.worker_reason)
        <<",\"manifest_id\":"<<h.manifest_id<<",\"generation\":"<<h.generation
        <<",\"checkpoint_sequence\":"<<h.checkpoint_sequence<<",\"last_event_sequence\":"<<h.last_event_sequence
        <<",\"recovery_attempts\":"<<h.recovery_attempts<<",\"recoveries\":"<<h.recoveries
        <<",\"rejected_recoveries\":"<<h.rejected_recoveries<<",\"checkpoints\":"<<h.checkpoints<<",\"replayed_events\":"<<h.replayed_events
        <<",\"journal_size\":"<<h.journal_size<<",\"journal_capacity\":"<<h.journal_capacity
        <<",\"history_complete\":"<<(h.history_complete?"true":"false")
        <<",\"processed\":"<<h.processed<<",\"publications\":"<<h.publications
        <<",\"overloads\":"<<h.overloads<<",\"lost\":"<<h.lost<<",\"stale_completions\":"<<h.stale_completions
        <<",\"pending_retry\":"<<(h.pending_retry?"true":"false")
        <<",\"result_sequence\":"<<h.result_sequence<<",\"source_time_us\":"<<h.source_time_us
        <<",\"age_us\":"<<h.age_us<<",\"max_processing_us\":"<<h.max_processing_us
        <<",\"affinity_applied\":"<<(h.affinity_applied?"true":"false");
    if(h.managed)o<<",\"manager\":{\"phase\":"<<h.manager_phase<<",\"ingress_admitted\":"<<h.ingress_admitted
        <<",\"ingress_forwarded\":"<<h.ingress_forwarded<<",\"ingress_queued\":"<<h.ingress_queued
        <<",\"ingress_peak\":"<<h.ingress_peak<<",\"ingress_lost\":"<<h.ingress_lost<<",\"ingress_capacity\":"<<h.ingress_capacity
        <<",\"checkpoints\":"<<h.manager_checkpoints<<",\"recoveries\":"<<h.manager_recoveries<<",\"max_checkpoint_us\":"<<h.max_checkpoint_us<<'}';
    o<<'}';return o.str();
}
} // namespace server_shadow
