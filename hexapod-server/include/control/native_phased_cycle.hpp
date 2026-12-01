#pragma once

#include "native_completed_base_cache.hpp"
#include "probabilistic_control_settings.hpp"
#include <chrono>

namespace native_completed_state {
// One fixed-step simulation cycle. The wall clock is independent of the
// acquisition clock. A missing/reordered identity can never renew this lease.
struct PhasedCycle {
    using Clock=std::chrono::steady_clock;
    static constexpr uint64_t PhaseUs=2000;
    static constexpr uint64_t PeriodUs=BaseCache::MaximumAgeUs;
    static constexpr auto LockstepWatchdog=std::chrono::milliseconds(250);
    SourceIdentity source{};
    uint64_t query{},sample{};
    Clock::time_point started{};
    bool consumed{};

    bool matches(const SourceIdentity& identity,const RobotState& raw)const {
        return source.valid()&&identity==source&&raw.bus_ok&&raw.valid&&
            raw.estimation_evidence.simulated&&sample&&raw.sample_id==sample&&raw.timestamp_us.value==query;
    }
    bool wallTimely(Clock::time_point now, Timing timing)const {
        const auto budget=timing==Timing::Lockstep?LockstepWatchdog:std::chrono::microseconds(PeriodUs);
        return now>=started&&now-started<budget;
    }
    bool timely(uint64_t logical_now,Clock::time_point wall_now,Timing timing=Timing::RealtimeExact)const {
        const bool logical=timing==Timing::Pipelined?logical_now==query:
            logical_now>=query&&logical_now-query>=PhaseUs&&logical_now-query<PeriodUs;
        return query&&logical&&wallTimely(wall_now,timing);
    }
};
}
