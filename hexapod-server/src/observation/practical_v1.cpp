#include "observation/practical_v1/source.hpp"
#include "observation/practical_v1/continuous_source.hpp"

namespace practical_observation_v1 {
std::shared_ptr<SyntheticBlockObservationSession> makeSyntheticBlockObservationSession(
    telemetry::BoundedPracticalSourceSettings settings,body_flow::async::Model model){
    return std::make_shared<SyntheticBlockObservationSession>(settings,model);
}
std::shared_ptr<UnqualifiedContinuousObservationSession> makeUnqualifiedContinuousObservationSession(
    UnqualifiedContinuousSettings settings,body_flow::async::Model model){
    return std::make_shared<UnqualifiedContinuousObservationSession>(settings,model);
}
} // namespace practical_observation_v1
