#pragma once
#include "relative_navigation_innovation_bridge.hpp"
#include "relative_navigation_full_history_pg.hpp"
#include "relative_navigation_original_innovation_schedule.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
struct InnovationBridgeMoveAudit {
    size_t proposals{},accepted{},outside_domain{},likelihood_calls{},begin_frame{},end_frame{},begin_coordinate{};
    InnovationBridgeAuxiliary before_coefficients{},proposed_coefficients{};
    double old_log_likelihood{},proposed_log_likelihood{},log_acceptance{},proposed_squared_jump{},accepted_squared_jump{};
};
// TEST ONLY. One uniformly selected sliding block, independent of observations
// and labels. Conditional-prior reversibility cancels the ORIGINAL normal
// density, not the nonlinear likelihood. Failure leaves every output/RNG intact.
template<class Evaluate>
bool innovationBridgeMove(const OriginalInnovationSchedule& schedule,const std::vector<double>& input,
        double log_likelihood,shared_coverage::Random& random,Evaluate evaluate,
        std::vector<double>& result,InnovationBridgeMoveAudit& audit,size_t fixed_begin=0){
    if(!schedule.valid()||schedule.frames()<4||input.size()!=schedule.dimension()||!std::isfinite(log_likelihood))return false;
    const auto& blocks=schedule.blocks();
    if(blocks.size()!=schedule.frames()+1)return false;
    if(fixed_begin>schedule.frames()-3)return false;
    for(size_t f=1;f<blocks.size();++f)
        if(blocks[f].frame!=f||blocks[f].end-blocks[f].begin!=2||blocks[f].begin!=blocks[f-1].end)return false;
    for(double x:input)if(!std::isfinite(x))return false;
    auto rng=random;InnovationBridgeMoveAudit out;out.proposals=1;
    // OriginalInnovationSchedule rejects unequal cadence and constructs the
    // same original process basis at every frame. Initial coordinates excluded.
    out.begin_frame=fixed_begin?fixed_begin:1+size_t(blockOpenUniform(rng)*double(schedule.frames()-3));
    out.end_frame=out.begin_frame+3;out.begin_coordinate=blocks[out.begin_frame].begin;
    InnovationBridgeBlock old{},proposal{};
    for(size_t j=0;j<8;++j)old[j]=input.at(out.begin_coordinate+j);
    out.before_coefficients=innovationBridgeCoordinates(old);
    for(double& x:out.proposed_coefficients)x=rng.normal();
    if(!proposeInnovationBridge(old,out.proposed_coefficients,proposal))return false;
    auto candidate=input;
    for(size_t j=0;j<8;++j){candidate[out.begin_coordinate+j]=proposal[j];out.proposed_squared_jump+=(proposal[j]-old[j])*(proposal[j]-old[j]);}
    if(!std::isfinite(out.proposed_squared_jump))return false;
    out.old_log_likelihood=log_likelihood;double proposed=0;
    const auto status=evaluate(out.begin_frame,candidate,proposed);out.likelihood_calls=1;
    // Consume one acceptance uniform even on a zero-domain rejection, without
    // retrying the block or auxiliaries. Invalid numerical results roll back.
    if(status==BlockPointStatus::Invalid)return false;
    if(status==BlockPointStatus::OutsideDomain){out.outside_domain=1;out.proposed_log_likelihood=-INFINITY;out.log_acceptance=-INFINITY;}
    else if(status==BlockPointStatus::Valid&&std::isfinite(proposed)){
        out.proposed_log_likelihood=proposed;out.log_acceptance=std::min(0.,proposed-log_likelihood);
    }else return false;
    const bool accept=std::log(blockOpenUniform(rng))<out.log_acceptance;
    if(accept){out.accepted=1;out.accepted_squared_jump=out.proposed_squared_jump;result=std::move(candidate);}
    else result=input;
    random=rng;audit=out;return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood
