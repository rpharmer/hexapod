#include "support/practical_block_calibration_fixture.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include <iostream>

namespace t=practical_local::tail;
namespace b=t::block;
namespace a=practical_local::body_flow::async;
namespace {
a::Payload replay(double flow_bias,uint64_t& host){
    auto session=b::makeSession(0,2026102299ULL);
    server_shadow::WorkerClock clock{&host,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};a::Processor processor(session.model,clock);
    a::Payload last{};
    for(auto& item:session.deliveries){
        if(item.input.kind==a::Kind::FlowExposure)item.input.flow.image[0]+=flow_bias;
        host=item.host;const auto out=processor.process(item.input,host,{});
        if(!out.accepted||!out.computed)throw std::runtime_error("negative-control replay rejected input");last=out.value;
    }
    return last;
}
}
int main(){try{
    const auto mapped=t::mapExposure(t::development::fixture());const t::Density reference(mapped.law);
    const auto law=t::standardizedLaw(reference);if(!law)throw std::runtime_error("reference unavailable");
    const t::Density shape(*law);const auto calibration=b::prepared(shape);uint64_t first_time=1000000,second_time=1000000;
    const auto ordinary=replay(0,first_time),biased=replay(.2,second_time);
    const auto ordinary_view=t::describeRegions(ordinary,calibration,shape,b::context(),first_time);
    const auto biased_view=t::describeRegions(biased,calibration,shape,b::context(),second_time);
    const double followed=std::hypot(biased.mean[1]-ordinary.mean[1],biased.mean[2]-ordinary.mean[2]);
    if(!ordinary_view.available||!biased_view.available||followed<.02||biased_view.control_authority||biased_view.uncertainty_qualified)
        throw std::runtime_error("persistent-flow-bias limitation changed; inspect rather than regrade as detection");
    std::cout<<"{\"role\":\"out_of_contract_flow_bias_negative_control\",\"flow_bias_rad_s\":0.2,\"velocity_shift_mps\":"<<followed
        <<",\"bias_detected\":false,\"source_still_observable\":true,\"arbitrary_bias_qualification\":false,\"control_authority\":false}\n";return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
