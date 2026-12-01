// Unwired transport-contract tests. No estimator/source/control registration.
#include "support/native_set_observation_fixture.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

namespace n=hexapod::native_set_observation;
namespace {
unsigned checks{};void check(bool x,const char* why){++checks;if(!x)throw std::runtime_error(why);}
using native_set_test::fixture;
}
int main(){try{
    auto base=fixture();check(n::validAt(base,1000000),"valid separate-time observation rejected");
    static_assert(n::Snapshot::observed_only&&!n::Snapshot::native_qualified&&!n::Snapshot::uncertainty_qualified&&!n::Snapshot::control_authority);
    check(sizeof(n::Snapshot)<2048,"unbounded transport envelope");
    n::Snapshot disabled;disabled.sampled_us=1000000;check(n::validAt(disabled,1000000),"disabled empty source needs a fabricated model");
    check(!n::validAt(base,999999),"future snapshot accepted");
    auto changed=base;changed.context.frame=n::Frame::Unknown;check(!n::validAt(changed,1000000),"unknown frame accepted as world velocity");
    changed=base;changed.context.provenance=n::Provenance::Unknown;check(!n::validAt(changed,1000000),"unknown provenance accepted");
    changed=base;changed.context.source_epoch=0;check(!n::validAt(changed,1000000),"unknown epoch accepted");
    changed=base;changed.context.model_sha256[0]={};check(!n::validAt(changed,1000000),"missing geometry context accepted");
    changed=base;changed.context.initial_prior_sha256={};check(!n::validAt(changed,1000000),"current state without reviewed prior accepted");
    changed=base;changed.reasons[0]=n::Reason::Stale;check(!n::validAt(changed,1000000),"available payload contradicted reason");
    changed=base;changed.height.reset();check(!n::validAt(changed,1000000),"missing output labelled ready");
    check(!n::validAt(base,1050001),"old evaluation made current by fresh receipt");
    changed=base;changed.completed_us=999100;changed.evaluated_us=999200;check(!n::validAt(changed,1000000),"completion predates evaluation");
    changed=base;changed.vertical->analysis_us=1000000;check(!n::validAt(changed,1000000),"analysis state relabelled at snapshot time");
    changed=base;changed.vertical->raw_support_us=949999;check(!n::validAt(changed,1000000),"stale raw support accepted");
    changed=base;changed.vertical->height_m={.18,.17};check(!n::validAt(changed,1000000),"reversed interval accepted");
    changed=base;changed.planar->mean_velocity_mps[0].upper=std::numeric_limits<double>::infinity();check(!n::validAt(changed,1000000),"unbounded velocity accepted");
    changed=base;changed.planar->earliest_start_us++;check(!n::validAt(changed,1000000),"flow exposure relabelled");
    changed=base;changed.planar->oldest_fast_us++;check(!n::validAt(changed,1000000),"oldest evidence relabelled");
    changed=base;changed.planar->support[1].stream[0]++;check(!n::validAt(changed,1000000),"mixed source identities accepted");
    changed=base;changed.height->support[1].basis=n::timing::Basis::SyntheticExact;check(!n::validAt(changed,1000000),"acquisition uncertainty erased");
    changed=base;changed.height->support[1].earliest_end_us=890000;changed.height->support[1].latest_end_us=892000;check(!n::validAt(changed,1000000),"unrelated old attitude used for height");
    check(!n::validAt(base,1015000),"expired whole flow exposure accepted");
    changed=base;changed.planar.reset();changed.reasons[2]=n::Reason::Stale;
    check(n::validAt(changed,1015000),"flow expiry invalidated independent height/vertical outputs");
    // Old attitude is legal for the OLD range-time observation, not current
    // vertical state. Retain those different meanings explicitly.
    changed=base;changed.vertical.reset();changed.planar.reset();changed.reasons[1]=changed.reasons[2]=n::Reason::MissingInput;
    check(n::validAt(changed,1000000),"range-time height required current attitude evidence");
    changed.context.initial_prior_sha256={};changed.context.model_sha256[2]={};changed.context.model_sha256[3]={};
    changed.context.streams[1]={};changed.context.streams[3]={};
    check(n::validAt(changed,1000000),"independent height required flow/inertial model or initial velocity");
    std::cout<<"native_set_observation checks="<<checks<<" transport_bytes="<<sizeof(n::Snapshot)<<" unwired=true authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
