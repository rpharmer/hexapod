#include "observation/native_evidence.hpp"
#include <iostream>
#include <stdexcept>

namespace n=practical_native;
namespace t=hexapod_bridge::timing;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
n::Descriptor supported(){n::Descriptor d;d.profile_revision=1;d.source_epoch=7;d.clock_domain[0]=1;
    for(size_t i=0;i<4;++i)d.streams[i][0]=uint8_t(i+2);
    for(auto& e:d.evidence){e.state=n::State::Supported;e.artifact_sha256[0]=1;}return d;}
auto stamps(const n::Descriptor& d){std::array<t::Evidence,4> out;
    constexpr std::array<t::Role,4> roles{t::Role::Sonar,t::Role::ImuRaw,t::Role::ImuQuaternion,t::Role::Flow};
    for(size_t i=0;i<4;++i){auto& e=out[i];e.role=roles[i];e.clock_domain=d.clock_domain;e.stream=d.streams[i];e.sequence=1;
        e.earliest_end_us=980000;e.latest_end_us=990000;e.integration_us=i==3?20000:0;e.basis=t::Basis::AcquisitionBoundsUnqualified;}return out;}
}
int main(int argc,char** argv){try{
    if(argc==2&&std::string_view(argv[1])=="--contract"){
        std::cout<<"{\"schema_version\":1,\"premises\":[";
        for(size_t i=0;i<n::kNames.size();++i){if(i)std::cout<<',';std::cout<<'\"'<<n::kNames[i]<<'\"';}
        std::cout<<"],\"native_qualified\":false,\"control_authority\":false}\n";return 0;
    }
    const auto d=supported();auto a=n::assess(d,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous);
    check(a.prerequisites_supported&&!a.native_qualified&&!a.uncertainty_qualified&&!a.control_authority,"metadata granted authority");
    for(size_t i=0;i<n::kPremises;++i)for(auto state:{n::State::Unknown,n::State::Declared,n::State::Contradicted}){
        auto copy=d;copy.evidence[i].state=state;const auto out=n::assess(copy,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous);
        check(!out.prerequisites_supported&&((out.unknown|out.declared|out.contradicted)&(uint32_t(1)<<i)),"premise was ignored");
    }
    auto height=d;height.evidence[size_t(n::Premise::FlowUnitsScale)].state=n::State::Unknown;
    height.evidence[size_t(n::Premise::ExposureRegistration)].state=n::State::Unknown;
    height.evidence[size_t(n::Premise::RelativeHeadingRegistration)].state=n::State::Unknown;
    height.evidence[size_t(n::Premise::ContinuousSessionModel)].state=n::State::Unknown;
    check(n::assess(height,n::Outputs::Height,n::Session::BoundedEpisode).prerequisites_supported,"height needlessly required planar/session evidence");
    check(!n::assess(height,n::Outputs::Height,n::Session::Continuous).prerequisites_supported,"bounded evidence became continuous");
    auto copy=d;copy.evidence[0].artifact_sha256={};check(n::assess(copy,n::Outputs::Height,n::Session::BoundedEpisode).error==n::Error::InvalidDescriptor,"hashless supported claim accepted");
    copy=d;copy.source_epoch=0;check(n::assess(copy,n::Outputs::Height,n::Session::BoundedEpisode).error==n::Error::UnknownSourceEpoch,"unknown epoch accepted");
    copy=d;copy.clock_domain={};check(n::assess(copy,n::Outputs::Height,n::Session::BoundedEpisode).error==n::Error::UnknownClockDomain,"clock invented");
    copy=d;copy.streams[1]={};check(n::assess(copy,n::Outputs::Height,n::Session::BoundedEpisode).error==n::Error::UnknownStream,"channel identity invented");
    const auto good=stamps(d);check(n::assessPacket(d,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous,good,7,1000000).prerequisites_supported,"valid mock packet rejected");
    check(n::assessPacket(d,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous,good,8,1000000).error==n::Error::EpochChanged,"reconnect reused old profile");
    for(size_t i=0;i<4;++i){
        for(auto basis:{t::Basis::HostChunkReceipt,t::Basis::Unknown,t::Basis::SyntheticExact}){auto bad=good;bad[i].basis=basis;
            if(basis==t::Basis::Unknown)bad[i].earliest_end_us=bad[i].latest_end_us=bad[i].integration_us=0;
            else {bad[i].earliest_end_us=bad[i].latest_end_us;bad[i].integration_us=0;}
            check(!n::assessPacket(d,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous,bad,7,1000000).prerequisites_supported,"receipt/synthetic stamp granted native acquisition");}
        auto bad=good;bad[i].clock_domain[0]=9;check(n::assessPacket(d,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous,bad,7,1000000).error==n::Error::ClockDomainMismatch,"clock mismatch accepted");
        bad=good;bad[i].stream[0]=9;check(n::assessPacket(d,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous,bad,7,1000000).error==n::Error::SourceIdentityMismatch,"source mismatch accepted");
        bad=good;bad[i].earliest_end_us=1000000-(i==0?150001:50001);check(n::assessPacket(d,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous,bad,7,1000000).error==n::Error::StaleEvidence,"oldest interval endpoint ignored");
        bad=good;bad[i].latest_end_us=1000001;check(n::assessPacket(d,n::Outputs::HeightAndPlanarVelocity,n::Session::Continuous,bad,7,1000000).error==n::Error::FutureEvidence,"future interval accepted");
    }
    std::cout<<"practical_native_evidence checks="<<checks<<" supports_metadata_only=true native_qualified=false control_authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
