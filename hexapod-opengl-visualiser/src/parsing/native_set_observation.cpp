#include "visualiser/robot/native_set_observation.hpp"
#include "native_set_telemetry_parse.hpp"

namespace visualiser::robot {
namespace {
bool sameContext(const hexapod::native_set_observation::Context& a,const hexapod::native_set_observation::Context& b){
    return a.profile_revision==b.profile_revision&&a.source_epoch==b.source_epoch&&a.clock_domain==b.clock_domain&&a.streams==b.streams&&
        a.model_sha256==b.model_sha256&&a.initial_prior_sha256==b.initial_prior_sha256&&a.frame==b.frame&&a.provenance==b.provenance;
}
}
bool ParseNativeSetObservation(std::string_view packet,NativeSetObservationView& out,uint64_t now){
    namespace w=hexapod::native_set_observation;const auto parsed=w::parseTelemetryPacket(packet);
    if(parsed.status==w::PacketStatus::Absent){out={};return false;}
    if(parsed.status!=w::PacketStatus::Present||!parsed.observation||!now){out={};out.present=true;return true;}
    if(out.valid&&out.observation&&sameContext(out.observation->context,parsed.observation->context)){
        if(parsed.observation->sampled_us<out.observation->sampled_us)return true; // no receive-time renewal
        if(parsed.observation->sampled_us==out.observation->sampled_us){
            // Allow same-tick fault/withdrawal updates, but a duplicate cannot
            // renew the local TTL. This is not authenticated replay protection.
            out.observation=parsed.observation;return true;
        }
    }
    out={};out.present=out.valid=true;out.received_local_us=now;out.observation=parsed.observation;return true;
}
} // namespace visualiser::robot
