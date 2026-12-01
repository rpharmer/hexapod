#pragma once
#include "native_set_observation_parse.hpp"

namespace hexapod::native_set_observation {
enum class PacketStatus:uint8_t {Absent,Invalid,Present};
struct PacketObservation {PacketStatus status{PacketStatus::Invalid};std::optional<Snapshot> observation{};};
// Validate ORIGINAL whole-packet bytes before extracting the optional fragment.
// A substring search can accept nested/quoted lookalikes; parsing then dumping
// without this duplicate-key guard can erase contradictory authority claims.
// This is a display decoder, not sender authentication or clock registration.
inline PacketObservation parseTelemetryPacket(std::string_view packet)noexcept{
    using namespace parse_detail;
    if(packet.empty()||packet.size()>65507||packet.find('\0')!=std::string_view::npos)return {};
    try{
        size_t events=0;std::vector<std::unordered_set<std::string>> objects;
        const auto callback=[&](int depth,Json::parse_event_t event,Json& value){
            require(depth<=64&&++events<=32768);
            if(event==Json::parse_event_t::object_start)objects.emplace_back();
            else if(event==Json::parse_event_t::key){require(!objects.empty());auto& keys=objects.back();
                require(keys.size()<512&&keys.insert(value.get<std::string>()).second);}
            else if(event==Json::parse_event_t::object_end){require(!objects.empty());objects.pop_back();}
            return true;
        };
        const auto root=Json::parse(packet.begin(),packet.end(),callback);require(root.is_object());
        if(!root.contains("native_set_observation"))return {PacketStatus::Absent,{}};
        require(root.contains("type")&&root.at("type")=="joints");
        // Duplicates were checked in the raw root, not erased by dump(). The
        // fragment still uses its strict key/number/size/semantics validator.
        const auto observation=parseObservation(root.at("native_set_observation").dump());
        if(!observation)return {};
        return {PacketStatus::Present,observation};
    }catch(...){return {};}
}
} // namespace hexapod::native_set_observation
