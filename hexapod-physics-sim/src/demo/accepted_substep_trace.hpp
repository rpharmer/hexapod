#pragma once

#include "minphys3d/demo/pinocchio_hexapod.hpp"
#include <iomanip>
#include <ostream>

namespace minphys3d::demo {

// Read-only serialization of the existing committed journal. No model queries,
// altered torque/constraint equations, or attempted/rolled-back sample prefix.
inline void WriteAcceptedSubstepTrace(std::ostream& out, std::uint32_t sequence,
    int outerSubstep, bool accepted, bool complete,
    const std::vector<PinocchioHexapodModel::AcceptedSubstep>& samples) {
    const auto array=[&](const auto& values){
        out << '[';bool first=true;
        for(const auto& value:values){if(!first)out << ',';first=false;out << value;}
        out << ']';
    };
    out << std::setprecision(17)
        << "{\"kind\":\"accepted_substep_work_trace\",\"schema_version\":1"
        << ",\"sequence_id\":" << sequence << ",\"outer_substep\":" << outerSubstep
        << ",\"accepted\":" << (accepted?"true":"false")
        << ",\"complete\":" << (complete&&accepted?"true":"false")
        << ",\"samples\":[";
    if(complete&&accepted)for(std::size_t i=0;i<samples.size();++i){
        if(i)out << ',';
        const auto& s=samples[i];
        out << "{\"dt_s\":" << s.dt << ",\"q_before\":";array(s.qBefore);
        out << ",\"q_after\":";array(s.qAfter);
        out << ",\"v_before\":";array(s.vBefore);
        out << ",\"free_velocity\":";array(s.freeVelocity);
        out << ",\"v_after\":";array(s.vAfter);
        out << ",\"torques_nm\":";array(s.torques);
        out << ",\"targets_rad\":";array(s.targets);
        out << ",\"effective_inertias\":";array(s.effectiveInertias);
        out << ",\"gravity_world\":";array(std::array<double,3>{s.gravityWorld.x,s.gravityWorld.y,s.gravityWorld.z});
        out << ",\"position_gain_scale\":" << s.positionGainScale
            << ",\"damping_gain_scale\":" << s.dampingGainScale
            << ",\"energy_before_j\":" << s.energyBefore
            << ",\"energy_after_j\":" << s.energyAfter
            << ",\"compliant_contact\":" << (s.compliantContact?"true":"false")
            << ",\"contacts\":[";
        for(std::size_t k=0;k<s.contacts.size();++k){
            if(k)out << ',';
            const auto& c=s.contacts[k];
            out << "{\"id\":" << c.id << ",\"joint1\":" << c.joint1
                << ",\"joint2\":" << c.joint2 << ",\"impulse_contact\":";array(c.impulseContact);
            out << ",\"normal_world\":";array(std::array<double,3>{c.normalWorld.x,c.normalWorld.y,c.normalWorld.z});
            out << ",\"point_world\":";array(std::array<double,3>{c.pointWorld.x,c.pointWorld.y,c.pointWorld.z});
            out << ",\"contact_frame_row_major\":";array(c.contactFrameRowMajor);
            out << ",\"friction\":" << c.friction << ",\"restitution\":" << c.restitution
                << ",\"penetration_m\":" << c.penetration << '}';
        }
        out << "]}";
    }
    out << "]}\n";
}

} // namespace minphys3d::demo
