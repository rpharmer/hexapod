#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>

#include "config/geometry_config.hpp"
#include "hardware/physics_sim_joint_wire_mapping.hpp"

#include "demo/frame_sink.cpp"
#include "demo/scenes.cpp"

namespace {

using namespace minphys3d;
using namespace minphys3d::demo;

bool expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
    }
    return condition;
}

::Vec3 bodyLocalSimToServer(const minphys3d::Vec3& v) {
    // Use the same body basis as the bridge, with simulator -Z as forward.
    return ::Vec3{-v.z, v.x, v.y};
}

minphys3d::Vec3 worldAnchorOnBodyA(const World& world, std::uint32_t joint_id) {
    const ServoJoint& joint = world.GetServoJoint(joint_id);
    const Body& body_a = world.GetBody(joint.a);
    return body_a.position + Rotate(body_a.orientation, joint.localAnchorA);
}

const CompoundChild* footSphere(const Body& tibia) {
    for (const CompoundChild& child : tibia.compoundChildren) {
        if (child.shape == ShapeType::Sphere) {
            return &child;
        }
    }
    return nullptr;
}

double maxAbsComponent(const ::Vec3& v) {
    return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
}

struct ExpectedLegPose {
    ::Vec3 coxa_anchor_body{};
    ::Vec3 coxa_femur_joint_body{};
    ::Vec3 femur_tibia_joint_body{};
    ::Vec3 foot_center_body{};
};

ExpectedLegPose computeExpectedLegPose(const ::LegGeometry& leg, const ::LegState& mech_leg) {
    const double q1 = mech_leg.joint_state[COXA].pos_rad.value;
    const double q2 = mech_leg.joint_state[FEMUR].pos_rad.value;
    const double q3 = mech_leg.joint_state[TIBIA].pos_rad.value;

    const ::Mat3 R_body_from_leg = bodyFromLegFrame(leg);
    // The built-in simulation mounts the hip 10 mm outboard of the nominal
    // server profile. This is a fixed chassis offset, independent of coxa yaw.
    constexpr double kSimHipMountOutboardM = 0.010;
    const ::Vec3 sim_hip_body =
        leg.bodyCoxaOffset + R_body_from_leg * ::Vec3{kSimHipMountOutboardM, 0.0, 0.0};

    const ::Vec3 local_coxa_tip{
        leg.coxaLength.value * std::cos(q1),
        leg.coxaLength.value * std::sin(q1),
        0.0,
    };

    const ::Vec3 local_femur_tip{
        leg.coxaLength.value * std::cos(q1) + leg.femurLength.value * std::cos(q1) * std::cos(q2),
        leg.coxaLength.value * std::sin(q1) + leg.femurLength.value * std::sin(q1) * std::cos(q2),
        leg.femurLength.value * std::sin(q2),
    };

    const ::Vec3 local_foot_tip{
        local_femur_tip.x + leg.tibiaLength.value * std::cos(q1) * std::cos(q2 + q3),
        local_femur_tip.y + leg.tibiaLength.value * std::sin(q1) * std::cos(q2 + q3),
        local_femur_tip.z + leg.tibiaLength.value * std::sin(q2 + q3),
    };

    ExpectedLegPose pose{};
    pose.coxa_anchor_body = sim_hip_body;
    pose.coxa_femur_joint_body = sim_hip_body + (R_body_from_leg * local_coxa_tip);
    pose.femur_tibia_joint_body = sim_hip_body + (R_body_from_leg * local_femur_tip);
    pose.foot_center_body = sim_hip_body + (R_body_from_leg * local_foot_tip);
    return pose;
}

} // namespace

int main() {
    World world({0.0, 0.0, 0.0});
    const HexapodSceneObjects scene = BuildHexapodScene(world);
    RelaxZeroGravityHexapodServos(world, scene);

    const Body& chassis = world.GetBody(scene.body);
    const ::HexapodGeometry server_geo = geometry_config::buildDefaultHexapodGeometry();

    bool ok = true;
    double max_anchor_error_m = 0.0;
    double max_foot_error_m = 0.0;

    for (std::size_t leg = 0; leg < scene.legs.size(); ++leg) {
        const LegLinkIds& sim_leg = scene.legs[leg];
        const ::LegGeometry& leg_geo = server_geo.legGeometry[leg];
        const ::ServoCalibration& cal = leg_geo.servo;

        const Real sim_q0 = world.GetServoJointAngle(sim_leg.bodyToCoxaJoint);
        const Real sim_q1 = world.GetServoJointAngle(sim_leg.coxaToFemurJoint);
        const Real sim_q2 = world.GetServoJointAngle(sim_leg.femurToTibiaJoint);
        const ::LegState mech =
            physics_sim_joint_wire_mapping::jointMechanicalFromSimWireAngles(cal,
                                                                             static_cast<int>(leg),
                                                                             sim_q0,
                                                                             sim_q1,
                                                                             sim_q2);
        const ExpectedLegPose expected = computeExpectedLegPose(leg_geo, mech);

        const ::Vec3 actual_body_to_coxa =
            bodyLocalSimToServer(Rotate(Conjugate(chassis.orientation),
                                        worldAnchorOnBodyA(world, sim_leg.bodyToCoxaJoint) - chassis.position));
        const ::Vec3 actual_coxa_to_femur =
            bodyLocalSimToServer(Rotate(Conjugate(chassis.orientation),
                                        worldAnchorOnBodyA(world, sim_leg.coxaToFemurJoint) - chassis.position));
        const ::Vec3 actual_femur_to_tibia =
            bodyLocalSimToServer(Rotate(Conjugate(chassis.orientation),
                                        worldAnchorOnBodyA(world, sim_leg.femurToTibiaJoint) - chassis.position));
        const Body& tibia = world.GetBody(sim_leg.tibia);
        const CompoundChild* sphere = footSphere(tibia);
        if (!expect(sphere != nullptr, "tibia should have a collision sphere")) {
            return 1;
        }
        const minphys3d::Vec3 sphere_center =
            tibia.position + Rotate(tibia.orientation, sphere->localPosition);
        const ::Vec3 actual_foot_center =
            bodyLocalSimToServer(Rotate(Conjugate(chassis.orientation), sphere_center - chassis.position));

        const ::Vec3 err_body_to_coxa = actual_body_to_coxa - expected.coxa_anchor_body;
        const ::Vec3 err_coxa_to_femur = actual_coxa_to_femur - expected.coxa_femur_joint_body;
        const ::Vec3 err_femur_to_tibia = actual_femur_to_tibia - expected.femur_tibia_joint_body;
        const ::Vec3 err_foot = actual_foot_center - expected.foot_center_body;

        max_anchor_error_m = std::max(max_anchor_error_m,
                                      std::max({maxAbsComponent(err_body_to_coxa),
                                                maxAbsComponent(err_coxa_to_femur),
                                                maxAbsComponent(err_femur_to_tibia)}));
        max_foot_error_m = std::max(max_foot_error_m, maxAbsComponent(err_foot));

        constexpr double kAnchorEps = 1.0e-4;
        constexpr double kFootEps = 1.0e-4;
        if (!expect(maxAbsComponent(err_body_to_coxa) <= kAnchorEps,
                    "body-to-coxa joint anchor should match the server geometry") ||
            !expect(maxAbsComponent(err_coxa_to_femur) <= kAnchorEps,
                    "coxa-to-femur joint anchor should match the server geometry") ||
            !expect(maxAbsComponent(err_femur_to_tibia) <= kAnchorEps,
                    "femur-to-tibia joint anchor should match the server geometry") ||
            !expect(maxAbsComponent(err_foot) <= kFootEps,
                    "sphere centre should match server FK with the fixed sim mount offset")) {
            std::cerr << "leg=" << leg
                      << " sim_wire=(" << sim_q0 << "," << sim_q1 << "," << sim_q2 << ")"
                      << " body_to_coxa_err=(" << err_body_to_coxa.x << "," << err_body_to_coxa.y << ","
                      << err_body_to_coxa.z << ")"
                      << " coxa_to_femur_err=(" << err_coxa_to_femur.x << "," << err_coxa_to_femur.y << ","
                      << err_coxa_to_femur.z << ")"
                      << " femur_to_tibia_err=(" << err_femur_to_tibia.x << "," << err_femur_to_tibia.y << ","
                      << err_femur_to_tibia.z << ")"
                      << " foot_err=(" << err_foot.x << "," << err_foot.y << "," << err_foot.z << ")\n";
            ok = false;
        }
    }

    if (!ok) {
        std::cerr << "test_hexapod_server_alignment_zero_g found a geometry mismatch\n";
        return 1;
    }
    std::cout << "test_hexapod_server_alignment_zero_g ok max_anchor_error_m=" << max_anchor_error_m
              << " max_foot_error_m=" << max_foot_error_m << '\n';
    return 0;
}
