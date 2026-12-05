#include "physics_sim_imu_kinematics.hpp"

#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>

int main() {
    using namespace physics_sim;
    const auto check = [](bool ok, const char* what) {
        if (!ok) std::cerr << "FAIL: " << what << '\n';
        return ok;
    };
    StateResponse rsp{};
    rsp.sequence_id = 1;
    const std::array<double, 3> gravity{0, -9.81, 0};
    // Double inputs avoid differentiation of float32 wire velocities.
    for (double hz : {120., 200., 240., 480.}) {
        const double dt = 1/hz;
        if (!check(fillImuKinematics({1, 2, 3}, {2, 3, 4}, {1+2*dt, 2-3*dt, 3+4*dt},
                                    {2-dt, 3+2*dt, 4-3*dt}, gravity, dt, true, rsp), "valid interval")
            || !check(rsp.imu_kinematics_valid == 1
                      && std::abs(rsp.body_linear_acceleration[0]-2) < 1e-6
                      && std::abs(rsp.body_linear_acceleration[1]+3) < 1e-6
                      && std::abs(rsp.body_linear_acceleration[2]-4) < 1e-6
                      && std::abs(rsp.body_angular_acceleration[0]+1) < 1e-6
                      && std::abs(rsp.body_angular_acceleration[1]-2) < 1e-6
                      && std::abs(rsp.body_angular_acceleration[2]+3) < 1e-6,
                      "acceleration agrees across cadences")) return 1;
    }
    auto decode = [](const StateResponse& input, std::size_t length = kStateResponseBytes) {
        std::array<std::byte, kStateResponseBytes> bytes{};
        std::memcpy(bytes.data(), &input, kStateResponseBytes);
        StateResponse output{};
        return tryDecodeStateResponse(bytes.data(), length, output);
    };
    if (!check(decode(rsp), "valid wire round-trip")
        || !check(!decode(rsp, offsetof(StateResponse, imu_kinematics_revision)), "old truncated response rejected")) return 1;
    ConfigCommand cfg{};
    ConfigCommand decoded_cfg{};
    ConfigAck ack{};
    ConfigAck decoded_ack{};
    if (!check(tryDecodeConfigCommand(&cfg, sizeof(cfg), decoded_cfg)
               && tryDecodeConfigAck(&ack, sizeof(ack), decoded_ack), "revision handshake round-trip")
        || !check(!tryDecodeConfigCommand(&cfg, offsetof(ConfigCommand, protocol_revision), decoded_cfg)
                  && !tryDecodeConfigAck(&ack, offsetof(ConfigAck, protocol_revision), decoded_ack),
                  "old server and old simulator handshakes rejected")) return 1;
    auto clearance = rsp;
    clearance.foot_plane_clearance_valid_mask = 0b000101;
    clearance.foot_plane_clearance_m[0] = -.00062f;
    clearance.foot_plane_clearance_m[2] = .00149f;
    StateResponse decoded_clearance{};
    if (!check(tryDecodeStateResponse(&clearance, sizeof(clearance), decoded_clearance) &&
               decoded_clearance.foot_plane_clearance_valid_mask == clearance.foot_plane_clearance_valid_mask &&
               decoded_clearance.foot_plane_clearance_m == clearance.foot_plane_clearance_m,
               "signed plane clearance round-trips in leg order") ||
        !check(!decode(clearance, offsetof(StateResponse, foot_plane_clearance_valid_mask)),
               "revision 2 responses lack plane clearance")) return 1;
    clearance.foot_plane_clearance_valid_mask = 0x40;
    if (!check(!decode(clearance), "plane clearance rejects unknown leg bits")) return 1;
    clearance.foot_plane_clearance_valid_mask = 1;
    clearance.foot_plane_clearance_m[0] = std::numeric_limits<float>::quiet_NaN();
    if (!check(!decode(clearance), "plane clearance rejects nonfinite values")) return 1;
    clearance.foot_plane_clearance_m[0] = -.00062f;
    clearance.sequence_id = 0;
    clearance.imu_kinematics_valid = 0;
    if (!check(!decode(clearance), "snapshots cannot claim plane clearance")) return 1;
    clearance.sequence_id = 1;
    clearance.solver_status = SolverStatus::HeldLastGood;
    if (!check(!decode(clearance), "held steps cannot claim plane clearance")) return 1;
    cfg.protocol_revision = 2;
    ack.protocol_revision = 2;
    if (!check(!tryDecodeConfigCommand(&cfg, sizeof(cfg), decoded_cfg)
               && !tryDecodeConfigAck(&ack, sizeof(ack), decoded_ack), "unknown handshake revision rejected")) return 1;
    auto bad = rsp;
    bad.imu_kinematics_revision = 2;
    if (!check(!decode(bad), "unknown IMU revision rejected")) return 1;
    bad = rsp;
    bad.imu_kinematics_valid = 2;
    if (!check(!decode(bad), "invalid valid byte rejected")) return 1;
    bad = rsp;
    bad.world_gravity[1] = std::numeric_limits<float>::quiet_NaN();
    if (!check(!decode(bad), "nonfinite gravity rejected")) return 1;
    for (auto status : {SolverStatus::HeldLastGood, SolverStatus::UnsupportedIsland}) {
        bad = rsp;
        bad.solver_status = status;
        if (!check(!decode(bad), "held state cannot claim valid acceleration")) return 1;
        fillImuKinematics({}, {}, {}, {}, gravity, 0.005, false, bad);
        if (!check(bad.imu_kinematics_valid == 0 && decode(bad), "held state clears kinematics but retains diagnostics")) return 1;
    }
    rsp.sequence_id = 0;
    if (!check(!fillImuKinematics({}, {}, {}, {}, gravity, 0.005, true, rsp)
               && rsp.imu_kinematics_valid == 0, "peek has no new sample")) return 1;
    rsp.sequence_id = 1;
    for (double dt : {0., -0.1, std::numeric_limits<double>::quiet_NaN()}) {
        if (!check(!fillImuKinematics({}, {}, {}, {}, gravity, dt, true, rsp), "invalid time rejected")) return 1;
    }
    if (!check(!fillImuKinematics({}, {}, {std::numeric_limits<double>::infinity(), 0, 0}, {},
                                 gravity, 0.005, true, rsp), "nonfinite velocity rejected")) return 1;
    // A corrected state is the START of the interval, not the old publication.
    if (!check(fillImuKinematics({100, 0, 0}, {}, {100, 0, 0}, {}, gravity, 0.005, true, rsp)
               && rsp.body_linear_acceleration[0] == 0, "correction is not differentiated")) return 1;
    std::cout << "test_imu_kinematics passed bytes=" << kStateResponseBytes << '\n';
    return 0;
}
