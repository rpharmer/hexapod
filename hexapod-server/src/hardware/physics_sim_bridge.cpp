#include "physics_sim_bridge.hpp"
#include "simulation_runtime_clock.hpp"
#include "observation/physics_interval_source.hpp"

#include "geometry_config.hpp"
#include "body_controller.hpp"
#include "physics_sim_joint_wire_mapping.hpp"
#include "leg_ik.hpp"
#include "motion_intent_utils.hpp"
#include "logger.hpp"
#include "physics_sim_protocol.hpp"
#include "imu_physics.hpp"
#include "matrix_lidar_physics.hpp"
#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <string>

#if defined(__linux__) || defined(__APPLE__)
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#else
#error "PhysicsSimBridge requires POSIX sockets"
#endif

namespace {

constexpr double kHalfPi = 1.57079632679489661923;
struct HexapodLegSpec {
    Vec3 mountOffsetBody{};
    float mountAngleDegrees = 0.0f;
};

constexpr std::array<HexapodLegSpec, 6> kHexapodLegSpecs{{
    {{0.063f, -0.007f, -0.0835f}, 143.0f},
    {{-0.063f, -0.007f, -0.0835f}, 217.0f},
    {{0.0815f, -0.007f, 0.0f}, 90.0f},
    {{-0.0815f, -0.007f, 0.0f}, 270.0f},
    {{0.063f, -0.007f, 0.0835f}, 37.0f},
    {{-0.063f, -0.007f, 0.0835f}, 323.0f},
}};

/// Maps sim world/body vectors into hexapod-server coordinates so the spawned chassis forward
/// direction (sim local/world -Z) becomes server +X, left becomes +Y, and up stays +Z:
/// (x,y,z)_svr = (-z_s, x_s, y_s).
Vec3 simVecToServer(float x, float y, float z) {
    return Vec3{-static_cast<double>(z), static_cast<double>(x), static_cast<double>(y)};
}

Vec3 normalizeVec3(const Vec3& value) {
    const double norm = vecNorm(value);
    if (norm <= 1e-9) {
        return Vec3{};
    }
    return Vec3{value.x / norm, value.y / norm, value.z / norm};
}

Vec3 LegAxisFromMountAngleDegrees(float angle_degrees) {
    const float radians = angle_degrees * static_cast<float>(3.14159265358979323846) / 180.0f;
    return normalizeVec3(Vec3{std::sin(radians), 0.0f, std::cos(radians)});
}

Vec3 LegPitchDirection(const Vec3& leg_axis, float angle_radians) {
    return normalizeVec3(leg_axis * std::cos(angle_radians) + Vec3{0.0f, 1.0f, 0.0f} * std::sin(angle_radians));
}

double computeStandingBodyHeightM() {
    const Vec3 leg_axis = LegAxisFromMountAngleDegrees(kHexapodLegSpecs.front().mountAngleDegrees);
    const Vec3 femur_direction = LegPitchDirection(leg_axis, physics_sim::kAssemblyFemurPitchRad);
    const Vec3 tibia_direction =
        LegPitchDirection(leg_axis, physics_sim::kAssemblyFemurPitchRad + physics_sim::kAssemblyTibiaPitchRad);
    const Vec3 foot_center_relative =
        kHexapodLegSpecs.front().mountOffsetBody
        + leg_axis * 0.043f
        + femur_direction * 0.060f
        + tibia_direction *
              (physics_sim::kHexapodTibiaLinkLengthM + physics_sim::kHexapodFootRadiusM);
    constexpr double kSpawnHeightMargin = 0.002;
    return std::max(0.04,
                    static_cast<double>(physics_sim::kHexapodFootRadiusM) -
                        static_cast<double>(foot_center_relative.y) + 0.001) +
           kSpawnHeightMargin;
}

Vec3 computeFootVelocityInBodyFrame(const LegState& leg_state, const LegGeometry& leg_geometry) {
    const auto& servo = leg_geometry.servo;
    const auto mechanical = servo.toJointAngles(leg_state);
    const double q1 = mechanical.joint_state[COXA].pos_rad.value;
    const double q2 = mechanical.joint_state[FEMUR].pos_rad.value;
    const double q3 = mechanical.joint_state[TIBIA].pos_rad.value;
    const double dq1 = physics_sim_joint_wire_mapping::normalizedServoSign(servo.coxaSign) *
        leg_state.joint_state[COXA].vel_radps.value;
    const double dq2 = physics_sim_joint_wire_mapping::normalizedServoSign(servo.femurSign) *
        leg_state.joint_state[FEMUR].vel_radps.value;
    const double dq3 = physics_sim_joint_wire_mapping::normalizedServoSign(servo.tibiaSign) *
        leg_state.joint_state[TIBIA].vel_radps.value;
    const double q23 = q2 + q3;

    const double r = leg_geometry.coxaLength.value +
                     leg_geometry.femurLength.value * std::cos(q2) +
                     leg_geometry.tibiaLength.value * std::cos(q23);
    const double dr = -leg_geometry.femurLength.value * std::sin(q2) * dq2 -
                      leg_geometry.tibiaLength.value * std::sin(q23) * (dq2 + dq3);
    const double dz = leg_geometry.femurLength.value * std::cos(q2) * dq2 +
                      leg_geometry.tibiaLength.value * std::cos(q23) * (dq2 + dq3);
    const Vec3 foot_leg_velocity{
        dr * std::cos(q1) - r * std::sin(q1) * dq1,
        dr * std::sin(q1) + r * std::cos(q1) * dq1,
        dz,
    };
    return bodyFromLegFrame(leg_geometry) * foot_leg_velocity;
}

struct Mat3d {
    double m[3][3]{};
};

Mat3d quatWxyzToMat3(double w, double x, double y, double z) {
    const double n = w * w + x * x + y * y + z * z;
    const double s = n > 0.0 ? 2.0 / n : 0.0;
    const double wx = s * w * x;
    const double wy = s * w * y;
    const double wz = s * w * z;
    const double xx = s * x * x;
    const double xy = s * x * y;
    const double xz = s * x * z;
    const double yy = s * y * y;
    const double yz = s * y * z;
    const double zz = s * z * z;
    Mat3d r{};
    r.m[0][0] = 1.0 - (yy + zz);
    r.m[0][1] = xy - wz;
    r.m[0][2] = xz + wy;
    r.m[1][0] = xy + wz;
    r.m[1][1] = 1.0 - (xx + zz);
    r.m[1][2] = yz - wx;
    r.m[2][0] = xz - wy;
    r.m[2][1] = yz + wx;
    r.m[2][2] = 1.0 - (xx + yy);
    return r;
}

Mat3d matMul(const Mat3d& a, const Mat3d& b) {
    Mat3d c{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            c.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
        }
    }
    return c;
}

// Fixed sim->server change-of-basis matrix matching `simVecToServer`.
Mat3d frameSimToServer() {
    Mat3d r{};
    r.m[0][0] = 0.0;
    r.m[0][1] = 0.0;
    r.m[0][2] = -1.0;
    r.m[1][0] = 1.0;
    r.m[1][1] = 0.0;
    r.m[1][2] = 0.0;
    r.m[2][0] = 0.0;
    r.m[2][1] = 1.0;
    r.m[2][2] = 0.0;
    return r;
}

Mat3d matTranspose(const Mat3d& a) {
    Mat3d t{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            t.m[i][j] = a.m[j][i];
        }
    }
    return t;
}

Vec3 matMulVec(const Mat3d& a, const Vec3& v) {
    return Vec3{
        a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
        a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
        a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z,
    };
}

EulerAnglesRad3 matToRollPitchYawZyx(const Mat3d& r) {
    const double sy = std::sqrt(r.m[0][0] * r.m[0][0] + r.m[1][0] * r.m[1][0]);
    const bool singular = sy < 1e-8;
    double roll{};
    double pitch{};
    double yaw{};
    if (!singular) {
        roll = std::atan2(r.m[2][1], r.m[2][2]);
        pitch = std::atan2(-r.m[2][0], sy);
        yaw = std::atan2(r.m[1][0], r.m[0][0]);
    } else {
        roll = std::atan2(-r.m[1][2], r.m[1][1]);
        pitch = std::atan2(-r.m[2][0], sy);
        yaw = 0.0;
    }
    return EulerAnglesRad3{roll, pitch, yaw};
}

PhysicsSimObstacleFootprint obstacleFootprintToServer(const physics_sim::ObstacleFootprint& in) {
    PhysicsSimObstacleFootprint out{};
    out.center_x_m = -static_cast<double>(in.center_z);
    out.center_y_m = static_cast<double>(in.center_x);
    out.half_extent_x_m = static_cast<double>(in.half_extent_x);
    out.half_extent_y_m = static_cast<double>(in.half_extent_z);
    out.yaw_rad = static_cast<double>(in.yaw_rad) + kHalfPi;
    return out;
}

JointTargets buildStandingServoTargets() {
    BodyController body_controller{};
    LegIK leg_ik{};
    RobotState est{};
    SafetyState safety{};
    GaitState gait{};
    MotionIntent intent = makeMotionIntent(RobotMode::STAND, GaitType::TRIPOD, computeStandingBodyHeightM());
    const BodyTwist cmd_twist{};
    const LegTargets stance_targets =
        body_controller.update(est, intent, gait, safety, cmd_twist, nullptr);
    return leg_ik.solve(est, stance_targets, safety);
}

physics_sim::StateCorrection buildStandingResetCorrection() {
    physics_sim::StateCorrection correction{};
    correction.message_type = static_cast<std::uint8_t>(physics_sim::MessageType::StateCorrection);
    correction.sequence_id = 0;
    correction.timestamp_us = now_us().value;
    correction.flags = physics_sim::kStateCorrectionPoseValid |
                       physics_sim::kStateCorrectionTwistValid |
                       physics_sim::kStateCorrectionHardReset;
    correction.correction_strength = 1.0f;

    correction.body_position = {0.0f, static_cast<float>(computeStandingBodyHeightM()), 0.0f};
    correction.body_orientation = {1.0f, 0.0f, 0.0f, 0.0f};
    correction.body_linear_velocity = {0.0f, 0.0f, 0.0f};
    correction.body_angular_velocity = {0.0f, 0.0f, 0.0f};
    return correction;
}

double maxAbsJointVelocityRadps(const physics_sim::StateResponse& rsp) {
    double max_vel = 0.0;
    for (const float joint_vel : rsp.joint_velocities) {
        max_vel = std::max(max_vel, std::abs(static_cast<double>(joint_vel)));
    }
    return max_vel;
}

} // namespace

double physicsSimStandingBodyHeightM() {
    return computeStandingBodyHeightM();
}

PhysicsSimBridge::PhysicsSimBridge(std::string host,
                                   int port,
                                   int bus_loop_period_us,
                                   int physics_solver_iterations,
                                   std::shared_ptr<logging::AsyncLogger> logger)
    : host_(std::move(host)),
      port_(port),
      bus_loop_period_us_(bus_loop_period_us),
      physics_solver_iterations_(physics_solver_iterations > 0 ? physics_solver_iterations : 8),
      solver_settings_{},
      logger_(std::move(logger)) {}

PhysicsSimBridge::PhysicsSimBridge(std::string host,
                                   int port,
                                   int bus_loop_period_us,
                                   PhysicsSimSolverSettings solver_settings,
                                   std::shared_ptr<logging::AsyncLogger> logger)
    : host_(std::move(host)),
      port_(port),
      bus_loop_period_us_(bus_loop_period_us),
      physics_solver_iterations_(solver_settings.iterations > 0 ? solver_settings.iterations : 8),
      solver_settings_(solver_settings),
      logger_(std::move(logger)) {}

PhysicsSimBridge::~PhysicsSimBridge() {
    if(interval_observation_source_)interval_observation_source_->sourceLost();
    if(interval_sensor_sock_>=0)::close(interval_sensor_sock_);
    if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
    }
}

void PhysicsSimBridge::setLastError(BridgeError err, BridgeFailurePhase phase) {
    if(err!=BridgeError::None&&interval_observation_source_)interval_observation_source_->sourceLost();
    last_result_.error = err;
    last_result_.phase = phase;
}

bool PhysicsSimBridge::recvWithTimeout(void* buf, std::size_t len, int timeout_ms) {
    struct pollfd pfd {};
    pfd.fd = sock_;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, timeout_ms);
    if (pr <= 0) {
        setLastError(BridgeError::Timeout, BridgeFailurePhase::CommandResponse);
        return false;
    }
    const ssize_t n = ::recv(sock_, reinterpret_cast<char*>(buf), len, 0);
    if (n != static_cast<ssize_t>(len)) {
        setLastError(BridgeError::TransportFailure, BridgeFailurePhase::CommandResponse);
        return false;
    }
    return true;
}

bool PhysicsSimBridge::init() {
    if (initialized_) {
        return true;
    }
    if (logger_) {
        LOG_INFO(logger_, "PhysicsSimBridge init host=", host_, " port=", port_,
                 " solver_iterations=", physics_solver_iterations_);
    }
    sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_ < 0) {
        setLastError(BridgeError::TransportFailure, BridgeFailurePhase::Initialization);
        return false;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<std::uint16_t>(port_));
    if (::inet_pton(AF_INET, host_.c_str(), &addr.sin_addr) != 1) {
        setLastError(BridgeError::TransportFailure, BridgeFailurePhase::Initialization);
        ::close(sock_);
        sock_ = -1;
        return false;
    }

    if (::connect(sock_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        setLastError(BridgeError::TransportFailure, BridgeFailurePhase::Initialization);
        ::close(sock_);
        sock_ = -1;
        return false;
    }

    physics_sim::ConfigCommand cfg{};
    cfg.gravity = {0.0f, -9.81f, 0.0f};
    cfg.solver_iterations = physics_solver_iterations_;
    cfg.solver_mode = solver_settings_.mode;
    cfg.proximal_mu = solver_settings_.proximal_mu;
    cfg.absolute_tolerance = solver_settings_.absolute_tolerance;
    cfg.relative_tolerance = solver_settings_.relative_tolerance;
    cfg.contact_regularization = solver_settings_.contact_regularization;

    if (::send(sock_, &cfg, physics_sim::kConfigCommandBytes, 0) !=
        static_cast<ssize_t>(physics_sim::kConfigCommandBytes)) {
        setLastError(BridgeError::TransportFailure, BridgeFailurePhase::Initialization);
        ::close(sock_);
        sock_ = -1;
        return false;
    }
    if (logger_) {
        LOG_DEBUG(logger_, "PhysicsSimBridge sent ConfigCommand");
    }

    alignas(physics_sim::ConfigAck) std::byte ack_buf[sizeof(physics_sim::ConfigAck)]{};
    if (!recvWithTimeout(ack_buf, physics_sim::kConfigAckBytes, 500)) {
        if (logger_) {
            LOG_ERROR(logger_, "PhysicsSim: ConfigAck timeout or short read");
        }
        ::close(sock_);
        sock_ = -1;
        return false;
    }
    physics_sim::ConfigAck ack{};
    if (!physics_sim::tryDecodeConfigAck(ack_buf, physics_sim::kConfigAckBytes, ack)) {
        setLastError(BridgeError::ProtocolFailure, BridgeFailurePhase::CommandDecode);
        ::close(sock_);
        sock_ = -1;
        return false;
    }
    if (logger_) {
        LOG_DEBUG(logger_, "PhysicsSimBridge received ConfigAck body_count=", ack.body_count,
                  " joint_count=", ack.joint_count);
    }
    if (ack.joint_count < 18) {
        setLastError(BridgeError::ProtocolFailure, BridgeFailurePhase::Initialization);
        if (logger_) {
            LOG_ERROR(logger_, "PhysicsSim: unexpected joint_count=", ack.joint_count);
        }
        ::close(sock_);
        sock_ = -1;
        return false;
    }

    physics_sim::StepCommand peek{};
    peek.sequence_id = 0;
    peek.dt_seconds = 1.0e-3f;

    if (::send(sock_, &peek, physics_sim::kStepCommandBytes, 0) !=
        static_cast<ssize_t>(physics_sim::kStepCommandBytes)) {
        setLastError(BridgeError::TransportFailure, BridgeFailurePhase::Initialization);
        ::close(sock_);
        sock_ = -1;
        return false;
    }

    alignas(physics_sim::StateResponse) std::byte peek_buf[sizeof(physics_sim::StateResponse)]{};
    if (!recvWithTimeout(peek_buf, physics_sim::kStateResponseBytes, 500)) {
        if (logger_) {
            LOG_ERROR(logger_, "PhysicsSim: peek StateResponse timeout");
        }
        setLastError(BridgeError::Timeout, BridgeFailurePhase::Initialization);
        ::close(sock_);
        sock_ = -1;
        return false;
    }
    physics_sim::StateResponse peek_rsp{};
    if (!physics_sim::tryDecodeStateResponse(peek_buf, physics_sim::kStateResponseBytes, peek_rsp)) {
        setLastError(BridgeError::ProtocolFailure, BridgeFailurePhase::CommandDecode);
        ::close(sock_);
        sock_ = -1;
        return false;
    }
    if (peek_rsp.sequence_id != 0) {
        setLastError(BridgeError::ProtocolFailure, BridgeFailurePhase::Initialization);
        if (logger_) {
            LOG_ERROR(logger_, "PhysicsSim: peek sequence mismatch");
        }
        ::close(sock_);
        sock_ = -1;
        return false;
    }

    const HexapodGeometry& geometry = geometry_config::activeHexapodGeometry();
    for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
        const ServoCalibration& cal = geometry.legGeometry[leg].servo;
        const int base = static_cast<int>(leg) * 3;
        const float sim_c = peek_rsp.joint_angles[static_cast<std::size_t>(base + 0)];
        const float sim_f = peek_rsp.joint_angles[static_cast<std::size_t>(base + 1)];
        const float sim_t = peek_rsp.joint_angles[static_cast<std::size_t>(base + 2)];
        pending_targets_.leg_states[leg] =
            physics_sim_joint_wire_mapping::servoLegFromSimWireAngles(cal, static_cast<int>(leg), sim_c, sim_f, sim_t);
    }

    pending_targets_ = buildStandingServoTargets();
    last_motion_trace_log_us_ = TimePointUs{};
    initialized_ = true;
    if (!sendStateCorrection(buildStandingResetCorrection())) {
        if (logger_) {
            LOG_WARN(logger_, "PhysicsSimBridge failed to send standing reset correction");
        }
        ::close(sock_);
        sock_ = -1;
        initialized_ = false;
        return false;
    }
    if (logger_) {
        LOG_INFO(logger_, "PhysicsSimBridge seeded standing joint targets and reset sim pose after connect");
    }

    last_result_.error = BridgeError::None;
    return true;
}

bool PhysicsSimBridge::write(const JointTargets& in) {
    if (!initialized_) {
        return false;
    }
    // RobotRuntime seeds joint_targets to zero; freshness rejects also write empty targets.
    // Do not overwrite primed sim pose until control sends a non-trivial command.
    bool all_zero = true;
    for (const LegState& leg : in.leg_states) {
        for (const JointState& js : leg.joint_state) {
            if (js.pos_rad.value != 0.0 || js.vel_radps.value != 0.0) {
                all_zero = false;
                break;
            }
        }
        if (!all_zero) {
            break;
        }
    }
    if (all_zero) {
        pending_targets_ = buildStandingServoTargets();
        return true;
    }
    pending_targets_ = in;
    return true;
}

bool PhysicsSimBridge::sendStateCorrection(const physics_sim::StateCorrection& correction) {
    if (!initialized_) {
        return false;
    }

    const ssize_t sent = ::send(sock_, &correction, physics_sim::kStateCorrectionBytes, 0);
    if (sent != static_cast<ssize_t>(physics_sim::kStateCorrectionBytes)) {
        setLastError(BridgeError::TransportFailure, BridgeFailurePhase::CommandTransport);
        if (logger_) {
            LOG_WARN(logger_, "PhysicsSimBridge failed to send StateCorrection (sent=", sent, ")");
        }
        return false;
    }

    if (logger_) {
        LOG_DEBUG(logger_,
                  "PhysicsSimBridge sent StateCorrection seq=",
                  correction.sequence_id,
                  " flags=",
                  static_cast<unsigned>(correction.flags),
                  " strength=",
                  correction.correction_strength);
    }
    return true;
}

void PhysicsSimBridge::setSimulationAcquisitionClock(std::shared_ptr<const ISimulationRuntimeClock> clock){
    if(interval_observation_source_&&clock!=simulation_clock_)interval_observation_source_->sourceLost();
    simulation_clock_=std::move(clock);
}
bool PhysicsSimBridge::setIntervalObservationSource(std::shared_ptr<probabilistic_observer::PhysicsIntervalInputSource> source){
    if(initialized_||!simulation_clock_||bus_loop_period_us_!=5000||!source)return false;
    interval_observation_source_=std::move(source);return true;
}
bool PhysicsSimBridge::collectIntervalSensors(uint32_t step,physics_sim::acquisition::Reply& out){
    namespace a=physics_sim::acquisition;
    if(interval_sensor_failed_)return false;
    auto fail=[&]{interval_sensor_failed_=true;interval_observation_source_->sourceLost();return false;};
    if(interval_sensor_sock_<0){
        sockaddr_in peer{};socklen_t length=sizeof(peer);
        if(::getpeername(sock_,reinterpret_cast<sockaddr*>(&peer),&length)<0)return fail();
        interval_sensor_sock_=::socket(AF_INET,SOCK_DGRAM,0);
        if(interval_sensor_sock_<0||::connect(interval_sensor_sock_,reinterpret_cast<sockaddr*>(&peer),length)<0)return fail();
    }
    a::Query q;q.session=interval_observation_source_->clockDomain();q.step=step;
    q.sonar_m=interval_observation_source_->model().sonar;q.camera_m=interval_observation_source_->model().camera;
    if(interval_sensor_started_){q.action=a::Action::Read;q.boot=interval_sensor_last_.boot;q.generation=interval_sensor_last_.generation;}
    // Separate optional socket: a late diagnostic reply must never poison the
    // ordinary state/control datagram stream or change its bus_ok result.
    if(::send(interval_sensor_sock_,&q,sizeof(q),0)!=ssize_t(sizeof(q)))return fail();
    pollfd pfd{};pfd.fd=interval_sensor_sock_;pfd.events=POLLIN;
    if(::poll(&pfd,1,20)<=0)return fail();
    a::Reply packet;
    if(::recv(interval_sensor_sock_,&packet,sizeof(packet),MSG_TRUNC)!=ssize_t(sizeof(packet))||
       !a::decode_reply(&packet,sizeof(packet),out)||out.status!=a::Status::Ok||out.session!=q.session||out.step!=step)return fail();
    if(interval_sensor_started_&&(out.boot!=q.boot||out.generation!=q.generation||
       out.endpoint_us!=interval_sensor_last_.endpoint_us+5000))return fail();
    if(!interval_sensor_started_&&out.endpoint_us!=0)return fail();
    interval_sensor_started_=true;interval_sensor_last_=out;return true;
}
bool PhysicsSimBridge::read(RobotState& out) {
    if (!initialized_) {
        return false;
    }

    const HexapodGeometry& geometry = geometry_config::activeHexapodGeometry();

    physics_sim::StepCommand step{};
    step.dt_seconds = static_cast<float>(bus_loop_period_us_) * 1.0e-6f;
    static std::uint32_t seq = 1;
    step.sequence_id = seq++;

    for (int leg = 0; leg < kNumLegs; ++leg) {
        const ServoCalibration& cal = geometry.legGeometry[leg].servo;
        const int base = leg * 3;
        physics_sim_joint_wire_mapping::simWireTargetsFromServoLeg(
            cal,
            leg,
            pending_targets_.leg_states[static_cast<std::size_t>(leg)],
            step.joint_targets[static_cast<std::size_t>(base + 0)],
            step.joint_targets[static_cast<std::size_t>(base + 1)],
            step.joint_targets[static_cast<std::size_t>(base + 2)]);
        physics_sim_joint_wire_mapping::simWireVelocitiesFromServoLeg(
            cal,
            leg,
            pending_targets_.leg_states[static_cast<std::size_t>(leg)],
            step.joint_target_velocities[static_cast<std::size_t>(base + 0)],
            step.joint_target_velocities[static_cast<std::size_t>(base + 1)],
            step.joint_target_velocities[static_cast<std::size_t>(base + 2)]);
    }

    using WallClock=std::chrono::steady_clock;
    native_exchange_timing_={};
    const auto step_started=interval_observation_source_?WallClock::now():WallClock::time_point{};
    if (::send(sock_, &step, physics_sim::kStepCommandBytes, 0) !=
        static_cast<ssize_t>(physics_sim::kStepCommandBytes)) {
        setLastError(BridgeError::TransportFailure, BridgeFailurePhase::CommandTransport);
        return false;
    }

    alignas(physics_sim::StateResponse) std::byte rsp_buf[sizeof(physics_sim::StateResponse)]{};
    if (!recvWithTimeout(rsp_buf, physics_sim::kStateResponseBytes, 500)) {
        if (logger_) {
            LOG_ERROR(logger_, "PhysicsSim: StateResponse timeout");
        }
        return false;
    }
    if(interval_observation_source_)native_exchange_timing_.step_us=
        std::chrono::duration<double,std::micro>(WallClock::now()-step_started).count();
    physics_sim::StateResponse rsp{};
    if (!physics_sim::tryDecodeStateResponse(rsp_buf, physics_sim::kStateResponseBytes, rsp)) {
        setLastError(BridgeError::ProtocolFailure, BridgeFailurePhase::CommandDecode);
        return false;
    }
    if (rsp.sequence_id != step.sequence_id) {
        setLastError(BridgeError::ProtocolFailure, BridgeFailurePhase::CommandDecode);
        return false;
    }

    {
        const std::lock_guard<std::mutex> lock(solver_telemetry_mutex_);
        PhysicsSimSolverTelemetry telemetry{};
        telemetry.status = rsp.solver_status;
        telemetry.failure_reason = rsp.solver_failure_reason;
        telemetry.iterations = rsp.solver_iterations;
        telemetry.primal_residual = rsp.solver_primal_residual;
        telemetry.dual_residual = rsp.solver_dual_residual;
        telemetry.complementarity_residual = rsp.solver_complementarity_residual;
        telemetry.ncp_dual_residual = rsp.solver_ncp_dual_residual;
        telemetry.ncp_complementarity_residual = rsp.solver_ncp_complementarity_residual;
        telemetry.cone_residual = rsp.solver_cone_residual;
        telemetry.compliant_projected_residual = rsp.solver_compliant_projected_residual;
        telemetry.peak_normal_impulse = rsp.solver_peak_normal_impulse;
        telemetry.peak_friction_impulse = rsp.solver_peak_friction_impulse;
        telemetry.sum_friction_impulse_world_x = rsp.solver_sum_friction_impulse_world_x;
        telemetry.sum_friction_impulse_world_z = rsp.solver_sum_friction_impulse_world_z;
        telemetry.sum_abs_friction_impulse_world_x = rsp.solver_sum_abs_friction_impulse_world_x;
        telemetry.sum_abs_friction_impulse_world_z = rsp.solver_sum_abs_friction_impulse_world_z;
        telemetry.sum_friction_impulse_world_y = rsp.solver_sum_friction_impulse_world_y;
        telemetry.contact_delta_vx = rsp.solver_contact_delta_vx;
        telemetry.contact_delta_vz = rsp.solver_contact_delta_vz;
        telemetry.leg_friction_impulse_world_x = rsp.solver_leg_friction_impulse_world_x;
        telemetry.leg_friction_impulse_world_z = rsp.solver_leg_friction_impulse_world_z;
        telemetry.leg_pinocchio_drift_tx = rsp.solver_leg_pinocchio_drift_tx;
        telemetry.leg_world_slip_tx = rsp.solver_leg_world_slip_tx;
        telemetry.leg_world_slip_ty = rsp.solver_leg_world_slip_ty;
        telemetry.leg_contact_count = rsp.solver_leg_contact_count;
        telemetry.leg_tibia_vx = rsp.solver_leg_tibia_vx;
        telemetry.leg_spin_vx = rsp.solver_leg_spin_vx;
        telemetry.leg_t0_x = rsp.solver_leg_t0_x;
        telemetry.leg_foot_vx = rsp.solver_leg_foot_vx;
        telemetry.leg_foot_x = rsp.solver_leg_foot_x;
        telemetry.leg_foot_pos_vx = rsp.solver_leg_foot_pos_vx;
        telemetry.leg_foot_vz = rsp.solver_leg_foot_vz;
        telemetry.leg_foot_z = rsp.solver_leg_foot_z;
        telemetry.leg_foot_pos_vz = rsp.solver_leg_foot_pos_vz;
        telemetry.peak_structural_impulse = rsp.solver_peak_structural_impulse;
        telemetry.peak_actuator_impulse = rsp.solver_peak_actuator_impulse;
        telemetry.peak_servo_torque_utilization = rsp.solver_peak_servo_torque_utilization;
        telemetry.preintegration_linear_speed = rsp.solver_preintegration_linear_speed;
        telemetry.preintegration_angular_speed = rsp.solver_preintegration_angular_speed;
        telemetry.chassis_preintegration_angular_speed =
            rsp.solver_chassis_preintegration_angular_speed;
        telemetry.max_link_preintegration_angular_speed =
            rsp.solver_max_link_preintegration_angular_speed;
        telemetry.speed_limit_frame = rsp.solver_speed_limit_frame;
        telemetry.speed_limit_support = rsp.solver_speed_limit_support;
        telemetry.max_contact_penetration = rsp.solver_max_contact_penetration;
        telemetry.mechanical_energy_delta = rsp.solver_mechanical_energy_delta;
        telemetry.actuator_work = rsp.solver_actuator_work;
        telemetry.dynamics_time_ms = rsp.solver_dynamics_time_ms;
        telemetry.contact_setup_time_ms = rsp.solver_contact_setup_time_ms;
        telemetry.collision_time_ms = rsp.solver_collision_time_ms;
        telemetry.constraint_assembly_time_ms = rsp.solver_constraint_assembly_time_ms;
        telemetry.delassus_time_ms = rsp.solver_delassus_time_ms;
        telemetry.admm_time_ms = rsp.solver_admm_time_ms;
        telemetry.integration_time_ms = rsp.solver_integration_time_ms;
        telemetry.total_step_time_ms = rsp.solver_total_step_time_ms;
        telemetry.admm_rho = rsp.solver_admm_rho;
        telemetry.delassus_condition_estimate = rsp.solver_delassus_condition_estimate;
        telemetry.contact_manifold_count = rsp.solver_contact_manifold_count;
        telemetry.contact_constraint_count = rsp.solver_contact_constraint_count;
        telemetry.warm_start_reset_count = rsp.solver_warm_start_reset_count;
        telemetry.retry_count = rsp.solver_retry_count;
        telemetry.rollback_count = rsp.solver_rollback_count;
        telemetry.held_state_count = rsp.solver_held_state_count;
        telemetry.unsupported_island_count = rsp.solver_unsupported_island_count;
        telemetry.worst_contact_id = rsp.solver_worst_contact_id;
        telemetry.contact_set_signature = rsp.solver_contact_set_signature;
        latest_solver_telemetry_ = telemetry;
    }

    // A held or unsupported solver state is deliberately not a valid sensor
    // sample.  Publishing the last-good pose as if it were fresh would let the
    // estimator and gait controller continue issuing motion commands through a
    // dynamics failure.  The runtime converts this failed read into bus/safety
    // handling while the simulator remains available for recovery.
    if (rsp.solver_status == physics_sim::SolverStatus::HeldLastGood
        || rsp.solver_status == physics_sim::SolverStatus::UnsupportedIsland) {
        setLastError(BridgeError::Unsupported, BridgeFailurePhase::CommandResponse);
        if (logger_) {
            LOG_WARN(logger_,
                     "PhysicsSim: rejecting solver state status=",
                     static_cast<int>(rsp.solver_status),
                     " rollback_count=",
                     rsp.solver_rollback_count);
        }
        return false;
    }

    {
        std::vector<PhysicsSimObstacleFootprint> footprints{};
        const std::size_t obstacle_count =
            std::min<std::size_t>(rsp.obstacle_count, rsp.obstacles.size());
        footprints.reserve(obstacle_count);
        for (std::size_t i = 0; i < obstacle_count; ++i) {
            footprints.push_back(obstacleFootprintToServer(rsp.obstacles[i]));
        }
        const std::lock_guard<std::mutex> lock(obstacle_mutex_);
        latest_obstacle_footprints_ = std::move(footprints);
    }

    out = RobotState{};
    out.estimation_evidence.simulated = true;
    out.timestamp_us = simulation_clock_ ? simulation_clock_->now() : now_us();
    out.sample_id = static_cast<std::uint64_t>(step.sequence_id);
    out.bus_ok = true;
    out.valid = true;
    out.has_valid_flag = true;
    out.has_body_twist_state = true;
    out.has_power_state = true;
    out.voltage = 12.0f;
    out.current = 1.0f;

    for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
        const ServoCalibration& cal = geometry.legGeometry[leg].servo;
        const int base = static_cast<int>(leg) * 3;
        bool stiffnessValid = true;
        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
            const double stiffness = rsp.actuator_stiffness_nm_per_rad[base + joint];
            out.joint_stiffness_nm_per_rad[leg][joint] = stiffness;
            stiffnessValid = stiffnessValid && std::isfinite(stiffness) && stiffness > 0.0;
        }
        out.joint_stiffness_valid[leg] = stiffnessValid;
        const float sim_c = rsp.joint_angles[static_cast<std::size_t>(base + 0)];
        const float sim_f = rsp.joint_angles[static_cast<std::size_t>(base + 1)];
        const float sim_t = rsp.joint_angles[static_cast<std::size_t>(base + 2)];

        out.leg_states[leg] =
            physics_sim_joint_wire_mapping::servoLegFromSimWireAngles(cal, leg, sim_c, sim_f, sim_t);
        const auto rates = physics_sim_joint_wire_mapping::servoRatesFromSimWire(cal,
            rsp.joint_velocities[static_cast<std::size_t>(base + 0)],
            rsp.joint_velocities[static_cast<std::size_t>(base + 1)],
            rsp.joint_velocities[static_cast<std::size_t>(base + 2)]);
        for (std::size_t joint = 0; joint < rates.size(); ++joint) {
            out.leg_states[leg].joint_state[joint].vel_radps = AngularRateRadPerSec{rates[joint]};
        }
        out.joint_state_quality[leg].position_valid = true;
        out.joint_state_quality[leg].velocity_valid = true;
        out.joint_state_quality[leg].source = JointStateSource::Simulated;
        out.joint_state_quality[leg].age_us = 0;
        out.joint_state_quality[leg].confidence = 1.0;
    }

    out.foot_plane_clearance_valid_mask = rsp.foot_plane_clearance_valid_mask;
    for (std::size_t i = 0; i < kNumLegs; ++i) {
        out.foot_contacts[i] = rsp.foot_contacts[i] != 0;
        out.foot_plane_clearance_m[i] = rsp.foot_plane_clearance_m[i];
    }
    out.has_foot_normal_impulse = rsp.solver_leg_normal_impulse_valid != 0;
    if (out.has_foot_normal_impulse) {
        for (std::size_t i = 0; i < kNumLegs; ++i) {
            out.foot_normal_impulse_ns[i] = rsp.solver_leg_normal_impulse[i];
        }
    }

    out.has_foot_contact_observation = true;

    imuSampleFromPhysicsStateResponse(rsp, out.timestamp_us, out.imu);
    out.has_imu = out.imu.valid;

    matrixLidarFromPhysicsStateResponse(rsp, out.timestamp_us, out);

    const Mat3d R_ws = frameSimToServer();
    const Mat3d R_sim = quatWxyzToMat3(
        rsp.body_orientation[0],
        rsp.body_orientation[1],
        rsp.body_orientation[2],
        rsp.body_orientation[3]);
    // Convert the sim-world rotation into server-world coordinates with a proper
    // change-of-basis: R_srv = C * R_sim * C^-1, where C maps sim vectors into
    // the server frame used by locomotion/navigation (+X forward, +Y left, +Z up).
    const Mat3d R_srv = matMul(R_ws, matMul(R_sim, matTranspose(R_ws)));
    out.body_twist_state.twist_pos_rad = matToRollPitchYawZyx(R_srv);
    if(interval_observation_source_){
        probabilistic_observer::NativeImuAcquisition a;
        a.native_sequence=rsp.sequence_id;a.clock_domain=interval_observation_source_->clockDomain();
        // Only the explicitly registered simulation clock defines acquisition.
        // Never back-date from the host receipt clock in the ordinary bridge.
        a.end_us=simulation_clock_?simulation_clock_->now().value:0;
        a.start_us=a.end_us>=5000?a.end_us-5000:0;a.delivered_us=a.end_us;
        a.valid=out.imu.valid&&std::abs(out.imu.integration_interval_s-.005)<1e-8;
        a.source=out.imu.source;a.op=out.imu.acceleration_operator;
        const auto rpy=matToRollPitchYawZyx(R_srv);const auto gyro=out.imu.gyro_radps.raw();
        a.rpy={rpy.x,rpy.y,rpy.z};a.gyro={gyro.x,gyro.y,gyro.z};
        a.specific_force={out.imu.accel_mps2.x,out.imu.accel_mps2.y,out.imu.accel_mps2.z};
        const auto gravity=simVecToServer(rsp.world_gravity[0],rsp.world_gravity[1],rsp.world_gravity[2]);
        a.world_gravity={gravity.x,gravity.y,gravity.z};
        if(interval_observation_source_->includesRangeFlow()){
            physics_sim::acquisition::Reply sensors;
            const auto sensor_started=WallClock::now();
            const bool received=collectIntervalSensors(rsp.sequence_id,sensors);
            native_exchange_timing_.sensor_us=std::chrono::duration<double,std::micro>(WallClock::now()-sensor_started).count();
            if(received)
                (void)interval_observation_source_->publishNativeAcquisition(a,sensors);
        }else (void)interval_observation_source_->publishNativeImu(a);
        // Optional observation failures cannot alter the base bus/control result.
    }

    // The IMU adapter already performs the axial-vector basis conversion and
    // world-to-body rotation. Keep both views of chassis rate identical.
    out.body_twist_state.twist_vel_radps = out.imu.gyro_radps;

    const Vec3 v_srv_world = simVecToServer(
        rsp.body_linear_velocity[0], rsp.body_linear_velocity[1], rsp.body_linear_velocity[2]);
    // Physics sim exposes world-frame chassis velocities. Convert them into the server body frame
    // so downstream foot planning can safely blend them with body-frame command twists.
    const Vec3 v_srv_body = matMulVec(matTranspose(R_srv), v_srv_world);
    out.body_twist_state.body_trans_mps = VelocityMps3{v_srv_body.x, v_srv_body.y, v_srv_body.z};

    const Vec3 p_srv = simVecToServer(rsp.body_position[0], rsp.body_position[1], rsp.body_position[2]);
    out.body_twist_state.body_trans_m = PositionM3{p_srv.x, p_srv.y, p_srv.z};

    const TimePointUs trace_now = out.timestamp_us;
    const double max_joint_vel_radps = maxAbsJointVelocityRadps(rsp);

    double max_foot_speed_mps = 0.0;
    for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
        // Use the FK Jacobian with the articulated-joint velocity reported by the simulator.
        // Differencing UDP response positions used the host sample interval (which can be far
        // shorter than the physics step) and manufactured multi-m/s spikes during packet bursts.
        max_foot_speed_mps = std::max(
            max_foot_speed_mps,
            vecNorm(computeFootVelocityInBodyFrame(out.leg_states[leg], geometry.legGeometry[leg])));
    }

    const bool motion_trace_ready = max_joint_vel_radps > 0.02 || max_foot_speed_mps > 0.002;
    const bool should_log_motion_trace =
        motion_trace_ready &&
        (last_motion_trace_log_us_.isZero() ||
         trace_now.value - last_motion_trace_log_us_.value >= 1000000ULL);
    if (should_log_motion_trace && logger_) {
        LOG_INFO(logger_,
                 "PhysicsSimBridge motion trace max_joint_vel_radps=",
                 max_joint_vel_radps,
                 " max_foot_speed_body_mps=",
                 max_foot_speed_mps,
                 " log_age_us=",
                 last_motion_trace_log_us_.isZero() ? 0ULL : (trace_now.value - last_motion_trace_log_us_.value));
        last_motion_trace_log_us_ = trace_now;
    }

    last_result_.error = BridgeError::None;
    return true;
}

std::optional<BridgeCommandResultMetadata> PhysicsSimBridge::last_bridge_result() const {
    return last_result_;
}

std::optional<PhysicsSimSolverTelemetry> PhysicsSimBridge::latestSolverTelemetry() const {
    const std::lock_guard<std::mutex> lock(solver_telemetry_mutex_);
    return latest_solver_telemetry_;
}

bool PhysicsSimBridge::latestSampleHealthyForAutomaticRecovery() const {
    const auto telemetry = latestSolverTelemetry();
    return telemetry.has_value() && telemetry->status == physics_sim::SolverStatus::Healthy;
}

std::vector<PhysicsSimObstacleFootprint> PhysicsSimBridge::latestObstacleFootprints() const {
    const std::lock_guard<std::mutex> lock(obstacle_mutex_);
    return latest_obstacle_footprints_;
}
