#pragma once

#include "physics_sim_protocol.hpp"
#include "types.hpp"

/** Ideal sim IMU: body-axis gyro and specific force a_sensor - gravity.
 *  Angular velocity uses the axial-vector sign of the established reflected basis.
 *  sensor_offset_body_m is measured from the chassis COM, in server body axes;
 *  the built-in virtual sensor is at COM by default. Acceleration is based on
 *  the completed physics interval; snapshots/partial/invalid samples are rejected.
 *  Tags the COM world-mean/endpoint-body operator and actual interval duration.
 *  Nonzero lever-arm endpoint approximations carry a DIFFERENT operator tag.
 *  No noise, bias, delay or independently qualified physical mounting is implied.
 */
void imuSampleFromPhysicsStateResponse(const physics_sim::StateResponse& rsp,
                                      TimePointUs timestamp_us,
                                      ImuSample& out,
                                      const Vec3& sensor_offset_body_m = Vec3{});

/** Server body-axis angular velocity -> sim WORLD angular velocity for corrections. */
Vec3 physicsSimWorldAngularVelocity(const Mat3& server_body_to_world,
                                   const AngularVelocityRadPerSec3& body_rate);
