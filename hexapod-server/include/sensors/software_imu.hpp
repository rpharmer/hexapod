#pragma once

#include "types.hpp"

/**
 * If `raw` has no IMU sample but `est` has a contact-plane body estimate (`has_body_twist_state`),
 * fills `est.imu` with synthetic specific-force (1g rotated by estimated roll/pitch/yaw) and
 * body-axis angular rate converted from the plane's Euler finite differences.
 * This remains a proxy, not independent gyro or heading evidence. Leaves `est` unchanged when
 * `raw.has_imu` is already true.
 */
void fillSoftwareImuIfNoHardware(const RobotState& raw, RobotState& est);
