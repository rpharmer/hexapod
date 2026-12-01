// Versioned observation-only copy of the frozen block-v1 processing kernel.
// Original files/qualification remain immutable. Only namespaces are relocated;
// historical test-local comments below describe the preserved synthetic scope.
#pragma once

#include "relative_navigation_covariance.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace practical_observation_v1::joint {
constexpr size_t kInputs = 18;
constexpr size_t kSegmentInputs = 8, kMaxSegments = 16;
constexpr size_t kDerivatives = kInputs + kSegmentInputs * kMaxSegments;
using Vector = std::array<double, 3>;
using Covariance = std::array<Vector, 3>;
using InputVector = std::array<double, kInputs>;
using InputCovariance = std::array<InputVector, kInputs>;
enum Input : size_t {
    Range, Roll, Pitch, Yaw, GyroX, GyroY, GyroZ, VerticalVelocity,
    FlowX, FlowY, ScaleX, ScaleY, SonarX, SonarY, SonarZ, CameraX, CameraY, CameraZ
};

// A packet's common uncertainty can include persistent calibration and shared
// gyro/attitude/range errors. Cross-packet independence is NOT assumed by CI.
// Each exposure segment describes an observed context at its midpoint. Its
// local covariance is separate from the bundle-common calibration/noise law.
// Common and local error groups must be independent for the sum below to apply.
struct Segment {
    uint32_t duration_us{10000};
    std::array<double, 8> offset{}; // range, RPY, gyro XYZ, world vertical velocity
    std::array<std::array<double, 8>, 8> covariance{};
};
struct Bundle {
    InputVector mean{};
    InputCovariance covariance{};
    Vector sonar_axis{0, 0, -1}, camera_x{1, 0, 0}, camera_y{0, -1, 0};
    std::array<Segment, 16> segments{};
    size_t segment_count{1};
    // Common input errors and segment-local errors are declared independent.
    // Within the local group either independence is known, or a conservative
    // Cauchy bound covers arbitrary cross-segment error correlation.
    bool independent_segment_errors{false};
    uint64_t sequence{}, exposure_end_us{}, epoch{};
};
struct Observation {
    Vector mean{}; // exposure-mean clearance, constant-world-planar-velocity fit
    Covariance covariance{};
    std::array<InputVector, 3> jacobian{};
    std::array<std::array<std::array<double, kSegmentInputs>, kMaxSegments>, 3> segment_jacobian{};
    uint64_t sequence{}, time_us{}, epoch{};
    uint32_t exposure_us{};
    bool valid{};
    const char* reason{"uninitialized"};
};

namespace detail {
// Forward automatic derivatives keep the shared-input Jacobian exact for the
// nominal geometry; the resulting Gaussian covariance is still LOCAL/linearized.
struct Dual {
    double value{};
    std::array<double, kDerivatives> derivative{};
    Dual() = default;
    Dual(double x) : value(x) {}
};
inline Dual operator+(const Dual& a, const Dual& b) {
    Dual c(a.value + b.value);
    for (size_t i = 0; i < kDerivatives; ++i) c.derivative[i] = a.derivative[i] + b.derivative[i];
    return c;
}
inline Dual operator-(const Dual& a, const Dual& b) {
    Dual c(a.value - b.value);
    for (size_t i = 0; i < kDerivatives; ++i) c.derivative[i] = a.derivative[i] - b.derivative[i];
    return c;
}
inline Dual operator*(const Dual& a, const Dual& b) {
    Dual c(a.value * b.value);
    for (size_t i = 0; i < kDerivatives; ++i) c.derivative[i] = a.derivative[i] * b.value + a.value * b.derivative[i];
    return c;
}
inline Dual operator/(const Dual& a, const Dual& b) {
    Dual c(a.value / b.value);
    for (size_t i = 0; i < kDerivatives; ++i)
        c.derivative[i] = (a.derivative[i] - c.value * b.derivative[i]) / b.value;
    return c;
}
inline Dual sine(const Dual& a) {
    Dual c(std::sin(a.value));
    for (size_t i = 0; i < kDerivatives; ++i) c.derivative[i] = std::cos(a.value) * a.derivative[i];
    return c;
}
inline Dual cosine(const Dual& a) {
    Dual c(std::cos(a.value));
    for (size_t i = 0; i < kDerivatives; ++i) c.derivative[i] = -std::sin(a.value) * a.derivative[i];
    return c;
}
using DVector = std::array<Dual, 3>;
inline Dual dot(const DVector& a, const DVector& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline DVector cross(const DVector& a, const DVector& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline DVector constants(const Vector& a) { return {a[0], a[1], a[2]}; }
inline DVector rotate(const DVector& v, const Dual& r, const Dual& p, const Dual& y) {
    const auto cr = cosine(r), sr = sine(r), cp = cosine(p), sp = sine(p), cy = cosine(y), sy = sine(y);
    const DVector rx{v[0], cr * v[1] - sr * v[2], sr * v[1] + cr * v[2]};
    const DVector ry{cp * rx[0] + sp * rx[2], rx[1], Dual(0) - sp * rx[0] + cp * rx[2]};
    return {cy * ry[0] - sy * ry[1], sy * ry[0] + cy * ry[1], ry[2]};
}
inline bool unit(const Vector& a) {
    double norm = 0;
    for (double x : a) { if (!std::isfinite(x)) return false; norm += x * x; }
    return std::abs(norm - 1) < 1e-10;
}
} // namespace detail

// Positive-definite 3x3 inverse via Cholesky solves. No ridge or variance repair.
inline bool inverse(const Covariance& c, Covariance& result) {
    Covariance l{};
    for (size_t i = 0; i < 3; ++i) for (size_t j = 0; j <= i; ++j) {
        if (!std::isfinite(c[i][j]) || !std::isfinite(c[j][i]) || std::abs(c[i][j] - c[j][i]) > 1e-12) return false;
        double value = c[i][j];
        for (size_t k = 0; k < j; ++k) value -= l[i][k] * l[j][k];
        if (i == j) {
            if (!(value > 0) || !std::isfinite(value)) return false;
            l[i][j] = std::sqrt(value);
        } else l[i][j] = value / l[j][j];
    }
    Covariance candidate{};
    for (size_t column = 0; column < 3; ++column) {
        Vector y{}, x{};
        for (size_t i = 0; i < 3; ++i) {
            double value = i == column ? 1 : 0;
            for (size_t j = 0; j < i; ++j) value -= l[i][j] * y[j];
            y[i] = value / l[i][i];
        }
        for (int i = 2; i >= 0; --i) {
            double value = y[size_t(i)];
            for (size_t j = size_t(i) + 1; j < 3; ++j) value -= l[j][size_t(i)] * x[j];
            x[size_t(i)] = value / l[size_t(i)][size_t(i)];
        }
        for (size_t i = 0; i < 3; ++i) {
            if (!std::isfinite(x[i])) return false;
            candidate[i][column] = x[i];
        }
    }
    for (size_t i = 0; i < 3; ++i) for (size_t j = i + 1; j < 3; ++j)
        candidate[i][j] = candidate[j][i] = .5 * (candidate[i][j] + candidate[j][i]);
    result = candidate;
    return true;
}

// Shared algebra only. The named wrappers distinguish actual sonar range from
// already-estimated body-origin ground clearance; their uncertainty is not
// interchangeable. Existing project(Bundle) retains its original contract.
enum class ClearanceInput { SonarRange, BodyOriginHeight };
inline Observation projectGeometry(const Bundle& b, ClearanceInput clearance) {
    using namespace detail;
    Observation out;
    const auto reject = [&](const char* reason) { Observation bad; bad.reason = reason; return bad; };
    if (!b.sequence || !b.segment_count || b.segment_count > 16) return reject("invalid_identity_or_segments");
    if (!unit(b.sonar_axis) || !unit(b.camera_x) || !unit(b.camera_y)) return reject("invalid_mount");
    double orthogonal = 0;
    for (size_t i = 0; i < 3; ++i) orthogonal += b.camera_x[i] * b.camera_y[i];
    if (std::abs(orthogonal) > 1e-10) return reject("invalid_mount");
    std::array<Dual, kInputs> x;
    for (size_t i = 0; i < kInputs; ++i) {
        if (!std::isfinite(b.mean[i]) || b.covariance[i][i] < 0) return reject("invalid_input");
        x[i] = b.mean[i]; x[i].derivative[i] = 1;
    }
    if (!practical_observation_v1::covariance_detail::covariancePsd(b.covariance, kInputs)) return reject("invalid_covariance");
    if (!(b.mean[ScaleX] >= .25 && b.mean[ScaleX] <= 4 && b.mean[ScaleY] >= .25 && b.mean[ScaleY] <= 4))
        return reject("invalid_scale");
    uint64_t duration = 0;
    for (size_t k = 0; k < b.segment_count; ++k) {
        if (!b.segments[k].duration_us) return reject("invalid_exposure");
        duration += b.segments[k].duration_us;
        for (double value : b.segments[k].offset) if (!std::isfinite(value)) return reject("invalid_exposure");
        for (size_t i = 0; i < kSegmentInputs; ++i)
            if (b.segments[k].covariance[i][i] < 0) return reject("invalid_segment_covariance");
        if (!practical_observation_v1::covariance_detail::covariancePsd(b.segments[k].covariance, kSegmentInputs))
            return reject("invalid_segment_covariance");
    }
    if (duration > 40000 || b.exposure_end_us <= duration) return reject("invalid_exposure");
    const auto sx = constants(b.camera_x), sy = constants(b.camera_y), sb = cross(sx, sy);
    const auto sonar = constants(b.sonar_axis);
    const DVector rs{x[SonarX], x[SonarY], x[SonarZ]}, rc{x[CameraX], x[CameraY], x[CameraZ]};
    Dual h_mean, a00, a01, a10, a11, cx, cy;
    for (size_t k = 0; k < b.segment_count; ++k) {
        const auto& s = b.segments[k];
        std::array<Dual, kSegmentInputs> offset;
        for (size_t i = 0; i < kSegmentInputs; ++i) {
            offset[i] = s.offset[i]; offset[i].derivative[kInputs + k * kSegmentInputs + i] = 1;
        }
        const Dual range = x[Range] + offset[0], r = x[Roll] + offset[1], p = x[Pitch] + offset[2], yaw = x[Yaw] + offset[3];
        const DVector gyro{x[GyroX] + offset[4], x[GyroY] + offset[5], x[GyroZ] + offset[6]};
        if (std::abs(r.value) > .35 || std::abs(p.value) > .35 ||
            dot(gyro, gyro).value > .25 || !(range.value > .02 && range.value <= 6)) return reject("motion_envelope");
        const auto wz = rotate(sonar, r, p, yaw), wb = rotate(sb, r, p, yaw);
        if (!(wz[2].value < -std::cos(.35) && wb[2].value < -std::cos(.35))) return reject("beam_not_downward");
        const auto mount_s = rotate(rs, r, p, yaw), mount_c = rotate(rc, r, p, yaw);
        const Dual h = clearance == ClearanceInput::SonarRange
            ? Dual(0) - mount_s[2] - range * wz[2] : range;
        if (!(h.value >= .05 && h.value <= .35)) return reject("clearance_envelope");
        const Dual depth = (Dual(0) - h - mount_c[2]) / wb[2];
        if (!(depth.value > .08 && depth.value <= 6)) return reject("flow_depth_envelope");
        const auto wx = rotate(sx, r, p, yaw), wy = rotate(sy, r, p, yaw);
        const auto spin = cross(gyro, sb), lever = cross(gyro, rc);
        const Dual vertical = x[VerticalVelocity] + offset[7];
        const double weight = double(s.duration_us) / double(duration);
        h_mean = h_mean + weight * h;
        a00 = a00 + weight * wx[0] / depth; a01 = a01 + weight * wx[1] / depth;
        a10 = a10 + weight * wy[0] / depth; a11 = a11 + weight * wy[1] / depth;
        cx = cx + weight * (dot(spin, sx) + (dot(lever, sx) + wx[2] * vertical) / depth);
        cy = cy + weight * (dot(spin, sy) + (dot(lever, sy) + wy[2] * vertical) / depth);
    }
    const Dual determinant = a00 * a11 - a01 * a10;
    if (!std::isfinite(determinant.value) || std::abs(determinant.value) < 1e-6) return reject("singular_projection");
    const Dual zx = x[FlowX] * x[ScaleX] - cx, zy = x[FlowY] * x[ScaleY] - cy;
    const std::array<Dual, 3> output{h_mean, (a11 * zx - a01 * zy) / determinant, (a00 * zy - a10 * zx) / determinant};
    if (std::hypot(output[1].value, output[2].value) > .25) return reject("velocity_envelope");
    for (size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(output[i].value)) return reject("projection_nonfinite");
        out.mean[i] = output[i].value;
        for (size_t k = 0; k < kInputs; ++k) out.jacobian[i][k] = output[i].derivative[k];
        for (size_t k = 0; k < b.segment_count; ++k) for (size_t m = 0; m < kSegmentInputs; ++m) {
            out.segment_jacobian[i][k][m] = output[i].derivative[kInputs + k * kSegmentInputs + m];
            if (!std::isfinite(out.segment_jacobian[i][k][m])) return reject("jacobian_nonfinite");
        }
        for (double j : out.jacobian[i]) if (!std::isfinite(j)) return reject("jacobian_nonfinite");
    }
    std::array<InputVector, 3> jc{};
    for (size_t i = 0; i < 3; ++i) for (size_t j = 0; j < kInputs; ++j)
        for (size_t k = 0; k < kInputs; ++k) jc[i][j] += out.jacobian[i][k] * b.covariance[k][j];
    for (size_t i = 0; i < 3; ++i) for (size_t j = i; j < 3; ++j) {
        for (size_t k = 0; k < kInputs; ++k) out.covariance[i][j] += jc[i][k] * out.jacobian[j][k];
        out.covariance[j][i] = out.covariance[i][j];
    }
    const double local_factor = b.independent_segment_errors ? 1 : double(b.segment_count);
    for (size_t i = 0; i < 3; ++i) for (size_t j = i; j < 3; ++j) {
        double local = 0;
        for (size_t k = 0; k < b.segment_count; ++k) for (size_t a = 0; a < kSegmentInputs; ++a)
            for (size_t c = 0; c < kSegmentInputs; ++c)
                local += out.segment_jacobian[i][k][a] * b.segments[k].covariance[a][c] * out.segment_jacobian[j][k][c];
        out.covariance[i][j] += local_factor * local;
        out.covariance[j][i] = out.covariance[i][j];
    }
    Covariance check{};
    if (!inverse(out.covariance, check)) return reject("output_covariance_singular");
    out.sequence = b.sequence; out.epoch = b.epoch;
    out.exposure_us = uint32_t(duration); out.time_us = b.exposure_end_us - duration / 2;
    out.valid = true; out.reason = "local_joint_exposure_observation";
    return out;
}

inline Observation project(const Bundle& b) {
    return projectGeometry(b, ClearanceInput::SonarRange);
}

inline bool intersect(const Vector& a, const Covariance& ca, const Vector& b, const Covariance& cb,
                      Vector& mean, Covariance& covariance) {
    Covariance ia{}, ib{}, information{}, result{};
    if (!inverse(ca, ia) || !inverse(cb, ib)) return false;
    Vector rhs{}, candidate{};
    for (size_t i = 0; i < 3; ++i) for (size_t j = 0; j < 3; ++j) {
        if (!std::isfinite(a[j]) || !std::isfinite(b[j])) return false;
        information[i][j] = .5 * ia[i][j] + .5 * ib[i][j];
        rhs[i] += .5 * ia[i][j] * a[j] + .5 * ib[i][j] * b[j];
    }
    if (!inverse(information, result)) return false;
    for (size_t i = 0; i < 3; ++i) for (size_t j = 0; j < 3; ++j) candidate[i] += result[i][j] * rhs[j];
    for (double value : candidate) if (!std::isfinite(value)) return false;
    mean = candidate; covariance = result;
    return true;
}
} // namespace practical_observation_v1::joint
