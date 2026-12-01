#include "geometry_profile_service.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <iomanip>
#include <optional>
#include <sstream>
#include <sys/stat.h>
#include <unistd.h>

namespace {

std::optional<HexapodGeometry> g_preview_geometry;
std::optional<HexapodGeometry> g_rollback_geometry;

bool isFinite(const Vec3& vec) {
    return std::isfinite(vec.x) && std::isfinite(vec.y) && std::isfinite(vec.z);
}

bool validateServoDirectionDynamics(const ServoDirectionDynamics& dynamics) {
    return std::isfinite(dynamics.tau_s) && std::isfinite(dynamics.vmax_radps) &&
           dynamics.tau_s >= 0.0 && dynamics.vmax_radps >= 0.0;
}

bool validateGeometry(const HexapodGeometry& geometry, std::string* error) {
    if (!std::isfinite(geometry.toBottom.value) || geometry.toBottom.value < 0.0) {
        if (error != nullptr) {
            *error = "geometry.toBottom must be finite and non-negative";
        }
        return false;
    }

    for (int leg = 0; leg < kNumLegs; ++leg) {
        const LegGeometry& leg_geometry = geometry.legGeometry[leg];
        if (!isFinite(leg_geometry.bodyCoxaOffset) ||
            !std::isfinite(leg_geometry.mountAngle.value)) {
            if (error != nullptr) {
                *error = "leg geometry positions/angles must be finite";
            }
            return false;
        }

        if (!std::isfinite(leg_geometry.coxaLength.value) ||
            !std::isfinite(leg_geometry.femurLength.value) ||
            !std::isfinite(leg_geometry.tibiaLength.value) ||
            leg_geometry.coxaLength.value < 0.0 ||
            leg_geometry.femurLength.value < 0.0 ||
            leg_geometry.tibiaLength.value < 0.0) {
            if (error != nullptr) {
                *error = "leg link lengths must be finite and non-negative";
            }
            return false;
        }

        const ServoCalibration& servo = leg_geometry.servo;
        if (!std::isfinite(servo.coxaOffset.value) ||
            !std::isfinite(servo.femurOffset.value) ||
            !std::isfinite(servo.tibiaOffset.value) ||
            !std::isfinite(servo.coxaSign) ||
            !std::isfinite(servo.femurSign) ||
            !std::isfinite(servo.tibiaSign)) {
            if (error != nullptr) {
                *error = "servo calibration values must be finite";
            }
            return false;
        }

        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
            const ServoJointDynamics& dynamics = leg_geometry.servoDynamics[joint];
            if (!validateServoDirectionDynamics(dynamics.positive_direction) ||
                !validateServoDirectionDynamics(dynamics.negative_direction)) {
                if (error != nullptr) {
                    *error = "servo dynamics limits must be finite and non-negative";
                }
                return false;
            }
        }
    }

    return true;
}

// Stored profiles must stay inside the same physical envelope as Geometry.*
// config values. Preview-only experiments retain their existing validation.
bool validateStoredGeometry(const HexapodGeometry& geometry, std::string* error) {
    if (!validateGeometry(geometry, error)) return false;
    const auto in = [](double value, double low, double high) {
        return value >= low && value <= high;
    };
    if (!in(geometry.toBottom.value, 0.005, 0.30)) {
        if (error) *error = "stored body-to-bottom value is outside config bounds";
        return false;
    }
    for (int index = 0; index < kNumLegs; ++index) {
        const auto& leg = geometry.legGeometry[index];
        const auto& servo = leg.servo;
        if (static_cast<int>(leg.legID) != index ||
            !in(leg.bodyCoxaOffset.x, -0.30, 0.30) ||
            !in(leg.bodyCoxaOffset.y, -0.30, 0.30) ||
            !in(leg.bodyCoxaOffset.z, -0.30, 0.30) ||
            !in(leg.mountAngle.value, -2.0 * kPi, 2.0 * kPi) ||
            !in(leg.coxaLength.value, 0.005, 0.30) ||
            !in(leg.femurLength.value, 0.005, 0.30) ||
            !in(leg.tibiaLength.value, 0.005, 0.40) ||
            !in(servo.coxaOffset.value, -kPi, kPi) ||
            !in(servo.femurOffset.value, -kPi, kPi) ||
            !in(servo.tibiaOffset.value, -kPi, kPi) ||
            !in(servo.coxaSign, -1.0, 1.0) ||
            !in(servo.femurSign, -1.0, 1.0) ||
            !in(servo.tibiaSign, -1.0, 1.0)) {
            if (error) *error = "stored leg geometry is outside config bounds or wire order";
            return false;
        }
        for (const auto& joint : leg.servoDynamics) {
            if (!in(joint.positive_direction.tau_s, 0.0, 2.0) ||
                !in(joint.negative_direction.tau_s, 0.0, 2.0) ||
                !in(joint.positive_direction.vmax_radps, 0.0, 30.0) ||
                !in(joint.negative_direction.vmax_radps, 0.0, 30.0)) {
                if (error) *error = "stored servo dynamics are outside config bounds";
                return false;
            }
        }
    }
    return true;
}

constexpr const char* kProfileMagic = "HEXAPOD_GEOMETRY_PROFILE_V1";
constexpr std::size_t kMaxProfileBytes = 16 * 1024;

std::string serializeProfile(const HexapodGeometry& geometry) {
    std::ostringstream out;
    out << std::setprecision(17) << kProfileMagic << '\n'
        << "BODY_TO_BOTTOM_M " << geometry.toBottom.value << '\n';
    for (int index = 0; index < kNumLegs; ++index) {
        const auto& leg = geometry.legGeometry[index];
        const auto& servo = leg.servo;
        out << "LEG " << index << ' ' << static_cast<int>(leg.legID)
            << ' ' << leg.bodyCoxaOffset.x << ' ' << leg.bodyCoxaOffset.y
            << ' ' << leg.bodyCoxaOffset.z << ' ' << leg.mountAngle.value
            << ' ' << leg.coxaLength.value << ' ' << leg.femurLength.value
            << ' ' << leg.tibiaLength.value
            << ' ' << servo.coxaOffset.value << ' ' << servo.femurOffset.value
            << ' ' << servo.tibiaOffset.value
            << ' ' << servo.coxaSign << ' ' << servo.femurSign
            << ' ' << servo.tibiaSign;
        for (const auto& joint : leg.servoDynamics) {
            out << ' ' << joint.positive_direction.tau_s
                << ' ' << joint.positive_direction.vmax_radps
                << ' ' << joint.negative_direction.tau_s
                << ' ' << joint.negative_direction.vmax_radps;
        }
        out << '\n';
    }
    out << "END\n";
    return out.str();
}

bool parseProfile(const std::string& contents, HexapodGeometry& geometry,
                  std::string* error) {
    std::istringstream in(contents);
    std::string marker;
    if (!(in >> marker) || marker != kProfileMagic ||
        !(in >> marker) || marker != "BODY_TO_BOTTOM_M" ||
        !(in >> geometry.toBottom.value)) {
        if (error) *error = "invalid geometry profile header or schema version";
        return false;
    }
    for (int index = 0; index < kNumLegs; ++index) {
        auto& leg = geometry.legGeometry[index];
        auto& servo = leg.servo;
        int wire_index = -1;
        int leg_id = -1;
        if (!(in >> marker >> wire_index >> leg_id) || marker != "LEG" ||
            wire_index != index || leg_id != index ||
            !(in >> leg.bodyCoxaOffset.x >> leg.bodyCoxaOffset.y
              >> leg.bodyCoxaOffset.z >> leg.mountAngle.value
              >> leg.coxaLength.value >> leg.femurLength.value
              >> leg.tibiaLength.value >> servo.coxaOffset.value
              >> servo.femurOffset.value >> servo.tibiaOffset.value
              >> servo.coxaSign >> servo.femurSign >> servo.tibiaSign)) {
            if (error) *error = "invalid or out-of-order geometry leg row";
            return false;
        }
        leg.legID = static_cast<LegID>(leg_id);
        for (auto& joint : leg.servoDynamics) {
            if (!(in >> joint.positive_direction.tau_s
                  >> joint.positive_direction.vmax_radps
                  >> joint.negative_direction.tau_s
                  >> joint.negative_direction.vmax_radps)) {
                if (error) *error = "incomplete servo dynamics row";
                return false;
            }
        }
    }
    if (!(in >> marker) || marker != "END" || (in >> marker)) {
        if (error) *error = "geometry profile has missing or extra data";
        return false;
    }
    return validateStoredGeometry(geometry, error);
}

bool writeSnapshot(const std::string& path, const std::string& contents,
                   std::string* error) {
    const std::filesystem::path target(path);
    std::error_code path_error;
    if (!target.is_absolute() || target.filename().empty() ||
        !std::filesystem::is_directory(target.parent_path(), path_error)) {
        if (error) *error = "snapshot path needs an existing absolute parent directory";
        return false;
    }
    std::string temporary = (target.parent_path() / ".hexapod-profile-XXXXXX").string();
    const int descriptor = ::mkstemp(temporary.data());
    if (descriptor < 0) {
        if (error) *error = std::string("cannot create profile temporary file: ") + std::strerror(errno);
        return false;
    }
    bool ok = ::fchmod(descriptor, 0600) == 0;
    int failure_errno = ok ? 0 : errno;
    std::size_t offset = 0;
    while (ok && offset < contents.size()) {
        const ssize_t count = ::write(descriptor, contents.data() + offset,
                                      contents.size() - offset);
        if (count <= 0) {
            if (count < 0 && errno == EINTR) continue;
            ok = false;
            failure_errno = count == 0 ? EIO : errno;
            break;
        }
        offset += static_cast<std::size_t>(count);
    }
    if (ok && ::fsync(descriptor) != 0) {
        ok = false;
        failure_errno = errno;
    }
    if (::close(descriptor) != 0 && ok) {
        ok = false;
        failure_errno = errno;
    }
    // link() is atomic and refuses an existing destination, unlike rename().
    if (ok && ::link(temporary.c_str(), path.c_str()) != 0) {
        ok = false;
        failure_errno = errno;
    }
    ::unlink(temporary.c_str());
    if (!ok) {
        if (error) *error = std::string("cannot save immutable profile: ") +
                            std::strerror(failure_errno);
        return false;
    }
    const int parent = ::open(target.parent_path().c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (parent < 0) {
        if (error) *error = "profile created, but directory durability could not be confirmed";
        return false;
    }
    const bool durable = ::fsync(parent) == 0;
    ::close(parent);
    if (!durable && error) {
        *error = "profile created, but directory durability could not be confirmed";
    }
    return durable;
}

bool readSnapshot(const std::string& path, std::string& contents,
                  std::string* error) {
    const int descriptor = ::open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (descriptor < 0) {
        if (error) *error = "cannot open geometry profile";
        return false;
    }
    struct stat info{};
    bool ok = ::fstat(descriptor, &info) == 0 && S_ISREG(info.st_mode) &&
              info.st_size >= 0 && info.st_size <= static_cast<off_t>(kMaxProfileBytes);
    char buffer[4096];
    while (ok) {
        const ssize_t count = ::read(descriptor, buffer, sizeof(buffer));
        if (count < 0 && errno == EINTR) continue;
        if (count < 0) ok = false;
        if (count <= 0) break;
        contents.append(buffer, static_cast<std::size_t>(count));
        if (contents.size() > kMaxProfileBytes) ok = false;
    }
    ::close(descriptor);
    if (!ok && error) *error = "invalid, oversized or unreadable geometry profile";
    return ok;
}

} // namespace

namespace geometry_profile_service {

bool preview(const HexapodGeometry& candidate, std::string* error) {
    if (!validateGeometry(candidate, error)) {
        return false;
    }
    g_preview_geometry = candidate;
    return true;
}

bool apply(std::string* error) {
    if (!g_preview_geometry.has_value()) {
        if (error != nullptr) {
            *error = "cannot apply geometry profile without an active preview";
        }
        return false;
    }

    g_rollback_geometry = geometry_config::kHexapodGeometry;
    geometry_config::kHexapodGeometry = *g_preview_geometry;
    g_preview_geometry.reset();
    return true;
}

bool rollback(std::string* error) {
    if (g_rollback_geometry.has_value()) {
        geometry_config::kHexapodGeometry = *g_rollback_geometry;
        g_rollback_geometry.reset();
        g_preview_geometry.reset();
        return true;
    }

    if (g_preview_geometry.has_value()) {
        g_preview_geometry.reset();
        return true;
    }

    if (error != nullptr) {
        *error = "cannot rollback geometry profile without a preview or applied snapshot";
    }
    return false;
}

bool persist(std::string* error) {
    if (error != nullptr) {
        *error = "persist requires an explicit new absolute snapshot path";
    }
    return false;
}

bool persist(const std::string& path, std::string* error) {
    const auto& geometry = geometry_config::kHexapodGeometry;
    if (!validateStoredGeometry(geometry, error)) return false;
    return writeSnapshot(path, serializeProfile(geometry), error);
}

bool loadPreview(const std::string& path, std::string* error) {
    std::string contents;
    if (!readSnapshot(path, contents, error)) return false;
    HexapodGeometry geometry{};
    if (!parseProfile(contents, geometry, error)) return false;
    return preview(geometry, error);
}

const HexapodGeometry* previewSnapshot() {
    if (!g_preview_geometry.has_value()) {
        return nullptr;
    }
    return &(*g_preview_geometry);
}

} // namespace geometry_profile_service
