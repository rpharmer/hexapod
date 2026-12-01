// Offline search: among joint commands inside one servo rate box, does any
// raise predicted foot clearance more than the command that was issued?
// The plant is the free critically damped servo. Contact force is not in
// this model, so a gain here is an upper bound.

#include "geometry_config.hpp"
#include "hexapod_dynamics_constants.hpp"
#include "leg_fk.hpp"
#include "types.hpp"

#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

namespace {

constexpr double kDt = 0.005;
constexpr double kHoldS = 0.040;
constexpr double kSphereR = 0.018;
constexpr int kGrid = 5;

struct JointSample {
    int leg = 0;
    double body_z = 0.0;
    double pitch = 0.0;
    double previous[3]{};
    double measured[3]{};
    double issued[3]{};
};

LegState legFrom(const double q[3]) {
    LegState state{};
    for (int joint = 0; joint < 3; ++joint) {
        state.joint_state[joint].pos_rad = AngleRad{q[joint]};
    }
    return state;
}

void integrate(double q[3], double qd[3], const double command[3], const double seconds) {
    const double wn = hexapod_dynamics::kServoOmegaN;
    const double zeta = hexapod_dynamics::kServoZeta;
    const int steps = std::max(1, static_cast<int>(std::lround(seconds / 0.0005)));
    const double dt = seconds / static_cast<double>(steps);
    for (int step = 0; step < steps; ++step) {
        for (int joint = 0; joint < 3; ++joint) {
            const double acc = wn * wn * (command[joint] - q[joint]) - 2.0 * zeta * wn * qd[joint];
            qd[joint] += acc * dt;
            q[joint] += qd[joint] * dt;
        }
    }
}

double worldClearance(const LegGeometry& geometry, const double q[3], const double body_z, const double pitch) {
    LegFK fk;
    const Vec3 foot = fk.footInBodyFrame(legFrom(q), geometry).pos_body_m;
    const double c = std::cos(pitch);
    const double s = std::sin(pitch);
    const double world_z = body_z + (-s * foot.x + c * foot.z);
    return world_z - kSphereR;
}

Vec3 bodyFoot(const LegGeometry& geometry, const double q[3]) {
    LegFK fk;
    return fk.footInBodyFrame(legFrom(q), geometry).pos_body_m;
}

struct Outcome {
    double clearance_m = 0.0;
    double xy_m = 0.0;
    double command[3]{};
};

Outcome predict(const LegGeometry& geometry, const JointSample& sample, const double command[3]) {
    double q[3];
    double qd[3]{};
    for (int joint = 0; joint < 3; ++joint) {
        q[joint] = sample.measured[joint];
    }
    integrate(q, qd, command, kHoldS);
    const Vec3 foot = bodyFoot(geometry, q);
    double issued_q[3];
    double issued_qd[3]{};
    for (int joint = 0; joint < 3; ++joint) {
        issued_q[joint] = sample.measured[joint];
    }
    integrate(issued_q, issued_qd, sample.issued, kHoldS);
    const Vec3 issued_foot = bodyFoot(geometry, issued_q);
    Outcome out{};
    out.clearance_m = worldClearance(geometry, q, sample.body_z, sample.pitch);
    out.xy_m = std::hypot(foot.x - issued_foot.x, foot.y - issued_foot.y);
    for (int joint = 0; joint < 3; ++joint) {
        out.command[joint] = command[joint];
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cout << "clearance command search idle (pass a sample file to score a miss)\n";
        return EXIT_SUCCESS;
    }
    std::ifstream in(argv[1]);
    if (!in) {
        std::cerr << "FAIL: cannot read " << argv[1] << '\n';
        return EXIT_FAILURE;
    }
    const HexapodGeometry geometry = defaultHexapodGeometry();
    const double max_step = hexapod_dynamics::kServoNoLoadSpeedRadPerSec * kDt;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        JointSample sample{};
        std::istringstream row(line);
        row >> sample.leg >> sample.body_z >> sample.pitch;
        for (double& value : sample.previous) {
            row >> value;
        }
        for (double& value : sample.measured) {
            row >> value;
        }
        for (double& value : sample.issued) {
            row >> value;
        }
        if (!row) {
            std::cerr << "FAIL: bad sample row\n";
            return EXIT_FAILURE;
        }
        const LegGeometry& leg = geometry.legGeometry[sample.leg];
        const double measured_now_mm = 1e3 * worldClearance(leg, sample.measured, sample.body_z, sample.pitch);
        const Outcome issued = predict(leg, sample, sample.issued);
        std::cout << "leg=" << sample.leg << " measured_now_mm=" << measured_now_mm << "\n";
        Outcome best = issued;
        int considered = 0;
        for (int i = 0; i < kGrid; ++i) {
            for (int j = 0; j < kGrid; ++j) {
                for (int k = 0; k < kGrid; ++k) {
                    const double scale[3] = {
                        -1.0 + 2.0 * static_cast<double>(i) / (kGrid - 1),
                        -1.0 + 2.0 * static_cast<double>(j) / (kGrid - 1),
                        -1.0 + 2.0 * static_cast<double>(k) / (kGrid - 1),
                    };
                    double command[3];
                    for (int joint = 0; joint < 3; ++joint) {
                        command[joint] = sample.previous[joint] + scale[joint] * max_step;
                    }
                    const Outcome candidate = predict(leg, sample, command);
                    ++considered;
                    if (candidate.clearance_m > best.clearance_m) {
                        best = candidate;
                    }
                }
            }
        }
        const double gain_mm = 1e3 * (best.clearance_m - issued.clearance_m);
        std::cout << std::setprecision(6)
                  << "leg=" << sample.leg
                  << " issued_clearance_mm=" << 1e3 * issued.clearance_m
                  << " best_clearance_mm=" << 1e3 * best.clearance_m
                  << " gain_mm=" << gain_mm
                  << " xy_mm=" << 1e3 * best.xy_m
                  << " box=" << considered
                  << " hold_s=" << kHoldS
                  << "\n";
    }
    return EXIT_SUCCESS;
}
