// Replay a saved physics cutpoint and the servo commands that followed it.
// Prints each leg's minimum collision-sphere clearance. No controller change.

#include "minphys3d/demo/hexapod_scene.hpp"
#include "minphys3d/demo/pinocchio_hexapod.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace minphys3d;
using namespace minphys3d::demo;

std::array<std::uint32_t, 18> SceneJointOrder(const HexapodSceneObjects& scene) {
    std::array<std::uint32_t, 18> ids{};
    std::size_t out = 0;
    for (const LegLinkIds& leg : scene.legs) {
        ids[out++] = leg.bodyToCoxaJoint;
        ids[out++] = leg.coxaToFemurJoint;
        ids[out++] = leg.femurToTibiaJoint;
    }
    return ids;
}

bool loadFile(const char* path, std::string& out) {
    std::ifstream in(path);
    if (!in) {
        return false;
    }
    std::ostringstream buffer;
    buffer << in.rdbuf();
    out = buffer.str();
    return !out.empty();
}

struct Step {
    double dt = 0.0;
    std::array<double, 18> targets{};
    std::vector<double> q{};
};

bool parseStream(const std::string& text, std::vector<Step>& steps) {
    std::size_t cursor = 0;
    while (true) {
        const std::size_t dtPos = text.find("\"dt\":", cursor);
        const std::size_t targetsPos = text.find("\"targets\":[", cursor);
        if (dtPos == std::string::npos || targetsPos == std::string::npos || targetsPos < dtPos) {
            break;
        }
        Step step{};
        step.dt = std::strtod(text.c_str() + dtPos + 5, nullptr);
        std::size_t number = targetsPos + 11;
        for (double& target : step.targets) {
            char* end = nullptr;
            target = std::strtod(text.c_str() + number, &end);
            if (end == text.c_str() + number) {
                return false;
            }
            number = static_cast<std::size_t>(end - text.c_str());
            while (number < text.size() && (text[number] == ',' || text[number] == ' ')) {
                ++number;
            }
        }
        const std::size_t qPos = text.find("\"q\":[", number);
        if (qPos == std::string::npos) {
            return false;
        }
        number = qPos + 5;
        while (number < text.size() && text[number] != ']') {
            char* end = nullptr;
            const double value = std::strtod(text.c_str() + number, &end);
            if (end == text.c_str() + number) {
                break;
            }
            step.q.push_back(value);
            number = static_cast<std::size_t>(end - text.c_str());
            while (number < text.size() && (text[number] == ',' || text[number] == ' ')) {
                ++number;
            }
        }
        steps.push_back(step);
        cursor = number;
    }
    return !steps.empty();
}

CompoundChild soleSphere(const Body& tibia) {
    for (const CompoundChild& child : tibia.compoundChildren) {
        if (child.shape == ShapeType::Sphere) {
            return child;
        }
    }
    return {};
}

double sphereClearance(const Body& plane, const Vec3& center, Real radius) {
    return Dot(center - plane.position, Normalize(plane.planeNormal)) - radius;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cout << "usage: replay_exchange_cutpoint cutpoint.json command_stream.json"
                     " [trace [playback|contacts|support|state [omit-sole-leg]]]\n";
        return EXIT_SUCCESS;
    }
    std::string streamText;
    std::vector<Step> steps;
    if (!loadFile(argv[2], streamText) || !parseStream(streamText, steps)) {
        std::cerr << "replay: cannot read command stream\n";
        return EXIT_FAILURE;
    }
    World world(Vec3{0.0f, -9.81f, 0.0f});
    const HexapodSceneObjects scene = BuildHexapodScene(world);
    PinocchioHexapodModel model(world, scene, SceneJointOrder(scene));
    if (!model.restoreDiagnosticCutpoint(world, argv[1])) {
        std::cerr << "replay: restore failed\n";
        return EXIT_FAILURE;
    }
    {
        std::string cutText;
        std::vector<double> cutQ;
        if (loadFile(argv[1], cutText)) {
            const std::size_t qPos = cutText.find("\"q\":[");
            if (qPos != std::string::npos) {
                std::size_t number = qPos + 5;
                while (number < cutText.size() && cutText[number] != ']') {
                    char* end = nullptr;
                    const double value = std::strtod(cutText.c_str() + number, &end);
                    if (end == cutText.c_str() + number) {
                        break;
                    }
                    cutQ.push_back(value);
                    number = static_cast<std::size_t>(end - cutText.c_str());
                    while (number < cutText.size() && (cutText[number] == ',' || cutText[number] == ' ')) {
                        ++number;
                    }
                }
            }
        }
        std::vector<double> restoredQ;
        std::vector<double> restoredV;
        if (model.readState(world, restoredQ, restoredV) && restoredQ.size() == cutQ.size()) {
            double peak = 0.0;
            std::size_t which = 0;
            for (std::size_t j = 0; j < restoredQ.size(); ++j) {
                const double err = std::abs(restoredQ[j] - cutQ[j]);
                if (err >= peak) {
                    peak = err;
                    which = j;
                }
            }
            std::cout << "restore_vs_cutpoint_q=" << peak << " index=" << which << "\n";
            double vPeak = 0.0;
            std::vector<double> cutV;
            const std::size_t vPos = cutText.find("\"v\":[");
            if (vPos != std::string::npos) {
                std::size_t number = vPos + 5;
                while (number < cutText.size() && cutText[number] != ']') {
                    char* end = nullptr;
                    const double value = std::strtod(cutText.c_str() + number, &end);
                    if (end == cutText.c_str() + number) {
                        break;
                    }
                    cutV.push_back(value);
                    number = static_cast<std::size_t>(end - cutText.c_str());
                    while (number < cutText.size() && (cutText[number] == ',' || cutText[number] == ' ')) {
                        ++number;
                    }
                }
            }
            if (restoredV.size() == cutV.size()) {
                for (std::size_t j = 0; j < restoredV.size(); ++j) {
                    vPeak = std::max(vPeak, std::abs(restoredV[j] - cutV[j]));
                }
                std::cout << "restore_vs_cutpoint_v=" << vPeak << "\n";
            } else {
                std::cout << "restore_v_size=" << restoredV.size() << " cut_v_size=" << cutV.size() << "\n";
            }
        }
    }
    const Body& plane = world.GetBody(scene.plane);
    std::array<double, 6> minClearance{};
    std::array<double, 6> maxClearance{};
    minClearance.fill(1.0e9);
    maxClearance.fill(-1.0e9);
    ProximalSolverSettings settings{};
    // Match config.physics-sim-wsl.txt. The header default is 50 iterations;
    // the live serve path uses 24, and that difference moves the contact solve.
    settings.maxIterations = 24;
    double timeS = 0.0;
    std::size_t failed = 0;
    std::size_t firstQMismatch = steps.size();
    double firstQErr = 0.0;
    std::ofstream trace;
    if (argc >= 4) {
        trace.open(argv[3]);
        if (!trace) {
            std::cerr << "replay: cannot open trace output\n";
            return EXIT_FAILURE;
        }
    }
    const std::string traceMode = argc >= 5 ? argv[4] : "";
    const bool playback = traceMode == "playback";
    const bool traceState = traceMode == "state";
    const bool traceSupport = traceMode == "support" || traceState;
    const bool traceContacts = traceMode == "contacts" || traceSupport;
    std::array<CompoundChild, 6> soles{};
    for (std::size_t leg = 0; leg < soles.size(); ++leg) {
        soles[leg] = soleSphere(world.GetBody(scene.legs[leg].tibia));
        if (soles[leg].shape != ShapeType::Sphere || soles[leg].radius <= 0.0) {
            std::cerr << "replay: expected foot collision sphere\n";
            return EXIT_FAILURE;
        }
    }
    if (argc >= 6) {
        const std::string argument = argv[5];
        if (argc != 6 || !traceContacts || argument.size() != 1 ||
            argument[0] < '0' || argument[0] > '5') {
            std::cerr << "replay: omit-sole-leg needs contacts, support or state mode"
                         " and a leg from 0 to 5\n";
            return EXIT_FAILURE;
        }
        const std::size_t leg = static_cast<std::size_t>(argument[0] - '0');
        // Keep the tibia box and its prebuilt inertia. Continue tracing the
        // omitted sphere at its original point so clearance is comparable.
        auto& children = world.GetBody(scene.legs[leg].tibia).compoundChildren;
        const auto firstRemoved = std::remove_if(children.begin(), children.end(), [](const CompoundChild& child) {
            return child.shape == ShapeType::Sphere;
        });
        children.erase(firstRemoved, children.end());
    }
    if (traceContacts) {
        trace << std::setprecision(traceState ? 17 : 12);
    }
    for (std::size_t i = 0; i < steps.size(); ++i) {
        const Step& step = steps[i];
        ProximalStepDiagnostics diagnostics{};
        if (playback) {
            std::vector<double> zeroV(model.velocitySize(), 0.0);
            if (step.q.empty() || !model.writeState(world, step.q, zeroV)) {
                std::cerr << "replay: cannot place recorded state\n";
                return EXIT_FAILURE;
            }
        } else {
            if (!model.applyServoTargets(world, step.targets)) {
                return EXIT_FAILURE;
            }
            if (!model.stepProximal(world, step.dt, settings, diagnostics)) {
                ++failed;
            }
        }
        timeS += step.dt;
        std::vector<double> q;
        std::vector<double> v;
        const bool stateRead = model.readState(world, q, v);
        if (traceState && !stateRead) {
            std::cerr << "replay: cannot read generalized state\n";
            return EXIT_FAILURE;
        }
        if (stateRead && q.size() == step.q.size()) {
            double peak = 0.0;
            for (std::size_t j = 0; j < q.size(); ++j) {
                peak = std::max(peak, std::abs(q[j] - step.q[j]));
            }
            if (i == 0) {
                std::size_t which = 0;
                for (std::size_t j = 0; j < q.size(); ++j) {
                    if (std::abs(q[j] - step.q[j]) >= peak - 1.0e-15) {
                        which = j;
                    }
                }
                std::cout << "step0_q_index=" << which
                          << " replay=" << q[which]
                          << " recorded=" << step.q[which] << "\n";
            }
            if (peak > 1.0e-4 && firstQMismatch == steps.size()) {
                firstQMismatch = i;
                firstQErr = peak;
                std::size_t which = 0;
                for (std::size_t j = 0; j < q.size(); ++j) {
                    if (std::abs(q[j] - step.q[j]) >= peak - 1.0e-15) {
                        which = j;
                    }
                }
                std::cout << "diverge_step=" << i << " t=" << timeS << " index=" << which
                          << " replay=" << q[which] << " recorded=" << step.q[which]
                          << " status=" << static_cast<unsigned>(diagnostics.status)
                          << " reason=" << static_cast<unsigned>(diagnostics.failureReason)
                          << " contacts=" << diagnostics.contactConstraintCount
                          << " retries=" << diagnostics.retries << "\n";
            }
            if (i % 120 == 0) {
                std::cout << "q_err_step=" << i << " t=" << timeS << " peak=" << peak << "\n";
            }
        }
        if (trace) {
            trace << timeS;
        }
        for (std::size_t leg = 0; leg < scene.legs.size(); ++leg) {
            const Body& tibia = world.GetBody(scene.legs[leg].tibia);
            const CompoundChild& sole = soles[leg];
            const Vec3 center = tibia.position + Rotate(tibia.orientation, sole.localPosition);
            const double clearance = sphereClearance(plane, center, sole.radius);
            minClearance[leg] = std::min(minClearance[leg], clearance);
            maxClearance[leg] = std::max(maxClearance[leg], clearance);
            if (trace) {
                trace << ' ' << clearance;
                if (traceContacts) {
                    trace << ' ' << center.x << ' ' << center.z << ' ' << diagnostics.legNormalImpulse[leg];
                }
            }
        }
        if (trace) {
            if (traceContacts) {
                trace << ' ' << diagnostics.maxLinkPreIntegrationAngularSpeed
                      << ' ' << static_cast<unsigned>(diagnostics.status);
            }
            if (traceSupport) {
                const Body& chassis = world.GetBody(scene.body);
                trace << ' ' << chassis.position.x << ' ' << chassis.position.y << ' ' << chassis.position.z;
            }
            if (traceState) {
                for (const double position : q) {
                    trace << ' ' << position;
                }
                for (const double velocity : v) {
                    trace << ' ' << velocity;
                }
            }
            trace << '\n';
        }
    }
    std::cout << "replay_steps=" << steps.size() << " replay_s=" << timeS << " failed_steps=" << failed
              << " first_q_mismatch=" << firstQMismatch << " first_q_err=" << firstQErr;
    for (std::size_t leg = 0; leg < minClearance.size(); ++leg) {
        std::cout << " min" << leg << "_mm=" << (1000.0 * minClearance[leg])
                  << " max" << leg << "_mm=" << (1000.0 * maxClearance[leg]);
    }
    std::cout << "\n";
    return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
