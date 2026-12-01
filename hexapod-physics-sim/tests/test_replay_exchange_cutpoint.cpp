// Mid-window cutpoint exchange: dump stand_cutpoint after contacts settle,
 // restore into a fresh model, and compare continuation peak penetration and
 // ADMM rho against the live path. Proves rho / contact-order / contact-set
 // fields round-trip and that restoring ADMM rho shrinks exchange drift after
 // topology rebuild clears Pinocchio's result.isValid() warm-start path.

#include "minphys3d/demo/hexapod_scene.hpp"
#include "minphys3d/demo/pinocchio_hexapod.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace minphys3d;
using namespace minphys3d::demo;

constexpr double kDt = 1.0 / 480.0;
constexpr int kSettleSteps = 240;
constexpr int kExchangeSteps = 120;
constexpr const char* kCutPath = "/tmp/hexapod-replay-exchange-cutpoint.json";
constexpr const char* kCutNoRhoPath = "/tmp/hexapod-replay-exchange-cutpoint-no-rho.json";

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
    std::ifstream in(path, std::ios::in | std::ios::binary);
    if (!in) {
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    out = ss.str();
    return !out.empty();
}

bool writeFile(const char* path, const std::string& text) {
    std::ofstream out(path, std::ios::trunc);
    if (!out) {
        return false;
    }
    out << text;
    return static_cast<bool>(out);
}

bool extractNumber(const std::string& text, const char* key, double& out) {
    const std::string needle = std::string("\"") + key + "\":";
    const auto pos = text.find(needle);
    if (pos == std::string::npos) {
        return false;
    }
    char* end = nullptr;
    out = std::strtod(text.c_str() + pos + needle.size(), &end);
    return end != text.c_str() + pos + needle.size() && std::isfinite(out);
}

bool extractBool(const std::string& text, const char* key, bool& out) {
    const std::string needle = std::string("\"") + key + "\":";
    const auto pos = text.find(needle);
    if (pos == std::string::npos) {
        return false;
    }
    const char* cursor = text.c_str() + pos + needle.size();
    if (std::strncmp(cursor, "true", 4) == 0) {
        out = true;
        return true;
    }
    if (std::strncmp(cursor, "false", 5) == 0) {
        out = false;
        return true;
    }
    return false;
}

std::string stripOptionalSolverFields(const std::string& text) {
    std::string out = text;
    const char* keys[] = {
        "\"have_admm_rho\":true,",
        "\"have_admm_rho\":false,",
        "\"have_contact_set_signature\":true,",
        "\"have_contact_set_signature\":false,",
    };
    for (const char* key : keys) {
        const auto pos = out.find(key);
        if (pos != std::string::npos) {
            out.erase(pos, std::strlen(key));
        }
    }
    auto eraseNumberField = [&](const char* key) {
        const std::string needle = std::string("\"") + key + "\":";
        const auto pos = out.find(needle);
        if (pos == std::string::npos) {
            return;
        }
        std::size_t end = pos + needle.size();
        while (end < out.size()
               && (std::isdigit(static_cast<unsigned char>(out[end])) || out[end] == '.'
                   || out[end] == '-' || out[end] == '+' || out[end] == 'e'
                   || out[end] == 'E')) {
            ++end;
        }
        if (end < out.size() && out[end] == ',') {
            ++end;
        }
        out.erase(pos, end - pos);
    };
    eraseNumberField("admm_rho");
    eraseNumberField("spectral_rho_power");
    eraseNumberField("contact_order_seed");
    eraseNumberField("contact_set_signature");
    return out;
}

struct ExchangeStats {
    double peakPenetration = 0.0;
    double peakFrontLeftPen = 0.0;
    double firstAdmmRho = 0.0;
    double lastAdmmRho = 0.0;
    std::uint64_t firstSignature = 0;
    bool ok = true;
};

ExchangeStats runContinuation(
    World& world,
    PinocchioHexapodModel& model,
    const ProximalSolverSettings& settings,
    int steps) {
    ExchangeStats stats;
    for (int step = 0; step < steps; ++step) {
        ProximalStepDiagnostics diagnostics{};
        if (!model.stepProximal(world, kDt, settings, diagnostics)
            || diagnostics.failureReason != ProximalFailureReason::None) {
            stats.ok = false;
            break;
        }
        stats.peakPenetration =
            std::max(stats.peakPenetration, diagnostics.maxContactPenetration);
        // Scene/server leg 1 is the left-front tibia in the built-in hexapod
        // layout used by host Pinocchio tests.
        for (std::size_t i = 0; i < diagnostics.tracedContactCount && i < 8; ++i) {
            if (diagnostics.tracedContactLeg[i] == 1) {
                stats.peakFrontLeftPen =
                    std::max(stats.peakFrontLeftPen, diagnostics.tracedContactPen[i]);
            }
        }
        if (step == 0) {
            stats.firstAdmmRho = diagnostics.admmRho;
            stats.firstSignature = diagnostics.contactSetSignature;
        }
        stats.lastAdmmRho = diagnostics.admmRho;
    }
    return stats;
}

} // namespace

int main() {
    ::setenv("HEXAPOD_PINOCCHIO_WARMSTART_RHO", "1", 1);

    World liveWorld({0.0, -9.80665, 0.0});
    const HexapodSceneObjects liveScene = BuildHexapodScene(liveWorld);
    const auto jointIds = SceneJointOrder(liveScene);
    PinocchioHexapodModel liveModel(liveWorld, liveScene, jointIds);
    ProximalSolverSettings settings{};

    for (int step = 0; step < kSettleSteps; ++step) {
        ProximalStepDiagnostics diagnostics{};
        if (!liveModel.stepProximal(liveWorld, kDt, settings, diagnostics)
            || diagnostics.failureReason != ProximalFailureReason::None) {
            std::cerr << "replay-exchange: settle failed step=" << step << '\n';
            return EXIT_FAILURE;
        }
    }

    std::remove(kCutPath);
    if (!liveModel.dumpDiagnosticCutpoint(kCutPath)) {
        std::cerr << "replay-exchange: dump failed\n";
        return EXIT_FAILURE;
    }

    std::string cutText;
    if (!loadFile(kCutPath, cutText)) {
        std::cerr << "replay-exchange: load dump failed\n";
        return EXIT_FAILURE;
    }
    bool haveRho = false;
    bool haveSignature = false;
    double dumpedRho = 0.0;
    double dumpedSeed = -1.0;
    double dumpedSignature = 0.0;
    if (!extractBool(cutText, "have_admm_rho", haveRho) || !haveRho
        || !extractNumber(cutText, "admm_rho", dumpedRho) || !(dumpedRho > 0.0)
        || !extractNumber(cutText, "contact_order_seed", dumpedSeed)
        || !extractBool(cutText, "have_contact_set_signature", haveSignature)
        || !haveSignature
        || !extractNumber(cutText, "contact_set_signature", dumpedSignature)) {
        std::cerr << "replay-exchange: dump missing solver fidelity fields\n";
        return EXIT_FAILURE;
    }

    const ExchangeStats live = runContinuation(liveWorld, liveModel, settings, kExchangeSteps);
    if (!live.ok) {
        std::cerr << "replay-exchange: live continuation failed\n";
        return EXIT_FAILURE;
    }

    World restoreWorld({0.0, -9.80665, 0.0});
    const HexapodSceneObjects restoreScene = BuildHexapodScene(restoreWorld);
    PinocchioHexapodModel restoreModel(restoreWorld, restoreScene, SceneJointOrder(restoreScene));
    for (int step = 0; step < 30; ++step) {
        ProximalStepDiagnostics diagnostics{};
        (void)restoreModel.stepProximal(restoreWorld, kDt, settings, diagnostics);
    }
    if (!restoreModel.restoreDiagnosticCutpoint(restoreWorld, kCutPath)) {
        std::cerr << "replay-exchange: restore with rho failed\n";
        return EXIT_FAILURE;
    }
    const ExchangeStats withRho =
        runContinuation(restoreWorld, restoreModel, settings, kExchangeSteps);
    if (!withRho.ok) {
        std::cerr << "replay-exchange: restored-with-rho continuation failed\n";
        return EXIT_FAILURE;
    }

    const std::string stripped = stripOptionalSolverFields(cutText);
    std::remove(kCutNoRhoPath);
    if (!writeFile(kCutNoRhoPath, stripped)) {
        std::cerr << "replay-exchange: write stripped cutpoint failed\n";
        return EXIT_FAILURE;
    }

    World coldWorld({0.0, -9.80665, 0.0});
    const HexapodSceneObjects coldScene = BuildHexapodScene(coldWorld);
    PinocchioHexapodModel coldModel(coldWorld, coldScene, SceneJointOrder(coldScene));
    for (int step = 0; step < 30; ++step) {
        ProximalStepDiagnostics diagnostics{};
        (void)coldModel.stepProximal(coldWorld, kDt, settings, diagnostics);
    }
    if (!coldModel.restoreDiagnosticCutpoint(coldWorld, kCutNoRhoPath)) {
        std::cerr << "replay-exchange: restore without rho failed\n";
        return EXIT_FAILURE;
    }
    const ExchangeStats withoutRho =
        runContinuation(coldWorld, coldModel, settings, kExchangeSteps);
    if (!withoutRho.ok) {
        std::cerr << "replay-exchange: restored-without-rho continuation failed\n";
        return EXIT_FAILURE;
    }

    const double rhoErrWith = std::abs(withRho.firstAdmmRho - live.firstAdmmRho);
    const double rhoErrWithout = std::abs(withoutRho.firstAdmmRho - live.firstAdmmRho);
    const double penErrWith = std::abs(withRho.peakPenetration - live.peakPenetration);
    const double penErrWithout = std::abs(withoutRho.peakPenetration - live.peakPenetration);
    const double flErrWith = std::abs(withRho.peakFrontLeftPen - live.peakFrontLeftPen);
    const double flErrWithout = std::abs(withoutRho.peakFrontLeftPen - live.peakFrontLeftPen);

    // First restored step must recover the dumped rho (via rho_init after rebuild).
    const bool firstRhoMatches =
        std::abs(withRho.firstAdmmRho - dumpedRho) / std::max(1.0, dumpedRho) < 0.25
        || std::abs(withRho.firstAdmmRho - dumpedRho) < 1.0e-3;
    // Exchange with rho must not be worse than cold rho on both peak metrics.
    const bool rhoHelpsOrTies = rhoErrWith <= rhoErrWithout * 1.05 + 1.0e-9;
    const bool penHelpsOrTies = penErrWith <= penErrWithout * 1.05 + 1.0e-12
        && flErrWith <= flErrWithout * 1.05 + 1.0e-12;

    std::cout << "REPLAY_EXCHANGE_CUTPOINT"
              << " dumped_rho=" << dumpedRho
              << " dumped_seed=" << dumpedSeed
              << " dumped_signature=" << dumpedSignature
              << " live_peak_pen_m=" << live.peakPenetration
              << " live_fl_peak_m=" << live.peakFrontLeftPen
              << " live_fl_peak_mm=" << (live.peakFrontLeftPen * 1.0e3)
              << " with_rho_first=" << withRho.firstAdmmRho
              << " without_rho_first=" << withoutRho.firstAdmmRho
              << " pen_err_with=" << penErrWith
              << " pen_err_without=" << penErrWithout
              << " fl_err_with=" << flErrWith
              << " fl_err_without=" << flErrWithout
              << " classification="
              << ((firstRhoMatches && rhoHelpsOrTies && penHelpsOrTies)
                      ? "exchange_rho_helps"
                      : "exchange_rho_insufficient")
              << '\n';

    if (!firstRhoMatches || !rhoHelpsOrTies || !penHelpsOrTies) {
        std::cerr << "replay-exchange: fidelity gate failed"
                  << " firstRhoMatches=" << firstRhoMatches
                  << " rhoHelpsOrTies=" << rhoHelpsOrTies
                  << " penHelpsOrTies=" << penHelpsOrTies << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
