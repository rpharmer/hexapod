// Batch B1: observation-only workspace map at loaded stance height 0.14 m.
// Writes JSON; does not change production controller defaults.

#include "body_controller.hpp"
#include "foot_reachability.hpp"
#include "geometry_config.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

constexpr double kBodyHeightM = 0.14;
constexpr double kInsetM = 0.004;
constexpr double kMaxTravelM = 0.25;
constexpr int kRhoSamples = 24;
constexpr int kPsiSamples = 24;

const char* legName(const int leg) {
    static const char* names[kNumLegs] = {
        "rear_right", "rear_left", "middle_right", "middle_left", "front_right", "front_left"};
    return (leg >= 0 && leg < kNumLegs) ? names[leg] : "unknown";
}

void writeVec3(std::ostream& out, const Vec3& v) {
    out << '[' << std::setprecision(12) << v.x << ',' << v.y << ',' << v.z << ']';
}

double travelOrNeg(const LegGeometry& leg, const Vec3& start, const Vec3& dir) {
    const auto travel =
        foot_reachability::planarTravelToReachBoundaryM(leg, start, dir, kMaxTravelM, kInsetM);
    return travel.has_value() ? *travel : -1.0;
}

} // namespace

int main(int argc, char** argv) {
    const std::string out_path = (argc >= 2)
        ? argv[1]
        : std::string{"docs/contact-snapshots/locomotion-reach-map-0p14.json"};

    const HexapodGeometry geo = geometry_config::buildDefaultHexapodGeometry();
    const auto nominal = computeNominalStance(geo, kBodyHeightM);

    std::ofstream out(out_path);
    if (!out) {
        std::cerr << "FAIL: cannot open " << out_path << '\n';
        return EXIT_FAILURE;
    }

    out << std::setprecision(12);
    out << "{\n";
    out << "  \"schema_version\": 1,\n";
    out << "  \"kind\": \"locomotion_reach_map\",\n";
    out << "  \"body_height_m\": " << kBodyHeightM << ",\n";
    out << "  \"inset_m\": " << kInsetM << ",\n";
    out << "  \"rho_samples\": " << kRhoSamples << ",\n";
    out << "  \"psi_samples\": " << kPsiSamples << ",\n";
    out << "  \"note\": \"Annulus reach only; not joint limits, clearance, or support margin.\",\n";
    out << "  \"legs\": [\n";

    for (int leg = 0; leg < kNumLegs; ++leg) {
        const LegGeometry& leg_geo = geo.legGeometry[leg];
        const Vec3& nom = nominal[static_cast<std::size_t>(leg)];
        const double coxa_x = leg_geo.bodyCoxaOffset.x;
        const double coxa_y = leg_geo.bodyCoxaOffset.y;

        int in_count = 0;
        int out_count = 0;
        double sum_travel = 0.0;
        int travel_samples = 0;

        // Polar grid in body XY about the coxa, fixed Z = -body_height.
        for (int ir = 1; ir <= kRhoSamples; ++ir) {
            const double rho = 0.02 + 0.28 * (static_cast<double>(ir) / kRhoSamples);
            for (int ip = 0; ip < kPsiSamples; ++ip) {
                const double psi = 2.0 * kPi * static_cast<double>(ip) / kPsiSamples;
                const Vec3 sample{coxa_x + rho * std::cos(psi), coxa_y + rho * std::sin(psi),
                                  -kBodyHeightM};
                if (foot_reachability::footInReachAnnulus(leg_geo, sample, kInsetM)) {
                    ++in_count;
                    // Outward radial travel from this sample.
                    const Vec3 dir{std::cos(psi), std::sin(psi), 0.0};
                    const double t = travelOrNeg(leg_geo, sample, dir);
                    if (t >= 0.0) {
                        sum_travel += t;
                        ++travel_samples;
                    }
                } else {
                    ++out_count;
                }
            }
        }

        const double mean_outward_travel =
            travel_samples > 0 ? sum_travel / static_cast<double>(travel_samples) : -1.0;

        const double plus_x = travelOrNeg(leg_geo, nom, Vec3{1, 0, 0});
        const double minus_x = travelOrNeg(leg_geo, nom, Vec3{-1, 0, 0});
        const double plus_y = travelOrNeg(leg_geo, nom, Vec3{0, 1, 0});
        const double minus_y = travelOrNeg(leg_geo, nom, Vec3{0, -1, 0});
        // Yaw-equivalent: tangential about body origin through nominal.
        const double yaw_r = std::hypot(nom.x, nom.y);
        Vec3 yaw_dir{0, 0, 0};
        if (yaw_r > 1e-9) {
            yaw_dir = Vec3{-nom.y / yaw_r, nom.x / yaw_r, 0.0};
        }
        const double yaw_plus = travelOrNeg(leg_geo, nom, yaw_dir);
        const double yaw_minus = travelOrNeg(leg_geo, nom, Vec3{-yaw_dir.x, -yaw_dir.y, 0.0});

        out << "    {\n";
        out << "      \"leg\": " << leg << ",\n";
        out << "      \"name\": \"" << legName(leg) << "\",\n";
        out << "      \"nominal_body_m\": ";
        writeVec3(out, nom);
        out << ",\n";
        out << "      \"annulus_in_count\": " << in_count << ",\n";
        out << "      \"annulus_out_count\": " << out_count << ",\n";
        out << "      \"annulus_in_fraction\": "
            << (static_cast<double>(in_count) /
                static_cast<double>(kRhoSamples * kPsiSamples))
            << ",\n";
        out << "      \"mean_outward_travel_from_in_samples_m\": " << mean_outward_travel << ",\n";
        out << "      \"nominal_travel_m\": {\n";
        out << "        \"plus_x\": " << plus_x << ",\n";
        out << "        \"minus_x\": " << minus_x << ",\n";
        out << "        \"plus_y\": " << plus_y << ",\n";
        out << "        \"minus_y\": " << minus_y << ",\n";
        out << "        \"yaw_plus\": " << yaw_plus << ",\n";
        out << "        \"yaw_minus\": " << yaw_minus << "\n";
        out << "      }\n";
        out << "    }" << (leg + 1 < kNumLegs ? "," : "") << "\n";
    }

    out << "  ]\n";
    out << "}\n";
    std::cerr << "wrote " << out_path << '\n';
    return EXIT_SUCCESS;
}
