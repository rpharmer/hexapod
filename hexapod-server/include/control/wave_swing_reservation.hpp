#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

struct WaveSwingSlotClaim {
    std::uint64_t start_us{};
    double duration_s{};
};

// The scheduler books wall-clock time for preparation, swing and touchdown.
// Later fits may use less time, but cannot extend this reservation.
struct WaveExchangeWindow {
    std::uint64_t booked_us{};
    std::uint64_t release_us{};
    std::uint64_t deadline_us{};
    double landing_grace_s{};
    double prepared_support_s{};

    static std::optional<WaveExchangeWindow> book(std::uint64_t now, double prepare_s,
        double swing_s, double landing_grace_s, double supported_s) {
        if (!now || !(prepare_s >= 0.0 && swing_s > 0.0 && landing_grace_s >= 0.0 &&
                      supported_s > 0.0 && supported_s <= 1.0)) return std::nullopt;
        const double finish_s = prepare_s + swing_s + landing_grace_s;
        if (!(finish_s <= supported_s)) return std::nullopt;
        const auto begin = static_cast<std::uint64_t>(std::ceil(prepare_s * 1e6));
        const auto end = static_cast<std::uint64_t>(std::floor(supported_s * 1e6));
        if (end < begin || end - begin < std::ceil((swing_s + landing_grace_s) * 1e6) ||
            now > UINT64_MAX - end) return std::nullopt;
        return WaveExchangeWindow{now, now + begin, now + end, landing_grace_s};
    }

    [[nodiscard]] bool contains(std::uint64_t now) const {
        return now >= booked_us && now < deadline_us;
    }

    [[nodiscard]] double swingBudget(std::uint64_t now) const {
        if (!contains(now)) return 0.0;
        const auto start = std::max(now, release_us);
        return std::max(0.0, (deadline_us - start) * 1e-6 - landing_grace_s);
    }
};

struct WaveSwingReservation {
    static constexpr std::uint64_t kMaximumSlotUs = 500'000;

    int leg{-1};
    std::uint64_t start_us{};
    std::uint64_t deadline_us{};

    static std::optional<WaveSwingReservation> book(
        int leg, WaveSwingSlotClaim claim, std::uint64_t now, double dt_s, bool supported) {
        if (!supported || leg < 0 || !claim.start_us || now <= claim.start_us ||
            !(dt_s >= .001 && dt_s < .05) ||
            !(claim.duration_s > 3.0 * dt_s && claim.duration_s <= kMaximumSlotUs * 1e-6) ||
            now - claim.start_us > std::ceil(dt_s * 1e6)) {
            return std::nullopt;
        }
        const auto slot_us = static_cast<std::uint64_t>(std::ceil(claim.duration_s * 1e6));
        if (now - claim.start_us >= slot_us ||
            claim.start_us > UINT64_MAX - slot_us) {
            return std::nullopt;
        }
        return WaveSwingReservation{leg, claim.start_us, claim.start_us + slot_us};
    }

    std::optional<double> phase(std::uint64_t now, double dt_s, bool supported) const {
        if (!supported || now <= start_us || now >= deadline_us || !(dt_s >= .001 && dt_s < .05)) {
            return std::nullopt;
        }
        return std::clamp((static_cast<double>(now - start_us) + dt_s * 1e6) /
            static_cast<double>(deadline_us - start_us), .0001, .999);
    }
};
