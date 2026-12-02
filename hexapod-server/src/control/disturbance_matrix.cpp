#include "disturbance_matrix.hpp"

#include <cmath>

namespace disturbance_matrix {
namespace {

Decision base(const Scenario& scenario) {
    Decision d;
    d.set = scenario.set;
    d.attributed_axis = scenario.axis;
    d.defaults_promoted = false;
    d.physical = false;
    d.sensor_authority = false;
    return d;
}

Reason axisReason(Axis axis) {
    switch (axis) {
        case Axis::Friction:
            return Reason::FrictionAttributed;
        case Axis::ContactOrder:
            return Reason::ContactOrderAttributed;
        case Axis::MissingContactSamples:
            return Reason::MissingSamplesAttributed;
        case Axis::DelayedObservation:
            return Reason::DelayedObservationAttributed;
        case Axis::ClockInterruption:
            return Reason::ClockInterruptAttributed;
        case Axis::LinkInterruption:
            return Reason::LinkInterruptAttributed;
        case Axis::SolverHold:
            return Reason::SolverHoldAttributed;
        case Axis::TouchdownTiming:
            return Reason::TouchdownTimingAttributed;
        case Axis::Height:
            return Reason::HeightPerturbAttributed;
        case Axis::InitialPhase:
        case Axis::Heading:
            return Reason::None;
    }
    return Reason::None;
}

}  // namespace

Decision evaluate(const Scenario& scenario) {
    Decision d = base(scenario);

    if (scenario.set == SetKind::Withheld) {
        d.verdict = Verdict::Withheld;
        d.reason = Reason::WithheldNotScored;
        d.detail = "withheld_disturbance_not_scored";
        return d;
    }

    if (scenario.second_axis_active && scenario.second_axis != scenario.axis) {
        d.verdict = Verdict::RefuseConfounded;
        d.reason = Reason::ConfoundedMultiAxis;
        d.detail = "multi_axis_disturbance_not_separately_attributable";
        return d;
    }

    // Axis-specific attributable checks (development set only).
    switch (scenario.axis) {
        case Axis::Friction:
            if (!(scenario.friction_mu > 0.05 && scenario.friction_mu < 1.5)) {
                d.verdict = Verdict::AttributableFlag;
                d.reason = Reason::FrictionAttributed;
                d.detail = "friction_outside_nominal_band";
                return d;
            }
            break;
        case Axis::ContactOrder:
            if (scenario.contact_order_hash == 0) {
                d.verdict = Verdict::AttributableFlag;
                d.reason = Reason::ContactOrderAttributed;
                d.detail = "contact_order_unspecified";
                return d;
            }
            break;
        case Axis::MissingContactSamples:
            if (scenario.contact_sample_present) {
                d.verdict = Verdict::AttributableFlag;
                d.reason = Reason::MissingSamplesAttributed;
                d.detail = "expected_missing_sample_not_observed";
                return d;
            }
            break;
        case Axis::DelayedObservation:
            if (scenario.delay_us == 0) {
                d.verdict = Verdict::AttributableFlag;
                d.reason = Reason::DelayedObservationAttributed;
                d.detail = "expected_delay_not_observed";
                return d;
            }
            break;
        case Axis::ClockInterruption:
            if (scenario.clock_monotonic) {
                d.verdict = Verdict::AttributableFlag;
                d.reason = Reason::ClockInterruptAttributed;
                d.detail = "expected_clock_break_not_observed";
                return d;
            }
            break;
        case Axis::LinkInterruption:
            if (scenario.link_alive) {
                d.verdict = Verdict::AttributableFlag;
                d.reason = Reason::LinkInterruptAttributed;
                d.detail = "expected_link_loss_not_observed";
                return d;
            }
            break;
        case Axis::SolverHold:
            if (!scenario.solver_held) {
                d.verdict = Verdict::AttributableFlag;
                d.reason = Reason::SolverHoldAttributed;
                d.detail = "expected_solver_hold_not_observed";
                return d;
            }
            break;
        case Axis::TouchdownTiming:
        case Axis::Height:
        case Axis::InitialPhase:
        case Axis::Heading:
            if (!(std::abs(scenario.magnitude) > 0.0)) {
                d.verdict = Verdict::AttributableFlag;
                d.reason = axisReason(scenario.axis);
                d.detail = "expected_perturbation_magnitude_zero";
                return d;
            }
            break;
    }

    d.verdict = Verdict::AttributablePass;
    d.reason = axisReason(scenario.axis);
    d.detail = "separately_attributable_development_case";
    return d;
}

Fixture makeFixture(FixtureId id) {
    Fixture f;
    f.id = id;
    f.scenario.set = SetKind::Development;
    f.scenario.friction_mu = 0.6;
    f.scenario.contact_sample_present = true;
    f.scenario.link_alive = true;
    f.scenario.clock_monotonic = true;
    f.scenario.solver_held = false;
    f.expected_verdict = Verdict::AttributablePass;

    switch (id) {
        case FixtureId::FrictionLowDevelopment:
            f.label = "FrictionLowDevelopment";
            f.scenario.axis = Axis::Friction;
            f.scenario.friction_mu = 0.25;
            f.scenario.magnitude = 0.25;
            f.expected_reason = Reason::FrictionAttributed;
            break;
        case FixtureId::FrictionHighDevelopment:
            f.label = "FrictionHighDevelopment";
            f.scenario.axis = Axis::Friction;
            f.scenario.friction_mu = 1.10;
            f.scenario.magnitude = 1.10;
            f.expected_reason = Reason::FrictionAttributed;
            break;
        case FixtureId::ContactOrderSwapDevelopment:
            f.label = "ContactOrderSwapDevelopment";
            f.scenario.axis = Axis::ContactOrder;
            f.scenario.contact_order_hash = 0xA5A5u;
            f.scenario.magnitude = 1.0;
            f.expected_reason = Reason::ContactOrderAttributed;
            break;
        case FixtureId::MissingContactSamplesDevelopment:
            f.label = "MissingContactSamplesDevelopment";
            f.scenario.axis = Axis::MissingContactSamples;
            f.scenario.contact_sample_present = false;
            f.scenario.magnitude = 1.0;
            f.expected_reason = Reason::MissingSamplesAttributed;
            break;
        case FixtureId::DelayedObservationDevelopment:
            f.label = "DelayedObservationDevelopment";
            f.scenario.axis = Axis::DelayedObservation;
            f.scenario.delay_us = 15'000;
            f.scenario.magnitude = 0.015;
            f.expected_reason = Reason::DelayedObservationAttributed;
            break;
        case FixtureId::ClockInterruptionDevelopment:
            f.label = "ClockInterruptionDevelopment";
            f.scenario.axis = Axis::ClockInterruption;
            f.scenario.clock_monotonic = false;
            f.scenario.magnitude = 1.0;
            f.expected_reason = Reason::ClockInterruptAttributed;
            break;
        case FixtureId::LinkInterruptionDevelopment:
            f.label = "LinkInterruptionDevelopment";
            f.scenario.axis = Axis::LinkInterruption;
            f.scenario.link_alive = false;
            f.scenario.magnitude = 1.0;
            f.expected_reason = Reason::LinkInterruptAttributed;
            break;
        case FixtureId::SolverHoldDevelopment:
            f.label = "SolverHoldDevelopment";
            f.scenario.axis = Axis::SolverHold;
            f.scenario.solver_held = true;
            f.scenario.magnitude = 1.0;
            f.expected_reason = Reason::SolverHoldAttributed;
            break;
        case FixtureId::TouchdownTimingEarlyDevelopment:
            f.label = "TouchdownTimingEarlyDevelopment";
            f.scenario.axis = Axis::TouchdownTiming;
            f.scenario.magnitude = -0.005;  // −5 ms peer
            f.expected_reason = Reason::TouchdownTimingAttributed;
            break;
        case FixtureId::HeightPerturbDevelopment:
            f.label = "HeightPerturbDevelopment";
            f.scenario.axis = Axis::Height;
            f.scenario.magnitude = -0.008;  // height fall peer
            f.expected_reason = Reason::HeightPerturbAttributed;
            break;
        case FixtureId::FrictionExtremeWithheld:
            f.label = "FrictionExtremeWithheld";
            f.scenario.set = SetKind::Withheld;
            f.scenario.axis = Axis::Friction;
            f.scenario.friction_mu = 0.01;
            f.expected_verdict = Verdict::Withheld;
            f.expected_reason = Reason::WithheldNotScored;
            break;
        case FixtureId::ContactOrderChaosWithheld:
            f.label = "ContactOrderChaosWithheld";
            f.scenario.set = SetKind::Withheld;
            f.scenario.axis = Axis::ContactOrder;
            f.scenario.second_axis_active = true;
            f.scenario.second_axis = Axis::Friction;
            f.expected_verdict = Verdict::Withheld;
            f.expected_reason = Reason::WithheldNotScored;
            break;
        case FixtureId::MissingSamplesBurstWithheld:
            f.label = "MissingSamplesBurstWithheld";
            f.scenario.set = SetKind::Withheld;
            f.scenario.axis = Axis::MissingContactSamples;
            f.scenario.contact_sample_present = false;
            f.expected_verdict = Verdict::Withheld;
            f.expected_reason = Reason::WithheldNotScored;
            break;
        case FixtureId::DelayedObservationLongWithheld:
            f.label = "DelayedObservationLongWithheld";
            f.scenario.set = SetKind::Withheld;
            f.scenario.axis = Axis::DelayedObservation;
            f.scenario.delay_us = 250'000;
            f.expected_verdict = Verdict::Withheld;
            f.expected_reason = Reason::WithheldNotScored;
            break;
        case FixtureId::ClockSkewCompoundWithheld:
            f.label = "ClockSkewCompoundWithheld";
            f.scenario.set = SetKind::Withheld;
            f.scenario.axis = Axis::ClockInterruption;
            f.scenario.clock_monotonic = false;
            f.scenario.second_axis_active = true;
            f.scenario.second_axis = Axis::LinkInterruption;
            f.expected_verdict = Verdict::Withheld;
            f.expected_reason = Reason::WithheldNotScored;
            break;
        case FixtureId::LinkInterruptDuringExchangeWithheld:
            f.label = "LinkInterruptDuringExchangeWithheld";
            f.scenario.set = SetKind::Withheld;
            f.scenario.axis = Axis::LinkInterruption;
            f.scenario.link_alive = false;
            f.expected_verdict = Verdict::Withheld;
            f.expected_reason = Reason::WithheldNotScored;
            break;
    }
    return f;
}

const char* axisName(Axis a) {
    switch (a) {
        case Axis::InitialPhase:
            return "initial_phase";
        case Axis::Heading:
            return "heading";
        case Axis::Height:
            return "height";
        case Axis::TouchdownTiming:
            return "touchdown_timing";
        case Axis::Friction:
            return "friction";
        case Axis::ContactOrder:
            return "contact_order";
        case Axis::MissingContactSamples:
            return "missing_contact_samples";
        case Axis::DelayedObservation:
            return "delayed_observation";
        case Axis::ClockInterruption:
            return "clock_interruption";
        case Axis::LinkInterruption:
            return "link_interruption";
        case Axis::SolverHold:
            return "solver_hold";
    }
    return "unknown";
}

const char* setKindName(SetKind s) {
    switch (s) {
        case SetKind::Development:
            return "development";
        case SetKind::Withheld:
            return "withheld";
    }
    return "unknown";
}

const char* verdictName(Verdict v) {
    switch (v) {
        case Verdict::AttributablePass:
            return "attributable_pass";
        case Verdict::AttributableFlag:
            return "attributable_flag";
        case Verdict::RefuseConfounded:
            return "refuse_confounded";
        case Verdict::Withheld:
            return "withheld";
    }
    return "unknown";
}

const char* reasonName(Reason r) {
    switch (r) {
        case Reason::None:
            return "none";
        case Reason::FrictionAttributed:
            return "friction_attributed";
        case Reason::ContactOrderAttributed:
            return "contact_order_attributed";
        case Reason::MissingSamplesAttributed:
            return "missing_samples_attributed";
        case Reason::DelayedObservationAttributed:
            return "delayed_observation_attributed";
        case Reason::ClockInterruptAttributed:
            return "clock_interrupt_attributed";
        case Reason::LinkInterruptAttributed:
            return "link_interrupt_attributed";
        case Reason::SolverHoldAttributed:
            return "solver_hold_attributed";
        case Reason::TouchdownTimingAttributed:
            return "touchdown_timing_attributed";
        case Reason::HeightPerturbAttributed:
            return "height_perturb_attributed";
        case Reason::ConfoundedMultiAxis:
            return "confounded_multi_axis";
        case Reason::WithheldNotScored:
            return "withheld_not_scored";
    }
    return "unknown";
}

const char* fixtureName(FixtureId id) {
    return makeFixture(id).label;
}

}  // namespace disturbance_matrix
