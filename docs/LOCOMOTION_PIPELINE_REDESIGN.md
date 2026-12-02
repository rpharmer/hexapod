## Current implementation direction

The gait scheduler proposes steps. A measured handoff owner should arbitrate the body path, supporting feet, release and loaded touchdown. The in-tree TRIPOD stop trial retains active returns. The opt-in WAVE caller has executor acknowledgement and terminal handback. It still needs a live recovery that fits motion and loaded confirmation within the original deadline. See the [current locomotion review and implementation plan](PLAN_WAVE_SWING_EXECUTION.md#locomotion-review-and-implementation-plan-2026-12-02) for the verified evidence, open issues and qualification order.

The [longer-term locomotion roadmap](LOCOMOTION_ROADMAP.md) covers gait consolidation, simulation release, the physical pilot, capacity and terrain.

The [body and foothold planner implementation plan](PLAN_BODY_AND_FOOTHOLD_PLANNER.md) specifies the simulation prototype, runtime authority and exit gates.

I've reviewed the campaign, particularly the November 9–10 experiments. It changes my understanding of your hexapod quite substantially.

Your problem isn't simply that the servos are too slow. You have several distinct control issues interacting, and your campaign has already isolated many of them.

Most importantly, you've already tested several variants of the approaches I was recommending. Some improved individual legs but made the complete gait worse. I wouldn't recommend repeating those experiments.

## What the campaign establishes

Retained A19 WAVE baseline

# 37/40

Swings with more than 1 mm mid-swing clearance

# 60 s

Full mixed-gait route completed

All six movement segments exceeded the 70% progress-collection threshold. The remaining three clearance misses have different causes.

### 1. The servo-tracking error is real and measured

Your simulated servos have a critically damped response with \\(\omega_n=25\\) rad/s, and the campaign reports 0.10–0.20 rad of femur/tibia tracking lag during reverse WAVE.

The measured mid-swing clearance error is substantial:

| Leg         | Total height shortfall | Joint slew contribution | Servo tracking contribution |
| ----------- | ---------------------- | ----------------------- | --------------------------- |
| Rear-left   | 39.7 mm                | 15.7 mm                 | 24.0 mm                     |
| Middle-left | 24.0 mm                | 6.5 mm                  | 17.4 mm                     |
| Front-right | 34.0 mm                | 21.9 mm                 | 12.1 mm                     |

This distinction is critical.

The first error occurs before the command reaches the actuator, because your per-joint slew limiting changes the IK solution.

The second occurs after the command is issued, because the simulated servo cannot track it quickly enough.

Your IK itself is not causing the reported vertical discrepancy: the pre-slew FK matches the Cartesian target.

### 2. Contact sensors aren't the missing solution

Your simulation already provides much more information than binary foot switches would: actual joint angles, collision-sphere clearance, and contact impulses.

Yet one of your troublesome front feet remained loaded through a scheduled swing despite a substantial commanded lift.

That demonstrates why simply waiting for `contact == false` is insufficient. You need to consider whether the robot has physically transferred support to the receiving feet.

### 3. The current gait pipeline is the real architectural opportunity

Your current architecture effectively follows:

\\[ \text{Gait} \rightarrow \text{Cartesian target} \rightarrow IK \rightarrow \text{independent joint slew} \rightarrow \text{servo} \\]

The weakness is that the gait can continue advancing while joint slew and actuator tracking fall behind.

An independent per-joint slew limiter may also change the intended foot trajectory. A swinging leg can receive joint commands that don't correspond to the clearance path the planner intended.

Your uniform whole-leg slew experiment demonstrated that simply preserving the IK direction isn't enough either; it reduced clearance to 16/45 and stopped the route.

So I would not replace your limiter with another local heuristic.

### 4. A simple shared-clock slowdown has already failed

Your `HEXAPOD_WAVE_MEASURED_LIFT_CLOCK` experiment halved gait phase speed when an early-swing foot was below 10 mm of measured clearance.

It reduced tracking error but degraded the overall clearance result from 37/40 to 24/27, introducing a heavily loaded swing.

This tells us something important:

Slowing the clock without explicitly coordinating support transfer can make the gait less stable.

A future phase-controlled architecture needs to be designed around both actuator feasibility and support-state transitions, not just servo tracking error.

## What I would design next

I agree with the direction recorded near the end of your campaign: a new motion architecture, rather than another correction layered onto the existing Bézier-plus-slew pipeline.

I would make the following changes as one coherent design, initially in a separate experimental controller.

Gait and support scheduler

Decides which feet may move and which must support

Coordinated swing planner

Plans lift, transfer and landing with explicit timing

Actuator-aware trajectory retiming

Fits all joint movements to achievable servo motion

Joint commands + motion observer

Physical joint estimates and tracking uncertainty

Contact-aware support supervisor

Liftoff, touchdown, pending receivers, faults

The key design decisions would be:

First: plan feasible swing trajectories before issuing joint commands. Rather than generating an aggressive Cartesian path and clipping the resulting joint angles afterward, calculate how long the requested movement actually needs. Retiming must account for both the joint rate limits and the measured servo response.

Second: preserve a common coordination clock, but allow event-controlled stage boundaries. A WAVE leg can have a local swing progress variable, but its permission to lift and the next leg's release must be governed centrally. Slowing progress should not silently change which feet are expected to support the body.

Third: separate planned contact from confirmed contact. I'd retain distinct states for load-bearing candidates, intentionally held legs, and pending receiving feet. A pending receiver must not inflate the support polygon as though it were planted.

Fourth: distinguish delayed liftoff from delayed movement. If a leg misses its intended liftoff slot, don't jump into the middle of its original Bézier trajectory. Start from its current estimated configuration and generate a feasible remaining trajectory, or explicitly skip the swing when support cannot safely be transferred.

Fifth: treat binary contact as an event, not a position measurement. Use it to confirm touchdown, detect unexpected contact, and identify support-loss conditions. In simulation, retain the true joint and contact-force traces for validation; on hardware, replace these with calibrated estimates and binary contact evidence.

## A specific improvement to your motion model

Given your campaign measurements, I would move beyond a pure constant-velocity servo estimator.

For a simulation-matched predictor, use the second-order model:

\\[ \ddot{\hat q}+2\zeta\omega_n\dot{\hat q} +\omega_n^2\hat q=\omega_n^2q\_{\mathrm{cmd}} \\]

with velocity and actuator constraints.

This captures the lag from the simulated servo's internal response, which your document identifies as a major contributor even when the command slew cap is not binding.

For real PWM hardware, the model parameters must be identified experimentally rather than assuming the simulator's \\(\omega_n=25\\) rad/s holds.

I would use this prediction to evaluate candidate trajectories before accepting a phase advance, rather than simply feeding the latest command through an estimator after the fact.

## How I'd validate the redesign

Keep the A19 five-flag stack frozen as your reference. The first milestone shouldn't be faster walking; it should be reproducing the existing route without introducing discontinuities or new support failures.

I'd compare the new architecture against the frozen baseline using the metrics your campaign already records:

| Metric                 | Initial acceptance                            |
| ---------------------- | --------------------------------------------- |
| Full 60-second route   | Completes                                     |
| Mid-swing clearance    | At least 37/40                                |
| Directional collection | All segments above 70%                        |
| Joint tracking         | Reduced error without new loaded swings       |
| Support transfers      | No unsafe release or false support membership |
| Target continuity      | No new large jumps at gait transitions        |
| Physics faults / holds | None                                          |

I'd also inspect progress, actuator work, peak planar speed, and how long feet remain loaded after scheduled liftoff. Passing the aggregate clearance score alone would not establish improvement.

## The biggest new insight for me

Your campaign demonstrates that clearance is not purely a trajectory-height problem.

Some legs cannot rise quickly enough; some lose lift through command slew; and others cannot unload because the receiving support has not settled. Those faults can look similar when watching the robot, but they need different control actions.

It also shows why your architecture needs to preserve support stability while adapting motion timing. You already have a sophisticated support and feasibility system worth retaining, rather than rebuilding the gait from scratch.

I would use your existing `gait_scheduler`, `locomotion_feasibility`, `support_assessment`, and `control_pipeline` boundaries as the starting point for that redesign.

The next most useful thing to review would be the implementation of `clampJointTargetsToServoDynamics` together with the WAVE phase progression and liftoff gate. Those three pieces will show exactly where to introduce actuator-aware retiming without bypassing the safety logic your campaign has already developed.

I now have the A19 baseline, the rejected experiment history, and the separated failure mechanisms as context for the next design discussion.


>>
clampJointTargetsToServoDynamics limits how far each joint command may move from the previous command in one control tick. It does not look at the measured servo angle, and it limits each joint on its own.

It lives in hexapod-server/include/control/servo_dynamics_clamp.hpp. The runtime calls it at the start of a WALK or STAND command, passing the last issued targets, the new inverse-kinematics targets, the leg geometry, the control period, and walkSlewNoLoadFraction(). That fraction is 1 unless HEXAPOD_WALK_SLEW_FRACTION is set to something smaller.

For every leg and every joint the step is:


servo_dynamics_clamp.hpp
Ln 174–188

const double error = req.value - prev.value;
const ServoJointDynamics& dynamics = leg_geometry.servoDynamics[joint];
const ServoDirectionDynamics& direction =
    (error >= 0.0) ? dynamics.positive_direction : dynamics.negative_direction;
const double max_delta = std::max(direction.vmax_radps, 0.0) * scale * dt_s;
double limited_error = error;
if (max_delta > 0.0) {
    limited_error = std::clamp(error, -max_delta, max_delta);
}
// ...
result.targets.leg_states[leg].joint_state[joint].pos_rad =
    AngleRad{prev.value + limited_error};
vmax_radps defaults to the MG996R no-load speed, 7.48 rad/s. At a 5 ms tick that is 37.4 mrad. A joint that asks for more than that is clipped to the cap. The reported velocity is the clipped step divided by dt. If any joint on a leg was clipped, leg_limited is set for that leg. A non-positive dt returns the request unchanged.

Because the three joints are clipped separately, a step that inverse kinematics solved as one foot position can come out as a different, lower foot. On the five-flag run the pre-slew foot matched the Cartesian height exactly, and this clamp is what removed 6–22 mm of that height. The later clampJointTargetsTowardMeasured is a different fence: it only pulls a command back when it is more than 1.5 rad away from the measured angle, which the 0.10–0.20 rad trail never reaches.
>>

That clarifies the problem considerably. `clampJointTargetsToServoDynamics` is a command-rate limiter, not a servo dynamics model. It guarantees that consecutive commands differ by no more than a configured amount, but it neither guarantees that the real servo can follow those commands nor preserves the Cartesian foot trajectory produced by IK.

I think this is the right place to introduce a new approach, but I would retain the existing clamp as a final safety fence while developing it.

## 1. The fundamental problem

Your current pipeline is effectively:

\\[ p\_{\mathrm{desired}} \xrightarrow{IK}q\_{\mathrm{desired}} \xrightarrow{\text{independent clamp}}q\_{\mathrm{issued}} \xrightarrow{\text{servo}}q\_{\mathrm{actual}} \\]

There are two separate errors:

\\[ e\_{\mathrm{clamp}} = FK(q\_{\mathrm{issued}})-FK(q\_{\mathrm{desired}}) \\]

\\[ e\_{\mathrm{tracking}} = FK(q\_{\mathrm{actual}})-FK(q\_{\mathrm{issued}}) \\]

Your campaign has demonstrated that both contribute to lost clearance.

The problem is that the first error is created by your controller, not your actuator.

### Why independent joint clipping is particularly problematic

Suppose IK calculates a coordinated movement:

\\[ \Delta q= \begin{bmatrix} 0.015\\\ 0.080\\\ -0.060 \end{bmatrix} \\]

At your 5 ms control period, the 7.48 rad/s limit permits approximately 0.0374 rad per joint.

Your current clamp produces:

\\[ \Delta q\_{\mathrm{issued}}= \begin{bmatrix} 0.015\\\ 0.0374\\\ -0.0374 \end{bmatrix} \\]

That is not simply a slower version of the same movement. It is a different direction in joint space, and therefore generally a different Cartesian foot trajectory.

For a swinging leg, that difference can be enough to lose lift clearance.

## 2. My recommendation: replace per-joint clipping as the normal planning mechanism

Instead of allowing a trajectory to run too fast and then clipping its joints, retime the trajectory before sending it through IK.

For a coordinated joint-space increment, calculate a common scale:

\\[ \alpha= \min\left( 1,\min_j \frac{v\_{j,\mathrm{safe}}\Delta t}{|\Delta q_j|} \right) \\]

Then move all three joints proportionally:

\\[ q\_{\mathrm{next}}=q\_{\mathrm{previous}}+ \alpha(q\_{\mathrm{desired}}-q\_{\mathrm{previous}}) \\]

This preserves the direction of the joint-space increment and prevents the independent-clamp distortion.

However, your campaign has already tested a uniform whole-leg slew and found that it degraded clearance. I would not deploy this formula directly as a replacement.

It is useful as a feasibility calculation, not sufficient as the gait controller.

The more important change is to slow the trajectory's progress before IK, rather than scaling an already infeasible joint target afterward.

## 3. Introduce a virtual servo model

Maintain an estimated physical state for all 18 servos:

\\[ x_j= \begin{bmatrix} \hat q_j\\\ \hat{\dot q}\_j \end{bmatrix} \\]

With the simulated critically damped servo response you described earlier, a useful initial model is:

\\[ \ddot{\hat q}\_j= \omega_n^2(q\_{\mathrm{issued},j}-\hat q_j) -2\omega_n\hat{\dot q}\_j \\]

where \\(\omega_n=25\\) rad/s is your current simulator parameter.

For physical MG996R servos, these parameters would need experimental identification.

The estimator should be updated using the actual issued command after the clamp, not the raw IK target.

That distinction matters because the simulator only sees the clipped command.

### Prediction

For a proposed future command, simulate a short horizon:

\\[ \hat q(t+\tau)=f(\hat q(t),\hat{\dot q}(t),q\_{\mathrm{candidate}}) \\]

Then evaluate:

\\[ \hat p\_{\mathrm{foot}}(t+\tau) =FK(\hat q(t+\tau)) \\]

This allows you to ask a much more useful question:

Will the foot actually achieve sufficient clearance at the time horizontal swing movement is requested?

Rather than assuming an issued foot-height target will be achieved.

## 4. Introduce actuator-aware phase progression

I would keep your existing gait generator, but give it a phase-progress input that can be constrained by a trajectory feasibility layer.

For each candidate phase increment:

1. Generate the Cartesian targets.
2. Calculate IK.
3. Predict the resulting joint commands.
4. Simulate servo response over the control horizon.
5. Check tracking error, swing clearance, and joint motion limits.
6. Reduce phase advancement if those constraints cannot be satisfied.

Conceptually:

```
double chooseFeasiblePhaseStep(
    double current_phase,
    double requested_phase_step,
    const ServoEstimate& servos,
    const ContactState& contacts)
{
    double lower = 0.0;
    double upper = requested_phase_step;

    for (int iteration = 0; iteration < 8; ++iteration) {
        const double candidate = 0.5 * (lower + upper);

        const auto foot_targets =
            generateGaitTargets(current_phase + candidate);

        const auto joint_targets =
            solveInverseKinematics(foot_targets);

        const auto predicted =
            predictServoMotion(servos, joint_targets);

        if (jointLimitsSatisfied(predicted) &&
            trackingErrorAcceptable(predicted) &&
            supportConstraintsSatisfied(contacts)) {
            lower = candidate;
        } else {
            upper = candidate;
        }
    }

    return lower;
}
```

This is pseudocode illustrating the architecture, not drop-in production code. A practical implementation needs bounded computation, feasible candidate generation, continuous phase unwrapping, proper prediction of applied commands, and explicit handling of non-monotonic feasibility.

Crucially, a phase increment of zero must not prevent already-issued servos from continuing to move toward their targets.

## 5. Don't use predicted foot height alone as a hard clearance gate

This is where the campaign history matters.

You already found that slowing the WAVE phase based on measured lift can make support transfer worse.

So I would keep actuator feasibility and support authorization as separate decisions.

For example:

| Condition                                   | Controller response                     |
| ------------------------------------------- | --------------------------------------- |
| Servo prediction says lift will be too slow | Retime or extend lift                   |
| Swing foot remains in contact               | Don't start horizontal transfer         |
| Next supporting foot hasn't contacted       | Don't authorize outgoing liftoff        |
| Support polygon is inadequate               | Retain stance and constrain body motion |
| Swing cannot finish within its planned slot | Reschedule or skip the swing            |
| Unexpected contact during transfer          | Stop transfer and enter recovery        |

Because your sensors are binary, you can verify contact transitions but not force transfer. The support supervisor should therefore remain conservative and use your existing support-geometry logic.

## 6. Keep the existing clamp, but make it mostly inactive

I would not immediately remove `clampJointTargetsToServoDynamics`.

Instead, the goal should be that the new trajectory planner generates commands that already satisfy its constraints.

Then:

```
auto feasible_targets =
    actuator_aware_trajectory_planner.update(...);

auto issued_targets =
    clampJointTargetsToServoDynamics(
        previous_issued_targets,
        feasible_targets,
        leg_geometry,
        dt,
        walkSlewNoLoadFraction()
    );
```

Instrument the difference:

\\[ e\_{\mathrm{fence}}= \\|q\_{\mathrm{issued}}-q\_{\mathrm{planned}}\\| \\]

During normal healthy operation, this should be approximately zero.

If the clamp frequently activates, that tells you the proposed trajectory is still infeasible.

Also note a potentially important implementation issue in the code you shared:

```
if (max_delta > 0.0) {
    limited_error = std::clamp(error, -max_delta, max_delta);
}
```

If `vmax_radps` is zero, `max_delta` is zero and the clamp is skipped, allowing unrestricted movement.

That may be intentional as a special representation of an unconstrained joint, but it is worth checking. It would be unsafe if zero is meant to represent an immobile joint.

Similarly, a non-positive `dt` returning the request unchanged is a fail-open behavior. I would prefer rejecting the update or retaining the previous command in a safety-critical runtime, after checking compatibility with your existing callers.

## 7. The first experiment I would run

I would avoid introducing the complete architecture immediately.

Instead, build an observation-only actuator predictor around the current controller.

For every leg at every control tick, record:

- Raw IK target.
- Issued post-clamp target.
- Measured joint angle in simulation.
- Predicted joint angle.
- Predicted and measured foot heights.
- Binary contact state.
- Current gait phase and support authorization.

Fit and validate the estimator against the simulator's measured motion. In particular, evaluate prediction accuracy during loaded liftoff and touchdown, not just unloaded swings.

Then run the existing five-flag scenario and classify clearance loss into three components:

\\[ \boxed{ \begin{aligned} e\_{\mathrm{planner}} &= z\_{\mathrm{requested}}-z\_{\mathrm{preclamp}}\\\ e\_{\mathrm{clamp}} &= z\_{\mathrm{preclamp}}-z\_{\mathrm{issued}}\\\ e\_{\mathrm{servo}} &= z\_{\mathrm{issued}}-z\_{\mathrm{measured}} \end{aligned} } \\]

This decomposition is exact for the corresponding FK heights at one aligned sample, provided all values use the same coordinate frame and body pose. The servo term can be negative or positive.

Your campaign already contains versions of this analysis. The new contribution would be demonstrating that an observer can predict these errors accurately enough to support forward-looking trajectory decisions.

Once that works, introduce actuator-aware retiming as an opt-in experiment and compare it with the frozen baseline.

### The most important architectural decision

I would not make `clampJointTargetsToServoDynamics` responsible for synchronization.

It operates too late in the pipeline and has insufficient information about gait phase, swing clearance, contact, and support geometry.

Instead:

- The gait coordinator owns timing and support transitions.
- The trajectory planner produces servo-feasible foot motion.
- The servo estimator predicts actual actuator response.
- The existing clamp remains a final command safety fence.

That separation directly addresses the two problems your campaign has measured: distorted foot trajectories caused by independent slew limits, and further tracking loss caused by finite servo response.

The next code I would examine is the function that advances each leg's WAVE phase, particularly how it handles a leg held in stance after its nominal swing start. Your A17 results suggest that lost swing time during support holds is at least as important as the servo clamp itself.

>> Here is one of the docs (algorithms_server_locomotion.md) which may help.

This document is particularly useful because it shows exactly where an actuator-aware controller could fit into your existing architecture.

Having compared it with your locomotion campaign and your explanation of `clampJointTargetsToServoDynamics`, I would refine my earlier recommendation.

I would not start by replacing the gait scheduler, the swing Bézier planner, or the existing servo clamp. Instead, I'd introduce an actuator-aware trajectory coordination layer that can work with all three.

The document reveals several important architectural constraints.

## 1. Where the problem originates

Your current control path is:

CommandGovernor

Speed, cadence and stability limits

LocomotionCommandProcessor

Smoothed body twist

GaitScheduler

Global phase, leg offsets, duty factor

LocomotionStability

Support checks and liftoff holds

BodyController

Stance tracking, Bézier swing, reach projection

LegIK + gravity feedforward

Desired servo positions

Runtime servo dynamics clamp

Independent joint clipping after IK

Hardware bridge / servos

There are three architectural features worth preserving.

First, your gait has a global phase. `GaitScheduler` integrates one stride phase, then applies per-leg offsets. This provides a natural synchronization mechanism.

Second, `LocomotionStability` already owns liftoff permission. Introducing another independent controller that decides when a leg can leave stance would duplicate safety responsibilities and risk conflicting decisions.

Third, `BodyController` already has stateful foot trajectories. It maintains planted foot positions, reach boundaries, delayed releases, and swing-to-stance transitions. Treating it as a stateless function of gait phase would be incorrect.

These details make a simple phase-search algorithm more difficult than my earlier pseudocode suggested.

## 2. The most important discovery: phase and foot trajectory state are coupled

Your gait scheduler uses:

\\[ \Phi\_{k+1}=\operatorname{wrap}(\Phi_k+f_k\Delta t) \\]

Each leg then receives:

\\[ p_i=\operatorname{wrap}(\Phi+\mathrm{offset}\_i) \\]

But `BodyController` doesn't calculate every foot position solely from \\(p_i\\).

It also retains:

- Stance anchors and accumulated stance displacement.
- Stroke-length limits.
- Swing start and landing references.
- Stability-held stance positions.
- Contact-dependent swing adjustments.

Consequently, slowing the global phase without considering this state can change the physical stance trajectory and support transfer.

Your campaign's unsuccessful measured-lift clock experiment is consistent with that risk.

I would therefore separate gait timing from physical trajectory progress.

The global gait clock should continue to describe the intended coordination schedule, while individual trajectory segments should carry their own bounded progress and completion information.

That does not mean letting all six legs move independently. The support supervisor must still authorize stage transitions.

## 3. Add an actuator-aware trajectory coordinator

I would introduce a component between the gait/support decisions and the final joint commands.

Conceptually:

```
GaitScheduler
      |
LocomotionStability
      |
BodyController / foot planner
      |
LegIK
      |
ActuatorTrajectoryCoordinator
      |
Existing servo safety fences
      |
Hardware bridge
```

However, it needs a feedback path to the gait/body planning stages.

The coordinator should publish information such as:

```
struct LegMotionStatus {
    double estimated_lift_m;
    double predicted_clearance_m;

    double joint_tracking_error_rad;
    double remaining_motion_time_s;

    bool command_rate_feasible;
    bool lift_motion_complete;
    bool transfer_motion_complete;

    bool contact_confirmed;
    bool liftoff_confirmed;
};
```

These are proposed fields, not existing types in your document.

The essential distinction is between motion feasibility and support authorization.

The coordinator can predict whether the requested motion is achievable. It should not independently override `LocomotionStability` or the safety supervisor.

## 4. Make the planner actuator-aware before the final clamp

The biggest change should be how a foot trajectory is timed.

Instead of requesting the next time-based Bézier position regardless of actuator capacity, give the swing a local progress parameter \\(\tau\\).

The Cartesian trajectory remains:

\\[ p\_{\mathrm{foot}}(\tau) \\]

But its progress rate becomes constrained:

\\[ \dot{\tau}\leq\min_j \frac{v\_{j,\mathrm{safe}}} {\left|\frac{\partial q_j}{\partial\tau}\right|} \\]

This preserves the geometric swing path while retiming how quickly the controller traverses it.

Because your pipeline also applies reach projection, body-pose transforms, gravity compensation, and post-IK limiting, this bound should be evaluated against the actual final joint trajectory—not only an idealized Bézier path.

A velocity constraint alone is insufficient. You should also predict finite servo tracking response, especially at lift initiation.

For the first experimental implementation, I would retime the complete lift/transfer segment rather than attempting to optimize every control tick independently.

## 5. Keep support authorization separate

Your contact handling is already more sophisticated than the binary sensors might suggest.

`StateFusion` produces phased contact states, and `support_assessment` distinguishes different types of supporting and pending feet.

Your document also describes an opt-in layered support membership mechanism:

| Contact role           | Support-polygon membership        |
| ---------------------- | --------------------------------- |
| Confirmed load-bearing | Included                          |
| Hold-protected         | Included under defined conditions |
| Pending receiver       | Excluded                          |
| Scheduled stance only  | Not sufficient by itself          |

This is an appropriate foundation for the new architecture.

I'd have the trajectory coordinator report that a motion is ready, but keep `LocomotionStability` responsible for deciding whether the leg is allowed to lift.

For example:

\\[ \text{LiftoffAllowed} = \text{SupportSafe} \land \text{MotionReady} \\]

The first condition comes from your existing support logic. The second comes from the new actuator model.

A delayed leg should not consume its entire swing allowance while waiting for liftoff authorization. Instead, the planner should either reserve enough time for a feasible swing or explicitly skip that swing.

That directly addresses the delayed-release behavior documented in A17.

## 6. Use the existing simulator to validate an actuator observer

Your `RobotState` already has measured joint positions and velocities in simulation.

That creates an excellent opportunity: develop an observer using only information that will be available on the real robot, then compare its predictions with the simulator's hidden ground truth.

The real controller observer should receive:

- Previously issued joint commands.
- Elapsed time.
- Configured servo dynamics.
- Binary foot-contact events.
- Available body IMU data.

The simulator can separately provide actual joint positions for evaluation.

A useful observer state is:

\\[ x_j=(\hat q_j,\hat{\dot q}\_j) \\]

For the simulated critically damped actuator:

\\[ \ddot{\hat q}\_j= \omega_n^2(q\_{\mathrm{issued},j}-\hat q_j) -2\omega_n\hat{\dot q}\_j \\]

Use the known simulation parameters for initial validation, but treat them as model assumptions rather than values guaranteed to match physical hobby servos.

Also preserve a distinction between the physics-simulator feedback capability and the hardware capability. Your document explicitly states that the physics bridge provides reliable absolute joint positions while other bridges may not.

Avoid accidentally developing a controller that works only because simulation supplies feedback the real hardware lacks.

## 7. Exact files I'd change first

Based on the document, this is the order I would use.

| File                       | Proposed responsibility                                              |
| -------------------------- | -------------------------------------------------------------------- |
| `servo_dynamics_clamp.hpp` | Preserve existing limiter; expose diagnostics                        |
| `robot_runtime.cpp`        | Capture issued commands and update actuator estimates                |
| `control_pipeline.cpp`     | Carry actuator feasibility information into planning                 |
| `gait_scheduler.cpp`       | Support explicit timing holds without unintended phase jumps         |
| `body_controller.cpp`      | Maintain retimed lift/transfer state and delayed-release continuity  |
| `foot_planners.cpp`        | Evaluate swing paths using externally controlled progress            |
| `locomotion_stability.cpp` | Authorize liftoff using existing support gates plus motion readiness |

I would implement these incrementally, not change them all in one commit.

The initial observation-only predictor could be added without altering gait output, then validated against your existing lockstep tests.

## 8. A critical integration detail: runtime loop timing

Your document confirms that the bridge reads sensor state and writes the latest targets in `busStep`, while estimation and control execute on separate schedules.

This matters because the servo observer must model the commands actually written, not merely the targets calculated in `ControlPipeline`.

It also needs correct timestamps.

For example, if the control loop calculates a new target at time \\(t\\), but the bus doesn't write it until a subsequent tick, an observer that assumes instantaneous application will predict motion too early.

At 5 ms per tick, this delay is not necessarily negligible during an 80–200 ms swing.

I would maintain a timestamped history of applied commands and propagate the actuator model over each actual command interval.

This also gives you the information required to implement predictive swing timing without introducing accidental one-tick alignment errors.

## 9. My revised implementation plan

Phase 1 — Observation only

Add a timestamped actuator observer and compare estimated joint/foot trajectories against simulation measurements. Don't change commands.

Phase 2 — Actuator-feasible swing timing

Use the observer to estimate feasible lift and transfer durations. Keep existing support authorization and final joint clamps.

Phase 3 — Contact-aware coordination

Integrate segment readiness and touchdown events with existing support membership. Explicitly handle missed swing slots and delayed receiving support.

Phase 4 — Controlled comparison

Re-run the A19 reference route, reverse WAVE, gait transitions, and the existing support/safety regressions.

## One particularly important consideration

Your current pipeline includes gravity feedforward before the final servo clamp.

That means any actuator-aware planner must account for the final joint targets after gravity compensation. Otherwise, a trajectory can appear feasible in IK space but become infeasible once the gravity offsets are applied.

For the real robot, the model may also need separate loaded and unloaded response parameters. The estimator can use gait and contact information to select conservative bounds, but binary contacts cannot measure actual motor torque or load.

### My conclusion

The documents suggest your control stack already contains most of the pieces required for a sophisticated contact-aware hexapod controller.

The missing component is not another gait formula or clearance-height correction. It's an explicit link between:

Gait timing → feasible joint motion → predicted physical foot position → support transition readiness.

I would build that link while keeping your existing safety layers and tested gait behavior intact.

The single most valuable next source file would be `gait_scheduler.cpp`, specifically the global phase integration and the stance-hold logic that interacts with `BodyController`. That will help determine whether actuator-aware timing should be implemented as constrained global phase progression, local retimed swing segments, or a hybrid of the two.

>> Here is the code 

I've reviewed your `gait_scheduler.cpp` against the locomotion architecture document and the campaign results.

The code confirms an important point: your scheduler is already designed to accommodate gait slowdowns, but it doesn't have a reliable way to distinguish delayed physical movement from delayed permission to move.

I also see why previous experiments that slowed the global gait clock produced mixed results.

## 1. What your scheduler actually does

There is one global stride clock:

```
phase_accum = wrap01(
    phase_accum
    + dt.value * step_hz
      * load_phase_scale
      * measured_lift_scale
);
```

Every leg's phase is derived from that clock:

```
const double p = wrap01(
    phase_accum + blended.phase_offset[leg]
);

out.phase[leg] = p;
out.in_stance[leg] = (p < blended.duty_factor);
```

So you have a globally synchronized schedule, but you don't necessarily have globally synchronized physical movement.

A leg can be scheduled to swing while `LocomotionStability` or `BodyController` still holds it in stance.

Meanwhile, the global phase continues advancing.

This explains the A17 observation where a leg was released after 38.2% of its nominal swing interval had elapsed.

The scheduler had effectively spent part of that leg's swing time while it was still supporting the robot.

## 2. Three specific weaknesses in the current implementation

### A. Your phase slowdown is applied to all six legs

Both experimental clocks multiply the global phase increment.

`load_phase_scale` reduces it to 0.25 when a scheduled swinging leg is still in fused contact after the first quarter of swing.

`measured_lift_scale` reduces it to 0.5 when an early WAVE swinging foot has insufficient measured clearance.

That influences every leg, including legs which are already physically ready to advance.

It may also change the timing of touchdown and the next support exchange.

This is why a global slowdown is a poor substitute for explicit per-leg motion completion.

### B. The measured-lift experiment uses a timer shared by every leg

You have one:

```
double measured_lift_stretch_s_;
```

The age accumulates whenever any early-swing foot has insufficient clearance.

Consequently, one leg can consume the timing budget for a subsequent leg.

For example, leg A could spend 120 ms below the threshold. Leg B could then enter its early swing and have only 30 ms of slowdown remaining, even if B has barely started lifting.

That means the experiment does not actually provide a per-leg 150 ms lift-extension budget.

This is a genuine implementation limitation, although it does not by itself establish why the earlier screen degraded walking.

### C. Gait transitions are blended in elapsed wall-clock time

The transition blend uses:

```
alpha = std::clamp(
    elapsed_s / blend_s,
    0.0,
    1.0
);
```

The same applies whether the previous gait physically completed its expected leg movements or not.

As a result, a TRIPOD-to-RIPPLE transition can change phase offsets while a leg remains physically held.

That is particularly relevant to your campaign's large foot-target discontinuities during gait transitions.

The clock controlling gait-description blending is independent of the clock governing physical stride progress.

This is not inherently wrong, but it requires an explicit continuity mechanism when a leg is held and later released.

## 3. Two additional implementation details deserve attention

### The reported stride rate does not include the experimental slowdown

At line 324, the scheduler publishes:

```
out.stride_phase_rate_hz = FrequencyHz{step_hz};
```

But the actual phase increment is multiplied by `load_phase_scale * measured_lift_scale`.

For example, with `step_hz = 0.8` and a load scale of 0.25, the phase actually advances at 0.2 cycles/s while the published rate remains 0.8 Hz.

Similarly, `stance_duration_s` and `swing_duration_s` continue to describe nominal timing.

This matters because downstream foot planning uses frequency and duration information, including the stance stroke budget and swing trajectory timing.

I would distinguish:

```
struct GaitTiming {
    double nominal_frequency_hz;
    double effective_phase_rate_hz;
    double nominal_swing_duration_s;
    double actual_swing_elapsed_s;
};
```

I would not immediately replace all downstream uses of nominal frequency with effective frequency. That could change stroke length, foothold placement, and foot velocities. Instead, make the two meanings explicit and introduce new consumers deliberately.

### Reset handling could be more complete

`reset()` clears `measured_lift_stretch_s_`, but I don't see it resetting `drag_hold_s_`.

The non-walking branch clears `drag_hold_s` but doesn't explicitly reset `measured_lift_stretch_s`.

Those are small issues, but state carried across mode transitions can make experimental gait behavior harder to reproduce. I'd reset both accumulators consistently and add tests for WALK → STAND → WALK and explicit `reset()`.

These are code-review findings, not evidence that either issue caused the campaign's observed faults.

## 4. The change I would actually make

I would introduce an explicit distinction between scheduled swing and executing swing.

Currently:

\\[ \text{Leg phase}\longrightarrow\text{stance/swing decision} \\]

I'd evolve this to:

\\[ \text{Leg phase}\longrightarrow\text{requested motion} \longrightarrow\text{support authorization} \longrightarrow\text{executed motion} \\]

The existing global phase and offsets would remain responsible for ordering the six legs.

But each leg would also have a persistent motion execution state.

### Proposed states

Per-leg execution state

STANCE

Foot is intended to support the body

WAIT_LIFTOFF

Swing scheduled, support authorization pending

LIFT

Executing feasible vertical clearance motion

TRANSFER

Foot advances after predicted clearance

LOWER

Controlled touchdown using binary contact

SETTLE

Contact confirmed, receiving support checked

The crucial difference is that a leg waiting for authorization does not consume its actuator-motion time.

When it is eventually allowed to lift, it begins a new feasible trajectory from the last committed stance target or validated estimated state, rather than jumping into a partially elapsed swing.

This builds on your A17 delayed-swing work.

However, the scheduler must reserve a compatible global swing slot. It cannot allow the next leg to lift merely because the nominal clock says its turn has arrived. If the delayed swing cannot complete while preserving the required support margin, the coordinator must extend the schedule, reduce body motion, or skip that swing safely.

## 5. Where I would put the new code

I would avoid putting the new execution states directly inside `GaitScheduler::compute()`.

That function currently has a reasonably clear purpose: construct and integrate the requested gait description.

Instead, introduce a component such as:

```
class GaitExecutionCoordinator {
public:
    ExecutionPlan update(
        const GaitState& scheduled,
        const RobotState& estimated,
        const ActuatorPrediction& actuators,
        const SupportAssessment& support,
        double dt_s);
};
```

The coordinator would own persistent execution states and return an explicit plan for the moving legs.

It would be placed logically after scheduled gait generation and support evaluation, but before foot targets are committed by `BodyController`.

This requires some interface refactoring because `LocomotionStability` currently mutates `GaitState` and performs support gating. I would reuse that machinery, not create a second competing support-polygon calculation.

`BodyController` would then receive both the scheduled gait and execution plan.

For example:

```
struct LegExecutionPlan {
    MotionStage stage;

    double trajectory_progress;
    double trajectory_rate;

    Vec3 swing_start_body_m;
    Vec3 swing_end_body_m;

    bool motion_authorized;
    bool touchdown_confirmed;
};
```

The trajectory planner uses `trajectory_progress` for actual motion, while global phase still controls intended gait ordering.

## 6. The first code experiment I'd recommend

Before implementing this entire structure, I'd make one narrowly scoped, observation-only change.

Instrument, for each leg:

| Signal                         | What it establishes                      |
| ------------------------------ | ---------------------------------------- |
| Global phase                   | Scheduled gait position                  |
| Nominal per-leg swing progress | Expected movement                        |
| `stability_hold_stance`        | Existing hold decision                   |
| `support_liftoff_safe_to_lift` | Support authorization                    |
| Raw and fused contact          | Physical contact evidence                |
| Last emitted stance target     | Actual command trajectory starting point |
| Pre-clamp IK target            | Desired joint motion                     |
| Post-clamp command             | What the actuator receives               |
| Actual joint angle (sim only)  | Ground-truth tracking                    |
| Estimated foot clearance       | Predicted swing state                    |

Then identify three timestamps for every swing:

\\[ t\_{\mathrm{scheduled}},\quad t\_{\mathrm{released}},\quad t\_{\mathrm{contact\\\_off}} \\]

You can calculate:

\\[ T\_{\mathrm{authorization}}= t\_{\mathrm{released}}-t\_{\mathrm{scheduled}} \\]

\\[ T\_{\mathrm{unload}}= t\_{\mathrm{contact\\\_off}}-t\_{\mathrm{released}} \\]

These distinguish waiting for permission from physically taking too long to unload.

Add a third measurement for the time taken to reach predicted or measured safe clearance.

That will help decide how much of the available swing time should be reserved for support transfer versus actuator movement.

For the first active experiment, I'd then retime one delayed WAVE swing while keeping the remaining schedule and all safety limits unchanged. Use a fixed replay prefix so any difference at the release boundary is attributable to that change.

## 7. Why I wouldn't start with global phase-rate control

Your campaign has already shown that the main problem is not just an excessive stride frequency.

It involves:

- Leg motion beginning too late because support authorization is delayed.
- Joint targets losing vertical motion during independent slew limiting.
- Actual servo movement falling behind the issued commands.
- Support receiving feet not always settling before the next liftoff.
- Gait transitions changing phase relationships while feet are held.

A global slowdown acts on all of these indirectly. It doesn't distinguish which mechanism needs correction.

An execution coordinator can address them separately while preserving your existing proven scheduling and stability logic.

## My proposed next development milestone

Build a contact-aware, actuator-feasible WAVE swing executor without changing the global scheduler's basic gait timing.

The first acceptance test would be a repeatable reverse-WAVE case in which the delayed swing:

1. Starts from the last physically plausible stance configuration without a target jump.
2. Is authorized only when the existing support check permits liftoff.
3. Achieves the required lift before significant horizontal transfer.
4. Uses joint commands within the servo's achievable speed envelope.
5. Confirms touchdown through the binary sensor before entering receiving support.
6. Doesn't release the following leg until the support geometry permits it.

I'd keep your existing `clampJointTargetsToServoDynamics` and `clampJointTargetsTowardMeasured` untouched during this experiment.

The next source I would examine is `BodyController::update`, particularly the section that chooses between planned swing, held stance, and extra stance. That is where the new execution coordinator would need to integrate, and it will determine whether this can be introduced with a small interface extension or requires separating swing planning from support-state management.

>> here is the requested code

Having now examined `BodyController::update`, alongside `GaitScheduler` and your campaign, I can identify a much more precise insertion point for the redesign.

I would keep your existing gait scheduler, support logic, contact-height correction, reachability projection, and IK. The first structural change should be to how `BodyController` starts and advances a swing after the support system releases a leg.

Your code already contains much of what an execution coordinator would need. The missing piece is a persistent representation of a swing as a physical motion in progress, rather than primarily a position on the scheduled gait clock.

## 1. What the code reveals

The critical control path is around lines 369–425 and 551–655.

You already distinguish:

- `planned_stance`: what the scheduler intends.
- `support_hold`: whether support logic is retaining a foot.
- `effective_stance`: whether the foot is still assigned stance behavior.
- `use_stance_kinematics`: which trajectory generator actually runs.
- `recovery_touchdown`: how an unsupported leg returns during recovery.

This is more sophisticated than a conventional time-based hexapod gait.

The problem is in what happens when `use_stance_kinematics` changes from true to false.

Current delayed-release sequence

1\. Scheduled swing begins

Global gait phase enters swing, but the support gate may keep the leg planted.

2\. Stance hold continues

The global phase advances while the leg retains stance kinematics.

3\. Hold releases

The controller detects a delayed release and remaps the remaining scheduled swing interval.

4\. Retimed Bézier trajectory

The leg must complete its remaining motion before the scheduled stance boundary.

Your A17 work solved much of the target-continuity problem at step 3. But continuity is not the same as actuator feasibility.

A trajectory can start with a perfectly continuous position and still demand much more velocity than the servo can achieve.

## 2. The exact weakness I'd address first

In the delayed swing branch:

```
const double remaining = 1.0 - release_tau;

const double swing_tau =
    clamp01((tau - release_tau) / remaining);
```

This deliberately compresses the delayed swing into the time remaining before the next scheduled stance.

Suppose a swing would normally last 200 ms and support authorization is delayed until 40% of that time has elapsed.

Original swing

# 200 ms

100% of planned time

After 40% delay

# 120 ms

60% of planned time left

For an otherwise unchanged path, its required speed increases by:

\\[ \frac{1}{1-0.4}=1.67 \\]

Your `retimeSwingFromPlantedTarget()` also scales horizontal travel and lift by the remaining fraction, so this 1.67 multiplier is not a measured speed increase in your implementation. It illustrates the timing pressure. The actual requirement must be calculated from the resulting Bézier path and joint targets.

That is the first problem I would solve with actuator-aware execution: determine whether the remaining swing is physically achievable before committing it.

## 3. Five concrete code-review findings

| Location      | Observation                                                                        | Recommendation                                                                                       |
| ------------- | ---------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------- |
| Lines 551–571 | A delayed release inherits the remaining scheduled swing interval                  | Check actuator feasibility before committing the retimed swing                                       |
| Lines 607–613 | Delayed swing start is based on `last_emitted_target_`                             | Preserve this continuity mechanism, but distinguish emitted command from estimated physical position |
| Lines 633–649 | Lift height and horizontal motion can be modified separately                       | Calculate achievable clearance after all trajectory modifications                                    |
| Lines 677–811 | Contact-height and reach corrections occur after the nominal swing plan            | Include these corrections in actuator feasibility calculations                                       |
| Lines 837–841 | `last_emitted_target_` records the final Cartesian target before IK and servo slew | Name this as a planned/emitted Cartesian target, not a physical foot position                        |

There are also two details I'd investigate carefully.

### A. Delayed swing start uses a different frame conversion from held stance

In the held-stance branch, lines 518–525 use a coxa-relative transformation:

```
const Vec3 coxa = geometry_.legGeometry[leg].bodyCoxaOffset;
const Vec3 prior = coxa + body_rotation.transpose() *
    (last_emitted_target_[leg_index] - coxa);
```

But delayed swing initialization at lines 607–610 uses:

```
const Vec3 start =
    body_rotation.transpose() * last_emitted_target_[leg_index];
```

These are not generally equivalent.

The former reverses a rotation about the coxa; the latter reverses a rotation about the body origin.

That discrepancy may be intentional because the target can pass through different transformation paths, but it's worth checking against the actual provenance of `last_emitted_target_`.

I would add a unit test that reconstructs the same physical start point after both stance and swing transformations, including nonzero pitch and roll.

### B. Position retiming and reported velocity need to agree

Your delayed swing uses:

```
evalSwingPlan(plan, sw.tau01, p, v, ease_liftoff);
```

But the effective phase remapping is:

\\[ \tau\_{\mathrm{new}}= \frac{\tau-\tau\_{\mathrm{release}}} {1-\tau\_{\mathrm{release}}} \\]

If `evalSwingPlan()` computes velocity from `plan.f_hz` and `plan.swing_span`, that calculation needs to reflect the shortened execution duration.

Otherwise, the returned position trajectory and `target_vel` may not represent the same time derivative.

I can't establish whether this is currently incorrect without seeing `retimeSwingFromPlantedTarget()` and `evalSwingPlan()`, but I would test it explicitly using finite differences of the emitted positions.

## 4. The actuator-aware design I'd now implement

I would start with a small `SwingExecutionState` owned by `BodyController` or a new helper called from it.

```
struct SwingExecutionState {
    bool active = false;

    double progress = 0.0;
    double progress_rate = 0.0;

    double nominal_duration_s = 0.0;
    double feasible_duration_s = 0.0;

    Vec3 start_body_m{};
    Vec3 destination_body_m{};

    bool liftoff_confirmed = false;
    bool touchdown_confirmed = false;
};
```

The important change is that `progress` is integrated according to actuator feasibility rather than reconstructed every tick from the global phase.

For each candidate progress increment:

\\[ \Delta s\_{\max} = \min_j \frac{v\_{j,\mathrm{safe}}\Delta t} {\left|\frac{dq_j}{ds}\right|} \\]

Then predict joint response and check clearance before allowing significant transfer.

I would not use this velocity bound by itself. The observer must also account for existing tracking lag, and the coordinator must check that delaying a swing won't compromise the next support exchange.

### Execution logic

```
// Conceptual integration, not drop-in code.

if (leg_is_scheduled_to_swing && support_hold) {
    // Keep the existing stance/support behavior.
    // Don't consume local swing execution time.
    continue_held_stance();
}
else if (support_just_authorized_release) {
    // Preserve continuity with the previously emitted target.
    initialize_swing_from_previous_target();

    // Determine achievable lift and transfer motion.
    calculate_actuator_feasible_swing();
}
else if (swing_execution.active) {
    // Advance only as fast as the actuators can track.
    advance_feasible_swing_progress(dt);

    // Preserve existing post-plan corrections and reach limits.
    generate_corrected_foot_target();
}
```

The `continue_held_stance()` branch must still honor the existing rules that permit an authorized leg to begin lifting while its contact switch is ON. Otherwise, the robot could deadlock: it cannot lose contact until it is commanded to lift.

The coordinator would also need to communicate completion readiness to the scheduler. Otherwise, a locally retimed swing could be interrupted by the next global stance boundary.

## 5. One thing I would change from my earlier recommendation

Previously, I suggested implementing the coordinator after IK.

Having seen this function, I think that would be too late to own swing execution.

The execution state belongs at the foot-trajectory level, but its feasible progress rate must be calculated using joint-space constraints.

That gives you a two-way relationship:

BodyController swing execution

Owns foot trajectory and progress

Actuator feasibility evaluator

IK, final joint offsets, servo prediction

Support coordinator

Liftoff authorization, receiving support, timing

There is an important implementation consequence: `BodyController` is currently stateful, so trial evaluations of candidate swing progress must not call the normal mutating `update()` repeatedly.

I'd extract a pure trajectory-evaluation function that can calculate a candidate target without changing stance latches, swing commits, height integrators, or contact references. Commit the chosen candidate only once per control tick.

That prevents prediction from accidentally changing the controller's real internal state.

## 6. My recommended first experiment

Rather than implement the entire execution coordinator, I would run a feasible-duration diagnostic on your existing A19 architecture.

At each delayed WAVE release:

1. Capture the last emitted Cartesian target and last issued joint targets.
2. Generate the existing retimed swing without changing its output.
3. Sample the upcoming swing trajectory at multiple progress points.
4. Run IK and account for gravity feedforward.
5. Estimate the minimum required swing duration from joint movement limits and the servo response model.
6. Compare that duration with the time remaining before scheduled stance.

Log:

\\[ R=\frac{T\_{\mathrm{required}}}{T\_{\mathrm{available}}} \\]

Interpretation:

- \\(R \leq 1\\): feasible under the tested model and constraints.
- \\(R > 1\\): the current swing timing demands more than the model permits.

A velocity-only duration estimate is a lower bound, not a guarantee. Include acceleration, settling, and clearance requirements before treating \\(R\leq1\\) as physically feasible.

This gives you a direct answer to a question your campaign hasn't fully resolved:

How often does the controller schedule a swing that the actuators cannot physically complete in the remaining time?

If that ratio is frequently above one during clearance failures, you have strong evidence for actuator-aware swing retiming.

If it's usually below one but the feet remain loaded, receiving-support dynamics and physical load transfer deserve priority instead.

## My conclusion after reviewing all three code paths

Your architecture doesn't need to be replaced wholesale. It needs a better contract between the components that already exist.

- `GaitScheduler` decides when a leg should move.
- `LocomotionStability` and contact decisions determine whether it may move.
- `BodyController` should own how the physical swing progresses.
- An actuator feasibility layer determines how quickly it can progress.
- Your existing runtime servo clamp remains a final protective boundary.

The highest-value next step is the observation-only feasible-duration diagnostic, not a new active phase slowdown. It should tell us whether actuator speed is the binding constraint in each failed exchange and avoid repeating the regressions documented in your campaign.

The next two functions that would settle the design are `retimeSwingFromPlantedTarget()` and `evalSwingPlan()`. They define the actual path, duration and velocity semantics of the delayed swings, which are central to the next implementation decision.

>> could you provide me with a brief list of all the needed tasks

## Hexapod Actuator-Aware Locomotion — Task List

Based on the code and campaign documents, I'd implement the following tasks in order, preserving the existing controller and safety limits until the redesign is validated.

### Phase 1 — Diagnostics and baseline

- 1\. Freeze the current baseline: Preserve the A19 controller configuration, test results, and existing regression gates.
- 2\. Validate swing trajectory maths: Review `retimeSwingFromPlantedTarget()` and `evalSwingPlan()` for correct duration, velocity derivatives, and coordinate transforms.
- 3\. Instrument swing timing: Record scheduled liftoff, authorized release, actual contact loss, achieved clearance, and touchdown.
- 4\. Measure actuator feasibility: Compare required joint movement time with remaining swing time, including slew and servo tracking lag.

### Phase 2 — Servo motion modelling

- 5\. Implement a servo motion estimator: Predict all 18 joint positions and velocities from issued commands, without requiring encoder feedback.
- 6\. Validate the estimator: Compare predictions against actual joint measurements in simulation, especially during loaded liftoff.
- 7\. Add trajectory feasibility prediction: Evaluate proposed foot motion through IK, gravity compensation, joint limits, and predicted servo response.

### Phase 3 — Swing execution redesign

- 8\. Introduce persistent per-leg execution states: `STANCE`, `WAIT_LIFTOFF`, `LIFT`, `TRANSFER`, `LOWER`, `SETTLE`.
- 9\. Decouple swing execution progress from scheduled gait phase: Prevent support holds from consuming the leg's available physical swing time.
- 10\. Implement actuator-aware trajectory retiming: Adjust swing duration and progression before IK instead of relying on independent joint clipping.
- 11\. Preserve trajectory continuity: Start delayed swings from the last valid target/estimated position without Cartesian or joint-angle jumps.
- 12\. Guarantee lift-before-transfer: Require conservative predicted foot clearance and contact loss before significant horizontal swing.

### Phase 4 — Support and gait synchronization

- 13\. Integrate with existing support authorization: Reuse `LocomotionStability`, contact fusion, and support-polygon checks.
- 14\. Coordinate swing scheduling: Extend, defer, or skip swings safely when actuator motion cannot complete in the available interval.
- 15\. Implement contact-confirmed touchdown: Use debounced binary contact, settling checks, and conservative receiving-support logic.
- 16\. Handle gait transitions: Preserve trajectory continuity during TRIPOD/RIPPLE/WAVE transitions and changes in direction or yaw.

### Phase 5 — Safety and validation

- 17\. Retain existing servo clamps: Keep `clampJointTargetsToServoDynamics` and measured-angle protection as final safety fences; monitor when they activate.
- 18\. Implement bounded recovery: Handle missed liftoff, unexpected swing contact, missing touchdown, actuator stalls, and timeouts.
- 19\. Test against the existing baseline: Reverse WAVE, full 60-second mixed gait, support transitions, swing clearance, and directional progress.
- 20\. Validate hardware compatibility: Confirm the controller works with PWM servos, binary contact sensors, and no joint-position feedback; calibrate servo response under load.
- 21\. Run extended qualification: Repeatability, gait-transition regressions, safety tests, and the previously skipped endurance soak before production promotion.

### Suggested development priorities

| Priority        | Tasks | Deliverable                                            |
| --------------- | ----- | ------------------------------------------------------ |
| P0 — Diagnose   | 1–4   | Quantify why individual swings fail                    |
| P1 — Predict    | 5–7   | Validated actuator model                               |
| P2 — Execute    | 8–12  | Servo-feasible swing controller                        |
| P3 — Coordinate | 13–16 | Contact-aware synchronized gait                        |
| P4 — Validate   | 17–21 | Regression-tested controller ready for hardware trials |

My recommendation: Treat tasks 1–7 as the first development milestone, with no changes to actual walking behavior. Once actuator prediction is validated, implement the new swing executor behind a single experimental feature flag and compare it against your existing A19 baseline.

The ultimate goal is to make the controller plan motion that the servos can achieve, rather than generating ideal foot movements and clipping them afterward.

>> Recorded decision after the task list (2026-11-10)

Diagnose the delayed swing and leave the gait alone. Tasks 8–21 stay parked. Tasks 5–7 wait on one number the campaign does not have yet.

## The measurement

On the frozen five-flag route, at each delayed WAVE release, log

\[ R = T_{\mathrm{required}} / T_{\mathrm{available}} \]

for the swing `retimeSwingFromPlantedTarget` already commits. \(T_{\mathrm{available}}\) is the time from that release until the scheduled stance boundary. \(T_{\mathrm{required}}\) is the time the retimed joint path needs at the existing no-load rate, after the same gravity-angle offset the runtime adds before `clampJointTargetsToServoDynamics`. Record \(R\) next to that swing’s mid-swing clearance and contact load. Do not change a target.

\(R > 1\) means the shortened path itself is faster than the rate model. \(R \le 1\) means the rate model can traverse that shortened curve in the slot, and a clearance miss is then the independent clamp plus servo lag eating a lift that was already scaled down.

`retimeSwingFromPlantedTarget` multiplies travel, height, and `swing_span` by the remaining fraction. `evalSwingPlan` advances \(\tau\) with `f_hz / swing_span`. Wall-clock duration and the reported velocity use the same shortened interval, so Cartesian speed stays on the order of the original curve. The \(1/0.6 = 1.67\) factor is only what the path would have demanded if the height and travel had been left full size. The swing test locks that contract: the delayed curve starts on the planted point, and the liftoff tangent ratio is unchanged because the tangent and `swing_span` scale together.

## Frame check before trusting the log

`last_emitted_target_` is stored after the tilt, at the assignment near line 1372 of `body_controller.cpp`. Stance applies that tilt about the coxa (lines 1200–1204). The return to stance inverts that same coxa rotation, near line 1055. The delayed-swing seed does not. It inverts about the body origin:

```cpp
const Vec3 start = body_rotation.transpose() * last_emitted_target_[leg_index];
plan = retimeSwingFromPlantedTarget(
    resolveSwingPlan(kinematic_est, swing_motion, sw), start, remaining);
```

A held foot was emitted by the coxa rotation, so those two inverses differ by \((R^\top - I)\) times the coxa offset. At the reverse-WAVE pitch, roughly 0.07 rad, and a coxa 0.15–0.25 m from the origin, that is on the order of 10–15 mm. The swing unit test plants a point straight into the planner frame and never applies `body_rotation`, so it does not see this. Add a round-trip test at nonzero pitch. Leave the transform as it is until that test reports the error. The line numbers cited above (around 518 and 607) are from an older copy of the file.

## What stays out of this milestone

`load_phase_scale` and `measured_lift_scale` are default off. On the frozen route the published stride rate is the rate that is integrated. The shared `measured_lift_stretch_s_` timer is real, and one leg can spend another leg’s 150 ms budget, but that screen is also default off and is not the 24/27 result by itself. `reset()` clears the lift timer and leaves `drag_hold_s_` untouched; the non-walking branch does the opposite. Both clocks are off in the baseline.

Gravity feedforward is a joint-angle offset ahead of the clamp, with femur and tibia scales of 0.30 in the walk harness. The duration estimate has to include it. It is not a new clearance mechanism.

The per-leg stages `WAIT_LIFTOFF`, `LIFT`, `TRANSFER`, `LOWER`, and `SETTLE` match the split the code already has between scheduled phase and permission to move. `BodyController::update` must not be called as a speculative search; it latches stance, swing commits, and contact memory. That design waits until \(R\) says the shortened swing is over the rate limit on the swings that actually miss.

>> Measured result (2026-11-10)

The round-trip test and the rate trace are in. The gait output is unchanged. Against the uniform-slew off baseline, `first_physics_change` is none across 12,000 physics steps. The route is still 37/40, with the same three reverse-WAVE misses.

## Frame round trip

The delayed seed is expressed in the destination swing frame. Its 5.86 mm
difference from the untilted stance point at −0.07 rad pitch is the
difference between the body-origin and coxa pivots. The corrected
`test_swing_trajectory` checks that evaluating the delayed plan at release
and applying the swing rotation reproduces the previous emitted point.
The test covers level, pitch, and combined roll and pitch. Later
reachability, contact correction, and command slew still need route data
to characterize their effect on the issued target.

## Rate ratio

`HEXAPOD_WAVE_DELAYED_SWING_RATE_TRACE` is default off. When set, each delayed WAVE release logs \(R\) for the curve `retimeSwingFromPlantedTarget` already commits: 21 samples, landing blend, body-origin tilt, reach clamp, then IK. Time is joint travel at the configured directional command-rate limit, 4 rad/s in the WSL profile. `config.physics-sim-wsl.txt` does not enable gravity feedforward, so the logged bias is 0. A constant joint bias does not change \(R\); the unit test locks that.

The frozen route produced nine delayed releases, all in reverse WAVE. Every one has \(R > 1\). The largest single sample is 0.064 s, so the ratio is accumulated travel, not one unwrap. Tibia travel on these curves is 0.70–2.62 rad.

| Time (s) | Leg | Release \(\tau\) | Available (s) | Required (s) | \(R\) | Mid-swing peak | Mean load |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 30.015 | FL | 0.161 | 0.286 | 0.478 | 1.67 | 20.86 mm | 0.65 N |
| 30.255 | MR | 0.223 | 0.099 | 0.707 | 7.14 | 2.57 mm | 2.09 N |
| 31.480 | RL | 0.075 | 0.242 | 0.305 | 1.26 | 0.59 mm | 0.11 N |
| 32.120 | RR | 0.283 | 0.133 | 0.435 | 3.26 | 1.34 mm | 0.06 N |
| 33.425 | RR | 0.181 | 0.213 | 0.372 | 1.75 | 1.69 mm | 0.32 N |
| 35.140 | FL | 0.402 | 0.174 | 0.186 | 1.07 | 0.29 mm | 3.38 N |
| 35.320 | MR | 0.111 | 0.192 | 0.498 | 2.59 | 2.98 mm | 1.27 N |
| 36.725 | MR | 0.118 | 0.227 | 0.449 | 1.98 | 3.33 mm | 1.97 N |
| 37.620 | RR | 0.037 | 0.227 | 0.468 | 2.06 | 2.05 mm | 0.39 N |

The rear-left miss and the loaded front-left miss are delayed releases, and they are the two ratios closest to 1. The middle-left miss at 36.005 s (0.01 mm, 0.41 N) has no delayed-release row. Swings with \(R\) from 2 to 7 still cleared the 1 mm middle-half gate, because the command clamp then shortens whatever curve was committed.

The sampled retimed Bézier is over the configured rate budget on every delayed release. The estimate starts at the first planned sample and omits the move from the previous issued command, later target corrections and physical tracking. That fact does not separate the three clearance misses. The execution-state machine stays parked.

>> Six aligned samples (2026-11-10)

Confirmation only. No command, planner, limit, or default changed. Source is the five-flag off log `selective-joint-split/off`, which carries the attribution trace, the foothold trace, and the physics trace on one clock. Sequence is `(time_us - 1_002_000) // 5000 + 2`. The sample inside each swing is the middle-half tick of greatest sphere clearance, which is the tick the 1 mm gate scores. A cleared swing is another reverse-WAVE swing of the same leg. Body Z is the attribution frame, positive upward. Sphere clearance is the physics `plane_clearance_m`. The contact-screen column is `contact_screen_delta_z_m`. It accounts for the whole pre-reach to emitted Z change on these ticks, so there is no separate reach stage.

| Swing | Gate time | τ | Body z | Pitch | Mean load | Pre-IK Cartesian projection | Measured sphere | IK | Slew at gate | Servo at gate | Mid-swing slew | Mid-swing servo |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| RL miss | 31.615 s | 0.75 | 158 mm | +0.034 | 0.11 N | 7.2 mm | 0.59 mm | 0.0 | −2.1 mm | 10.0 mm | 6.6 mm | 11.0 mm |
| RL cleared | 30.470 s | 0.75 | 161 mm | +0.039 | 1.16 N | 13.1 mm | 1.87 mm | 0.0 | −6.2 mm | 18.2 mm | 35.9 mm | 9.7 mm |
| ML miss | 36.165 s | 0.67 | 155 mm | +0.041 | 0.41 N | 16.1 mm | 0.01 mm | 0.0 | 9.3 mm | 4.3 mm | 28.5 mm | −7.6 mm |
| ML cleared | 30.780 s | 0.73 | 161 mm | +0.024 | 0.00 N | 12.3 mm | 7.35 mm | 0.0 | −6.5 mm | 12.6 mm | 21.9 mm | 13.4 mm |
| FL miss | 35.245 s | 0.74 | 156 mm | +0.036 | 3.38 N | 12.8 mm | 0.29 mm | 0.0 | −0.6 mm | 13.5 mm | 0.9 mm | −1.3 mm |
| FL cleared | 31.200 s | 0.73 | 160 mm | +0.031 | 0.00 N | 23.1 mm | 22.1 mm | 0.0 | −8.4 mm | 11.1 mm | 5.7 mm | 20.5 mm |

Slew is pre-slew FK minus issued FK, in body Z. Positive means the clamp lowered the foot. Servo is issued FK minus measured FK. Positive means the measured foot is below the command. Mid-swing is τ from 0.25 to 0.60 on that swing only.

Inverse kinematics is 0.0 mm on all six gate ticks and all six mid-swing bands. That part of the attribution stands.

The leg-wide reverse-WAVE means do not describe these swings. The published rear-left split was 15.7 mm of slew and 24.0 mm of servo, across every rear-left mid-swing in the segment. This miss is 6.6 mm and 11.0 mm, same direction, smaller. The published middle-left split was 6.5 mm of slew and 17.4 mm of servo. This miss is 28.5 mm of slew, and the measured foot sits 7.6 mm above the issued command through the mid-swing band. The contact screen had already raised that target by 14.6 mm before the clamp. The published front-left note said that foot was not this hole. At the scored tick the pre-IK Cartesian target projects to 12.8 mm of sphere clearance and the measured sphere has 0.29 mm, with 3.38 N across the swing. The slew term there is under 1 mm.

The cleared rear-left swing is a weak match: 1.87 mm and 1.16 N. The cleared middle-left and front-left swings are unloaded.

No correction follows. The five-flag baseline stays. The corrected origin-seed test preserves the emitted stance point. The execution-state machine and the servo observer stay parked. A slew or timing change is not justified by these six samples.

>> Diagnostics complete (2026-11-10)

The six samples are the last measurement in this investigation. The three misses do not share one mechanism, and the leg-wide averages are not the explanation of those events.

- Rear-left: both slices reduce clearance on the miss, and the cleared swing loses more height to slew (35.9 mm against 6.6 mm). Slew loss does not predict the miss.
- Middle-left: the clamp removes 28.5 mm, and the measured foot is 7.6 mm above the issued command. The published 6.5 / 17.4 split does not describe this swing.
- Front-left: the pre-IK Cartesian target projects to 12.8 mm of sphere clearance. The foot is at 0.29 mm and the swing carries 3.38 N. Slew is under 1 mm. This sample is contact and load transfer.

Inverse kinematics matches the Cartesian height. The post-reach Z change on these ticks is the contact screen. A large slew loss can accompany a cleared swing. Servo error can have either sign. An over-budget bezier can still clear.

The samples say what happened at the scored instants. They do not reconstruct every earlier cause. That limit is not a reason for another trace.

Disposition:

- Delayed-swing feasibility is closed. All nine releases have \(R > 1\), and the ratio does not sort clearance.
- The six-sample audit is closed. Keep the event rows above. Do not replace them with the leg-wide means.
- The delayed-swing seed already round-trips in the destination frame.
- Actuator retiming, the servo observer, and the execution-state machine stay parked.
- The five-flag controller stays the product baseline. No slew, timing, trajectory, or safety change.

Reopen only for a new mechanism, a changed requirement, or a controller that improves the full route without the regressions already scored. The three misses remain known limitations.

>> Where a future correction would sit (2026-11-10)

No correction is selected. If one is reopened, it belongs to the mechanism, and it does not belong in `clampJointTargetsToServoDynamics`.

| Miss | Location | What would change |
| --- | --- | --- |
| Rear-left and middle-left, lift lost after a Cartesian target that IK already matches | `BodyController`, on the trajectory it is about to commit | A feasible clearance path before IK. Not a joint edit after IK. |
| Front-left, 12.8 mm of projected pre-IK sphere clearance, 0.29 mm measured, 3.38 N | Existing support and contact decisions | Receiving support and unloading before the transfer. More swing height does not unload this foot. |
| Delayed-swing origin seed | Swing start inside `BodyController` | Preserve the emitted point through both transforms. |

`GaitScheduler::compute()` stays out of it. A global phase change moves all six legs, and that already failed. IK stays out of it. The Cartesian height already matches.

A feasibility report has to see the Cartesian target `BodyController` actually emits, including the contact-screen raise, then IK, then the command the clamp would issue. That report cannot be filled in `ControlPipeline` before `BodyController` runs, because the swing does not exist yet. Diagnostic fields only, until a candidate beats the frozen five-flag route on completion, clearance, collection, and loaded swings. The controller stays as it is.

>> Parked reopen tests (2026-11-10)

Two offline questions are the only candidates that are not a repeat of a scored screen. Neither is authorized to change the five-flag controller.

**Clearance-priority joint command, rear-left and middle-left.** Search the rate box around the previous issued command, not around the measured angle. Score the servo response and the contact impulse, not the Jacobian of the command alone. Report the horizontal miss as well as the sphere clearance. Stop if no command inside the box raises the measured clearance by a useful amount. The middle-left mid-swing foot is already 7.6 mm above the issued command, so a higher commanded foot is not automatically a higher foot. Uniform scaling and the toe-down refusal already failed the route. This search is not those screens.

**Body shift before the front-left liftoff.** A small pose or translation that stays inside the current support margin and body-height limits, applied while that foot is still in stance. The measurement is the front-left impulse before release. Stop if the load does not fall, or if tilt, slip, or the support margin gets worse. This is not another receiver-foot lower, stance squat, or lean-sign flip. Those were scored and rejected.

Swing-path optimization waits on the joint-command search showing spare capacity the current bezier cannot use. Dynamic leg order and a full offline gait search stay below that. A hardware bench of the MG996R does not explain these simulation misses.

Both parked tests were run on 2026-11-10. Neither clears its stop condition. The controller stays frozen.

The joint-command search used the five-flag servo trace at the scored ticks (rear-left 31.615 s, middle-left 36.165 s). One hundred twenty-five commands fill the one-tick rate box around the previous issued command. Each is held for 40 ms in the free critically damped servo (`ωn = 25`, `ζ = 1`) and scored with forward kinematics. Contact force is not in that model.

| Tick | Kinematic clearance of the measured joints | Gain of the best command over the issued command | Horizontal shift |
| --- | ---: | ---: | ---: |
| Rear-left 31.615 s | −1.1 mm | +1.7 mm | 3.2 mm |
| Middle-left 36.165 s | +16.5 mm | +1.3 mm | 2.2 mm |

The middle-left collision sphere at that tick is at 0.01 mm. The 16 mm estimate comes from server forward kinematics of the logged joint angles, placed with body height and pitch only, then lowered by the 18 mm radius. The physics tibia shaft is one radius shorter than the 104 mm kinematic reach, and the sphere centre sits at the end of that reach, so the two numbers are not yet the same point in the same frame. The rate-box result that does stand is the differential: the best command inside the box gains about 1.5 mm of that kinematic height. That is not a useful clearance command, and it does not by itself prove the sphere is kinematically clear.

The body-shift check used the measured feet at 35.025 s, the last six-foot sample before the front-left swing. A minimum-norm vertical balance gives the front-left 3.33 N, next to the swing's 3.38 N mean. Moving the centre of mass 20 mm toward the other five feet, which stays inside their polygon, lowers that share by 0.47 N to 2.86 N. The foot is still loaded.

Removing the three misses is a goal. Replaying the original servo commands matches the live front-left sphere when the contact solver is restarted from the saved ADMM rho. The saved accepted-physics time is 34.9017 s and the first complete bus sample aligns to live route time 34.895 s. The replay peak is 0.559 mm at 35.27 s. The live peak is 0.559 mm at 35.26 s. The joint state stays within 1e-9 rad for the first 0.38 s. A checkpoint at 34.20 s, before the leg is released, leaves the recorded joint state at 0.23 s, which is before that peak, so it cannot yet host a search of the unloading. The later checkpoint covers the pre-liftoff receiver experiment in the [campaign record](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#receiver-contact-before-the-liftoff-guard-expires-2026-11-11).

## Bounded handoff follow-up (2026-11-11)

The [campaign scorecard](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#bounded-handoff-and-physical-swing-paths-2026-11-11)
records the rejected hold extensions and the physical trajectory screens.
The observed release occurs as the phase window expires while the exclusion
margin still fails. A longer hold, with or without reduced body demand,
keeps front-left loaded longer and delays front-right contact. The static
six-foot minimum-norm model describes one possible force distribution.
Front-right had zero load at the sampled instant, so use actual support
contacts and timed load transfer to evaluate a proposed body shift.

The replay tool's optional `contacts` trace adds world X/Z, normal impulse,
link angular speed and solver status to the sphere clearance. The world
sphere trace scores the physical response directly, without converting
the pre-IK Cartesian projection into an issued or measured toe position.


## A shared landing reference for swing and stance (2026-11-11)

The WAVE tests identify a coupling between exchanges. A receiving-foot
correction changes when the outgoing foot lifts. The resulting changes
to body motion and contact timing alter later stance strokes and landing
geometry. A successful local correction can leave the next loaded
foot tracking an incompatible horizontal command. The short paired
transfer cleared the original foot by 7.43 mm, then the same foot
delivered +0.400 N·s at the following touchdown. A matched coxa limit cut
that impulse to +0.162 N·s, and the speed excursion returned one stride
later. A redesign needs to control the state passed between exchanges.

The current controller has separate sources for the scheduled phase,
the contact evidence, the commanded swing endpoint and the stance
anchor. An ordinary new plant can return to nominal stance XY even if
the landing foot is elsewhere. Delayed swing has a special seed from
the last emitted target. Independent joint limiting runs after those
choices and can deliver a third trajectory. The stance planner should
inherit the landed reference through the same joint and workspace limits
that the swing planner used.

### Execution and feedback contract

1. **Schedule a request.** Keep the gait scheduler responsible for order,
   nominal phase and desired stride. Have a per-leg executor track the
   actual lift, transfer, descent, receiving support and stance. It reports
   missed or delayed slots and remaining time. Other legs keep their phase
   progression while the governor responds to a support shortfall.
2. **Commit a reachable landing.** Start from the previous issued joint
   target and available motion evidence. Check a short lift-to-landing path
   against joint-rate limits and workspace. Carry the intended landing XY,
   ground-relative horizontal velocity and the final feasible issued target
   into the handoff. Reduce horizontal excursion when the selected landing
   and its arrival speed cannot fit the time remaining.
3. **Transfer the reference at touchdown.** Use observed contact and
   compatible foot motion to seed horizontal stance from the achieved
   landing. Keep commanded position continuous across the boundary and
   approach the stance velocity over a bounded interval. Keep a separate
   nominal placement for the next swing. Early grazing can interrupt
   descent or trigger recovery, while sustained support is the signal that
   permits another leg to lift. A contact switch indicates contact. In
   simulation, use normal force and signed friction impulse as scoring
   oracles. On hardware use available motion and contact provenance, with
   a conservative mode when joint state is commanded-only.
4. **Close the loop on feasibility.** Report requested, issued and measured
   foot motion and an explicit reason for any limited stroke. Feed remaining
   support margin and reachable stride into the body-demand governor before
   the next exchange. The velocity-tracking integrator should receive the
   same limit information so it can avoid building extra demand during a
   support or slew restriction. Keep height, tilt and solver safeguards.

### Body reference and foothold reference

A planted foot is fixed in a support reference frame while the commanded
body pose advances through it. Stance targets should come from the same
feasible body reference pose and twist for all support legs. A measured
foot pose seeds the anchor at touchdown. Continuously replacing the
stance anchor with measured FK would make the stance command follow slip
and spend less of its stroke driving the body. The estimated body pose
checks the landing and the support margin. The commanded body reference
generates the stance stroke. Preserve their timestamps and evaluate their
tracking error explicitly.

At release and touchdown, record the previous issued joint target, new
Cartesian reference, new issued target and measured state on one timeline.
An exact same-frame round trip checks position continuity. Physical
clearance, contact impulse and world-foot speed check the dynamic handoff.
Repeated low-clearance swings that never become airborne go back to the
liftoff and trajectory-feasibility stages.

### Ownership in the existing stack

- `GaitScheduler` continues to propose step order and nominal timing.
  `LocomotionStability` supplies support eligibility to the per-leg executor.
  A release is committed only from a live support check or an explicit
  recovery decision.
- Keep stateful stance integration in `BodyController`. The executor supplies
  the landing anchor and a velocity ramp at the handoff. Candidate geometry
  and rate checks should be pure so a rejected proposal cannot advance
  contact, swing or stance latches.
- `RobotRuntime` records the final target after joint and safety limiting.
  The following tick feeds that state back to the executor together with
  its timestamp. When actuator acknowledgements exist, keep acknowledged
  targets separate from queued and issued targets. Preserve the distinction
  between command echo and measured position.
- `CommandGovernor` consumes remaining feasible stroke and support readiness.
  It slows requested body motion before a missed transfer runs out of swing
  time. Measure the effect on ordinary progression and account for a delayed
  or skipped step explicitly.

### Implementation sequence

- Test the landing boundary in isolation using the existing WAVE route and
  the matched early-transfer perturbation. Log which legs arm, actual
  contact time, command discontinuity, issued-versus-measured XY, stance
  impulse and path collection through successive touchdowns. Compare to
  the identical prefix with the new handoff disabled.
- If the boundary reduces recurrent impulse, expose one per-leg handoff
  contract shared by swing and stance. Start with the existing planners.
  The first new solver should be a bounded feasibility search over the
  landing and the next support exchange. It needs to score landing position,
  terminal foot velocity, time to receiving support and remaining stance
  travel together. It can reuse existing IK and directional slew checks.
- Keep the ordinary 60 s reference, the perturbed route and isolated motion
  scenarios as acceptance cases. Require full completion, at least the
  existing clearance and collection scores, and no new holds or velocity
  excursions before retaining a new default. Include planned swings that
  were skipped in the score. Check both the repaired exchange and subsequent
  exchanges for transferred load or drag.


### First rate-feasible execution batch (2026-11-12)

The [campaign scorecard](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#rate-feasible-swing-execution-2026-11-12)
records the issued-target starting state, directional waypoint bounds,
and the selected two-segment path. The live case improves the ordinary
route from 37/40 to 39/40 and the perturbed route from 34/40 to 38/40.
The remaining middle-left foot still drags. Its available time and the
minimum candidate slot should be evaluated upstream while the outgoing
support is still available. That gives the governor a chance to reserve
time or reduce the next stance stroke. This is a short-horizon feasibility
feedback problem. An extra wait at the liftoff boundary already made
the front-right transfer later.

The next implementation should first forecast the issued target at
liftoff from the current stance stroke, then compare the forecast with
the target actually accepted at release. If the forecast is useful,
pass a per-leg time deficit and feasible landing displacement to the
governor. Preserve the other legs' committed flights. Score body
progress, realized lift, support time and subsequent touchdown together.


### Stance-exit forecast and body motion during swing (2026-11-12)

The stance-exit preview and the [measured comparison](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#stance-exit-preview-and-moving-ground-reference-2026-11-12)
establish that the issued leg pose can be forecast in an ordinary
support exchange. Middle-left still drags because both the outgoing
command and the chassis pose consume clearance. The matched trial
separated the effects. Reducing the outgoing command depth freed joint
travel. Raising the toe in the release body frame still failed to
separate it from the floor as the body tilted and dropped.

The planner should budget clearance in a ground frame over the whole
support exchange. Start with the observed plant plane and a short
forecast of body height and attitude from the native state. Transport
the world lift and touchdown constraints into the body pose at each
sample. Verify the resulting joint rates and landing velocity with the
same trajectory and IK branch used for the issued command. Compare
both the body prediction and toe prediction against live results.
Mark plans stale on contact loss, a support hold, or a material pose
forecast change. The one-shot moving-plane trial also dragged. The
reverse-route census favours using a short forecast and refreshing it
during flight. Keep the ground-frame landing reference committed. Any
updated command should start from the last issued angles, stay inside
the directional slew envelope and reserve time to receive support.

Test the forecast against fixed-body and rate-transported replay on
other releases, including the front-left case where the existing
screen helps. Before requesting more time, evaluate a bounded change
to outgoing stance geometry together with a feasible landing.
Preserve existing committed flights and support eligibility. Score the
outgoing foot clearance, touchdown timing and load, next receiver
support, fusion health, and full-route progress together.


### Refreshed reference outcome and next support exchange test

The [refreshed-reference scorecard](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#refreshed-ground-reference-and-swing-deadlines-2026-11-12)
compared a one-tick body forecast, live phase, and bounded actuator
compensation on the same middle-left release. Live phase reached the
committed ground touchdown command before the gait changed state.
Physical lift still missed, and later support exchanges regressed.
The outgoing leg was lightly loaded in the early-unload trial and the
same two other feet still bore most of the chassis weight. The
diagnostic now records forecast and actual swing duration.

The next matched test should isolate the support-side contribution.
Use the recorded six-foot contact positions and normal impulses to
identify which remaining stance targets can counter the roll and
height loss while the outgoing leg's joint command is replayed. First
verify that the support intervention reduces body motion and improves
physical toe separation on the captured exchange. Preserve the
existing support eligibility and actuator bounds. If it helps, select
the adjustment from live support geometry and measured body motion,
with the touchdown point and arrival window shared by both planners.
Score the following receiver's load acceptance, foot clearance, and
full-route progress before retaining execution.


### Support exchange replay outcome

The [matched support replay](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#matched-support-exchange-and-receiver-reach-2026-11-12)
showed that the stance legs can create toe separation with the outgoing
joint commands held fixed. It also showed two costs. Raising the chassis
changes the loaded leg angles and delays the next receiving foot.
The changed contact sequence also advances the live gait past the
interval in which the extra clearance is needed.
The fully live stance adjustment improved reverse collection and cut
mid-swing contact, with the same targeted clearance and receiver gaps.

The next admission check should consider the outgoing swing, current
support pose, and receiving foot as one timed exchange. Use the
stance-exit preview to test the directional joint travel and observed
ground targets together. Check that the support pose allows the
outgoing toe to rise during the actual middle half while the receiver
can reach its ground target within the same exchange. When a receiver
needs a shorter reach, resolve that landing while it is still in swing
and carry the same world reference into stance. Revalidate remaining
joint travel as phase and measured body pose change. Test this first
on the captured exchange, then through the live route with the
existing support, clearance and actuator limits.


### Coordinated exchange outcome and the following stance

The [coordinated exchange screen](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#coordinated-support-liftoff-and-receiver-touchdown-2026-11-12)
cleared the original middle-left swing in the live controller and
landed front-right 5 ms earlier than the reference. Keeping the
landing point through stance reduced the disturbance. Recovering the
unloaded middle-right support also restored clearance on the very
next rear-right swing. The subsequent receiver and rear-left misses
keep this path unqualified for the full route.

The next planner iteration should preview through the following
exchange. Give each current support a reachable world contact
reference and each receiver a time to reach and accept load. Use
the measured joint state and directional rate bounds to check that
the outgoing foot can clear within its live phase. Then evaluate
whether the planned torso motion leaves the other supports inside
their reach for the following release. Refresh these checks over
the short motion forecast and keep the existing liftoff gate.

Use two explicit transition cases in the next test. A scheduled
support that has lifted after bearing load can be recovered to a
reachable ground target while it is unloaded. A receiver that has
yet to touch down needs its own feasible landing trajectory carried
into stance. The later front-left hold in the coordinated route
belongs to the support-loss case. The two-exchange trace showed
that front-right carried load earlier in that stance. Rear-left's
authorized drag still requires a separate outgoing-path check. Score the target swing,
the next two exchanges and full-route clearance before retaining
any execution change.


### Two-exchange preview and durable support

The [two-exchange preview](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#two-exchange-support-preview-2026-11-12)
now forecasts two scheduled releases and searches for a shared world
landing point for a receiver that is still unloaded. It exposes the
directional travel, ground gap, reach reserve and observed contact
history. The forecast can inform placement before the first release,
with a larger timing allowance at the second.

The later front-right stance carried load and then lost it with the
toe close to the plane. The next test should preserve support after
initial contact. Replay a reachable receiving point and check that
load remains on it through the following release. Compare toe and
command gap, contact duration and normal load as the torso moves.
Keep the existing support gate authoritative and evaluate both
subsequent exchanges before adopting a change. Use the separate
outgoing travel shortfall to test rear-left's nominal path.


### Retain support and reserve time before release

The [retention and cadence trials](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#support-retention-and-a-cadence-reserve-across-two-swings-2026-11-12)
removed front-left's hold and found a cadence reserve that also
cleared the following middle-right and rear-left swings. Triggering
the reserve from the two-exchange preview worked on the reference
route. The early-transfer perturbation changed the upstream contact
sequence enough that the earlier recorded world references and
time windows no longer matched the exchange. That route still fails.

Replace those upstream fixture inputs with references selected
from measured stance, the live swing plan and the estimated ground
point. First test whether the original coordinated middle-left
release and front-right touchdown survive the early-transfer
perturbation with this selection. Keep the selected world point
through verified contact and retain enough reachable normal
preload to support the next release. Use the cadence advisory to
reserve time before the affected swing, with revalidation when
the actual support sequence changes. Score physical clearance
and load through both subsequent exchanges and the full route.

### Reserve time through observed load transfer

The [live handoff trials](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#live-release-and-receiving-foot-handoff-2026-11-12)
separated outgoing release timing, measured starting geometry,
receiving-foot placement and the time budget. Earlier commands
alone missed the perturbed clearance gate. Reserving cadence and
planar speed together cleared that exchange on both routes. The
perturbed route still lost front-right support during the later
front-left release. Retaining the observed landing point reduced
the gap substantially and left the later release held.

The issued angle capture showed that rate limiting preserved the
stance target height. Tracking lag left the physical toe above
the plane. Projecting the stance anchor one servo response time
ahead restored front-right load at the next release, removed a
90 ms hold on the perturbed route and cleared its later swing.
The reference remained 38/38. The perturbed route reached 38/39
and lost some reverse collection. Its remaining front-left miss
occurred before either intervention, during a brief re-entry to
stance kinematics after swing began.

Separate that interruption from the repaired tracking case.
Capture the issued and measured joint state when the early
swing resumes and compare its remaining slot with the actual
waypoint travel. Generalize the two later exchanges using the
measured contact history and body motion across both releases.
Preserve the support gate. Score completed and skipped swings
as well as route travel.

### Give an interrupted swing a feasible remaining slot

The [interrupted swing replay](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#resuming-an-interrupted-swing-2026-11-12)
isolated a 25 ms return to stance. The resumed path needed
more joint travel time than the phase forecast allowed. Later
in the swing, chassis tilt and height loss absorbed nearly all
the local toe lift. Short fixed joint paths still dragged.
Recomputing a short world path with body-motion projection
after authorized resumption cleared the reference and first
perturbed route with the earlier handoff trial active.

The trigger also ran without a fixed leg or timestamp. A second
perturbation completed when it had previously stopped, and its
resumed path still missed clearance. The third perturbation
had no eligible resumption and retained its stop.

Keep the release authorization in the current stability path.
The per-leg executor should search lift and landing pairs from
issued and measured state, and return a feasible remaining
duration to the scheduler. Reserve extra time for that leg only
if the next support exchange has enough margin. Verify the
world toe using the current pose throughout execution. Score
each interruption and resumption, physical touchdown, cadence,
reverse progress and the following two releases on the same
input streams.

### Validate support over each servo response window

The [local slot trial](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#reserving-a-local-swing-slot-2026-11-12)
found that a full-slot constant-twist forecast could discard
supports that remained loaded in the measured trajectory.
Checking the next 40 ms and re-evaluating each tick allowed
the interrupted front-right leg to finish at 355 ms, with
confirmed contact and 5.13 mm of physical clearance. Its
stance handoff was continuous. Tail-only and stretched-phase
execution produced the same physical records with different
phase-window clearance scores. Use elapsed flight time as
an additional score when comparing scheduler changes.

The later rear-left foot took 6.35 N at release and lost the
first lift to the joint-rate limit. Shortening its path after
release left it grounded in the matched replays. Use the
rolling geometric gate for a reserved slot and test whether
the next stance set actually assumes the load before the next
lift. Evaluate joint travel from the issued stance target and
close the current slot on confirmed touchdown. Follow both
releases through the live gate before retaining a scheduler
change.

### Measure readiness before committing the next release

The [release preparation trial](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#prepare-the-outgoing-foot-before-release-2026-11-12)
transferred rear-left's load to the neighbouring feet before
release. Its live swing gained 50 ms and reached 3.86 mm of
physical clearance. The longer perturbed route improved from
35/40 to 37/40 on the same stretched-phase score. Fixed-command
replays confirmed the load transfer and stayed grounded while
chassis motion absorbed the local joint lift.

The broader selector tried a same-row opposite foot and an
adjacent foot on the same side. A feasible support polygon,
enough ramp time and a joint-travel deficit still left the
front-left release loaded. Use those estimates to screen
candidates, then verify the receiving stance from measured
contact history and issued-to-measured tracking. Measure the
outgoing toe's feasible lift in the moving body frame, and
carry the prepared state through actual release. Evaluate
the next two releases before extending preparation to a
wider set of legs.

### Resolve the stance target before testing support readiness

The [front-left load-transfer screen](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#transfer-front-lefts-load-before-its-swing-2026-11-12)
found four geometrically available supports. The receiving
correction for front-right passed reach and exact IK, then
a later touchdown-retention stage replaced it with its
own stance target. An earlier layer could therefore report
a feasible preload that never reached the outgoing command.

Build one stance target from the touchdown anchor, commanded
stroke and requested preload. Project the composed point
once and budget travel from the last issued joint state.
Return the final reachable depth, issued joint progress and
observed contact to the support-exchange planner. Treat the
receiving foot's load as conditional until that progress
agrees with the observation. Score the next release as well
as the immediate one so that changing which foot drags is
visible in the acceptance result.

Applying the ground-relative preload after retention
restored front-left lift on the longer perturbed route.
Two earlier rear-left swings still missed. The first had
time and little normal load, but joint-rate limiting
removed the Cartesian lift at release. The second spent
40 ms waiting for support and had no feasible lift and
landing in the remaining slot. Keep those decisions
distinct in the per-leg executor. Allocate rate to lift
on the first and return the time deficit to the scheduler
while the second is held.

### Prepare lift while the foot is still in stance

The [rear-left experiments](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#resolve-the-two-remaining-rear-left-swings-2026-11-12)
showed that a fixed world XY could consume most of the
joint travel budget, even for a short vertical lift.
The shortened path still lost its extension when the
support margin became negative. Treat the reservation as
conditional over its entire execution.

Preserving the original swing and easing the outgoing
toe upward within the stance height limit gave it a more
favourable start. In the longer route, that change also
brought right-middle's subsequent touchdown forward and
removed the next rear-left hold. That second benefit was
coupled to the preceding exchange. A separate late
correction can intervene after the original deficit has
already disappeared.

Use issued and measured joint state to estimate lift and
touchdown time from the final bounded targets. Re-evaluate
after each observed contact. Begin relief only while the
support gate and the current contact geometry permit it.
Include every swing begun before a direction change through
its subsequent touchdown, so a shifted miss cannot move
outside the comparison window.

On the longer route this preparation cleared both named
rear-left swings. The remaining middle-left miss occurred
across the direction change. Three additional preparations
lifted its toe relative to the chassis while the sphere
stayed at the plane. Track chassis height and attitude
alongside joint tracking, and check the receiving stance
before requesting further lift on that foot.

The [direction-change experiment](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#middle-left-support-through-the-reverse-to-strafe-transition-2026-11-12)
measured a 12.71 mm roll loss and a 5.07 mm height loss
during a prepared lift. Pairing right-middle depth with
outgoing joint allocation cleared the matched route.
Moving right-middle inward to recover the planning inset
restored target depth and lost the physical clearance.
Support readiness must reflect the contact location,
issued target and load transfer as well as reachable
depth. Evaluate the body demand and the next receiving
foot before changing the current support location.

### Keep flight ownership through a gait change

The [gait timing comparison](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#schedule-the-gait-change-before-the-direction-change-2026-11-13)
cleared one route with a 200 ms advance and regressed the
other two. The passing case gained clearance late in
physical flight and relied on a changed load sequence.
Its measured support margin would not authorize the
advance in the conservative preview.

At a gait request, keep the current airborne feet on
their own lift and landing progress. Track planned
versus observed touchdown for their receivers and keep
planted targets anchored while the new schedule is
considered. Admit the next release with the current
support set and the final reachable joint trajectory.
Planned routes can preview a later change in direction.
Interactive commands need to establish the same
conditions from the request time. Score physical
flight time and the following stance in both paths.

The [flight-ownership screen](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#own-the-current-swing-across-a-gait-request-2026-11-13)
found a swing that had never lost physical contact.
Keep an explicit missed-lift outcome separate from a
confirmed touchdown. Anchoring measured stance XY
removed first-strafe regressions in the delayed scheduler
comparison. It left a reference reverse regression.
Retain the executing per-leg trajectory and its elapsed
clock together. The prior swing should hand the scheduler
its actual outcome and the resulting stance point before
a new release is considered.

The [overlap and reach-reserve tests](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#start-preparation-from-measured-overlap)
reproduced pre-transition lift and post-transition touchdown
on the longer route. The successful command retained load on
right-middle through the overlap and used part of its 4 mm
planning reserve. With the inset enforced, blending toward
its measured stance point recovered up to 6 mm of commanded
depth, yet transferred load off right-middle before the
outgoing swing cleared. Treat reserve for a continuing foot
as a requirement over the exchange. Forecast reach and
joint travel from the issued command, keep the observed
contact point in the support estimate, and score the load
transfer and the next release when assessing the plan.

### Keep separate outcomes for contact, clearance and touchdown

The [transition split](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#separate-the-gait-yaw-pose-and-translation-changes)
replayed identical physics through the request tick. The
longer route's contact briefly opened with the toe within
0.04 mm of the plane. The experimental handoff accepted
a touchdown on the first transition tick, more than 100 ms
before the first 1 mm clearance on the combined command.

Track unload, achieved clearance and a new stable contact
separately. Keep a contact available to the safety
assessment while resolving the swing's outcome. A contact
without confirmed flight can indicate a missed lift or an
early obstruction. It still needs a safe stance or recovery
path. Keep the issued and measured paths in the same frame
and use the landing plane from the current terrain and
contact estimate.

Forecast the supporting legs through the end of that
resolution window. A shifted body pose needs a rate-feasible
trajectory with a return to the requested pose. The fixed
yaw ramp is useful for identifying the coupled exchange.
It changes the task heading and needs cross-route and
elapsed-clearance qualification before any command shaping
can be retained.

### Preserve both support and the swing slot

The [load-transfer comparison](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#check-load-transfer-before-middle-left-release-2026-11-13)
placed the chassis near the boundary of the remaining
contacts before release. Extra depth requests on the
planted feet ran into the reach inset or failed to increase
their physical load. Waiting for the receiver used 90 to
100 ms of the existing swing slot and left the outgoing
foot dragging. Preview the continuing and receiving
supports with the release and landing deadlines together.
If the next lift needs a later release, reserve its
replacement slot and check the body path and the next
release before committing. A bounded missed-lift outcome
can preserve the supporting contact if there is no feasible
slot, and must be counted in the replay score.

The replacement-slot screen isolated a second requirement. Clearance
evidence has to describe the simulator's actual contact geometry on
the same sample as the body pose and joint states. The built-in model
places each hip 10 mm farther out along the fixed mount direction
than the server's nominal profile. Under tilt, this allowed a trial
to accept touchdown before meaningful physical clearance. The
[wire audit](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#match-clearance-to-the-physical-contact-geometry)
shows the matching reconstruction. Keep the simulation geometry
separate from the physical robot's calibration when testing the fix.


### Spend the joint-rate budget on lift and carry the landing

The [two-release comparison](LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md#coordinate-the-two-releases-2026-11-13)
found a feasible lift within the same directional joint limits after
the ordinary Cartesian target and its slew clamp had left right-rear
on the floor. Search the bounded joint step before spending the
budget on horizontal swing. Evaluate terrain-relative clearance and
check how much joint travel remains for landing. The fixed-command
replay had a future joint endpoint from capture. A live coordinator
needs to compute a feasible terminal region as the body path changes.

The live replay cleared both feet with a clearance-priority step.
The body-demand return then caused a speed excursion after touchdown.
Restoring demand over a longer window or tying it to confirmed stance
removed that excursion on the longer route. Make the reserved slot
an explicit input to the executor. Use the measured contact
transition to start the return and a bounded exit when it never
arrives. Verify the following exchange before enabling the policy.
