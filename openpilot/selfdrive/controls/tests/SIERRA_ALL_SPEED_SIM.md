# Sierra grade reference experiment

## Active test branch

For the Silverado/Sierra fingerprint with openpilot longitudinal control and
`SierraGradeCompensation` enabled, `controlsd` runs a persistent shadow learner.
The existing `SierraLongControl` and GM allocator continue to use their original
highway grade qualification and reference. The learner only writes diagnostics
and the `SierraGradeLearner` parameter. All-speed application is an offline
experiment. The planner, live grade gates, gains, and actuator mapping are unchanged.

Learning uses wheel speed at or above 25 m/s (90 km/h). Every accepted five-second
window needs active PID, valid calibrated inertial measurements, fresh positive
unsaturated torque commands, zero friction brake, and no pedal, ESP or AEB
intervention. Lateral acceleration is limited to 0.8 m/s², the speed range to
2 km/h, and the absolute mean acceleration to 0.1 m/s². No GPS or speed error
enters the estimate.

Each block averages the filtered specific-force residual minus the acceleration
implied by commanded wheel torque after rolling and aero losses. It then adds
wheel speed change divided by elapsed time. This estimates a combined load
offset in m/s² that can include drivetrain and model error. It does not establish
an absolute road angle or a mounting calibration error.

A cold start needs twelve accepted windows. A matching saved reference is available
at any speed after calibration is verified. Its weight falls linearly from one
to zero over the first twelve accepted windows. The live estimate continues to
use the latest twelve. After qualification, each accepted window queues a
checkpoint of the whole-drive median. A city drive or a short drive with fewer
than twelve windows leaves the checkpoint intact. The stored profile must match.
Recalibration or a mount rotation change over 0.01 rad on any axis invalidates it.
The filter state, grade commands and PID state are never restored.

Read `controlsState.gradeCompensation.learnedReference` only when `learnedValid`
is true. `learnedFromPrior` indicates a remaining contribution from the saved
reference. `learnedBlocks` counts accepted windows in this process and
`learnedBlockAccel` records the latest one. `learnedStorageError` indicates
a failed queue operation. Disk completion is asynchronous. The existing
`referenceAccel` and `appliedAccel` fields report the active controller.

Rebuild the Params library and cereal bindings together. Run the learner tests
with `python -m unittest openpilot.selfdrive.controls.tests.test_sierra_grade_learner`.
Use a separate application experiment when comparing all-speed behavior. The
learner's 90 km/h minimum remains independent of those simulated application gates.

## Earlier fixed feedforward study

The following results concern the separate fixed candidate. They predate
the persistent observer and do not evaluate it.

`SierraFixedLongControl` now applies its fixed target-release feedforward at
every valid PID speed, including when grade is disabled or unavailable. It uses
zero proportional acceleration feedback and the existing single Ki schedule.
The release is evaluated before stock PID anti-windup. The integral error is
still the original target minus measured acceleration. The previous separate
integral and +/-0.06 trim limit are removed. Stopping uses the existing state
machine and ramp.

Gravity remains independently qualified by the existing estimator, including
its 25 m/s threshold. The core controller no longer depends on this threshold.
The candidate's fixed 0.30 m/s² combined load reference is an offline highway
calibration, not a measured mounting angle or a validated city grade estimate.
`GradeCompensation` accepts an optional fixed reference; its default acquisition
behavior is unchanged for production callers.

### Validation and disposition

50 controller/grade tests pass, including 0–140 km/h core activity, no-grade
operation, original Ki, anti-windup, stopping, fault recovery and the existing
100,000-update grade stress test. The local harness uses transport/import
stand-ins for Cap'n Proto and hardware imports; control arithmetic is the actual
source. A complete device build was not run.

The exact legacy GM allocation reproduces all 3,000 archived route135 gas/brake
commands. Current coast allocation is used by both controllers in paired tests.
The native -540 braking code is never interpreted as physical wheel torque.

Paired route simulations use recorded motion plus an assumed change in vehicle
response, the source cruise candidate, and separate drive/brake actuator models.
They do not simulate the complete MPC, learned model, gear changes or measured
brake dynamics. Results are comparisons under assumptions, not road predictions.

At route135's 60 km/h approach, nominal simulated peak speed is 62.120 km/h for
the candidate versus 61.997 for torque-test. Acceleration tracking error also
worsens. The recorded older drive peaked at 62.856 km/h and used an earlier
coast allocation, so that recorded value is not the paired baseline.

Six route intervals across four routes and six actuator assumptions produce
mixed results. An additional nominal equal-initial-force check shows sensitivity
to integral initialization; neither initialization establishes general improvement.

Synthetic 10,30,60,90,120,140 km/h cases show nominal overshoot improvements at
all six speeds, but five of 36 uncertain-plant comparisons worsen peak overshoot
by more than 0.01 km/h. Twenty-two worsen late speed MAE by more than 0.01 km/h.
Synthetic results therefore do not override the route135 regression.

First fixed-grade acquisition can overlap load already present in the integral.
The existing exact credit transfer covers known grade loss/recovery, not the
unknown composition of the initial integral. A principled acquisition transfer
and lower-speed grade validation remain unresolved.

The candidate is retained for offline review only. Do not interpret this branch
as evidence that the user's accuracy requirement is satisfied.
