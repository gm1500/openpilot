# Sierra all-speed offline candidate

This branch contains an offline candidate, not a validated road tune.
`controlsd` still selects the existing `SierraLongControl`. There is no planner,
GM allocator, vehicle metric, deployment or production branch change.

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

## Validation and disposition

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
