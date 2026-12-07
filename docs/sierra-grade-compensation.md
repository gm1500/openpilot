# Sierra highway grade compensation

This implementation estimates the gravity load on the Silverado/Sierra torque port without changing the stock longitudinal planner, MPC, target speeds, or desired acceleration. **Compensation is active by default when the estimate qualifies**: `SierraGradeCompensation` defaults to true. Setting it false provides a diagnostic mode with unchanged gas, brakes and acceleration integral.

## Estimator and eligibility

Calibrated vehicle pitch has a drifting offset and cannot be used directly as road grade. GPS vertical/horizontal velocity anchors a slowly learned pitch offset; filtered pitch supplies faster terrain changes. The estimator requires fresh, calibrated motion data, valid GPS fixes, speed agreement, plausible uncertainty and sustained qualification. Repeated GPS publications with the same fix timestamp do not count as new fixes or refresh their age.

The initial supported regime is at least 25 m/s (90 km/h). Qualification requires at least eight distinct steady GPS fixes spanning ten seconds, within a twenty-second window, with bounded gaps and consistent pitch-offset samples. A short causal motion filter prevents noisy individual wheel-acceleration samples from restarting qualification. These filters are used only for estimator learning, never to alter car state or planner inputs.

Once qualified, compensation remains available on flat roads (near-zero correction), while accelerating, and through changing hills. Steadiness checks pause bias learning rather than suspend the established estimate. Driver/ESP activity, invalid motion data, calibration change or sustained disagreement reject the estimate. An isolated unusable GPS fix can be bridged for at most three seconds from the last accepted fix, using fresh pitch and the previously learned bias. Bad or repeated GPS messages cannot extend that bridge. Long outages and cumulative mounting-calibration changes require fresh qualification. Estimates are bounded to ±0.5 m/s²; normal applied compensation transitions are bounded to 0.1 m/s³.

## Force mapping and transitions

For this port, mass is 2,586 kg and modeled wheel radius is 0.419 m. The additional feedforward is:

```text
grade_accel = 9.81 * sin(estimated_road_angle)
grade_torque = 2586 * 0.419 * grade_accel
```

The Sierra controller adds it before the existing shared gas/brake allocation. The original coast allowance, stopping map and actuator bounds remain. Other GM vehicles ignore the new field. The controller independently rejects invalid, nonfinite, out-of-range, inactive, non-PID or below-threshold requests.

`LongControl` retains its existing `a_target - aEgo` error and `a_target` feedforward. Normal terrain changes affect force directly. A brief loss of previously trusted GPS can transfer the existing contribution to the integral while feedforward is withdrawn. The transferred amount is tracked: reacquisition removes the old contribution from the integral while applying the new terrain estimate, including when the hill changed direction during the outage. Ordinary feedback that already removed a transferred contribution is accounted for, as is clipping.

At first qualification, the existing integral is left intact and grade force ramps in. Its pre-existing baseline-versus-grade split is unknown, so the code does not blindly subtract the new estimate from it. Only compensation explicitly transferred by this feature is tracked as credit. Existing integral overlap at first acquisition is therefore not assumed to be known; initial application is bounded rather than an instantaneous torque step.

Rejected estimates (for example calibration change or sustained pitch/GPS disagreement) withdraw their contribution rather than preserving bad force in the integral. Previously transferred grade credit is withdrawn too. This does not reset the unrelated baseline integral. Availability blends over five seconds. The 25 m/s boundary is enforced on the same frame as the actuator gate. Off/stopping resets follow the original state machine. Existing clipping limits can prevent exact continuity at saturation.

`CarControl.gradeCompensation.valid` authorizes the **applied command**, including a bounded withdrawal/handoff after estimate validity is lost. It must not be wired directly to estimator validity. Estimator validity is logged separately.

## Logging and activation status

`controlsState.gradeCompensation` records estimated acceleration, estimator validity/readiness, learned pitch bias, filtered GPS gravity, rejection reason, qualification sample count, activation configuration, applied acceleration and integral transfer. `carControl.gradeCompensation` carries the independently qualified actuator contribution.

The activation parameter is read once at controlsd startup. There is no new driving UI or live toggle. The enabled path changes the actual Sierra gas/brake request once highway eligibility and estimator qualification are satisfied. In particular, do not add a fixed road-load offset on top of the existing integral or treat raw calibrated pitch as grade.

## Validation

- 48 estimator, sensor-adapter, longitudinal handoff and end-to-end actuation tests cover disabled equality, finite/range/freshness checks, repeated fixes, calibration changes, qualification, terrain sign changes, dropout/recovery, speed transitions, rejected-force removal, credit bookkeeping and saturation. End-to-end tests execute the actual Sierra gas/brake map.
- 25 GM tests pass, including full Sierra gas/brake mapping checks, coast/friction crossover, unchanged stopping and other ports, and actuator bounds.
- Python lint and Cap’n Proto schema loading pass. No planner files changed.
- Offline drive replay qualifies approximately 76% of cruise samples. Full-rate replay of the bookmarked minute qualifies after approximately eleven seconds from a cold start (81.6% availability including initialization); with preceding drive history, availability exceeds 99.8%. The latest analyzed climb estimates about +0.18 m/s² and the downhill overshoot about −0.12 m/s². These are estimator comparisons, not simulated improvements in vehicle speed.

GPS velocity and altitude sometimes disagree materially, and inverse force residuals also contain wind, drivetrain response and torque-map error. A newly initialized bias is less certain than one supported by preceding driving history. Qualification and rejection gates therefore remain in the active implementation. Full device-build and vehicle validation have not been performed as part of this change; offline estimator comparisons do not establish a corrected peak speed.
