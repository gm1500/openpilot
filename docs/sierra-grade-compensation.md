# Sierra inertial hill-load compensation

The Sierra/Silverado torque port compensates **changes** in hill load using raw
accelerometer specific force, calibrated gyro pitch rate and wheel acceleration.
It uses no positioning data, map elevation, model-path height or predicted model
pitch. The stock planner, MPC, model processing and `LongControl` are unchanged.
`SierraGradeCompensation` defaults to true and is read once at controlsd startup.

## Observation and reference

The sensor adapter uses the same raw sensor-to-device axes as locationd, then
rotates into the calibrated driving frame. The force observation is:

```text
observation = calibrated_raw_specific_force_x - wheel_acceleration
relative_load = filtered_observation - reference_at_acquisition
additional_torque = 2586 kg * 0.419 m * relative_load
```

This observation includes an unknown sensor/mount/body-pitch offset. It is not an
absolute road-grade measurement. Existing `deviceMotion.accelerationDevice` is
already gravity-separated, so it is not substituted for raw specific force.
Gyro prediction tracks short-term changes; a 0.75-second complementary correction
anchors it to the force-minus-wheel observation without learning away a sustained
hill.

First acquisition captures the current observation as a fixed reference, applies
zero added force, and preserves the existing integral. It does not assume the
current road is level. A later climb adds force relative to that reference; a
descent removes force. Starting on a hill does not immediately apply its absolute
gravity load. The existing controller handles the initial load. This avoids both
a constant false hill force and double-counting load already held by the integral.

## Qualification and faults

The supported regime remains at least 25 m/s (90 km/h). Qualification requires two
seconds of distinct continuous accelerometer observations, at least 40 samples,
and gaps no larger than 100 ms. Inertial and wheel data must be fresh and finite;
calibration and motion health must be valid. Repeated sensor messages never count
as new samples. Calibration changes in any rotation axis require a new reference.

The observation can include an offset and is bounded to +/-2 m/s^2. Only the
relative correction is bounded to +/-0.5 m/s^2. A qualified isolated observation
outlier is skipped for at most 100 ms without updating the filter or reference;
sustained outliers are rejected. Applied ordinary force changes are limited to
0.1 m/s^3. Availability blends over five seconds.

An already qualified reference can also survive a brief body-motion episode,
including trailing observation outliers, within a fixed 250 ms interval. Every
rejected sample is discarded and the full two-second qualification restarts;
the first recovery sample must be newer than the rejected publication. Clean
samples between rejections do not extend the interval. Further body-motion or
observation-range rejection beyond that interval, before successful
requalification, invalidates the reference. Motion during initial startup also
invalidates it. Sensor ordering and the calibration anchor remain
checked throughout recovery. Hard sensor, time, calibration and permission
faults still invalidate the reference immediately.

Trusted sensor gaps and low-speed transitions can transfer existing force to the
integral. After two seconds without usable observations, filter history and
qualification restart, but the original reference and calibration anchor remain.
Recovery uses that same reference and repays only the tracked credit; a speed
threshold crossing cannot turn the feature's contribution into baseline integral.

Hard faults invalidate the reference epoch and withdraw the feature-owned force
before accepting a new reference, including faults during a long trusted outage.
Rejected credit continues draining even below the speed gate. Pedal/ESP/CAN
permission gates and the actuator speed/state gates can remove feedforward
immediately. Off/stopping follows the stock reset behavior. Saturation can prevent
an exact force-preserving handoff, so only the actual transfer is tracked.

## Upstream compatibility

`SierraLongControl` is selected for the shared Silverado/Sierra fingerprint
when openpilot controls longitudinal motion. It extends `GradeLongControl`
with filtered acceleration feedback and retains the stock state transitions,
stopping ramp and single integrator. Turning off grade compensation leaves
the truck's acceleration feedback active. Other vehicles use `LongControl`.

The grade reference exists only in memory. Each new acquisition starts with
zero relative correction. No learned offset is loaded or saved across drives.

The GM controller checks the optional `CarControl.gradeCompensation` field
before including it in the truck's wheel torque request. The coasting
allowance tapers to zero over the first 1 km/h above the cruise setting.
The truck-specific torque envelope requires both camera and openpilot
longitudinal control flags in addition to the Silverado torque flag.

## Telemetry and validation

`controlsState.gradeCompensation` logs filtered/raw observations, captured
reference, estimate validity/readiness, qualification count, rejection reason,
activation configuration, applied relative correction and integral transfer.
`carControl.gradeCompensation.valid` authorizes the applied force including a
bounded withdrawal; it is distinct from estimator validity.

### Fixed-reference comparison

When Sierra grade compensation is enabled, `controlsd` also logs a hypothetical
correction in `controlsState.gradeCompensation`. The live controller continues
to capture its own reference. The comparison has no connection to the PID,
planner or actuator requests and saves no state across drives.

Use rows with `shadowValid` set. Compare `shadowAccel` with `appliedAccel` at
the same timestamp. The diagnostic smooths `estimateAccel` with a first-order
filter (time constant 0.5 s, coefficient dt / (0.5 + dt)) and records the result
as `shadowFilteredAccel`. It subtracts `shadowReferenceAccel` (+0.33 m/s²) and
runs a separate copy of the five-second blend, 0.1 m/s³ slew limit and ±0.5 m/s²
cap. This estimates the feedforward term alone, assuming unclipped transfers.
It cannot predict the resulting speed or closed-loop integral response.

The fixed offset comes from five drives on one truck. `shadowProfileValid`
requires the LSM6DS3TR-C sensor and calibrated roll, pitch and yaw each within
0.005 rad of the recorded mount profile. This checks plausibility only. Another
truck, a different load or a remount can change the offset even if the check
passes. Revalidate the offset in those cases.

Logging a valid comparison requires an active live reference, grade permission,
a qualified estimate and at least 90 km/h. The filter restarts after gaps.
Trusted gaps keep the private limiter state while its blend decays. A new epoch,
permission loss or profile mismatch clears the comparison. A diagnostic exception
disables the comparison until the next process start. Older learner fields are
reserved for decoding historical logs.

### Earlier validation

Tests cover sensor axes and mounting rotation, acceleration subtraction, freshness,
repeated samples, isolated/sustained outliers, calibration changes, slip, constant
offset cancellation, persistent hills, initial integral overlap, handoffs, clipping
and disabled parity. End-to-end tests use production KI and the real Sierra map.

The following results describe earlier grade development, before the 1.0
port. They do not validate the 1.0 planner or vehicle behaviour on this branch.

Recorded-input replay covered 12 full-rate segments from eight routes, including
two continuously replayed adjacent segments, and four injected fault cases.
Disabled compensation exactly preserves 71,151 actuator outputs. The repaired
speed-boundary/reference handoff reduces the affected sequence's residual
integral contribution from +0.364726 to +0.000164 m/s^2. Short and long trusted
IMU gaps retain the reference; hard faults withdraw tracked force before recapture.

Independent offline scoring uses GPS only as a reference, never as a control
input. Across 240 quality-qualified one-second bins, total-command RMSE is
0.073 m/s^2 versus 0.135 without correction. Accuracy varies by route; small-grade
cases can still perform worse than zero compensation. Model pitch/path preview
does not demonstrate a robust force benefit at the 0.5-second actuator horizon.
Sparse whole-route inertial qlogs cannot validate production freshness rules.

Real suspension pitch and mismatched wheel/IMU dynamics remain limitations.
Offline replay validates observations and commands, not a new vehicle speed peak.
A complete device build and vehicle validation remain outstanding.
