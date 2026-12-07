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

Short trusted sensor gaps and low-speed transitions can transfer existing force
to the integral. Recovery with the same reference repays only that tracked credit.
After two seconds without usable observations, the estimator starts a new epoch;
previously trusted force becomes part of the retained baseline integral and the
next qualification captures a new reference. Hard faults withdraw rejected force
before accepting a new reference. Pedal/ESP/CAN permission gates and the actuator
speed/state gates can remove feedforward immediately. Off/stopping follows the
stock reset behavior. Saturation can prevent an exact force-preserving handoff.

## Upstream compatibility

`GradeLongControl` is selected only for the supported Sierra port. It wraps
`super().update()` and uses the stock state-transition function; it does not copy
the planner, PID calculation or stopping behavior. Other vehicles retain the
stock controller. The disabled path is checked against the actual stock class.

The opendbc change is a dedicated optional `CarControl.gradeCompensation` field
and a guarded addition in the existing Sierra force map. Desired kinematic
acceleration is unchanged. Existing gas/coast/friction allocation, stopping map,
actuator limits and other GM ports remain in place. No predictive model-output
coupling was added. Future upstream interface changes still require the focused
tests; this isolation reduces merge conflicts rather than guaranteeing none.

## Telemetry and validation

`controlsState.gradeCompensation` logs filtered/raw observations, captured
reference, estimate validity/readiness, qualification count, rejection reason,
activation configuration, applied relative correction and integral transfer.
`carControl.gradeCompensation.valid` authorizes the applied force including a
bounded withdrawal; it is distinct from estimator validity.

Tests cover sensor axes and mounting rotation, acceleration subtraction, freshness,
repeated samples, isolated/sustained outliers, calibration changes, slip, constant
offset cancellation, persistent hills, initial integral overlap, handoffs, clipping
and disabled parity. End-to-end tests use production KI and the real Sierra map.

The full-rate route 118 bookmarked minute qualifies after about two seconds. After
initialization, 99.88% of observations are valid; seven short vibration outliers
are skipped without resetting its reference. The reference starts partway up a
hill, so negative contributions later in that replay mean a reduction relative
to the initial hill, not necessarily a downhill absolute grade. Sparse whole-route
inertial qlogs cannot validate the production freshness rules.

Real suspension pitch and mismatched wheel/IMU dynamics remain limitations.
Offline replay validates observations and commands, not a new vehicle speed peak.
A complete device build and vehicle validation remain outstanding.
