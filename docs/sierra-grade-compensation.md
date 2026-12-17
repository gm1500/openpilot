# Sierra inertial hill-load compensation

The Sierra/Silverado torque port compensates hill load using raw
accelerometer specific force, calibrated gyro pitch rate and wheel acceleration.
It uses no positioning data, map elevation, model-path height or predicted model
pitch. The stock planner, MPC, model processing and `LongControl` are unchanged.
`SierraGradeCompensation` defaults to true and is read once at controlsd startup.

## Observation and reference

The sensor adapter uses the same raw sensor-to-device axes as locationd, then
rotates into the calibrated driving frame. The controller uses the following force balance.

```text
observation = calibrated_raw_specific_force_x - wheel_acceleration
smoothed += dt / (0.5 + dt) * (qualified_estimate - smoothed)
target_load = clip(smoothed - 0.32, -0.5, 0.5)
additional_torque = 2586 kg * 0.419 m * blended_and_rate_limited_load
```

The observation includes an offset from the sensor, mounting angle and body
pitch. The estimator combines gyro prediction with a 0.75 s correction toward
this observation. It uses raw specific force because
`deviceMotion.accelerationDevice` already excludes gravity.

The first qualified estimate seeds the 0.5 s smoothing filter. The reference
stays at **+0.32 m/s²** across engagements, speed changes, sensor outages and
restarts. The learner is off and no stored offset is read or written. For
example, an initial sustained estimate of +0.52 m/s² contributes +0.20 m/s²
after blending. The same estimate produces the same target after a restart.
An existing PID integral can already include some hill load at acquisition.
The blend limits how quickly correction enters. Only measured handoffs are
debited from the integral.

## Qualification and faults

The reference applies to the evaluated LSM6DS3TR-C and calibrated mount.
Roll, pitch and yaw must each be within 0.005 rad of
`(-0.0024, 0.1425, -0.0120)`. A mismatch disables the correction and requires
fresh qualification after the profile matches again. The check cannot identify
every change in sensor bias or suspension pitch. Revalidate the calibration
after a remount, substantial load change or transfer to a different truck.

Qualification requires at least 25 m/s (90 km/h) and two seconds of distinct
continuous accelerometer observations, at least 40 samples and gaps no larger
than 100 ms. Inertial and wheel data must be fresh and finite. Calibration
and motion health must be valid. Repeated samples cannot advance qualification.

Observations outside ±2 m/s² are rejected before smoothing. The estimator can
bridge isolated outliers for up to 100 ms. A brief body-motion episode with
trailing outliers has a fixed 250 ms recovery window and restarts qualification.
The smoothing filter restarts after gaps. The applied correction blends over
five seconds with a ±0.5 m/s² cap and an ordinary slew limit of 0.1 m/s³.

Trusted gaps and low-speed transitions can transfer existing force to the
integral. After two seconds without usable observations, estimator history
and qualification restart. Recovery repays only the tracked credit. A hard
fault discards untrusted estimates and withdraws the corresponding force
before accepting a fresh estimate. Rejected credit continues draining below
the speed gate. Sensor profile, pedal, ESP, CAN and actuator permission gates
can remove feedforward immediately. Off and stopping follow the stock reset
behavior. Saturation can limit the transfer, so only the actual amount is tracked.

## Upstream compatibility

`SierraLongControl` is selected for the shared Silverado/Sierra fingerprint
when openpilot controls longitudinal motion. It extends `GradeLongControl`
with filtered acceleration feedback and retains the stock state transitions,
stopping ramp and single integrator. Turning off grade compensation leaves
the truck's acceleration feedback active. Other vehicles use `LongControl`.

The GM controller checks the optional `CarControl.gradeCompensation` field
before including it in the truck's wheel torque request. The coasting
allowance tapers to zero over the first 1 km/h above the cruise setting.
The truck-specific torque envelope requires both camera and openpilot
longitudinal control flags in addition to the Silverado torque flag.

## Telemetry and validation

`controlsState.gradeCompensation.referenceAccel` records the configured +0.32 m/s²
even while inactive. Use `enabled`, `estimateValid`, `ready`, `reason`,
`appliedAccel` and `integralTransfer` to distinguish activation from the
configured offset. `carControl.gradeCompensation.valid` authorizes the applied
force, including bounded withdrawal during a fault. Older learner fields are
reserved for decoding historical logs.

### Diagnostic comparison

For samples with `shadowValid`, compare `shadowAccel` against `appliedAccel`.
The independent comparison keeps the previous +0.33 m/s² offset and the same
0.5 s smoothing, blend, slew limit and cap. It logs `shadowFilteredAccel`
before subtraction and assumes unclipped transfers. It has no access to the
PID or actuator commands. `shadowProfileValid` reports the shared mount and
sensor check. A diagnostic exception disables only the comparison until the
next process start.

Tests cover initial hill engagement, filter response, persistent hills, driver
override, sensor faults, speed transitions, clipped integral transfers and
the Sierra gas and brake mapping. Recorded-input replay holds the observed
vehicle response fixed. It cannot predict closed-loop speed or braking.

### Earlier validation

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
