# Silverado and Sierra pitch comparison

This branch starts from comma openpilot 1.0 at `5df3948e` and its opendbc
base `66b40028`. It carries the Silverado/Sierra tune for the shared
`CHEVROLET_SILVERADO` fingerprint. Both gravity comparisons are diagnostic.
Only the existing relative IMU correction can reach the actuators.

## Live control

The GM wrapper selects `SierraLongControl` when openpilot longitudinal control
is enabled for the truck. The planner and shared `LongControl` are upstream.
The live controller retains the steering and torque calibration, acceleration
feedback, and integral handoff from `sierra-1.0`. The existing persistent
`SierraGradeCompensation` switch defaults on and is read at startup. There is
no offset learner or GPS input.

The existing `CarControl.gradeCompensation` extension carries the live force
correction separately from desired acceleration. The GM actuator controller
checks its validity, longitudinal state, speed and magnitude before allocation.
The pitch comparison never writes that field. `log.capnp` stays upstream.

## Comparison

The GM wrapper publishes diagnostics after the live control messages. It
passes the calibrated car-frame `orientationNED` to the separate
`opendbc.car.gm.sierra_pitch.SierraPitch` model at the 100 Hz control rate.
The comparison uses the following signals in m/s².

| Field | Meaning |
| --- | --- |
| `applied` | Live relative correction from the IMU and wheel estimator |
| `imuAccel` | Hypothetical correction using the filtered estimator with a +0.33 m/s² reference |
| `pitchAccel` | Hypothetical correction using filtered 9.81 × sin(pitch) with a +0.25 m/s² reference |

The two fixed offsets came from the same truck and mount. They refer to
different sensor signals. Both comparisons use a 0.5 s first-order filter, a
five-second blend, a ±0.5 m/s² limit and a 0.1 m/s³ slew limit. The pitch
comparison clears its history when qualification is lost or the estimator
epoch changes. The IMU comparison retains its prior trusted-gap behavior.

For paired measurements, both comparisons require a qualified live estimator,
an authorized correction with a reference, at least 90 km/h and a compatible
accelerometer and mount. The pitch calculation also requires valid orientation,
three finite components and absolute pitch at most 0.2 rad. The profile checks
roll, pitch and yaw within 0.005 rad of the recorded calibration. It cannot
identify a truck or load. Reassess both offsets after a remount or load change.

## Reading the log

The reserved `customReservedRawData1` channel carries a versioned `SGP1`
record with the same monotonic timestamp as its `carControl` message. The
service registry requests full logging and every tenth record for qlogs.
Match timestamps when available and allow for independently decimated streams
in qlogs. Read historical `sierra-1.0` routes with their original schema.

```python
from openpilot.selfdrive.controls.lib.gm.telemetry import SERVICE, decode

for event in events:
  if event.which() == SERVICE and event.valid:
    row = decode(event.customReservedRawData1)
    if row['imuValid'] and row['pitchValid']:
      print(event.logMonoTime, row['applied'], row['imuAccel'], row['pitchAccel'])
```

`pitchRad` is in radians, `speed` is in m/s, and the filtered fields precede
offset subtraction. Use the validity flags to exclude unavailable samples.
A publication or calculation exception disables diagnostics for the remaining
process lifetime. The live controller continues independently.

## Validation scope

The host comparison used synthetic inputs and actual GM CAN packing. The
live actuator and CAN outputs matched the previous branch across steady hills,
speed crossings, stops, permission changes, faults and disabled comparisons.
Recorded qlogs allow a lower-rate estimate of the correction. Neither test
predicts closed-loop speed response or verifies real-time behavior on the device.
