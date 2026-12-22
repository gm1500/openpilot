# Sierra Plus

This branch builds on the Silverado/Sierra tune in `sierra-1.0` at `cb1fa66`. [Highway grade compensation](sierra-grade-compensation.md) uses a fixed +0.32 m/s² reference and 0.5 s smoothing for the calibrated truck and mount. The learner stays off. The +0.33 m/s² comparison runs only in telemetry.

## What to expect

- **Speed Limit Control** uses the higher of your speed and the displayed map target on SET. A displayed Advanced SLC preview counts as the map speed, including on an untagged road. If no speed is available, SET compares your speed with Initial Max Speed. RESUME recalls the last setting. Your selection carries through map gaps and entry into a zone with the same advertised speed. See [speed examples and the parked update procedure](slc-offline-maps.md).
- **Always On Lateral** starts off on a fresh installation. Hold the steering-wheel icon to toggle it. Cancel disengages cruise and leaves AOL armed. With AOL alone you control acceleration and braking. The default steering minimum is 10 km/h, subject to the vehicle minimum. Braking pauses AOL by default.
- **Normal centering** in Settings → Lane Centering shares its switch with the bottom-right gap button. Tap to change following distance. Hold for 0.6 seconds to toggle centering without changing the gap. Green sides mean enabled and grey sides mean disabled. It starts enabled unless a saved choice exists. Two consistent, precise painted lines can qualify at 0.60 confidence after 0.75 seconds. The model and lane geometry must agree at this threshold. The stronger single-line and steering feedback thresholds remain at 0.92. On the road overlay, blue highlights selected paint and green indicates active centering. Steering input and turn signals release the correction.
- **Hybrid centering** defaults on under Normal. When Normal cannot center, Hybrid can steer using one painted line and the opposite road edge. Full Hybrid authority requires a 3.0 to 4.2 m gap. The provisional check below can recognize a stable narrower lane at reduced authority. Nearer paint immediately narrows the target, even at low confidence. Steering returns to the model path if the two midpoints disagree on direction, the gap to the edge exceeds 0.75 m or the narrower corridor measures less than 2.6 m.
- **Edge-only centering** defaults off. It can steer between two stable edges 3.0 to 3.9 m apart. Any closer line releases this mode immediately. A narrow road can still carry oncoming traffic. The model cannot establish exclusive use from width.
- Turning Normal off disables both options and preserves their settings. Always On Lateral remains independent. An active road edge appears orange. Both displays highlight qualified active paint in green. Inferred boundaries receive no green highlight.
- **Nudgeless Lane Changes** in Settings → Lane Centering applies with cruise engaged. Enable **Also in AOL Mode** to allow it with steering assistance alone. Both options default off and retain saved choices. Detected GM blind-spot monitoring, active steering assistance and a speed of at least 20 mph (about 32 km/h) are required. Check the lane before signalling. Use a fresh signal for each change. A blocked signal must be cancelled and reapplied when clear.
- **Onroad display** uses triangles for detected leads. It retains the camera zoom, path fades, speed toggle, map sign, blind-spot and brake indicators and steering hands.
- **Sentry Mode** includes parked recording, event buffers, power and time limits, Wi-Fi preferences and the parking prompt. Check existing preferences before leaving the vehicle parked.
- **Auto Hotspot** uses the saved **Automatic Tethering** preference. On the comma 3X, find it under **Settings → Network → Advanced**. It defaults to off. When enabled, it starts the hotspot onroad, stops it offroad and requests a Wi-Fi scan as soon as the adapter is ready. A saved network can then reconnect for Sentry's Wi-Fi check. Manual Wi-Fi choices take priority until the next transition.
- **TELUS compatibility** keeps the saved APN and Prime settings. For `sp.telus.com` or `isp.telus.com` on an EG25 in ECM mode, the device adjusts its own outgoing IPv4 traffic on `wwan0`. The adjustment is inactive when PPP is the preferred cellular route. It leaves hotspot clients and Wi-Fi traffic unchanged.

VOACC changes, synthetic leads and conditional mode switching remain excluded. The upstream longitudinal planner, MPC and lead tracking stay unchanged.

## Road-edge steering

These experimental modes change desired curvature only while lateral control is active. Normal has priority, including its existing fallback using a learned lane width. The edge modes do not feed that learner. Both check every lane, edge and path sample from the vehicle to at least 25 m ahead, extending to 1.5 seconds of travel up to 55 m. They require fresh frames, matching shapes, a usable plan and no turn or lane-change intent. They release on steering input, signals or loss of support.

Normal can estimate width from a precise pair of painted lines over the reliable shared path, with at least 28 m of coverage. New observations refine the estimate. Once Normal is active, this estimate can bridge up to 0.30 seconds of weaker paint confidence while both live curves agree with the estimate and neither edge cuts inside them. The existing three seconds of strong evidence still apply for long single-line fallback.

Hybrid keeps a separate estimate. When the truck and the planned path both stay close to the same painted line, it checks the opposite edge and any closer paint over the reliable path up to 55 m. It compares the near, middle and far thirds. A stable fit of at least 28 m can initialize width immediately. The line-to-edge width must stay within 2.8 to 4.2 m, with a median of at least 2.9 m.

The early correction needs five observations at the nominal 20 Hz model rate, including four strong votes and at least two spatial measurements. Entry requires a median offset of at least 20 cm over the 8 to 20 m section ahead. This provisional correction is capped at half Hybrid authority. A single borderline paint observation can only reduce an existing correction with matching live geometry and four supporting observations. Up to 0.25 seconds of width history can limit a fresh correction. Conflicting boundaries, stale inputs, signals, driver steering and source changes clear the estimate.

Full Hybrid requires 20 observations, with at least 15 strong observations including the last four. Edge-only requires 40 consecutive observations. The maximum added curvature is 0.00020 per metre for full Hybrid and half that for provisional Hybrid or Edge-only, with further speed limits on lateral acceleration. The model log records the side used, original and constrained widths, offset relative to the model path and applied correction in `modelV2.lanePolicy`.

Width estimates cannot establish free space beside parked vehicles or barriers. A stable road edge can include a shoulder. The driver must remain ready to take over.

Rebuild the native parameters library and cereal schema together with this branch. Recorded model inputs allow checking qualification and correction direction. Actual tracking, steering response and clearance require separate validation on the vehicle in controlled conditions.

## Validation scope

Use the pinned opendbc and Panda revisions together. Bench checks cover the planner ceiling, map dropouts, driver adjustments, lateral-only permissions, drive-mode transitions, recordings and rendered overlays. They do not validate this combination on a vehicle. Before relying on it, verify the build, camera feeds, firmware and engagement indicators on the actual device. A cruise target cannot guarantee a maximum measured speed.
