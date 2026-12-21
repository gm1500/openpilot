# Sierra Plus

This branch builds on the Silverado/Sierra tune in `sierra-1.0` at `cb1fa66`. [Highway grade compensation](sierra-grade-compensation.md) uses a fixed +0.32 m/s² reference and 0.5 s smoothing for the calibrated truck and mount. The learner stays off. The +0.33 m/s² comparison runs only in telemetry.

## What to expect

- **Speed Limit Control** uses the higher of your speed and the map target on SET. If the map speed is unavailable, SET uses the higher of your speed and Initial Max Speed. An existing lower preview reduces the map or menu speed before SET compares it with your speed. RESUME recalls the last setting even when a preview is active. Cruise holds your setting across map gaps and equal limits. See [speed examples and the parked update procedure](slc-offline-maps.md).
- **Always On Lateral** starts off on a fresh installation. Hold the steering-wheel icon to toggle it. Cancel disengages cruise and leaves AOL armed. With AOL alone you control acceleration and braking. The default steering minimum is 10 km/h, subject to the vehicle minimum. Braking pauses AOL by default.
- **Lane centering** uses the bottom-right gap button. Tap to change following distance. Hold for 0.6 seconds to toggle centering without changing the gap. Green sides mean enabled and grey sides mean disabled. It starts enabled unless a saved choice exists. Two consistent, precise painted lines can qualify at 0.60 confidence after 0.75 seconds. The model and lane geometry must agree at this threshold. The stronger single-line and steering feedback thresholds remain at 0.92. On the road overlay, blue highlights selected paint and green indicates active centering. Steering input and turn signals release the correction.
- **Nudgeless Lane Changes** in Settings → AOL applies with cruise engaged. Enable **Also in AOL Mode** to allow it with steering assistance alone. Both options default off and retain saved choices. Detected GM blind-spot monitoring, active steering assistance and a speed of at least 20 mph (about 32 km/h) are required. Check the lane before signalling. Use a fresh signal for each change. A blocked signal must be cancelled and reapplied when clear.
- **Onroad display** uses triangles for detected leads. It retains the camera zoom, path fades, speed toggle, map sign, blind-spot and brake indicators and steering hands.
- **Sentry Mode** includes parked recording, event buffers, power and time limits, Wi-Fi preferences and the parking prompt. Check existing preferences before leaving the vehicle parked.
- **Auto Hotspot** uses the saved **Automatic Tethering** preference. On the comma 3X, find it under **Settings → Network → Advanced**. It defaults to off. When enabled, it starts the hotspot onroad, stops it offroad and requests a Wi-Fi scan as soon as the adapter is ready. A saved network can then reconnect for Sentry's Wi-Fi check. Manual Wi-Fi choices take priority until the next transition.
- **TELUS compatibility** keeps the saved APN and Prime settings. For `sp.telus.com` or `isp.telus.com` on an EG25 in ECM mode, the device adjusts its own outgoing IPv4 traffic on `wwan0`. The adjustment is inactive when PPP is the preferred cellular route. It leaves hotspot clients and Wi-Fi traffic unchanged.

VOACC changes, synthetic leads and conditional mode switching remain excluded. The upstream longitudinal planner, MPC and lead tracking stay unchanged.

## Validation scope

Use the pinned opendbc and Panda revisions together. Bench checks cover the planner ceiling, map dropouts, driver adjustments, lateral-only permissions, drive-mode transitions, recordings and rendered overlays. They do not validate this combination on a vehicle. Before relying on it, verify the build, camera feeds, firmware and engagement indicators on the actual device. A cruise target cannot guarantee a maximum measured speed.
