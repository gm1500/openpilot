# Sierra Plus

This branch builds on the Silverado/Sierra tune in `sierra-1.0` at `cb1fa66`. The torque calibration, live grade compensation and diagnostic comparison are unchanged. The fixed grade reference is logged for comparison only. There is no persistent grade learner.

## What to expect

- **Speed Limit Control** caps the speed supplied to the native planner at the lower of the driver’s SET and the current mapped limit plus offset. The model can still slow down or stop. If map data goes stale, the displayed SET stays in place. Turning SLC off discards any higher stored request. See [offline maps and settings](slc-offline-maps.md) for examples and the parked update procedure.
- **Always On Lateral** uses the stock model path. With no saved preference it starts off. Press and hold the steering wheel icon to toggle it. Cancel disengages cruise and leaves AOL armed. When AOL alone is active, the driver controls acceleration and braking. AOL alone cannot request a lane change. The default minimum is 10 km/h, subject to the vehicle minimum. Braking pauses AOL by default.
- **Onroad display** uses triangles for detected leads. It retains the camera zoom, path fades, speed toggle, map sign, blind-spot and brake indicators and steering hands.
- **Sentry Mode** includes parked recording, event buffers, power and time limits, Wi-Fi preferences and the parking prompt. Check existing preferences before leaving the vehicle parked.
- **Auto Hotspot** uses the saved **Automatic Tethering** preference. On the comma 3X, find it under **Settings → Network → Advanced**. It defaults to off. When enabled, it starts the hotspot onroad, stops it offroad and requests a Wi-Fi scan as soon as the adapter is ready. A saved network can then reconnect for Sentry's Wi-Fi check. Manual Wi-Fi choices take priority until the next transition.
- **TELUS compatibility** keeps the saved APN and Prime settings. For `sp.telus.com` or `isp.telus.com` on an EG25 in ECM mode, the device adjusts its own outgoing IPv4 traffic on `wwan0`. The adjustment is inactive when PPP is the preferred cellular route. It leaves hotspot clients and Wi-Fi traffic unchanged.

The custom lane-centering policy, VOACC changes, synthetic leads, conditional mode switching and automatic lane changes without a nudge are excluded. The upstream longitudinal planner, MPC and lead tracking stay unchanged.

## Validation scope

Use the pinned opendbc and Panda revisions together. Bench checks cover the planner ceiling, map dropouts, driver adjustments, lateral-only permissions, drive-mode transitions, recordings and rendered overlays. They do not validate this combination on a vehicle. Before relying on it, verify the build, camera feeds, firmware and engagement indicators on the actual device. A cruise target cannot guarantee a maximum measured speed.
