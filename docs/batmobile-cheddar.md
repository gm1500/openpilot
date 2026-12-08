# Batmobile on Cheddar

This rebuild starts from upstream openpilot and reapplies the retained Batmobile
features. It uses upstream Crumbly Cheddar model assets and the current model/runtime
architecture, with native lead processing restored.

## Feature commit structure

Batmobile carries eight custom commits above the upstream base:

1. **Silverado/Sierra Long/Lat Tuning** — GM vehicle calibration and fork dependency.
2. **Center e2e Lane Path** — painted-lane centering and lane-change behavior.
3. **Chill Mode with e2e Assist** — Chill acceleration policy, model-lead slowing
   assist below 55 km/h, virtual/fake-lead stop target and native MPC constraint.
4. **Speed Limit Control using Maps** — map matching, offline data, speed preview,
   cruise/Resume selection and manual/automatic E2E integration.
5. **Sentry Mode** — parked capture, power and upload behavior.
6. **Always on Lateral** — independent host/Panda lateral permission and gates.
7. **C3x UI** — all Batmobile display changes, including lane/follow-distance
   controls, SLC/Sentry settings, stop/lead presentation, camera transitions,
   AOL hands and the retained Mici display compatibility.
8. **ECM Speed for HUD** — native ECM display speed, validity fallback and
   anti-flicker filtering, isolated in one opendbc commit for upstream review.

Runtime settings, service registration and wire schemas accompany their owning
feature. UI rendering, widgets and display-specific tests arrive together in the
UI commit after their runtime dependencies. The final commit changes only the
opendbc pin for ECM display speed. The 55 km/h assist-entry gate uses
model-estimated lead speed; it is not an ego-speed ceiling, and the virtual stop
target has its own existing qualification rules.

The previous Batmobile tip is preserved at
`archive/batmobile-pre-upstream-20261130` (`386363599`).

The five-commit version is preserved as
`archive/batmobile-before-seven-commits-20261127` at
`17b65e985733eacab025599ab3c152afe38ab21b`.
The original pre-cleanup history remains at
`archive/batmobile-before-five-commits-20261127` (`475393c6`).

The unused CEM junction traversal and `mapTrafficControl` publication have been
removed. Road connectivity still supports live/offline matching and speed
preview. The retired wire schema remains readable for historical recordings.
Unused cruise way-ID plumbing, a redundant lane-release timer and an unused
lead-polygon renderer have also been removed. Maps and Sentry now share the
vehicle identity and parked-position validation in `common/parked_location.py`.
Resume retains the saved driver
speed and its manual override; the next genuinely changed map limit follows the
configured resume policy.

## Source lineage and dependencies

| Reference | Revision |
| --- | --- |
| Upstream openpilot base | `d95aef46aaaec92b32c0b319b4e39e9fa5bfed4e` |
| Previous Batmobile, archived as `archive/batmobile-pre-cheddar-20261118` | `cebc3f0b11f90fa4d2f5113e3df44762a56ff5df` |
| Upstream model-assets tree, unchanged | `6982b3407abaa2b05239ac85ea173f9315e03e86` |
| tinygrad, unchanged | `9ae5c0bd3d41b172e156ad3298b7be17d9321afe` |
| msgq, unchanged | `42554d0a6f1cb2e87238c994760078be36cfdb27` |
| Panda base before separate AOL permission | `2ac5253ddb7f7533b7f082796cb7016ef71fdd1e` |
| Panda with independent AOL heartbeat and matching standalone dependency | `e48bf7f4787b821b3398eef43173a6868a3edc17` |
| rednose, unchanged | `b0113ffe5e0cd161275c9216351c75ded5230cdc` |
| teleoprtc, unchanged | `f19ceb4553d1d9ccd46cc86f47483564814423ec` |
| Upstream opendbc base | `66b4002800e30b0ca28f91f73e7dd872da147c76` |
| opendbc GM calibration base before AOL | `66e8086083e8b09783fffbf044350a2417bcfd83` |
| opendbc with independent GM AOL safety and upstream safety updates | `9ac0d3c0f795cc50c65cdea291ffd5a41d13ea76` |
| opendbc with separate ECM HUD speed commit | `53ece4b505902502ba9178fbd78b81d0517cd445` |

The current upstream version header is **0.11.3**, with **AGNOS 20.6**. The lockfile retains
tinygrad **0.14.0**, NumPy **2.5.3**, pycapnp **2.1.0**, and the CPU raylib package
**6.0.0.1.post115**. Map civil-time handling adds timezonefinder **8.2.0** and
tzdata; use the checked-in lockfile and submodule revisions when reproducing the
build. The GM fork carries the retained Sierra/Silverado torque, mass, gas and
safety calibration on the upstream opendbc base. The checked-in Panda and
opendbc gitlinks retain the separate GM lateral-only permission. The ECM HUD
commit changes only display-speed decoding and its tests; wheel-derived control
speed and actuator outputs are unchanged. The upstream move of radard and
plannerd off the UI core remains included.

## Driving behavior

Ordinary mapped-speed operation uses native real-lead MPC with the restored
pre-Cheddar Chill cruise acceleration curve and direct speed-error response.
The stock personalities remain **Aggressive: 1.25 s**, **Standard: 1.45 s**, and
**Relaxed: 1.45 s**, with their upstream jerk settings. `radard.py` and
`longcontrol.py` remain byte-for-byte upstream. Vision leads use upstream model
velocity with its ego-speed correction; native radar association and filtering
remain available where the vehicle supplies radar. Lead trajectories use upstream model-predicted future acceleration with the
current lead state as their anchor, bounded optimism and conservative fallback.
On the Sierra VOACC port, that fallback is extrapolation of the same vision lead,
not independent physical radar. The native MPC allows up to 20 solver iterations
and preserves Batmobile's independent stationary-stop constraint. The 6 m
standstill gap is unchanged. Crumbly Cheddar updates the small model used on C3X;
its model bytes match the prior `batmobile-ch3-model` branch. The large model
also includes the earlier Fairy Tale update.

Chill positive acceleration is limited to **1.6, 1.2, 0.8 and 0.6 m/s²** at
**0, 36, 90 and 144 km/h**, interpolated between those points: approximately
**1.02 m/s² at 60 km/h** and **0.69 m/s² at 120 km/h**. Manual and automatic E2E
retains the **2.0 m/s²** ceiling. The selected positive output also obeys its
mode's ceiling. The measured-acceleration taper and newer one-second cruise
filter have been removed; the original speed-dependent cruise jerk limits remain.

When a lead or model candidate is controlling acceleration, positive cruise
history is bounded by the selected positive output. Releasing that constraint
therefore cannot uncover an accumulated high cruise request. Negative lead
braking is not copied into positive cruise history. Stronger lead/model braking
still wins the existing minimum-candidate selection. A lower mode ceiling applies
immediately; an already-high acceleration request can drop when that ceiling
changes. SET is applied before map recovery clears E2E in the same card update.
The vehicle's actuator delay and existing acceleration can still cause transient
overshoot after a late lower SET. Upstream's personality acceleration boost remains limited to full E2E. Relaxed
has no boost; Standard adds up to **0.15 m/s² plus 10%** of positive model
acceleration, and Aggressive up to **0.30 m/s² plus 20%**. Model-plan progress
gates the boost, curves disable it, and the additive bias returns gradually
after slowing clears. Its state resets when leaving full E2E. It does not affect Chill or the raw-model stop/slowing
inputs. Stronger lead and cruise constraints still win, and the selected output
retains the mode's ceiling. Relaxed and Standard now share native following time
and jerk weights; their boost differs only during full E2E.

The narrow slowing assist can enter only when the model's current lead-speed
estimate is **below 55 km/h**, with a present accepted lead and sustained model
braking. Distance and native lead data still provide proximity and release
checks. The assist does not replace lead velocity or relax the regular MPC's
braking. Once entered, a brief speed estimate above 55 km/h does not itself
release the assist. Qualified model stopping intent can also activate the
retained stop target, with real-lead overlap checks and existing release rules.

When enabled SLC has no usable mapped limit, its request automatically admits
the native model acceleration and curve-speed result into planning.
A fresh SET without a map selects the higher of current speed and **Initial Max Speed** from Settings → Toggles,
bounded by the normal cruise limits. A map outage while already engaged keeps
the previous SET, and RESUME retains the previous selection. A later explicit
SET during a gap waits for the planner's fresh fallback acknowledgment before
applying the same initial speed rule.

The top-right button restores a persistent manual E2E selection. E2E ON admits
the model action even with a valid mapped speed, capped by the offset-adjusted
map target and any lower manual SET. That maximum applies even if automatic
SLC is disabled. E2E OFF retains automatic no-map fallback and the existing
qualified stop/slow-lead assists. Mapped recovery applies SET before clearing
automatic fallback in the same card update. Manual E2E stays on across recovery.

## Always-on lateral (AOL)

AOL defaults ON when the setting has never been saved; later choices persist.
Once booted, calibrated and ready in Drive, it can request steering without
engaging cruise. It is supported only on the camera-long GM Sierra/Silverado
configuration carrying the new safety flag and matching Panda firmware.
Older firmware or another safety configuration cannot grant AOL permission.

The AOL page contains Always on Steering, Steer when braking (default OFF), and
Steer above (default 10 km/h). The speed control uses +/- 5 in the selected
display units and stores the physical speed in km/h; changing units alone never
changes the threshold. The old Toggles-page AOL entry has moved here.

Nudgeless Lane Changes defaults ON and applies to ordinary cruise-linked lane
changes independently of Always on Steering. Switching it OFF restores the
steering nudge requirement. Its subordinate Also in AOL Mode option defaults
OFF; enabling it permits nudgeless lane changes while AOL steers with cruise
off. That option is available only with both Always on Steering and Nudgeless
Lane Changes enabled, and retains its saved choice when either parent is off.

The Sierra/Silverado AOL steering floor is the greater of 10 km/h and the saved
threshold. Below it, AOL withdraws its
request and the hands show grey with a bright outline unless paused or suspended,
which retains the orange indication. Crossing back above the
floor can resume AOL without a toggle, provided the other readiness checks pass
and a fault has not suspended it. This floor is separate from the
existing `minSteerSpeed = -1` override, which continues to hide the stock
low-speed steering warning. Normal cruise steering behavior is unchanged.

Holding the brake or regen braking pauses AOL unless Steer when braking is
enabled. The parking brake and any gear other than Drive always pause AOL.
Braking still disengages longitudinal control. Brake release or return to Drive
can resume AOL once readiness checks pass. Cancel only cancels cruise and
leaves AOL in its current state; it cannot clear a fault. AOL-only steering
cannot initiate lane changes unless Also in AOL Mode is enabled together with
Nudgeless Lane Changes. Normal lane-change assistance remains available with
cruise engaged. Lane-change initiation and completion follow the upstream state
machine, with the configured nudge requirement; the painted-lane centering
policy still releases while the lane-change state is active.
Show AOL Alerts defaults OFF. While cruise is off, routine steering-limit,
low-speed, lane-change status and resume prompts are hidden, and deliberate
Cancel/brake/parking-brake pauses stay quiet. Turning this setting ON restores
those AOL prompts and pause chimes. Steering faults, driver-monitoring,
collision, blindspot and other safety warnings remain enabled. Cruise-engaged
alerts and normal cruise-disengagement sounds retain their usual behavior.

An isolated temporary steering or traction-status interruption can recover after
three continuous seconds of clean readiness, above the configured speed, in
Drive, with brake/regen released and no driver steering override. Orange hands
flash at 2 Hz during this countdown and the bounded firmware handshake. A
single rising-edge recovery request can clear only a host-origin suspension;
Panda preserves its own CAN/lease, gear-integrity, relay and protocol fault
latches until explicit driver rearming. Recovery times out after one second if
not acknowledged. Driver steering override after the request is sent is handled
as ordinary active steering override while Panda acknowledges; it does not
relatch a fault. Brake/regen, gear, speed and readiness checks still cancel the
handshake. A recurrence requires SET/RESUME or OFF-to-ON unless there
have been 30 continuous seconds of acknowledged assistance since recovery.
Any independent host readiness failure cancels eligibility. Startup and unknown
firmware latches never become automatic-recovery candidates.

AOL has separate host intent, Panda acknowledgment and actual steering states.
It never grants longitudinal control. Driver-monitoring, calibration, fresh
model/CAN messages, gear, driver torque, torque/rate limits, heartbeat and fault
checks remain required. Safety alerts continue while AOL steers without cruise.

One historical startup diagnostic is qualified separately: on the verified
single-tres camera-long Silverado configuration, a lone `interruptRateCan2`
fault can remain latched after diagnostics on unused CAN1 stop. AOL requires
two seconds of fresh, distinct Panda samples with zero diagnostic IRQ activity,
unchanged diagnostic counters, and clean driving controllers CAN0/2 before
accepting that historical bit. New activity, stale samples, transport/integrity
faults, other fault types, and other hardware/configurations do not receive this
exception. Loss of this health qualification after AOL has armed still requires
driver rearming.

Cumulative driving-bus error totals and stored error codes can also survive
between drives. Beyond the legacy CAN0 error/loss pair, their exact history must
be continuously witnessed before GM mode and verified in stationary Park or
brake-held stationary Drive. Drive requires fresh valid vehicle data, valid CAN,
no CAN timeout, the foot brake, and exactly zero raw speed. This covers a shift
out of Park before vehicle data becomes valid. A stationary sample first seen
after GM mode cannot establish the missing startup witness. The separate
receive-error and RX-check handoff allowances still require their Park witness.
Both driving buses must keep receiving with clean current error status for the
qualification window. A new counter or stored-code change, stale evidence, or
reset invalidates this allowance; it cannot be rebaselined while driving or
bypassed with SET. This establishes preexisting history, not the original cause
of a retained error.

The painted-lane centering selector now persists across drives and manager
restarts. It defaults ON only before a choice has been saved.

Painted-lane centering requires two sufficiently confident, plausible lane lines.
Entry requires both line probabilities to remain at least **0.92** for **0.75 s**,
with the fitted width inside **2.70–5.10 m**. An active policy can retain ordinary
widths with both probabilities at least **0.70**. A narrower **2.60–2.70 m** fit
can retain an already-active policy only while both probabilities remain at
least **0.92**; it cannot start centering. A further model-estimate tolerance
can retain already-active centering with median width at least **2.50 m** and
10th-percentile width at least **2.45 m**, but only when both probabilities are
at least **0.92**, both near-field line standard deviations are at most
**0.10 m**, and the robust width spread is at most **0.20 m**. These bounds are
qualification tolerances, not a measurement of the physical road width. Ordinary
widths retain their existing variation check. Every decision uses the current
two painted lines; no old width or boundary is substituted. Missing paint or
geometry outside the applicable bounds immediately returns to E2E.
It retains the bounded curvature correction, fresh-confidence arming, visual
status and curve-reversal pause, which decreases from **0.30 s** at low speed to
**0.05 s** at 100 km/h. Missing paint returns to the model path. Nudgeless lane
changes require a fresh signal activation after engagement; an existing or held
signal cannot initiate another maneuver. Blindspot, minimum-speed and timeout
guards remain.

## Maps, display and parked recording

- SLC retains offsets, acceptance/resume preferences, live maps, optional offline
  packages, scheduled updates and conditional school/construction restrictions.
  Advanced preview is optional. Fresh valid limits apply without an extra
  two-second qualification or warning timer. Green sign pulsing follows the
  controller's actual adjustment. Lower-limit anticipation and the narrow
  highway-merge exception retain their geometry, freshness and distance checks;
  ordinary higher limits still wait for road entry.
- Engaged driving always requests the narrow, zoomed camera view, including
  low-speed and automatic E2E operation. Disengaged driving retains low-speed
  wide-view hysteresis. Camera and overlay crops share calibrated alignment on
  the current upstream CPU renderer.
- Stop bars use mici's lane-wide ground projection, edge easing and visibility
  fades with Batmobile's green approach and yellow/red stop colours. Existing
  model stop distances, readouts, lead suppression and brake holds are retained;
  the presentation does not replace the stop detector or add distance filtering.
- The gap button's three bars represent stock personalities: tap to cycle, hold
  to toggle painted-lane centering. The separate top-right button taps between
  Chill and E2E, while a 0.6-second hold toggles AOL. Its green hands require
  fresh, confirmed active steering; ready, off and paused states remain distinct.
  The background stays dark in every state.
  The original comma icons have solid hands with fading forearms and no text
  above or below the control. Brake and blindspot indicators,
  SLC/Sentry controls and the Batmobile appearance are retained.
- Sentry retains parked recording, sensor triggers, parking choices, power
  limits, eye display and upload coordination. Its separate encoder sockets and
  native service registrations are included in the build. While Sentry is
  enabled, its selected voltage cutoff also overrides the system cutoff during
  cooling, skipped parking, expired capture and a missing controller lease.
  Disabling Sentry restores the stock threshold. Forced shutdown and ordinary
  ignition, time and energy-budget protections are preserved.

See [SLC and offline maps](slc-offline-maps.md),
[dynamic speed zones](dynamic-speed-zones.md), and [C3x UI](c3x-ui.md) for details.

## Removed experiments and validation limits

This rebuild excludes custom lead IDs, differentiated-distance lead velocity,
custom future-lead velocity integration and transition-history blending. It also
excludes road-edge centering assistance, learned lane-width carryover, inferred
one-line boundaries and their virtual UI geometry. Raw upstream road-edge model
outputs and standard display remain. Retired schema ordinals are reserved for
recorded-log compatibility; they do not enable the old policies.

Validation includes lane/nudgeless behavior, automatic SLC and slowing-assist
gates, stop-target behavior, native MPC cases, map matching and preview,
UI geometry/state, GM calibration and Sentry regression tests. The integration
audit checks real schema construction, service/parameter registration and the
unchanged upstream lead-processing files. Preserve these checks when updating
upstream; schema and service additions require rebuilding native consumers.

Subsequent recorded drives have been reviewed to diagnose UI and SLC behavior.
The restored cruise limits and handoff change have offline planner replay and
synthetic closed-loop validation; this revision has not yet been validated in a
vehicle. The narrow-paint exception has qualification replay and unit coverage,
not closed-loop lateral validation. These checks do not
establish road performance, model-inference timing, camera transition appearance
or braking improvement. No new road-validation result is implied by retaining
an archived feature.
