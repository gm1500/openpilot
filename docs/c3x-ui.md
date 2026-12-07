# C3x UI

Only the exact `batmobile` branch greets the driver with **Batmobile Activated**
and the existing hands-on-wheel, eyes-on-road reminder. Other development branches
use the standard untested-branch alert. Dashcam, unsupported-car and security-key
alerts retain their own messages.

On `batmobile`, the C3x driver-monitor face has rounded Batman ears and angled
eyes. They share the existing head-pose, depth and fade calculations, white
opacity, steering-wheel icon and tracking arcs. Other branches retain the
standard face. Driver-monitoring alerts also remain active during AOL steering
without cruise engagement.

The sidebar TEMP value shows the device's reported maximum temperature in °C,
with the existing thermal warning colours. VEHICLE shows live supply voltage
in volts. Missing or stale readings show dashes; a disconnected panda retains
the NO PANDA status.

Construction and school headers fill the sign's full width, following its rounded
top corners. The original label row retains a small lower padding; sign size and
speed-number placement are unchanged.

Camera framing stays zoomed in whenever openpilot is engaged, including Chill
and automatic end-to-end control at low speeds. Disengaged low-speed driving
uses the wide view. Calibrated crop alignment is shared by camera video and model
overlays; a zoom animation reaches the matching narrow crop before switching.
The current upstream CPU camera renderer is retained, without the former EGL
texture crossfade. Brief invalid inputs retain the current request; offroad resets
it. The same framing policy applies to comma 4.

The planned path, lane lines and road edges fade across the bottom quarter of
the camera viewport and at its left and right boundaries. The full-width dark
bottom shade is removed, leaving the camera image unchanged outside the road
ribbons. The path retains its far-end fade over 12% of the viewport height;
lane lines and road edges do not receive extra endpoint fades. These are spatial
opacity fades, with no time delay before a newly detected line appears.

Path sides fade inward over the projected width of a nominal full-confidence
lane stroke at the bottom of the viewport. The reference follows camera framing
and does not shrink when lane confidence falls. Feather width is measured
perpendicular to curved/slanted edges, capped at half a narrow span so the
center remains visible. The path's original outer geometry and color gradient
are preserved; the camera image, lead markers, and stop bars are not blurred.

A small native rasterizer built by the normal UI SCons target applies these
opacity bands during polygon filling. It writes directly into the existing
framebuffer, keeps the constant-color interior fast, and does not construct
triangle meshes, split at color stops, or copy the full screen. Source-only
previews without the native library use the original polygon renderer. Device
frame times must still be checked after installation; desktop benchmarks do
not establish the overhead on the comma.

The speed-limit sign displays the new posted limit without a separate warning
countdown. Green pulsing follows the controller's actual speed adjustment and
stops when that adjustment is cancelled or completed. A future preview stays
visible but does not flash for a different adjustment; matching includes the
configured speed offset. A fresh valid limit can
apply on its first update; preview geometry, range and manual-override rules
still apply. When no mapped limit is available, the sign shows the automatic end-to-end icon and
OVERRIDE without a MAXIMUM or km/h label. A fresh engagement uses **Initial Max Speed**
from Settings → Toggles, or the current speed if higher. Map gaps while engaged retain the previous SET.

The top-right control restores a manual E2E toggle. Tap to switch between Chill
and E2E; a 0.6-second hold toggles AOL and never also changes E2E. The fill ring
shows hold progress. The control uses comma's original wheel or experimental
icon at its original scale, without text above, below or inside the button.
Solid hands grip the icon, with forearms fading to transparent. E2E respects the
current map target including its configured offset, or a lower manual SET.

| AOL state | Appearance | Meaning |
| --- | --- | --- |
| OFF | Original icon without hands, dark background | AOL disabled; ordinary cruise-linked steering remains available |
| READY | White hands, dark background | Enabled, but not currently steering |
| ON | Green hands, dark background | Fresh controller acknowledgment and actual lateral actuation |
| PAUSED | Solid orange hands, dark background | Brake held, Reverse/other non-Drive gear or fault suspension |
| Waiting / unavailable | Grey hands with a bright light-grey outline, dark background | Below steering speed, waiting for fresh state, or unsupported safety configuration |

Brake, regen, parking brake and non-Drive gear pause AOL temporarily. Cancel
only cancels cruise; AOL stays in its current state. A fault suspension requires
SET/RESUME or an OFF-to-ON toggle to re-enable. The wheel/experimental symbol
remains independent of the AOL status. The same button is included in both HUD
layouts, and sleep/offroad transitions cancel pending touches.
AOL-only steering does not initiate lane changes unless both Nudgeless Lane
Changes and its Also in AOL Mode option are enabled on the AOL settings page.
Show AOL Alerts defaults OFF on the AOL page: routine steering-limit, low-speed,
lane-change status and resume prompts are hidden while cruise is off, and
deliberate AOL pause chimes are quiet. Enabling it restores those prompts and
chimes. Safety warnings and normal cruise alerts remain enabled. The unavailable
hands have a dark-grey body and brighter contour; both forearms fade to clear.

Three following-gap bars represent stock Cheddar Aggressive, Standard and Relaxed
personalities. Tap to cycle; hold to toggle painted-lane centering. A green ring
fills clockwise over the 0.6-second hold, whether centering is currently on or off,
and clears on release or cancellation. A hold never also changes the following gap.
No virtual road edge, retained-width or memory boundary is drawn.

The engagement border shows a brighter red center quarter along the top while
driver, vehicle-hold or applied openpilot braking is active. GM does not currently
decode physical brake-lamp status; coasting alone does not light this strip.
Orange blind-spot brackets follow the border's thickness and corner profile,
wrapping slightly onto top and bottom with short faded ends. Signaling toward an
occupied side flashes its bracket red at 2 Hz. Feedback also works in manual drive
and is drawn over the on-road content.

Real leads use flat bars, retaining each vehicle's lateral position and the
yellow-to-red distance/closing-speed cue. Their width matches the displayed path
at the bar's screen row; leads beyond the shortened path use the same projected
1.8 m width. Virtual stops match the path's left and right edges at their actual
displayed rows, including after the near-stop dock moves them. Both the green
approach and yellow-to-red confirmed/held bars use this geometry, without lane
confidence or lane-width easing. Perspective, curved-road geometry, the
0.1-second visibility fade, 0.25-second engagement brightness transition,
distance readout and brake-hold label are retained.

The display consumes the existing ModelStop marker without another longitudinal
filter or a replacement stop-distance estimate. The current model/target
filters and bumper offset remain authoritative. Ordinary confirmed-target
withdrawal may fade only with fresh, valid inputs and no real lead. Stale data,
calibration loss, a new lead, timing/drive resets, released brake holds and green
withdrawal clear the cached presentation immediately. Animation never changes
the planner or retains a control target.
