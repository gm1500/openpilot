import time
from dataclasses import dataclass
from functools import lru_cache

import raylib_nb as rl

from openpilot.selfdrive.car.lateral_only import lateral_only_speed_available
from openpilot.selfdrive.ui.onroad.gap_lane_gesture import GapLaneGesture
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget, device


@dataclass(frozen=True)
class E2EButtonState:
  requested: bool = False
  active: bool = False
  lateral_requested: bool = False
  lateral_active: bool = False
  lateral_supported: bool = False
  lateral_available: bool = False
  lateral_suspended: bool = False
  lateral_rearming: bool = False
  fresh: bool = False

  @property
  def hands_outline(self):
    return (self.lateral_requested and not (self.fresh and self.lateral_suspended) and
            not (self.fresh and self.lateral_supported and self.lateral_available))


def read_button_state(ui, now):
  sm = ui.sm

  def message_fresh(service):
    return (ui.started and sm.valid[service] and sm.recv_frame[service] >= ui.started_frame and
            0 <= now - sm.recv_time[service] <= .5 and 0 <= now - sm.logMonoTime[service] * 1e-9 <= .5)

  fresh = all(message_fresh(service) for service in ('selfdriveState', 'carControl'))
  ss, cc = sm['selfdriveState'], sm['carControl']
  lateral_supported = fresh and bool(getattr(ss, 'alwaysOnLateralSupported', False))
  cs, cp = sm['carState'], ui.CP
  lateral_available = bool(lateral_supported and message_fresh('carState') and cp is not None and
                           lateral_only_speed_available(cp, cs, getattr(ss, "alwaysOnLateralMinSpeedKph", 0.)))
  return E2EButtonState(
    requested=ui.experimental_mode,
    active=bool(fresh and ss.experimentalMode and cc.longActive),
    lateral_requested=ui.always_on_lateral,
    lateral_active=bool(lateral_available and ui.always_on_lateral and not getattr(ss, 'alwaysOnLateralSuspended', False) and
                        getattr(ss, 'alwaysOnLateralActive', False) and cc.latActive),
    lateral_supported=lateral_supported,
    lateral_available=lateral_available,
    lateral_suspended=bool(fresh and getattr(ss, 'alwaysOnLateralSuspended', False)),
    lateral_rearming=bool(fresh and getattr(ss, 'alwaysOnLateralRearming', False)),
    fresh=fresh)


@lru_cache(maxsize=16)
def _hand_geometry(cx, cy, scale, rgba, outline):
  # The icon moves when the viewport changes. Build its points and tints once
  # per layout/visual state; each draw still blends over the live camera.
  color = rl.Color(*rgba)
  shadow = rl.Color(0, 0, 0, round(color.a * .75))
  edge = rl.Color(220, 228, 235, color.a)
  outer = ((61, -37), (66, -38), (71, -31), (73, -23), (76, -17), (78, -5), (78, 3), (86, 17))
  inner = ((61, -32), (62, -25), (61, -18), (57, -18), (52, -27), (48, -27), (49, -19), (74, 26))
  shapes = []
  for side in (-1, 1):
    def point(p, side=side):
      return rl.Vector2(cx + side * p[0] * scale, cy + p[1] * scale)

    def band(a, b, c, d, tint, side=side):
      # A single strip draws the two original triangles in mirrored winding.
      shapes.append(((a, c, b, d) if side == -1 else (a, b, c, d), tint))

    points = [point(p) for p in outer + inner[::-1]]
    contour = list(zip(points, points[1:] + points[:1], strict=True))
    if not outline:
      shapes.extend((line, shadow) for line in contour)
    for i in range(len(outer) - 1):
      band(point(outer[i]), point(inner[i]), point(outer[i + 1]), point(inner[i + 1]), color)
    if outline:
      # Leave the wrist open where it joins the forearm.
      shapes.extend((line, edge) for i, line in enumerate(contour) if i != len(outer) - 1)

    def along(start, end, t, project=point):
      return project((start[0] + (end[0] - start[0]) * t, start[1] + (end[1] - start[1]) * t))

    a, b = point(outer[-1]), point(inner[-1])
    for i in range(24):
      t = (i + 1) / 24
      c, d = along(outer[-1], (94, 42), t), along(inner[-1], (83, 42), t)
      alpha = round(color.a * (1 - ((i + .5) / 24) ** 1.3))
      band(a, b, c, d, rl.Color(color.r, color.g, color.b, alpha))
      if outline:
        fading_edge = rl.Color(edge.r, edge.g, edge.b, alpha)
        shapes.extend((((a, c), fading_edge), ((b, d), fading_edge)))
      a, b = c, d
  return shapes


def draw_steering_hands(center, scale, color, outline=False):
  """Filled grips with a bright unavailable outline and fading forearms."""
  width = (2.5 if outline else 3) * scale
  for points, tint in _hand_geometry(center.x, center.y, scale, (color.r, color.g, color.b, color.a), outline):
    if len(points) == 2:
      rl.draw_line_ex(points[0], points[1], width, tint)
    else:
      rl.draw_triangle_strip(points, 4, tint)


def button_colors(state, pressed=False, now=None):
  alpha = 180 if pressed else 255
  available = state.fresh and state.lateral_supported and state.lateral_available
  active = available and state.lateral_requested and state.lateral_active and not state.lateral_suspended
  background = rl.Color(0, 0, 0, 166)
  if not state.lateral_requested:
    hands = None
  elif state.fresh and state.lateral_rearming:
    # Two flashes per second while readiness is continuously clean and a rearm
    # attempt is imminent. Never flash from stale selfdriveState messages.
    stamp = time.monotonic() if now is None else now
    hands = rl.Color(255, 152, 0, alpha if int(stamp * 4) % 2 == 0 else round(alpha * .2))
  elif state.fresh and state.lateral_suspended:
    hands = rl.Color(255, 152, 0, alpha)
  elif state.hands_outline:
    hands = rl.Color(90, 100, 110, alpha)
  elif active:
    hands = rl.Color(13, 248, 122, alpha)
  else:
    hands = rl.Color(255, 255, 255, alpha)
  mode = rl.Color(255, 255, 255, alpha if state.fresh else round(alpha * .6))
  return background, hands, mode


def draw_e2e_button(rect, state, progress=0., pressed=False):
  scale = rect.width / 192.
  background, hands_color, mode_color = button_colors(state, pressed)
  center = rl.Vector2(rect.x + rect.width / 2, rect.y + rect.height / 2)
  rl.draw_circle(int(center.x), int(center.y), rect.width / 2, background)
  # Preserve the original comma button's 192 px circle and 144 px mode asset.
  # Show the driver's selected mode; automatic SLC fallback and stop assist
  # (including the green approach stage) never select the full E2E icon.
  name = 'experimental.png' if state.requested else 'chffr_wheel.png'
  icon = gui_app.texture('icons/' + name, round(144 * scale), round(144 * scale))
  rl.draw_texture_ex(icon, rl.Vector2(center.x - icon.width / 2, center.y - icon.height / 2), 0., 1., mode_color)
  if hands_color is not None:
    draw_steering_hands(center, scale, hands_color, outline=state.hands_outline)
  if progress > 0:
    ring = rl.Color(255, 255, 255, 255) if state.lateral_active else rl.Color(13, 248, 122, 255)
    rl.draw_ring(center, rect.width * .47, rect.width * .5, -90, -90 + 360 * progress, 64, ring)


class E2EButton(Widget):
  """Tap selects full E2E; a separate long hold selects always-on lateral."""

  def __init__(self):
    super().__init__()
    self._gesture = GapLaneGesture()
    self._consume_until = 0.
    self._state = E2EButtonState()
    self._drive_frame: int | None = None

  @property
  def is_pressed(self):
    # Consume release as well as press so the camera cannot also open its menu.
    return self._gesture.pressed or time.monotonic() < self._consume_until

  def _reset_touch(self):
    self._gesture.reset()
    self._consume_until = 0.

  def show_event(self):
    self._reset_touch()
    super().show_event()

  def hide_event(self):
    self._reset_touch()
    super().hide_event()

  def _update_state(self):
    if self._drive_frame != ui_state.started_frame:
      self._reset_touch()
      self._drive_frame = ui_state.started_frame
    self._state = read_button_state(ui_state, time.monotonic())
    if not ui_state.started or not device.awake or not self.enabled or not self.is_visible:
      self._reset_touch()

  def _act(self, action):
    if action is None:
      return
    self._consume_until = time.monotonic() + .2
    if action == 'hold':
      ui_state.set_always_on_lateral(not bool(ui_state.params.get('AlwaysOnLateral', return_default=True)))
    elif action == 'tap' and ui_state.map_cruise_supported:
      ui_state.set_experimental_mode(not ui_state.params.get_bool('ExperimentalMode'))

  def _process_mouse_events(self):
    if not ui_state.started or not device.awake or not self.enabled or not self.is_visible or not self._touch_valid():
      self._reset_touch()
      return
    for event in gui_app.mouse_events:
      inside = rl.check_collision_point_rec(rl.Vector2(event.pos.x, event.pos.y), self._hit_rect)
      releasing_contact = self._gesture.pressed and event.left_released
      self._act(self._gesture.event(event, inside))
      if releasing_contact:
        self._consume_until = time.monotonic() + .2
    self._act(self._gesture.advance(time.monotonic()))

  def _render(self, rect):
    draw_e2e_button(rect, self._state, self._gesture.progress(time.monotonic()), self._gesture.pressed)
