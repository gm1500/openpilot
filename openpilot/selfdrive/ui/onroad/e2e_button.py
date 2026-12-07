import time
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.car.lateral_only import lateral_only_speed_available
from openpilot.selfdrive.ui.onroad.gap_lane_gesture import GapLaneGesture
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import draw_polygon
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
  # A vertical hand joins an angled forearm. Round the union once per cached
  # layout; the long palm edges stay vertical and there is no separate thumb.
  corners = np.array(((62, -34), (78, -34), (78, 5.5), (96, 35), (86, 41), (65.4, 8), (62, 8)), dtype=np.float32)
  contour = []
  for i, corner in enumerate(corners):
    before, after = corners[i - 1] - corner, corners[(i + 1) % len(corners)] - corner
    before_length, after_length = np.linalg.norm(before), np.linalg.norm(after)
    inset = min(2.5, before_length / 4, after_length / 4)
    start, end = corner + before * (inset / before_length), corner + after * (inset / after_length)
    for t in (0., .5, 1.):
      contour.append((1 - t) ** 2 * start + 2 * (1 - t) * t * corner + t ** 2 * end)
  shapes = []
  for side in (-1, 1):
    points = [rl.Vector2(cx + side * x * scale, cy + y * scale) for x, y in contour]
    grip = np.array([(p.x, p.y) for p in points], dtype=np.float32)
    border = (*points, points[0])
    if not outline:
      shapes.append(('stroke', border, shadow))
    # One union polygon prevents the hand/forearm join from being blended twice.
    shapes.append(('grip', grip, color))
    if outline:
      shapes.append(('stroke', border, edge))
  return shapes


def draw_steering_hands(center, scale, color, outline=False):
  """Rounded vertical grips and solid forearms with a bright unavailable outline."""
  width = (2.5 if outline else 3) * scale
  rect = rl.Rectangle(center.x - 96 * scale, center.y - 96 * scale, 192 * scale, 192 * scale)
  for kind, points, tint in _hand_geometry(center.x, center.y, scale, (color.r, color.g, color.b, color.a), outline):
    if kind == 'stroke':
      rl.draw_spline_linear(points, len(points), width, tint)
    else:
      draw_polygon(rect, points, tint)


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
