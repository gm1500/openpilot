import time
import raylib_nb as rl

from openpilot.selfdrive.ui.onroad.gap_lane_gesture import GapLaneGesture
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget, device


GAP_GREEN = rl.Color(13, 248, 122, 255)
ICON_GREY = rl.Color(110, 110, 110, 255)
ICON_BACKGROUND = rl.Color(0, 0, 0, 166)
LANE_TOP = .23
LANE_BOTTOM = .77


def _lane_half_width(y):
  return .28 + (y - LANE_TOP) * (.34 - .28) / (LANE_BOTTOM - LANE_TOP)


def draw_gap_lane_icon(rect, personality, pressed=False):
  alpha = 180 if pressed else 255
  green = rl.Color(GAP_GREEN.r, GAP_GREEN.g, GAP_GREEN.b, alpha)
  grey = rl.Color(ICON_GREY.r, ICON_GREY.g, ICON_GREY.b, alpha)
  center_x, center_y = rect.x + rect.width / 2, rect.y + rect.height / 2
  rl.draw_circle(int(center_x), int(center_y), rect.width / 2, ICON_BACKGROUND)
  for side in (-1, 1):
    rl.draw_line_ex(rl.Vector2(center_x + side * rect.width * _lane_half_width(LANE_TOP), rect.y + rect.height * LANE_TOP),
                    rl.Vector2(center_x + side * rect.width * _lane_half_width(LANE_BOTTOM), rect.y + rect.height * LANE_BOTTOM),
                    rect.width * .035, grey)

  # Bottom-up: aggressive=1, standard=2, relaxed=3.
  bars = personality + 1 if personality in (0, 1, 2) else 0
  for index in range(3):
    top, bottom = .28 + .17 * index, .375 + .17 * index
    # Evaluate the same lane profile at BOTH edges of each bar. A constant
    # inset makes each trapezoid's sides parallel to the adjacent lane lines.
    top_half_width = rect.width * (_lane_half_width(top) - .055)
    bottom_half_width = rect.width * (_lane_half_width(bottom) - .055)
    points = [rl.Vector2(center_x - top_half_width, rect.y + rect.height * top),
              rl.Vector2(center_x - bottom_half_width, rect.y + rect.height * bottom),
              rl.Vector2(center_x + top_half_width, rect.y + rect.height * top),
              rl.Vector2(center_x + bottom_half_width, rect.y + rect.height * bottom)]
    rl.draw_triangle_strip(points, len(points), green if index >= 3 - bars else grey)


class GapLaneButton(Widget):
  """Tap to cycle the driving personality."""

  def __init__(self):
    super().__init__()
    self._gesture = GapLaneGesture()
    self._consume_until = 0.
    self._personality: int | None = None
    self._requested_personality: int | None = None
    self._request_time = 0.

  @property
  def is_pressed(self):
    return self._gesture.pressed or time.monotonic() < self._consume_until

  def _reset_touch(self):
    self._gesture.reset()
    self._consume_until = 0.

  def show_event(self):
    self._reset_touch()
    self._requested_personality = None
    super().show_event()

  def hide_event(self):
    self._reset_touch()
    super().hide_event()

  def _update_state(self):
    sm, now = ui_state.sm, time.monotonic()
    fresh = (ui_state.started and ui_state.has_longitudinal_control and sm.valid['selfdriveState'] and
             sm.recv_frame['selfdriveState'] >= ui_state.started_frame and
             0 <= now - sm.recv_time['selfdriveState'] <= .5)
    personality = sm['selfdriveState'].personality.raw if fresh else None
    if personality not in (0, 1, 2):
      personality = None
    # Display acknowledged state. Pending taps only choose the next request.
    if personality != self._personality or personality == self._requested_personality or now - self._request_time >= .5:
      self._requested_personality = None
    self._personality = personality
    if not ui_state.started or not device.awake or not self.enabled or not self.is_visible:
      self._reset_touch()

  def _process_mouse_events(self):
    if not ui_state.started or not device.awake or not self.enabled or not self.is_visible or not self._touch_valid():
      self._reset_touch()
      return
    for event in gui_app.mouse_events:
      inside = rl.check_collision_point_rec(rl.Vector2(event.pos.x, event.pos.y), self._hit_rect)
      if self._gesture.pressed and event.left_released:
        self._consume_until = time.monotonic() + .2
      if self._gesture.event(event, inside) == 'tap' and self._personality is not None:
        current = self._requested_personality if self._requested_personality is not None else self._personality
        self._requested_personality = (current - 1) % 3  # same order as the physical gap button
        self._request_time = time.monotonic()
        ui_state.params.put('LongitudinalPersonality', self._requested_personality)

  def _render(self, rect):
    draw_gap_lane_icon(rect, self._personality, self._gesture.pressed)
