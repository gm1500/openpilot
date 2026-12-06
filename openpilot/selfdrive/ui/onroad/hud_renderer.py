import raylib_nb as rl
from dataclasses import dataclass
from openpilot.common.constants import CV
from openpilot.selfdrive.ui import UI_BORDER_SIZE
from openpilot.selfdrive.ui.onroad.gap_lane_button import GapLaneButton
from openpilot.selfdrive.ui.onroad.e2e_button import E2EButton
from openpilot.selfdrive.ui.onroad.speed_limit import SpeedLimitButton
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import FontWeight, MousePos, font_fallback, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371


@dataclass(frozen=True)
class UIConfig:
  header_height: int = 300
  border_size: int = 30
  button_size: int = 192
  set_speed_width: int = 180
  set_speed_height: int = 204


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  ENGAGED = rl.Color(128, 216, 166, 255)
  GREY = rl.Color(166, 166, 166, 255)
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)
  HEADER_GRADIENT_START = rl.Color(0, 0, 0, 114)
  HEADER_GRADIENT_END = rl.BLANK


UI_CONFIG = UIConfig()
FONT_SIZES = FontSizes()
COLORS = Colors()


class CurrentSpeedButton(Widget):
  SPEED_CENTER_Y = 180
  UNIT_CENTER_Y = 290

  def __init__(self):
    super().__init__()
    self.speed = 0.0
    self._hidden = ui_state.params.get_bool("HudSpeedHidden")
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font_medium = gui_app.font(FontWeight.MEDIUM)
    self.set_click_callback(self._toggle)

  @property
  def unit(self) -> str:
    return tr("km/h") if ui_state.is_metric else tr("mph")

  def bounds_for_hud(self, rect: rl.Rectangle) -> rl.Rectangle:
    # The HUD is inset, but the touch target begins at the top edge of the display.
    top = rect.y - UI_BORDER_SIZE
    width = measure_text_cached(self._font_bold, "000", FONT_SIZES.current_speed).x
    unit = self.unit
    unit_height = measure_text_cached(self._font_medium, unit, FONT_SIZES.speed_unit).y
    # Distance from the line center to the lower ink edge in the Inter unit labels.
    # For other labels use the full line box.
    descent = .5
    if font_fallback(self._font_medium) is self._font_medium:
      if unit == "km/h":
        descent = .40
      elif unit == "mph":
        descent = .475
    else:
      width += 6  # Noto digits overhang their measured advance by up to 3 px per side.
    height = self.UNIT_CENTER_Y + round(unit_height * descent)
    return rl.Rectangle(rect.x + (rect.width - width) / 2, top, width, height)

  def _toggle(self):
    self._hidden = not self._hidden
    ui_state.params.put_bool("HudSpeedHidden", self._hidden, block=True)

  def _render(self, rect: rl.Rectangle) -> None:
    if self._hidden:
      return

    speed_text = str(round(self.speed))
    speed_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + (rect.width - speed_size.x) / 2, rect.y + self.SPEED_CENTER_Y - speed_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = self.unit
    unit_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + (rect.width - unit_size.x) / 2, rect.y + self.UNIT_CENTER_Y - unit_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.set_speed: float = SET_SPEED_NA
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False

    self._current_speed_button = self._child(CurrentSpeedButton())
    self._speed_limit_button = self._child(SpeedLimitButton())
    self._gap_lane_button = self._child(GapLaneButton())
    self._e2e_button = self._child(E2EButton())

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    if not ui_state.received_since_started("carState"):
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    car_state = sm['carState']

    self.set_speed = car_state.vCruiseCluster
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA

    if self.is_cruise_set and not ui_state.is_metric:
      self.set_speed *= KM_TO_MILE

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""
    # Draw the header background
    rl.draw_rectangle_gradient_v(
      int(rect.x),
      int(rect.y),
      int(rect.width),
      UI_CONFIG.header_height,
      COLORS.HEADER_GRADIENT_START,
      COLORS.HEADER_GRADIENT_END,
    )

    self._draw_set_speed(rect)

    self._current_speed_button.speed = self.speed
    self._current_speed_button.render(self._current_speed_button.bounds_for_hud(rect))

    lane_icon_x = rect.x + rect.width - UI_CONFIG.border_size - UI_CONFIG.button_size
    lane_icon_y = rect.y + rect.height - UI_CONFIG.border_size - UI_CONFIG.button_size
    self._gap_lane_button.render(rl.Rectangle(lane_icon_x, lane_icon_y, UI_CONFIG.button_size, UI_CONFIG.button_size))
    self._e2e_button.render(rl.Rectangle(lane_icon_x, rect.y + UI_CONFIG.border_size, UI_CONFIG.button_size, UI_CONFIG.button_size))

  def user_interacting(self, pos: MousePos) -> bool:
    # Children process the whole event batch first. Route each road press by its
    # own position, even if that speed tap has already ended or been cancelled.
    return (rl.check_collision_point_rec(rl.Vector2(*pos), self._current_speed_button.rect) or self._gap_lane_button.is_pressed or
            self._speed_limit_button.is_pressed or self._e2e_button.is_pressed)

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    set_color = COLORS.GREY
    if self.is_cruise_set:
      set_color = COLORS.ENGAGED if ui_state.status == UIStatus.ENGAGED else COLORS.WHITE
    sign = rl.Rectangle(rect.x + 56, rect.y + 45, UI_CONFIG.set_speed_width, UI_CONFIG.set_speed_height)
    self._speed_limit_button.set_speed = self.set_speed if self.is_cruise_set else None
    self._speed_limit_button.set_color = set_color
    self._speed_limit_button.render(sign)
