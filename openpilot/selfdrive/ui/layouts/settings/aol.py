"""Lane centering and always-on steering preferences."""
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.car.aol_settings import AOLSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import ListItem, MultipleButtonAction, ToggleAction, toggle_item
from openpilot.system.ui.widgets.scroller_tici import Scroller


class AOLSpeedButtons(MultipleButtonAction):
  def __init__(self, params):
    self.params = params
    super().__init__(['-', self.value_label, '+'], button_width=180)

  def value_label(self):
    metric = self.params.get_bool('IsMetric')
    speed = AOLSettings.read(self.params).min_speed_kph
    return f'{speed if metric else speed * CV.KPH_TO_MPH:.0f} {"km/h" if metric else "mph"}'

  def is_button_selected(self, index):
    return index == 1

  def select_button(self, index):
    if self.enabled and index in (0, 2):
      metric = self.params.get_bool('IsMetric')
      scale = 1. if metric else CV.MPH_TO_KPH
      current = round(AOLSettings.read(self.params).min_speed_kph / scale)
      speed = max(0, min(145 if metric else 90, current + (-5 if index == 0 else 5)))
      self.params.put('AolMinSpeedKph', speed * scale, block=True)


class IndentedToggle(ListItem[ToggleAction]):
  """Keep the switch aligned while indenting a dependent setting."""
  INDENT = 60

  def set_position(self, x, y):
    super().set_position(x + self.INDENT, y)

  def set_parent_rect(self, parent_rect):
    super().set_parent_rect(parent_rect)
    self._rect.width = max(0, parent_rect.width - self.INDENT)


class LaneCenteringLayout(Widget):
  def __init__(self):
    super().__init__()
    self.params = Params()
    self.normal = toggle_item('Normal centering',
      'Use detected lane markings to help center the vehicle. Hold the following-distance button on the screen to change this setting.',
      initial_state=self.params.get('LanePolicyEnabled', return_default=True), callback=ui_state.set_lane_policy_enabled)
    self.hybrid = self._centering_option('HybridCentering', 'Hybrid centering',
      'Center between a lane line and a road edge when they form a stable lane of suitable width. ' +
      'A closer lane marking immediately limits or stops the correction. An edge used for steering appears orange.')
    self.edge_only = self._centering_option('EdgeOnlyCentering', 'Edge-only centering',
      'Center between two road edges when lane lines are unavailable and the road is about one lane wide. ' +
      'Both edges appear orange when used for steering. A closer lane marking stops this mode immediately.')
    self.enable = toggle_item('Always on Steering',
      'Keep steering assistance ready when cruise is off. Cancel cancels cruise only. ' +
      'Driver monitoring remains required. Orange hands flash before attempting recovery from a cleared temporary fault. ' +
      'Hold the steering-wheel icon to switch this same setting on or off.',
      initial_state=self.params.get('AlwaysOnLateral', return_default=True), callback=ui_state.set_always_on_lateral)
    self.braking = toggle_item('Steer when braking',
      'Keep AOL steering assistance during pedal braking. Braking still disengages cruise and speed control. ' +
      'Park, Reverse, the parking brake, and steering or traction faults still stop AOL.',
      initial_state=self.params.get_bool('AolSteerWhenBraking'),
      callback=lambda value: self.params.put_bool('AolSteerWhenBraking', value, block=True))
    self.speed = ListItem('Steer above', action_item=AOLSpeedButtons(self.params),
      description='Minimum speed for AOL assistance, adjusted in steps of 5. The vehicle steering minimum still applies ' +
                  '(10 km/h on Sierra/Silverado). Changing display units preserves the stored road speed.')
    self.show_alerts = toggle_item('Show AOL Alerts',
      'Show routine steering-limit, low-speed and lane-change prompts, and play AOL pause chimes while cruise is off. ' +
      'Off by default. Steering faults, driver-monitoring, collision and blindspot warnings remain enabled.',
      initial_state=self.params.get('AolShowAlerts', return_default=True),
      callback=lambda value: self.params.put_bool('AolShowAlerts', value, block=True))
    self.nudgeless = toggle_item('Nudgeless Lane Changes',
      'With cruise engaged, signal once to request one lane change without a steering nudge. ' +
      'Requires detected GM blind spot monitoring. Check the adjacent lane before signaling. ' +
      'If blocked, cancel the signal and try again when clear.',
      initial_state=self.params.get('NudgelessLaneChange', return_default=True),
      callback=lambda value: self.params.put_bool('NudgelessLaneChange', value, block=True))
    self.aol_nudgeless = IndentedToggle('Also in AOL Mode', description=
      'Extend Nudgeless Lane Changes to AOL steering while cruise is off. ' +
      'Requires Always on Steering and Nudgeless Lane Changes. When off, AOL does not initiate lane changes.',
      action_item=ToggleAction(initial_state=self.params.get('AolNudgelessLaneChange', return_default=True),
        callback=lambda value: self.params.put_bool('AolNudgelessLaneChange', value, block=True)))
    self.items = [self.normal, self.hybrid, self.edge_only,
                  self.enable, self.braking, self.speed, self.show_alerts, self.nudgeless, self.aol_nudgeless]
    self.scroller = self._child(Scroller(self.items, spacing=0, line_separator=True))
    self._update_state()

  def _centering_option(self, key: str, title: str, description: str) -> IndentedToggle:
    def save(value: bool):
      if self.params.get('LanePolicyEnabled', return_default=True):
        self.params.put_bool(key, value, block=True)

    return IndentedToggle(title, description=description,
      action_item=ToggleAction(initial_state=self.params.get(key, return_default=True), callback=save))

  def _update_state(self):
    centering = bool(self.params.get('LanePolicyEnabled', return_default=True))
    self.normal.action_item.set_state(centering)
    for key, option in (('HybridCentering', self.hybrid), ('EdgeOnlyCentering', self.edge_only)):
      option.action_item.set_state(bool(self.params.get(key, return_default=True)))
      option.action_item.set_enabled(centering)

    enabled = bool(self.params.get('AlwaysOnLateral', return_default=True))
    self.enable.action_item.set_state(enabled)
    self.braking.action_item.set_state(self.params.get_bool('AolSteerWhenBraking'))
    self.braking.action_item.set_enabled(enabled)
    self.speed.action_item.set_enabled(enabled)
    self.show_alerts.action_item.set_state(bool(self.params.get('AolShowAlerts', return_default=True)))
    self.show_alerts.action_item.set_enabled(enabled)
    nudgeless = bool(self.params.get('NudgelessLaneChange', return_default=True))
    self.nudgeless.action_item.set_state(nudgeless)
    self.aol_nudgeless.action_item.set_state(bool(self.params.get('AolNudgelessLaneChange', return_default=True)))
    self.aol_nudgeless.action_item.set_enabled(enabled and nudgeless)

  def _render(self, rect):
    self.scroller.render(rect)
