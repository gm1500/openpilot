"""Always-on steering preferences."""
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.car.aol_settings import AOLSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import ListItem, MultipleButtonAction, toggle_item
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


class AOLLayout(Widget):
  def __init__(self):
    super().__init__()
    self.params = Params()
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
    self.items = [self.enable, self.braking, self.speed]
    self.scroller = self._child(Scroller(self.items, spacing=0, line_separator=True))

  def _update_state(self):
    enabled = bool(self.params.get('AlwaysOnLateral', return_default=True))
    self.enable.action_item.set_state(enabled)
    self.braking.action_item.set_state(self.params.get_bool('AolSteerWhenBraking'))
    self.braking.action_item.set_enabled(enabled)
    self.speed.action_item.set_enabled(enabled)

  def _render(self, rect):
    self.scroller.render(rect)
