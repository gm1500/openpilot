import pytest
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.common.params import Params, ParamKeyFlag
from openpilot.selfdrive.car.aol_settings import AOLSettings
from openpilot.selfdrive.ui.layouts.settings import aol as ui
from openpilot.selfdrive.ui.onroad.e2e_button import E2EButtonState, button_colors
from openpilot.system.ui.widgets import list_view


def test_aol_page_preferences_units_and_lane_persistence(monkeypatch, tmp_path):
  params = Params(str(tmp_path/'params'))
  monkeypatch.setattr(ui, 'Params', lambda: params)
  monkeypatch.setattr(ui.ui_state, 'set_always_on_lateral', lambda value: params.put_bool('AlwaysOnLateral', value, block=True))
  monkeypatch.setattr(list_view.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(list_view, 'measure_text_cached', lambda font, text, size: rl.Vector2(len(text)*20, 40))
  layout = ui.AOLLayout()
  assert [item.title for item in layout.items] == ['Always on Steering', 'Steer when braking', 'Steer above']
  assert not AOLSettings.read(params).steer_when_braking
  layout.braking.action_item.toggle._callback(True)
  assert AOLSettings.read(Params(str(tmp_path/'params'))).steer_when_braking
  params.put_bool('IsMetric', True, block=True)
  speed = layout.speed.action_item
  speed.select_button(2)
  assert AOLSettings.read(params).min_speed_kph == 15.
  assert speed.value_label() == '15 km/h'
  params.put_bool('IsMetric', False, block=True)
  assert speed.value_label() == '9 mph'
  assert AOLSettings.read(params).min_speed_kph == 15.  # no unit-switch drift
  speed.select_button(2)
  assert AOLSettings.read(params).min_speed_kph == pytest.approx(14 * CV.MPH_TO_KPH)
  assert speed.value_label() == '14 mph'
  params.put_bool('LanePolicyEnabled', False, block=True)
  for flag in (ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START):
    params.clear_all(flag)
    assert params.get('LanePolicyEnabled') is False
  assert AOLSettings.read(params).steer_when_braking
  layout.enable.action_item.toggle._callback(False)
  layout._update_state()
  assert not layout.braking.action_item.enabled and not speed.enabled


def test_rearming_hands_flash_only_for_fresh_recovery():
  state = E2EButtonState(lateral_requested=True, lateral_rearming=True, lateral_suspended=True, fresh=True)
  bright = button_colors(state, now=0.)[1]
  dim = button_colors(state, now=.25)[1]
  assert (bright.r, bright.g, bright.b) == (255, 152, 0)
  assert bright.a > dim.a
  stale = E2EButtonState(lateral_requested=True, lateral_rearming=True, fresh=False)
  assert button_colors(stale, now=0.)[1].a == button_colors(stale, now=.25)[1].a
