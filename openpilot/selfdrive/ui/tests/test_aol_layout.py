import pytest
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.common.params import Params, ParamKeyFlag
from openpilot.selfdrive.car.aol_settings import AOLSettings
from openpilot.selfdrive.ui.layouts.settings import aol as ui
from openpilot.selfdrive.ui.onroad.aol_button import AOLButtonState, button_colors
from openpilot.system.ui.widgets import list_view


def test_lane_centering_defaults_dependencies_and_hud_sync(monkeypatch, tmp_path):
  params = Params(str(tmp_path/'params'))
  monkeypatch.setattr(ui, 'Params', lambda: params)
  monkeypatch.setattr(ui.ui_state, 'params', params)
  monkeypatch.setattr(ui.ui_state, 'lane_policy_enabled', True)
  monkeypatch.setattr(list_view.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(list_view, 'measure_text_cached', lambda font, text, size: rl.Vector2(len(text)*20, 40))
  layout = ui.LaneCenteringLayout()
  normal, hybrid, edge = (item.action_item for item in (layout.normal, layout.hybrid, layout.edge_only))
  assert normal.get_state() and hybrid.get_state() and not edge.get_state()
  assert hybrid.enabled and edge.enabled
  for child in (layout.hybrid, layout.edge_only):
    child.set_position(100, 200)
    child.set_parent_rect(rl.Rectangle(100, 0, 1000, 800))
    assert child.rect.x == 100 + ui.IndentedToggle.INDENT
    assert child.rect.width == 1000 - ui.IndentedToggle.INDENT

  hybrid.toggle._callback(False)
  edge.toggle._callback(True)
  layout._update_state()
  assert not hybrid.get_state() and edge.get_state()
  normal.toggle._callback(False)
  layout._update_state()
  assert not ui.ui_state.lane_policy_enabled
  assert not normal.get_state() and not hybrid.enabled and not edge.enabled
  assert layout.enable.action_item.enabled and layout.nudgeless.action_item.enabled
  hybrid.toggle._callback(True)
  edge.toggle._callback(False)
  for flag in (ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START):
    params.clear_all(flag)
    saved = Params(str(tmp_path/'params'))
    assert saved.get('LanePolicyEnabled') is False
    assert saved.get('HybridCentering') is False
    assert saved.get('EdgeOnlyCentering') is True

  # A long press on the following-distance button changes the same master preference.
  ui.ui_state.set_lane_policy_enabled(True)
  layout._update_state()
  assert normal.get_state() and hybrid.enabled and edge.enabled
  assert not hybrid.get_state() and edge.get_state()


def test_aol_page_preferences_units_and_persistence(monkeypatch, tmp_path):
  params = Params(str(tmp_path/'params'))
  params.put_bool('AlwaysOnLateral', True, block=True)
  monkeypatch.setattr(ui, 'Params', lambda: params)
  monkeypatch.setattr(ui.ui_state, 'set_always_on_lateral', lambda value: params.put_bool('AlwaysOnLateral', value, block=True))
  monkeypatch.setattr(list_view.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(list_view, 'measure_text_cached', lambda font, text, size: rl.Vector2(len(text)*20, 40))
  layout = ui.LaneCenteringLayout()
  assert [item.title for item in layout.items] == [
    'Normal centering', 'Hybrid centering', 'Edge-only centering', 'Always on Steering', 'Steer when braking',
    'Steer above', 'Show AOL Alerts', 'Nudgeless Lane Changes', 'Also in AOL Mode']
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
  for flag in (ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START):
    params.clear_all(flag)
    assert params.get('AlwaysOnLateral') is True
  assert AOLSettings.read(params).steer_when_braking
  layout.enable.action_item.toggle._callback(False)
  layout._update_state()
  assert not layout.braking.action_item.enabled and not speed.enabled


def test_aol_alert_preference_defaults_and_persists(monkeypatch, tmp_path):
  params = Params(str(tmp_path/'params'))
  params.put_bool('AlwaysOnLateral', True, block=True)
  monkeypatch.setattr(ui, 'Params', lambda: params)
  monkeypatch.setattr(list_view.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(list_view, 'measure_text_cached', lambda font, text, size: rl.Vector2(len(text)*20, 40))
  layout = ui.LaneCenteringLayout()
  assert not layout.show_alerts.action_item.get_state()
  assert not AOLSettings.read(params).show_alerts
  assert layout.show_alerts.action_item.enabled
  layout.show_alerts.action_item.toggle._callback(True)
  for flag in (ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START):
    params.clear_all(flag)
    assert AOLSettings.read(Params(str(tmp_path/'params'))).show_alerts
  params.put_bool('AlwaysOnLateral', False, block=True)
  layout._update_state()
  assert not layout.show_alerts.action_item.enabled
  assert layout.show_alerts.action_item.get_state()
  params.put_bool('AlwaysOnLateral', True, block=True)
  layout._update_state()
  assert layout.show_alerts.action_item.enabled
  layout.show_alerts.action_item.toggle._callback(False)
  layout._update_state()
  assert not layout.show_alerts.action_item.get_state()
  assert not AOLSettings.read(params).show_alerts


def test_nudgeless_settings_defaults_dependencies_and_persistence(monkeypatch, tmp_path):
  params = Params(str(tmp_path/'params'))
  monkeypatch.setattr(ui, 'Params', lambda: params)
  monkeypatch.setattr(list_view.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(list_view, 'measure_text_cached', lambda font, text, size: rl.Vector2(len(text)*20, 40))
  layout = ui.LaneCenteringLayout()
  assert not layout.nudgeless.action_item.get_state()
  assert not layout.aol_nudgeless.action_item.get_state()
  assert not layout.aol_nudgeless.action_item.enabled
  layout.nudgeless.action_item.toggle._callback(True)
  layout._update_state()
  assert not layout.aol_nudgeless.action_item.enabled
  params.put_bool('AlwaysOnLateral', True, block=True)
  layout._update_state()
  assert layout.aol_nudgeless.action_item.enabled
  layout.aol_nudgeless.set_position(100, 200)
  layout.aol_nudgeless.set_parent_rect(rl.Rectangle(100, 0, 1000, 800))
  assert layout.aol_nudgeless.rect.x == 100 + ui.IndentedToggle.INDENT
  assert layout.aol_nudgeless.rect.width == 1000 - ui.IndentedToggle.INDENT

  layout.aol_nudgeless.action_item.toggle._callback(True)
  for aol_enabled, nudgeless_enabled in ((False, False), (False, True), (True, False), (True, True)):
    params.put_bool('AlwaysOnLateral', aol_enabled, block=True)
    layout.nudgeless.action_item.toggle._callback(nudgeless_enabled)
    layout._update_state()
    assert layout.nudgeless.action_item.enabled  # Cruise setting is independent of AOL.
    assert layout.nudgeless.action_item.get_state() == nudgeless_enabled
    assert layout.aol_nudgeless.action_item.enabled == (aol_enabled and nudgeless_enabled)
    assert layout.aol_nudgeless.action_item.get_state()  # Disabling a parent preserves the choice.

  for flag in (ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START):
    params.clear_all(flag)
    saved = Params(str(tmp_path/'params'))
    assert saved.get_bool('NudgelessLaneChange')
    assert saved.get_bool('AolNudgelessLaneChange')

  layout.aol_nudgeless.action_item.toggle._callback(False)
  layout._update_state()
  assert not layout.aol_nudgeless.action_item.get_state()
  assert not params.get_bool('AolNudgelessLaneChange')


def test_rearming_hands_flash_only_for_fresh_recovery():
  state = AOLButtonState(lateral_requested=True, lateral_rearming=True, lateral_suspended=True, fresh=True)
  bright = button_colors(state, now=0.)[1]
  dim = button_colors(state, now=.25)[1]
  assert (bright.r, bright.g, bright.b) == (255, 152, 0)
  assert bright.a > dim.a
  stale = AOLButtonState(lateral_requested=True, lateral_rearming=True, fresh=False)
  assert button_colors(stale, now=0.)[1].a == button_colors(stale, now=.25)[1].a


def test_mici_driving_settings_construct_and_sync_single_aol_toggle(monkeypatch, tmp_path):
  from openpilot.selfdrive.ui.mici.layouts.settings import driving
  from openpilot.selfdrive.ui.mici.widgets import button

  params = Params(str(tmp_path / 'params'))
  monkeypatch.setattr(button, 'Params', lambda: params)
  monkeypatch.setattr(driving.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(driving.gui_app, 'texture', lambda *args: rl.Texture())
  monkeypatch.setattr(driving.ui_state, 'params', params)
  monkeypatch.setattr(driving.ui_state, 'update_params', lambda: None)
  monkeypatch.setattr(driving.ui_state, 'add_engaged_transition_callback', lambda callback: None)
  monkeypatch.setattr(driving.ui_state, 'set_always_on_lateral', lambda value: params.put_bool('AlwaysOnLateral', value, block=True))
  layout = driving.DrivingLayoutMici()
  aol_controls = [item for key, item in layout._refresh_toggles if key == 'AlwaysOnLateral']
  assert len(aol_controls) == 1
  toggle = aol_controls[0]
  assert toggle.text == 'always on steering'
  layout._update_toggles()
  assert toggle._checked == bool(params.get("AlwaysOnLateral", return_default=True))

  toggle._toggle_callback(False)
  layout._update_toggles()
  assert not params.get_bool('AlwaysOnLateral')
  assert not toggle._checked
  params.put_bool('AlwaysOnLateral', True, block=True)
  layout._update_toggles()
  assert toggle._checked  # reflect changes made through the steering-wheel icon
