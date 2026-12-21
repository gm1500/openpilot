from types import SimpleNamespace as NS
from unittest.mock import Mock

import raylib_nb as rl
import pytest

from openpilot.selfdrive.ui.onroad import speed_limit as ui


def test_candidate_display_has_no_independent_warning_and_pulse_tracks_controller(monkeypatch):
  state = NS(map_cruise_state='active', map_cruise_enabled=True, map_cruise_supported=True, map_cruise_pulsing=False,
             engaged=True, speed_limit=80/3.6, speed_limit_is_advisory=False,
             speed_limit_preview=100/3.6, speed_limit_preview_advisory=False, is_metric=True,
             sm={'mapSpeedLimit': NS(positionEstimated=False, zoneType='none')})
  monkeypatch.setattr(ui, 'ui_state', state)
  draw = Mock()
  monkeypatch.setattr(ui, 'draw_speed_limit', draw)
  now = [100.]
  monkeypatch.setattr(ui.rl, 'get_time', lambda: now[0])
  button = ui.SpeedLimitButton()
  rect = rl.Rectangle(0, 0, 180, 204)
  button._render(rect)
  assert draw.call_args.args[1] == 100/3.6
  assert draw.call_args.args[6] is None  # preview alone never starts a warning
  now[0] = 103.
  button._render(rect)
  assert draw.call_args.args[6] is None
  state.map_cruise_pulsing = True
  button._render(rect)
  assert draw.call_args.args[6] == 0.  # controller adjustment is shown immediately
  now[0] += .25
  button._render(rect)
  assert draw.call_args.args[6] == .25
  state.speed_limit_preview = 60/3.6
  now[0] = 104.
  button._render(rect)
  assert draw.call_args.args[1] == 60/3.6
  assert draw.call_args.args[6] == 0.
  # Cancellation takes effect immediately even for a newly displayed limit.
  state.map_cruise_pulsing = False
  now[0] += .1
  button._render(rect)
  assert draw.call_args.args[6] is None
  state.speed_limit_preview = 50/3.6
  button._render(rect)
  assert draw.call_args.args[1] == 50/3.6
  assert draw.call_args.args[6] is None


@pytest.mark.parametrize('engaged', [False, True])
@pytest.mark.parametrize('advisory', [False, True])
def test_recovered_limit_is_visible_while_controller_waits_to_apply_set(monkeypatch, engaged, advisory):
  state = NS(map_cruise_state='active' if engaged else 'armed', map_cruise_enabled=True, map_cruise_supported=True,
             map_cruise_pulsing=False, engaged=engaged, speed_limit=50/3.6,
             speed_limit_is_advisory=advisory, speed_limit_preview=None, speed_limit_preview_advisory=False,
             is_metric=True, sm={'mapSpeedLimit': NS(positionEstimated=False, zoneType='none')})
  monkeypatch.setattr(ui, 'ui_state', state)
  draw = Mock()
  monkeypatch.setattr(ui, 'draw_speed_limit', draw)
  monkeypatch.setattr(ui.rl, 'get_time', lambda: 100.)
  button = ui.SpeedLimitButton()
  rect = rl.Rectangle(0, 0, 180, 204)
  button._render(rect)
  assert draw.call_args.args[1] == 50/3.6
  assert draw.call_args.args[5] == state.map_cruise_state
  assert draw.call_args.args[6] is None
  assert draw.call_args.kwargs['advisory'] is advisory

  # Applying the recovered SET starts normal feedback without changing the displayed limit.
  state.engaged, state.map_cruise_state = True, 'active'
  state.map_cruise_pulsing = True
  button._render(rect)
  assert draw.call_args.args[1] == 50/3.6
  assert draw.call_args.args[6] == 0.


@pytest.mark.parametrize('enabled,supported,preview,expected_state', [
  (True, True, None, 'waiting'),
  (True, True, 60/3.6, 'waiting'),
  (False, True, None, 'off'),
  (True, False, None, 'unsupported'),
])
def test_recovery_display_preserves_missing_preview_and_disabled_states(monkeypatch, enabled, supported, preview,
                                                                      expected_state):
  state = NS(map_cruise_state='waiting', map_cruise_enabled=enabled, map_cruise_supported=supported,
             map_cruise_pulsing=False, engaged=False, speed_limit=None,
             speed_limit_is_advisory=False, speed_limit_preview=preview, speed_limit_preview_advisory=True,
             is_metric=True, sm={'mapSpeedLimit': NS(positionEstimated=False, zoneType='none')})
  monkeypatch.setattr(ui, 'ui_state', state)
  draw = Mock()
  monkeypatch.setattr(ui, 'draw_speed_limit', draw)
  monkeypatch.setattr(ui.rl, 'get_time', lambda: 100.)
  ui.SpeedLimitButton()._render(rl.Rectangle(0, 0, 180, 204))
  assert draw.call_args.args[1] == preview
  assert draw.call_args.args[5] == expected_state
  assert draw.call_args.args[6] is None
  assert draw.call_args.kwargs['advisory'] is (preview is not None)


@pytest.mark.parametrize('enabled,supported,expected_state', [(False, True, 'off'), (True, False, 'unsupported')])
@pytest.mark.parametrize('current', [None, 80/3.6])
def test_switching_off_slc_drops_cached_preview_immediately(monkeypatch, enabled, supported, expected_state, current):
  state = NS(map_cruise_state='active', map_cruise_enabled=True, map_cruise_supported=True, map_cruise_pulsing=True,
             speed_limit=current, speed_limit_is_advisory=False, speed_limit_preview=60/3.6, speed_limit_preview_advisory=True,
             is_metric=True, sm={'mapSpeedLimit': NS(positionEstimated=False, zoneType='construction')})
  monkeypatch.setattr(ui, 'ui_state', state)
  draw = Mock()
  monkeypatch.setattr(ui, 'draw_speed_limit', draw)
  monkeypatch.setattr(ui.rl, 'get_time', lambda: 100.)
  button = ui.SpeedLimitButton()
  rect = rl.Rectangle(0, 0, 180, 204)
  button._render(rect)
  assert draw.call_args.args[1] == 60/3.6
  assert draw.call_args.args[6] == 0.
  # The previous controller packet may still be fresh after a local toggle.
  state.map_cruise_enabled, state.map_cruise_supported = enabled, supported
  button._render(rect)
  assert draw.call_args.args[1] == current
  assert draw.call_args.args[5:7] == (expected_state, None)
  assert draw.call_args.kwargs == {'advisory': False, 'zone_type': 'construction'}


@pytest.mark.parametrize('state,label', [('waiting', 'MAP WAIT'), ('fallback', 'MENU MAX')])
def test_missing_limit_keeps_actual_set_separate_from_the_sign(monkeypatch, state, label):
  texts = []
  monkeypatch.setattr(ui.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(ui.gui_app, 'texture', lambda *args: NS(width=100, height=100))
  monkeypatch.setattr(ui, 'measure_text_cached', lambda *args: rl.Vector2(100, 30))
  for name in ('draw_rectangle_rounded', 'draw_rectangle_rounded_lines_ex', 'draw_texture_ex', 'draw_rectangle_rec'):
    monkeypatch.setattr(ui.rl, name, lambda *args: None)
  monkeypatch.setattr(ui.rl, 'draw_text_ex', lambda font, value, *args: texts.append(value))
  ui.draw_speed_limit(rl.Rectangle(0, 0, 180, 204), None, 105, True, rl.WHITE, state=state)
  assert texts == ['MAXIMUM', '–', 'km/h', '105', label]


@pytest.mark.parametrize('state,expected', [('paused', 'paused'), ('active', 'estimated')])
def test_advertised_limit_and_set_stay_visible_through_entry(monkeypatch, state, expected):
  data = NS(map_cruise_state=state, map_cruise_enabled=True, map_cruise_supported=True, map_cruise_pulsing=False,
            speed_limit=None, speed_limit_is_advisory=False, speed_limit_preview=70/3.6, speed_limit_preview_advisory=True,
            is_metric=True, sm={'mapSpeedLimit': NS(positionEstimated=True, zoneType='none')})
  monkeypatch.setattr(ui, 'ui_state', data)
  draw = Mock()
  monkeypatch.setattr(ui, 'draw_speed_limit', draw)
  monkeypatch.setattr(ui.rl, 'get_time', lambda: 100.)
  button = ui.SpeedLimitButton()
  button.set_speed = 90 if state == 'paused' else 70
  for entering in (False, True):
    if entering:
      data.speed_limit, data.speed_limit_preview = data.speed_limit_preview, None
    button._render(rl.Rectangle(0, 0, 180, 204))
    assert draw.call_args.args[1:3] == (70/3.6, button.set_speed)
    assert draw.call_args.args[5:7] == (expected, None)
    assert draw.call_args.kwargs['advisory'] is not entering
