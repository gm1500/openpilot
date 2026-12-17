from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad import hud_renderer as hud_module


@pytest.fixture
def hud(monkeypatch):
  now = [100.]
  sm = {
    'selfdriveState': NS(personality='standard', enabled=False),
    'carState': NS(vCruiseCluster=100., vEgoCluster=15., vEgo=14.),
  }
  ui = NS(sm=sm, received_since_started=lambda service: True, is_metric=True, lane_policy_enabled=True,
          status=hud_module.UIStatus.DISENGAGED)
  monkeypatch.setattr(hud_module, 'ui_state', ui)
  monkeypatch.setattr(hud_module.rl, 'get_time', lambda: now[0])
  monkeypatch.setattr(hud_module.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(hud_module.gui_app, 'texture', lambda *args: rl.Texture())
  monkeypatch.setattr(hud_module, 'glow_highlight_texture', lambda *args: rl.Texture())
  draw_text = Mock()
  monkeypatch.setattr(hud_module, '_draw_text', draw_text)
  renderer = hud_module.HudRenderer()
  renderer._speed_limit_button.render = Mock()

  def frame(t, *, allowed=True):
    now[0] = t
    renderer.set_can_draw_top_icons(allowed)
    renderer._update_state()
    renderer._draw_set_speed(rl.Rectangle(0, 0, 800, 600))

  return NS(renderer=renderer, sm=sm, ui=ui, frame=frame, draw_text=draw_text)


@pytest.mark.parametrize('engaged', [False, True])
def test_personality_popup_restores_persistent_sign_and_keeps_controls(hud, engaged):
  hud.sm['selfdriveState'].enabled = engaged
  hud.frame(100.)
  assert hud.renderer._speed_limit_button.show_sign
  assert hud.renderer._speed_limit_button.set_speed == 100.
  assert hud.renderer.speed == 54.  # retain the published cluster/ECM HUD speed
  hud.draw_text.assert_not_called()

  hud.sm['selfdriveState'].personality = 'relaxed'
  hud.frame(101.)
  hud.frame(101.05)
  assert not hud.renderer._speed_limit_button.show_sign
  assert hud.renderer._aol_button.is_visible
  assert hud.renderer._gap_lane_button.is_visible
  assert hud.renderer.drawing_top_icons()
  assert [call.args[1] for call in hud.draw_text.call_args_list[-2:]] == ['relaxed', 'driving personality']

  for _ in range(50):
    hud.frame(104.)
  assert hud.renderer._speed_limit_button.show_sign
  assert hud.renderer._speed_limit_button.set_speed == 100.
  assert hud.renderer._aol_button.is_visible


def test_set_speed_change_replaces_popup_and_alerts_hide_aol_control(hud):
  hud.sm['selfdriveState'].enabled = True
  hud.frame(100.)
  hud.sm['selfdriveState'].personality = 'aggressive'
  hud.frame(101.)
  hud.frame(101.05)
  assert not hud.renderer._speed_limit_button.show_sign

  hud.sm['carState'].vCruiseCluster = 90.
  for _ in range(50):
    hud.frame(101.1)
  assert hud.renderer._speed_limit_button.show_sign
  assert hud.renderer._speed_limit_button.set_speed == 90.

  hud.frame(101.2, allowed=False)
  assert not hud.renderer._speed_limit_button.show_sign
  assert not hud.renderer._aol_button.is_visible
  hud.frame(101.3)
  assert hud.renderer._speed_limit_button.show_sign
  assert hud.renderer._aol_button.is_visible


def test_mici_gap_taps_follow_the_native_indicator_inside_the_side_panel(hud, monkeypatch):
  renderer = hud.renderer
  monkeypatch.setattr(renderer, '_draw_steering_wheel', Mock())
  target = renderer._gap_lane_button
  monkeypatch.setattr(target, '_update_state', Mock())
  monkeypatch.setattr(target, '_process_mouse_events', Mock())
  lines = Mock()
  monkeypatch.setattr(rl, 'draw_line_ex', lines)
  side = rl.Rectangle(0, 0, 72, 240)
  renderer.render_steering_wheel(side, show_gap=True)
  assert target.is_visible
  assert lines.call_count == 2
  assert all(c.args[-1] is hud_module.LANE_GREEN for c in lines.call_args_list)
  hud.ui.lane_policy_enabled = False
  renderer.render_steering_wheel(side, show_gap=True)
  assert lines.call_args.args[-1] is hud_module.ICON_GREY
  assert target.rect.x == side.x and target.rect.width == side.width
  assert target.rect.y <= 96 and 155 < target.rect.y + target.rect.height < 180
  renderer.render_steering_wheel(side, show_gap=False)
  assert not target.is_visible
  renderer.set_can_draw_top_icons(False)
  renderer.render_steering_wheel(side, show_gap=True)
  assert not target.is_visible
