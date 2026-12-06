from types import SimpleNamespace as NS
from unittest.mock import Mock

import raylib_nb as rl

from openpilot.common.params import ParamKeyFlag, Params
from openpilot.selfdrive.ui.onroad import hud_renderer as hud
from openpilot.system.ui.lib.application import MouseEvent, MousePos


def test_tap_current_speed_and_restore_across_drives(monkeypatch, tmp_path):
  state = NS(params=Params(str(tmp_path)), is_metric=True, sm={"carState": NS(vEgo=30., vEgoCluster=30., vCruiseCluster=255.)},
             received_since_started=lambda _: True)
  monkeypatch.setattr(hud, "ui_state", state)
  monkeypatch.setattr(hud.gui_app, "font", lambda _: rl.Font())
  monkeypatch.setattr(hud.gui_app, "_mouse_events", [])
  monkeypatch.setattr(hud.rl, "get_time", lambda: 100.)
  monkeypatch.setattr(hud, "measure_text_cached", lambda *_: rl.Vector2(100, 30))
  monkeypatch.setattr(hud.rl, "draw_rectangle_gradient_v", Mock())
  outline = Mock()
  text = Mock()
  monkeypatch.setattr(hud.rl, "draw_rectangle_rounded_lines_ex", outline)
  monkeypatch.setattr(hud.rl, "draw_text_ex", text)
  rect = rl.Rectangle(230, 30, 1450, 1020)  # sidebar visible

  def new_hud():
    renderer = hud.HudRenderer()
    for child in (renderer._speed_limit_button, renderer._gap_lane_button, renderer._e2e_button):
      monkeypatch.setattr(child, "render", Mock())
    return renderer

  def frame(renderer, *events):
    hud.gui_app._mouse_events[:] = events
    text.reset_mock()
    outline.reset_mock()
    renderer.render(rect)
    assert outline.call_count == 1
    return [call.args[1] for call in text.call_args_list]

  def tap(pos):
    return [MouseEvent(pos, 0, True, False, True, 100.), MouseEvent(pos, 0, False, True, False, 100.1)]

  renderer = new_hud()
  assert frame(renderer) == ["108", "km/h"]
  box = outline.call_args.args[0]
  inside = MousePos(box.x + box.width / 2, box.y + box.height / 2)
  outside = MousePos(box.x - 15, inside.y)
  assert inside.x == rect.x + rect.width / 2
  frame(renderer, tap(inside)[0], tap(outside)[1])
  assert not state.params.get_bool("HudSpeedHidden")
  frame(renderer, *tap(inside))
  assert renderer.user_interacting()  # consume a fast tap before the camera can open the sidebar
  assert frame(renderer) == []
  assert state.params.get_bool("HudSpeedHidden")

  for flag in (ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START,
               ParamKeyFlag.CLEAR_ON_IGNITION_ON, ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION):
    state.params.clear_all(flag)
  state.params = Params(str(tmp_path))
  state.is_metric = False
  renderer = new_hud()
  assert frame(renderer) == []
  frame(renderer, *tap(inside))
  assert frame(renderer) == ["67", "mph"]
  assert not state.params.get_bool("HudSpeedHidden")
