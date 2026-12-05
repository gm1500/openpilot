import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import raylib_nb as rl

from openpilot.common import params as params_module
from openpilot.common.params import Params, ParamKeyFlag
from openpilot.selfdrive.ui.mici.layouts.settings.network import network_layout as mici
from openpilot.selfdrive.ui.mici.widgets import button
from openpilot.system.ui.lib.application import MouseEvent, MousePos, gui_app
from openpilot.system.ui.lib.wifi_manager import MeteredType
from openpilot.system.ui import widgets
from openpilot.system.ui.widgets import network as tici


@pytest.fixture
def settings(monkeypatch, tmp_path):
  params = Params(str(tmp_path / 'params'))
  monkeypatch.setattr(params_module, 'Params', lambda: params)
  monkeypatch.setattr(button, 'Params', lambda: params)
  monkeypatch.setattr(mici.ui_state, 'params', params)
  monkeypatch.setattr(mici.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr(mici.gui_app, 'texture', lambda *args: rl.Texture())
  wifi = Mock(ipv4_address='192.168.1.2', current_network_metered=MeteredType.UNKNOWN,
              tethering_password='password123')
  wifi.is_tethering_active.return_value = False
  monkeypatch.setattr(mici, 'WifiManager', lambda **kwargs: wifi)
  monkeypatch.setattr(mici, 'CellularManager', Mock)
  return NS(params=params, wifi=wifi)


@pytest.fixture
def frames(settings, monkeypatch):
  rl.init_window(2160, 1080, 'Automatic tethering touch regression')
  monkeypatch.setattr(gui_app, 'font', lambda *args: rl.get_font_default())
  monkeypatch.setattr(widgets, 'device', NS(awake=True))
  monkeypatch.setattr(gui_app, '_mouse_events', [])
  monkeypatch.setattr(gui_app, '_last_mouse_event', gui_app.last_mouse_event)

  def render(layout, *events):
    gui_app._mouse_events = list(events)
    if events:
      gui_app._last_mouse_event = events[-1]
    rl.begin_drawing()
    layout.render(rl.Rectangle(0, 0, 2160, 1080))
    rl.end_drawing()

  def tap(layout, control):
    rect = control.rect
    pos = MousePos(rect.x + rect.width / 2, rect.y + rect.height / 2)
    render(layout, MouseEvent(pos, 0, True, False, True, time.monotonic()))
    render(layout, MouseEvent(pos, 0, False, True, False, time.monotonic()))
    # State refresh and delayed ListItem callbacks run on the following frame.
    render(layout)
    render(layout)

  yield NS(render=render, tap=tap)
  rl.close_window()


def test_tici_auto_tethering_persists_refreshes_and_keeps_manual_control(settings, frames):
  layout = tici.AdvancedNetworkSettings(settings.wifi)
  items = layout._scroller._items
  assert [item.title for item in items[:3]] == ['Enable Tethering', 'Automatic Tethering', 'Tethering Password']
  auto = layout._auto_tethering_action
  assert not auto.get_state()
  layout._params = Mock(wraps=settings.params)
  frames.render(layout)
  for checked in (True, False, True):
    layout._params.reset_mock()
    frames.tap(layout, auto.toggle)
    assert auto.get_state() is checked
    assert settings.params.get_bool('AutoTethering') is checked
    layout._params.put_bool.assert_called_once_with('AutoTethering', checked, block=True)
  settings.wifi.set_tethering_active.assert_not_called()

  for flag in (ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START):
    settings.params.clear_all(flag)
    assert settings.params.get_bool('AutoTethering')
  assert tici.AdvancedNetworkSettings(settings.wifi)._auto_tethering_action.get_state()

  layout._tethering_action.set_state(True)
  items[0].callback()
  settings.wifi.set_tethering_active.assert_called_once_with(True)
  assert settings.params.get_bool('AutoTethering')
  settings.wifi.is_tethering_active.return_value = True
  layout._on_network_updated([])
  assert layout._tethering_action.get_state()

  settings.params.put_bool('AutoTethering', False, block=True)
  frames.render(layout)
  assert not auto.get_state()
  assert layout._tethering_action.get_state()


def test_mici_auto_tethering_persists_refreshes_and_keeps_manual_control(settings, frames):
  layout = mici.NetworkLayoutMici()
  items = layout._scroller.items
  manual_index = items.index(layout._tethering_toggle_btn)
  assert items[manual_index + 1] is layout._auto_tethering_btn
  assert items[manual_index + 2] is layout._tethering_password_btn
  auto = layout._auto_tethering_btn
  assert auto.text == 'automatic tethering'
  assert not auto._checked
  # Bring the control into view while retaining the real parent refresh and
  # scroller/widget touch handling.
  layout._scroller._items = [auto]
  auto.params = Mock(wraps=settings.params)
  frames.render(layout)
  for checked in (True, False, True):
    auto.params.reset_mock()
    frames.tap(layout, auto)
    assert auto._checked is checked
    assert settings.params.get_bool('AutoTethering') is checked
    auto.params.put_bool.assert_called_once_with('AutoTethering', checked, block=True)
  settings.wifi.set_tethering_active.assert_not_called()
  assert mici.NetworkLayoutMici()._auto_tethering_btn._checked

  layout._tethering_toggle_btn._toggle_callback(True)
  settings.wifi.set_tethering_active.assert_called_once_with(True)
  assert settings.params.get_bool('AutoTethering')
  settings.wifi.is_tethering_active.return_value = True
  layout._on_network_updated([])
  assert layout._tethering_toggle_btn._checked

  settings.params.put_bool('AutoTethering', False, block=True)
  frames.render(layout)
  assert not auto._checked
  assert layout._tethering_toggle_btn._checked
