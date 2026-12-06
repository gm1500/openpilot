import time
import queue
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import raylib_nb as rl
from jeepney import DBusAddress
from jeepney.low_level import HeaderFields, MessageType

from openpilot.common import params as params_module
from openpilot.common.params import Params, ParamKeyFlag
from openpilot.selfdrive.ui.mici.layouts.settings.network import network_layout as mici
from openpilot.selfdrive.ui.mici.widgets import button
from openpilot.system.ui.lib.application import MouseEvent, MousePos, gui_app
from openpilot.system.ui.lib.auto_tethering import TetheringState
from openpilot.system.ui.lib.networkmanager import NM, NM_IFACE, NM_PATH, NMDeviceState, NMDeviceStateReason
from openpilot.system.ui.lib.wifi_manager import ConnectStatus, MeteredType, WifiManager, WifiState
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

  frames.tap(layout, layout._tethering_action.toggle)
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


@pytest.fixture
def wifi_manager():
  # Keep real manager request/callback/state handling; only replace external D-Bus.
  wifi = WifiManager.__new__(WifiManager)
  wifi._exit = True  # No background threads or sockets were created.
  wifi._wifi_device = '/device/wifi'
  wifi._nm = DBusAddress(NM_PATH, bus_name=NM, interface=NM_IFACE)
  wifi._tethering_ssid = 'weedle-test'
  wifi._connections = {'weedle-test': '/settings/hotspot'}
  wifi._wifi_state = WifiState()
  wifi._user_epoch = 0
  wifi._network_action_epoch = 0
  wifi._auto_params = None
  wifi._ipv4_forward = True
  wifi._ipv4_address = ''
  wifi._current_network_metered = MeteredType.UNKNOWN
  wifi._tethering_password = 'password123'
  wifi._requests = queue.Queue()
  wifi._callback_queue = []
  wifi._need_auth, wifi._activated, wifi._forgotten, wifi._networks_updated, wifi._disconnected = [], [], [], [], []
  wifi._state_changed = []
  reply = NS(header=NS(message_type=MessageType.method_return), body=('/active/hotspot',))
  wifi._router_main = Mock()
  wifi._router_main.send_and_get_reply.return_value = reply
  wifi._conn_monitor = Mock()
  wifi._conn_monitor.send_and_get_reply.return_value = reply
  wifi._get_active_wifi_connection = Mock(return_value=('/settings/hotspot', {}))
  wifi._get_connection_settings = Mock(return_value={'connection': {}})
  wifi._tethering_dbus_state = Mock(return_value=TetheringState(NMDeviceState.ACTIVATED, 3, '/active/hotspot', True))
  return wifi


@pytest.fixture(params=[True, False], ids=['tici', 'mici'])
def manual(settings, frames, monkeypatch, wifi_manager, request):
  wifi = wifi_manager
  if request.param:
    layout = tici.AdvancedNetworkSettings(wifi)
    control = layout._tethering_action.toggle
    action = layout._tethering_action
    password = layout._tethering_password_action
  else:
    monkeypatch.setattr(mici, 'WifiManager', lambda **kwargs: wifi)
    layout = mici.NetworkLayoutMici()
    control = layout._tethering_toggle_btn
    layout._scroller._items = [control]
    action = control
    password = layout._tethering_password_btn

  frames.render(layout)
  return NS(wifi=wifi, layout=layout, action=action, control=control, password=password)


def _render_network_state(manual, frames):
  manual.wifi.process_callbacks()  # Mici normally runs this from its nav-stack tick.
  frames.render(manual.layout)


def _manual_checked(manual):
  return manual.action.get_state() if isinstance(manual.action, tici.ToggleAction) else manual.action._checked


def test_manual_tethering_activation_reenables_control_without_scan(manual, frames):
  wifi = manual.wifi
  activated = Mock()
  wifi.add_callbacks(activated=activated)
  frames.tap(manual.layout, manual.control)
  assert not manual.action.enabled
  wifi._requests.get_nowait()()
  wifi._handle_state_change(NMDeviceState.PREPARE, NMDeviceState.DISCONNECTED, NMDeviceStateReason.NONE)
  wifi._enqueue_callbacks(wifi._networks_updated, [])
  _render_network_state(manual, frames)
  assert not manual.action.enabled  # A late scan must not unlock a connecting control.
  wifi._handle_state_change(NMDeviceState.ACTIVATED, NMDeviceState.IP_CONFIG, NMDeviceStateReason.NONE)
  assert wifi.wifi_state.status == ConnectStatus.CONNECTED
  assert wifi.is_tethering_active()
  assert not wifi._request_scan()  # NetworkManager does not scan while serving the hotspot.
  _render_network_state(manual, frames)
  activated.assert_called_once()
  assert manual.action.enabled
  assert _manual_checked(manual)


@pytest.mark.parametrize('failure', ['rejected', 'timeout', 'missing_profile'])
def test_manual_tethering_error_reenables_control(manual, frames, failure):
  wifi = manual.wifi
  wifi._get_active_wifi_connection.return_value = None, None
  if failure == 'missing_profile':
    wifi._connections.clear()

  def reply(message):
    if failure == 'timeout':
      raise TimeoutError('D-Bus unavailable')
    rejected = message.header.fields[HeaderFields.member] == 'ActivateConnection'
    return NS(header=NS(message_type=MessageType.error if rejected else MessageType.method_return),
              body=(('u', NMDeviceState.DISCONNECTED),))

  wifi._router_main.send_and_get_reply.side_effect = reply
  frames.tap(manual.layout, manual.control)
  assert not manual.action.enabled
  worker = wifi._requests.get_nowait()
  if failure == 'timeout':
    with pytest.raises(TimeoutError):
      worker()
  else:
    worker()
  _render_network_state(manual, frames)
  assert manual.action.enabled
  assert not _manual_checked(manual)


@pytest.mark.parametrize('already_stopped', [False, True])
def test_manual_tethering_stop_reenables_control(manual, frames, already_stopped):
  wifi = manual.wifi
  wifi._handle_state_change(NMDeviceState.ACTIVATED, NMDeviceState.IP_CONFIG, NMDeviceStateReason.NONE)
  _render_network_state(manual, frames)
  assert _manual_checked(manual)  # External/automatic activation must also update the manual switch.

  wifi._get_active_connections = Mock(return_value=[] if already_stopped else ['/active/hotspot'])
  def reply(message):
    body = (('o', '/settings/hotspot'),) if message.body[-1:] == ('Connection',) else (('u', NMDeviceState.DISCONNECTED),)
    return NS(header=NS(message_type=MessageType.method_return), body=body)
  wifi._router_main.send_and_get_reply.side_effect = reply
  wifi._get_active_wifi_connection.return_value = None, None
  frames.tap(manual.layout, manual.control)
  assert not manual.action.enabled
  wifi._requests.get_nowait()()
  if not already_stopped:
    _render_network_state(manual, frames)
    assert not manual.action.enabled  # Wait for NetworkManager to finish stopping.
    wifi._handle_state_change(NMDeviceState.DISCONNECTED, NMDeviceState.DEACTIVATING, NMDeviceStateReason.USER_REQUESTED)
  _render_network_state(manual, frames)
  assert manual.action.enabled
  assert not _manual_checked(manual)


@pytest.mark.parametrize('active', [False, True])
@pytest.mark.parametrize('rejected', [False, True])
def test_tethering_password_completion_without_scan(manual, frames, active, rejected):
  wifi = manual.wifi
  if active:
    wifi._handle_state_change(NMDeviceState.ACTIVATED, NMDeviceState.IP_CONFIG, NMDeviceStateReason.NONE)
    _render_network_state(manual, frames)
  wifi._get_connection_settings.return_value = {'connection': {}, '802-11-wireless-security': {}}
  wifi._router_main.send_and_get_reply.return_value = NS(
    header=NS(message_type=MessageType.error if rejected else MessageType.method_return), body=('/active/hotspot',))
  # The password dialog disables this action while its queued update is pending.
  manual.password.set_enabled(False)
  wifi.set_tethering_password('new-password')
  wifi._requests.get_nowait()()
  _render_network_state(manual, frames)
  if active and not rejected:
    assert not manual.password.enabled  # Wait for the reactivation using the new password.
    wifi._handle_state_change(NMDeviceState.ACTIVATED, NMDeviceState.IP_CONFIG, NMDeviceStateReason.NONE)
    _render_network_state(manual, frames)
  assert manual.password.enabled
  assert manual.action.enabled
  assert wifi.tethering_password == ('password123' if rejected else 'new-password')


@pytest.mark.parametrize('timeout', [False, True])
def test_failed_activation_does_not_recover_over_newer_action(wifi_manager, timeout):
  wifi = wifi_manager
  changed = Mock()
  wifi.add_callbacks(state_changed=changed)

  def reply(message):
    wifi._set_connecting('Other')  # A newer user action arrived during the old D-Bus request.
    if timeout:
      raise TimeoutError('Old activation timed out')
    return NS(header=NS(message_type=MessageType.error), body=())

  wifi._router_main.send_and_get_reply.side_effect = reply
  if timeout:
    with pytest.raises(TimeoutError):
      wifi.activate_connection('weedle-test', block=True)
  else:
    wifi.activate_connection('weedle-test', block=True)
  assert wifi.wifi_state == WifiState('Other', ConnectStatus.CONNECTING)
  wifi._get_active_wifi_connection.assert_not_called()
  wifi.process_callbacks()
  changed.assert_not_called()


def test_queued_stop_does_not_recover_over_newer_action(wifi_manager):
  wifi = wifi_manager
  wifi._wifi_state = WifiState('weedle-test', ConnectStatus.CONNECTED)
  wifi._get_active_connections = Mock(return_value=[])
  wifi.set_tethering_active(False)
  wifi._set_connecting('Other')
  wifi._requests.get_nowait()()
  assert wifi.wifi_state == WifiState('Other', ConnectStatus.CONNECTING)
  wifi._get_active_wifi_connection.assert_not_called()
