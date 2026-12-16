import queue
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from jeepney import DBusAddress
from jeepney.low_level import HeaderFields, MessageType

from openpilot.system.ui.lib.auto_tethering import AutoTethering, TetheringState
from openpilot.system.ui.lib.networkmanager import NM, NM_IFACE, NM_PATH, NMDeviceState
from openpilot.system.ui.lib.wifi_manager import WifiManager, WifiState


IDLE = TetheringState(NMDeviceState.DISCONNECTED, 2)
HOTSPOT = TetheringState(NMDeviceState.ACTIVATED, 3, '/active/auto', True)


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.get(key))

  def put(self, key, value, **kwargs):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class TestAutoTethering(unittest.TestCase):
  def setUp(self):
    self.wm = WifiManager.__new__(WifiManager)
    wm = self.wm
    wm._exit = False
    self.addCleanup(setattr, wm, '_exit', True)
    wm._wifi_device = '/device/wifi'
    wm._nm = DBusAddress(NM_PATH, bus_name=NM, interface=NM_IFACE)
    wm._tethering_ssid = 'weedle-test'
    wm._connections = {'weedle-test': '/settings/hotspot', 'Home': '/settings/home'}
    wm._wifi_state = WifiState()
    wm._callback_queue = []
    wm._state_changed = []
    wm._user_epoch = 0
    wm._network_action_epoch = 0
    wm._auto_params = FakeParams(AutoTethering=True, IsOffroad=False, PrimeType=0)
    wm._auto_tethering = AutoTethering()
    wm._auto_tethering_ready = True
    wm._auto_tethering_pending = False
    wm._forwarding_connection = ''
    wm._ipv4_forward = False
    wm._active = False  # settings hidden, including screen asleep
    wm._requests = queue.Queue()
    wm._tethering_dbus_state = MagicMock(return_value=IDLE)
    self.commands = []
    self.scan_results = []
    wm._router_main = MagicMock()
    wm._router_main.send_and_get_reply.side_effect = self.reply
    self.log_patch = patch('openpilot.system.ui.lib.wifi_manager.cloudlog')
    self.log_patch.start()
    self.addCleanup(self.log_patch.stop)

  def reply(self, message):
    method = message.header.fields[HeaderFields.member]
    self.commands.append((method, message.body))
    ok = self.scan_results.pop(0) if method == 'RequestScan' and self.scan_results else True
    body = ('/active/auto',) if method == 'ActivateConnection' else ()
    return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.method_return if ok else MessageType.error), body=body)

  def tick(self, at=0):
    with patch('openpilot.system.ui.lib.wifi_manager.time.monotonic', return_value=at):
      self.wm._update_auto_tethering()

  def methods(self):
    return [method for method, _ in self.commands]

  def park(self):
    self.wm._auto_params.put('IsOffroad', True)

  def test_hidden_settings_runs_once_and_waits_for_actual_activation(self):
    self.wm._queue_auto_tethering()
    self.wm._queue_auto_tethering()
    self.assertEqual(self.wm._requests.qsize(), 1)
    with patch('openpilot.system.ui.lib.wifi_manager.time.monotonic', return_value=0):
      self.wm._requests.get_nowait()()
    self.assertEqual(self.methods(), ['ActivateConnection'])
    self.assertEqual(self.wm._auto_params.get('AutoTetheringActive'), '/active/auto')
    self.tick(1)
    self.assertEqual(self.methods(), ['ActivateConnection'])
    self.wm._tethering_dbus_state.return_value = HOTSPOT
    self.tick(2)
    self.assertIsNone(self.wm._auto_tethering.target)
    self.assertTrue(self.wm._ipv4_forward)

  def test_no_automatic_start_without_explicit_onroad(self):
    for offroad in (None, True):
      with self.subTest(offroad=offroad):
        self.wm._auto_params.put('IsOffroad', offroad)
        self.tick()
        self.assertEqual(self.commands, [])

  def test_first_start_uses_added_profile_without_waiting_for_signal(self):
    del self.wm._connections['weedle-test']
    def add(message):
      self.assertEqual(message.header.fields[HeaderFields.member], 'AddConnection')
      return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.method_return), body=('/settings/new',))
    self.wm._router_main.send_and_get_reply.side_effect = add
    self.wm._add_tethering_connection()
    self.wm._router_main.send_and_get_reply.side_effect = self.reply
    self.tick()
    self.assertEqual(self.commands, [('ActivateConnection', ('/settings/new', '/device/wifi', '/'))])

  def test_rejected_start_recovers_controls_and_retries(self):
    def reject(message):
      if message.header.fields[HeaderFields.member] == 'ActivateConnection':
        return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.error))
      return SimpleNamespace(body=(('u', NMDeviceState.DISCONNECTED),))
    self.wm._router_main.send_and_get_reply.side_effect = reject
    self.wm._get_active_wifi_connection = MagicMock(return_value=(None, None))
    changed = MagicMock()
    self.wm._state_changed.append(changed)
    self.tick()
    self.wm.process_callbacks()
    changed.assert_called_once_with()
    self.assertEqual(self.wm.wifi_state, WifiState())
    self.assertIsNone(self.wm._auto_params.get('AutoTetheringActive'))
    self.wm._router_main.send_and_get_reply.side_effect = self.reply
    self.tick(1)
    self.assertEqual(self.commands, [])
    self.tick(3)
    self.assertEqual(self.methods(), ['ActivateConnection'])

  def test_timeout_without_dbus_restores_previous_state(self):
    self.wm._router_main.send_and_get_reply.side_effect = TimeoutError()
    with self.assertRaises(TimeoutError):
      self.tick()
    self.assertEqual(self.wm.wifi_state, WifiState())
    self.assertFalse(self.wm.is_tethering_active())

  def test_failed_start_cannot_overwrite_newer_manual_selection(self):
    def timeout(message):
      self.wm._manual_network_action()
      self.wm._set_connecting('Home')
      raise TimeoutError
    self.wm._router_main.send_and_get_reply.side_effect = timeout
    with self.assertRaises(TimeoutError):
      self.tick()
    self.tick(4)
    self.assertEqual(self.wm.connecting_to_ssid, 'Home')
    self.assertEqual(self.wm._router_main.send_and_get_reply.call_count, 1)

  def test_park_before_accepted_hotspot_becomes_visible(self):
    self.tick()
    self.park()
    self.tick(1)
    self.assertEqual(self.methods(), ['ActivateConnection', 'Set', 'RequestScan'])
    self.wm._tethering_dbus_state.return_value = HOTSPOT
    self.tick(2)
    self.assertEqual(self.commands[-1], ('DeactivateConnection', ('/active/auto',)))
    self.wm._tethering_dbus_state.return_value = IDLE
    self.tick(3)
    self.assertEqual(self.methods()[-2:], ['Set', 'RequestScan'])
    self.assertIsNone(self.wm._auto_params.get('AutoTetheringActive'))

  def test_late_activation_watch_expires_and_preserves_other_hotspots(self):
    self.tick()
    self.park()
    self.tick(1)
    self.wm._tethering_dbus_state.return_value = TetheringState(NMDeviceState.ACTIVATED, 3, '/active/manual', True)
    self.tick(2)
    self.tick(11)
    self.assertIsNone(self.wm._auto_params.get('AutoTetheringActive'))
    self.wm._tethering_dbus_state.reset_mock()
    self.tick(12)
    self.wm._tethering_dbus_state.assert_not_called()
    self.assertNotIn('DeactivateConnection', self.methods())

  def test_disabling_pending_start_cancels_it(self):
    self.wm._tethering_dbus_state.return_value = TetheringState(NMDeviceState.UNAVAILABLE, 2)
    self.tick()
    self.wm._auto_params.put('AutoTethering', False)
    self.wm._tethering_dbus_state.return_value = IDLE
    self.tick(1)
    self.assertEqual(self.commands, [])

  def test_unknown_state_pauses_start_without_losing_it_or_overriding_manual_choice(self):
    self.wm._tethering_dbus_state.return_value = TetheringState(NMDeviceState.UNAVAILABLE, 2)
    self.tick()
    self.wm._auto_params.remove('IsOffroad')
    self.wm._tethering_dbus_state.return_value = IDLE
    self.tick(1)
    self.assertEqual(self.commands, [])
    self.wm._auto_params.put('IsOffroad', False)
    self.tick(2)
    self.assertEqual(self.methods(), ['ActivateConnection'])
    self.wm._manual_network_action()
    self.tick(3)
    self.wm._auto_params.remove('IsOffroad')
    self.tick(4)
    self.wm._auto_params.put('IsOffroad', False)
    self.tick(5)
    self.assertEqual(self.methods(), ['ActivateConnection'])

  def test_queued_or_slow_dbus_start_cannot_run_after_parking(self):
    self.wm._queue_auto_tethering()
    self.park()
    self.wm._requests.get_nowait()()
    self.assertEqual(self.commands, [])
    self.wm._auto_params.put('IsOffroad', False)
    def parking_during_read():
      self.park()
      return IDLE
    self.wm._tethering_dbus_state.side_effect = parking_during_read
    self.tick(1)
    self.assertEqual(self.commands, [])

  def test_offroad_waits_for_ap_exit_then_scans_immediately(self):
    self.tick()
    self.wm._tethering_dbus_state.return_value = HOTSPOT
    self.park()
    self.tick(1)
    self.assertEqual(self.methods(), ['ActivateConnection', 'DeactivateConnection'])
    self.tick(1.1)  # reply accepted, but AP still active
    self.wm._tethering_dbus_state.return_value = TetheringState(NMDeviceState.DEACTIVATING, 2, '/active/auto', True)
    self.tick(1.2)
    self.assertNotIn('RequestScan', self.methods())
    self.wm._tethering_dbus_state.return_value = IDLE
    self.tick(1.3)
    self.assertEqual(self.methods()[-2:], ['Set', 'RequestScan'])
    self.assertEqual(self.commands[-2][1][1:], ('Autoconnect', ('b', True)))
    self.assertIsNone(self.wm._auto_params.get('AutoTetheringActive'))
    self.tick(2)
    self.assertEqual(self.methods().count('RequestScan'), 1)

  def test_rejected_scan_retries_with_spacing_and_a_deadline(self):
    self.tick()
    self.park()
    self.scan_results = [False, False, True]
    self.tick(1)
    self.tick(2)
    self.assertEqual(self.methods().count('RequestScan'), 1)
    self.tick(4)
    self.tick(7)
    self.tick(8)
    self.assertEqual(self.methods().count('RequestScan'), 3)
    self.assertIsNone(self.wm._auto_tethering.target)

    self.wm._auto_params.put('IsOffroad', False)
    self.tick(10)
    self.park()
    self.scan_results = [False] * 100
    for at in range(11, 80):
      self.tick(at)
    self.assertIsNone(self.wm._auto_tethering.target)
    self.assertLess(self.methods().count('RequestScan'), 30)

  def test_scan_second_state_read_cancels_when_user_takes_over(self):
    self.tick()
    self.park()
    calls = 0
    def manual_during_scan():
      nonlocal calls
      calls += 1
      if calls == 2:
        self.wm._manual_network_action()
      return IDLE
    self.wm._tethering_dbus_state.side_effect = manual_during_scan
    self.tick(1)
    self.assertNotIn('RequestScan', self.methods())

  def test_manual_onroad_choice_holds_until_next_road_edge(self):
    self.tick()
    self.wm._manual_network_action()
    self.tick(1)
    self.tick(20)
    self.assertEqual(self.methods(), ['ActivateConnection'])
    self.assertIsNone(self.wm._auto_params.get('AutoTetheringActive'))
    self.wm._tethering_dbus_state.return_value = HOTSPOT
    self.park()
    self.tick(21)
    self.assertEqual(self.methods()[-1], 'DeactivateConnection')

  def test_disable_cleans_owned_hotspot_but_preserves_manual_hotspot(self):
    self.tick()
    self.wm._tethering_dbus_state.return_value = HOTSPOT
    self.wm._auto_params.put('AutoTethering', False)
    self.tick(1)
    self.assertEqual(self.methods()[-1], 'DeactivateConnection')
    self.wm._auto_tethering = AutoTethering()
    self.wm._auto_params.put('AutoTethering', True)
    self.tick(2)  # existing manual AP is not claimed
    self.wm._auto_params.put('AutoTethering', False)
    self.tick(3)
    self.assertEqual(self.methods().count('DeactivateConnection'), 1)

  def test_ui_restart_offroad_only_cleans_exact_owned_connection(self):
    self.park()
    self.wm._tethering_dbus_state.return_value = HOTSPOT
    self.wm._auto_tethering = AutoTethering('/active/different')
    self.tick()
    self.assertEqual(self.commands, [])
    self.wm._auto_tethering = AutoTethering('/active/auto')
    self.tick(1)
    self.assertEqual(self.methods(), ['DeactivateConnection'])

  def test_disabling_cancels_pending_stop_of_manual_hotspot(self):
    self.wm._tethering_dbus_state.return_value = HOTSPOT
    self.tick()  # already manually active; automatic policy does not own it
    self.park()
    self.wm._tethering_dbus_state.return_value = TetheringState(NMDeviceState.DEACTIVATING, 3, '/active/auto', True)
    self.tick(1)  # defer the offroad operation while NM is changing state
    self.wm._auto_params.put('AutoTethering', False)
    self.wm._tethering_dbus_state.return_value = HOTSPOT
    self.tick(2)
    self.assertEqual(self.commands, [])

  def test_prime_forwarding_applies_only_after_matching_activation(self):
    self.wm._auto_params.put('PrimeType', 1)
    with patch('openpilot.system.ui.lib.wifi_manager.subprocess.run') as run:
      self.tick()
      self.tick(1)
      run.assert_not_called()
      self.wm._tethering_dbus_state.return_value = HOTSPOT
      self.tick(2)
      run.assert_called_once_with(['sudo', 'sysctl', 'net.ipv4.ip_forward=0'], check=False, timeout=3)
      self.tick(3)
      self.assertEqual(run.call_count, 1)

  def test_manual_takeover_cancels_pending_forwarding(self):
    self.tick()
    self.wm._manual_network_action()
    self.tick(1)
    self.wm._tethering_dbus_state.reset_mock()
    self.tick(2)
    self.wm._tethering_dbus_state.assert_not_called()

  def test_normal_scanner_never_scans_in_ap_or_deactivating_mode(self):
    for state in (HOTSPOT, TetheringState(NMDeviceState.DEACTIVATING, 2)):
      self.wm._tethering_dbus_state.return_value = state
      self.assertFalse(self.wm._request_scan())
    self.assertEqual(self.commands, [])

  def test_standalone_manager_does_not_queue_automation(self):
    self.wm._auto_params = None
    self.wm._queue_auto_tethering()
    self.assertTrue(self.wm._requests.empty())

  def test_manual_deactivation_uses_profile_without_access_point(self):
    self.wm._get_active_connections = MagicMock(return_value=['/active/auto'])
    props = SimpleNamespace(header=SimpleNamespace(message_type=MessageType.method_return), body=(('o', '/settings/hotspot'),))
    self.wm._router_main.send_and_get_reply.side_effect = [props, props]
    self.wm._deactivate_connection('weedle-test')
    messages = [call.args[0] for call in self.wm._router_main.send_and_get_reply.call_args_list]
    self.assertEqual(messages[0].body[1], 'Connection')
    self.assertEqual(messages[1].body, ('/active/auto',))


if __name__ == '__main__':
  unittest.main()
