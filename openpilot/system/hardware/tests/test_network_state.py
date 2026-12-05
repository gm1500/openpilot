import queue
import unittest
from unittest.mock import MagicMock, mock_open, patch

from openpilot.common.hardware.comma import hardware as comma_hardware
from openpilot.system.hardware import hardwared


class TestNetworkState(unittest.TestCase):
  def run_monitor(self, routes, *, failed_sample=None, consume=True):
    tick = 0
    samples = []
    hw_queue = queue.Queue(maxsize=1)
    end_event = MagicMock()
    end_event.is_set.side_effect = lambda: tick >= len(routes)
    hardware = MagicMock(spec=comma_hardware.HardwareComma)
    hardware.get_modem_state.return_value = {'connected': True, 'network_type': 'lte'}
    hardware.get_network_type.side_effect = lambda: comma_hardware.HardwareComma.get_network_type(hardware)
    hardware.get_modem_temperatures.return_value = []
    hardware.get_modem_data_usage.return_value = (0, 0)
    hardware.get_network_strength.return_value = hardwared.NetworkStrength.unknown
    hardware.get_network_metered.return_value = False

    def route_iface():
      if isinstance(routes[tick], Exception):
        raise routes[tick]
      return routes[tick]

    def network_info():
      if tick == failed_sample:
        raise OSError('temporary hardware read failure')
      return None

    def sleep(_):
      nonlocal tick
      if consume and not hw_queue.empty():
        samples.append((tick, hw_queue.get_nowait().network_type))
      tick += 1

    hardware.get_network_info.side_effect = network_info
    with patch.object(hardwared, 'HARDWARE', hardware), patch.object(hardwared, 'COMMA_HARDWARE', True), \
         patch.object(hardwared, 'get_default_route_iface', side_effect=route_iface), \
         patch.object(comma_hardware, 'get_default_route_iface', side_effect=route_iface), \
         patch.object(hardwared, 'get_usb_topology', return_value=set()), \
         patch.object(hardwared, 'get_usb_state', return_value=[]), \
         patch.object(hardwared.time, 'sleep', side_effect=sleep), patch.object(hardwared, 'cloudlog'):
      hardwared.hw_state_thread(end_event, hw_queue)
    return hardware, samples, hw_queue

  def test_wifi_arrival_and_loss_refresh_on_next_tick(self):
    hardware, samples, _ = self.run_monitor(['wwan0', 'wlan0', 'wlan0', 'wwan0'])
    self.assertEqual(samples, [(0, hardwared.NetworkType.cell4G), (1, hardwared.NetworkType.wifi), (3, hardwared.NetworkType.cell4G)])
    self.assertEqual(hardware.get_network_type.call_count, 3)

  def test_no_route_to_wifi_refreshes_immediately(self):
    _, samples, _ = self.run_monitor([None, 'wlan0'])
    self.assertEqual(samples[-1], (1, hardwared.NetworkType.wifi))

  def test_stable_route_keeps_expensive_sampling_at_ten_seconds(self):
    period_ticks = int(10. / hardwared.DT_HW)
    hardware, samples, _ = self.run_monitor(['wlan0'] * (period_ticks + 2))
    self.assertEqual([tick for tick, _ in samples], [0, period_ticks])
    self.assertEqual(hardware.get_network_type.call_count, 2)
    self.assertEqual(hardware.update_network_configuration.call_count, 2)

  def test_route_read_failure_retries_without_false_connection_change(self):
    for error in (OSError('unavailable'), ValueError('invalid route'), IndexError('incomplete route')):
      with self.subTest(error=type(error).__name__):
        hardware, samples, _ = self.run_monitor(['wwan0', error, 'wlan0'])
        self.assertEqual(samples, [(0, hardwared.NetworkType.cell4G), (2, hardwared.NetworkType.wifi)])
        self.assertEqual(hardware.get_network_type.call_count, 2)

  def test_failed_refresh_retries_changed_route_on_next_tick(self):
    hardware, samples, _ = self.run_monitor(['wwan0', 'wlan0', 'wlan0'], failed_sample=1)
    self.assertEqual(samples, [(0, hardwared.NetworkType.cell4G), (2, hardwared.NetworkType.wifi)])
    self.assertEqual(hardware.get_network_type.call_count, 3)

  def test_periodic_route_failure_refreshes_same_interface_on_recovery(self):
    period_ticks = int(10. / hardwared.DT_HW)
    routes = ['wlan0'] * period_ticks + [OSError('unavailable'), 'wlan0']
    hardware, samples, _ = self.run_monitor(routes)
    self.assertEqual(samples, [(0, hardwared.NetworkType.wifi), (period_ticks, hardwared.NetworkType.cell4G),
                               (period_ticks + 1, hardwared.NetworkType.wifi)])
    self.assertEqual(hardware.get_network_type.call_count, 3)

  def test_new_connection_replaces_unread_stale_sample(self):
    _, _, hw_queue = self.run_monitor(['wwan0', 'wlan0'], consume=False)
    self.assertEqual(hw_queue.qsize(), 1)
    self.assertEqual(hw_queue.get_nowait().network_type, hardwared.NetworkType.wifi)

  def test_hotspot_subnet_is_not_client_wifi(self):
    header = 'Iface Destination Gateway Flags RefCnt Use Metric Mask MTU Window IRTT\n'
    hotspot = 'wlan0 002BA8C0 00000000 0001 0 0 600 00FFFFFF 0 0 0\n'
    cellular = 'wwan0 00000000 01E1A8C0 0003 0 0 2000 00000000 0 0 0\n'
    client = 'wlan0 00000000 0101A8C0 0003 0 0 600 00000000 0 0 0\n'
    hardware = comma_hardware.HardwareComma()
    for routes, connected, expected in (
      (hotspot, False, hardwared.NetworkType.none),
      (hotspot + cellular, True, hardwared.NetworkType.cell4G),
      (client + cellular, True, hardwared.NetworkType.wifi),
    ):
      with self.subTest(routes=routes, connected=connected), \
           patch('builtins.open', mock_open(read_data=header + routes)), \
           patch.object(hardware, 'get_modem_state', return_value={'connected': connected, 'network_type': 'lte'}):
        self.assertEqual(hardware.get_network_type(), expected)


if __name__ == '__main__':
  unittest.main()
