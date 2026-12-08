from unittest.mock import Mock

from openpilot.cereal import log
from openpilot.selfdrive.car.aol_settings import AOLSettings
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD


def test_parameter_refresh_preserves_pending_personality_and_live_aol_settings(monkeypatch):
  personality = log.LongitudinalPersonality
  stored = {
    'LongitudinalPersonality': personality.standard,
    'ExperimentalMode': True,
    'AlwaysOnLateral': True,
    'AolSteerWhenBraking': True,
    'AolMinSpeedKph': 25.,
    'AolShowAlerts': True,
  }
  sd = SelfdriveD.__new__(SelfdriveD)
  sd.params = Mock()
  sd.params.get.side_effect = lambda key, **kwargs: stored.get(key)
  sd.params.get_bool.side_effect = lambda key: bool(stored.get(key))
  sd._personality_param = personality.standard
  # The distance button changes the control-loop state before its write is read back.
  sd.personality = personality.aggressive
  monkeypatch.setattr('openpilot.selfdrive.selfdrived.selfdrived.time.sleep', lambda _: None)

  def refresh():
    sd.params_thread(Mock(is_set=Mock(side_effect=[False, True])))

  refresh()
  assert sd.personality == personality.aggressive
  assert sd.manual_e2e and sd.always_on_lateral_enabled
  assert sd.aol_settings == AOLSettings(steer_when_braking=True, min_speed_kph=25., show_alerts=True)

  # A new saved preference must still propagate alongside AOL changes.
  stored.update(LongitudinalPersonality=personality.relaxed, ExperimentalMode=False,
                AlwaysOnLateral=False, AolSteerWhenBraking=False, AolMinSpeedKph=10., AolShowAlerts=False)
  refresh()
  assert sd.personality == personality.relaxed
  assert not sd.manual_e2e and not sd.always_on_lateral_enabled
  assert sd.aol_settings == AOLSettings()
