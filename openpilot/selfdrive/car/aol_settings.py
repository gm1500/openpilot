"""Persistent AOL preferences; speed is stored in km/h regardless of display units."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class AOLSettings:
  steer_when_braking: bool = False
  min_speed_kph: float = 10.
  show_alerts: bool = False

  @classmethod
  def read(cls, params):
    speed = params.get('AolMinSpeedKph', return_default=True)
    if not isinstance(speed, (int, float)) or not math.isfinite(speed):
      speed = 10.
    return cls(steer_when_braking=params.get_bool('AolSteerWhenBraking'), min_speed_kph=max(0., min(145., speed)),
               show_alerts=params.get_bool('AolShowAlerts'))
