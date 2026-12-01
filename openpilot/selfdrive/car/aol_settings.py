"""Persistent AOL preferences; speed is stored in km/h regardless of display units."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class AOLSettings:
  steer_when_braking: bool = False
  min_speed_kph: float = 10.

  @classmethod
  def read(cls, params):
    speed = params.get('AolMinSpeedKph', return_default=True)
    if not isinstance(speed, (int, float)) or not math.isfinite(speed):
      speed = 10.
    return cls(params.get_bool('AolSteerWhenBraking'), max(0., min(145., speed)))
