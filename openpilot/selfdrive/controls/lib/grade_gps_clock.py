import math


class GradeGPSClock:
  """Keep a repeated GPS fix from becoming fresh merely by being republished."""
  def __init__(self):
    self.fixes: dict[str, tuple[int, float]] = {}

  def update(self, source: str, fix_time_ms: int, message_time: float) -> float:
    if fix_time_ms <= 0 or not math.isfinite(message_time) or message_time <= 0:
      return math.nan
    previous = self.fixes.get(source)
    if previous is None or (fix_time_ms > previous[0] and message_time > previous[1]):
      self.fixes[source] = (fix_time_ms, message_time)
    elif fix_time_ms != previous[0]:
      return math.nan  # reordered fix; never move freshness backwards/forwards
    return self.fixes[source][1]
