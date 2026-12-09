"""Colour painted lane boundaries from yellow (no applied aid) to green (strong aid).

The UI consumes modeld's actual limited lane contribution. It does not infer
steering authority or confidence independently from pixels or a UI toggle.
"""
PAINT_YELLOW = (244, 195, 58)
PAINT_GREEN = (82, 225, 126)


def assist_paint_color(fraction: float) -> tuple[int, int, int]:
  fraction = min(1.0, max(0.0, float(fraction)))
  return tuple(round(y + (g - y) * fraction) for y, g in zip(PAINT_YELLOW, PAINT_GREEN, strict=True))


def boundary_colors(state, side, controlling):
  if not state.valid or not state.enabled:
    return None, None
  source = str(state.leftSource if side == 0 else state.rightSource)
  if source != 'painted':
    return None, None
  fraction = state.assistFraction if (state.active and controlling) else 0.0
  return assist_paint_color(fraction), None
