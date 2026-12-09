"""Painted lane authority: yellow for low trust, green for fully qualified paint.

The UI consumes the policy's trusted-lane weight; it does not estimate
steering from visible pixels. assistFraction still logs *actual curvature*.
A green line may require zero steering if E2E is already at lane center.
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
  weight = state.assistWeight if (state.active and controlling) else 0.0
  return assist_paint_color(weight), None
