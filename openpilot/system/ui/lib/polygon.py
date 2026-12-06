import functools
import raylib_nb as rl
import numpy as np
from dataclasses import dataclass
from typing import Optional
from openpilot.system.ui.lib.application import gui_app


@dataclass
class Gradient:
  start: tuple[float, float]
  end: tuple[float, float]
  colors: list[rl.Color]
  stops: list[float]

  def __post_init__(self):
    if not len(self.stops):
      self.stops = [i / max(1, len(self.colors) - 1) for i in range(len(self.colors))]


def _pack(color: rl.Color) -> int:
  return color.r | color.g << 8 | color.b << 16 | color.a << 24


@functools.lru_cache(maxsize=16)
def _ramp(colors: tuple[tuple[int, int, int, int], ...], stops: tuple[float, ...]) -> np.ndarray:
  """the gradient's colors at 256 steps of t"""
  t = np.linspace(0.0, 1.0, 256)
  channels = np.array(colors, dtype=np.float32)
  ramp = np.empty((256, 4), dtype=np.uint8)
  for i in range(4):
    ramp[:, i] = np.rint(np.interp(t, stops, channels[:, i]))
  return ramp.view(np.uint32).ravel()


def _gradient_ramp(gradient: Gradient, origin_rect: rl.Rectangle) -> tuple[np.ndarray, float, float, float]:
  """the gradient for rl.cpu.polygon: its ramp of colors, and t's coefficients in x and y.
  t measures y from the bottom of the screen, like the GL shader the UI's gradients were made with"""
  start_x = origin_rect.x + gradient.start[0] * origin_rect.width
  start_y = origin_rect.y + gradient.start[1] * origin_rect.height
  end_x = origin_rect.x + gradient.end[0] * origin_rect.width
  end_y = origin_rect.y + gradient.end[1] * origin_rect.height
  dx = start_x - end_x
  dy = start_y - end_y
  length2 = max(dx * dx + dy * dy, 1e-6)

  # t = ((x, height - y) - end) . (dx, dy) / length2
  tx = dx / length2
  ty = -dy / length2
  t0 = (-end_x * dx + (gui_app.height - end_y) * dy) / length2

  stops = tuple(min(max(float(s), 0.0), 1.0) for s in gradient.stops[:len(gradient.colors)])
  colors = tuple((c.r, c.g, c.b, c.a) for c in gradient.colors[:len(stops)])
  return _ramp(colors, stops), tx, ty, t0


def draw_polygon(origin_rect: rl.Rectangle, points: np.ndarray,
                 color: Optional[rl.Color] = None, gradient: Gradient | None = None):  # noqa: UP045  # rl.Color is a function, so `rl.Color | None` fails
  """Fill a polygon with a color or a gradient, by the nonzero winding rule"""
  assert (color is not None) != (gradient is not None), "Either color or gradient must be provided"
  if len(points) < 3:
    return

  pts = np.ascontiguousarray(points, dtype=np.float32)
  rl.cpu.target_raylib()
  if gradient is not None:
    rl.cpu.polygon(pts, *_gradient_ramp(gradient, origin_rect))
  elif color is not None:
    rl.cpu.polygon(pts, np.array([_pack(color)], np.uint32))


def draw_faded_polygon(origin_rect: rl.Rectangle, points: np.ndarray, opacity: np.ndarray,
                       color: Optional[rl.Color] = None, gradient: Gradient | None = None, core=()):  # noqa: UP045
  """Draw an already tessellated overlay; opacity only reduces its original colour alpha."""
  assert (color is not None) != (gradient is not None), "Either color or gradient must be provided"
  if not len(points) and not core:
    return
  rl.cpu.target_raylib()
  if gradient is not None:
    ramp, tx, ty, t0 = _gradient_ramp(gradient, origin_rect)
    for polygon in core:
      rl.cpu.polygon(polygon, ramp, tx, ty, t0)
    positions = np.clip(points[:, 0] * tx + points[:, 1] * ty + t0, 0., 1.)
    colors = ramp[np.rint(positions * 255).astype(np.intp)].copy()
  else:
    packed = np.array([_pack(color)], dtype=np.uint32)
    for polygon in core:
      rl.cpu.polygon(polygon, packed)
    colors = np.full(len(points), packed[0], dtype=np.uint32)
  alpha = np.rint((colors >> 24) * opacity).astype(np.uint32)
  colors = (colors & np.uint32(0x00ffffff)) | (alpha << 24)
  if len(points):
    rl.cpu.triangles(points, colors, rl.cpu.TRIANGLE_LIST)


def gradient_y_stops(origin_rect: rl.Rectangle, gradient: Gradient) -> tuple[float, ...]:
  """Screen coordinates of vertical gradient stops, using the same mapping as its raster ramp."""
  _, tx, ty, t0 = _gradient_ramp(gradient, origin_rect)
  if abs(tx) > 1e-6 or abs(ty) < 1e-9:
    return ()
  return tuple((min(max(float(stop), 0.), 1.) - t0) / ty for stop in gradient.stops[:len(gradient.colors)])
