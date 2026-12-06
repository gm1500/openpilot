"""Native, single-pass opacity fades for the onroad camera's ribbon overlays."""
import ctypes
import functools
import sys
from pathlib import Path

import numpy as np
import raylib_nb as rl

from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import Gradient, _gradient_ramp, _pack, draw_polygon


@functools.lru_cache(maxsize=1)
def _raster():
  suffix = '.dylib' if sys.platform == 'darwin' else '.so'
  try:
    lib = ctypes.CDLL(Path(__file__).with_name(f'liboverlay_raster{suffix}'))
    version = lib.overlay_raster_abi_version
    version.argtypes = []
    version.restype = ctypes.c_int
    if version() != 2:
      raise OSError('Unsupported overlay rasterizer ABI')
    function = lib.overlay_raster
  except (OSError, AttributeError):
    # A source-only checkout or stale library can still run before rebuilding.
    cloudlog.warning('Native overlay rasterizer unavailable or out of date; using original polygon drawing')
    return None
  function.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int64,
                       ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_int] + [ctypes.c_float] * 13
  function.restype = ctypes.c_int
  return function


@functools.lru_cache(maxsize=64)
def _solid_ramp(rgba):
  return np.array([_pack(rl.Color(*rgba))], dtype=np.uint32)


def draw_overlay(rect: rl.Rectangle, points: np.ndarray, color=None, *, gradient: Gradient | None = None,
                 side_feather: float = 0., screen_fade: float = 0., bottom_fade: float = 0.,
                 start_fade: float = 0., end_fade: float = 0.):
  """Draw a screen-space ribbon in the camera viewport, under the GUI's global scale.

  points are left-near to left-far, then right-far to right-near. All lengths
  are logical pixels. This onroad-only entry point supplies its own clip; it
  does not inherit arbitrary raylib matrices or nested scissor rectangles.
  """
  assert (color is None) != (gradient is None), 'Provide one color or gradient'
  points = np.ascontiguousarray(points, dtype=np.float32)
  if points.ndim != 2 or points.shape[1] != 2 or len(points) < 4 or len(points) % 2:
    return
  raster = _raster()
  if raster is None:
    draw_polygon(rect, points, color, gradient)
    return
  if gradient is None:
    ramp, tx, ty, t0 = _solid_ramp((color.r, color.g, color.b, color.a)), 0., 0., 0.
  else:
    ramp, tx, ty, t0 = _gradient_ramp(gradient, rect)
  rl.cpu.target_raylib()
  # raylib exposes the framebuffer in bottom-to-top row order. Reversing the
  # view supplies a top-left pointer and negative stride without copying pixels.
  screen = rl.cpu.screen()[::-1]
  if screen.ndim != 3 or screen.shape[2] != 4 or screen.dtype != np.uint8 or screen.strides[1:] != (4, 1):
    raise ValueError('Unexpected raylib framebuffer layout')
  # The native entry validates all coordinates before drawing. A malformed
  # model projection is skipped rather than terminating the onroad UI.
  raster(screen.ctypes.data, screen.shape[1], screen.shape[0], screen.strides[0],
         points.ctypes.data, len(points), ramp.ctypes.data, len(ramp), tx, ty, t0,
         int(rect.x), int(rect.y), int(rect.width), int(rect.height), gui_app.scale,
         side_feather, screen_fade, bottom_fade, start_fade, end_fade)
