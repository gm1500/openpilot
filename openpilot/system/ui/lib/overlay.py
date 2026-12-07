"""Native opacity fades for the onroad camera and its ribbon overlays."""
import ctypes
import functools
import math
import sys
from pathlib import Path

import numpy as np
import raylib_nb as rl

from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import Gradient, _gradient_ramp, _pack, draw_polygon


HEADER_FADE_TOP = rl.Color(0, 0, 0, 114)
HOOD_FADE_BOTTOM = rl.Color(0, 0, 0, 232)  # opacity at bottom center of comma four's fade


def _load_function(name):
  suffix = '.dylib' if sys.platform == 'darwin' else '.so'
  try:
    lib = ctypes.CDLL(Path(__file__).with_name(f'liboverlay_raster{suffix}'))
    version = lib.overlay_raster_abi_version
    version.argtypes = []
    version.restype = ctypes.c_int
    if version() != 2:
      raise OSError('Unsupported overlay rasterizer ABI')
    function = getattr(lib, name)
  except (OSError, AttributeError):
    # A source-only checkout or stale library can still run before rebuilding.
    cloudlog.warning(f'Native {name} unavailable or out of date; using raylib drawing')
    return None
  function.restype = ctypes.c_int
  return function


@functools.lru_cache(maxsize=1)
def _raster():
  function = _load_function('overlay_raster')
  if function is None:
    return None
  function.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int64,
                       ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_int] + [ctypes.c_float] * 13
  return function


@functools.lru_cache(maxsize=2)
def _fade_raster(name):
  function = _load_function(name)
  if function is not None:
    function.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int64,
                         ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_int]
  return function


@functools.lru_cache(maxsize=64)
def _solid_ramp(rgba):
  return np.array([_pack(rl.Color(*rgba))], dtype=np.uint32)


def _framebuffer():
  rl.cpu.target_raylib()
  # The reversed view gives native code a top-left pointer and signed stride without copying pixels.
  screen = rl.cpu.screen()[::-1]
  if screen.ndim == 3 and screen.shape[2] == 4 and screen.dtype == np.uint8 and screen.strides[1:] == (4, 1) and screen.flags.writeable:
    return screen
  return None


def draw_hood_fade(rect: rl.Rectangle):
  """Darken the bottom quarter of the camera viewport after the model overlays."""
  height = round(rect.height / 4)
  _draw_black_fade(rect, int(rect.y + rect.height) - height, height, rl.BLANK, HOOD_FADE_BOTTOM, 'hood_fade')


def draw_header_fade(rect: rl.Rectangle, height: int):
  """Draw the stock header behind the speed and HUD controls."""
  _draw_black_fade(rect, int(rect.y), height, HEADER_FADE_TOP, rl.BLANK, 'header_fade')


def _draw_black_fade(rect, y, height, start, end, name):
  x, width = int(rect.x), int(rect.width)
  raster = _fade_raster(name) if rl.cpu.software else None
  if raster is not None:
    screen = _framebuffer()
    if screen is not None:
      # Direct writes must match the camera's active, scaled raylib scissor.
      scale = gui_app.scale
      clip_x, clip_y = int(x * scale), int(int(rect.y) * scale)
      left, top = max(0, clip_x), max(0, clip_y)
      right = max(0, clip_x + math.ceil(width * scale))
      bottom = max(0, clip_y + math.ceil(int(rect.height) * scale))
      viewport = screen[top:bottom, left:right]
      if not viewport.size:
        return
      if raster(viewport.ctypes.data, viewport.shape[1], viewport.shape[0], viewport.strides[0],
                x * scale - left, y * scale - top, width * scale, height * scale, max(start.a, end.a)) == 0:
        return
  rl.draw_rectangle_gradient_v(x, y, width, height, start, end)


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
  screen = _framebuffer()
  if screen is None:
    raise ValueError('Unexpected raylib framebuffer layout')
  # The native entry validates all coordinates before drawing. A malformed
  # model projection is skipped rather than terminating the onroad UI.
  raster(screen.ctypes.data, screen.shape[1], screen.shape[0], screen.strides[0],
         points.ctypes.data, len(points), ramp.ctypes.data, len(ramp), tx, ty, t0,
         int(rect.x), int(rect.y), int(rect.width), int(rect.height), gui_app.scale,
         side_feather, screen_fade, bottom_fade, start_fade, end_fade)
