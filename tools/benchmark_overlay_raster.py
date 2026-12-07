#!/usr/bin/env python3
"""Build and compare custom overlay rasterizers on seeded synthetic ribbons.

python tools/benchmark_overlay_raster.py --baseline-ref 5ec9126c98 --output /tmp/overlay.json
Only native overlay drawing is timed; no camera, UI state, or presentation.
"""
import argparse
import ctypes
import json
import os
from pathlib import Path
import platform
import shlex
import statistics
import subprocess
import tempfile
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SOURCE = 'openpilot/system/ui/lib/overlay_raster.cc'


def load_library(path):
  function = ctypes.CDLL(str(path)).overlay_raster
  function.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int64,
                       ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_int] + [ctypes.c_float] * 13
  function.restype = ctypes.c_int
  return function


def draw(function, image, points, ramp, gradient, clip, scale, fades):
  assert function(image.ctypes.data, image.shape[1], image.shape[0], image.strides[0],
                  points.ctypes.data, len(points), ramp.ctypes.data, len(ramp),
                  *gradient, *clip, scale, *fades) == 0


def compare(functions, frames):
  rng = np.random.default_rng(427)
  results, parity_cases = [], 0
  for scale in (1., .5):
    shape = (round(1080 * scale), round(2160 * scale), 4)
    original = rng.integers(0, 256, shape, dtype=np.uint8)
    images = {key: original.copy() for key in functions}
    clip = (30., 30., 2100., 1020.)
    for case in range(100):
      y = np.linspace(1040., 420., 17)
      center = 1080. + (160. + case) * np.sin(np.linspace(case * .13, case * .13 + 1.5, len(y)))
      width = np.linspace(400., 15., len(y)) * (1. if case % 4 else .03)
      left = np.column_stack((center - width, y))
      right = np.column_stack((center + width, y))
      right[-1, 1] += case % 5 * 7.3  # roll/slanted far end
      points = np.ascontiguousarray(np.concatenate((left, right[::-1])), dtype=np.float32)
      ramp = rng.integers(0, 256, (256 if case % 3 else 1, 4), dtype=np.uint8).view(np.uint32).ravel()
      gradient = (0.0003 if case % 7 == 0 else 0., -.001, 1.)
      # Include remaining far/side fades and legacy combinations for ABI parity.
      fades = (float(case % 31), 102., 0. if case % 3 else 80., 0. if case % 2 else 60., 153.)
      for key, function in functions.items():
        images[key][:] = original
        draw(function, images[key][::-1] if case % 2 else images[key], points, ramp, gradient, clip, scale, fades)
      np.testing.assert_array_equal(images['before'], images['after'], err_msg=f'{scale=}, {case=}')
      parity_cases += 1
    for name, bend in (('straight_path', 0.), ('curved_path', 210.), ('slanted_end', -180.)):
      y = np.linspace(1040., 420., 33)
      center = 1080. + bend * np.sin(np.linspace(0., 2.4, len(y)))
      width = np.linspace(400., 15., len(y))
      points = np.ascontiguousarray(np.concatenate((np.column_stack((center - width, y)),
                                                   np.column_stack((center + width, y + (12. if name == 'slanted_end' else 0.)))[::-1])), dtype=np.float32)
      rgba = np.full((256, 4), (242, 242, 242, 0), dtype=np.uint8)
      rgba[:, 3] = np.rint(np.linspace(102, 0, 256)).astype(np.uint8)
      ramp = rgba.view(np.uint32).ravel()
      gradient, fades = (0., -.001, 1.), (12., 102., 0., 0., 153.)
      timings = {key: [] for key in functions}
      for i in range(frames + 20):
        for key in (list(functions) if i % 2 else list(reversed(functions))):
          images[key][:] = original
          start = time.perf_counter_ns()
          draw(functions[key], images[key], points, ramp, gradient, clip, scale, fades)
          elapsed_ms = (time.perf_counter_ns() - start) / 1e6
          if i >= 20:
            timings[key].append(elapsed_ms)
      np.testing.assert_array_equal(images['before'], images['after'])
      results.append({'scale': scale, 'scenario': name,
                      **{key: {'median_ms': statistics.median(samples), 'p95_ms': float(np.percentile(samples, 95))}
                         for key, samples in timings.items()}})
  return {'pixel_identical_cases': parity_cases, 'results': results}


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--baseline-ref', required=True)
  parser.add_argument('--output', type=Path, required=True)
  parser.add_argument('--frames', type=int, default=240)
  args = parser.parse_args()
  sources = {'before': subprocess.check_output(['git', 'show', f'{args.baseline_ref}:{SOURCE}'], cwd=ROOT, text=True),
             'after': (ROOT / SOURCE).read_text()}
  with tempfile.TemporaryDirectory() as tmp:
    functions = {}
    for key, source in sources.items():
      cc, so = Path(tmp) / f'{key}.cc', Path(tmp) / f'{key}.so'
      cc.write_text(source)
      subprocess.run([*shlex.split(os.environ.get('CXX', 'c++')), '-O2', '-std=c++17', '-shared', '-fPIC', str(cc), '-o', str(so)], check=True)
      functions[key] = load_library(so)
    result = {'baseline': args.baseline_ref, 'machine': platform.machine(), 'frames_per_case': args.frames,
              'scope': 'synthetic native custom-overlay drawing; not route replay or device frame timing', **compare(functions, args.frames)}
  args.output.write_text(json.dumps(result, indent=2) + '\n')
  print(json.dumps(result, indent=2))
