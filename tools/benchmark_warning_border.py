#!/usr/bin/env python3
"""Compare warning borders to a Git baseline with real headless CPU drawing.

RAYLIB_BACKEND=headless python tools/benchmark_warning_border.py \
  --baseline-ref 5ec9126c98 --output /tmp/warning-border.json

Alternates baseline/candidate order on identical seeded RGBA backgrounds.
Timing excludes framebuffer reset, camera, presentation, and IPC; desktop
results do not establish comma 3X frame-rate improvements.
"""
import argparse
import json
import math
import os
from pathlib import Path
import platform
import statistics
import subprocess
import time
import types
from unittest.mock import patch

os.environ.setdefault('RAYLIB_BACKEND', 'headless')

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.ui.onroad import border_indicators
from openpilot.selfdrive.ui.tests.helpers import FakeSM

ROOT = Path(__file__).resolve().parents[1]
SOURCE = 'openpilot/selfdrive/ui/onroad/border_indicators.py'


def benchmark(baseline_ref, frames):
  source = subprocess.check_output(['git', 'show', f'{baseline_ref}:{SOURCE}'], cwd=ROOT, text=True)
  baseline = types.ModuleType('warning_border_baseline')
  exec(compile(source, f'{baseline_ref}/{SOURCE}', 'exec'), baseline.__dict__)
  renderers = {'before': baseline, 'after': border_indicators}
  car = types.SimpleNamespace(brakePressed=False, leftBlindspot=False, rightBlindspot=False, leftBlinker=False, rightBlinker=False)
  sm = FakeSM(carState=car, carControl=types.SimpleNamespace(longActive=False),
              carOutput=types.SimpleNamespace(actuatorsOutput=types.SimpleNamespace(brake=0.)))
  rect, outline = rl.Rectangle(0, 0, 2160, 1080), rl.Rectangle(30, 30, 2100, 1020)
  results = []
  rl.set_trace_log_level(rl.TraceLogLevel.LOG_ERROR)
  raw_scissor = rl.begin_scissor_mode
  for scale in (1., .5):
    rl.init_window(round(2160 * scale), round(1080 * scale), 'Warning border benchmark')
    rl.set_target_fps(0)
    try:
      rl.begin_drawing()
      rl.rl_push_matrix()
      rl.rl_scalef(scale, scale, 1.)
      rl.cpu.target_raylib()
      screen = rl.cpu.screen()
      background = np.random.default_rng(42).integers(0, 256, screen.shape, dtype=np.uint8)
      with patch.object(rl, 'begin_scissor_mode', lambda x, y, w, h, scale=scale: raw_scissor(
        int(x * scale), int(y * scale), math.ceil(w * scale), math.ceil(h * scale))):
        for name, flags in (('none', (False, False, False)), ('brake', (True, False, False)),
                            ('one_bsm', (False, True, False)), ('both_bsm_and_brake', (True, True, True))):
          car.brakePressed, car.leftBlindspot, car.rightBlindspot = flags
          timings = {key: [] for key in renderers}
          images = {}
          for i in range(20 + frames):
            order = list(renderers) if i % 2 else list(reversed(renderers))
            for key in order:
              screen[:] = background
              start = time.perf_counter_ns()
              renderers[key].draw_border_indicators(rect, outline, .12, sm, 1, 100.)
              elapsed_ms = (time.perf_counter_ns() - start) / 1e6
              if i >= 20:
                timings[key].append(elapsed_ms)
              if i == 20:
                images[key] = screen.copy()
          np.testing.assert_array_equal(images['before'], images['after'])
          results.append({'scale': scale, 'scenario': name, 'pixel_identical': True,
                          **{key: {'median_ms': statistics.median(samples), 'p95_ms': float(np.percentile(samples, 95))}
                             for key, samples in timings.items()}})
      rl.rl_pop_matrix()
      rl.end_drawing()
    finally:
      rl.close_window()
  return {'baseline': baseline_ref, 'machine': platform.machine(), 'frames_per_case': frames,
          'scope': 'isolated CPU warning drawing; not on-device frame timing', 'results': results}


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--baseline-ref', required=True)
  parser.add_argument('--output', type=Path, required=True)
  parser.add_argument('--frames', type=int, default=240)
  args = parser.parse_args()
  result = benchmark(args.baseline_ref, args.frames)
  args.output.write_text(json.dumps(result, indent=2) + '\n')
  print(json.dumps(result, indent=2))
