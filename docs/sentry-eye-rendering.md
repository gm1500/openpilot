# Sentry eye rendering

The red eye replaces twelve visible activity rings with a continuous quadratic
radial bloom. A small native renderer composites the gyro halo, base glow,
bloom, lens, rim, iris and core into one radial color profile, then draws only
the eye’s bounding region into the existing framebuffer. It uses a 4,096-entry
(16 KiB) stack table with no texture allocation, image copy or per-frame mesh.

Motion tracking, wake centering, sound attack/decay, gyro pulse frequency and
visibility timing keep their existing calculations. Ordinary circle gradients
retain raylib’s straight-RGBA interpolation before premultiplication. Reflection
geometry is cached and its winding corrected so the intended glass highlights
are visible. The new build target is independent of the onroad path renderer.

The normal UI SCons build produces `libsentry_eye_raster`. Source-only previews
without a compatible library retain the previous drawing fallback.

## Benchmark

Measured on Linux x86_64 with Python 3.12.16 and the headless raylib CPU backend.
The comparison uses identical simulated sensor inputs, 60 warmup frames and
240 measured frames per case, alternating old/new drawing order. The baseline
is `456eec7796c28a31b6d6932bc73fafa5efac9ff9`.

Times include black canvas clearing, animation calculations and all eye drawing.
They exclude window presentation, IPC, cameras and recording. These are desktop
rendering measurements, not comma ARM timings or measured battery savings.

| Resolution | State | Before median (ms) | Native median (ms) | Reduction | Before p95 (ms) | Native p95 (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 2160×1080 | quiet | 5.456 | 3.359 | 38.4% | 6.489 | 4.198 |
| 2160×1080 | tracking | 5.342 | 3.265 | 38.9% | 5.957 | 3.785 |
| 2160×1080 | sound | 7.240 | 3.298 | 54.4% | 8.129 | 3.802 |
| 2160×1080 | gyro | 13.635 | 5.105 | 62.6% | 15.031 | 5.979 |
| 2160×1080 | mixed | 14.045 | 5.202 | 63.0% | 15.992 | 6.307 |
| 2160×1080 | fadeout | 7.479 | 3.385 | 54.7% | 8.419 | 3.920 |
| 1080×540 | quiet | 1.552 | 1.031 | 33.6% | 1.888 | 1.227 |
| 1080×540 | tracking | 1.613 | 1.058 | 34.4% | 1.943 | 1.353 |
| 1080×540 | sound | 2.618 | 1.060 | 59.5% | 3.010 | 1.370 |
| 1080×540 | gyro | 4.251 | 1.489 | 65.0% | 6.429 | 2.189 |
| 1080×540 | mixed | 4.268 | 1.502 | 64.8% | 4.749 | 1.740 |
| 1080×540 | fadeout | 2.581 | 1.045 | 59.5% | 4.062 | 1.796 |

The first process-cold frame took 3.862 ms with the native renderer
versus 6.042 ms before. The build used C++17, `-O2 -fPIC -shared`
and strict warning checks. Exact source/library hashes and all measurements are
in [the benchmark data](benchmarks/sentry-eye-native.json).

Reproduce from a checkout with its dependencies and native UI libraries built:

```sh
RAYLIB_BACKEND=headless python tools/benchmark_sentry_eye.py \
  --baseline-ref 456eec7 --output /tmp/sentry-eye-benchmark --images \
  --native-build-description 'UI SCons build, C++17, -O2'
```

The benchmark refuses to measure the new renderer if its native library is
missing or falls back. `--images` saves paired frames for visual inspection.

## Validation

Native contracts cover the brightness profile, continuous bloom, radial symmetry,
clipping, positive/negative padded strides, global display scale, invalid inputs
and ABI fallback. Rendering tests cover tracking, sound/gyro response, hiding and
reflection geometry. The real UI SConscript builds both native drawing targets.
Independent ASan/UBSan checks exercised 12,000 randomized frames and 169 extreme
scale cases, including guard regions and out-of-clip pixels.
