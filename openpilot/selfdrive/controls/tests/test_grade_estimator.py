from dataclasses import replace
import math
import unittest

from openpilot.selfdrive.controls.lib.grade_estimator import GradeEstimator, GradeInputs


def sample(t, grade=0.02, bias=0.03, **kwargs):
  gps_time = math.floor(t + 1e-8)
  values = {"now": t, "v_ego": 30.0, "a_ego": 0.0, "pitch": math.atan(grade) + bias, "pitch_rate": 0.0,
            "mount_pitch": 0.14, "pose_time": t, "pose_valid": True, "gps_time": gps_time, "gps_n": 30.0,
            "gps_e": 0.0, "gps_d": -30.0 * grade, "gps_valid": True, "gps_has_fix": True,
            "gps_speed_accuracy": 0.5}
  values.update(kwargs)
  return GradeInputs(**values)


def run(estimator, start=0.0, duration=20.0, dt=0.05, **kwargs):
  result = estimator.estimate
  for i in range(round(duration / dt)):
    result = estimator.update(sample(start + i * dt, **kwargs))
  return result


class TestGradeEstimator(unittest.TestCase):
  def test_biased_pitch_qualified_using_independent_gps(self):
    estimator = GradeEstimator()
    first = run(estimator, duration=9.0)
    self.assertFalse(first.ready)
    self.assertFalse(first.valid)
    result = run(estimator, start=9.0, duration=12.0)
    self.assertTrue(result.valid)
    self.assertAlmostEqual(result.pitch_bias, 0.03, places=5)
    self.assertAlmostEqual(result.accel, 9.81 * math.sin(math.atan(0.02)), places=5)

  def test_grade_sign_does_not_follow_biased_pitch_sign(self):
    result = run(GradeEstimator(), grade=-0.02, bias=0.04)
    self.assertTrue(result.valid)
    self.assertLess(result.accel, 0)
    self.assertAlmostEqual(result.accel, -0.19616, places=4)

  def test_held_gps_does_not_qualify(self):
    estimator = GradeEstimator()
    for i in range(400):
      # Even a caller repeatedly claiming a new valid event cannot advance sample time.
      result = estimator.update(sample(i * 0.005, gps_time=0.0))
    self.assertFalse(result.ready)
    self.assertLessEqual(result.sample_count, 1)

  def test_bias_tracks_slow_drift(self):
    estimator = GradeEstimator()
    run(estimator, grade=0.0)
    for i in range(6000):
      t = 20.0 + i * 0.05
      bias = 0.03 + 0.008 * i / 6000
      result = estimator.update(sample(t, grade=0.0, bias=bias))
    self.assertTrue(result.valid)
    self.assertLess(abs(result.pitch_bias - bias), 0.0015)
    self.assertLess(abs(result.accel), 0.015)

  def test_bias_is_frozen_during_acceleration(self):
    estimator = GradeEstimator()
    run(estimator, grade=0.0)
    # The causal steady-state detector has a short settling time.
    initial = run(estimator, start=20.0, duration=1.0, grade=0.0, bias=0.04, a_ego=0.5)
    result = run(estimator, start=21.0, duration=8.0, grade=0.0, bias=0.04, a_ego=0.5)
    self.assertEqual(result.pitch_bias, initial.pitch_bias)

  def test_pedals_and_esp_invalidate_and_prevent_learning(self):
    for flag in ("pedals_pressed", "esp_active"):
      with self.subTest(flag=flag):
        estimator = GradeEstimator()
        initial = run(estimator)
        result = estimator.update(sample(20.0, bias=0.05, **{flag: True}))
        self.assertFalse(result.valid)
        self.assertEqual(result.pitch_bias, initial.pitch_bias)
        self.assertEqual(result.accel, initial.accel)

  def test_stale_pose_is_invalid_and_holds_output(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    result = estimator.update(sample(20.0, pose_time=19.0))
    self.assertFalse(result.valid)
    self.assertEqual(result.accel, initial.accel)

  def test_gps_bridge_is_short_then_invalid_then_requalified(self):
    estimator = GradeEstimator()
    run(estimator)
    result = estimator.update(sample(20.7, gps_time=19.0))
    self.assertTrue(result.valid)
    self.assertEqual(result.reason, "gps_bridge")
    result = estimator.update(sample(22.1, gps_time=19.0))
    self.assertFalse(result.valid)
    for i in range(110):
      result = estimator.update(sample(22.2 + i * 0.05, gps_time=19.0))
    self.assertFalse(result.ready)
    result = run(estimator, start=28.0, duration=5.0)
    self.assertFalse(result.ready)
    result = run(estimator, start=33.0, duration=15.0)
    self.assertTrue(result.valid)

  def test_calibration_jump_requires_new_qualification(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    result = estimator.update(sample(20.0, mount_pitch=0.16))
    self.assertFalse(result.ready)
    self.assertFalse(result.valid)
    self.assertEqual(result.accel, initial.accel)
    result = run(estimator, start=20.05, duration=15.0, mount_pitch=0.16)
    self.assertTrue(result.valid)

  def test_nonfinite_or_invalid_inputs_do_not_escape(self):
    cases = [{"pitch": math.nan}, {"pose_valid": False}, {"gps_time": 30.0},
             {"pose_time": 30.0}, {"v_ego": 20.0}]
    for values in cases:
      with self.subTest(values=values):
        estimator = GradeEstimator()
        initial = run(estimator)
        result = estimator.update(sample(20.0, **values))
        self.assertFalse(result.valid)
        self.assertTrue(math.isfinite(result.accel))
        self.assertEqual(result.accel, initial.accel)

  def test_bad_gps_bridge_never_uses_rejected_value_or_refreshes_age(self):
    cases = [{"gps_d": math.inf}, {"gps_speed_accuracy": 0.0}, {"gps_has_fix": False},
             {"gps_valid": False}, {"gps_n": 20.0}, {"gps_d": -10.0}]
    for values in cases:
      with self.subTest(values=values):
        estimator = GradeEstimator()
        initial = run(estimator)
        result = estimator.update(sample(20.0, **values))
        self.assertTrue(result.valid)
        self.assertEqual(result.reason, "gps_bridge")
        self.assertEqual(result.accel, initial.accel)
        self.assertEqual(result.pitch_bias, initial.pitch_bias)
        self.assertEqual(result.gps_accel, initial.gps_accel)
        # Even increasing timestamps on unusable GPS fixes cannot extend this.
        for i in range(50):
          result = estimator.update(sample(20.1 + i * 0.05, **values))
        self.assertFalse(result.valid)

  def test_gps_spike_does_not_change_bias(self):
    estimator = GradeEstimator()
    initial = run(estimator, grade=0.0)
    result = estimator.update(sample(20.0, grade=0.0, gps_d=-2.1))
    self.assertTrue(result.valid)
    self.assertEqual(result.reason, "gps_bridge")
    self.assertEqual(result.pitch_bias, initial.pitch_bias)
    result = estimator.update(sample(21.0, grade=0.0))
    self.assertTrue(result.valid)

  def test_gradual_calibration_change_is_measured_from_learned_epoch(self):
    estimator = GradeEstimator()
    run(estimator)
    reset_seen = False
    for i in range(300):
      t = 20.0 + i * 0.1
      result = estimator.update(sample(t, mount_pitch=0.14 + i * 0.00005))
      reset_seen |= result.reason == "calibration_changed"
    self.assertTrue(reset_seen)
    self.assertFalse(result.ready)
    self.assertFalse(result.valid)

  def test_sustained_disagreement_invalidates(self):
    estimator = GradeEstimator()
    run(estimator, grade=0.0)
    result = run(estimator, start=20.0, duration=4.0, grade=0.0, bias=0.08, a_ego=0.5)
    self.assertFalse(result.valid)
    self.assertEqual(result.reason, "pitch_gps_disagreement")
    # A subsequent GPS dropout cannot bypass the discrepancy already detected.
    result = estimator.update(sample(24.0, grade=0.0, bias=0.08, a_ego=0.5, gps_valid=False))
    self.assertFalse(result.valid)
    self.assertEqual(result.reason, "pitch_gps_disagreement")

  def test_flat_road_qualifies_despite_control_rate_noise(self):
    estimator = GradeEstimator()
    for i in range(1600):
      noise = 1 if i % 2 else -1
      result = estimator.update(sample(i * 0.01, grade=0.0, a_ego=noise * 0.3, pitch_rate=noise * 0.03))
    self.assertTrue(result.ready)
    self.assertTrue(result.valid)
    self.assertAlmostEqual(result.accel, 0.0, places=9)

  def test_sustained_acceleration_cannot_qualify_bias(self):
    result = run(GradeEstimator(), duration=30.0, a_ego=0.5)
    self.assertFalse(result.ready)
    self.assertFalse(result.valid)
    self.assertEqual(result.sample_count, 0)

  def test_isolated_poor_fix_does_not_restart_warmup(self):
    estimator = GradeEstimator()
    for i in range(240):
      t = i * 0.05
      result = estimator.update(sample(t, gps_speed_accuracy=2.0 if int(t) in (4, 8) else 0.5))
    self.assertTrue(result.ready)
    self.assertTrue(result.valid)
    self.assertGreaterEqual(result.sample_count, 8)

  def test_prolonged_fix_gap_cannot_stitch_warmup(self):
    estimator = GradeEstimator()
    for i in range(280):
      t = i * 0.05
      result = estimator.update(sample(t, gps_valid=not 5.0 <= t < 9.0))
    self.assertFalse(result.ready)
    result = run(estimator, start=14.0, duration=10.0)
    self.assertTrue(result.valid)

  def test_inconsistent_bias_observations_do_not_qualify(self):
    estimator = GradeEstimator()
    for i in range(360):
      t = i * 0.05
      result = estimator.update(sample(t, grade=0.0, bias=0.03 + 0.035 * math.sin(t * 0.6)))
    self.assertFalse(result.ready)
    self.assertFalse(result.valid)

  def test_qualified_flat_road_stays_valid_through_hills_and_acceleration(self):
    estimator = GradeEstimator()
    initial = run(estimator, grade=0.0)
    self.assertTrue(initial.valid)
    for i in range(800):
      t = 20.0 + i * 0.05
      # Terrain ramps up and then down; the ongoing speed change only freezes bias learning.
      grade = min(0.02, i * 0.0001) if i < 400 else max(-0.015, 0.02 - (i - 400) * 0.0001)
      result = estimator.update(sample(t, grade=grade, a_ego=0.5, pitch_rate=0.002 if i < 400 else -0.002))
      self.assertTrue(result.valid)
    self.assertAlmostEqual(result.pitch_bias, initial.pitch_bias, places=5)
    self.assertLess(result.accel, -0.13)

  def test_slew_and_acceleration_bounds(self):
    estimator = GradeEstimator()
    previous = 0.0
    previously_valid = False
    for i in range(1000):
      result = estimator.update(sample(i * 0.05, grade=0.07))
      self.assertLessEqual(abs(result.accel), 0.5 + 1e-9)
      if previously_valid and result.valid:
        self.assertLessEqual(abs(result.accel - previous), 0.1 * 0.05 + 1e-9)
      previous = result.accel
      previously_valid = result.valid
    self.assertAlmostEqual(result.accel, 0.5)

  def test_requalification_uses_new_terrain_not_stale_opposite_sign(self):
    estimator = GradeEstimator()
    previous = run(estimator, grade=-0.02)
    self.assertLess(previous.accel, 0)
    for i in range(120):
      invalid = estimator.update(sample(20.0 + i * 0.05, pose_valid=False))
    self.assertFalse(invalid.ready)
    self.assertLess(invalid.accel, 0)
    for i in range(300):
      result = estimator.update(sample(26.0 + i * 0.05, grade=0.03))
      if result.valid:
        self.assertGreater(result.accel, 0.25)
        break
    else:
      self.fail("Estimator did not requalify after fresh steady GPS samples")

  def test_clock_reversal_and_duplicate_time(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    result = estimator.update(sample(19.95))
    self.assertEqual(result.accel, initial.accel)
    result = estimator.update(sample(1.0))
    self.assertFalse(result.ready)
    self.assertFalse(result.valid)
    self.assertEqual(result.reason, "time_reversed")
    result = estimator.update(replace(sample(1.1), now=math.nan))
    self.assertFalse(result.valid)
    self.assertTrue(math.isfinite(result.accel))


if __name__ == "__main__":
  unittest.main()
