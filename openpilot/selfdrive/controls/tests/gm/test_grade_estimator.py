from dataclasses import replace
import math
import unittest

from openpilot.selfdrive.controls.lib.gm.grade_estimator import GradeEstimate, GradeEstimator, GradeInputs


def sample(t, **kwargs):
  values = {"now": t, "v_ego": 30.0, "a_ego": 0.0, "specific_force": 0.4, "pitch_rate": 0.0, "mount_pitch": 0.14,
                "accel_time": t, "gyro_time": t, "car_time": t, "pose_time": t, "pose_valid": True, "imu_valid": True}
  values.update(kwargs)
  return GradeInputs(**values)


def run(estimator, start=10.0, duration=3.0, dt=0.01, **kwargs):
  result = estimator.estimate
  for i in range(round(duration / dt)):
    result = estimator.update(sample(start + i * dt, **kwargs))
  return result


class TestGradeEstimator(unittest.TestCase):
  def test_loss_retention_policy_survives_readiness_reset(self):
    for reason in ("stale_accel", "stale_gyro", "stale_car", "stale_pose", "low_speed",
                   "observation_outlier", "body_motion_transient", "qualifying"):
      self.assertTrue(GradeEstimate(ready=False, reason=reason).retain_on_loss)
    for reason in ("invalid_imu", "invalid_pose", "observation_range", "driver_or_esp", "calibration_changed"):
      self.assertFalse(GradeEstimate(ready=True, reason=reason).retain_on_loss)

  def test_unknown_constant_offset_is_preserved_not_zeroed(self):
    estimator = GradeEstimator()
    early = run(estimator, duration=1.0)
    self.assertFalse(early.valid)
    result = run(estimator, start=11.0, duration=60.0)
    self.assertTrue(result.valid)
    self.assertTrue(result.ready)
    self.assertAlmostEqual(result.accel, 0.4)
    self.assertAlmostEqual(result.raw_accel, 0.4)
    self.assertEqual(result.epoch, 0)

  def test_qualification_uses_sensor_time_and_distinct_samples(self):
    estimator = GradeEstimator()
    for i in range(1000):
      result = estimator.update(sample(10.0 + i * 0.00005, accel_time=10.0))
    self.assertFalse(result.valid)
    self.assertEqual(result.sample_count, 1)
    # Sparse but fresh publications do not amount to continuous observation.
    for i in range(30):
      result = estimator.update(sample(11.0 + i))
    self.assertFalse(result.valid)
    self.assertEqual(result.sample_count, 1)

  def test_hill_changes_preserve_both_signs_and_sustained_offset(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    climb = run(estimator, start=13.0, duration=10.0, specific_force=0.6)
    self.assertAlmostEqual(climb.accel - initial.accel, 0.2, places=5)
    sustained = run(estimator, start=23.0, duration=60.0, specific_force=0.6)
    self.assertAlmostEqual(sustained.accel, 0.6, places=7)
    descent = run(estimator, start=83.0, duration=10.0, specific_force=0.2)
    self.assertAlmostEqual(descent.accel - initial.accel, -0.2, places=5)
    self.assertEqual(descent.epoch, initial.epoch)

  def test_acceleration_and_braking_cancel_when_measurements_align(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    for i in range(2000):
      t = 13.0 + i * 0.01
      acceleration = 1.5 * math.sin(i * 0.01)
      result = estimator.update(sample(t, a_ego=acceleration, specific_force=0.4 + acceleration))
      self.assertTrue(result.valid)
      self.assertAlmostEqual(result.accel, initial.accel, places=12)

  def test_gyro_prediction_tracks_ramp_without_low_pass_delay(self):
    estimator = GradeEstimator()
    run(estimator)
    for i in range(501):
      elapsed = i * 0.01
      result = estimator.update(sample(13.0 + elapsed, specific_force=0.4 + elapsed * 0.04,
                                       pitch_rate=0.04 / estimator.GRAVITY))
    self.assertTrue(result.valid)
    self.assertAlmostEqual(result.accel, 0.6, delta=0.001)

  def test_force_observation_corrects_integrated_gyro_drift(self):
    estimator = GradeEstimator()
    run(estimator)
    result = run(estimator, start=13.0, duration=60.0, pitch_rate=0.002)
    # Complementary feedback bounds a constant gyro bias; it cannot independently
    # identify that bias, but does not accumulate its 1.18 m/s² open-loop error.
    self.assertTrue(result.valid)
    self.assertLess(abs(result.accel - 0.4), 0.015)
    result = run(estimator, start=73.0, duration=6.0)
    self.assertAlmostEqual(result.accel, 0.4, places=5)

  def test_repeated_sample_does_not_integrate_gyro_twice(self):
    estimator = GradeEstimator()
    first = run(estimator)
    result = estimator.update(sample(12.995, accel_time=12.99, pitch_rate=0.05))
    self.assertTrue(result.valid)
    self.assertEqual(result.accel, first.accel)
    self.assertEqual(result.sample_count, first.sample_count)

  def test_nonfinite_or_invalid_inputs_reset_reference_epoch(self):
    cases = [{"specific_force": math.nan}, {"pitch_rate": math.inf}, {"a_ego": math.nan},
             {"v_ego": math.inf}, {"mount_pitch": math.nan}, {"pose_valid": False}, {"imu_valid": False},
             {"accel_time": 14.0}, {"gyro_time": 14.0}, {"car_time": 14.0}, {"pose_time": 14.0}]
    for fields in cases:
      with self.subTest(fields=fields):
        estimator = GradeEstimator()
        initial = run(estimator)
        result = estimator.update(sample(13.0, **fields))
        self.assertFalse(result.valid)
        self.assertFalse(result.ready)
        self.assertEqual(result.epoch, initial.epoch + 1)
        self.assertTrue(math.isfinite(result.accel))
        again = estimator.update(sample(13.01, **fields))
        self.assertEqual(again.epoch, result.epoch)

  def test_driver_and_slip_reset(self):
    cases = [{"pedals_pressed": True}, {"esp_active": True}]
    for fields in cases:
      with self.subTest(fields=fields):
        estimator = GradeEstimator()
        initial = run(estimator)
        rejected = estimator.update(sample(13.0, **fields))
        self.assertFalse(rejected.valid)
        self.assertFalse(rejected.ready)
        self.assertGreater(rejected.epoch, initial.epoch)
        recovering = run(estimator, start=13.01, duration=1.0)
        self.assertFalse(recovering.valid)
        recovered = run(estimator, start=14.01, duration=2.0)
        self.assertTrue(recovered.valid)

  def test_qualified_body_motion_rejects_samples_and_requalifies_same_reference(self):
    for fields in ({"pitch_rate": 0.101}, {"a_ego": 3.1, "specific_force": 3.5}):
      with self.subTest(fields=fields):
        estimator = GradeEstimator()
        initial = run(estimator)
        for i in range(11):
          rejected = estimator.update(sample(13.0 + i * .01, **fields))
          self.assertFalse(rejected.valid)
          self.assertFalse(rejected.ready)
          self.assertTrue(rejected.retain_on_loss)
          self.assertEqual(rejected.reason, "body_motion_transient")
          self.assertEqual(rejected.epoch, initial.epoch)
          self.assertEqual(rejected.accel, initial.accel)
          self.assertEqual(rejected.sample_count, 0)
        clean = run(estimator, start=13.11, duration=2.0, specific_force=.7)
        self.assertFalse(clean.valid)
        self.assertEqual(clean.epoch, initial.epoch)
        recovered = estimator.update(sample(15.12, specific_force=.7))
        self.assertTrue(recovered.valid)
        self.assertEqual(recovered.epoch, initial.epoch)
        self.assertAlmostEqual(recovered.accel, .7)

  def test_body_motion_with_trailing_outlier_requires_continuous_requalification(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    # Recorded pattern: brief motion, two high but in-range samples, then an
    # outlier. Neither intermediate acceptance nor filter reset renews the lease.
    run(estimator, start=13.0, duration=.11, pitch_rate=.106)
    run(estimator, start=13.11, duration=.02, specific_force=1.4)
    rejected = estimator.update(sample(13.13, specific_force=2.4))
    self.assertEqual(rejected.reason, "observation_outlier")
    self.assertFalse(rejected.ready)
    self.assertEqual(rejected.sample_count, 0)
    self.assertEqual(rejected.epoch, initial.epoch)
    self.assertTrue(rejected.retain_on_loss)
    early = run(estimator, start=13.14, duration=2.0, specific_force=.7)
    self.assertFalse(early.valid)
    recovered = estimator.update(sample(15.15, specific_force=.7))
    self.assertTrue(recovered.valid)
    self.assertEqual(recovered.epoch, initial.epoch)
    self.assertAlmostEqual(recovered.accel, .7)

  def test_body_episode_deadline_is_fixed_through_clean_samples(self):
    for fields, reason in (({"pitch_rate": .106}, "body_motion"), ({"specific_force": 2.4}, "observation_range")):
      with self.subTest(reason=reason):
        estimator = GradeEstimator()
        initial = run(estimator, start=13., duration=3.)
        estimator.update(sample(16., pitch_rate=.106))
        run(estimator, start=16.01, duration=.24)
        boundary = estimator.update(sample(16.25, **fields))
        self.assertEqual(boundary.epoch, initial.epoch)
        self.assertTrue(boundary.retain_on_loss)
        late = estimator.update(sample(16.250001, **fields))
        self.assertEqual(late.reason, reason)
        self.assertEqual(late.epoch, initial.epoch + 1)
        self.assertFalse(late.retain_on_loss)

  def test_prior_isolated_outliers_do_not_consume_body_episode_budget(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    estimator.update(sample(13., specific_force=2.4))
    run(estimator, start=13.01, duration=.13)
    run(estimator, start=13.14, duration=.04, specific_force=2.4)
    run(estimator, start=13.18, duration=.06)
    body = run(estimator, start=13.24, duration=.12, pitch_rate=.106)
    self.assertEqual(body.reason, "body_motion_transient")
    self.assertEqual(body.epoch, initial.epoch)
    trailing = estimator.update(sample(13.37, specific_force=2.4))
    self.assertEqual(trailing.reason, "observation_outlier")
    self.assertEqual(trailing.epoch, initial.epoch)
    recovered = run(estimator, start=13.38, duration=3.)
    self.assertTrue(recovered.valid)
    self.assertEqual(recovered.epoch, initial.epoch)

  def test_alternating_motion_and_clean_samples_cannot_extend_episode(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    estimator.update(sample(13., pitch_rate=.106))
    for i in range(1, 27):
      fields = {"pitch_rate": .106} if i % 2 == 0 else {}
      result = estimator.update(sample(13. + i * .01, **fields))
      self.assertFalse(result.valid)
    self.assertEqual(result.reason, "body_motion")
    self.assertEqual(result.epoch, initial.epoch + 1)
    self.assertFalse(result.retain_on_loss)

  def test_unqualified_body_motion_cannot_borrow_a_reference(self):
    for duration in (0., 1.):
      estimator = GradeEstimator()
      initial = run(estimator, duration=duration)
      rejected = estimator.update(sample(11., pitch_rate=.106))
      self.assertEqual(rejected.reason, "body_motion")
      self.assertFalse(rejected.retain_on_loss)
      self.assertEqual(rejected.epoch, initial.epoch + (duration > 0))

  def test_hard_faults_override_body_episode_and_recovery(self):
    cases = [({"specific_force": math.nan}, "invalid_imu"), ({"imu_valid": False}, "invalid_imu"),
             ({"a_ego": math.nan}, "invalid_car"), ({"v_ego": math.inf}, "invalid_car"),
             ({"pose_valid": False}, "invalid_pose"), ({"mount_pitch": .151}, "calibration_changed"),
             ({"pedals_pressed": True}, "driver_or_esp"), ({"esp_active": True}, "driver_or_esp"),
             ({"accel_time": 14.}, "invalid_imu"), ({"gyro_time": 14.}, "invalid_imu"),
             ({"car_time": 14.}, "invalid_car"), ({"pose_time": 14.}, "invalid_pose"),
             ({"now": 12.98}, "time_reversed"), ({"now": math.nan}, "invalid_time")]
    for recovering in (False, True):
      for fields, reason in cases:
        with self.subTest(recovering=recovering, reason=reason):
          estimator = GradeEstimator()
          initial = run(estimator)
          estimator.update(sample(13., pitch_rate=.106))
          if recovering:
            run(estimator, start=13.01, duration=.2)
          fault = estimator.update(replace(sample(13.22), **fields))
          self.assertEqual(fault.reason, reason)
          self.assertEqual(fault.epoch, initial.epoch + 1)
          self.assertFalse(fault.retain_on_loss)

  def test_body_recovery_preserves_sensor_ordering_anchors(self):
    for sensor, reason in (("accel_time", "accel_reordered"), ("gyro_time", "gyro_reordered")):
      for gap in (None, "low_speed", "stale_pose"):
        with self.subTest(sensor=sensor, gap=gap):
          estimator = GradeEstimator()
          initial = run(estimator)
          estimator.update(sample(13., pitch_rate=.106))
          anchor = 13.
          if gap:
            estimator.update(sample(13.01))
            anchor = 13.01
            fields = {"v_ego": 24.} if gap == "low_speed" else {"pose_time": 12.5}
            estimator.update(sample(13.02, **fields))
          rejected = estimator.update(sample(13.03, **{sensor: anchor-.001}))
          self.assertEqual(rejected.reason, reason)
          self.assertEqual(rejected.epoch, initial.epoch + 1)

  def test_body_recovery_repeated_sample_cannot_start_or_complete_qualification(self):
    estimator = GradeEstimator()
    run(estimator)
    estimator.update(sample(13., pitch_rate=.106, specific_force=1.8))
    for i in range(5):
      result = estimator.update(sample(13.01+i*.01, accel_time=13., specific_force=1.8))
      self.assertEqual(result.sample_count, 0)
      self.assertFalse(result.valid)
      self.assertEqual(result.accel, .4)
    result = estimator.update(sample(13.06))
    self.assertEqual(result.sample_count, 1)
    for i in range(50):
      result = estimator.update(sample(13.06+i*.001, accel_time=13.06))
      self.assertEqual(result.sample_count, 1)
      self.assertFalse(result.valid)

  def test_body_episode_survives_soft_outage_until_requalification(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    estimator.update(sample(13., pitch_rate=.106))
    lost = run(estimator, start=13.01, duration=3., v_ego=24.)
    self.assertEqual(lost.epoch, initial.epoch)
    fault = estimator.update(sample(16.02, pitch_rate=.106))
    self.assertEqual(fault.reason, "body_motion")
    self.assertEqual(fault.epoch, initial.epoch + 1)

  def test_successful_body_recovery_allows_a_new_bounded_episode(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    for start in (13., 17., 21.):
      rejected = estimator.update(sample(start, pitch_rate=.106))
      self.assertEqual(rejected.reason, "body_motion_transient")
      self.assertEqual(rejected.epoch, initial.epoch)
      recovered = run(estimator, start=start+.01, duration=3.)
      self.assertTrue(recovered.valid)
      self.assertEqual(recovered.epoch, initial.epoch)

  def test_isolated_vibration_outlier_is_skipped_without_relearning_reference(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    for i in range(5):
      outlier = estimator.update(sample(13.0 + i * 0.01, specific_force=2.5))
      self.assertFalse(outlier.valid)
      self.assertTrue(outlier.ready)
      self.assertEqual(outlier.reason, "observation_outlier")
      self.assertEqual(outlier.accel, initial.accel)
      self.assertEqual(outlier.raw_accel, 2.5)
      self.assertEqual(outlier.sample_count, initial.sample_count)
      self.assertEqual(outlier.epoch, initial.epoch)
    recovered = estimator.update(sample(13.05))
    self.assertTrue(recovered.valid)
    self.assertEqual(recovered.epoch, initial.epoch)
    self.assertAlmostEqual(recovered.accel, initial.accel)

  def test_sustained_outliers_or_unqualified_outlier_reset(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    result = run(estimator, start=13.0, duration=0.3, specific_force=2.5)
    self.assertFalse(result.valid)
    self.assertFalse(result.ready)
    self.assertEqual(result.reason, "observation_range")
    self.assertEqual(result.epoch, initial.epoch + 1)
    self.assertFalse(run(estimator, start=13.3, duration=1.0).valid)
    result = estimator.update(sample(14.3, specific_force=-2.5))
    self.assertEqual(result.reason, "observation_range")
    self.assertEqual(result.sample_count, 0)

  def test_short_stale_inputs_invalidate_but_preserve_reference(self):
    cases = [("accel_time", "stale_accel"), ("gyro_time", "stale_gyro"),
             ("car_time", "stale_car"), ("pose_time", "stale_pose")]
    for field, reason in cases:
      with self.subTest(field=field):
        estimator = GradeEstimator()
        initial = run(estimator)
        stale = estimator.update(sample(13.4, **{field: 12.99}))
        self.assertFalse(stale.valid)
        self.assertTrue(stale.ready)
        self.assertEqual(stale.reason, reason)
        self.assertEqual(stale.epoch, initial.epoch)
        recovered = estimator.update(sample(13.41))
        self.assertTrue(recovered.valid)
        self.assertEqual(recovered.epoch, initial.epoch)

  def test_long_outage_requalifies_without_changing_reference_epoch(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    for i in range(240):
      result = estimator.update(sample(13.0 + i * 0.01, accel_time=12.99))
    self.assertFalse(result.valid)
    self.assertFalse(result.ready)
    self.assertEqual(result.epoch, initial.epoch)
    early = run(estimator, start=15.4, duration=1.0, specific_force=0.8)
    self.assertFalse(early.valid)
    self.assertTrue(early.retain_on_loss)
    self.assertEqual(early.epoch, initial.epoch)
    result = run(estimator, start=16.4, duration=2.0, specific_force=0.8)
    self.assertTrue(result.valid)
    self.assertAlmostEqual(result.accel, 0.8)
    self.assertEqual(result.epoch, initial.epoch)

  def test_missing_control_updates_requalify_without_changing_reference_epoch(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    result = estimator.update(sample(16.0, specific_force=0.8))
    self.assertFalse(result.valid)
    self.assertEqual(result.epoch, initial.epoch)
    self.assertTrue(result.retain_on_loss)
    self.assertAlmostEqual(result.accel, 0.8)

  def test_low_speed_restarts_qualification_without_changing_reference_epoch(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    short = run(estimator, start=13.0, duration=0.5, v_ego=24.0)
    self.assertFalse(short.valid)
    self.assertTrue(short.ready)
    self.assertEqual(short.epoch, initial.epoch)
    long = run(estimator, start=13.5, duration=2.0, v_ego=24.0)
    self.assertFalse(long.ready)
    self.assertEqual(long.epoch, initial.epoch)

  def test_hard_fault_after_soft_reset_invalidates_reference_once(self):
    for gap in ({"v_ego": 24.0}, {"accel_time": 12.99}):
      with self.subTest(gap=gap):
        estimator = GradeEstimator()
        initial = run(estimator)
        lost = run(estimator, start=13.0, duration=3.0, **gap)
        self.assertFalse(lost.ready)
        self.assertEqual(lost.epoch, initial.epoch)
        self.assertEqual(lost.sample_count, 0)
        rejected = estimator.update(sample(16.0, imu_valid=False))
        self.assertEqual(rejected.epoch, initial.epoch + 1)
        self.assertFalse(rejected.retain_on_loss)
        repeated = estimator.update(sample(16.01, imu_valid=False))
        self.assertEqual(repeated.epoch, rejected.epoch)
        recovering = run(estimator, start=16.02, duration=1.0)
        self.assertFalse(recovering.valid)
        self.assertEqual(recovering.epoch, rejected.epoch)

  def test_mount_anchor_survives_soft_reset(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    lost = run(estimator, start=13.0, duration=3.0, v_ego=24.0, mount_pitch=0.146)
    self.assertFalse(lost.ready)
    self.assertEqual(lost.epoch, initial.epoch)
    # Only 0.005 rad from the last sample, but 0.011 from the original mount.
    changed = estimator.update(sample(16.0, mount_pitch=0.151))
    self.assertEqual(changed.reason, "calibration_changed")
    self.assertEqual(changed.epoch, initial.epoch + 1)
    self.assertFalse(changed.valid)

  def test_mount_change_uses_original_epoch_not_previous_sample(self):
    estimator = GradeEstimator()
    initial = run(estimator)
    seen = None
    for i in range(301):
      result = estimator.update(sample(13.0 + i * 0.01, mount_pitch=0.14 + i * 0.00005))
      if result.reason == "calibration_changed":
        seen = result
        break
    self.assertIsNotNone(seen)
    self.assertFalse(seen.valid)
    self.assertFalse(seen.ready)
    self.assertEqual(seen.epoch, initial.epoch + 1)

  def test_reordered_sensor_or_clock_resets(self):
    for fields, reason in [({"accel_time": 12.98}, "accel_reordered"),
                            ({"gyro_time": 12.98}, "gyro_reordered"),
                            ({"now": 12.98}, "time_reversed"),
                            ({"now": math.nan}, "invalid_time")]:
      with self.subTest(reason=reason):
        estimator = GradeEstimator()
        initial = run(estimator)
        result = estimator.update(replace(sample(13.0), **fields))
        self.assertFalse(result.valid)
        self.assertFalse(result.ready)
        self.assertEqual(result.reason, reason)
        self.assertEqual(result.epoch, initial.epoch + 1)


if __name__ == "__main__":
  unittest.main()
