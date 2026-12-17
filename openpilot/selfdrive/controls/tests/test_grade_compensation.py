import math
import random
import unittest

from opendbc.car.structs import car
from openpilot.selfdrive.controls.lib.grade_compensation import GradeCompensation
from openpilot.selfdrive.controls.lib.grade_estimator import GradeEstimator, GradeInputs
from openpilot.selfdrive.controls.lib.grade_longcontrol import GradeLongControl
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState


class TestGradeCompensation(unittest.TestCase):
  def control(self, ki=0.0):
    cp = car.CarParams.new_message()
    cp.longitudinalTuning.kiBP = [0.0]
    cp.longitudinalTuning.kiV = [ki]
    cp.stopAccel = -0.39
    cs = car.CarState.new_message()
    cs.vEgo = 33.0
    return GradeLongControl(cp), cs

  @staticmethod
  def tick(control, cs, *, enabled=True, valid=True, observation=0.32, epoch=0,
           active=True, stop=False, target=0.0, retain=False):
    return control.update(active, cs, target, stop, (-4.0, 2.0), grade_enabled=enabled,
                          grade_valid=valid, grade_accel=observation, grade_epoch=epoch, grade_retain_on_loss=retain)

  def acquire(self, control, cs, observation=0.32, epoch=0):
    for _ in range(700):
      self.tick(control, cs, observation=observation, epoch=epoch)

  def hill(self, control, cs, observation=0.52, epoch=0):
    for _ in range(1000):
      self.tick(control, cs, observation=observation, epoch=epoch)

  def sensor_ticks(self, estimator, control, cs, start, duration, observation, *, speed=33.0, **overrides):
    previous = control.last_output_accel + control.grade_accel
    result = estimator.estimate
    for i in range(round(duration / 0.01)):
      t = round(start + i * 0.01, 9)
      cs.vEgo = speed
      fields = {"now": t, "v_ego": speed, "a_ego": cs.aEgo, "specific_force": observation, "pitch_rate": 0.0,
                "mount_pitch": 0.14, "accel_time": t, "gyro_time": t, "car_time": t, "pose_time": t,
                "pose_valid": True, "imu_valid": True}
      fields.update(overrides)
      result = estimator.update(GradeInputs(**fields))
      out = self.tick(control, cs, valid=result.valid, observation=result.accel, epoch=result.epoch,
                      retain=result.retain_on_loss)
      total = out + control.grade_accel
      self.assertLessEqual(abs(total - previous), 0.001000001)
      previous = total
    return round(start + duration, 9), result

  def test_disabled_matches_baseline(self):
    shadow, cs = self.control(0.001875)
    baseline = LongControl(shadow.CP)
    for i in range(2500):
      cs.aEgo = math.sin(i * 0.01) * 0.2
      active, stop = i < 1500, 1000 <= i < 1500
      expected = baseline.update(active, cs, 0.1, stop, (-4.0, 2.0))
      actual = self.tick(shadow, cs, enabled=False, valid=i % 31 != 0,
                         observation=math.sin(i), epoch=i // 400, active=active, stop=stop, target=0.1)
      self.assertEqual(actual, expected)
      self.assertEqual(shadow.pid.i, baseline.pid.i)
      self.assertEqual(shadow.grade_accel, 0.0)

  def test_disabled_repeated_engagement_and_stopping_match_upstream(self):
    wrapper, cs = self.control(0.001875)
    baseline = LongControl(wrapper.CP)
    for i in range(5000):
      phase = i % 1000
      active, stopping = phase < 900, 500 <= phase < 750
      cs.aEgo = math.sin(i * 0.03) * 2.0
      cs.brakePressed = 600 <= phase < 800
      cs.cruiseState.standstill = 650 <= phase < 825
      target = math.cos(i * 0.02) * 3.0
      limits = (-1.0, 0.8) if i < 2500 else (-3.0, 1.5)
      expected = baseline.update(active, cs, target, stopping, limits)
      actual = wrapper.update(active, cs, target, stopping, limits, grade_enabled=False,
                              grade_valid=True, grade_accel=0.7, grade_epoch=i // 250)
      self.assertEqual(actual, expected)
      self.assertEqual(wrapper.pid.i, baseline.pid.i)
      self.assertEqual(wrapper.long_control_state, baseline.long_control_state)
      self.assertEqual(wrapper.grade_accel, 0.0)

  def test_first_hill_preserves_untracked_integral_and_blends_from_zero(self):
    for initial_i in (-0.1, 0.0, 0.12, 0.3):
      control, cs = self.control(0.001875)
      self.tick(control, cs, valid=False)
      control.pid.i = initial_i
      expected = 0.0
      for frame in range(1, 501):
        out = self.tick(control, cs, observation=0.6)
        self.assertEqual(out, initial_i)
        # The output slew limit still applies while the blend is ramping.
        expected = min(expected + 0.001, min(0.001 * frame, 0.28) * frame / 500)
        self.assertAlmostEqual(control.grade_accel, expected)
        self.assertEqual(control.pid.i, initial_i)
      self.assertAlmostEqual(control.grade_accel, 0.28)
      self.assertEqual(control.grade_compensation.reference, 0.32)

  def test_half_second_smoothing_reseeds_after_a_gap_without_rezeroing(self):
    for dt in (0.01, 0.05):
      comp = GradeCompensation(dt)
      comp.update(enabled=True, available=True, accel=0.32, speed=30.0)
      for i in range(1, round(1.0 / dt) + 1):
        comp.update(enabled=True, available=True, accel=0.52, speed=30.0)
        expected = 0.2 * (1.0 - (0.5 / (0.5 + dt)) ** i)
        self.assertAlmostEqual(comp.relative_accel, expected)
      gap = comp.update(enabled=True, available=False, accel=1.0, speed=30.0, retain_on_loss=True)
      comp.feedback_integral(gap.integral_transfer)
      self.assertIsNone(comp.filtered_accel)
      comp.update(enabled=True, available=True, accel=0.12, speed=30.0)
      self.assertAlmostEqual(comp.relative_accel, -0.2)
      self.assertEqual(comp.reference, 0.32)

  def test_reference_subtraction_precedes_output_bound(self):
    control, cs = self.control()
    self.acquire(control, cs, observation=0.7)
    self.assertAlmostEqual(control.grade_accel, 0.38)
    self.hill(control, cs, observation=0.12)
    self.assertAlmostEqual(control.grade_accel, -0.2)
    self.assertEqual(control.grade_compensation.reference, 0.32)

  def test_relative_delta_saturates_both_directions(self):
    control, cs = self.control()
    self.acquire(control, cs)
    for observation, expected in ((1.5, 0.5), (-1.5, -0.5)):
      for _ in range(1200):
        self.tick(control, cs, observation=observation)
      self.assertAlmostEqual(control.grade_accel, expected)
      self.assertAlmostEqual(control.grade_compensation.relative_accel, expected)

  def test_reference_does_not_learn_away_a_sustained_hill(self):
    control, cs = self.control(0.001875)
    self.acquire(control, cs)
    for _ in range(10000):
      self.tick(control, cs, observation=0.52)
    self.assertAlmostEqual(control.grade_accel, 0.2)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    self.assertEqual(control.pid.i, 0.0)

  def test_ideal_plant_ramp_tracks_with_half_second_lag(self):
    control, cs = self.control(0.001875)
    self.tick(control, cs, valid=False)
    control.pid.i = 0.1  # Baseline drag, with the first hill supplied by grade compensation.
    self.acquire(control, cs, observation=0.52)
    actual_a = 0.0
    max_error = 0.0
    for i in range(3000):
      true_grade = 0.2 + 0.2 * min(i / 1000.0, 1.0)
      cs.aEgo = float(actual_a)
      out = self.tick(control, cs, observation=0.32 + true_grade)
      # Ideal component plant; no stock-planner or vehicle-speed claim.
      actual_a = float(out + control.grade_accel - 0.1 - true_grade)
      max_error = max(max_error, abs(actual_a))
    # A 0.02 m/s³ ramp lags by at most 0.5 s * 0.02 m/s³.
    self.assertLessEqual(max_error, 0.01)
    self.assertAlmostEqual(control.pid.i, 0.1, delta=0.0002)
    self.assertAlmostEqual(control.grade_accel, 0.4)

  def test_same_epoch_dropout_and_recovery_preserve_total_force(self):
    control, cs = self.control()
    self.acquire(control, cs)
    self.hill(control, cs)
    control.pid.i = 0.12
    for valid in [False] * 150 + [True] * 600:
      out = self.tick(control, cs, valid=valid, observation=0.52, retain=not valid)
      self.assertAlmostEqual(out + control.grade_accel, 0.32)
    self.assertAlmostEqual(control.pid.i, 0.12)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)

  def test_changed_terrain_recovery_repays_old_credit(self):
    control, cs = self.control()
    self.acquire(control, cs)
    self.hill(control, cs)
    control.pid.i = 0.1
    for _ in range(600):
      self.tick(control, cs, valid=False, retain=True)
    self.assertAlmostEqual(control.pid.i, 0.3)
    self.hill(control, cs, observation=0.22)
    self.assertAlmostEqual(control.pid.i, 0.1)
    self.assertAlmostEqual(control.grade_accel, -0.1)

  def test_sensor_recovery_preserves_reference_and_repays_credit_across_repeated_gaps(self):
    estimator = GradeEstimator()
    control, cs = self.control()
    self.tick(control, cs, valid=False)
    control.pid.i = 0.12
    self.tick(control, cs, valid=False, retain=True)
    t, initial = self.sensor_ticks(estimator, control, cs, 10.0, 3.0, 0.32)
    self.assertTrue(initial.valid)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    t, _ = self.sensor_ticks(estimator, control, cs, t, 10.0, 0.52)
    self.assertAlmostEqual(control.grade_accel, 0.2, places=5)
    for gap, observation in (("low_speed", 0.12), ("stale_accel", 0.52), ("low_speed", 0.32)):
      with self.subTest(gap=gap, observation=observation):
        old_total = control.last_output_accel + control.grade_accel
        options = {"speed": 24.9} if gap == "low_speed" else {"accel_time": t - 0.01}
        t, lost = self.sensor_ticks(estimator, control, cs, t, 3.0, observation, **options)
        self.assertFalse(lost.ready)
        self.assertEqual(lost.epoch, initial.epoch)
        self.assertEqual(control.grade_compensation.reference, 0.32)
        self.assertAlmostEqual(control.last_output_accel + control.grade_accel, old_total, places=8)
        # Requalification must retain the handoff; it cannot erase the credit
        # just because sample_count/readiness restarted during the outage.
        t, qualifying = self.sensor_ticks(estimator, control, cs, t, 1.0, observation)
        self.assertFalse(qualifying.valid)
        self.assertTrue(qualifying.retain_on_loss)
        self.assertAlmostEqual(control.last_output_accel + control.grade_accel, old_total, places=8)
        t, recovered = self.sensor_ticks(estimator, control, cs, t, 12.0, observation)
        self.assertTrue(recovered.valid)
        self.assertEqual(recovered.epoch, initial.epoch)
        self.assertEqual(control.grade_compensation.reference, 0.32)
        self.assertAlmostEqual(control.grade_accel, observation - 0.32, places=6)
        self.assertAlmostEqual(control.pid.i, 0.12, places=8)
        self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0, places=8)

  def test_hard_fault_drains_rejected_force_before_blending_opposite_hill(self):
    control, cs = self.control()
    self.acquire(control, cs)
    self.hill(control, cs, observation=0.62)
    control.pid.i = 0.1
    for _ in range(100):
      self.tick(control, cs, valid=False, retain=True)
    previous = control.last_output_accel + control.grade_accel
    for frame in range(1000):
      out = self.tick(control, cs, epoch=1, observation=0.12)
      self.assertEqual(control.grade_compensation.reference, 0.32)
      if frame < 299:
        self.assertIsNone(control.grade_compensation.filtered_accel)
        self.assertGreaterEqual(control.grade_accel, 0.0)
      total = out + control.grade_accel
      self.assertLessEqual(abs(total - previous), 0.001000001)
      previous = total
    self.assertAlmostEqual(control.pid.i, 0.1)
    self.assertAlmostEqual(control.grade_accel, -0.2)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)

  def test_body_outlier_requalification_retains_reference_and_repays_only_owned_force(self):
    estimator = GradeEstimator()
    control, cs = self.control()
    self.tick(control, cs, valid=False)
    control.pid.i = 0.12
    self.tick(control, cs, valid=False, retain=True)
    t, initial = self.sensor_ticks(estimator, control, cs, 10.0, 3.0, 0.32)
    for observation in (0.52, 0.12, 0.62, 0.52):
      with self.subTest(observation=observation):
        t, _ = self.sensor_ticks(estimator, control, cs, t, 12.0, observation)
        old_total = control.last_output_accel + control.grade_accel
        t, body = self.sensor_ticks(estimator, control, cs, t, 0.11, 1.8, pitch_rate=0.106)
        self.assertEqual(body.reason, "body_motion_transient")
        self.assertEqual(body.epoch, initial.epoch)
        t, _ = self.sensor_ticks(estimator, control, cs, t, 0.02, 1.4)
        t, outlier = self.sensor_ticks(estimator, control, cs, t, 0.01, 2.4)
        self.assertEqual(outlier.reason, "observation_outlier")
        t, qualifying = self.sensor_ticks(estimator, control, cs, t, 2.0, observation)
        self.assertFalse(qualifying.valid)
        self.assertEqual(qualifying.epoch, initial.epoch)
        self.assertEqual(control.grade_compensation.reference, 0.32)
        self.assertAlmostEqual(control.last_output_accel + control.grade_accel, old_total, places=8)
        self.assertAlmostEqual(control.pid.i - 0.12, control.grade_compensation.integral_credit, places=8)
        self.assertLessEqual(abs(control.grade_compensation.integral_credit), 0.5)
        t, recovered = self.sensor_ticks(estimator, control, cs, t, 12.0, observation)
        self.assertTrue(recovered.valid)
        self.assertEqual(recovered.epoch, initial.epoch)
        self.assertEqual(control.grade_compensation.reference, 0.32)
        self.assertAlmostEqual(control.grade_accel, observation - 0.32, places=6)
        self.assertAlmostEqual(control.pid.i, 0.12, places=8)
        self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0, places=8)

  def test_hard_fault_during_body_recovery_drains_owned_force_below_speed_gate(self):
    estimator = GradeEstimator()
    control, cs = self.control()
    self.tick(control, cs, valid=False)
    control.pid.i = 0.12
    self.tick(control, cs, valid=False, retain=True)
    t, initial = self.sensor_ticks(estimator, control, cs, 10.0, 3.0, 0.32)
    t, _ = self.sensor_ticks(estimator, control, cs, t, 12.0, 0.52)
    t, body = self.sensor_ticks(estimator, control, cs, t, 0.11, 1.8, pitch_rate=0.106)
    self.assertEqual(body.reason, "body_motion_transient")
    t, _ = self.sensor_ticks(estimator, control, cs, t, 1.0, 0.52, speed=24.9)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.2, places=6)
    self.assertAlmostEqual(control.pid.i, 0.32, places=6)
    t, fault = self.sensor_ticks(estimator, control, cs, t, 0.01, 0.52, speed=24.9, imu_valid=False)
    self.assertEqual(fault.epoch, initial.epoch + 1)
    self.assertFalse(fault.retain_on_loss)
    self.assertEqual(control.grade_accel, 0.0)
    self.assertIsNone(control.grade_compensation.filtered_accel)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    t, _ = self.sensor_ticks(estimator, control, cs, t, 4.0, 0.52, speed=24.9)
    self.assertAlmostEqual(control.pid.i, 0.12, places=8)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0, places=8)
    _, recovered = self.sensor_ticks(estimator, control, cs, t, 9.0, 0.8)
    self.assertTrue(recovered.valid)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    self.assertAlmostEqual(control.grade_accel, 0.48)

  def test_speed_gate_and_same_epoch_reentry(self):
    control, cs = self.control()
    self.acquire(control, cs)
    self.hill(control, cs, observation=0.12)
    control.pid.i = 0.12
    cs.vEgo = 24.99
    out = self.tick(control, cs, valid=False, retain=True)
    self.assertEqual(control.grade_accel, 0.0)
    self.assertAlmostEqual(out, -0.08)
    cs.vEgo = 25.0
    for _ in range(600):
      out = self.tick(control, cs, observation=0.12)
      self.assertAlmostEqual(out + control.grade_accel, -0.08)

  def test_hard_fault_during_low_speed_drains_credit_without_rezeroing(self):
    estimator = GradeEstimator()
    control, cs = self.control()
    self.tick(control, cs, valid=False)
    control.pid.i = 0.12
    self.tick(control, cs, valid=False, retain=True)
    t, initial = self.sensor_ticks(estimator, control, cs, 10.0, 3.0, 0.32)
    t, _ = self.sensor_ticks(estimator, control, cs, t, 10.0, 0.62)
    t, lost = self.sensor_ticks(estimator, control, cs, t, 3.0, 0.62, speed=24.9)
    self.assertFalse(lost.ready)
    self.assertEqual(lost.epoch, initial.epoch)
    self.assertAlmostEqual(control.pid.i, 0.42, places=5)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.3, places=5)
    t, rejected = self.sensor_ticks(estimator, control, cs, t, 0.01, 0.62, speed=24.9, imu_valid=False)
    self.assertEqual(rejected.epoch, initial.epoch + 1)
    self.assertIsNone(control.grade_compensation.filtered_accel)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    # Subsequent low_speed frames advertise trusted retention again. A pending
    # hard rejection must still drain the owned credit below the actuator gate.
    t, _ = self.sensor_ticks(estimator, control, cs, t, 4.0, 0.62, speed=24.9)
    self.assertEqual(control.grade_accel, 0.0)
    self.assertAlmostEqual(control.pid.i, 0.12, places=8)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0, places=8)
    self.assertIsNone(control.grade_compensation.filtered_accel)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    _, recovered = self.sensor_ticks(estimator, control, cs, t, 9.0, 0.8)
    self.assertTrue(recovered.valid)
    self.assertEqual(recovered.epoch, rejected.epoch)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    self.assertAlmostEqual(control.pid.i, 0.12, places=8)
    self.assertAlmostEqual(control.grade_accel, 0.48)

  def test_clipped_credit_tracks_only_actual_transfer(self):
    control, cs = self.control()
    self.acquire(control, cs)
    self.hill(control, cs, observation=0.9)
    control.pid.i = 1.99
    for _ in range(600):
      self.tick(control, cs, valid=False, retain=True)
    self.assertAlmostEqual(control.pid.i, 2.0)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.01)
    self.hill(control, cs, observation=0.9)
    self.assertAlmostEqual(control.pid.i, 1.99)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)

  def test_hard_epoch_change_with_clipped_transfer_drains_only_actual_credit(self):
    control, cs = self.control()
    self.acquire(control, cs)
    self.hill(control, cs, observation=0.9)
    control.pid.i = 1.99
    cs.vEgo = 24.9
    self.tick(control, cs, valid=False, retain=True)
    self.assertAlmostEqual(control.pid.i, 2.0)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.01)
    # Epoch invalidation wins over a soft reason from a later frame. It must not
    # adopt clipped force or subtract the 0.49 which never reached the integral.
    for _ in range(30):
      self.tick(control, cs, valid=False, epoch=1, retain=True)
    self.assertAlmostEqual(control.pid.i, 1.99)
    self.assertEqual(control.grade_accel, 0.0)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)
    cs.vEgo = 33.0
    self.acquire(control, cs, observation=0.9, epoch=1)
    self.assertAlmostEqual(control.pid.i, 1.99)
    self.assertAlmostEqual(control.grade_accel, 0.5)

  def test_feedback_reduces_credit_before_recovery(self):
    control, cs = self.control(0.05)
    self.acquire(control, cs)
    self.hill(control, cs)
    control.pid.i = 0.1
    for _ in range(600):
      self.tick(control, cs, valid=False, retain=True)
    cs.aEgo = 1.0
    for _ in range(200):
      self.tick(control, cs, valid=False, retain=True)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.1)
    cs.aEgo = 0.0
    self.hill(control, cs, observation=0.22)
    self.assertAlmostEqual(control.pid.i, 0.1)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)

  def test_stopping_and_disengagement_clear_filter_and_keep_fixed_reference(self):
    for stopping in (True, False):
      control, cs = self.control()
      self.acquire(control, cs)
      self.hill(control, cs)
      self.tick(control, cs, active=stopping, stop=stopping)
      self.assertEqual(control.grade_accel, 0.0)
      self.assertEqual(control.pid.i, 0.0)
      self.assertIsNone(control.grade_compensation.filtered_accel)
      self.assertEqual(control.grade_compensation.reference, 0.32)
      self.assertEqual(control.long_control_state, LongCtrlState.stopping if stopping else LongCtrlState.off)
      self.acquire(control, cs, observation=0.9)
      self.assertAlmostEqual(control.grade_accel, 0.5)

  def test_invalid_observation_is_rejected_before_filtering(self):
    for observation in (math.nan, math.inf, -math.inf, 2.01, -2.01):
      control, cs = self.control()
      self.tick(control, cs, observation=observation)
      self.assertIsNone(control.grade_compensation.filtered_accel)
      self.assertEqual(control.grade_compensation.reference, 0.32)
      self.assertEqual(control.grade_accel, 0.0)

  def test_invalid_observation_withdraws_existing_force(self):
    control, cs = self.control()
    self.acquire(control, cs)
    self.hill(control, cs)
    for _ in range(600):
      out = self.tick(control, cs, observation=math.nan, retain=True)
      self.assertTrue(math.isfinite(out + control.grade_accel))
    self.assertEqual(control.grade_accel, 0.0)
    self.assertIsNone(control.grade_compensation.filtered_accel)
    self.assertEqual(control.grade_compensation.reference, 0.32)

  def test_randomized_100000_updates_bound_force_through_epoch_transitions(self):
    rng = random.Random(652731)
    control, cs = self.control()
    previous = 0.0
    epoch = 0
    for i in range(100000):
      if i % 125 == 0:
        valid, retain = rng.random() < 0.7, rng.random() < 0.5
        observation = rng.uniform(-1.5, 1.5)
        if rng.random() < 0.15:
          epoch += 1
      out = self.tick(control, cs, valid=valid, observation=observation, retain=retain, epoch=epoch)
      total = out + control.grade_accel
      self.assertTrue(math.isfinite(total))
      self.assertLessEqual(abs(control.grade_accel), GradeCompensation.MAX_ACCEL + 1e-9)
      # Epoch rejection also withdraws only the feature-owned force at the bound.
      self.assertLessEqual(abs(total - previous), 0.001000001)
      previous = total


if __name__ == '__main__':
  unittest.main()
