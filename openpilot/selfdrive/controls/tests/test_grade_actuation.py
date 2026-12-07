"""Exercise estimator -> longitudinal handoff -> the actual Sierra gas/brake map."""
import math
import unittest
from dataclasses import replace

from opendbc.car import structs
from opendbc.car.gm.tests.test_sierra_torque import command, interface
from openpilot.selfdrive.controls.lib.grade_estimator import GradeEstimator, GradeInputs
from openpilot.selfdrive.controls.lib.longcontrol import LongControl


class TestGradeActuation(unittest.TestCase):
  def setUp(self):
    self.ci = interface()
    self.baseline_ci = interface()
    self.cp = self.ci.CP.as_reader().as_builder()
    # Isolate force handoff from ordinary integration; aEgo == aTarget in these
    # mapping tests. These are not simulated vehicle speed trajectories.
    self.cp.longitudinalTuning.kiBP = [0.0]
    self.cp.longitudinalTuning.kiV = [0.0]
    self.control = LongControl(self.cp)
    self.estimator = GradeEstimator()
    self.cs = structs.CarState(vEgo=33.0, aEgo=0.0, canValid=True)
    self.now = 1000.0

  def estimate(self, grade, gps_valid=True):
    self.now += 0.01
    return self.estimator.update(GradeInputs(
      now=self.now, v_ego=33.0, a_ego=0.0, pitch=math.atan(grade) + 0.03, pitch_rate=0.0,
      mount_pitch=0.14, pose_time=self.now - 0.02, pose_valid=True, gps_time=math.floor(self.now),
      gps_n=33.0, gps_e=0.0, gps_d=-33.0 * grade, gps_valid=gps_valid, gps_has_fix=True,
      gps_speed_accuracy=0.5))

  def actuate(self, estimate, enabled=True, target=0.0, active=True, stopping=False):
    accel = self.control.update(active, self.cs, target, stopping, (-4.0, 2.0),
                                grade_enabled=enabled, grade_valid=estimate.valid, grade_accel=estimate.accel,
                                grade_retain_on_loss=estimate.ready and estimate.reason == 'stale_gps')
    return command(self.ci, self.cs.vEgo, accel, active=active, stopping=stopping,
                   grade_accel=self.control.grade_accel, grade_valid=enabled and active and not stopping)

  def warmup(self, grade):
    for _ in range(1600):
      estimate = self.estimate(grade)
    self.assertTrue(estimate.valid)
    return estimate

  def test_qualified_uphill_changes_real_request(self):
    estimate = self.warmup(0.02)
    for _ in range(600):
      output = self.actuate(estimate)
    baseline = command(self.baseline_ci, self.cs.vEgo, 0.0)
    self.assertAlmostEqual(output.gas - baseline.gas, 2586.0 * 0.419 * estimate.accel, delta=1.0)
    self.assertGreater(output.gas, baseline.gas + 200.0)
    self.assertEqual(output.brake, 0.0)
    self.assertEqual(output.accel, 0.0)  # unchanged kinematic command

  def test_live_terrain_reversal_reaches_real_request(self):
    estimate = self.warmup(0.02)
    for _ in range(600):
      uphill = self.actuate(estimate)
    for i in range(2000):
      # Smooth crest over five seconds, then hold the descent.
      grade = 0.02 - 0.04 * min(1.0, i / 500.0)
      estimate = self.estimate(grade)
      downhill = self.actuate(estimate)
    self.assertTrue(estimate.valid)
    baseline = command(self.baseline_ci, self.cs.vEgo, 0.0)
    self.assertGreater(uphill.gas, baseline.gas)
    self.assertLess(downhill.gas, baseline.gas - 150.0)
    self.assertEqual(downhill.brake, 0.0)

  def test_downhill_uses_friction_crossover(self):
    estimate = self.warmup(-0.03)
    for _ in range(600):
      output = self.actuate(estimate, target=-0.35)
    baseline = command(self.baseline_ci, self.cs.vEgo, -0.35)
    self.assertEqual(baseline.brake, 0.0)
    self.assertGreater(output.brake, 0.0)
    self.assertEqual(output.gas, -540.0)

  def test_disabled_never_changes_real_request(self):
    self.warmup(0.03)
    for i in range(150):
      target = math.sin(i / 10.0) * 0.4
      estimate = self.estimate(0.03)
      output = self.actuate(estimate, enabled=False, target=target)
      baseline = command(self.baseline_ci, self.cs.vEgo, target)
      self.assertEqual((output.gas, output.brake), (baseline.gas, baseline.brake))

  def test_rejected_grade_is_removed_from_actual_force(self):
    estimate = self.warmup(0.03)
    for _ in range(600):
      self.actuate(estimate)
    self.control.pid.i = 0.1
    rejected = replace(estimate, valid=False, reason='pitch_gps_disagreement')
    for _ in range(600):
      output = self.actuate(rejected)
    baseline = command(self.baseline_ci, self.cs.vEgo, 0.1)
    self.assertEqual((output.gas, output.brake), (baseline.gas, baseline.brake))
    self.assertAlmostEqual(self.control.pid.i, 0.1)


if __name__ == '__main__':
  unittest.main()
