"""Execute the relative force observation, real integral, and Sierra actuator map."""
import unittest

from opendbc.car import structs
from opendbc.car.gm.tests.test_sierra_torque import command, interface
from openpilot.selfdrive.controls.lib.grade_estimator import GradeEstimator, GradeInputs
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.grade_longcontrol import GradeLongControl


class TestGradeActuation(unittest.TestCase):
  def setUp(self):
    self.ci = interface()
    self.baseline_ci = interface()
    self.control = GradeLongControl(self.ci.CP)
    self.estimator = GradeEstimator()
    self.cs = structs.CarState(vEgo=33.0, aEgo=0.0, canValid=True)
    self.now = 1000.0

  def step(self, observation, *, enabled=True, target=0.0, active=True, stopping=False, esp=False):
    self.now += 0.01
    estimate = self.estimator.update(GradeInputs(
      now=self.now, v_ego=self.cs.vEgo, a_ego=self.cs.aEgo,
      specific_force=observation + self.cs.aEgo, pitch_rate=0.0, mount_pitch=0.14,
      accel_time=self.now - 0.003, gyro_time=self.now - 0.02, car_time=self.now - 0.005,
      pose_time=self.now - 0.02, pose_valid=True, imu_valid=True, esp_active=esp))
    accel = self.control.update(active, self.cs, target, stopping, (-4.0, 2.0),
                                grade_enabled=enabled, grade_valid=estimate.valid,
                                grade_accel=estimate.accel, grade_epoch=estimate.epoch,
                                grade_retain_on_loss=estimate.retain_on_loss)
    out = command(self.ci, self.cs.vEgo, accel, active=active, stopping=stopping,
                  grade_accel=self.control.grade_accel, grade_valid=enabled and active and not stopping)
    return estimate, out

  def settle(self, observation, **kwargs):
    for _ in range(1000):
      result = self.step(observation, **kwargs)
    return result

  def test_acquisition_on_hill_adds_fixed_correction_and_preserves_existing_integral(self):
    self.step(0.52)
    self.control.pid.i = 0.1
    estimate, out = self.settle(0.52)
    base = command(self.baseline_ci, 33., 0.1, grade_accel=0.2, grade_valid=True)
    self.assertTrue(estimate.valid)
    self.assertAlmostEqual(self.control.grade_accel, 0.2)
    self.assertAlmostEqual(self.control.pid.i, 0.1)
    self.assertEqual((out.gas, out.brake), (base.gas, base.brake))

  def test_fixed_offset_cancels_and_both_hill_directions_reach_mapping(self):
    self.settle(0.32)
    base = command(self.baseline_ci, 33., 0.)
    _, uphill = self.settle(0.52)
    self.assertAlmostEqual(uphill.gas - base.gas, 1083.534 * 0.2, delta=1.)
    _, downhill = self.settle(0.12)
    self.assertAlmostEqual(downhill.gas - base.gas, -1083.534 * 0.2, delta=1.)

  def test_sustained_climb_is_not_learned_away(self):
    self.settle(0.32)
    self.settle(0.52)
    for _ in range(6000):
      _, out = self.step(0.52)
    self.assertAlmostEqual(self.control.grade_accel, 0.2, places=5)
    base = command(self.baseline_ci, 33., 0.)
    self.assertAlmostEqual(out.gas - base.gas, 1083.534 * 0.2, delta=1.)

  def test_acceleration_does_not_create_false_hill_force(self):
    self.settle(0.32)
    self.cs.aEgo = 0.8
    _, out = self.settle(0.32, target=0.8)
    base = command(self.baseline_ci, 33., 0.8)
    self.assertAlmostEqual(self.control.grade_accel, 0.0)
    self.assertEqual((out.gas, out.brake), (base.gas, base.brake))

  def test_downhill_change_uses_existing_friction_crossover(self):
    self.cs.aEgo = -0.35
    self.settle(0.32, target=-0.35)
    _, out = self.settle(0.02, target=-0.35)
    base = command(self.baseline_ci, 33., -0.35)
    self.assertEqual(base.brake, 0.)
    self.assertGreater(out.brake, 0.)
    self.assertEqual(out.gas, -540.)

  def test_disabled_preserves_real_requests_with_production_integral(self):
    baseline = LongControl(self.ci.CP)
    for i in range(600):
      target = .3 if i < 300 else -.2
      self.cs.aEgo = .1
      _, out = self.step(.4 + i * .0001, enabled=False, target=target)
      accel = baseline.update(True, self.cs, target, False, (-4., 2.))
      base = command(self.baseline_ci, 33., accel)
      self.assertEqual((out.gas, out.brake), (base.gas, base.brake))
      self.assertEqual(self.control.pid.i, baseline.pid.i)

  def test_slip_rejects_changed_force(self):
    self.settle(.4)
    self.settle(.6)
    _, out = self.settle(.9, esp=True)
    base = command(self.baseline_ci, 33., 0.)
    self.assertEqual((out.gas, out.brake), (base.gas, base.brake))


if __name__ == '__main__':
  unittest.main()
