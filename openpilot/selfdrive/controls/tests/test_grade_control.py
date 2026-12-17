import math
import unittest
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.common.transformations.orientation import rot_from_euler
from opendbc.car.structs import car
from openpilot.selfdrive.controls.lib.grade_control import GradeControl


class Messages(dict):
  def __init__(self):
    super().__init__({
      'deviceMotion': log.DeviceMotion.new_message(),
      'extrinsicsCalibration': log.ExtrinsicsCalibration.new_message(),
      'accelerometer': log.SensorEventData.new_message(),
    })
    self.valid = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys([*self, 'carState'], 0)


class TestGradeControl(unittest.TestCase):
  def setUp(self):
    self.control = GradeControl()
    self.sm = Messages()
    self.cs = car.CarState.new_message(vEgo=30.0, aEgo=0.0, canValid=True)
    self.pose = SimpleNamespace(angular_velocity=SimpleNamespace(pitch=0.0, pitch_std=0.002))
    motion = self.sm['deviceMotion']
    motion.inputsOK = motion.posenetOK = motion.sensorsOK = True
    motion.angularVelocityDevice.valid = True
    motion.angularVelocityDevice.yStd = 0.002
    self.sm['extrinsicsCalibration'].calStatus = 'calibrated'
    self.sm['extrinsicsCalibration'].rpyCalib = [-0.0024, 0.1425, -0.012]
    sensor = self.sm['accelerometer']
    sensor.source = 'lsm6ds3trc'
    sensor.init('acceleration')
    self.now = 1000.0

  def sample(self, force=0.4, fresh=True, valid_calibration=True):
    self.now += 0.01
    self.sm['deviceMotion'].timestamp = int((self.now - 0.02) * 1e9)
    self.sm.logMonoTime['extrinsicsCalibration'] = int((self.now - 0.05) * 1e9)
    self.sm.logMonoTime['carState'] = int((self.now - 0.005) * 1e9)
    if fresh:
      sensor = self.sm['accelerometer']
      sensor.timestamp = int((self.now - 0.003) * 1e9)
      device = rot_from_euler(self.sm['extrinsicsCalibration'].rpyCalib) @ np.array([force, 0., -9.81])
      sensor.acceleration.v = [float(-device[2]), float(-device[1]), float(-device[0])]
    return self.control.update(self.sm, self.pose, valid_calibration, self.now, self.cs)

  def qualify(self):
    for _ in range(301):
      result = self.sample()
    self.assertTrue(result.valid)
    return result

  def test_raw_sensor_axis_mapping_and_mount_rotation(self):
    result = self.qualify()
    self.assertAlmostEqual(result.accel, 0.4, places=5)
    self.assertAlmostEqual(result.raw_accel, 0.4, places=5)
    # The estimator reports the observation before the fixed offset is subtracted.
    logged = log.ControlsState.new_message()
    logged.gradeCompensation.referenceAccel = 0.32
    logged.gradeCompensation.observationAccel = result.raw_accel
    self.assertAlmostEqual(logged.gradeCompensation.observationAccel, 0.4, places=5)

  def test_vehicle_acceleration_is_removed(self):
    self.qualify()
    self.cs.aEgo = 0.6
    for _ in range(200):
      result = self.sample(force=1.0)
    self.assertTrue(result.valid)
    self.assertAlmostEqual(result.accel, 0.4, places=5)

  def test_repeated_raw_sample_expires(self):
    self.qualify()
    for _ in range(15):
      result = self.sample(fresh=False)
    self.assertFalse(result.valid)
    self.assertEqual(result.reason, 'stale_accel')

  def test_pose_acceleration_is_not_used_as_raw_specific_force(self):
    self.sm['deviceMotion'].accelerationDevice.x = 100.0
    self.sm['deviceMotion'].orientationNED.y = 0.5
    self.assertAlmostEqual(self.qualify().accel, 0.4, places=5)

  def test_bad_motion_calibration_and_can_reject(self):
    self.qualify()
    self.sm.valid['deviceMotion'] = False
    self.assertFalse(self.sample().valid)
    self.sm.valid['deviceMotion'] = True
    self.assertFalse(self.sample(valid_calibration=False).valid)
    self.cs.canValid = False
    self.assertFalse(self.sample().valid)

  def test_invalid_gyro_uncertainty_rejects(self):
    self.qualify()
    for value in (-0.01, math.nan, 0.1):
      self.sm['deviceMotion'].angularVelocityDevice.yStd = value
      self.pose.angular_velocity.pitch_std = value
      self.assertFalse(self.sample().valid)

  def test_mount_mismatch_rejects_force_and_requires_new_qualification(self):
    original = self.qualify()
    self.assertTrue(self.control.profile_valid)
    cal = self.sm['extrinsicsCalibration']
    cal.rpyCalib = [-0.0024, 0.1425, -0.008]
    self.assertEqual(self.sample().epoch, original.epoch)
    cal.rpyCalib = [-0.0024, 0.1425, -0.006]
    changed = self.sample(force=0.9)
    self.assertFalse(self.control.profile_valid)
    self.assertFalse(changed.valid)
    self.assertFalse(changed.retain_on_loss)
    self.assertGreater(changed.epoch, original.epoch)
    cal.rpyCalib = [-0.0024, 0.1425, -0.012]
    self.assertFalse(self.sample().valid)
    self.assertAlmostEqual(self.qualify().accel, 0.4, places=5)

  def test_uncalibrated_mount_never_qualifies(self):
    self.sm['extrinsicsCalibration'].calStatus = 'recalibrating'
    for _ in range(301):
      self.assertFalse(self.sample().valid)
      self.assertFalse(self.control.profile_valid)

  def test_other_imu_source_and_wrong_payload_reject(self):
    self.qualify()
    for source in ('bmx055', 'lsm6ds3'):
      self.sm['accelerometer'].source = source
      self.assertFalse(self.sample().valid)
      self.assertFalse(self.control.profile_valid)
    self.sm['accelerometer'].source = 'lsm6ds3trc'
    self.sm['accelerometer'].init('gyroUncalibrated')
    self.assertFalse(self.sample(fresh=False).valid)

  def test_invalid_vector_and_impact_reject(self):
    for raw in ([0., 0.], [math.nan, 0., 0.], [30., 0., 0.], [0., 0., 0.]):
      self.sm['accelerometer'].acceleration.v = raw
      self.assertFalse(self.sample(fresh=False).valid)


if __name__ == '__main__':
  unittest.main()
