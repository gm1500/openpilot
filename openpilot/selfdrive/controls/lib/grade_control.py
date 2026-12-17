import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.selfdrive.controls.lib.grade_estimator import GradeEstimator, GradeInputs


SIERRA_MOUNT_RPY = (-0.0024, 0.1425, -0.0120)  # radians
SIERRA_MOUNT_TOLERANCE = 0.005


def matches_sierra_profile(calibration, source) -> bool:
  """Both fixed offsets are specific to the evaluated truck's IMU and mount."""
  rpy = calibration.rpyCalib
  return (source == log.SensorEventData.SensorSource.lsm6ds3trc and
          calibration.calStatus == log.ExtrinsicsCalibration.Status.calibrated and len(rpy) == 3 and
          all(abs(x - anchor) <= SIERRA_MOUNT_TOLERANCE for x, anchor in zip(rpy, SIERRA_MOUNT_RPY, strict=True)))


class GradeControl:
  """Align raw specific force and wheel acceleration for relative hill-load control."""
  def __init__(self):
    self.grade_estimator = GradeEstimator()
    self.profile_valid = False
    self._calibration = None
    self._reference_calibration = None
    self._calib_from_device = np.eye(3)

  def update(self, sm, calibrated_pose, calibration_valid, now, CS):
    motion = sm['deviceMotion']
    calibration = sm['extrinsicsCalibration']
    sensor = sm['accelerometer']
    self.profile_valid = matches_sierra_profile(calibration, sensor.source)
    rpy = tuple(calibration.rpyCalib)
    calibration_ok = (self.profile_valid and calibration_valid and sm.valid['extrinsicsCalibration'] and
                      0 <= now - sm.logMonoTime['extrinsicsCalibration'] * 1e-9 <= 5.0)
    calibration_changed = False
    if calibration_ok:
      if self._reference_calibration is not None:
        calibration_changed = max(abs(x - y) for x, y in zip(rpy, self._reference_calibration, strict=True)) > 0.01
      if self._reference_calibration is None or calibration_changed:
        self._reference_calibration = rpy
    if calibration_ok and rpy != self._calibration:
      self._calibration = rpy
      self._calib_from_device = rot_from_euler(rpy).T

    gyro_std = calibrated_pose.angular_velocity.pitch_std if calibrated_pose is not None else math.inf
    pose_valid = (calibrated_pose is not None and calibration_ok and not calibration_changed and sm.valid['deviceMotion'] and
                  motion.angularVelocityDevice.valid and motion.inputsOK and motion.posenetOK and motion.sensorsOK and
                  all(math.isfinite(x) and x >= 0.0 for x in
                      (motion.angularVelocityDevice.xStd, motion.angularVelocityDevice.yStd, motion.angularVelocityDevice.zStd)) and
                  math.isfinite(gyro_std) and 0 <= gyro_std <= 0.05 and
                  CS.canValid and not CS.vehicleSensorsInvalid)
    specific_force = math.nan
    imu_valid = sm.valid['accelerometer'] and sensor.which() == 'acceleration' and self.profile_valid
    if imu_valid:
      raw = tuple(sensor.acceleration.v)
      imu_valid = len(raw) == 3 and all(math.isfinite(x) for x in raw)
      if imu_valid:
        # Same sensor-to-device axes as locationd. Raw specific force contains
        # gravity; deviceMotion.accelerationDevice has already separated it.
        device_force = np.array([-raw[2], -raw[1], -raw[0]])
        imu_valid = 5.0 <= np.linalg.norm(device_force) <= 20.0
        specific_force = float((self._calib_from_device @ device_force)[0])

    return self.grade_estimator.update(GradeInputs(
      now=now, v_ego=CS.vEgo, a_ego=CS.aEgo, specific_force=specific_force,
      pitch_rate=float(calibrated_pose.angular_velocity.pitch) if calibrated_pose is not None else math.nan,
      mount_pitch=rpy[1] if calibration_ok else math.nan,
      accel_time=sensor.timestamp * 1e-9, gyro_time=motion.timestamp * 1e-9,
      car_time=sm.logMonoTime['carState'] * 1e-9, pose_time=motion.timestamp * 1e-9,
      pose_valid=pose_valid, imu_valid=imu_valid,
      pedals_pressed=CS.gasPressed or CS.brakePressed, esp_active=CS.espActive))
