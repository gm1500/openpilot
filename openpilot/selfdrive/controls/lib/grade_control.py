import math

from openpilot.selfdrive.controls.lib.grade_estimator import GradeEstimator, GradeInputs
from openpilot.selfdrive.controls.lib.grade_gps_clock import GradeGPSClock


class GradeControl:
  """Adapt optional sensor messages to the isolated highway grade estimator."""
  def __init__(self):
    self.grade_estimator = GradeEstimator()
    self.grade_gps_clock = GradeGPSClock()

  def update(self, sm, calibrated_pose, calibration_valid, now, CS):
    motion = sm['deviceMotion']
    calibration = sm['extrinsicsCalibration']
    pose_valid = (calibrated_pose is not None and calibration_valid and
                  sm.valid['deviceMotion'] and sm.valid['extrinsicsCalibration'] and
                  motion.orientationNED.valid and motion.inputsOK and motion.posenetOK and motion.sensorsOK and
                  0 <= now - sm.logMonoTime['extrinsicsCalibration'] * 1e-9 <= 5.0 and
                  math.isfinite(motion.orientationNED.yStd) and 0 <= motion.orientationNED.yStd <= 0.05)
    # Optional GPS failure only disables this estimate, never the stock planner.
    fix_times = {s: self.grade_gps_clock.update(s, sm[s].unixTimestampMillis, sm.logMonoTime[s] * 1e-9)
                 for s in ('gpsLocation', 'gpsLocationExternal') if sm.valid[s] and sm[s].hasFix and len(sm[s].vNED) == 3}
    # Preserve the last accepted fix's age so the estimator can distinguish a
    # stale-but-previously-trusted fix from a rejected GPS measurement.
    candidates = [s for s, fix_time in fix_times.items() if 0 <= now - fix_time]
    gps_service = max(candidates, key=lambda s: fix_times[s]) if candidates else None
    gps = sm[gps_service] if gps_service else None
    return self.grade_estimator.update(GradeInputs(
      now=now, v_ego=CS.vEgo, a_ego=CS.aEgo,
      pitch=float(calibrated_pose.orientation.pitch) if calibrated_pose is not None else math.nan,
      pitch_rate=float(calibrated_pose.angular_velocity.pitch) if calibrated_pose is not None else math.nan,
      mount_pitch=calibration.rpyCalib[1] if len(calibration.rpyCalib) == 3 else math.nan,
      pose_time=motion.timestamp * 1e-9, pose_valid=pose_valid and CS.canValid and not CS.vehicleSensorsInvalid,
      gps_time=fix_times[gps_service] if gps_service else 0.0,
      gps_n=gps.vNED[0] if gps else math.nan, gps_e=gps.vNED[1] if gps else math.nan, gps_d=gps.vNED[2] if gps else math.nan,
      gps_valid=gps_service is not None, gps_has_fix=gps.hasFix if gps else False,
      gps_speed_accuracy=gps.speedAccuracy if gps else math.inf,
      pedals_pressed=CS.gasPressed or CS.brakePressed, esp_active=CS.espActive))

