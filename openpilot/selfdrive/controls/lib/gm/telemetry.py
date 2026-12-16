"""Side-by-side grade observations on a reserved fork log channel."""
import math
import struct

from opendbc.car.gm.sierra_pitch import SierraPitch
from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.gm.grade_estimator import GradeEstimate
from openpilot.selfdrive.controls.lib.gm.grade_shadow import ShadowSample, SierraGradeShadow

SERVICE = 'customReservedRawData1'
MAGIC = b'SGP1'
FIELDS = ('enabled', 'liveAuthorized', 'ready', 'estimateValid', 'profileValid', 'imuValid', 'pitchValid',
          'epoch', 'sampleCount', 'speed', 'observation', 'estimate', 'reference', 'applied', 'integralTransfer',
          'imuReference', 'imuFiltered', 'imuAccel', 'pitchRad', 'pitchReference', 'pitchFiltered', 'pitchAccel', 'reason')
PACKET = struct.Struct('<4s7?II13f32s')


def decode(data: bytes) -> dict:
  magic, *values = PACKET.unpack(data)
  if magic != MAGIC:
    raise ValueError('Unsupported Sierra grade packet')
  values[-1] = values[-1].rstrip(b'\0').decode('ascii')
  return dict(zip(FIELDS, values, strict=True))


class SierraTelemetry:
  def __init__(self):
    self.pm = messaging.PubMaster([SERVICE])
    self.imu = SierraGradeShadow(DT_CTRL)
    self.pitch = SierraPitch(DT_CTRL)
    self.epoch: int | None = None

  def publish(self, sm, CC, stamp: int, estimate: GradeEstimate, enabled: bool, reference: float | None, transfer: float):
    speed = sm['carState'].vEgo
    live = CC.gradeCompensation
    imu = ShadowSample()
    self.imu.publish(imu, estimate, speed=speed, active=enabled and live.valid and reference is not None,
                     calibration=sm['extrinsicsCalibration'], source=sm['accelerometer'].source)

    # Match the live estimator's qualification window for a paired comparison.
    # The pitch calculation itself needs only car-frame orientation and speed.
    if self.epoch != estimate.epoch:
      self.pitch.reset()
      self.epoch = estimate.epoch
    orientation = CC.orientationNED
    qualified = imu.shadowValid and sm['deviceMotion'].orientationNED.valid
    correction = self.pitch.update(orientation, speed, qualified=qualified)
    pitch = orientation[1] if len(orientation) == 3 and math.isfinite(orientation[1]) else 0.0
    data = PACKET.pack(MAGIC, enabled, live.valid, estimate.ready, estimate.valid, imu.shadowProfileValid,
                       imu.shadowValid, correction is not None, estimate.epoch, estimate.sample_count, speed,
                       estimate.raw_accel, estimate.accel, reference or 0., live.accel, transfer, imu.shadowReferenceAccel,
                       imu.shadowFilteredAccel, imu.shadowAccel, pitch, self.pitch.OFFSET, self.pitch.filtered or 0.,
                       correction or 0., estimate.reason.encode('ascii'))
    msg = log.Event.new_message(logMonoTime=stamp, valid=sm['carState'].canValid, customReservedRawData1=data)
    self.pm.send(SERVICE, msg)
