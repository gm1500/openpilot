"""Observe an effective Sierra load reference without writing to the control path."""
import math
from bisect import insort
from collections import deque
from statistics import median


class SierraGradeLearner:
  """One instance per drive, independent of PID engagement and grade filter resets."""

  KEY = "SierraGradeLearner"
  VERSION = 1
  MIN_SPEED = 90.0 / 3.6
  BLOCK_TIME = 5.0
  WINDOW = 12
  MAX_GAP = 0.2
  MAX_CALIBRATION_CHANGE = 0.01  # rad, same coordinate change threshold as GradeControl
  MAX_REFERENCE = 0.5  # m/s^2, reject unsupported offsets instead of clipping them

  def __init__(self, params, *, mass, radius, drag_factor, rolling_accel, max_torque):
    self.params = params
    self.profile = [mass, radius, drag_factor, rolling_accel, max_torque]
    self.storage_error = False
    self._anchor: tuple[float, ...] | None = None
    self._drive: list[float] = []
    self._recent: deque[float] = deque(maxlen=self.WINDOW)
    self.prior: float | None = None
    self.reference: float | None = None
    self.last_block: float | None = None
    self._bucket: int | None = None
    self._rejected: int | None = None
    self._last_time: float | None = None
    self._calibrated = False
    self._clear_block()

    saved = params.get(self.KEY)
    if (isinstance(saved, dict) and saved.get('version') == self.VERSION and saved.get('profile') == self.profile and
        type(saved.get('blocks')) is int and saved['blocks'] >= self.WINDOW and self._valid_rpy(saved.get('rpy')) and
        self._bounded(saved.get('reference'), self.MAX_REFERENCE)):
      self._anchor = tuple(saved['rpy'])
      self.prior = saved['reference']

  @staticmethod
  def _bounded(x, limit):
    return type(x) in (int, float) and -limit <= x <= limit

  @classmethod
  def _valid_rpy(cls, rpy):
    return isinstance(rpy, (tuple, list)) and len(rpy) == 3 and all(cls._bounded(x, 0.5) for x in rpy)

  @property
  def blocks(self):
    return len(self._drive)

  def _write(self, data):
    try:
      self.params.put(self.KEY, data, block=False)
      self.storage_error = False
    except (RuntimeError, OSError):
      self.storage_error = True

  def invalidate(self):
    """Retire saved coordinates on explicit recalibration, including on a city drive."""
    if self.prior is not None or self.blocks >= self.WINDOW:
      self._write({})
    self._anchor = None
    self.prior = self.reference = self.last_block = None
    self._calibrated = False
    self._drive.clear()
    self._recent.clear()
    self._clear_block()

  def _clear_block(self):
    self._bucket = None
    self._count = 0
    self._sum = self._start = self._first = self._last = 0.0
    self._low, self._high = math.inf, -math.inf

  def _finish_block(self, end):
    duration = end - self._start
    # At least 48 readings allow the same check on decimated 10 Hz driving logs.
    if self._anchor is None or self._count < 48 or duration < self.BLOCK_TIME - 0.25:
      return
    accel = (self._last - self._first) / duration
    value = self._sum / self._count + accel
    if abs(accel) > 0.1 or not math.isfinite(value) or abs(value) > self.MAX_REFERENCE:
      return

    self.last_block = value
    self._recent.append(value)
    insort(self._drive, value)
    if self.blocks >= self.WINDOW:
      self.reference = median(self._recent)
      # Checkpoint the drive median, not the last hill or a live filter state.
      i = self.blocks // 2
      center = (self._drive[i] + self._drive[(self.blocks - 1) // 2]) * 0.5
      self._write({'version': self.VERSION, 'profile': self.profile, 'rpy': list(self._anchor),
                   'blocks': self.blocks, 'reference': center})
    elif self.prior is not None:
      self.reference = self.prior + (median(self._recent) - self.prior) * (self.blocks / self.WINDOW)

  def update(self, *, now, rpy, eligible, speed, lateral_accel, grade, torque):
    """Advance on every frame. Missing samples or bad inputs discard the partial block."""
    self._calibrated = self._valid_rpy(rpy)
    if not math.isfinite(now):
      self._calibrated = False
      self._rejected = self._bucket
      self._clear_block()
      return
    bucket = math.floor(now / self.BLOCK_TIME)
    if not self._calibrated:
      self._rejected = bucket
      self._clear_block()
      return
    if self._anchor is not None and max(abs(a - b) for a, b in zip(self._anchor, rpy, strict=True)) > self.MAX_CALIBRATION_CHANGE:
      self.invalidate()
      self._rejected = bucket
      return
    if self._anchor is None:
      self._anchor = tuple(rpy)
    if self.reference is None:
      self.reference = self.prior

    mass, radius, drag, rolling, limit = self.profile
    if self._last_time is not None and not 0.0 < now - self._last_time < self.MAX_GAP:
      self._clear_block()
      self._rejected = bucket
    if not math.isfinite(speed) or speed < self.MIN_SPEED:
      self._rejected = bucket
    if self._rejected == bucket:
      self._clear_block()
      self._last_time = now
      return

    if bucket != self._bucket:
      # The boundary sample belongs to the new block. No part of that sample
      # contributes to the preceding estimate.
      if self._bucket is not None and self._last_time is not None:
        self._finish_block(self._last_time)
      self._clear_block()
      self._bucket, self._start, self._first = bucket, now, speed
    self._last_time, self._last = now, speed
    self._low, self._high = min(self._low, speed), max(self._high, speed)
    if (not eligible or not abs(lateral_accel) <= 0.8 or not abs(grade) <= 2.0 or
        not 0.0 < torque < limit or self._high - self._low > 2.0 / 3.6):
      self._rejected = bucket
      self._clear_block()
      return

    # Invert the positive-torque map at highway speed. Commanded torque is a
    # proxy for tire force, so this residual includes drivetrain/model error.
    requested = (torque / radius - drag * speed * speed) / mass - rolling
    self._sum += grade - requested
    self._count += 1

  def observe(self, sm, now, calibrated, estimate, active_pid, curvature):
    # Ignore unpublished or stale calibration during startup. A fresh explicit
    # loss of calibration invalidates the saved coordinates even while parked.
    calibration_fresh = sm.valid['extrinsicsCalibration'] and 0 <= now - sm.logMonoTime['extrinsicsCalibration'] / 1e9 <= 5.0
    if calibration_fresh and not calibrated:
      self.invalidate()
    rpy = tuple(sm['extrinsicsCalibration'].rpyCalib) if calibrated and calibration_fresh else None
    cs, out = sm['carState'], sm['carOutput'].actuatorsOutput
    eligible = (active_pid and estimate.valid and estimate.reason == 'valid' and sm.valid['carState'] and
                not cs.canTimeout and not cs.stockAeb and sm.valid['carOutput'] and
                sm.valid['selfdriveState'] and 0 <= now - sm.logMonoTime['selfdriveState'] / 1e9 <= 0.25 and
                out.brake == 0 and 0 <= now - sm.logMonoTime['carOutput'] / 1e9 <= 0.1)
    self.update(now=now, rpy=rpy, eligible=eligible, speed=cs.vEgo, lateral_accel=curvature * cs.vEgo * cs.vEgo,
                grade=estimate.accel, torque=out.gas)

  def publish(self, grade_log):
    grade_log.learnedValid = self._calibrated and self.reference is not None
    grade_log.learnedReference = float(self.reference or 0.0)
    grade_log.learnedBlocks = self.blocks
    grade_log.learnedFromPrior = grade_log.learnedValid and self.prior is not None and self.blocks < self.WINDOW
    grade_log.learnedBlockAccel = float(self.last_block or 0.0)
    grade_log.learnedStorageError = self.storage_error
