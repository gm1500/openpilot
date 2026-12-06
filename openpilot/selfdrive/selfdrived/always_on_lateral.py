"""Separate lateral-only intent from normal cruise engagement.

The host requests permission; the Panda independently grants it. Only identified
transient steering/traction interruptions qualify for a delayed, indicated recovery.
Other faults require driver rearming. No state here enables longitudinal control.
"""
import math
from dataclasses import dataclass

from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.events import ET, EVENTS
from opendbc.car.gm.values import GMSafetyFlags
from opendbc.car.structs import car

EventName = log.OnroadEvent.EventName
IGNORED_SAFETY_MODES = (car.CarParams.SafetyModel.silent, car.CarParams.SafetyModel.noOutput)

# Cancel changes cruise engagement only; AOL follows its own saved intent.
# These events only prevent/disable cruise. All other entry, user-disable and
# system-fault gates remain in effect for lateral-only operation.
LONGITUDINAL_EVENTS = frozenset((EventName.buttonCancel, EventName.pedalPressed, EventName.preEnableStandstill,
                                EventName.pcmDisable, EventName.resumeBlocked, EventName.belowEngageSpeed))
BLOCKING_TYPES = (ET.NO_ENTRY, ET.USER_DISABLE, ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE)


RECOVERABLE_EVENTS = frozenset((EventName.espActive, EventName.espDisabled,
                                EventName.steerTempUnavailable, EventName.steerTempUnavailableSilent))
RECOVERY_DELAY = 1.
RECOVERY_ACK_TIMEOUT = 1.
RECOVERY_COOLDOWN = 30.


def lateral_events_clear(events, paused: bool = False, parked: bool = False, *, allow_recoverable=False) -> bool:
  ignored = LONGITUDINAL_EVENTS | (RECOVERABLE_EVENTS if allow_recoverable else set())
  if paused:
    ignored |= {EventName.wrongGear, EventName.reverseGear, EventName.parkBrake}
  # A door opening during verified stationary Park is a normal pause. Other
  # readiness failures still latch, and Drive still requires the door closed.
  if paused and parked:
    ignored |= {EventName.doorOpen}
  return not any(name not in ignored and any(kind in EVENTS.get(name, {}) for kind in BLOCKING_TYPES)
                 for name in events.names)


def lateral_safety_supported(CP, panda_states) -> bool:
  if CP.passive or CP.notCar or CP.brand != 'gm' or not CP.openpilotLongitudinalControl or CP.pcmCruise:
    return False
  if len(panda_states) != len(CP.safetyConfigs):
    return False
  active = []
  for config, state in zip(CP.safetyConfigs, panda_states, strict=True):
    if config.safetyModel in IGNORED_SAFETY_MODES:
      if state.safetyModel not in IGNORED_SAFETY_MODES:
        return False
      continue
    active.append(state)
    if (config.safetyModel != car.CarParams.SafetyModel.gm or
        not (config.safetyParam & GMSafetyFlags.LATERAL_ONLY) or
        state.safetyModel != config.safetyModel or state.safetyParam != config.safetyParam or
        state.alternativeExperience != CP.alternativeExperience or not state.lateralSupported):
      return False
  return bool(active)


@dataclass
class AlwaysOnLateralState:
  supported: bool = False
  requested: bool = False
  active: bool = False
  suspended: bool = False
  paused: bool = False
  just_stopped: bool = False
  _enabled: bool = False
  _armed: bool = False
  _rearm_until: float = 0.
  rearming: bool = False
  rearm_request: bool = False
  _recoverable: bool = False
  _recovery_since: float | None = None
  _auto_until: float = 0.
  _auto_used: bool = False
  _healthy_active_since: float | None = None
  _last_time: float | None = None

  def update(self, *, enabled: bool, onroad: bool, supported: bool, ready: bool,
             firmware_allowed: bool, firmware_suspended: bool, rearm: bool, now: float,
             paused: bool = False, speed_available: bool = True, recoverable_fault: bool = False,
             recovery_allowed: bool = True, steering_pressed: bool = False):
    previous_active = self.active
    self.supported = supported
    self.paused = enabled and onroad and paused
    was_suspended = self.suspended
    self.requested = self.active = self.rearming = self.rearm_request = False
    continuous = self._last_time is not None and 0 <= now - self._last_time <= .15
    self._last_time = now
    if not continuous:
      self._recovery_since = self._healthy_active_since = None
    fresh_toggle = enabled and not self._enabled
    self._enabled = enabled
    if not enabled or not onroad:
      self.suspended = False
      self._armed = False
      self._rearm_until = self._auto_until = 0.
      self._recoverable = self._auto_used = False
      self._recovery_since = self._healthy_active_since = None
    else:
      # A physical SET/RESUME or a genuine saved OFF->ON can rearm. A transient
      # loss of planner/DM readiness is deliberately not a rearm event.
      if (fresh_toggle or rearm) and math.isfinite(now):
        self.suspended = False
        self._rearm_until = now + .5
        self._recoverable = self._auto_used = False
        self._auto_until = 0.
        self._recovery_since = None
      if self._armed and (not ready or not supported):
        self.suspended = True
      if firmware_suspended and now >= self._rearm_until and not self._auto_until:
        self.suspended = True
      if self.suspended and not was_suspended:
        self._recoverable = recoverable_fault and supported and not self._auto_used
      # Any independent host fault cancels recovery, even during the countdown.
      if not supported or (not ready and not recoverable_fault):
        self._recoverable = False
      if (self._recoverable and self.suspended and ready and supported and not self.paused and speed_available and
          recovery_allowed and math.isfinite(now)):
        if self._recovery_since is None:
          self._recovery_since = now
        self.rearming = True
        # Ordinary driver steering does not restart fault-free qualification.
        # Wait for a quiet steering sample before issuing the recovery request.
        if now - self._recovery_since >= RECOVERY_DELAY and not steering_pressed:
          self.suspended = False
          self._recoverable = False
          self._auto_used = True
          self._auto_until = now + RECOVERY_ACK_TIMEOUT
      else:
        self._recovery_since = None
      if self._auto_until:
        # Driver torque must be quiet before requesting recovery. Once the
        # request is in flight, ordinary steering override must not relatch a
        # fault while Panda acknowledges it. All hard recovery gates still apply.
        if not ready or not supported or self.paused or not speed_available or not recovery_allowed or not math.isfinite(now):
          self.suspended = True
          self._auto_until = 0.
        elif firmware_allowed and not firmware_suspended:
          self._auto_until = 0.
        elif now >= self._auto_until:
          self.suspended = True
          self._auto_until = 0.
        else:
          self.rearm_request = self.rearming = True
      # A normal speed-floor crossing withdraws steering without latching a
      # fault. Readiness and explicit suspension remain independent of speed.
      self.requested = bool(supported and ready and speed_available and not self.paused and not self.suspended and math.isfinite(now))
      self.active = self.requested and firmware_allowed
      self._armed |= self.requested
    if self.active:
      if self._healthy_active_since is None:
        self._healthy_active_since = now
      if now - self._healthy_active_since >= RECOVERY_COOLDOWN:
        self._auto_used = False
    else:
      self._healthy_active_since = None
    self.just_stopped = previous_active and not self.active
