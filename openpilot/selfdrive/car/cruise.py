import math
import numpy as np

from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.selfdrive.car.map_cruise import MapCruise, UNKNOWN_ROAD
from openpilot.selfdrive.car.slc_settings import SLCSettings


# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
RESUME_WINDOW = 10  # 100 ms at 100 Hz, for the enable response to a button press
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}


class VCruiseHelper:
  def __init__(self, CP):
    self.CP = CP
    self.map_cruise = MapCruise(CP)
    self._fallback_kph = V_CRUISE_INITIAL
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self._resume_frames = 0
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric, *, map_enabled=False, map_speed=None, map_gps_time=0., now=0.,
                      slc_settings=None, map_preview=None, map_road=UNKNOWN_ROAD, initial_speed=None):
    if initial_speed is not None:
      self._fallback_kph = max(V_CRUISE_INITIAL, min(initial_speed, V_CRUISE_MAX))
    self.map_cruise.update(map_enabled, map_speed, map_gps_time, now, slc_settings or SLCSettings(), is_metric, map_preview, CS.vEgo, map_road)
    if not enabled or not CS.cruiseState.available:
      self.map_cruise.reset()
    self.v_cruise_kph_last = self.v_cruise_kph

    # GM enables on the RES press. The enable response can arrive after
    # the one frame containing the button event has already passed.
    if not self.map_cruise.enabled or not CS.cruiseState.available or not self.v_cruise_initialized:
      self._resume_frames = 0
    elif not enabled:
      self._resume_frames = max(0, self._resume_frames - 1)
      for b in CS.buttonEvents:
        if b.type in (ButtonType.decelCruise, ButtonType.setCruise, ButtonType.cancel, ButtonType.mainCruise):
          self._resume_frames = 0
        elif b.pressed and b.type in (ButtonType.accelCruise, ButtonType.resumeCruise):
          self._resume_frames = RESUME_WINDOW

    if CS.cruiseState.available:
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, enabled, is_metric)
        self.update_button_timers(CS, enabled)
        if enabled and self.v_cruise_initialized:
          self.v_cruise_kph = self.map_cruise.limit(self.v_cruise_kph, CS,
                                                   adjusted=self.v_cruise_kph != self.v_cruise_kph_last, held=any(self.button_timers.values()))
        self.v_cruise_cluster_kph = self.v_cruise_kph
      else:
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      self.v_cruise_kph = V_CRUISE_UNSET
      self.v_cruise_cluster_kph = V_CRUISE_UNSET

  def _select_map_speed(self, CS, resume_kph: float | None = None) -> float:
    # Use the speed at the button event, never a continuously moving floor.
    measured = round(CS.vEgo * CV.MS_TO_KPH, 1) if math.isfinite(CS.vEgo) else 0.
    return self.map_cruise.select(min(measured, V_CRUISE_MAX), self._fallback_kph, resume_kph)

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    # With the accelerator down a short SET is a fresh selection. Ordinary
    # +/- taps and holds keep their original increment behavior.
    if self.map_cruise.enabled and button_type == ButtonType.decelCruise and CS.gasPressed and not long_press:
      self.v_cruise_kph = self._select_map_speed(CS)
      return

    v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
    if long_press and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise):
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    # Keep the stored cruise request a Python scalar. NumPy comparisons
    # produce numpy.bool, which cannot be serialized as a Cap'n Proto Bool.
    self.v_cruise_kph = float(np.clip(round(self.v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX))

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, initial_speed: int) -> None:
    # Initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    resume = self.v_cruise_initialized and any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents)
    self.map_cruise.reset()
    self._fallback_kph = max(V_CRUISE_INITIAL, min(initial_speed, V_CRUISE_MAX))
    if self.map_cruise.enabled:
      # card updates the map before initializing from the previous button
      # frame. Read the saved request from before that first enabled update.
      previous = self.v_cruise_kph_last
      recall = (resume or self._resume_frames > 0) and V_CRUISE_MIN <= previous <= V_CRUISE_MAX
      self._resume_frames = 0
      self.v_cruise_kph = self._select_map_speed(CS, previous if recall else None)
    elif resume:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(np.clip(max(CS.vEgo * CV.MS_TO_KPH, initial_speed), V_CRUISE_INITIAL, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph
