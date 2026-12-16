from dataclasses import dataclass
from enum import Enum

from openpilot.system.ui.lib.networkmanager import NMDeviceState


class TetheringAction(Enum):
  START = "start"
  STOP = "stop"
  SCAN = "scan"


@dataclass(frozen=True)
class TetheringState:
  device_state: int
  mode: int
  active_connection: str = ""
  hotspot: bool = False


class AutoTethering:
  """One bounded operation per road/option edge; manual choices win until the next edge."""
  RETRY_SECONDS = 3.0
  TIMEOUT_SECONDS = 60.0
  ACTIVATION_SECONDS = 10.0

  def __init__(self, owned_connection: str = ""):
    self.owned_connection = owned_connection
    self.enabled = False
    self.onroad: bool | None = None
    self.current_onroad: bool | None = None
    self.manual_epoch = 0
    self.target: bool | None = None
    self.deadline = 0.0
    self.retry_at = 0.0
    self.cleanup_owned_only = False
    self._scan_started = False
    self._initialized = False
    self._activation_until = 0.0

  @property
  def awaiting_activation(self) -> bool:
    return self._activation_until > 0.

  def update(self, enabled: bool, onroad: bool | None, manual_epoch: int, now: float):
    manual = manual_epoch != self.manual_epoch
    edge = onroad is not None and onroad != self.onroad
    option_edge = enabled != self.enabled
    if manual:
      self.owned_connection = ""
      self.target = None
      self._activation_until = 0.
    elif self.awaiting_activation and now >= self._activation_until:
      self._activation_until = 0.
      if self.target is None and self._scan_started:
        self.owned_connection = ""

    target = None
    if not enabled:
      if self.target is True:
        self.target = None
      if option_edge or not self._initialized:
        if self.owned_connection:
          target = False
          self.cleanup_owned_only = True
        else:
          self.target = None
    elif onroad is None:
      pass  # Pause a pending start until manager state is known again.
    elif not manual and (edge or option_edge or not self._initialized):
      if onroad:
        target = True
      elif self.onroad is True or self.owned_connection:
        target = False
        self.cleanup_owned_only = self.onroad is not True

    if target is not None:
      self.target = target
      self.deadline = now + self.TIMEOUT_SECONDS
      self.retry_at = now
      self._scan_started = False

    self.enabled, self.manual_epoch = enabled, manual_epoch
    self.current_onroad = onroad
    if onroad is not None:
      self.onroad = onroad
    self._initialized = True

  def action(self, state: TetheringState, now: float) -> TetheringAction | None:
    # NetworkManager can accept START before the adapter shows the hotspot.
    # If parking already triggered a scan, stop only that exact late activation.
    if self.awaiting_activation and state.hotspot and state.active_connection == self.owned_connection:
      self._activation_until = 0.
      if self.target is None and (not self.enabled or self.onroad is False):
        self.target = False
        self.cleanup_owned_only = True
        self.retry_at = now
        self._scan_started = False
    if self.target is None:
      return None
    if now >= self.deadline:
      self.target = None
      return None

    if self.target:
      if not self.enabled or self.current_onroad is not True:
        return None
      if state.hotspot and state.device_state == NMDeviceState.ACTIVATED:
        self.target = None
        return None
      if state.mode == 3 or state.device_state == NMDeviceState.DEACTIVATING:
        return None
      if self.owned_connection and state.active_connection == self.owned_connection:
        return None  # accepted activation is still progressing
      if state.device_state not in (NMDeviceState.DISCONNECTED, NMDeviceState.ACTIVATED, NMDeviceState.FAILED):
        return None
      action = TetheringAction.START
    else:
      if state.hotspot:
        if self.cleanup_owned_only and state.active_connection != self.owned_connection:
          self.owned_connection = ""
          self.target = None
          return None
        if state.device_state == NMDeviceState.DEACTIVATING:
          return None
        action = TetheringAction.STOP
      elif state.mode == 3 or state.device_state == NMDeviceState.DEACTIVATING:
        return None  # never scan while the radio is an AP or changing modes
      elif state.device_state in (NMDeviceState.DISCONNECTED, NMDeviceState.ACTIVATED):
        if not self.awaiting_activation:
          self.owned_connection = ""
        action = TetheringAction.SCAN
        if not self._scan_started:
          self._scan_started = True
          self.retry_at = now
      else:
        return None

    if now < self.retry_at:
      return None
    self.retry_at = now + self.RETRY_SECONDS
    return action

  def accepted(self, action: TetheringAction, now: float, active_connection: str = ""):
    if action == TetheringAction.START:
      self.owned_connection = active_connection
      self._activation_until = now + self.ACTIVATION_SECONDS
      self.retry_at = self._activation_until
    elif action == TetheringAction.STOP:
      self.retry_at = now + self.RETRY_SECONDS
    elif action == TetheringAction.SCAN:
      self.target = None
