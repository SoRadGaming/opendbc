"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

FORK(HONDA_ACCORD_9G_AU) push20: the driver's VSA OFF switch, told apart from a VSA fault.

carState.espDisabled is 0x1A4 ESP_DISABLED (b3.4), the VSA OFF lamp. Upstream treats it as a soft disable with "TAKE
CONTROL IMMEDIATELY", and brake320 (brake_ceiling.py) latched its fallback on it for the rest of the drive. On this car
nothing but the driver's switch has ever set it after the start-up bulb check: none of the 13 VSA fault episodes on disk
(DTC 32-11, 2026-10-01) lit it. Still, a fault that does is not ruled out, so this module confirms the switch only when
two ECUs agree, and anything else stays exactly push19's.

THE RULE. carStateSP.vsaOffSwitch is True from an ESP_DISABLED rising edge (0 -> 1 on two consecutive fresh 0x1A4 frames)
until ESP_DISABLED reads clear on CLEAR_FRAMES fresh frames in a row, when all of these hold at the edge:
  * the VSA's start-up window is over (VsaFaultMonitor.settled: 5 s from its first frame, restarted after a silence), so
    the bulb check - which lights b3.4 from the VSA's very first frame and so is never an edge anyway - cannot count;
  * the SCM's VSA button bit (0x1A6 b0.4, VSA_TOGGLE - a different ECU) is fresh and has been held HOLD_MIN-HOLD_MAX
    (0.25-1.5 s) at the edge, or was released at most RELEASE_MAX (0.2 s) before it after a hold of at least HOLD_MIN
    (a frame-phase tolerance; the button has been still down at every edge seen);
  * no fault indication: none of 0x1A4 b2.2, b2.3, b3.3, b6.0, b4.0 (from the VSA's first frame), b3.5, b3.6, b3.7,
    b4.1 or 0x1EA b6.2 (after the start-up window, which lights some of them), no carState.accFaulted (0x1B0
    BRAKE_ERROR, after the window), no carStateSP.vsaFault / vsaStoredFault, and no VSA fault monitor error - on this
    frame or at any time earlier in this drive.
Anything else with ESP_DISABLED set is "unconfirmed" and reads False: push19's behaviour, its brake320 latch included.
A fault indication at any time drops a confirmed switch to unconfirmed, and no switch is confirmed again for the rest of
the drive (this CarState's life, i.e. card's: the key cycle). b3.5 and b4.1 are in the guard although they also sit on
together, with braking working, in an older lamp state (comma_logs 00-87): the cost of that is only a false negative.
ESP_DISABLED clear on CLEAR_FRAMES consecutive fresh 0x1A4 frames is "on" again: no confirmation is needed to turn back on.

THE EVIDENCE (times from the route's first carState):
  route 06 (comma_logs 00000006): press 0.80 s, ESP_DISABLED set 0.53 s into it, button still down; a second press
    0.28 s after the release, ESP_DISABLED clear 0.53 s into it.
  route 191: OFF press at 511.875 s held 0.855 s, edge +0.532 s (released 0.323 s after it); ON press at 536.601 s held
    0.754 s, edge +0.531 s (released 0.222 s after it). No fault bit after 5 s anywhere in the route.
  All four edges came 0.530-0.532 s into the hold: the VSA acts on a ~0.5 s long press. 0x1A4 b4.3 (VSA_MODE_PULSE_B4_3)
  pulses for ~100 ms starting ~20 ms before each edge; it is logged here, not required.
  The rule over the 209 full-rate routes of the r1118 cache plus route 191: 2 switch edges, 0 unconfirmed.

Frames are CarState.update() calls (100 Hz, one per panda batch): CarState.update() is not handed a clock, so every
window here is counted in frames, as in vsa_fault.py. NEVER RAISES: this runs inside CarState.update(), where an
exception stops card and, with it, openpilot's 0x1FA. Anything unexpected reads as "not a switch", for the rest of the
drive.
"""
import math

from opendbc.car.carlog import carlog

LOG_TAG = "vsaswitch"

# VSA_STATUS (0x1A4)
ESP_DISABLED = "ESP_DISABLED"
MODE_PULSE = "VSA_MODE_PULSE_B4_3"
# fault bits no start-up bulb check has ever lit: counted from the VSA's first frame
FAULT_FROM_FIRST_FRAME = ("VSA_FAULT_LIVE_B2_2", "VSA_FAULT_LIVE_B2_3", "VSA_FAULT_LAMP_B3_3", "VSA_FAULT_LAMP_B6_0",
                          "VSA_FAULT_STORED_B4_0")
# lamp bits the bulb check (or the older lamp state) lights as well: counted only after the start-up window
FAULT_AFTER_STARTUP = ("VSA_FAULT_LAMP_B3_5", "VSA_FAULT_LAMP_B3_6", "VSA_FAULT_LAMP_B3_7", "VSA_FAULT_LAMP_B4_1")
# VEHICLE_DYNAMICS (0x1EA): after the start-up window
INERTIAL_INVALID = "VSA_FAULT_INERTIAL_INVALID"
# SCM_BUTTONS (0x1A6)
VSA_TOGGLE = "VSA_TOGGLE"

HOLD_MIN_FRAMES = 25       # 0.25 s: the shortest hold at the edge (the four seen: 0.530-0.532 s)
HOLD_MAX_FRAMES = 150      # 1.5 s: the longest
RELEASE_MAX_FRAMES = 20    # 0.2 s: released this long before the edge still counts (frame phase)
TOGGLE_STALE_FRAMES = 20   # 0x1A6 is 50 Hz: 0.2 s without a new frame is a missing message
VSA_SILENT_FRAMES = 50     # 0x1A4 is 50 Hz: 0.5 s without a new frame, as vsa_fault.py
CLEAR_FRAMES = 2           # fresh 0x1A4 frames with ESP_DISABLED clear before VSA reads back on

ON, SWITCH, UNCONFIRMED = "on", "switch", "unconfirmed"


def _on(sigs, name: str) -> bool:
  """One bit out of a CANParser signal dict. Anything but a finite non-zero number is False."""
  try:
    v = float(sigs[name])
  except (KeyError, TypeError, IndexError, ValueError):
    return False
  return math.isfinite(v) and v != 0.0


class VsaSwitchMonitor:
  def __init__(self):
    self.state = ON
    self.frame = 0
    self.fault_seen = ""         # the first fault indication this drive ("" if none): no switch is confirmed after it
    self.error = False           # this monitor raised: never a switch again this drive
    self._vsa_ts = 0
    self._vsa_silent = VSA_SILENT_FRAMES
    self._prev_esp: bool | None = None   # ESP_DISABLED on the previous fresh 0x1A4 frame, None after a silence
    self._clear = 0
    self._tog_ts = 0
    self._tog_silent = TOGGLE_STALE_FRAMES
    self._tog_held = False
    self._press_frame = 0        # the frame the current (or last) press began
    self._release_frame = 0      # the frame the last press ended
    self._last_hold = 0          # the last finished press, frames
    self._off_frame = 0          # the frame a confirmed switch began
    self.last_edge: dict = {}    # the last edge's classification, for the log and the tests

  @property
  def switch(self) -> bool:
    return self.state == SWITCH

  def update(self, vsa_ts: int, vsa, tog_ts: int, scm, dyn, settled: bool, acc_faulted: bool, vsa_fault: bool,
             vsa_stored_fault: bool, monitor_error: bool = False) -> bool:
    """One CarState frame. vsa_ts / tog_ts: the CANParser ts_nanos of VSA_STATUS / SCM_BUTTONS (0 = never received);
    vsa / scm / dyn: the signal dicts of VSA_STATUS, SCM_BUTTONS and VEHICLE_DYNAMICS; settled: VsaFaultMonitor.settled;
    acc_faulted: carState.accFaulted; vsa_fault / vsa_stored_fault: carStateSP's; monitor_error: VsaFaultMonitor raised.
    Returns carStateSP.vsaOffSwitch for this frame."""
    if self.error:
      return False
    try:
      return self._update(vsa_ts, vsa, tog_ts, scm, dyn, bool(settled), bool(acc_faulted), bool(vsa_fault),
                          bool(vsa_stored_fault), bool(monitor_error))
    except Exception:
      self.error = True
      self.state = UNCONFIRMED
      try:
        carlog.exception(f"{LOG_TAG}: the VSA switch monitor raised; no switch is confirmed for the rest of this drive")
      except Exception:
        pass
      return False

  def _faults(self, vsa, dyn, settled, acc_faulted, vsa_fault, vsa_stored_fault, monitor_error) -> list[str]:
    names = [s for s in FAULT_FROM_FIRST_FRAME if _on(vsa, s)]
    if settled:
      names += [s for s in FAULT_AFTER_STARTUP if _on(vsa, s)]
      if _on(dyn, INERTIAL_INVALID):
        names.append(INERTIAL_INVALID)
      if acc_faulted:
        names.append("accFaulted")
    names += [n for n, on in (("vsaFault", vsa_fault), ("vsaStoredFault", vsa_stored_fault),
                              ("vsaMonitorError", monitor_error)) if on]
    return names

  def _update(self, vsa_ts, vsa, tog_ts, scm, dyn, settled, acc_faulted, vsa_fault, vsa_stored_fault, monitor_error):
    self.frame += 1

    # the button (0x1A6): a press is a run of fresh frames with VSA_TOGGLE set
    if tog_ts and tog_ts != self._tog_ts:
      self._tog_ts = tog_ts
      self._tog_silent = 0
      held = _on(scm, VSA_TOGGLE)
      if held and not self._tog_held:
        self._press_frame = self.frame
      elif not held and self._tog_held:
        self._release_frame = self.frame
        self._last_hold = self.frame - self._press_frame
      self._tog_held = held
    else:
      self._tog_silent = min(self._tog_silent + 1, TOGGLE_STALE_FRAMES)
      if self._tog_silent >= TOGGLE_STALE_FRAMES:
        self._tog_held = False
        self._release_frame = self._last_hold = 0

    # the VSA (0x1A4)
    fresh = bool(vsa_ts) and vsa_ts != self._vsa_ts
    if fresh:
      self._vsa_ts = vsa_ts
      self._vsa_silent = 0
    else:
      self._vsa_silent = min(self._vsa_silent + 1, VSA_SILENT_FRAMES)
    if self._vsa_silent >= VSA_SILENT_FRAMES:
      # a missing VSA: nothing is known. Its frames resuming with ESP_DISABLED already set is no edge (unconfirmed).
      if self.state == SWITCH:
        self._log(f"{LOG_TAG}: VSA frames missing for {VSA_SILENT_FRAMES / 100:.1f} s during a switch episode; " +
                  "not a switch any more")
      self.state = ON
      self._prev_esp = None
      self._clear = 0
      return False

    faults = self._faults(vsa, dyn, settled, acc_faulted, vsa_fault, vsa_stored_fault, monitor_error)
    if faults and not self.fault_seen:
      self.fault_seen = "+".join(faults)
    if faults and self.state == SWITCH:
      self.state = UNCONFIRMED
      self._log(f"{LOG_TAG}: fault indication during a switch episode ({'+'.join(faults)}): unconfirmed, and no switch " +
                "is confirmed again this drive")

    if fresh:
      esp = _on(vsa, ESP_DISABLED)
      if esp:
        self._clear = 0
        if self.state == SWITCH:
          pass                       # still off: a clear shorter than CLEAR_FRAMES is no end, and no new edge
        elif self._prev_esp is False:
          self._edge(settled, faults, _on(vsa, MODE_PULSE))
        elif self.state == ON:
          self.state = UNCONFIRMED   # set without an edge: the bulb check, or frames resuming with it already set
      else:
        self._clear = min(self._clear + 1, CLEAR_FRAMES)
        if self._clear >= CLEAR_FRAMES and self.state != ON:
          if self.state == SWITCH:
            self._log(f"{LOG_TAG}: VSA back on after {(self.frame - self._off_frame) / 100:.2f} s")
          self.state = ON
      self._prev_esp = esp
    return self.state == SWITCH

  def _edge(self, settled: bool, faults: list[str], pulse: bool) -> None:
    """ESP_DISABLED has just risen on a fresh frame: switch or unconfirmed, decided now, on this frame - brake320
    reads the answer on the same frame."""
    since_press = self.frame - self._press_frame
    toggle_fresh = self._tog_silent < TOGGLE_STALE_FRAMES and self._tog_ts != 0
    why = []
    if not settled:
      why.append("inside the VSA's start-up window")
    if faults or self.fault_seen:
      why.append(f"fault indication ({'+'.join(faults) or self.fault_seen})")
    if not toggle_fresh:
      why.append("no fresh 0x1A6")
    held_ok = self._tog_held and HOLD_MIN_FRAMES <= since_press <= HOLD_MAX_FRAMES
    released_ok = (not self._tog_held and self._release_frame > 0 and self.frame - self._release_frame <= RELEASE_MAX_FRAMES
                   and self._last_hold >= HOLD_MIN_FRAMES and since_press <= HOLD_MAX_FRAMES)
    if toggle_fresh and not (held_ok or released_ok):
      if self._tog_held:
        why.append(f"VSA button held {since_press / 100:.2f} s at the edge (window {HOLD_MIN_FRAMES / 100:.2f}-" +
                   f"{HOLD_MAX_FRAMES / 100:.2f} s)")
      else:
        why.append("VSA button not held at the edge")
    self.last_edge = {"frame": self.frame, "switch": not why, "held": self._tog_held,
                      "since_press_s": since_press / 100 if (self._tog_held or released_ok) else None,
                      "pulse": pulse, "why": why}
    if why:
      self.state = UNCONFIRMED
      if settled:
        self._log(f"{LOG_TAG}: ESP_DISABLED set, not the driver's switch: {'; '.join(why)} - push19 behaviour")
    else:
      self.state = SWITCH
      self._off_frame = self.frame
      how = "held" if self._tog_held else f"released {(self.frame - self._release_frame) / 100:.2f} s before"
      self._log(f"{LOG_TAG}: VSA OFF by the driver's switch (button {how}, {since_press / 100:.2f} s after the press " +
                f"began; b4.3 pulse {'yes' if pulse else 'no'})")

  @staticmethod
  def _log(line: str) -> None:
    # carlog.error: errorLogMessage is in the qlog, and these lines are rare (one per press)
    try:
      carlog.error(line)
    except Exception:
      pass
