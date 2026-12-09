"""FORK(HONDA_ACCORD_9G_AU) push20: the driver's VSA OFF switch (vsa_switch.py), and the stand-down frame it must not touch.

What it must do:
  * a press held 0.25-1.5 s at ESP_DISABLED's rising edge, after the VSA's start-up window, with no fault indication
    this drive, is the switch - from the edge frame until ESP_DISABLED clears; a double press confirms each OFF edge;
  * anything else is not: a press too short or too long at the edge, no press, a stale 0x1A6, an edge inside the
    start-up window, a fault before or at the edge; a fault during an episode ends it, and none is confirmed again this
    drive; the bulb check is never a switch;
  * on the real frames of routes 06 and 191 (fixtures/vsa_switch_frames.json.gz, every bus-0 frame of 0x1A4, 0x1A6,
    0x1EA and 0x1B0 in one window each, grouped as the panda delivered them; t is ms from the route's first carState)
    carStateSP.vsaOffSwitch is set exactly over the two VSA OFF episodes, on the frame ESP_DISABLED rises, and brake320
    holds 255 over them without latching; on every fault fixture of test_vsa_fault.py it is never set;
  * the radar's stand-down 0x1A6 is byte-identical to push19's: on every 0x1A6 of both windows (push19's own output,
    computed with push19's code and DBC, is in the fixture), with the button held, and against openpilot's frames as
    logged on route 191;
  * no other Honda reports it, and nothing makes CarState.update() raise.
"""
import gzip
import json
import logging
import math
import random
import unittest
from pathlib import Path
from unittest import mock

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.honda import hondacan
from opendbc.car.honda.values import CAR, DBC
from opendbc.sunnypilot.car.honda import vsa_switch
from opendbc.sunnypilot.car.honda import test_vsa_fault as V
from opendbc.sunnypilot.car.honda.vsa_switch import VsaSwitchMonitor, HOLD_MIN_FRAMES, HOLD_MAX_FRAMES, \
  RELEASE_MAX_FRAMES, TOGGLE_STALE_FRAMES, VSA_SILENT_FRAMES, FAULT_FROM_FIRST_FRAME, FAULT_AFTER_STARTUP, \
  INERTIAL_INVALID, SWITCH, UNCONFIRMED, ON

FIXTURE = Path(__file__).parent / "fixtures" / "vsa_switch_frames.json.gz"
ELESYS = CAR.HONDA_ACCORD_9G_AU
ELESYS_DBC = DBC[ELESYS][Bus.pt]
SETTLE = 500   # VsaFaultMonitor.settled after this many frames of a fresh VSA


def load() -> dict:
  with gzip.open(FIXTURE, "rt") as f:
    return json.load(f)


FIX = load()
SCENARIOS = FIX["scenarios"]


class Sim:
  """The monitor at card's 100 Hz, with 0x1A4 and 0x1A6 arriving on every other frame (50 Hz) as on the car."""

  def __init__(self):
    self.m = VsaSwitchMonitor()
    self.frame = 0
    self.esp = 0
    self.btn = 0
    self.vsa_bits: dict = {}
    self.dyn_bits: dict = {}
    self.flags = dict(acc_faulted=False, vsa_fault=False, vsa_stored_fault=False, monitor_error=False)
    self.vsa_ts = 1_000_000_000
    self.tog_ts = 1_000_000_000
    self.vsa_alive = True
    self.tog_alive = True
    self.out: list[bool] = []

  def step(self, n: int = 1) -> bool:
    for _ in range(n):
      self.frame += 1
      if self.frame % 2 == 0:
        if self.vsa_alive:
          self.vsa_ts += 20_000_000
        if self.tog_alive:
          self.tog_ts += 20_000_000
      vsa = {"ESP_DISABLED": self.esp, **self.vsa_bits}
      self.out.append(self.m.update(self.vsa_ts, vsa, self.tog_ts, {"VSA_TOGGLE": self.btn}, dict(self.dyn_bits),
                                    settled=self.frame >= SETTLE, **self.flags))
    return self.out[-1]

  def settle(self) -> "Sim":
    self.step(SETTLE + 100)
    return self

  def press(self, edge_after: int, hold: int, toggle: bool = True) -> int:
    """The button down for `hold` frames; ESP_DISABLED toggles `edge_after` frames after it went down (on the next
    fresh 0x1A4 frame). Returns the frame index (into self.out) of the first frame after the toggle was written."""
    self.btn = 1
    edge_i = None
    for k in range(max(hold, edge_after + 4)):   # a few frames past the toggle: the edge is on the next fresh frame
      if k == hold:
        self.btn = 0
      if toggle and k == edge_after:
        self.esp ^= 1
        edge_i = len(self.out)
      self.step()
    self.btn = 0
    return edge_i  # ty: ignore[invalid-explicit-return]


def edge_value(sim: Sim, i: int) -> bool:
  """The output on the first fresh 0x1A4 frame at or after index i (the edge frame)."""
  return sim.out[i] or (i + 1 < len(sim.out) and sim.out[i + 1])


class TestTheRule(unittest.TestCase):
  def setUp(self):
    self.p = mock.patch.object(carlog, "level", logging.CRITICAL)
    self.p.start()

  def tearDown(self):
    self.p.stop()

  def test_a_press_is_the_switch_from_the_edge_until_vsa_is_on(self):
    s = Sim().settle()
    i = s.press(edge_after=53, hold=85)        # route 191: held 0.855 s, edge 0.532 s in
    self.assertFalse(any(s.out[:i]))
    self.assertTrue(edge_value(s, i), "set on the edge frame itself")
    self.assertTrue(all(s.out[i + 1:]), "and through the release")
    self.assertTrue(s.step(1000), "it latches like a toggle: still off long after the release")
    self.assertEqual(s.m.state, SWITCH)
    self.assertAlmostEqual(s.m.last_edge["since_press_s"], 0.53, delta=0.011)
    j = s.press(edge_after=53, hold=75)        # the ON press
    self.assertFalse(any(s.out[j + 4:]), "on again within two fresh 0x1A4 frames")
    self.assertEqual(s.m.state, ON)

  def test_a_double_press_confirms_each_off_edge(self):
    s = Sim().settle()
    for _ in range(3):
      i = s.press(edge_after=53, hold=80)
      self.assertTrue(edge_value(s, i))
      s.step(300)
      j = s.press(edge_after=53, hold=80)
      self.assertFalse(any(s.out[j + 4:]))
      s.step(28)   # route 06: the second press came 0.28 s after the first one's release

  def test_the_window(self):
    for edge_after, ok in ((HOLD_MIN_FRAMES - 4, False), (HOLD_MIN_FRAMES + 2, True), (53, True),
                           (HOLD_MAX_FRAMES - 2, True), (HOLD_MAX_FRAMES + 4, False), (300, False)):
      s = Sim().settle()
      i = s.press(edge_after=edge_after, hold=edge_after + 40)
      self.assertEqual(edge_value(s, i), ok, f"edge {edge_after} frames into the hold")
      self.assertEqual(s.m.state, SWITCH if ok else UNCONFIRMED)
      self.assertEqual(s.step(200), ok)

  def test_released_just_before_the_edge(self):
    # a frame-phase tolerance: the button has been still down at every edge on record
    for gap, ok in ((6, True), (RELEASE_MAX_FRAMES - 2, True), (RELEASE_MAX_FRAMES + 6, False)):
      s = Sim().settle()
      i = s.press(edge_after=40 + gap, hold=40)
      self.assertEqual(edge_value(s, i), ok, gap)
    s = Sim().settle()   # released before the edge after too short a hold
    i = s.press(edge_after=20, hold=10)
    self.assertFalse(edge_value(s, i))

  def test_no_press_is_unconfirmed(self):
    s = Sim().settle()
    s.esp = 1
    self.assertFalse(any(s.step() for _ in range(500)))
    self.assertEqual(s.m.state, UNCONFIRMED)
    self.assertEqual(s.m.last_edge["why"], ["VSA button not held at the edge"])
    s = Sim().settle()   # a press with no edge does nothing
    s.press(edge_after=53, hold=85, toggle=False)
    self.assertFalse(any(s.out))
    self.assertEqual(s.m.state, ON)

  def test_an_edge_inside_the_start_up_window_is_unconfirmed(self):
    s = Sim()
    s.step(200)
    i = s.press(edge_after=53, hold=85)
    self.assertFalse(edge_value(s, i))
    self.assertIn("inside the VSA's start-up window", s.m.last_edge["why"])
    self.assertFalse(s.step(800), "and it stays unconfirmed once the window is over")

  def test_the_bulb_check_is_never_a_switch(self):
    # ESP_DISABLED (and the bulb-check lamp bits) from the VSA's first frame, the button held throughout
    s = Sim()
    s.esp, s.btn = 1, 1
    s.vsa_bits = dict.fromkeys(FAULT_AFTER_STARTUP, 1)
    s.step(300)
    s.esp, s.btn, s.vsa_bits = 0, 0, {}
    s.step(400)
    self.assertFalse(any(s.out))
    # and the bulb check's lamp bits do not count as a fault this drive: a later press is the switch
    i = s.press(edge_after=53, hold=85)
    self.assertTrue(edge_value(s, i))

  def test_the_guard_is_exactly_these_bits(self):
    # push20 review (mutants M18, M19): the cases below loop over the module's own tuples, so dropping a bit from them
    # passed every test. The guard is pinned here by name - the DBC signals of the fault bits on record (vsa_fault.py)
    self.assertEqual(FAULT_FROM_FIRST_FRAME, ("VSA_FAULT_LIVE_B2_2", "VSA_FAULT_LIVE_B2_3", "VSA_FAULT_LAMP_B3_3",
                                              "VSA_FAULT_LAMP_B6_0", "VSA_FAULT_STORED_B4_0"))
    self.assertEqual(FAULT_AFTER_STARTUP, ("VSA_FAULT_LAMP_B3_5", "VSA_FAULT_LAMP_B3_6", "VSA_FAULT_LAMP_B3_7",
                                           "VSA_FAULT_LAMP_B4_1"))
    self.assertEqual(INERTIAL_INVALID, "VSA_FAULT_INERTIAL_INVALID")
    # and each one, named here, blocks a perfect press at the edge (the start-up-only ones after the window)
    for name in ("VSA_FAULT_LIVE_B2_2", "VSA_FAULT_LIVE_B2_3", "VSA_FAULT_LAMP_B3_3", "VSA_FAULT_LAMP_B6_0",
                 "VSA_FAULT_STORED_B4_0", "VSA_FAULT_LAMP_B3_5", "VSA_FAULT_LAMP_B3_6", "VSA_FAULT_LAMP_B3_7",
                 "VSA_FAULT_LAMP_B4_1", "VSA_FAULT_INERTIAL_INVALID"):
      s = Sim().settle()
      s.btn = 1
      s.step(52)
      if name == "VSA_FAULT_INERTIAL_INVALID":
        s.dyn_bits = {name: 1}
      else:
        s.vsa_bits = {name: 1}
      i = s.press(edge_after=1, hold=30)
      self.assertFalse(edge_value(s, i), name)
      self.assertIn(name, s.m.fault_seen, name)
    # every name is a real signal of the message it is read from (a typo would never be on)
    cp = CANParser(ELESYS_DBC, [("VSA_STATUS", 50), ("VEHICLE_DYNAMICS", 50)], 0)
    for name in FAULT_FROM_FIRST_FRAME + FAULT_AFTER_STARTUP:
      self.assertIn(name, cp.vl["VSA_STATUS"])
    self.assertIn(INERTIAL_INVALID, cp.vl["VEHICLE_DYNAMICS"])

  def test_a_fault_at_or_before_the_edge(self):
    cases = [("bit", b) for b in FAULT_FROM_FIRST_FRAME + FAULT_AFTER_STARTUP] + [("dyn", INERTIAL_INVALID)] + \
            [("flag", f) for f in ("acc_faulted", "vsa_fault", "vsa_stored_fault", "monitor_error")]
    for when in ("at", "before"):
      for kind, name in cases:
        s = Sim().settle()

        def put(on, kind=kind, name=name, s=s):
          if kind == "bit":
            s.vsa_bits = {name: 1} if on else {}
          elif kind == "dyn":
            s.dyn_bits = {name: 1} if on else {}
          else:
            s.flags[name] = on
        if when == "before":   # one frame of it, minutes earlier
          put(True)
          s.step(2)
          put(False)
          s.step(6000)
          i = s.press(edge_after=53, hold=85)
        else:
          s.btn = 1
          s.step(52)
          put(True)
          i = s.press(edge_after=1, hold=30)
        self.assertFalse(edge_value(s, i), f"{name} {when} the edge")
        self.assertFalse(any(s.out), f"{name} {when} the edge")
        self.assertTrue(s.m.fault_seen, name)

  def test_a_fault_during_an_episode_ends_it_for_the_rest_of_the_drive(self):
    s = Sim().settle()
    i = s.press(edge_after=53, hold=85)
    self.assertTrue(edge_value(s, i))
    s.step(500)
    s.vsa_bits = {"VSA_FAULT_LIVE_B2_2": 1}
    self.assertFalse(s.step(), "on the fault frame")
    s.vsa_bits = {}
    self.assertFalse(s.step(300), "a cleared fault does not bring it back")
    self.assertEqual(s.m.state, UNCONFIRMED)
    s.press(edge_after=53, hold=85)   # VSA on
    s.step(100)
    i = s.press(edge_after=53, hold=85)   # off again with a perfect press
    self.assertFalse(edge_value(s, i))
    self.assertFalse(s.step(100))
    self.assertTrue(any("fault indication" in w for w in s.m.last_edge["why"]))

  def test_a_stale_0x1a6_is_unconfirmed(self):
    s = Sim().settle()
    s.btn = 1
    s.step(30)
    s.tog_alive = False
    s.step(TOGGLE_STALE_FRAMES + 2)
    s.esp = 1
    s.step(4)
    self.assertFalse(any(s.out))
    self.assertIn("no fresh 0x1A6", s.m.last_edge["why"])

  def test_a_vsa_silence_ends_it_and_resuming_with_esp_set_is_unconfirmed(self):
    s = Sim().settle()
    i = s.press(edge_after=53, hold=85)
    self.assertTrue(edge_value(s, i))
    s.vsa_alive = False
    s.step(VSA_SILENT_FRAMES + 2)
    self.assertFalse(s.out[-1])
    s.vsa_alive = True
    self.assertFalse(s.step(1000), "no edge on resuming with ESP_DISABLED already set")
    self.assertEqual(s.m.state, UNCONFIRMED)

  def test_a_one_frame_clear_is_not_an_end(self):
    s = Sim().settle()
    i = s.press(edge_after=53, hold=85)
    self.assertTrue(edge_value(s, i))
    s.step(100)
    s.esp = 0
    s.step(2)     # one fresh 0x1A4 frame clear
    s.esp = 1
    self.assertTrue(all(s.out[-2:]) and s.step(200), "still the switch, and no new (unconfirmed) edge")

  def test_log_lines(self):
    s = Sim().settle()
    with mock.patch.object(vsa_switch.carlog, "error") as err:
      s.press(edge_after=53, hold=85)
      s.step(300)
      s.press(edge_after=53, hold=85)
      s.step(300)
    lines = [c[0][0] for c in err.call_args_list]
    self.assertEqual(len(lines), 2, lines)
    self.assertRegex(lines[0], r"^vsaswitch: VSA OFF by the driver's switch \(button held, 0\.5[23] s after the press began")
    self.assertTrue(lines[1].startswith("vsaswitch: VSA back on after"), lines[1])
    s = Sim().settle()
    s.esp = 1
    with mock.patch.object(vsa_switch.carlog, "error") as err:
      s.step(300)
    err.assert_called_once()
    self.assertIn("not the driver's switch", err.call_args[0][0])

  def test_never_raises(self):
    class Bad:
      def __getitem__(self, k):
        raise RuntimeError("boom")

      def __bool__(self):
        raise RuntimeError("boom")
    m = VsaSwitchMonitor()
    for args in [(None, None, None, None, None), ("x", {"ESP_DISABLED": "y"}, "z", {"VSA_TOGGLE": float("nan")}, {}),
                 (5, Bad(), 6, Bad(), Bad()), (7, {"ESP_DISABLED": math.inf}, 8, [], "dyn")]:
      self.assertFalse(m.update(*args, settled=True, acc_faulted=False, vsa_fault=False, vsa_stored_fault=False))  # ty: ignore[invalid-argument-type]
    m = VsaSwitchMonitor()
    self.assertFalse(m.update(1, {}, 1, {}, {}, settled=Bad(), acc_faulted=False, vsa_fault=False, vsa_stored_fault=False))  # ty: ignore[invalid-argument-type]
    self.assertTrue(m.error, "it raised inside")
    s = Sim().settle()
    s.m = m
    s.press(edge_after=53, hold=85)
    self.assertFalse(any(s.out), "and is never a switch again this drive")
    rng = random.Random(20)
    m = VsaSwitchMonitor()
    for k in range(3000):
      vals = [0, 1, None, float("nan"), "a", -1, 1e9]
      vsa = {n: rng.choice(vals) for n in ("ESP_DISABLED",) + FAULT_FROM_FIRST_FRAME + FAULT_AFTER_STARTUP}
      m.update(rng.choice([0, k, k // 2]), vsa, rng.choice([0, k]), {"VSA_TOGGLE": rng.choice(vals)},
               {INERTIAL_INVALID: rng.choice(vals)}, settled=rng.random() < 0.8, acc_faulted=rng.random() < 0.05,
               vsa_fault=False, vsa_stored_fault=False)


def replay(name: str, platform=ELESYS, batches=None):
  """A fixture window at 100 Hz through the real CarInterface, each real batch in the 10 ms slot it arrived in.
  Returns (ci, rows) with rows of (t_s, espDisabled, vsaOffSwitch, brake320 reason, brake320 hold, the CarController's
  brake320 ceiling after taking this frame's CarState)."""
  batches = batches if batches is not None else SCENARIOS[name]["batches"]
  ci = V.make_ci(platform)
  rows = []
  t = batches[0][0]
  i = 0
  with V.quiet_carlog():
    while t <= batches[-1][0] + V.DT_MS:
      frames = []
      while i < len(batches) and batches[i][0] < t + V.DT_MS:
        frames += [(addr, bytes.fromhex(h), 0) for addr, h in batches[i][1]]
        i += 1
      ret, ret_sp = ci.update([(int(t * 1e6), frames)])
      fb = getattr(ci.CS, "brake320_fallback", None)
      ceil = getattr(ci.CC, "brake320", None)
      if ceil is not None:
        ceil.update(ci.CS)
      rows.append((t / 1000.0, bool(ret.espDisabled), bool(ret_sp.vsaOffSwitch), getattr(fb, "reason", None),
                   getattr(fb, "hold", None), getattr(ceil, "counts", None)))
      t += V.DT_MS
  return ci, rows


def spans(rows, col):
  out, start, last = [], None, None
  for r in rows:
    if r[col] and start is None:
      start = r[0]
    elif not r[col] and start is not None:
      out.append((start, last))
      start = None
    last = r[0]
  if start is not None:
    out.append((start, last))
  return out


class TestRealFrames(unittest.TestCase):
  def check(self, name, n_episodes, edges_s):
    ci, rows = replay(name)
    esp = spans(rows, 1)
    sw = spans(rows, 2)
    self.assertEqual(len(sw), n_episodes, sw)
    self.assertEqual(len(esp), n_episodes, esp)
    for (e0, e1), (s0, s1), want in zip(esp, sw, edges_s, strict=True):
      self.assertEqual(s0, e0, "set on the very frame ESP_DISABLED rises")
      self.assertAlmostEqual(e0, want, delta=0.015)
      self.assertLessEqual(s1 - e1, 0.03, "and cleared with it (two fresh 0x1A4 frames)")
      self.assertGreaterEqual(s1, e1)
    self.assertTrue(all(r[3] == "" for r in rows), "brake320 never latches")
    self.assertEqual(spans(rows, 4), sw, "brake320 holds 255 exactly while the switch keeps VSA off")
    self.assertEqual({r[5] for r in rows if r[2]}, {255}, "the CarController's ceiling while VSA is off")
    self.assertEqual({r[5] for r in rows if not r[2]}, {320}, "and 320 before and after - not latched")
    self.assertEqual(rows[-1][5], 320)
    return ci, rows

  def test_route_06(self):
    # both presses: ESP_DISABLED set 0.53 s into the first, clear 0.53 s into the second
    self.check("06_switch", 1, [565.517])

  def test_route_191(self):
    # the OFF press at 511.875 (edge 512.407), the ON press at 536.601 (edge 537.133)
    ci, rows = self.check("191_switch", 1, [512.407])
    self.assertAlmostEqual(spans(rows, 2)[0][1], 537.133, delta=0.03)
    m = ci.CS._vsa_switch
    self.assertEqual(m.fault_seen, "", "no fault indication anywhere in the window")
    self.assertTrue(m.last_edge["switch"] and m.last_edge["held"] and m.last_edge["pulse"], m.last_edge)
    self.assertAlmostEqual(m.last_edge["since_press_s"], 0.532, delta=0.015)

  def test_the_fault_fixtures_are_never_the_switch(self):
    for name in V.SCENARIOS:
      _, rows = replay(name, batches=V.SCENARIOS[name]["batches"])
      self.assertFalse(any(r[2] for r in rows), name)

  def test_no_other_honda_reports_it(self):
    for platform in (CAR.HONDA_CIVIC, CAR.HONDA_CRV, CAR.ACURA_RDX):
      _, rows = replay("191_switch", platform=platform, batches=SCENARIOS["191_switch"]["batches"][::7])
      self.assertFalse(any(r[2] for r in rows), platform)


class TestDbc(unittest.TestCase):
  def test_vsa_toggle_and_the_pulse_parse_on_real_frames(self):
    cp = CANParser(ELESYS_DBC, [("SCM_BUTTONS", 50), ("VSA_STATUS", 50)], 0)
    seen = {0: 0, 1: 0}
    pulses = 0
    for t, frames in SCENARIOS["191_switch"]["batches"]:
      for addr, h in frames:
        if addr not in (0x1A6, 0x1A4):
          continue
        cp.update([(int(t * 1e6), [(addr, bytes.fromhex(h), 0)])])
        if addr == 0x1A6:
          v = cp.vl["SCM_BUTTONS"]["VSA_TOGGLE"]
          self.assertEqual(v, (int(h[:2], 16) >> 4) & 1)
          seen[int(v)] += 1
        else:
          pulses += cp.vl["VSA_STATUS"]["VSA_MODE_PULSE_B4_3"] == ((int(h[8:10], 16) >> 3) & 1) == 1
    self.assertEqual(seen[1], 81, "route 191: the button is set on 81 frames, all in the two presses")
    self.assertGreater(seen[0], 1000)
    self.assertGreaterEqual(pulses, 8, "two ~100 ms pulses at 50 Hz")


def _standdown(packer, cp, t_ns, hexd):
  cp.update([(t_ns, [(0x1A6, bytes.fromhex(hexd), 0)])])
  return hondacan.create_scm_buttons_no_cruise(packer, 2, cp.vl["SCM_BUTTONS"])


class TestStandDownByteIdentity(unittest.TestCase):
  def test_every_real_frame_is_push19s(self):
    """Every 0x1A6 of both windows - the presses included - through push20's packer and DBC, against push19's own
    output for the same frames (computed in the push19 tree, stored in the fixture)."""
    total = held = 0
    for name, sc in SCENARIOS.items():
      packer = CANPacker(ELESYS_DBC)
      cp = CANParser(ELESYS_DBC, [("SCM_BUTTONS", 50)], 0)
      ref = iter(sc["standdown_push19"])
      for t, frames in sc["batches"]:
        for addr, h in frames:
          if addr != 0x1A6:
            continue
          a, dat, bus = _standdown(packer, cp, int(t * 1e6), h)
          self.assertEqual((a, bus), (0x1A6, 2))
          self.assertEqual(dat.hex(), next(ref), f"{name} t={t} car {h}")
          self.assertEqual(dat[0] & 0x10, 0, "VSA_TOGGLE is 0 to the radar")
          total += 1
          held += (int(h[:2], 16) >> 4) & 1
      self.assertIsNone(next(ref, None), f"{name}: every reference frame compared")
    self.assertEqual(total, 749 + 1899)
    self.assertEqual(held, 161, "the presses are in the comparison")

  def test_with_the_button_held(self):
    """Synthetic SCM_BUTTONS with VSA_TOGGLE and everything else set: push20 equals push19's rule (every signal of
    push19's DBC copied, MAIN_ON and CRUISE_BUTTONS forced to 0) - i.e. VSA_TOGGLE 0 - and MAIN_ON stays 0."""
    rng = random.Random(1418)
    msg = CANPacker(ELESYS_DBC).dbc.name_to_msg["SCM_BUTTONS"]
    names = [s for s in msg.sigs if s not in ("CHECKSUM", "COUNTER")]
    self.assertIn("VSA_TOGGLE", names)
    for _ in range(300):
      vals = {n: rng.randint(0, (1 << msg.sigs[n].size) - 1) for n in names}
      vals["VSA_TOGGLE"] = 1
      p20, p19 = CANPacker(ELESYS_DBC), CANPacker(ELESYS_DBC)
      got = hondacan.create_scm_buttons_no_cruise(p20, 2, dict(vals, CHECKSUM=3, COUNTER=1))
      ref_vals = {n: v for n, v in vals.items() if n != "VSA_TOGGLE"}   # push19's DBC had no VSA_TOGGLE
      ref_vals["MAIN_ON"] = 0
      ref_vals["CRUISE_BUTTONS"] = 0
      want = p19.make_can_msg("SCM_BUTTONS", 2, ref_vals)
      self.assertEqual(got, want)
      self.assertEqual(got[1][0] & 0x10, 0)
      self.assertEqual(got[1][5] & 0x80, 0, "MAIN_ON (bit 47) is 0")
      # the zeroing line is load-bearing: copying every signal of push20's DBC without it would pass the button on
      naive = dict(vals, MAIN_ON=0, CRUISE_BUTTONS=0)
      self.assertTrue(CANPacker(ELESYS_DBC).make_can_msg("SCM_BUTTONS", 2, naive)[1][0] & 0x10)

  def test_against_openpilots_frames_logged_on_route_191(self):
    """The 40 car/openpilot pairs logged during route 191's two presses (push18: the same stand-down code). The counter
    and checksum are the packer's own run, so they are masked; the payload must match bit for bit."""
    packer = CANPacker(ELESYS_DBC)
    for car, op in FIX["onroad_pairs"]:
      self.assertTrue(int(car[:2], 16) & 0x10, "the button is held in every pair")
      cp = CANParser(ELESYS_DBC, [("SCM_BUTTONS", 50)], 0)
      _, dat, _ = _standdown(packer, cp, 1, car)
      want = bytes.fromhex(op)
      self.assertEqual(dat[:7], want[:7], car)
      self.assertEqual(dat[7] & 0xC0, want[7] & 0xC0, car)
      self.assertEqual(dat[7] & 0x0F, V.honda_checksum(0x1A6, bytes(dat[:7]) + bytes([dat[7] & 0xF0])), "checksum")
    self.assertEqual(len(FIX["onroad_pairs"]), 40)


class TestCarStateSPField(unittest.TestCase):
  def test_the_field_defaults_false_on_every_car(self):
    self.assertIs(structs.CarStateSP().vsaOffSwitch, False)


if __name__ == "__main__":
  unittest.main()
