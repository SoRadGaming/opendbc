"""FORK(HONDA_ACCORD_9G_AU): the soft final stop (elesys_stop.py), in isolation.

test_dynamic_tuning_integration.py section [19] drives the same code through the real
CarController (the gate, bit-identity elsewhere, the hold, odd inputs); this file pins the ceiling
itself: every timer, the grade term, and the invariants the skeptic review made conditions of
shipping it.

Most episodes ENTER with a light command (60 counts) and then ask for more, which is what the
stopping state looks like on the road: entered with a near-zero accel command (~100 counts with the
creep table), then longcontrol ramps toward stopAccel. The ceiling starts at max(cap, entry), so an
episode that entered at 180 would be held at 180, not at the cap.
"""
import math
import random
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.car import structs
from opendbc.sunnypilot.car.honda import elesys_stop as es

LongCtrlState = structs.CarControl.Actuators.LongControlState
DT = es.SOFT_STOP_DT
CAP = int(es.SOFT_STOP_ROLL_CB)
CAP_DOWNHILL_2_5 = CAP + 42                                # the cap on a 2.5 deg downhill (~17 counts per degree)
ENTRY = 60


def frames(seconds: float) -> int:
  return int(round(seconds / DT))


class Episode:
  """Feeds soft_stop_ceiling() one 50 Hz frame at a time and keeps what came out."""

  def __init__(self, entry=ENTRY, **kw):
    self.st = None
    self.out, self.ceilings, self.rising = [], [], []
    if entry is not None:
      self.step(entry, **kw)

  def step(self, cmd, wheels_zero=False, a_ego=-0.5, pitch=0.0, stopping=True, v_ego=0.6):
    o, self.st = es.soft_stop_ceiling(stopping, wheels_zero, v_ego, a_ego, pitch, cmd, self.st)
    self.out.append(o)
    self.ceilings.append(None if self.st is None else self.st.ceiling)
    self.rising.append(self.st is not None and self.st.rising)
    return o

  def run(self, n, cmd, **kw):
    return [self.step(cmd(i) if callable(cmd) else cmd, **kw) for i in range(n)]

  @property
  def s(self) -> es.SoftStopState:
    """self.st, for a test that expects a soft stop in progress (an assert, not an AttributeError, if none)."""
    assert self.st is not None, "no soft stop in progress"
    return self.st

  def first_rise(self):
    return next((i for i, r in enumerate(self.rising) if r), None)


class TestSoftStop(unittest.TestCase):
  def test_rolling_is_held_at_the_cap_until_the_wheels_read_zero(self):
    # v=0.6, aEgo=-0.5, the stopping ramp asking for 180: the cap, not 180, until wheel-zero
    ep = Episode()
    out = ep.run(frames(1.5), 180, a_ego=-0.5)
    self.assertEqual(set(out), {CAP})
    self.assertIsNone(ep.first_rise())
    # and the wheels reading zero does not lift it on the spot
    self.assertEqual(ep.step(180, wheels_zero=True), CAP)

  def test_entry_above_the_cap_is_the_ceiling_and_never_walks_down(self):
    ep = Episode(entry=160)
    self.assertEqual(ep.out, [160])                        # never below what entry was commanding
    self.assertEqual(ep.run(10, 200), [160] * 10)          # the ramp cannot add to it
    self.assertEqual(ep.run(5, 100), [100] * 5)            # a lower request passes straight through
    self.assertEqual(ep.run(5, 200), [160] * 5)            # and the ceiling is still 160, not the cap
    self.assertTrue(all(c == 160.0 for c in ep.ceilings))

  def test_entry_below_the_cap_passes_through(self):
    ep = Episode(entry=None)
    self.assertEqual([ep.step(c) for c in (0, 30, 90, CAP - 1, CAP, CAP + 1, 200)], [0, 30, 90, CAP - 1, CAP, CAP, CAP])

  def test_the_settle_timer_starts_at_wheel_zero_and_holds_the_cap(self):
    ep = Episode()
    ep.run(frames(0.5), 189)
    out = ep.run(frames(1.2), 189, wheels_zero=True)
    held = next(i for i, o in enumerate(out) if o > CAP)
    self.assertGreaterEqual(held * DT, 0.5)                # >= 0.5 s at the cap after wheel-zero
    self.assertLessEqual(held * DT, es.SOFT_STOP_SETTLE)
    self.assertEqual(ep.s.reason, "settle")
    rise = out[held:]
    self.assertEqual(rise[0], CAP + 5)                     # 250 counts/s: 5 per 50 Hz frame
    reached = rise.index(189)
    self.assertLessEqual(reached * DT, (189 - CAP) / es.SOFT_STOP_RISE + DT)   # 105 -> 189 in ~0.34 s
    self.assertEqual(set(rise[reached:]), {189})           # then today's hold, exactly
    self.assertFalse(ep.s.armed)                          # and the ceiling is out of the way

  def test_no_escape_while_the_brake_is_still_rising(self):
    # entered with 30 counts and aEgo -0.1 because pressure is still building: the audit's plain
    # 0.4 s escape fired here (ad 394.3, b0 391.0, d3 829.4). Only time AT the ceiling counts.
    ep = Episode(entry=None)
    out = ep.run(frames(0.9), lambda i: min(30 + 5 * i, 189), a_ego=-0.1)
    at_cap = out.index(CAP)                                # the ramp reaches the cap at 0.30 s (105; 0.38 s at 125)
    self.assertEqual(at_cap, (CAP - 30) // 5)
    self.assertIsNone(ep.first_rise())                     # no rise while it builds, nor for 0.6 s at the cap
    # round 10: only the firm-up moves it, and only after 0.3 s AT the ceiling (the brake's lag): 150 * 0.4 counts/s
    lag = frames(es.SOFT_STOP_AT_CEILING)
    self.assertEqual(set(out[at_cap:at_cap + lag]), {CAP})
    firm = (len(out) - at_cap - lag) * es.SOFT_STOP_FIRM_GAIN * 0.4 * DT
    self.assertAlmostEqual(ep.s.firm_cb, firm, delta=1e-6)
    self.assertEqual(max(out), int(ep.s.ceiling))
    self.assertAlmostEqual(ep.s.ceiling, CAP + firm, delta=1e-6)
    # it does escape, but only 0.3 s + 0.4 s after reaching the cap
    ep.run(frames(0.3), 189, a_ego=-0.1)
    self.assertEqual(ep.s.reason, "weak")
    self.assertAlmostEqual((ep.first_rise() - at_cap + 1) * DT, 0.3 + 0.4, delta=1e-9)

  def test_weak_decel_at_the_ceiling_rises(self):
    ep = Episode()
    ep.run(frames(1.0), 180, a_ego=-0.1)
    first, at_cap = ep.first_rise(), ep.out.index(CAP)
    self.assertIsNotNone(first)
    self.assertEqual(ep.s.reason, "weak")
    self.assertAlmostEqual((first - at_cap + 1) * DT, 0.3 + 0.4, delta=1e-9)
    # round 10: the firm-up had raised the ceiling 150 * 0.4 counts/s for the 0.4 s before the rise; the rise adds 5 a frame
    self.assertEqual(ep.out[first], int(ep.ceilings[first]))
    self.assertAlmostEqual(ep.ceilings[first], CAP + ep.s.firm_cb + es.SOFT_STOP_RISE * DT, delta=1e-6)
    self.assertEqual(set(ep.out[at_cap:at_cap + frames(es.SOFT_STOP_AT_CEILING)]), {CAP})

  def test_real_deceleration_at_the_ceiling_does_not_escape(self):
    ep = Episode()
    ep.run(frames(1.8), 180, a_ego=-0.3)
    self.assertIsNone(ep.first_rise())

  # --- round 10: the firm-up while rolling, and MAX_ROLL by entry speed ---------------------------------------------

  def test_firm_up_raises_the_ceiling_in_proportion_to_the_shortfall(self):
    for a_ego, short in ((-0.5, 0.0), (-0.8, 0.0), (-0.4, 0.1), (-0.3, 0.2), (-0.26, 0.24)):
      with self.subTest(a_ego=a_ego):
        ep = Episode()
        out = ep.run(frames(1.2), 180, a_ego=a_ego)
        self.assertIsNone(ep.first_rise())                 # no 250/s rise: aEgo is beyond -0.25
        counted = len(out) - frames(es.SOFT_STOP_AT_CEILING)    # frames after 0.3 s at the ceiling
        self.assertAlmostEqual(ep.s.firm_cb, counted * es.SOFT_STOP_FIRM_GAIN * short * DT, delta=1e-6)
        self.assertEqual(out[-1], int(ep.ceilings[-1]))
        self.assertAlmostEqual(ep.ceilings[-1], CAP + ep.s.firm_cb, delta=1e-6)
        self.assertTrue(all(b >= a for a, b in zip(ep.ceilings, ep.ceilings[1:], strict=False)))

  def test_firm_up_is_bounded_and_unknown_counts_as_the_most(self):
    for a_ego in (0.5, 3.0, float("nan"), None):
      with self.subTest(a_ego=a_ego):
        ep = Episode()
        ep.run(frames(0.3), 180, a_ego=-0.6)               # 0.3 s at the ceiling, decelerating
        before = ep.s.ceiling
        ep.step(180, a_ego=a_ego)
        self.assertAlmostEqual(ep.s.ceiling - before, es.SOFT_STOP_FIRM_GAIN * es.SOFT_STOP_FIRM_MAX_ERR * DT, delta=1e-9)

  def test_firm_up_only_while_the_ceiling_is_what_holds_the_brake(self):
    ep = Episode()
    ep.run(frames(1.0), 90, a_ego=0.0)                     # the command is under the ceiling: nothing to firm
    self.assertEqual(ep.s.firm_cb, 0.0)
    self.assertEqual(set(ep.out[1:]), {90})
    ep = Episode()
    ep.run(frames(0.2), 180, a_ego=-0.6)
    ep.run(frames(0.5), 180, wheels_zero=True, a_ego=0.0)  # wheels at zero: aEgo means nothing, the ceiling is frozen
    self.assertEqual(ep.s.firm_cb, 0.0)
    self.assertEqual(ep.s.ceiling, float(CAP))

  def test_firm_up_never_raises_the_command_and_stops_once_rising(self):
    ep = Episode()
    cmds = [120] * 40 + [200] * (frames(1.9) - 40)
    out = ep.run(len(cmds), lambda i: cmds[i], a_ego=-0.1)
    self.assertTrue(all(o <= c for o, c in zip(out, cmds, strict=False)))
    self.assertEqual(ep.s.reason, "weak")
    firm = ep.s.firm_cb
    ep.run(frames(0.3), 200, a_ego=-0.1)
    self.assertEqual(ep.s.firm_cb, firm)                  # once the rise has started the firm-up adds nothing

  def test_firm_up_constants_and_its_rate(self):
    # round 10's numbers pinned, not read back: 150 counts/s per m/s^2 short of 0.5 m/s^2, the shortfall capped at 0.5, so
    # the firm-up never climbs faster than 75 counts/s (the rise is 250)
    self.assertEqual((es.SOFT_STOP_FIRM_DECEL, es.SOFT_STOP_FIRM_GAIN, es.SOFT_STOP_FIRM_MAX_ERR), (0.5, 150., 0.5))
    self.assertEqual((es.SOFT_STOP_MAX_ROLL, es.SOFT_STOP_MAX_ROLL_FROM_V, es.SOFT_STOP_MAX_ROLL_PER_MS), (1.9, 0.6, 2.5))
    for a_ego in (-0.4, 0.0, 2.0, float("nan")):
      with self.subTest(a_ego=a_ego):
        ep = Episode()
        ep.run(frames(1.5), 230, a_ego=a_ego)
        self.assertGreater(ep.s.firm_cb, 0.0)
        steps = [ep.ceilings[i + 1] - ep.ceilings[i] for i in range(len(ep.ceilings) - 1) if not ep.rising[i + 1]]   # before the rise
        self.assertLessEqual(max(steps), 75. * DT + 1e-9)
        if a_ego != -0.4:                                     # at the most shortfall it is exactly 75 counts/s
          self.assertAlmostEqual(max(steps), 75. * DT, delta=1e-9)

  def test_firm_up_stops_when_the_command_drops_under_the_firmed_ceiling(self):
    ep = Episode()
    ep.run(frames(0.8), 180, a_ego=-0.3)                     # firmed up for 0.5 s at 30 counts/s
    firm, ceiling = ep.s.firm_cb, ep.s.ceiling
    self.assertGreater(firm, 0.0)
    out = ep.run(frames(0.6), 90, a_ego=-0.3)                # the command falls under it: it no longer holds the brake
    self.assertEqual(set(out), {90})
    self.assertEqual((ep.s.firm_cb, ep.s.ceiling), (firm, ceiling))
    self.assertIsNone(ep.first_rise())

  def test_max_roll_grows_with_the_entry_speed(self):
    self.assertEqual(es.soft_stop_max_roll(0.3), es.SOFT_STOP_MAX_ROLL)
    self.assertEqual(es.soft_stop_max_roll(0.6), es.SOFT_STOP_MAX_ROLL)
    self.assertAlmostEqual(es.soft_stop_max_roll(0.8), 2.4, delta=1e-9)
    self.assertAlmostEqual(es.soft_stop_max_roll(1.2), 3.4, delta=1e-9)
    self.assertAlmostEqual(es.soft_stop_max_roll(5.0), 3.4, delta=1e-9)      # bounded by the entry-speed bound
    self.assertEqual(es.soft_stop_max_roll(float("nan")), es.SOFT_STOP_MAX_ROLL)
    for v, expect in ((0.6, 1.9), (0.8, 2.4), (1.0, 2.9)):
      with self.subTest(v=v):
        ep = Episode(v_ego=v)
        ep.run(frames(4.0), 189, a_ego=-0.6)               # decelerating, never reaching wheel-zero
        self.assertEqual(ep.s.reason, "max_roll")
        self.assertAlmostEqual((ep.first_rise() + 1) * DT, expect, delta=DT / 2)

  def test_one_real_deceleration_frame_restarts_the_weak_count(self):
    ep = Episode()
    ep.run(frames(0.3), 180, a_ego=-0.5)                   # 0.3 s at the ceiling
    ep.run(frames(0.3), 180, a_ego=-0.1)
    ep.step(180, a_ego=-0.6)
    ep.run(frames(0.38), 180, a_ego=-0.1)
    self.assertIsNone(ep.first_rise())
    ep.run(frames(0.04), 180, a_ego=-0.1)
    self.assertEqual(ep.s.reason, "weak")

  def test_leaving_the_ceiling_restarts_the_at_ceiling_count(self):
    ep = Episode()
    ep.run(frames(0.28), 180, a_ego=-0.1)
    ep.step(100, a_ego=-0.1)                               # the command drops below the ceiling
    ep.run(frames(0.68), 180, a_ego=-0.1)                  # 0.68 s < 0.3 + 0.4 again
    self.assertIsNone(ep.first_rise())
    ep.step(180, a_ego=-0.1)
    self.assertEqual(ep.s.reason, "weak")

  def test_the_cap_is_grade_aware(self):
    add = es.soft_stop_cap(math.radians(-2.5)) - es.SOFT_STOP_ROLL_CB
    self.assertAlmostEqual(add, 42.0, delta=0.5)          # ~42 counts at -2.5 deg
    per_deg = es.soft_stop_cap(math.radians(-1.0)) - es.SOFT_STOP_ROLL_CB
    self.assertAlmostEqual(per_deg, 17.0, delta=0.3)
    self.assertEqual(es.soft_stop_cap(math.radians(2.5)), es.SOFT_STOP_ROLL_CB)   # uphill: the flat cap
    self.assertEqual(es.soft_stop_cap(0.0), es.SOFT_STOP_ROLL_CB)
    ep = Episode(pitch=math.radians(-2.5))
    self.assertEqual(ep.run(5, 200, pitch=math.radians(-2.5)), [CAP_DOWNHILL_2_5] * 5)

  def test_a_steeper_downhill_raises_the_ceiling_and_a_gentler_one_does_not_lower_it(self):
    ep = Episode()
    self.assertEqual(ep.run(5, 200, pitch=0.0)[-1], CAP)
    self.assertEqual(ep.run(5, 200, pitch=math.radians(-2.5))[-1], CAP_DOWNHILL_2_5)
    self.assertEqual(ep.run(5, 200, pitch=0.0)[-1], CAP_DOWNHILL_2_5)
    self.assertEqual(ep.run(5, 200, pitch=math.radians(3.0))[-1], CAP_DOWNHILL_2_5)

  def test_no_usable_pitch_means_no_grade_term(self):
    for pitch in (None, float("nan"), float("inf"), -float("inf"), 4.0, "downhill", object()):
      with self.subTest(pitch=pitch):
        self.assertEqual(es.soft_stop_cap(pitch), es.SOFT_STOP_ROLL_CB)
        ep = Episode(pitch=pitch)
        self.assertEqual(ep.run(3, 200, pitch=pitch), [CAP] * 3)

  def test_moving_again_after_wheel_zero_rises_immediately(self):
    ep = Episode()
    ep.run(frames(0.4), 180)
    ep.run(frames(0.2), 180, wheels_zero=True)
    self.assertIsNone(ep.first_rise())
    o = ep.step(180, wheels_zero=False)
    self.assertEqual(ep.s.reason, "moving")
    self.assertEqual(o, CAP + 5)

  def test_entered_at_standstill_is_never_capped(self):
    ep = Episode(entry=189, wheels_zero=True)
    self.assertEqual(ep.run(frames(0.5), 189, wheels_zero=True), [189] * frames(0.5))
    self.assertEqual(ep.run(frames(0.5), 200, wheels_zero=False), [200] * frames(0.5))   # creeping
    self.assertFalse(ep.s.armed)

  def test_outside_the_stopping_gate_there_is_no_cap_and_the_state_resets(self):
    ep = Episode()
    ep.run(10, 180)
    self.assertEqual(ep.step(180, stopping=False), 180)
    self.assertIsNone(ep.st)
    self.assertEqual(ep.step(150), 150)                    # a fresh stop: entry 150 is the ceiling
    self.assertEqual(ep.s.ceiling, 150.0)
    self.assertEqual(ep.s.t, DT)

  def test_max_roll_bounds_the_soft_phase(self):
    ep = Episode()
    ep.run(frames(3.0), 189, a_ego=-0.6)                   # decelerating, never reaching wheel-zero
    first = ep.first_rise()
    self.assertEqual(ep.s.reason, "max_roll")
    self.assertAlmostEqual((first + 1) * DT, es.SOFT_STOP_MAX_ROLL, delta=DT / 2)
    self.assertEqual(set(ep.out[1:first]), {CAP})
    done = next(i for i, c in enumerate(ep.ceilings) if c >= es.SOFT_STOP_DONE_CB)
    self.assertLessEqual((done + 1) * DT, es.SOFT_STOP_MAX_ROLL + (255 - CAP) / es.SOFT_STOP_RISE + 2 * DT)
    self.assertFalse(ep.s.armed)

  def test_max_roll_counts_from_entry_not_rolling_time(self):
    # rolling 1.6 s, then the wheels read zero: the settle would end 2.15 s after entry, but MAX_ROLL
    # is absolute, so the rise starts 1.9 s after entry, during the settle
    ep = Episode()
    ep.run(frames(1.6) - 1, 189, a_ego=-0.6)
    self.assertIsNone(ep.first_rise())
    ep.run(frames(0.8), 189, wheels_zero=True)
    first = ep.first_rise()
    self.assertEqual(ep.s.reason, "max_roll")
    self.assertAlmostEqual((first + 1) * DT, es.SOFT_STOP_MAX_ROLL, delta=DT / 2)
    self.assertLess(ep.s.still_t, es.SOFT_STOP_SETTLE + 0.3)
    # and the settle reason still wins when it comes first (every replayed stop: at most 1.82 s)
    ep = Episode()
    ep.run(frames(1.2) - 1, 189, a_ego=-0.6)
    ep.run(frames(0.8), 189, wheels_zero=True)
    self.assertEqual(ep.s.reason, "settle")

  def test_entry_speed_bound(self):
    # above 1.2 m/s (measured entries reach 1.08) the stop is today's: no ceiling, never armed
    for v in (1.21, 2.5, float("nan"), float("inf"), None, "fast"):
      with self.subTest(v=v):
        ep = Episode(v_ego=v)
        out = ep.run(frames(2.0), 189, a_ego=-0.8, v_ego=0.5)   # later frames do not re-arm it
        self.assertEqual(ep.out[0], ENTRY)
        self.assertEqual(set(out), {189})
        self.assertFalse(ep.s.armed)
        self.assertEqual(ep.s.skip, "speed")
    ep = Episode(v_ego=es.SOFT_STOP_MAX_ENTRY_V)                # at the bound: armed
    self.assertEqual(set(ep.run(10, 189, v_ego=3.0)), {CAP})    # and a later speed does not disarm it
    self.assertTrue(ep.s.armed)
    self.assertEqual(ep.s.skip, "")
    ep = Episode(v_ego=2.0, wheels_zero=True)                   # at standstill it is not a speed skip
    self.assertEqual(ep.s.skip, "")

  def test_rising_is_monotone(self):
    ep = Episode()
    ep.run(frames(0.3), 180)
    ep.run(frames(0.1), 180, wheels_zero=True)
    ep.step(180, wheels_zero=False)                        # moving again: rising
    ep.run(5, 180, a_ego=-2.0, wheels_zero=True)           # strong decel and wheel-zero do not stop it
    ep.run(5, 180, a_ego=-2.0)
    rising = ep.ceilings[ep.first_rise():]
    for a, b in zip(rising, rising[1:], strict=False):
      self.assertAlmostEqual(b - a, es.SOFT_STOP_RISE * DT)

  def test_invariants_on_random_episodes(self):
    # Whatever the inputs: never above the command, never below min(command, entry command), the
    # ceiling never falls, and the whole soft phase ends inside MAX_ROLL (from entry) + the rise.
    rng = random.Random(20261001)
    bound = es.SOFT_STOP_MAX_ROLL + (255 - CAP) / es.SOFT_STOP_RISE + 2 * DT
    for _ in range(400):
      ep = Episode(entry=None)
      entry = None
      p_zero = rng.choice([0.0, 0.05, 0.3])
      for i in range(frames(4.0)):
        cmd = rng.choice([0, rng.randint(0, 255), 189, 254])
        o = ep.step(cmd, wheels_zero=rng.random() < p_zero, a_ego=rng.choice([-1.0, -0.2, 0.1, float("nan")]),
                    pitch=rng.choice([0.0, math.radians(-3), math.radians(3), None, float("nan")]))
        entry = cmd if entry is None else entry
        self.assertLessEqual(o, cmd)
        self.assertGreaterEqual(o, min(cmd, entry))
        if i:
          self.assertGreaterEqual(ep.ceilings[i], ep.ceilings[i - 1])
        if ep.s.armed and (i + 1) * DT > bound:
          self.fail(f"soft phase still armed after {(i + 1) * DT:.2f} s")

  def test_the_cap_is_105_and_stays_inside_the_pumps_crawl_run(self):
    # round 8 (proposal 5): 125 -> 105 for a softer last half-metre. It must stay ABOVE the crawl threshold of both pump
    # rules (C1b and v5 run the pump continuously at 0.15 <= v < 2.5 m/s while the command is above 100 counts): then
    # min(c, cap) > 100 exactly when c > 100, so the crawl run pumps the same frames it did with 125.
    from opendbc.car.honda.carcontroller import ELESYS_PUMP_C1B_CRAWL, ELESYS_PUMP_BIG_RISE
    self.assertEqual(es.SOFT_STOP_ROLL_CB, 105.)
    self.assertGreater(CAP, ELESYS_PUMP_C1B_CRAWL)
    for c in range(256):
      self.assertEqual(min(c, CAP) > ELESYS_PUMP_C1B_CRAWL, c > ELESYS_PUMP_C1B_CRAWL, c)
    # the rise to today's 189 hold is more than BIG_RISE over the cap, so C1b still delivers it at standstill
    self.assertGreater(189 - CAP, ELESYS_PUMP_BIG_RISE)
    # and a 105-capped roll is held at 105 on the flat, 105 + ~17 per degree of downhill
    ep = Episode()
    self.assertEqual(set(ep.run(frames(1.0), 189)), {105})
    self.assertAlmostEqual(es.soft_stop_cap(math.radians(-1.0)), 105 + 17.0, delta=0.3)

  def test_done_follows_the_brake_blocks_ceiling(self):
    # brake320: the CarController passes its own ceiling (320, or 255 after the VSA fallback) as done_cb. The ceiling
    # disarms only once it reaches it; on any command up to 255 the output is the default's (255) frame for frame,
    # and a command above 255 in a stop is capped smoothly up to 320 instead of jumping when the ceiling passes 255
    def run(done_cb, cmds, wheels):
      st, out, armed = None, [], []
      for c, w in zip(cmds, wheels, strict=True):
        o, st = es.soft_stop_ceiling(True, w, 0.6, -0.5, 0.0, c, st, done_cb=done_cb)
        out.append(o)
        armed.append(st is not None and st.armed)
      return out, armed
    rng = random.Random(320)
    for _ in range(300):
      n = frames(4.0)
      cmds = [rng.choice([0, rng.randint(0, 255), 189, 255]) for _ in range(n)]
      wheels = [rng.random() < 0.3 for _ in range(n)]
      self.assertEqual(run(255, cmds, wheels)[0], run(320, cmds, wheels)[0])
      self.assertEqual(run(255, cmds, wheels), run(es.SOFT_STOP_DONE_CB, cmds, wheels))
    cmds = [60] + [300] * frames(4.0)
    wheels = [False] * frames(1.0) + [True] * (frames(3.0) + 1)
    out255, armed255 = run(255, cmds, wheels)
    out320, armed320 = run(320, cmds, wheels)
    self.assertEqual(max(out320), 300)
    # from the cap (105, the frame after entry) on: with 320 the capped 300 comes back at the rise rate; with 255 the
    # ceiling disarms at 255 and the command jumps to 300
    self.assertTrue(all(b - a <= es.SOFT_STOP_RISE * DT + 1 for a, b in zip(out320[1:], out320[2:], strict=False)))
    self.assertGreater(max(b - a for a, b in zip(out255[1:], out255[2:], strict=False)), 40)
    self.assertLess(armed255.index(False, 1), armed320.index(False, 1))
    self.assertEqual(es.SOFT_STOP_DONE_CB, 255.)

  def test_unknown_deceleration_counts_as_not_slowing(self):
    ep = Episode()
    ep.run(frames(0.8), 180, a_ego=float("nan"))
    self.assertEqual(ep.s.reason, "weak")                 # falls back toward today's ramp, never a longer cap


def cs(v_raw=0.6, standstill=False, a_ego=-0.5, gas=False, brake=False, v_ego=None):
  return SimpleNamespace(out=SimpleNamespace(vEgo=v_raw if v_ego is None else v_ego, vEgoRaw=v_raw, standstill=standstill,
                                             aEgo=a_ego, gasPressed=gas, brakePressed=brake))


def cc(state=LongCtrlState.stopping, long_active=True):
  return SimpleNamespace(longActive=long_active, actuators=SimpleNamespace(longControlState=state))


class Tuner:
  def __init__(self, pitch=0.0):
    self.pitch = pitch

  def filtered_pitch(self):
    if isinstance(self.pitch, Exception):
      raise self.pitch
    return self.pitch


class Harness:
  """ElesysSoftStop entered the way the road enters it: one light frame, then the ramp."""

  def __init__(self, c_s=None, tuner=None):
    self.ss = es.ElesysSoftStop()
    self.tuner = Tuner() if tuner is None else tuner
    self.out = [self.ss.update(cc(), cs() if c_s is None else c_s, ENTRY, self.tuner)]

  def run(self, n, c_s, cmd=180, c_c=None):
    self.out = [self.ss.update(cc() if c_c is None else c_c, c_s, cmd, self.tuner) for _ in range(n)]
    return self.out

  @property
  def state(self) -> es.SoftStopState:
    """ss.state, for a test that expects a soft stop in progress (an assert, not an AttributeError, if none)."""
    assert self.ss.state is not None, "no soft stop in progress"
    return self.ss.state


class TestElesysSoftStop(unittest.TestCase):
  def test_the_wheels_not_vego_start_the_settle_timer(self):
    h = Harness()
    h.run(frames(0.4), cs(v_raw=0.6))
    # vEgo has smoothed below 0.15 but XMISSION_SPEED still reads ~0.3: still rolling, still capped
    self.assertEqual(set(h.run(frames(0.6), cs(v_raw=0.3, v_ego=0.1, a_ego=-0.6))), {CAP})
    self.assertFalse(h.state.wheels_zero_seen)
    self.assertEqual(set(h.run(frames(0.5), cs(v_raw=0.0, v_ego=0.0))), {CAP})   # still settling
    self.assertTrue(h.state.wheels_zero_seen)
    self.assertGreater(max(h.run(frames(0.3), cs(v_raw=0.0, v_ego=0.0))), CAP)

  def test_the_entry_speed_is_vego(self):
    # XMISSION_SPEED is not the entry speed: vEgo is. And an unknown vEgo means no ceiling.
    self.assertEqual(set(Harness(c_s=cs(v_raw=0.9, v_ego=1.3)).run(5, cs())), {180})
    self.assertEqual(set(Harness(c_s=cs(v_raw=1.3, v_ego=0.9)).run(5, cs())), {CAP})
    for v in (float("nan"), float("inf")):
      with self.subTest(v=v):
        self.assertEqual(set(Harness(c_s=cs(v_ego=v)).run(5, cs())), {180})
    missing = SimpleNamespace(out=SimpleNamespace(vEgoRaw=0.6, standstill=False, aEgo=-0.5, gasPressed=False, brakePressed=False))
    self.assertEqual(set(Harness(c_s=missing).run(5, cs())), {180})

  def test_what_reads_as_the_wheels_at_zero(self):
    self.assertTrue(es.wheels_read_zero(cs(v_raw=0.2, standstill=True)))
    self.assertTrue(es.wheels_read_zero(cs(v_raw=0.0)))
    self.assertFalse(es.wheels_read_zero(cs(v_raw=0.29)))
    self.assertFalse(es.wheels_read_zero(cs(v_raw=0.3, v_ego=0.05)))     # vEgo is not the wheels
    # missing or broken readings count as zero: the fallback is today's behavior, not a longer cap
    self.assertTrue(es.wheels_read_zero(cs(v_raw=float("nan"))))
    self.assertTrue(es.wheels_read_zero(SimpleNamespace(out=SimpleNamespace())))

  def test_pid_state_long_active_false_and_the_pedals_reset_it(self):
    for label, kw_cc, kw_cs in (("pid", dict(state=LongCtrlState.pid), {}),
                                ("starting", dict(state=LongCtrlState.starting), {}),
                                ("off", dict(state=LongCtrlState.off), {}),
                                ("longActive false", dict(long_active=False), {}),
                                ("gas", {}, dict(gas=True)),
                                ("brake", {}, dict(brake=True))):
      with self.subTest(label):
        h = Harness()
        self.assertEqual(set(h.run(10, cs())), {CAP})
        self.assertIsNotNone(h.ss.state)
        self.assertEqual(h.run(1, cs(**kw_cs), c_c=cc(**kw_cc)), [180])
        self.assertIsNone(h.ss.state)

  def test_the_tuner_pitch_feeds_the_cap(self):
    self.assertEqual(Harness(tuner=Tuner(math.radians(-2.5))).run(3, cs(), cmd=200), [CAP_DOWNHILL_2_5] * 3)
    for pitch in (None, float("nan"), ValueError("no pose")):
      with self.subTest(pitch=pitch):
        self.assertEqual(Harness(tuner=Tuner(pitch)).run(3, cs(), cmd=200), [CAP] * 3)
    ss = es.ElesysSoftStop()
    ss.update(cc(), cs(), ENTRY, None)
    self.assertEqual(ss.update(cc(), cs(), 200, None), CAP)   # no tuner at all: the flat cap

  def test_the_rise_line_carries_the_firm_up_and_the_entry_speed(self):
    # round 10: the next-drive check reads `firm=` and `v=` off the rise line
    with mock.patch.object(es.carlog, "info") as info:
      h = Harness(c_s=cs(v_raw=0.8))
      h.run(frames(1.0), cs(v_raw=0.5, a_ego=-0.3))           # at the ceiling, slowing 0.2 short of 0.5: it firms up
      h.run(frames(1.0), cs(v_raw=0.0, a_ego=-0.3))           # the wheels at zero: the settle rise
      lines = [c.args[0] for c in info.call_args_list]
    self.assertEqual(len(lines), 1, lines)
    firm = h.state.firm_cb
    self.assertGreater(firm, 0.0)
    self.assertTrue(lines[0].startswith("hondastop rise=settle "), lines[0])
    self.assertTrue(lines[0].endswith(f" firm={firm:.0f} v=0.80"), lines[0])

  def test_never_raises_and_never_raises_the_command(self):
    odd = [(None, cs()), (cc(), None), (cc(), SimpleNamespace()), (SimpleNamespace(), cs()),
           (cc(), SimpleNamespace(out=SimpleNamespace(gasPressed=False, brakePressed=False)))]
    for c, s in odd:
      ss = es.ElesysSoftStop()
      for cmd in (0, 125, 180, 254):
        self.assertEqual(ss.update(c, s, cmd, Tuner()), cmd)
    h = Harness()
    with mock.patch.object(es, "soft_stop_ceiling", side_effect=RuntimeError("boom")):
      self.assertEqual(h.run(1, cs()), [180])
    self.assertIsNone(h.ss.state)
    with mock.patch.object(es, "soft_stop_ceiling", return_value=(250, None)):
      self.assertEqual(h.run(1, cs()), [180])              # an answer above the command is refused
    with mock.patch.object(es, "soft_stop_ceiling", return_value=(-3, None)):
      self.assertEqual(h.run(1, cs()), [180])              # and so is a negative one

  def test_one_log_line_per_stop(self):
    with mock.patch.object(es.carlog, "info") as info:
      h = Harness()
      h.run(frames(0.5), cs(v_raw=0.5))
      h.run(frames(1.5), cs(v_raw=0.0))
      lines = [c.args[0] for c in info.call_args_list]
      self.assertEqual(len(lines), 1, lines)
      self.assertTrue(lines[0].startswith("hondastop rise=settle "), lines[0])
      info.reset_mock()
      h = Harness()
      h.run(frames(0.5), cs(v_raw=0.5))
      h.run(1, cs(v_raw=0.5), c_c=cc(state=LongCtrlState.pid))
      lines = [c.args[0] for c in info.call_args_list]
      self.assertEqual(len(lines), 1, lines)
      self.assertTrue(lines[0].startswith("hondastop end=left "), lines[0])
      info.reset_mock()
      h = Harness(c_s=cs(v_raw=0.0))                       # entered at standstill: nothing to say
      h.run(frames(1.0), cs(v_raw=0.0))
      self.assertEqual(info.call_args_list, [])
      h = Harness(c_s=cs(v_raw=1.5))                       # entered too fast: one skip line, no ceiling
      self.assertEqual(set(h.run(frames(1.0), cs(v_raw=0.5))), {180})
      lines = [c.args[0] for c in info.call_args_list]
      self.assertEqual(lines, ["hondastop skip=speed v=1.50 entry=60"])
      info.reset_mock()
    with mock.patch.object(es.carlog, "info", side_effect=RuntimeError("log down")):
      h = Harness()
      h.run(frames(0.3), cs(v_raw=0.5))
      h.run(frames(1.0), cs(v_raw=0.0))
      self.assertEqual(h.out[-1], 180)                     # a broken log does not change the command


if __name__ == "__main__":
  unittest.main()
