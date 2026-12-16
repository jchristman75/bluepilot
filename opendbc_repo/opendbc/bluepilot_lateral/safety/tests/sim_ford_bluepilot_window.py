#!/usr/bin/env python3
"""
BluePilot Ford lateral: the controller never leaves the panda's window.

The real car controller runs against the compiled safety on one stream of CAN frames (tests/sim.py),
over speeds, curvatures, requests and histories. Every steering frame it sends must be accepted, and
it must never ask to steer while the panda doesn't allow it and it has been told so. This is the test
that keeps the two layers together when someone edits a limit on either side.
"""
import math
import random
import unittest

from ....car.ford.values import CAR
from ...core import limits, strategy
from ...tests import host
from ...tests.harness import (
  CORSAIR_2023, CURVATURE_ONLY, ESCAPE_2023, EXPLORER, FIRMWARE, decode, F150_2021, F150_2021_BA, F150_2024, F150_BC, F150_BC_BAJ, F150_BC_CB,
  LIGHTNING, LX6C, MACHE_2021, MAVERICK, MUSTANG_2024, RANGER, UNKNOWN,
)
from ...core.values_ext import bound_of
from ...tests.sim import Sim

# Every row the table as built has path angle switched on, on a car of its own, as built: curvature and
# path angle. TestWindowCoversTheTable holds this list to the table.
SWITCHED_ON = (
  (CAR.FORD_F_150_MK14, F150_2021, None),          # CAN FD, the 2021-23 F-150
  (CAR.FORD_EXPLORER_MK6, EXPLORER, None),         # CAN, the older library's row
  (CAR.FORD_MAVERICK_MK1, MAVERICK, None),         # CAN, the older library's row with the fastest curvature rate
  (CAR.FORD_ESCAPE_MK4, LX6C, None),               # CAN, the older library's row without a lateral acceleration limit
  (CAR.FORD_F_150_MK14, F150_2021_BA, None),       # CAN FD, the 2021-23 F-150's level-BA module, its own curve
  (CAR.FORD_F_150_LIGHTNING_MK1, LIGHTNING, None), # CAN FD, the Lightning: the 2021-23 F-150's curve (its numbers bit for bit)
  (CAR.FORD_RANGER_MK2, RANGER, None),             # CAN FD, the older library's Ranger, its own curve
  (CAR.FORD_F_150_MK14, MUSTANG_2024, None),       # the 2024 Mustang's module (no opendbc platform: on a CAN FD car), its own curve
  (CAR.FORD_MUSTANG_MACH_E_MK1, MACHE_2021, None), # CAN FD, the 2021-22 Mach-E (GA + AMA): its own curve, the eighth
  (CAR.FORD_EXPLORER_MK6, ("M1MC-14D003-AC", "MC5C-14D007-AD"), None),  # CAN, the Aviator 2020-23: the Explorer's curve,
  (CAR.FORD_EXPLORER_MK6, ("P1MC-14D003-AA", "PC5C-14D007-AB"), None),  # its own preview; and the Aviator 2024
  (CAR.FORD_F_150_MK14, F150_2024, None),          # CAN FD, the 2024-26 F-150 (RL14 + ECD): its own curve, the ninth
  (CAR.FORD_F_150_MK14, F150_BC_CB, None),         # CAN FD, the 2021-23 F-150 on BC + CB: its own curve, the tenth
  (CAR.FORD_F_150_MK14, F150_BC_BAJ, None),        # CAN FD, the 2021-23 F-150 on BC + BAJ: BA's curve, the fifth
  (CAR.FORD_ESCAPE_MK4_5, CORSAIR_2023, None),     # CAN FD, the 2023-24 Corsair on EA + CBD: its own curve, the eleventh
  (CAR.FORD_ESCAPE_MK4_5, ESCAPE_2023, None),      # CAN FD, the 2023 Escape on EA + ABC: the Mach-E 2021-22's curve, the eighth
)
MACHE_2023 = ("LJ9C-14D003-FA", "LJ9C-14D007-VAA")
# the accepted hard turn (an accepted risk, test_random_requests below): comma's 3.6 m/s^2 cap, the 150 ms the panda's measurement
# window and 0x077's lag hold an earlier sample, three frames
HARD_TURN, HARD_TURN_WINDOW_STEPS, HARD_TURN_BURST = 3.6, 15, 3
# car, steering module, the rows' path angle switch (tests/harness.table: None the table as built, False every switch off)
CARS = SWITCHED_ON + (
  (CAR.FORD_F_150_MK14, F150_2021, False),   # a row with a preview and its switch off: the panda refuses any path angle
  (CAR.FORD_F_150_MK14, CURVATURE_ONLY, None),  # CAN FD, a row without a preview: curvature only
  (CAR.FORD_MUSTANG_MACH_E_MK1, MACHE_2023, None),  # CAN FD, the 2023-24 Mach-E: curvature only, its own 2.6 m/s^2 cap
  (CAR.FORD_EXPLORER_MK6, EXPLORER, False),  # the older library's row with its switch off
)
# "Disable BP Lateral Control": the host's stock controller against the host's stock check. The way out a
# driver takes when BluePilot's own path misbehaves, so it is held to the same window.
STOCK = {"disable_BP_lat_UI": "1"}
STOCK_CARS = (
  (CAR.FORD_F_150_MK14, F150_2021),  # CAN FD
  (CAR.FORD_EXPLORER_MK6, UNKNOWN),  # CAN
)
# A module without a row of its own, with firmware control on: BluePilot's own lateral (classic/) and its check
# (values_ext.ford_safety_param), held to the same window
NO_ROW_CARS = (
  (CAR.FORD_F_150_MK14, UNKNOWN),    # CAN FD, software not in the table
  (CAR.FORD_F_150_MK14, None),       # CAN FD, the module didn't answer
  (CAR.FORD_EXPLORER_MK6, UNKNOWN),  # CAN, software not in the table
  (CAR.FORD_F_150_MK14, F150_BC),    # CAN FD, level BC: its rows are the fallback until a BC data file is read
)
SPEEDS = (0.3, 5., 9.5, 14., 22., 40.)


@unittest.skipUnless(host.NAME == "sunnypilot", "the simulation drives sunnypilot's car interface")
class TestFordBluePilotWindow(unittest.TestCase):
  def _on_each_car(self, scenario, stock: bool = True, classic: bool = True):
    """The scenario on every car in CARS, with stock on the host's stock path too, and with classic on BluePilot's own
    lateral (a module without a row, NO_ROW_CARS) too. classic False: a scenario bp-dev's own lateral fails as bp-dev
    does (tests/test_classic_sim.py pins it)."""
    runs: list[tuple[CAR, tuple[str, str] | None, bool | None, dict[str, str]]] = [
      (car, module, path_angle, FIRMWARE) for car, module, path_angle in CARS]
    if stock:
      runs += [(car, module, None, STOCK) for car, module in STOCK_CARS]
      if classic:
        runs += [(car, module, None, FIRMWARE) for car, module in NO_ROW_CARS]
    for car, module, path_angle, params in runs:
      on_stock = params is STOCK
      classic = not on_stock and (car, module) in NO_ROW_CARS
      with self.subTest(car=str(car), module=module, path_angle=path_angle, stock=on_stock, classic=classic):
        sim = Sim(car, module, params=dict(params), path_angle=path_angle)
        self.assertEqual(sim.CI.CC.bp.active, not on_stock and not classic)
        self.assertEqual(sim.CI.CC.bp.classic is not None, classic)
        try:
          scenario(sim)
        finally:
          sim.close()

  def _assert_all_accepted(self, sim, hard_turn: dict[int, float] | None = None):
    """No steering frame refused. hard_turn (test_random_requests, on the paths with comma's band): the car's lateral
    acceleration at each step; a frame may then be refused only in a hard turn, the car above HARD_TURN in the
    HARD_TURN_WINDOW_STEPS before it (what the panda's measurement still holds), and in runs of at most HARD_TURN_BURST
    consecutive frames"""
    refused = [f for f in sim.frames if not f.accepted]
    self.assertTrue(sim.frames)
    if hard_turn is not None:
      steps = [f.step for f in refused]
      for step in steps:
        ay = max(hard_turn.get(s, 0.) for s in range(step - HARD_TURN_WINDOW_STEPS, step + 1))
        self.assertGreater(ay, HARD_TURN, f"a frame refused at step {step} with the car at most {ay:.2f} m/s^2: {steps}")
      run = 1
      for a, b in zip(steps, steps[1:], strict=False):
        run = run + 1 if b - a == 5 else 1
        self.assertLessEqual(run, HARD_TURN_BURST, f"more than {HARD_TURN_BURST} consecutive frames refused: {steps}")
      return
    self.assertEqual(refused, [], f"{len(refused)} of {len(sim.frames)} steering frames refused, first at step {refused[0].step}" if refused else "")

  def test_requests_on_a_grid(self):
    """Steady speed and curvature, a request held for 1 s, then reversed, then released."""
    def cells(sim, v):
      cap = limits.MAX_LATERAL_ACCEL / max(v, 1.) ** 2
      for car_curvature in (0., -0.9 * cap):
        for request in (0.0005, 1.5 * cap, -0.03):
          for req in (request, -request, 0.):
            for _ in range(100):
              sim.run(v, car_curvature, req)

    def scenario(sim):
      if sim.CI.CC.bp.path_angle:
        for v in SPEEDS:
          cells(sim, v)
        self._assert_all_accepted(sim)
        return
      # a row without path angle has comma's band around the measured curvature: each speed its own drive, since the grid
      # otherwise jumps from one speed to the next in 10 ms while holding a curvature, which the band (like comma's
      # controller) can't follow; within each speed, every cell steady and none refused
      for v in SPEEDS:
        with self.subTest(speed=v):
          one = Sim(sim.car, sim.module, params=dict(sim.params), path_angle=sim.path_angle)
          try:
            cells(one, v)
            self._assert_all_accepted(one)
          finally:
            one.close()
    # Not on the stock path: comma's controller doesn't clip to the cap, only the rate, so the grid's speed jumps refuse
    # frames there; the other scenarios have the physical speed changes it needs.
    self._on_each_car(scenario, stock=False)

  def test_engage_in_a_curve(self):
    """Lateral control starts while the car is already turning, at every speed: the case that locked
    the panda out for seconds when the two layers restarted from different points. Before it starts
    the panda doesn't allow lateral control, as when openpilot is not engaged."""
    def scenario(sim):
      for v in SPEEDS:
        curvature = min(1.5 / max(v, 1.) ** 2, 0.015)
        sim.set_panda_allowed(False)
        for _ in range(50):
          sim.run(v, curvature, curvature, lat_active=False)
        sim.set_panda_allowed(True)
        for _ in range(200):
          sim.run(v, curvature, curvature)
        self.assertTrue(all(f.mode == 1 for f in sim.frames[-30:]))
      self._assert_all_accepted(sim)
    self._on_each_car(scenario, classic=False)  # bp-dev's lateral refuses frames here (classic window test)

  def test_speed_changes(self):
    """Hard acceleration and braking through a curve: the window moves with speed."""
    def scenario(sim):
      v, a = 3., 4.
      for i in range(4000):
        v += a * 0.01
        if v > 38. or v < 3.:
          a = -a
        request = 2.2 / max(v, 1.) ** 2 * math.sin(i / 250.)
        sim.run(v, 0.8 * request, request)
      self._assert_all_accepted(sim)
    self._on_each_car(scenario)

  def test_random_requests(self):
    """Requests that jump at random, a speed that wanders as fast as a car can change it, a car that
    follows loosely."""
    def scenario(sim):
      rng = random.Random(0)
      v, accel, request, car = 15., 0., 0., 0.
      for _ in range(10):  # the car is already moving when lateral control starts
        sim.run(v, 0., 0., lat_active=False)
      hard_turn = {}  # the car's lateral acceleration at each step
      for i in range(6000):
        if i % 37 == 0:
          request = rng.uniform(-0.03, 0.03)
        if i % 211 == 0:
          accel = rng.uniform(-8., 5.)
        v = min(max(v + accel * 0.01, 0.), 40.)
        car += (request - car) * 0.01
        hard_turn[sim.step] = abs(car) * v * v
        sim.run(v, car, request)
      # Where comma's band is (comma's stock path, and BluePilot's rows without path angle), a frame may be refused only in
      # a hard turn, an accepted risk: the car turns harder than comma's 3.6 m/s^2
      # while its curvature changes fast, and the measured curvature (0x077, 50 Hz) lags it up to 10 ms more than 0x091
      # did, so the band's edge can lie where no command the controller can send reaches. Seen here: the stock path 3
      # consecutive frames from 4.3 m/s^2; the 2023-24 Mach-E row 3 single frames at 6.5-14.6 m/s^2. Every row with path
      # angle: none. A refused frame in an ordinary turn fails
      banded = not sim.CI.CC.bp.active or not sim.CI.CC.bp.path_angle
      self._assert_all_accepted(sim, hard_turn if banded else None)
    self._on_each_car(scenario, classic=False)  # bp-dev's lateral refuses frames here (classic window test)

  def test_steering_module_goes_unavailable(self):
    """The module reports Unavailable, RampOut and Denied in the middle of a curve: the inactive frame
    goes out for as long as it does, and the ramp afterwards starts from zero on both sides."""
    def scenario(sim):
      if not sim.canfd:
        return  # a CAN module doesn't report its status
      v, curvature = 20., 0.004
      for state in (0, 3, 4):
        for _ in range(300):
          sim.run(v, curvature, curvature)
        for _ in range(100):
          sent = sim.run(v, curvature, curvature, pscm_state=state)
          self.assertTrue(all(f.mode == 0 for f in sent), state)
        for _ in range(300):
          sim.run(v, curvature, curvature)
        self.assertEqual(sim.frames[-1].mode, 1)
      self._assert_all_accepted(sim)
    self._on_each_car(scenario, stock=False)

  def test_panda_stops_allowing(self):
    """The panda withdraws lateral control in a curve and gives it back. Once the controller is told,
    it sends the inactive frame, which is accepted; when the panda allows again it ramps from zero,
    and nothing is refused from then on."""
    def scenario(sim):
      v, curvature = 20., 0.004
      for _ in range(300):
        sim.run(v, curvature, curvature)
      sim.set_panda_allowed(False)
      for _ in range(20):   # pandaStates is 10 Hz: the controller hears of it late
        sim.run(v, curvature, curvature, report_panda=False)
      before = len(sim.frames)
      for _ in range(200):
        sent = sim.run(v, curvature, curvature)
        self.assertTrue(all(f.mode == 0 and f.accepted for f in sent))
      sim.set_panda_allowed(True)
      for _ in range(400):
        sim.run(v, curvature, curvature)
      self.assertTrue(all(f.accepted for f in sim.frames[before:]))
      self.assertEqual(sim.frames[-1].mode, 1)
    self._on_each_car(scenario, stock=False)

  def test_one_lost_frame_doesnt_stop_the_steering(self):
    """One steering frame of an engagement's ramp never reaches the panda. The next is two jerk steps
    from the panda's last command, so it is refused, and the panda restarts from zero. Once the host
    reports the refusal, the controller sends one inactive frame, so both restart from zero. Before, the
    controller carried on from its own last command and the panda refused every frame for the rest of
    the curve (396 of 399 in 20 s); on a CAN Ford nothing else ever restarts it."""
    def scenario(sim):
      v, curvature = 20., 0.004  # 72 km/h, a 250 m curve
      sim.set_panda_allowed(False)
      for _ in range(50):
        sim.run(v, curvature, curvature, lat_active=False)
      sim.set_panda_allowed(True)
      while len(sim.frames) < 3:
        sim.run(v, curvature, curvature)
      for _ in range(5):  # five 10 ms steps: one 20 Hz steering frame, sent and lost
        sim.run(v, curvature, curvature, deliver=False)
      before = len(sim.frames)
      for _ in range(2000):
        sim.run(v, curvature, curvature)
      after = sim.frames[before:]
      refused = sum(not f.accepted for f in after)
      self.assertLessEqual(refused, 5, f"{refused} of {len(after)} frames refused after one lost frame")
      self.assertTrue(all(f.accepted and f.mode == 1 for f in after[-100:]))
    self._on_each_car(scenario, stock=False)

  def test_the_controllers_copies_are_the_pandas(self):
    """Random requests from beyond one side's cap to beyond the other's, the speed changing hard, and about one
    steering frame in 150 lost. The panda keeps the range each of the module's copies can be in from the frames it
    accepted, on its own clock (safety/lateral.h; replayed here by ford_bluepilot_common.Ranges); the controller keeps
    the same ranges from the frames it sent, a frame at a time (core/limits.py Copies). Once no frame has been lost or
    refused for 2 s the two are the same on every frame, to the controller's FRAME_TIMING margin, and no frame is
    refused more than a second after a lost one."""
    from .ford_bluepilot_common import Ranges
    for (car, module, _), seed in zip(SWITCHED_ON, range(len(SWITCHED_ON)), strict=True):
      with self.subTest(module=module):
        sim = Sim(car, module, path_angle=None)
        rng = random.Random(seed)
        bp = sim.CI.CC.bp
        curve = limits.GAIN_CURVES[bp.gain_curve]
        margin = (limits.FRAME_TIMING * curve.curvature_rate * limits.CURVATURE_TO_CAN * limits.STEER_DT + 1e-6,
                  limits.FRAME_TIMING * curve.path_angle_rate * limits.PATH_ANGLE_TO_CAN * limits.STEER_DT + 1e-6)
        mirror, seen, last_bad, compared = Ranges(bp.gain_curve), 0, -10 ** 6, 0
        v, accel, request, car_k, lose = 15., 0., 0., 0., 0
        apart, refused, last_lost = [], 0, -10 ** 6
        try:
          # as a car starts: its speed reading current before lane centering is asked. On the sim's first step the car
          # state has no speed yet (vEgoRaw 0), and no car engages before its car state has one; a first frame sized at
          # the speed floor is the signal's end, which the panda, reading its cap at zero speed too, would take
          for _ in range(50):
            sim.run(v, 0., 0., lat_active=False)
          seen = len(sim.frames)
          for f in sim.frames:
            mirror.frame(f.step * 0.01, 0, 0, f.accepted)
          for i in range(12000):
            if i % 37 == 0:
              request = rng.uniform(-0.03, 0.03)
            if i % 211 == 0:
              accel = rng.uniform(-8., 5.)
            v = min(max(v + accel * 0.01, 0.), 40.)
            car_k += (request - car_k) * 0.01
            if lose == 0 and rng.random() < 1 / 150.:
              lose = 5
            frames = sim.run(v, car_k, request, deliver=lose == 0)
            if lose:
              last_lost = last_bad = i
            lose = max(lose - 1, 0)
            for f in sim.frames[seen:]:
              d = decode((0x3D6 if sim.canfd else 0x3D3, f.dat, 0))
              sent = (round(-d["LatCtlCurv_No_Actl"] * limits.CURVATURE_TO_CAN), round(-d["LatCtlPath_An_Actl"] * limits.PATH_ANGLE_TO_CAN))
              mirror.frame(f.step * 0.01, *(sent if f.mode == 1 else (0, 0)), f.accepted)
              if not f.accepted:
                last_bad = i
                refused += i - last_lost > 100
            seen = len(sim.frames)
            if frames and i - last_bad > 200:
              compared += 1
              # the controller's ranges once it sent this frame, against the panda's once it took it
              mine, panda = bp.copies, mirror.ends
              ends = (mine.curvature_low, mine.curvature_high, mine.path_angle_low, mine.path_angle_high)
              if any(abs(a - b) > margin[k // 2] for k, (a, b) in enumerate(zip(ends, panda, strict=True))):
                apart.append((i, [round(x, 1) for x in ends], [round(x, 1) for x in panda]))
        finally:
          sim.close()
        self.assertGreater(compared, 400)  # enough frames compared to mean something; each loss or refusal holds 2 s out
        self.assertEqual((len(apart), apart[:2]), (0, []))
        self.assertEqual(refused, 0)

  def _ranges_run(self, car, module, steps, event, v=25., curvature=0.002, echo=True):
    """The build's controller in a curve, the compiled check behind it, event(sim, i) before each 10 ms step; the
    controller's ranges of the module's copies against the panda's (replayed from the frames it saw, at its times) on
    every step whose frames the panda took. Returns (frames, the steps where the two part, refused frames)."""
    from .ford_bluepilot_common import Ranges
    sim = Sim(car, module, path_angle=None)
    sim.echo = echo
    bp = sim.CI.CC.bp
    curve = limits.GAIN_CURVES[bp.gain_curve]
    margin = (limits.FRAME_TIMING * curve.curvature_rate * limits.CURVATURE_TO_CAN * limits.STEER_DT + 1e-6,
              limits.FRAME_TIMING * curve.path_angle_rate * limits.PATH_ANGLE_TO_CAN * limits.STEER_DT + 1e-6)
    mirror, seen, apart = Ranges(bp.gain_curve), 0, []
    try:
      for _ in range(50):
        sim.run(v, 0., 0., lat_active=False)
      for i in range(steps):
        event(sim, i)
        frames = sim.run(v, curvature, curvature, deliver=not getattr(sim, 'lose_now', False))
        sim.lose_now = False
        for f in sim.frames[seen:]:
          d = decode((0x3D6 if sim.canfd else 0x3D3, f.dat, 0))
          sent = (round(-d["LatCtlCurv_No_Actl"] * limits.CURVATURE_TO_CAN), round(-d["LatCtlPath_An_Actl"] * limits.PATH_ANGLE_TO_CAN))
          mirror.frame(f.step * 0.01, *(sent if f.mode == 1 else (0, 0)), f.accepted)
        seen = len(sim.frames)
        # not while a frame sent before this step's is not back: the controller takes it as sent until its return says
        # (limits.Ledger); this step's own frame the panda took
        pending = getattr(getattr(bp, "ledger", None), "pending", [])
        if frames and all(f.accepted for f in frames) and all(f[3] is not None for f in pending[:-1]):
          mine = bp.copies
          ends = (mine.curvature_low, mine.curvature_high, mine.path_angle_low, mine.path_angle_high)
          if any(abs(a - b) > margin[k // 2] for k, (a, b) in enumerate(zip(ends, mirror.ends, strict=True))):
            apart.append((i, [round(x, 1) for x in ends], [round(x, 1) for x in mirror.ends]))
      return sim.frames, apart, [f for f in sim.frames if not f.accepted]
    finally:
      sim.close()

  def test_a_refused_frame_leaves_the_controllers_ranges_where_the_pandas_are(self):
    """A steering frame in a curve is refused (the compiled check's own refusal). The panda moves none of its ranges for
    it, and its last command is zero. The controller hears of it at the next steering frame, from the frame the panda
    returned: it sends the inactive frame then, and its ranges of the module's copies are the panda's on every frame
    the panda takes from then on. Before, it heard a frame later, so a second frame was refused before the inactive one,
    and its ranges took the refused frames: up to three of the module's rate steps apart for seconds (seen on
    LX6C), which kept the controller from sending what the panda would take."""
    def refuse_at_300(sim, i):
      if i == 300:
        sim.refuse_next_steering = True
    for car, module, _ in SWITCHED_ON:
      with self.subTest(module=module):
        frames, apart, refused = self._ranges_run(car, module, 900, refuse_at_300)
        self.assertEqual((apart[:2], len(refused)), ([], 1))
        after = frames.index(refused[0])
        self.assertEqual(frames[after + 1].mode, 0)  # the inactive frame at once
        self.assertTrue(all(f.mode == 1 for f in frames[after + 2:]))

  def test_a_lost_frame_costs_at_most_one_refusal_and_leaves_the_ranges_the_pandas(self):
    """One steering frame of an engage's ramp never reaches the panda (lost before it: no return of either kind). At the
    next frame the controller takes it as sent, so that frame can be refused (the enumeration of the
    states the panda could be in was dropped); its return restarts both from zero, and from then on the controller's
    ranges are the panda's whenever every earlier frame's fate is known, and every frame is taken."""
    def lose_in_the_ramp(sim, i):
      sim.lose_now = 20 <= i < 25  # the fifth frame of the engage's ramp
    for car, module, _ in SWITCHED_ON:
      with self.subTest(module=module):
        frames, apart, refused = self._ranges_run(car, module, 900, lose_in_the_ramp)
        self.assertLessEqual(len(refused), 1)
        self.assertEqual(apart[:2], [])
        self.assertTrue(all(f.accepted and f.mode == 1 for f in frames[-100:]))

  def test_a_host_that_returns_no_frame_from_the_bus_keeps_the_old_way(self):
    """A host whose pandad returns only refused frames: the controller takes its frames as sent, as before, and a lost
    frame still restarts once (one refusal, then all taken)."""
    def lose_in_the_ramp(sim, i):
      sim.lose_now = 20 <= i < 25
    for car, module, _ in SWITCHED_ON[:2]:
      with self.subTest(module=module):
        frames, _, refused = self._ranges_run(car, module, 900, lose_in_the_ramp, echo=False)
        self.assertLessEqual(len(refused), 2)
        self.assertTrue(all(f.accepted and f.mode == 1 for f in frames[-100:]))

  def test_quick_engage_on_the_rows_whose_module_takes_the_first_frame_whole(self):
    """Engaging in a curve: on a row whose module takes the first frame after an inactive one whole (confirmed:
    StrategyRow.takes_frame_at_once), that frame carries the whole request as far as the panda's window allows (a jerk
    step from zero); on every other row it is one step of the module's own rate, as before. Then the rate either way.
    And after a refused frame's restart the same (quick engage on every engage). Nothing is refused but the one forced."""
    for car, module, _ in SWITCHED_ON:
      with self.subTest(module=module):
        sim = Sim(car, module, path_angle=None)
        try:
          row = sim.CI.CC.bp.row
          v, k = 20., 0.004
          for _ in range(50):
            sim.run(v, k, k, lat_active=False)
          for _ in range(100):
            sim.run(v, k, k)
          first = next(f for f in sim.frames if f.mode == 1)
          d = decode((0x3D6 if sim.canfd else 0x3D3, first.dat, 0))
          curvature = round(-d["LatCtlCurv_No_Actl"] * limits.CURVATURE_TO_CAN)
          rate_step = row.curvature_rate * limits.STEER_DT * limits.CURVATURE_TO_CAN
          jerk_step = limits.MAX_LATERAL_JERK / (v * v) * limits.STEER_DT * limits.CURVATURE_TO_CAN
          if row.takes_frame_at_once:
            self.assertGreaterEqual(curvature, math.floor(jerk_step) - 1)
          else:
            self.assertLessEqual(curvature, math.ceil(rate_step))
          self.assertTrue(all(f.accepted for f in sim.frames))
        finally:
          sim.close()

  def test_a_speed_step_at_the_cap_sends_no_path_angle(self):
    """A car whose path angle is off holds a curve at the panda's cap, and the speed reading rises by
    about 1 m/s between two frames, so the cap falls more than a jerk step below the last command. The
    controller must not round what is left into a path angle step: the panda refuses path angle on that
    car. Before, it sent one step of path angle, which was refused (a rise of about 0.8 to 1.3 m/s rounded into one)."""
    # a row with path angle off (before, also the stock fallback on a module without a row: BluePilot's own lateral now)
    for car, module in ((CAR.FORD_F_150_MK14, CURVATURE_ONLY),):
      for v in (22., 25., 35.):
        with self.subTest(car=str(car), module=module, v=v):
          sim = Sim(car, module, path_angle=False)
          try:
            dv = 1.0
            k = limits.max_lateral_accel(sim.canfd, sim.CI.CC.bp.limit_table, v) / v ** 2
            for _ in range(50):
              sim.run(v, k, 0., lat_active=False)
            for _ in range(600):
              sim.run(v, k, 0.03)  # openpilot asks for more than the cap: the command rides it
            for _ in range(400):
              sim.run(v + dv, k, 0.03)
            self.assertEqual(sim.CI.CC.bp.last_path_angle, 0)
            self._assert_all_accepted(sim)
            self.assertEqual(sim.CI.CS.steering_tx_blocked, 0)
          finally:
            sim.close()

  def test_a_module_start_at_highway_speed(self):
    """The steering module starts, or restarts, with lane centering asked at highway speed and path angle on, and
    the lane changes every 1.5 s. The module's preview time is where its start-up leaves it, rising at its
    rate: 0 on the 2020-24 Explorer, so for about 25 s it previews its lower distance at every speed, where its gain
    is largest (confirmed), and taken as 0 on the rows where it is not yet confirmed against the module. On every row
    switched on, at no frame the panda accepts with a path angle is the module's own gain, at the module's own
    precision, above the panda's bound, and no frame is refused. Before: at 140 km/h the Explorer's gain was up to 1.23 times
    the bound (16 of 17 frames with path angle), the Maverick's and LX6C's up to 4.1 times."""
    from .ford_bluepilot_common import gain_max
    for car, module, _ in SWITCHED_ON:
      with self.subTest(module=module):
        over, with_path_angle = [], 0
        for v in (28., 39.):  # 101 and 140 km/h
          sim = Sim(car, module, path_angle=None)
          bp = sim.CI.CC.bp
          preview, curvature, car_k = bp.row.preview, 0., 0.
          cap = limits.max_lateral_accel(sim.canfd, bp.limit_table, v) / v ** 2
          try:
            for i in range(2500):  # 25 s from the module's start
              request = 0.8 * cap * (1. if (i // 150) % 2 else -1.)
              car_k += (request - car_k) * 0.02
              sent = sim.run(v, car_k, request)
              t_module = min(preview.preview_time(curvature, bp.row.precision), preview.t_start + preview.t_rise * i * 0.01)
              for f in sent:
                if not f.accepted:
                  continue
                d = decode((0x3D6 if sim.canfd else 0x3D3, f.dat, 0))
                curvature = d["LatCtlCurv_No_Actl"]
                if d["LatCtlPath_An_Actl"] != 0:
                  with_path_angle += 1
                  module_gain = preview.path_angle_gain(v, t_module) * limits.GAIN_CURVE_LOOKUP[bp.gain_curve]
                  bound = float(gain_max(float(sim.safety.get_vehicle_speed_min()), bp.gain_curve))
                  if module_gain > bound:
                    over.append((v, i, round(t_module, 2), round(module_gain / bound, 3)))
            self._assert_all_accepted(sim)
          finally:
            sim.close()
        self.assertGreater(with_path_angle, 0)
        self.assertEqual((len(over), over[:1]), (0, []))

  def test_the_harness_can_refuse(self):
    """A frame outside the window is refused here, so an all-accepted run means something."""
    def scenario(sim):
      for _ in range(100):
        sim.run(20., 0., 0.004)
      bp = sim.CI.CC.bp
      bp.last_curvature += 200  # the controller believes it sent what it didn't
      # and so does its ledger, which it rebuilds the last command from each frame (it would undo the line above)
      bp.ledger.last = (bp.ledger.last[0] + 200, bp.ledger.last[1])
      for f in bp.ledger.pending:
        f[1] += 200
      for _ in range(10):
        sim.run(20., 0., 0.004)
      self.assertTrue(any(not f.accepted for f in sim.frames))
    self._on_each_car(scenario, stock=False)

class TestWindowCoversTheTable(unittest.TestCase):
  @unittest.skipUnless(host.NAME == "sunnypilot", "sunnypilot's car init, as the simulation runs it")
  def test_the_simulated_cars_carry_their_rows_limit_table(self):
    """The window runs above see the panda with each CAN FD row's own lateral acceleration table, through the bound
    sunnypilot's car init sends, and the controller reads the same one."""
    sim = Sim(CAR.FORD_F_150_MK14, F150_2021, path_angle=None)
    try:
      row = sim.CI.CC.bp.row
      self.assertNotEqual(row.panda_limit, 0)
      self.assertEqual(sim.CI.CC.bp.limit_table, row.panda_limit)
      self.assertEqual(bound_of(sim.CP_SP.safetyParam), row.panda_bound)
      self.assertEqual(limits.PANDA_BOUNDS[row.panda_bound][1], row.panda_limit)
    finally:
      sim.close()

  def test_every_switched_on_row_runs_in_the_window(self):
    """A row switched on in the table and missing from SWITCHED_ON would ship path angle the window test never ran."""
    covered = {row.vehicle for _, module, _ in SWITCHED_ON
               if (row := strategy.match_strategy(strategy.PscmIdentity(*module)).row) is not None}
    self.assertEqual(covered, {row.vehicle for row in strategy.STRATEGY_TABLE if row.uses_path_angle})


if __name__ == "__main__":
  unittest.main()
