"""comma's stock path of the car controller ("Disable BP Lateral Control"; before, also a module without a row) behind the compiled panda, its command
held on the edge of the band around the measured curvature while the car speeds up.

The panda measures the curvature on the brake module's compensated yaw rate (0x077) and divides each sample by the speed
it holds when the frame arrives; 0x077 and the speed (0x415) each come every 20 ms, about 10 ms apart on the logged
Explorer drives. A car controller that divided the same sample by the newest
speed put its band edge 1-2 steps past the panda's whenever the speed had changed since the frame: on one drive's
fallback replay 142 frames were refused this way, leaving curves while speeding up. The car controller now keeps its
band where it holds for every speed the panda can have used (CarState.yaw_rate_meas_speeds).

The simulator sends the speed every 10 ms and 0x077 every 20 ms, so every other speed frame comes after the sample."""
import math
import unittest

from ...car.ford.values import CAR
from ..core import limits
from . import host
from .harness import CURVATURE_ONLY, F150_2021

MACHE_VAA = ("LJ9C-14D003-FA", "LJ9C-14D007-VAA")  # the 2023-24 Mach-E: no path angle, its own 2.6 m/s^2 cap
from .sim import Sim


class TestFallbackBandEdge(unittest.TestCase):
  def test_no_frame_refused_on_the_band_edge_while_speeding_up(self):
    """A steady turn (0.1, 0.15, 0.2 rad/s) while the car speeds up from 11 m/s for 3 s (1, 2, 3 m/s^2: the curvature
    falls as the speed rises), openpilot asking for a straight (0): the command rides the band's inner edge the whole
    time, and the panda takes every frame. Both turn ways; the car's yaw rate and 0x077 the same. With the band on the
    newest speed, the panda refused 59 of the 60 frames at 0.1 rad/s and 3 m/s^2, and at 0.2 rad/s and 2 m/s^2."""
    for yaw_rate in (0.1, 0.15, 0.2, -0.1, -0.15, -0.2):
      for accel in (1.0, 2.0, 3.0):
        with self.subTest(yaw_rate=yaw_rate, accel=accel):
          sim = Sim(CAR.FORD_EXPLORER_MK6, None, params={"disable_BP_lat_UI": "1"}, path_angle=None)
          try:
            v = 11.0
            for _ in range(100):  # 1 s settled in the turn, asking for the turn
              sim.run(v, -yaw_rate / v, -yaw_rate / v)
            frames = []
            for _ in range(300):  # 3 s speeding up, asking for a straight
              v += accel * 0.01
              frames += sim.run(v, -yaw_rate / v, 0.0)
            self.assertEqual(len(frames), 60)
            self.assertEqual(sum(not f.accepted for f in frames), 0)
          finally:
            sim.close()


class TestRowBand(unittest.TestCase):
  """BluePilot's own controller on a row without path angle behind the compiled check, which has comma's band around the
  measured curvature there (0x077): the car in a curve, openpilot asking for less, the command rides the band's edge,
  on the speed rule the fallback has (CarState.yaw_rate_meas_speeds), and the panda takes every frame. A controller
  without the band was refused every frame there; a row with path angle has no band and sends the request."""

  def _run(self, path_angle: bool, yaw_rate: float, accel: float):
    # the rows as built: BD's has path angle; the 2025 Mustang's module (CURVATURE_ONLY, on the CAN FD F-150 platform
    # as the window test runs it) has none, and the panda's bound for it names no gain curve. (The 2024-26 F-150's row,
    # RL14, was this test's row without path angle until it was given path angle.)
    sim = Sim(CAR.FORD_F_150_MK14, F150_2021 if path_angle else CURVATURE_ONLY, path_angle=None)
    try:
      self.assertEqual(sim.CI.CC.bp.path_angle, path_angle)
      v = 15.0
      for _ in range(200):  # 2 s settled in the turn, asking for the turn
        sim.run(v, -yaw_rate / v, -yaw_rate / v)
      start = len(sim.frames)
      for _ in range(300):  # 3 s asking for a straight, the speed changing
        v += accel * 0.01
        sim.run(v, -yaw_rate / v, 0.0)
      self._last = sim.CI.CC.bp.last_curvature, v
      return sim.frames[start:], v
    finally:
      sim.close()

  @host.needs("curvature band")
  def test_the_command_rides_the_band_without_path_angle(self):
    # turns under the row's lateral acceleration cap (at most 2.1 m/s^2 here): past it the band's edge can pass the cap,
    # an accepted risk the window test bounds
    for yaw_rate in (0.05, -0.05, 0.1, -0.1):
      for accel in (-2.0, 0.0, 2.0):
        with self.subTest(yaw_rate=yaw_rate, accel=accel):
          frames, _ = self._run(False, yaw_rate, accel)
          self.assertEqual(len(frames), 60)
          self.assertEqual(sum(not f.accepted for f in frames), 0)
          self.assertEqual(frames[-1].mode, 1)  # still steering
          # on the band's inner edge: within 0.002 1/m of the car's curvature at the last speed, the wire's rounding and
          # the speed the panda can have used aside (a controller without the band sends the straight's 0 here)
          last, v = self._last
          if v > 10.5:  # the cells that end where the band holds (slowing ends at 9 m/s: no band there, a straight's 0)
            edge = (abs(yaw_rate) / v - limits.CURVATURE_ERROR) * limits.CURVATURE_TO_CAN
            self.assertLessEqual(abs(abs(last) - edge), 3, (last, edge))

  def test_a_row_with_path_angle_has_no_band(self):
    frames, _ = self._run(True, 0.2, 0.0)
    self.assertEqual(sum(not f.accepted for f in frames), 0)


class TestCurveAtTheCap(unittest.TestCase):
  """A steady curve on a row without path angle whose own lateral acceleration cap is low: the 2023-24 Mach-E (2.6 m/s^2),
  a 65 m radius, openpilot asking for the road, the car speeding up gently so that it turns at 2.2 to 3.0 m/s^2. Past
  2.6 + the band (about 0.4 m/s^2 at 14 m/s) the band's inner edge lies past the cap the controller sends; the check,
  inside the band, must not demand more than the controller can reach, as its wind-up branches don't. Before, two
  frames were refused at 14 m/s (3.0 m/s^2) and the controller sent an inactive restart; main refuses none."""

  def test_no_frame_refused_and_no_restart(self):
    for turn in (1, -1):
      for accel in (0.5, 1.0, 2.0):
        with self.subTest(turn=turn, accel=accel):
          sim = Sim(CAR.FORD_MUSTANG_MACH_E_MK1, MACHE_VAA, path_angle=None)
          try:
            bp = sim.CI.CC.bp
            self.assertTrue(sim.canfd and bp.active and not bp.path_angle)
            curvature = turn / 65.
            v = math.sqrt(2.15 * 65.)
            for _ in range(300):
              sim.run(v, curvature, curvature)
            start = len(sim.frames)
            for tick in range(int(250 / accel) + 250):
              if tick < int(250 / accel):
                v += accel * 0.01
              sim.run(v, curvature, curvature)
            frames = sim.frames[start:]
            self.assertEqual(sum(not f.accepted for f in frames), 0)
            self.assertEqual(sum(f.mode == 0 for f in frames), 0)  # no inactive restart
          finally:
            sim.close()


if __name__ == "__main__":
  unittest.main()
