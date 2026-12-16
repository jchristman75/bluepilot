"""The list of steering frames the panda returned (CarState.steering_returns) stays short on every Ford.

The Ford car interface adds every steering frame pandad returns (on the bus or refused) to the list, on every Ford;
the path controller takes them, but only on a row with path angle on. On every other Ford (a row on curvature only,
a module without a row, which comma's stock code steers, or "Disable BP Lateral Control" on) nothing took them, and the
list grew by one entry a steering frame, 20 a second, for as long as the car was on: 1,200 entries after 60 s. The
interface keeps the last second's returns; the controller takes them at every
steering frame where it reads them."""
import unittest

from ...car.ford.values import CAR
from ..core.limits import STEER_DT
from .harness import CURVATURE_ONLY, F150_2021, FIRMWARE, UNKNOWN
from .sim import Sim

SECONDS = 60
STEPS = SECONDS * 100  # the simulation's 10 ms steps
ONE_SECOND = round(1 / STEER_DT)  # steering frames in a second: what the interface keeps


class TestSteeringReturns(unittest.TestCase):
  def _drive(self, module: tuple, params: dict | None = None) -> tuple[int, bool]:
    """60 s at 72 km/h, lane centering on after 1 s: the list's length at the end, and whether BluePilot lateral steered."""
    sim = Sim(CAR.FORD_F_150_MK14, module, params or FIRMWARE, path_angle=None)
    try:
      for i in range(STEPS):
        sim.run(20.0, 0.001, 0.001, lat_active=i > 100)
      return len(sim.CI.CS.steering_returns), sim.CI.CC.bp.active
    finally:
      sim.close()

  def test_a_path_angle_row_takes_them_every_frame(self):
    n, active = self._drive(F150_2021)
    self.assertTrue(active)
    self.assertLessEqual(n, 1)

  def test_a_row_on_curvature_only(self):
    n, active = self._drive(CURVATURE_ONLY)
    self.assertTrue(active)
    self.assertLessEqual(n, ONE_SECOND)

  def test_a_module_without_a_row(self):
    n, active = self._drive(UNKNOWN)
    self.assertFalse(active)  # BluePilot's own lateral steers: nothing of it reads the list
    self.assertLessEqual(n, ONE_SECOND)

  def test_disable_bp_lateral_control(self):
    n, active = self._drive(F150_2021, {"disable_BP_lat_UI": "1"})
    self.assertFalse(active)
    self.assertLessEqual(n, ONE_SECOND)


if __name__ == "__main__":
  unittest.main()
