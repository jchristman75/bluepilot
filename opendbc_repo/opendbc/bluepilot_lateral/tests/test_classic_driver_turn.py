"""BluePilot's own lateral (classic/): the driver's own turn sends the inactive frame in both modes, as firmware control
does (core/human_turn.py), and lateral follows the panda."""
import unittest

from ..core.values_ext import FordSafetyFlagsSP
from ..host_types import LateralInputs, RequestState
from ..params.param_store import ParamStore
from .harness import F150_2021, car_control, car_state, controller, decode

MODE, CURVATURE, PATH_ANGLE = "LatCtl_D2_Rq", "LatCtlCurv_No_Actl", "LatCtlPath_An_Actl"
CLASSIC = int(FordSafetyFlagsSP.BP_LATERAL)


def frame(bp, pressed=False, angle=0., curvature=0.002, v=15., lat_active=True, settings=(), allowed=True):
  bp.update(LateralInputs(pandaLateralAllowed=allowed), ParamStore(settings))
  msgs, _ = bp.step_lateral(car_control(lat_active, curvature),
                            car_state(v, -curvature * v, steering_pressed=pressed, steering_angle=angle))
  return decode(msgs[0])


class TestDriverTurn(unittest.TestCase):
  def _turn(self, settings):
    bp = controller(module=F150_2021, bits=CLASSIC)
    self.assertIsNotNone(bp.classic)
    before = [frame(bp, settings=settings) for _ in range(40)]
    self.assertTrue(all(f[MODE] == 1 for f in before[1:]))
    # the driver takes the wheel below 45 degrees and turns it past: after 1.5 s past it (30 steering frames) the inactive
    # frame while it lasts (a press that starts past 45 degrees needs 3 s: core/human_turn.py)
    during = [frame(bp, pressed=True, angle=20., settings=settings)]
    during += [frame(bp, pressed=True, angle=90., settings=settings) for _ in range(60)]
    self.assertTrue(all(f[MODE] == 1 for f in during[:28]))
    self.assertTrue(all(f[MODE] == 0 and f[CURVATURE] == 0 and f[PATH_ANGLE] == 0 for f in during[31:]))
    self.assertEqual(bp.status().requestState, RequestState.driver_turn)
    status = bp.classic_status()
    assert status is not None
    self.assertTrue(status.humanTurnLateralPaused)
    # let go: steering is back at the next frame
    after = [frame(bp, settings=settings) for _ in range(20)]
    self.assertEqual(after[0][MODE], 1)
    status = bp.classic_status()
    assert status is not None
    self.assertFalse(status.humanTurnLateralPaused)

  def test_curvature_mode(self):
    self._turn(())

  def test_angle_mode(self):
    self._turn((("FordPrefLateralControl", "1"),))

  def test_off_with_its_setting_in_curvature_mode(self):
    """enable_human_turn_detection_curv off: no reset in curvature mode, as bp-dev."""
    bp = controller(module=F150_2021, bits=CLASSIC)
    settings = (("enable_human_turn_detection_curv", "0"),)
    frames = [frame(bp, pressed=True, angle=90., settings=settings) for _ in range(80)]
    self.assertTrue(all(f[MODE] == 1 for f in frames[1:]))

  def test_a_nudge_is_not_a_turn(self):
    bp = controller(module=F150_2021, bits=CLASSIC)
    frames = [frame(bp, pressed=True, angle=20.) for _ in range(80)]
    self.assertTrue(all(f[MODE] == 1 for f in frames[1:]))


class TestFollowsThePanda(unittest.TestCase):
  def test_inactive_while_the_panda_doesnt_allow_and_back_from_zero(self):
    for settings in ((), (("FordPrefLateralControl", "1"),)):
      with self.subTest(settings=settings):
        bp = controller(module=F150_2021, bits=CLASSIC)
        for _ in range(40):
          frame(bp, settings=settings)
        withdrawn = [frame(bp, settings=settings, allowed=False) for _ in range(10)]
        self.assertTrue(all(f[MODE] == 0 and f[CURVATURE] == 0 and f[PATH_ANGLE] == 0 for f in withdrawn))
        self.assertEqual(bp.status().requestState, RequestState.waiting_panda)
        back = frame(bp, settings=settings)
        self.assertEqual(back[MODE], 1)
        self.assertLess(abs(back[CURVATURE]), 0.0015)  # from zero, one step of its rate table at 15 m/s at most
        self.assertLess(abs(back[PATH_ANGLE]), 0.06)


if __name__ == "__main__":
  unittest.main()
