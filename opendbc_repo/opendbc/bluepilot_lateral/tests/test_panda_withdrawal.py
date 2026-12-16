"""When the panda withdraws lateral control under sunnypilot's lateral-only engagement (MADS), every path stops asking.

When the panda ends lateral-only engagement (a lagging safety message, safety_tick's MADS exit), the host's own
latActive can end up to 200 samples (about 2 s) later. Until then the BluePilot path sends its inactive frame (the host's
pandaLateralAllowed), but the Ford stock path ("Disable BP Lateral Control") and the fallback (steering firmware without a row) kept asking: 40
active frames refused, no accepted inactive frame. The
LJ9C-14D003-GA module drops its steering input after 1.0 s without a good frame and takes it back only after 5.0 s of
fresh ones (confirmed; the other Mach-E levels not confirmed). Every path's next steering frame after the
host learns of the withdrawal is the inactive one, and the panda takes it; once the panda allows again it steers. MADS on
is the bit the panda was configured with (CarParams alternativeExperience).

A speed mismatch does what comma's check does: it ends controls_allowed, under cruise, and leaves lateral-only engagement
(MADS) as it is, so with MADS on every path keeps steering through it (the matrix's MADS cells). With MADS off, under
cruise, the stock and fallback path is comma's, unchanged: it asks until openpilot disengages (the matrix's MADS-off
cells)."""
import unittest

from ...car.ford.values import CAR
from . import host
from .harness import FIRMWARE, FIRMWARE_OFF
from .sim import Sim

MACHE = CAR.FORD_MUSTANG_MACH_E_MK1
PATH_ANGLE_ROW = ("LJ9C-14D003-GA", "LJ9C-14D007-ANA")  # the 2021-22 Mach-E: path angle on its own bound
CURVATURE_ROW = ("LJ9C-14D003-FA", "LJ9C-14D007-VDA")   # the 2023-24 Mach-E: curvature only
UNMATCHED = ("LJ9C-14D003-GA", "LJ9C-14D007-XXX")       # no row: BluePilot's own lateral (classic/)
V = 100 / 3.6
K = 1 / 500
# (name, module, settings, BluePilot lateral, path angle)
PATHS = (("BluePilot path angle", PATH_ANGLE_ROW, FIRMWARE, True, True),
         ("BluePilot curvature", CURVATURE_ROW, FIRMWARE, True, False),
         ("Disable BP Lateral Control", PATH_ANGLE_ROW, {"disable_BP_lat_UI": "1"}, False, False),
         ("unmatched steering firmware", UNMATCHED, FIRMWARE, True, False),
         ("firmware control off", PATH_ANGLE_ROW, FIRMWARE_OFF, True, False))


def _steer(sim: Sim, steps: int, **kw) -> list:
  return [f for _ in range(steps) for f in sim.run(V, K, K, **kw)]


# the stock path's inactive frame on a withdrawal under MADS is BluePilot's Ford car code's (host.FORD_CAR_CODE): that
# cell skips on a host without it, the rest run everywhere
STOCK_FOLLOWS = host.FORD_CAR_CODE["stock path follows the panda"]


class TestPandaWithdrawal(unittest.TestCase):
  def test_every_path_stops_asking_when_the_panda_withdraws_under_mads(self):
    for name, module, params, bp, path_angle in PATHS:
      with self.subTest(path=name):
        if not bp and not STOCK_FOLLOWS:
          self.skipTest("the stock path's inactive frame under MADS is BluePilot's Ford car code's")
        sim = Sim(MACHE, module, params=params, path_angle=None)
        try:
          self.assertEqual(sim.CI.CC.bp.steers, bp)
          self.assertEqual(sim.CI.CC.bp.path_angle, path_angle)
          _steer(sim, 600)
          self.assertTrue(sim.frames[-1].accepted and sim.frames[-1].mode == 1)
          sim.set_panda_allowed(False)
          waiting = _steer(sim, 200)  # until the host's own latActive ends
          self.assertEqual(len(waiting), 40)
          self.assertEqual(sum(f.mode == 1 and not f.accepted for f in waiting), 0, "active frames refused")
          self.assertTrue(waiting[0].mode == 0 and waiting[0].accepted, "the first frame after the withdrawal")
          self.assertTrue(all(f.mode == 0 and f.accepted for f in waiting))
          # the fault clears and the driver engages again: the panda allows, the next frame steers
          sim.set_panda_allowed(True)
          back = _steer(sim, 300)
          self.assertTrue(all(f.accepted for f in back))
          self.assertTrue(any(f.mode == 1 for f in back[:2]), "no steering frame once the panda allows again")
        finally:
          sim.close()

  def test_the_panda_withdrawal_matrix(self):
    """A speed mismatch (0x202 3 m/s off) after 3 s of steering, through the panda's own engagement and its mismatch
    check: MADS on and off x lateral-only (cruise main) and cruise engaged x every path x the speeds agreeing again at
    the next 10 ms or not. With MADS on the panda keeps lateral-only engagement (comma's check ends controls_allowed
    only) and every path keeps steering, every frame taken. With MADS off the panda finds the mismatch at the steering
    frame it checks (that frame is refused: the host can't know before) and withdraws for good (until the driver
    engages again). Then on the BluePilot paths (firmware control and its own lateral) every frame is the inactive one
    and taken, from the next; the stock path is comma's, asking until openpilot disengages (40 refused frames to
    selfdrived's alert)."""
    for mads in (True, False):
      for cruise in (False, True):
        if not mads and not cruise:
          continue  # lateral-only engagement is MADS's
        for name, module, params, bp, _ in PATHS:
          for held in (True, False):
            with self.subTest(mads=mads, cruise=cruise, path=name, held=held):
              sim = Sim(MACHE, module, params=params, path_angle=None)
              try:
                sim.engage(mads, cruise)
                self.assertTrue(sim.safety.get_controls_allowed() or sim.safety.get_controls_allowed_lateral())
                _steer(sim, 600, enabled=cruise)
                self.assertTrue(sim.frames[-1].accepted and sim.frames[-1].mode == 1)
                sim.speed_2_offset = -3.
                after = _steer(sim, 1, enabled=cruise)
                if not held:
                  sim.speed_2_offset = 0.
                after += _steer(sim, 199, enabled=cruise)  # until the host's own alert ends the engagement
                self.assertEqual(len(after), 40)
                if mads:  # lateral-only engagement stays: the path steers on
                  self.assertTrue(sim.safety.get_controls_allowed_lateral(), "the panda ended lateral-only engagement")
                  self.assertTrue(all(f.mode == 1 and f.accepted for f in after))
                  continue
                self.assertFalse(sim.safety.get_controls_allowed() or sim.safety.get_controls_allowed_lateral(),
                                 "the panda did not withdraw")
                self.assertTrue(after[0].mode == 1 and not after[0].accepted, "the frame the panda finds it on")
                if bp:
                  self.assertEqual(sum(f.mode == 1 and not f.accepted for f in after[1:]), 0, "active frames refused")
                  self.assertTrue(after[1].mode == 0 and after[1].accepted, "no inactive frame at the next frame")
                  self.assertTrue(all(f.mode == 0 and f.accepted for f in after[1:]))
                else:  # comma's stock controller
                  self.assertTrue(all(f.mode == 1 and not f.accepted for f in after))
              finally:
                sim.close()


if __name__ == "__main__":
  unittest.main()
