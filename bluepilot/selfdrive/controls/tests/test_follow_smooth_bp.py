"""Closer follow time (BPSmoothFollow): the follow time is scaled down by BPFollowGapScale (floored), the radar state
passes through unchanged, and the MPC still hears the personality's own time when the flag is off."""
import unittest
from openpilot.bluepilot.tests.bp_approx import approx

from openpilot.bluepilot.selfdrive.controls import follow_smooth_bp as F


class TestFollowTimeBp(unittest.TestCase):
  def test_follow_time_is_scaled_and_floored(self):
    assert F.scaled_t_follow(1.45, 0.85) == approx(1.2325)
    assert F.scaled_t_follow(1.45, F.DEFAULT_GAP_SCALE) == approx(1.0875)  # standard: 1.45 s -> 1.09 s
    assert F.scaled_t_follow(1.25, 0.7) == F.MIN_T_FOLLOW                       # 0.875 would be under the floor
    assert F.scaled_t_follow(1.75, 0.5) == F.MIN_T_FOLLOW                 # never below the floor
    assert F.scaled_t_follow(1.45, 1.2) == approx(1.45)             # never longer than the personality's own

  def test_the_radar_state_passes_through_unchanged(self):
    from openpilot.bluepilot.selfdrive.controls.tests.planner_sim import FakeParams
    planner = F.FollowSmoothPlanner()
    planner.params = FakeParams(BPSmoothFollow=True, BPFollowGapScale=0.75)
    planner.frame = 0
    radar = object()
    out_radar, t = planner.update({'radarState': radar}, 1.45, None)
    assert out_radar is radar
    assert t == approx(1.0875)

  def test_the_flag_off_hands_the_personality_time_to_the_mpc(self):
    from openpilot.bluepilot.selfdrive.controls.tests.planner_sim import FakeParams
    planner = F.FollowSmoothPlanner()
    planner.params = FakeParams(BPSmoothFollow=False)
    planner.frame = 0
    radar = object()
    out_radar, t = planner.update({'radarState': radar}, 1.45, None)
    assert out_radar is radar
    assert t is None                                          # None = the personality's own time, unchanged
    assert planner.update({'radarState': radar}, 1.45, 0.9)[1] == approx(0.9)  # t_override (lane change) wins

  def test_a_t_override_is_never_worse_than_the_scaled_time(self):
    from openpilot.bluepilot.selfdrive.controls.tests.planner_sim import FakeParams
    planner = F.FollowSmoothPlanner()
    planner.params = FakeParams(BPSmoothFollow=True, BPFollowGapScale=0.9)   # 1.305 s
    planner.frame = 0
    radar = object()
    assert planner.update({'radarState': radar}, 1.45, 1.4)[1] == approx(1.305)  # closer than the override
    assert planner.update({'radarState': radar}, 1.45, 1.1)[1] == approx(1.1)    # the override wins when tighter


if __name__ == "__main__":
  unittest.main()
