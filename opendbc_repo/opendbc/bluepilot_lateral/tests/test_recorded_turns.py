"""Recorded requests through the controller: tight low-speed turns.

tests/data/low_speed_turns.csv holds fifteen stretches of a recorded drive, 20 Hz: the car's speed,
the planner's requested curvature, whether lateral control was wanted and whether the driver was
steering. They are the stretches where a controller that let path angle run to the signal's range
kept asking the steering module to turn for seconds after the plan had straightened: below about
8 m/s the plan asks for more than the curvature signal carries, mostly in intersection turns the
driver makes by hand with lateral control still engaged.

Open loop, controller only: what it asks of the module, not what a car does with it.
"""
import unittest
from pathlib import Path

from ...car.ford.values import CAR
from ..core.limits import PATH_ANGLE_TO_CAN
from .harness import EXPLORER, F150_2021, UNKNOWN, car_control, car_state, controller, pscm_status

DT = 0.05     # s per frame
OVER = 0.01   # 1/m: asked to steer this much tighter than the plan


def stretches() -> list[list[tuple[float, float, bool, bool]]]:
  out: dict[int, list] = {}
  for line in (Path(__file__).parent / "data" / "low_speed_turns.csv").read_text().splitlines():
    if not line.startswith("#"):
      stretch, v, request, wanted, pressed = line.split(",")
      out.setdefault(int(stretch), []).append((float(v), float(request), wanted == "1", pressed == "1"))
  return list(out.values())


def drive(car, module, path_angle=True) -> dict:
  """Every stretch through a fresh controller. Seconds asked to steer more than OVER beyond the
  request on the command's own side, in all, with the driver's hands off, and in one go; the largest
  path angle sent, rad."""
  over = hands_off = longest = 0
  largest = 0.
  for frames in stretches():
    bp = controller(car, module, path_angle=path_angle)
    run = 0
    for v, request, wanted, pressed in frames:
      CS = car_state(v_ego=v, status=pscm_status(2) if bp.canfd else None, steering_pressed=pressed)
      _, commanded = bp.step_lateral(car_control(wanted, request), CS)
      beyond = wanted and abs(commanded) > abs(request) and (commanded - request) * commanded > 0 and abs(commanded - request) > OVER
      run = run + 1 if beyond else 0
      over += beyond
      hands_off += beyond and not pressed
      longest = max(longest, run)
      largest = max(largest, abs(bp.last_path_angle) / PATH_ANGLE_TO_CAN)
  return {"over": over * DT, "hands_off": hands_off * DT, "longest": longest * DT, "path_angle": largest}


class TestRecordedTurns(unittest.TestCase):
  def test_the_command_follows_the_plan_out_of_a_tight_turn(self):
    """With path angle on. Before the rules in carcontroller_ext._path (what path angle adds is held
    to what its rate takes back in a second, and to nothing while the driver steers) these stretches
    gave 55 s beyond the plan, 29 s of it hands off, 4.5 s in one go, with the path angle at 0.5 rad."""
    r = drive(CAR.FORD_F_150_MK14, F150_2021)
    self.assertLessEqual(r["over"], 3.0, r)
    self.assertLessEqual(r["hands_off"], 2.0, r)
    self.assertLessEqual(r["longest"], 1.0, r)

  def test_the_older_librarys_row(self):
    """The 2020-24 Explorer's row on the same requests (65 s before, 4 s in one go). Its path angle
    gain is under half the F-150's at these speeds, so canceling what the curvature signal still
    holds after a turn takes more path angle, which the module's own rate brings in more slowly."""
    r = drive(CAR.FORD_EXPLORER_MK6, EXPLORER)
    self.assertLessEqual(r["over"], 10.0, r)
    self.assertLessEqual(r["longest"], 2.0, r)

  def test_curvature_alone_is_never_beyond_the_plan_by_this_much(self):
    """A row with its switch off, and the fallback: the curvature signal moves at comma's
    jerk limit, which at these speeds is the request within a frame or two."""
    for module, path_angle in ((F150_2021, False), (UNKNOWN, True)):
      r = drive(CAR.FORD_F_150_MK14, module, path_angle)
      self.assertEqual((r["over"], r["path_angle"]), (0., 0.), (module, r))


if __name__ == "__main__":
  unittest.main()
