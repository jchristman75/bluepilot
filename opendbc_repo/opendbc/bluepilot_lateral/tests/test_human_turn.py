"""The driver's own turn resets the steering module (core/human_turn.py): while the driver holds the wheel through a
turn, the inactive frame; a nudge leaves steering alone; on release the command ramps in from zero, inside the panda."""
import unittest

from ...car.ford.values import CAR
from ..core import limits
from ..core.human_turn import HUMAN_TURN_ANGLE_DEG, HUMAN_TURN_HOLD_PRETURNED_S, HUMAN_TURN_HOLD_S, HumanTurnDetector
from ..core.limits import STEER_DT
from ..host_types import PscmState, RequestState
from .harness import F150_2021, F150_2024, car_control, car_state, controller, decode, pscm_status
from .sim import Sim

MODE, CURVATURE, PATH_ANGLE = "LatCtl_D2_Rq", "LatCtlCurv_No_Actl", "LatCtlPath_An_Actl"
V = 12.  # m/s: a turn the driver makes by hand
K = 0.02  # 1/m: 2.9 m/s^2 at V


def frames_for(seconds: float) -> int:
  return int(round(seconds / STEER_DT))


class TestDetector(unittest.TestCase):
  def _hold(self, det, n, pressed=True, angle=90., enabled=True):
    return [det.update(enabled, pressed, angle) for _ in range(n)]

  def test_latches_after_the_hold(self):
    det = HumanTurnDetector()
    det.update(True, True, 10.)  # the driver takes the wheel near center and winds it through the angle
    out = self._hold(det, frames_for(HUMAN_TURN_HOLD_S) + 5)
    self.assertFalse(any(out[:frames_for(HUMAN_TURN_HOLD_S) - 1]))
    self.assertTrue(all(out[frames_for(HUMAN_TURN_HOLD_S) - 1:]))

  def test_a_nudge_is_not_a_turn(self):
    det = HumanTurnDetector()
    self.assertFalse(any(self._hold(det, frames_for(10.), angle=HUMAN_TURN_ANGLE_DEG - 1)))
    self.assertFalse(any(self._hold(det, frames_for(10.), pressed=False)))

  def test_a_wheel_already_turned_holds_longer(self):
    det = HumanTurnDetector()
    self._hold(det, 10, pressed=False, angle=60.)  # lateral control has the wheel turned in a curve
    out = self._hold(det, frames_for(HUMAN_TURN_HOLD_PRETURNED_S) + 5, angle=60.)
    self.assertFalse(any(out[:frames_for(HUMAN_TURN_HOLD_PRETURNED_S) - 1]))
    self.assertTrue(out[-1])

  def test_release_or_disengage_clears_it(self):
    for release in ({"pressed": False}, {"angle": 10.}, {"enabled": False}):
      det = HumanTurnDetector()
      det.update(True, True, 10.)
      self._hold(det, frames_for(HUMAN_TURN_HOLD_S) + 5)
      self.assertTrue(det.active)
      self.assertFalse(self._hold(det, 1, **release)[0], release)


class TestController(unittest.TestCase):
  def _step(self, bp, pressed=False, angle=0., request=K):
    msgs, _ = bp.step_lateral(car_control(True, request), car_state(V, -request * V, pscm_status(PscmState.active),
                                                                     steering_pressed=pressed, steering_angle=angle))
    return decode(msgs[0])

  def test_inactive_frame_while_the_driver_turns_then_ramp_from_zero(self):
    for module in (F150_2021, F150_2024):
      bp = controller(module=module)
      for _ in range(frames_for(3.)):
        self._step(bp)
      self.assertNotEqual(self._step(bp)[CURVATURE], 0)
      self._step(bp, True, 10.)  # the driver takes the wheel near center and winds it through the angle
      held = [self._step(bp, True, 120.) for _ in range(frames_for(HUMAN_TURN_HOLD_S + 2.))]
      before, during = held[:frames_for(HUMAN_TURN_HOLD_S) - 1], held[frames_for(HUMAN_TURN_HOLD_S) - 1:]
      self.assertTrue(all(f[MODE] == 1 for f in before), module)
      self.assertTrue(all(f[MODE] == 0 and f[CURVATURE] == 0 and f[PATH_ANGLE] == 0 for f in during), module)
      self.assertEqual(bp.state, RequestState.driver_turn)
      self.assertEqual(bp.status().requestState, int(RequestState.driver_turn))
      # released: asking again, from zero, one jerk step at a time
      first = self._step(bp)
      self.assertEqual(first[MODE], 1)
      self.assertLessEqual(abs(first[CURVATURE]), limits.MAX_LATERAL_JERK / (V * V) * STEER_DT + 2e-5)
      self.assertEqual(bp.state, RequestState.active)

  def test_a_nudge_in_a_curve_keeps_steering(self):
    bp = controller()
    for _ in range(frames_for(3.)):
      self._step(bp)
    frames = [self._step(bp, True, 20.) for _ in range(frames_for(5.))]
    self.assertTrue(all(f[MODE] == 1 for f in frames))

  def test_not_steering_is_not_a_driver_turn(self):
    """With lateral control off the frame is off, whatever the driver does."""
    bp = controller()
    for _ in range(frames_for(HUMAN_TURN_HOLD_S + 1.)):
      bp.step_lateral(car_control(False, 0.), car_state(V, 0., pscm_status(PscmState.available), steering_pressed=True,
                                                         steering_angle=120.))
    self.assertEqual(bp.state, RequestState.off)


class TestAgainstThePanda(unittest.TestCase):
  """Through the car interface's CAN parsing and the compiled panda check: the driver's turn, its reset and the ramp
  back in are all accepted, and nothing counts against the health check."""

  def _drive(self, module, path_angle):
    sim = Sim(CAR.FORD_F_150_MK14, module, path_angle=path_angle)
    try:
      steps = lambda s: int(round(s / limits.DT_CTRL))  # noqa: E731
      frames = []
      for _ in range(steps(5.)):
        frames += sim.run(V, K, K)
      sim.steering_angle, sim.steering_torque = 10., 3.  # the driver takes the wheel and winds it through the angle
      during = []
      for _ in range(steps(0.2)):
        during += sim.run(V, K, K)
      sim.steering_angle = 150.
      for _ in range(steps(HUMAN_TURN_HOLD_S + 2.)):
        during += sim.run(V, K * 1.5, K)
      sim.steering_angle, sim.steering_torque = 0., 0.
      after = []
      for _ in range(steps(5.)):
        after += sim.run(V, K, K)
      every = frames + during + after
      self.assertTrue(all(f.accepted for f in every), module)
      self.assertEqual(sim.tx_blocked, 0)
      self.assertTrue(any(f.mode == 0 for f in during), "no reset while the driver turned")
      self.assertEqual(during[-1].mode, 0)
      self.assertTrue(all(f.mode == 1 for f in after[5:]), "steering didn't come back after the turn")
      self.assertFalse(sim.status.degraded, sim.status.degradedReason)
    finally:
      sim.close()

  def test_path_angle_row(self):
    self._drive(F150_2021, True)

  def test_curvature_row(self):
    self._drive(F150_2024, None)


if __name__ == "__main__":
  unittest.main()
