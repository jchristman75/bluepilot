"""BluePilot's own lateral (classic/, bp-dev's) on sunnypilot's car interface behind the compiled panda (sim.py): who
steers with "Database Tuning" off and on, both modes through the panda's own check, and the angle-mode bits on
the host's own Lane_Assist_Data1."""
import unittest

from ...car.ford.values import CAR
from ..can import fordcan_ext
from ..core.values_ext import FordSafetyFlagsSP
from ..host_types import LateralController
from . import host
from .harness import EXPLORER, F150_2021, FIRMWARE, FIRMWARE_OFF, UNKNOWN

LKA_ADDR = 0x3CA
ANGLE = {"FordPrefLateralControl": 1}


def _sim(*args, **kwargs):
  from .sim import Sim
  return Sim(*args, **kwargs)


@unittest.skipUnless(host.NAME == "sunnypilot", "the simulation drives sunnypilot's car interface")
class TestWhoSteers(unittest.TestCase):
  def test_firmware_control_off_is_bluepilots_own_lateral_on_every_module(self):
    """Switched off by the driver: a module with a row steers by BluePilot's own lateral too, and the panda runs its check."""
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER), (CAR.FORD_F_150_MK14, UNKNOWN)):
      with self.subTest(car=str(car), module=module):
        sim = _sim(car, module, params=dict(FIRMWARE_OFF), path_angle=None)
        try:
          bp = sim.CI.CC.bp
          self.assertIsNotNone(bp.classic)
          self.assertFalse(bp.active)
          self.assertTrue(bp.steers)
          self.assertEqual(sim.CP_SP.safetyParam & 0x7F, FordSafetyFlagsSP.BP_LATERAL)
          self.assertEqual(bp.status().controller, LateralController.classic)
        finally:
          sim.close()

  def test_firmware_control_on_steers_a_row_and_leaves_the_rest(self):
    for module, firmware in ((F150_2021, True), (UNKNOWN, False), (None, False)):
      with self.subTest(module=module):
        sim = _sim(CAR.FORD_F_150_MK14, module, params=dict(FIRMWARE), path_angle=None)
        try:
          bp = sim.CI.CC.bp
          self.assertEqual(bp.active, firmware)
          self.assertEqual(bp.classic is None, firmware)
          self.assertEqual(bool(sim.CP_SP.safetyParam & FordSafetyFlagsSP.BP_FIRMWARE), firmware)
        finally:
          sim.close()


@unittest.skipUnless(host.NAME == "sunnypilot", "the simulation drives sunnypilot's car interface")
class TestClassicBehindThePanda(unittest.TestCase):
  def _curve(self, sim, v: float, curvature: float, steps: int = 600):
    """Engage on a straight, then a gentle curve at this speed and back, the request following the road."""
    sim.set_panda_allowed(False)
    for _ in range(50):
      sim.run(v, 0., 0., lat_active=False)
    sim.set_panda_allowed(True)
    for i in range(steps):
      k = curvature * min(1., i / 200.) if i < steps // 2 else curvature * max(0., (steps - i) / 200.)
      sim.run(v, k, k)

  def test_curvature_mode(self):
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      for v in (8., 20., 30.):
        with self.subTest(car=str(car), v=v):
          sim = _sim(car, module, params=dict(FIRMWARE_OFF), path_angle=None)
          try:
            self._curve(sim, v, 0.8 / v ** 2)
            refused = [f.step for f in sim.frames if not f.accepted]
            self.assertEqual(refused, [])
            self.assertTrue(any(f.mode == 1 for f in sim.frames))
          finally:
            sim.close()

  def test_angle_mode_through_the_panda(self):
    """Angle mode (FordPrefLateralControl 1): path angle does the steering, curvature held at 0, and the host's own
    Lane_Assist_Data1 carries the angle-mode bit, so the panda judges the frames by angle mode's rules."""
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      for v in (8., 20., 30.):
        with self.subTest(car=str(car), v=v):
          sim = _sim(car, module, params=dict(FIRMWARE_OFF), published=dict(ANGLE), path_angle=None)
          try:
            lka, path_angles = [], []
            real_apply = sim.CI.apply

            def apply(CC, CC_SP, t, real_apply=real_apply, lka=lka, path_angles=path_angles, sim=sim):
              out = real_apply(CC, CC_SP, t)
              lka.extend(dat for addr, dat, _ in out[1] if addr == LKA_ADDR)
              path_angles.append(abs(sim.CI.CC.bp.status().pathAngle))
              return out
            sim.CI.apply = apply
            self._curve(sim, v, 0.8 / v ** 2)
            self.assertTrue(sim.CI.CC.bp.classic.angle_mode)
            self.assertGreater(max(path_angles), 0.001)  # path angle steered
            self.assertEqual([f.step for f in sim.frames if not f.accepted], [])
            self.assertTrue(lka)
            self.assertTrue(all(d[fordcan_ext.BP_LKA_ANGLE_MODE_BYTE] & fordcan_ext.BP_LKA_ANGLE_MODE_MASK for d in lka))
          finally:
            sim.close()

  def test_firmware_control_sends_no_angle_mode_bits(self):
    sim = _sim(CAR.FORD_F_150_MK14, F150_2021, published=dict(ANGLE), path_angle=None)
    try:
      self.assertIsNone(sim.CI.CC.bp.lka_bits())
    finally:
      sim.close()

  @unittest.expectedFailure
  def test_engage_in_a_curve_between_14_and_18_m_s(self):
    """bp-dev's own lateral, as it is in BluePilotDev/bluepilot-lateral (fc63ddac0), engaging while the car already takes
    a 1.5 m/s^2 curve at 14-18 m/s: its controller's wind-up rate (values_ext BP_ANGLE_LIMITS) is below the step the
    panda requires toward the measured band (safety/classic/lateral.h, its relaxed delta), so the first frame is refused,
    the panda restarts from zero, the controller doesn't know it, and every frame after is refused to the end of the
    curve. Measured on bp-dev's own library and opendbc: 100 of 100 frames at 14, 16 and 18 m/s, none at 11, 12 or 22.
    Left as it is on purpose (classic/ keeps today's lateral unchanged); this pins the case until a fix changes it."""
    for car in (CAR.FORD_F_150_MK14, CAR.FORD_EXPLORER_MK6):
      for v in (14., 16., 18.):
        sim = _sim(car, UNKNOWN, params=dict(FIRMWARE), path_angle=None)
        try:
          curvature = 1.5 / v ** 2
          sim.set_panda_allowed(False)
          for _ in range(50):
            sim.run(v, curvature, curvature, lat_active=False)
          sim.set_panda_allowed(True)
          for _ in range(400):
            sim.run(v, curvature, curvature)
          self.assertEqual([f.step for f in sim.frames if not f.accepted], [])
        finally:
          sim.close()


if __name__ == "__main__":
  unittest.main()
