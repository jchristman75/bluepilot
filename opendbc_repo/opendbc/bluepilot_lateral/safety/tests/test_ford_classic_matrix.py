#!/usr/bin/env python3
"""
BluePilot Ford lateral: upstream's whole Ford safety matrix with the BP_LATERAL bit set.

Subclasses the three stock test classes so relay-malfunction, forwarding, button, longitudinal,
rx-hook and every other upstream test runs against the BluePilot tx hook. Only the tests whose
stock assertions the 4-signal lateral changes on purpose are replaced:

  * test_steer_allowed, test_curvature_rate_limits: assert upstream's single-signal limits; the
    BluePilot equivalents are in test_ford_classic_limits.py (every signal, exact boundaries).
  * test_max_lateral_acceleration: BluePilot caps at ISO_LATERAL_ACCEL - g*roll (~2.41 m/s^2)
    with a speed fudge, not upstream's ~3.6 m/s^2; CAN FD only.
  * test_rt_limits runs unchanged: it sends curvature-0 frames, which still get the message-rate
    check in ford_bp_curvature_cmd_checks (#24, #60). test_rt_limits_nonzero_curvature pins it for
    curvature mode.
"""
import unittest
from typing import TYPE_CHECKING

from ....safety.tests import common
from ...core.values_ext import FordSafetyFlagsSP
from ....safety.tests import test_ford
from ....safety.tests.libsafety import libsafety_py
from .classic_common import (
  BPFordLateralModel, CURVATURE_TO_CAN, MAX_CURVATURE_ERROR_CAN, CURVATURE_SIGNAL_MAX_CAN,
)
from ...tests import host

SKIP_REASON = "BluePilot 4-signal limits are asserted in test_ford_classic_limits.py"

# the mixin is always combined with an upstream Ford test class: the type checker sees that base, run time doesn't
if TYPE_CHECKING:
  _Base = test_ford.TestFordSafetyBase
else:
  _Base = object


class BPLateralMatrixMixin(_Base):
  """Set the bit before ford_init runs, clear it after, and swap the host's stock lateral tests
  (skipped below, or replaced).

  Class names must start with 'TestFord': common.py's cross-mode TX sweep only skips
  Ford-vs-Ford comparisons by that prefix."""

  CANFD = True
  PARAM_SP = int(FordSafetyFlagsSP.BP_LATERAL)
  MAX_CURVATURE_ERROR_CAN_BP = MAX_CURVATURE_ERROR_CAN  # FORD_LIMITS(_, 100); the pinion classes use MAX_CURVATURE_ERROR_CAN_PINION

  def setUp(self):
    self.safety = libsafety_py.libsafety
    host.set_safety_param(self.safety, self.PARAM_SP)
    # sunnypilot's setUp and _reset_safety_hooks set the second param from _safety_param_sp
    self._safety_param_sp = self.PARAM_SP
    # StarPilot: the bits ride the Ford param. Only the upstream bases that define SAFETY_PARAM
    # (sunnypilot, StarPilot) need this; IQ.Pilot's iqdbc base doesn't define it, and ford_param
    # is a no-op for non-StarPilot hosts anyway.
    if hasattr(self, "SAFETY_PARAM"):
      self.SAFETY_PARAM = host.ford_param(self.SAFETY_PARAM, self.PARAM_SP)
    super().setUp()  # stock setUp: packer, set_safety_hooks, init_tests
    self.model = BPFordLateralModel(self.CANFD, self.MAX_CURVATURE_ERROR_CAN_BP)

  def tearDown(self):
    host.set_safety_param(self.safety, 0)
    super().tearDown()  # the host's own resets (IQ.Pilot's AOL state)

  @unittest.skip(SKIP_REASON)
  def test_steer_allowed(self):
    pass

  # BluePilot's own lateral measures the curvature as bp-dev does, on the restraints module's yaw rate (0x091; or the
  # pinion), not the brake module's compensated one (0x077) the firmware check uses (modes/ford.h rx hook).
  # Its controller measures on the same signal (CarState.yawRate), so the two agree; test_classic_measures_on_0x091
  # pins it. These four are about the 0x077 measurement
  MEASURED_ON_0X077 = "the firmware check's measurement on 0x077; BluePilot's own lateral measures on 0x091"

  @unittest.skip(MEASURED_ON_0X077)
  def test_angle_measurements(self):
    pass

  @unittest.skip(MEASURED_ON_0X077)
  def test_learnt_yaw_offset(self):
    pass

  @unittest.skip(MEASURED_ON_0X077)
  def test_yaw_rate_raw_not_measured(self):
    pass

  @unittest.skip(MEASURED_ON_0X077)
  def test_yaw_rate_comp_no_value(self):
    pass

  # the mode check runs before every steering check (modes/ford.h ford_lat_ctl_mode_violation), so a frame it refuses
  # never reaches this one either; the step this test sends is inside BluePilot's own rate tables at 15 m/s
  @unittest.skip("the step is inside BluePilot's own rate tables; the mode check is ahead of every steering check")
  def test_a_frame_refused_for_its_mode_is_not_the_last_frame_sent(self):
    pass

  def test_classic_measures_on_0x091(self):
    """The curvature measurement follows the restraints module's yaw rate (0x091), as bp-dev's, and the compensated one
    (0x077) doesn't move it."""
    if getattr(self, "GEOMETRY_INDEX", None):
      self.skipTest("the pinion source measures on the pinion")
    for speed in (5., 20.):
      for curvature in (0.002, -0.002):
        self._reset_curvature_measurement(0, speed)
        if host.FORD_CAR_CODE["compensated yaw rate (0x077)"]:  # a host without it has no 0x077 to leave out
          comp_msg = "_yaw_rate_comp_msg"  # by name: BluePilot's Ford car code's test_ford helper, unknown elsewhere
          for _ in range(6):
            self.assertTrue(self._rx(getattr(self, comp_msg)(curvature, speed)))
          self.assertEqual((self.safety.get_curvature_meas_min(), self.safety.get_curvature_meas_max()), (0, 0))
        for _ in range(6):
          self.assertTrue(self._rx(self._yaw_rate_msg(curvature, speed)))
        expected = round(curvature * CURVATURE_TO_CAN)
        self.assertAlmostEqual(self.safety.get_curvature_meas_min(), expected, delta=1)
        self.assertAlmostEqual(self.safety.get_curvature_meas_max(), expected, delta=1)

  @unittest.skip(SKIP_REASON)
  def test_curvature_rate_limits(self):
    pass

  # IQ.Pilot's test_ford: its stock controller (CURVATURE_LIMITS.apply_limits) against the stock checks.
  # With BP_LATERAL set the car controller sends the BluePilot commands instead, never these.
  @unittest.skip(SKIP_REASON)
  def test_controller_limits_pass_safety(self):
    pass

  # IQ.Pilot's test_ford (from beta b589c894, upstream's error-band rework): the stock error band's relaxed
  # wind-down, and the stock controller against it with a measured-curvature offset. BluePilot's band is its
  # own (test_ford_classic_limits: test_curvature_error_band_convergence).
  @unittest.skip(SKIP_REASON)
  def test_curvature_error_relaxed_rate_limits(self):
    pass

  @unittest.skip(SKIP_REASON)
  def test_controller_limits_pass_safety_with_curvature_offset(self):
    pass

  def test_max_lateral_acceleration(self):
    """BluePilot's cap (CAN FD only) at ISO_LATERAL_ACCEL - g*roll over the fudged speed squared."""
    for speed in (12.0, 15.0, 20.0, 25.0, 30.0, 35.0):
      self.safety.set_controls_allowed(True)
      self._reset_curvature_measurement(0, speed)
      v_min = float(self.safety.get_vehicle_speed_min())
      cap = self.model.cap(v_min)
      for sign in (1, -1):
        for offset in (-5, -1, 0, 1, 5):
          curvature_can = sign * (cap + offset)
          if abs(curvature_can) > CURVATURE_SIGNAL_MAX_CAN:
            continue
          self._reset_curvature_measurement(curvature_can / CURVATURE_TO_CAN, speed)
          self._set_prev_desired_angle(curvature_can / CURVATURE_TO_CAN)
          should_tx = abs(curvature_can) <= cap
          with self.subTest(speed=speed, curvature_can=curvature_can):
            self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(True, 0, 0, curvature_can / CURVATURE_TO_CAN, 0)))

  def test_rt_limits_nonzero_curvature(self):
    """Upstream's rolling-window message-rate check, driven with a non-zero curvature (curvature mode)."""
    self.safety.set_controls_allowed(True)
    self._reset_curvature_measurement(0, 0)
    curvature = 1 / CURVATURE_TO_CAN
    max_rt_msgs = int(self.LATERAL_FREQUENCY * common.RT_INTERVAL / 1e6 * 1.2 + 1)
    half = common.RT_INTERVAL // 2

    def send():
      self._set_prev_desired_angle(curvature)
      return self._tx(self._lat_ctl_msg(True, 0, 0, curvature, 0, increment_timer=False))

    self.safety.set_timer(0)
    for i in range(max_rt_msgs * 2):
      self.assertEqual(i <= max_rt_msgs, send())
    self.safety.set_timer(half)
    self.assertFalse(send())
    self.safety.set_timer(half + 2 * common.RT_INTERVAL // 5)
    self.assertFalse(send())
    self.assertFalse(send())
    self.safety.set_timer(half + common.RT_INTERVAL)
    self.assertFalse(send())
    self.safety.set_timer(half + 2 * common.RT_INTERVAL)
    for _ in range(max_rt_msgs):
      self.assertTrue(send())


class TestFordBPCANFDStockSafety(BPLateralMatrixMixin, test_ford.TestFordCANFDStockSafety):
  CANFD = True


class TestFordBPCANFDLongitudinalSafety(BPLateralMatrixMixin, test_ford.TestFordCANFDLongitudinalSafety):
  CANFD = True


class TestFordBPLongitudinalSafety(BPLateralMatrixMixin, test_ford.TestFordLongitudinalSafety):
  CANFD = False


# the 2020-24 Explorer's programs that send their lane-centering status on 0x417 (Ford's own lane keeping while
# openpilot isn't steering), with the car's own cruise; test_ford's class for them is BluePilot's Ford car code's
if host.FORD_CAR_CODE["0x417 stock safety tests"]:
  Status417StockSafety = vars(test_ford)["TestFordCANStatus417StockSafety"]  # by name: unknown to a type checker elsewhere

  class TestFordBPCANStatus417Safety(BPLateralMatrixMixin, Status417StockSafety):
    CANFD = False


if __name__ == "__main__":
  unittest.main()
