#!/usr/bin/env python3
"""
BluePilot Ford lateral safety: upstream's whole Ford suite with the BP_FIRMWARE bit set, and the tests
of what BluePilot's check does differently.

Subclassing upstream's three Ford test classes runs relay-malfunction, forwarding, buttons,
longitudinal, the rx hook and every other upstream test against the tx hook with BluePilot's check in
it. Three of upstream's tests assert parts of comma's check that BluePilot's replaces on purpose, and
are replaced here by BluePilot's own:
  * test_steer_allowed: upstream refuses any path angle; BluePilot bounds it (test_steer_allowed below
    keeps upstream's sweep, with path angle judged by the bound).
  * test_curvature_rate_limits: upstream's band around the measured curvature, which BluePilot's check
    doesn't have (test_lateral_jerk_limit, test_band_only_without_path_angle).
  * test_max_lateral_acceleration runs unchanged, against the cap of the bus.
"""
import math
import random
import unittest
from typing import TypedDict

import numpy as np

from ....car.structs import CarParams
from ....car.ford.values import FordSafetyFlags
from ....safety.tests import common
from ....safety.tests import test_ford
from ....safety.tests.libsafety import libsafety_py
from ....safety.tests.common import CANPackerSafety
from ...core import limits, strategy
from ...core.values_ext import FordSafetyFlagsSP, bound_of
from ...host_types import SupportLevel
from ...tests import host
from .ford_bluepilot_common import (
  BoundCap, curvature_most, curve_param, firmware_param, limit_param, bound_lat_accel, table_lat_accel,
  BluePilotLateralOn, CURVATURE_TO_CAN, PATH_ANGLE_TO_CAN, Ranges, accel_cap_can, accepted, gain_can, implied_can, jerk_step_can, pause,
  frame_steps, settled, init_hold_over, INIT_HOLD_US, reset_measurement_band_off,
)

def message_harness(cls: type[test_ford.TestFordSafetyBase] = test_ford.TestFordCANFDStockSafety) -> test_ford.TestFordSafetyBase:
  """Upstream's Ford test class as a message builder on the safety library (none of its tests run from here)."""
  h = cls("test_steer_allowed")
  h.packer = CANPackerSafety("ford_lincoln_base_pt")
  h.safety = libsafety_py.libsafety
  return h


SPEEDS = (0.5, 3.0, 8.0, 10.5, 15.0, 20.0, 25.0, 30.0, 38.0)


class BluePilotLateralTests(BluePilotLateralOn):
  # IQ.Pilot's test_ford runs its stock controller against the stock check: with BP_LATERAL set the
  # car controller sends BluePilot's commands instead, never these.
  @unittest.skip("the stock controller doesn't run with BluePilot lateral on")
  def test_controller_limits_pass_safety(self):
    pass

  @unittest.skip("the stock controller doesn't run with BluePilot lateral on")
  def test_controller_limits_pass_safety_with_curvature_offset(self):
    pass

  @unittest.skip("BluePilot's check has no band around the measured curvature")
  def test_curvature_error_relaxed_rate_limits(self):
    pass

  @unittest.skip("BluePilot's check has no band around the measured curvature (IQ.Pilot's name for the band test)")
  def test_curvature_error_limits(self):
    pass

  # comma's band around the measured curvature, on 0x077: BluePilot's check has it on its rows without path angle, as
  # comma's stock check has it (a module steers for the curvature there); a row with path angle has none, because the
  # module steers for more than the curvature by design (the path angle's share)
  def test_curvature_rate_limits(self):
    if self.PATH_ANGLE:
      self.skipTest("a row with path angle has no band around the measured curvature: test_lateral_jerk_limit")
    if not host.FORD_CAR_CODE["curvature band"]:
      self.skipTest("the host binds no band around the measured curvature (BP_HOST_CURVATURE_BAND_LIMITS)")
    if not self.CANFD:
      super().test_curvature_rate_limits()
      return
    # On CAN FD the row's own table can be under comma's cap (2.0-3.0 m/s^2), so upstream's cases (the car 0.004 1/m off
    # the command, at every speed to 40 m/s) reach speeds where the band's edge lies past what the controller can send,
    # and the check, by comma's own rule, never requires that: upstream's cases where the band lies under this bus's
    # cap, both turn ways
    small = 1
    err = round(self.MAX_CURVATURE_ERROR * self.DEG_TO_CAN)
    self.safety.set_controls_allowed(True)
    for speed in (11., 14., 18.):
      for sign in (1, -1):
        meas = 2 * err  # the car 0.004 1/m off a command of 0
        self._reset_curvature_measurement(sign * meas / self.DEG_TO_CAN, speed)
        relaxed = self._get_max_curvature_delta_relaxed_can(speed)
        delta = self._get_max_curvature_delta_can(speed)
        self.assertLessEqual(meas + err, self._get_max_curvature_relaxed_can(speed))
        for should_tx, initial, desired in ((False, 0, relaxed - small), (True, 0, relaxed), (True, 0, delta), (False, 0, delta + small),
                                            (True, err - small, err - small), (False, err - 2 * small, err - 2 * small),
                                            (False, err - small, err - 2 * small)):
          with self.subTest(speed=speed, sign=sign, initial=initial, desired=desired):
            self.safety.set_desired_curvature_last(sign * initial)
            self.assertEqual(should_tx, self._tx(self.path_msg(True, sign * desired)))

  def test_learnt_yaw_offset(self):
    if self.PATH_ANGLE:
      self.skipTest("a row with path angle has no band around the measured curvature, so no yaw offset can hold its curve back")
    if not host.FORD_CAR_CODE["learnt yaw offset test"]:
      self.skipTest("the host's test_ford has no test_learnt_yaw_offset")
    name = "test_learnt_yaw_offset"  # by name: only BluePilot's Ford car code's test_ford has it, so a type checker
    getattr(super(), name)()         # on any other host would find no such attribute

  # upstream's two tests below set the last command and send the next frame far from it; with path angle the panda
  # also holds the frame to where the module's copies are, which only accepted frames move. They run unchanged on the
  # curvature-only classes; test_lateral_accel_cap_on_implied_curvature, test_the_cap_and_the_jerk_limit_on_every_curve
  # and test_restart_from_zero_after_violation hold the same rules with path angle.
  def test_max_lateral_acceleration(self):
    if self.PATH_ANGLE:
      self.skipTest("sets the last command without the module's copies (path angle on)")
    super().test_max_lateral_acceleration()

  def test_curvature_violation(self):
    if self.PATH_ANGLE:
      self.skipTest("sets the last command without the module's copies (path angle on)")
    super().test_curvature_violation()

  def _needs_path_angle(self):
    if not self.PATH_ANGLE:
      self.skipTest("a test of the path angle bound: path angle is refused without its bit")

  def test_path_angle_needs_its_bit(self):
    """Path angle steers only on a car whose steering module matched a table row that uses it, which
    car init tells the panda in a startup bit. Without the bit one wire step of path angle is refused,
    while asking and not, and the same frame without it passes."""
    self._reset_curvature_measurement(0, 20.)
    self.safety.set_controls_allowed(True)
    for path_angle in (1, -1, 5):
      self.assertTrue(self._tx(self.path_msg(True, 0, 0)))
      self.assertEqual(self.PATH_ANGLE, self._tx(self.path_msg(True, 0, path_angle)), path_angle)
      self.assertTrue(self._tx(self.path_msg(False, 0, 0)))
      self.assertFalse(self._tx(self.path_msg(False, 0, path_angle)))

  def _walk_to(self, curvature: int, path_angle: int):
    """Bring the panda's last command to (curvature, path angle) through accepted frames only, from an
    inactive frame: one signal at a time, each frame well inside the jerk step."""
    v_min = self.speeds()[0]
    frame_c, frame_p = frame_steps(self.curve)  # no faster than the module's copies follow
    step = max(min(jerk_step_can(v_min) - 3, frame_c), 1)
    path_angle_step = max(min(int(step / float(gain_can(v_min, self.curve))) if self.PATH_ANGLE else 1, frame_p), 1)
    c = p = 0
    self.assertTrue(self._tx(self.path_msg(False, 0, 0)))  # the inactive frame: the last command is zero from here
    pause(self)  # and the module's copies too
    while (c, p) != (curvature, path_angle):
      if p != path_angle:
        p += int(np.clip(path_angle - p, -path_angle_step, path_angle_step))
      else:
        c += int(np.clip(curvature - c, -step, step))
      self.assertTrue(self._tx(self.path_msg(True, c, p)), (c, p))
    pause(self)  # the module's copies at the frame

  def _settle(self, curvature: int):
    """The panda's last command at this curvature: with path angle walked there (the module's copies with it), without
    it set directly, as upstream's tests do."""
    if self.PATH_ANGLE:
      self._walk_to(curvature, 0)
    else:
      self.safety.set_desired_curvature_last(curvature)

  def test_steer_allowed(self):
    """Upstream's sweep over every signal. Path offset and curvature rate must be inactive; curvature
    and path angle pass when the curvature signal and the curvature they imply are inside the cap and one
    jerk step of the last, and with path angle when what the module's copies can steer for stays inside the cap
    (here they are at zero)."""
    path_offsets = (-2.5, 0., 2.5)
    curvature_rates = (-0.001, 0., 0.001)
    path_angles = (-600, -200, -1, 0, 1, 200, 600)
    curvatures = (-1000, -500, -1, 0, 1, 500, 1000)
    for speed in (9., 11., 25.):
      self._reset_curvature_measurement(0, speed)
      v_min = self.speeds()[0]
      for controls_allowed in (True, False):
        for enabled in (True, False):
          for path_offset in path_offsets:
            for curvature_rate in curvature_rates:
              for path_angle in path_angles:
                for curvature in curvatures:
                  self.safety.set_controls_allowed(controls_allowed)
                  self.__class__.lat_ctl_frame %= 80000  # the harness's timer stays inside 32 bits
                  self._tx(self.path_msg(False, 0, 0))
                  pause(self)  # the module's copies at zero
                  self.safety.set_desired_curvature_last(curvature)
                  inside = (abs(curvature) <= limits.CURVATURE_MAX_CAN and abs(path_angle) <= limits.PATH_ANGLE_MAX_CAN and
                            accepted(curvature, path_angle, curvature, 0, v_min, self.lat_accel(v_min), self.curve) and
                            (self.PATH_ANGLE or path_angle == 0))
                  if enabled:
                    should_tx = controls_allowed and path_offset == 0 and curvature_rate == 0 and inside
                  else:
                    should_tx = path_offset == 0 and curvature_rate == 0 and curvature == 0 and path_angle == 0
                  with self.subTest(speed=speed, controls_allowed=controls_allowed, enabled=enabled, path_offset=path_offset,
                                    curvature_rate=curvature_rate, path_angle=path_angle, curvature=curvature):
                    self.assertEqual(should_tx, self._tx(self.path_msg(enabled, curvature, path_angle, path_offset, curvature_rate)))

  def test_lateral_jerk_limit(self):
    """One lateral-jerk step of implied curvature per frame, to the wire step, on curvature alone and on path angle
    alone."""
    self.safety.set_controls_allowed(True)
    for speed in SPEEDS:
      self._reset_curvature_measurement(0, speed)
      v_min = self.speeds()[0]
      step = jerk_step_can(v_min)
      cap = accel_cap_can(self.lat_accel(v_min), v_min)
      for last in (0, 40, -40):
        if abs(last) + step + 1 > min(cap, limits.CURVATURE_MAX_CAN):
          continue
        for delta in (step, step + 1, -step, -step - 1):
          self._settle(last)
          should_tx = accepted(last + delta, 0, last, 0, v_min, self.lat_accel(v_min), self.curve, settled(last, 0))
          with self.subTest(speed=speed, last=last, delta=delta):
            self.assertEqual(should_tx, self._tx(self.path_msg(True, last + delta)))
      if not self.PATH_ANGLE:
        continue
      # path angle: the same step, through the gain
      path_angle = next((p for p in range(1, limits.PATH_ANGLE_MAX_CAN + 1) if implied_can(0, p, v_min, self.curve) > min(step, cap)), None)
      if path_angle is None:  # at walking speed a step is more than the whole path angle range
        continue
      for sign in (1, -1):
        for p in (path_angle - 1, path_angle):
          self._settle(0)
          with self.subTest(speed=speed, path_angle=sign * p):
            self.assertEqual(accepted(0, sign * p, 0, 0, v_min, self.lat_accel(v_min), self.curve), self._tx(self.path_msg(True, 0, sign * p)))

  def test_the_cap_holds_on_where_the_copies_can_be(self):
    """With path angle, the module may still hold any curvature between its copy's range's ends: the curvature it was
    sent a moment ago, or zero. A frame that brings the curvature down while path angle comes in is refused while the
    old curvature with the new path angle steers past the cap, and the same frame passes once the range has come
    down with the module's rate. On both sides: a left curve's mirror is the low end of each range. The mirror's
    decisions are the panda's to the wire step."""
    self._needs_path_angle()
    self.safety.set_controls_allowed(True)
    for speed in (15., 20., 30.):  # where the cap is inside the curvature signal's range on both buses
      self._reset_curvature_measurement(0, speed)
      v_min = self.speeds()[0]
      cap, step, g = accel_cap_can(self.lat_accel(v_min), v_min), jerk_step_can(v_min), float(gain_can(v_min, self.curve))
      self.assertLess(cap - 2, limits.CURVATURE_MAX_CAN)
      for sign in (1, -1):
        start = sign * (cap - 2)
        p = sign * max(int((step - 1) / g), 1)  # what the jerk step leaves for path angle, the curvature held
        c = start - sign * max(int(g * abs(p)), 1)  # and the curvature down by what it adds: the frame alone is under the cap
        with self.subTest(speed=speed, sign=sign):
          self.assertLessEqual(abs(implied_can(c, p, v_min, self.curve)), cap)
          self._walk_to(start, 0)
          self.assertEqual(accepted(c, p, start, 0, v_min, self.lat_accel(v_min), self.curve, settled(start, 0)), False)
          self.assertFalse(self._tx(self.path_msg(True, c, p)))
          self._walk_to(c, 0)
          self.assertEqual(accepted(c, p, c, 0, v_min, self.lat_accel(v_min), self.curve, settled(c, 0)), True)
          self.assertTrue(self._tx(self.path_msg(True, c, p)))

  def test_the_cap_holds_on_where_the_path_angle_copy_can_be(self):
    """The same for the path angle's copy: the module may still hold the path angle it was sent a moment ago. A frame
    that brings the path angle down while curvature comes in is refused while the old path angle with the new
    curvature steers past the cap, and passes once the path angle's range has come down. On both sides."""
    self._needs_path_angle()
    self.safety.set_controls_allowed(True)
    for speed in (15., 20., 30.):
      self._reset_curvature_measurement(0, speed)
      v_min = self.speeds()[0]
      cap, step, g = accel_cap_can(self.lat_accel(v_min), v_min), jerk_step_can(v_min), float(gain_can(v_min, self.curve))
      most = max(q for q in range(limits.PATH_ANGLE_MAX_CAN + 1) if implied_can(0, q, v_min, self.curve) <= cap - 2)
      k = step - 1                     # curvature in by what the jerk step allows
      down = max(round(k / g), 1)      # and the path angle down by as much implied curvature
      for sign in (1, -1):
        start, c, p = sign * most, sign * k, sign * (most - down)
        with self.subTest(speed=speed, sign=sign):
          self.assertLessEqual(abs(implied_can(c, p, v_min, self.curve)), cap)
          self.assertGreater(k + g * most, cap + 0.5)  # the new curvature with the old path angle: past the cap
          self._walk_to(0, start)
          self.assertEqual(accepted(c, p, 0, start, v_min, self.lat_accel(v_min), self.curve, settled(0, start)), False)
          self.assertFalse(self._tx(self.path_msg(True, c, p)))
          self._walk_to(0, p)
          self.assertEqual(accepted(c, p, 0, p, v_min, self.lat_accel(v_min), self.curve, settled(0, p)), True)
          self.assertTrue(self._tx(self.path_msg(True, c, p)))

  def test_lateral_accel_cap_on_implied_curvature(self):
    """The cap bounds curvature plus the path angle's share, not the curvature signal alone."""
    self._needs_path_angle()
    self.safety.set_controls_allowed(True)
    for speed in (12., 20., 30.):
      self._reset_curvature_measurement(0, speed)
      v_min = self.speeds()[0]
      cap = accel_cap_can(self.lat_accel(v_min), v_min)
      # half the cap on curvature, path angle up to the cap, then curvature for the last steps to it
      path_angle = next(p for p in range(1, 2000) if implied_can(cap // 2, p, v_min, self.curve) > cap) - 1
      curvature = cap // 2 + cap - implied_can(cap // 2, path_angle, v_min, self.curve)
      self.assertEqual(implied_can(curvature, path_angle, v_min, self.curve), cap)
      self._walk_to(curvature, path_angle)
      self.assertFalse(self._tx(self.path_msg(True, curvature, path_angle + 1)), speed)
      self._walk_to(curvature, path_angle)
      self.assertFalse(self._tx(self.path_msg(True, curvature + 1, path_angle)), speed)
      # the same curvature alone is far inside the cap
      self._walk_to(curvature + 1, 0)

  def test_curvature_cannot_hide_behind_an_opposite_path_angle(self):
    """Curvature and path angle of opposite signs can cancel in the implied curvature. The curvature
    signal is bounded on its own too, so a jump in it is refused whatever the path angle does."""
    self._needs_path_angle()
    self.safety.set_controls_allowed(True)
    for speed in (12., 20., 30.):
      self._reset_curvature_measurement(0, speed)
      v_min = self.speeds()[0]
      step = jerk_step_can(v_min)
      jump = 4 * step
      path_angle = -round(jump / float(gain_can(v_min, self.curve)))  # the implied curvature stays where it was
      self.assertLessEqual(abs(implied_can(jump, path_angle, v_min, self.curve)), step)
      self.assertTrue(self._tx(self.path_msg(False, 0, 0)))
      self.assertTrue(self._tx(self.path_msg(True, 0, 0)))
      self.assertFalse(self._tx(self.path_msg(True, jump, path_angle)), speed)

  def test_path_angle_range(self):
    self._needs_path_angle()
    self.safety.set_controls_allowed(True)
    self._reset_curvature_measurement(0, 1.)  # the cap is far away at walking speed
    for sign in (1, -1):
      self._walk_to(0, sign * 1000)
      self.assertFalse(self._tx(self.path_msg(True, 0, sign * 1001)))

  def test_band_only_without_path_angle(self):
    """comma's band around the measured curvature (on 0x077), on BluePilot's rows without path angle only: with the car in
    a 0.005 1/m curve at 20 m/s and the last command 0, a frame of 0 or one jerk step away from the car is refused there
    (comma's check: a command outside the band must move toward it), and one a jerk step toward it is taken; with path
    angle the module steers for more than the curvature by design, and both pass. (Before, both passed on every row.)"""
    if not self.PATH_ANGLE and not host.FORD_CAR_CODE["curvature band"]:
      self.skipTest("the host binds no band around the measured curvature (BP_HOST_CURVATURE_BAND_LIMITS)")
    self.safety.set_controls_allowed(True)
    speed = 20.
    self._reset_curvature_measurement(0.005, speed)
    step = jerk_step_can(self.speeds()[0])
    for curvature, toward in ((0, False), (-step, False), (step - 1, True)):
      self.safety.set_desired_curvature_last(0)
      with self.subTest(curvature=curvature):
        self.assertEqual(self.PATH_ANGLE or toward, self._tx(self.path_msg(True, curvature)))

  def test_inactive_frame_must_be_zero(self):
    self.safety.set_controls_allowed(True)
    self._reset_curvature_measurement(0, 20.)
    self.assertTrue(self._tx(self.path_msg(False, 0, 0)))
    self.assertFalse(self._tx(self.path_msg(False, 1, 0)))
    self.assertFalse(self._tx(self.path_msg(False, 0, 1)))

  def test_restart_from_zero_after_violation(self):
    """After a refused frame the last command is zero for both signals: the command that was fine a
    frame ago is refused, and a ramp from zero is accepted. With path angle the panda keeps its ranges of the module's
    copies (the module still has the last frame it took), with zero inside, so the ramp needs no inactive frame first."""
    self.safety.set_controls_allowed(True)
    self._reset_curvature_measurement(0, 20.)
    step = jerk_step_can(self.speeds()[0])
    self._walk_to(4 * step, 0)
    self.assertFalse(self._tx(self.path_msg(True, 6 * step)))       # a jump: refused
    self.assertFalse(self._tx(self.path_msg(True, 4 * step)))       # where we were: now a jump from zero
    self.assertTrue(self._tx(self.path_msg(True, step)))            # from zero: accepted
    if not self.PATH_ANGLE:
      return
    v_min = self.speeds()[0]
    p = next(q for q in range(1, limits.PATH_ANGLE_MAX_CAN) if implied_can(0, q, v_min, self.curve) > step) - 1  # a jerk step of path angle
    self._walk_to(0, 2 * p)
    self.assertFalse(self._tx(self.path_msg(True, 6 * step, 2 * p)))
    self.assertFalse(self._tx(self.path_msg(True, 0, 2 * p)))       # the path angle restarted from zero too
    self.assertTrue(self._tx(self.path_msg(True, 0, p)))            # a jerk step from zero
    self.assertTrue(self._tx(self.path_msg(False, 0, 0)))
    self.assertTrue(self._tx(self.path_msg(True, 0, 1)))

  def test_a_frame_the_relay_flag_blocks_is_not_the_last_frame_sent(self):
    """safety.h puts no frame on the bus while the relay-malfunction flag is set, after the mode's hook has passed it:
    the module never gets it, so the next frame is judged against the last one that went out (zero after a refusal)."""
    self.safety.set_controls_allowed(True)
    self._reset_curvature_measurement(0, 20.)
    step = jerk_step_can(self.speeds()[0])
    self._walk_to(2 * step, 0)
    self.safety.set_relay_malfunction(True)
    self.assertFalse(self._tx(self.path_msg(True, 3 * step)))
    self.safety.set_relay_malfunction(False)  # a panda clears it only in set_safety_hooks; here, to see the state
    self.assertFalse(self._tx(self.path_msg(True, 4 * step)), "a jerk step from a frame that never went out")
    self.assertTrue(self._tx(self.path_msg(True, step)))

  def test_restart_from_zero_after_controls_not_allowed(self):
    self._reset_curvature_measurement(0.004, 20.)
    self.safety.set_controls_allowed(True)
    step = jerk_step_can(self.speeds()[0])
    self._walk_to(3 * step, 0)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self.path_msg(True, 3 * step)))
    self.assertTrue(self._tx(self.path_msg(False, 0)))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self.path_msg(True, 3 * step)))       # not where it left off, nor at the car's curvature
    self.assertTrue(self._tx(self.path_msg(True, step)))

  def test_no_steering_after_a_zero_frame_while_disengaged(self):
    """The reset-bypass latch of earlier BluePilot safety: a frame with curvature 0 and path angle 0
    switched every check off for the next 3 s, the controls-allowed gate included."""
    self._reset_curvature_measurement(0, 20.)
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self.path_msg(False, 0, 0)))
    self.assertFalse(self._tx(self.path_msg(True, 0, 0)))           # the zero frame, asking to steer
    for i in range(1, 70):
      self.assertFalse(self._tx(self.path_msg(True, i, 0)), i)

  def test_jump_after_a_straight_frame_is_refused(self):
    self._reset_curvature_measurement(0, 20.)
    self.safety.set_controls_allowed(True)
    step = jerk_step_can(self.speeds()[0])
    self.assertTrue(self._tx(self.path_msg(True, 0, 0)))
    self.assertFalse(self._tx(self.path_msg(True, 10 * step, 0)))
    self.assertTrue(self._tx(self.path_msg(True, 0, 0)))
    self.assertFalse(self._tx(self.path_msg(True, 0, 400)))

  def test_init_leaves_no_state(self):
    """Nothing passes after a safety-mode init because of what was sent before it."""
    self._reset_curvature_measurement(0, 20.)
    self.safety.set_controls_allowed(True)
    step = jerk_step_can(self.speeds()[0])
    self._needs_path_angle()
    self._walk_to(3 * step, 40)
    BluePilotLateralOn.setUp(self)  # the safety mode's init again, with this class's startup bits and param
    self._reset_curvature_measurement(0, 20.)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self.path_msg(True, 3 * step, 40)))
    self.assertFalse(self._tx(self.path_msg(True, 0, 40)))
    self.assertTrue(self._tx(self.path_msg(True, 1, 1)))

  def test_rt_limits_while_steering(self):
    """Upstream's rolling-window message-rate check, with a non-zero command."""
    self.safety.set_controls_allowed(True)
    self._reset_curvature_measurement(0, 0)
    max_rt_msgs = int(self.LATERAL_FREQUENCY * common.RT_INTERVAL / 1e6 * 1.2 + 1)
    self.safety.set_timer(0)
    for i in range(max_rt_msgs * 2):
      self.safety.set_desired_curvature_last(1)
      self.assertEqual(i <= max_rt_msgs, self._tx(self._lat_ctl_msg(True, 0, 0, 1 / CURVATURE_TO_CAN, 0, increment_timer=False)))


class TestFordBluePilotCANFDStockSafety(BluePilotLateralTests, test_ford.TestFordCANFDStockSafety):
  CANFD = True


class TestFordBluePilotCANFDLongitudinalSafety(BluePilotLateralTests, test_ford.TestFordCANFDLongitudinalSafety):
  CANFD = True


class TestFordBluePilotLongitudinalSafety(BluePilotLateralTests, test_ford.TestFordLongitudinalSafety):
  CANFD = False


# The same check as car init sets it for a module without a table row that uses path angle: every
# car until a row's switch is on. One class per bus.
class TestFordBluePilotCurvatureOnlyCANFDStockSafety(BluePilotLateralTests, test_ford.TestFordCANFDStockSafety):
  CANFD = True
  PATH_ANGLE = False


class TestFordBluePilotCurvatureOnlyLongitudinalSafety(BluePilotLateralTests, test_ford.TestFordLongitudinalSafety):
  CANFD = False
  PATH_ANGLE = False


# km/h: every speed point of the five curves' tables, a point between each two, and past the last
GAIN_SPEEDS_KPH = (12., 15., 18., 22., 24., 30., 38., 45., 52., 60., 80., 100., 108., 115., 122., 130., 145., 160., 180., 200.,
                   210., 220., 230.)


class TestFordBluePilotGainCurves(BoundCap, unittest.TestCase):
  """The bound car init names picks the steering module's own path angle gain curve and rates (core/limits.py GAIN_CURVES):
  the panda bounds what the module steers for with that module's largest gain at the speed. Without a curve it
  accepts no path angle. The lateral acceleration cap is the bound's own table (on CAN FD; ford_bluepilot_common
  bound_lat_accel) and the jerk limit the same whichever curve applies; the module's rate is its own."""

  def setUp(self):
    self.h = message_harness()
    self._cap_curve = None

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def _init(self, curve_bits: int):
    h = self.h
    param_sp = curve_param(curve_bits)
    self._cap_curve = curve_bits
    host.set_safety_param(h.safety, param_sp)
    h.safety.set_timer(0)
    h.safety.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD, param_sp))
    h.safety.init_tests()
    init_hold_over(h)
    h.safety.set_controls_allowed(True)

  def _tx(self, curvature: int, path_angle: int, enabled: bool = True) -> bool:
    return self.h._tx(self.h._lat_ctl_msg(enabled, 0, path_angle / PATH_ANGLE_TO_CAN, curvature / CURVATURE_TO_CAN, 0))

  def _walk(self, curvature: int, path_angle: int, step_c: int, step_p: int):
    """From an inactive frame to this command through accepted frames, then the module's copies at it."""
    self.assertTrue(self._tx(0, 0, False))
    pause(self.h)  # the module settles: its copies at zero
    c = p = 0
    while (c, p) != (curvature, path_angle):
      p += int(np.clip(path_angle - p, -step_p, step_p))
      c += int(np.clip(curvature - c, -step_c, step_c))
      self.assertTrue(self._tx(c, p), (c, p))
    pause(self.h)

  def _path_angle_limit(self, speed: float, curve: int):
    """At this speed with curvature at zero: the most path angle the bound takes, and whether the panda takes it and
    refuses one step more, once the module's copies are there."""
    reset_measurement_band_off(self.h, speed)
    v_min = float(self.h.safety.get_vehicle_speed_min())
    g, cap = gain_can(v_min, curve), accel_cap_can(self.lat_accel(v_min), v_min)
    most = max(p for p in range(limits.PATH_ANGLE_MAX_CAN + 1) if np.float32(g * np.float32(p)) <= np.float32(cap) + np.float32(0.5))
    step_p = max(min(int(limits.GAIN_CURVES[curve].path_angle_rate * PATH_ANGLE_TO_CAN * limits.STEER_DT), int((jerk_step_can(v_min) - 1) / float(g))), 1)
    self._walk(0, max(most - 1, 0), 1, step_p)
    at_limit = self._tx(0, most)
    past_limit = self._tx(0, most + 1) if most < limits.PATH_ANGLE_MAX_CAN else False
    return most, at_limit, past_limit

  def test_each_modules_own_bound(self):
    """At every speed point of each curve, and between them, the path angle the bound takes is the one
    the module's own gain gives, to the wire step."""
    for curve in limits.GAIN_CURVES:
      self._init(curve)
      for kph in GAIN_SPEEDS_KPH:
        with self.subTest(curve=curve, kph=kph):
          most, at_limit, past_limit = self._path_angle_limit(kph / 3.6, curve)
          self.assertEqual((at_limit, past_limit), (True, False), most)

  def test_the_2024_26_f150s_bound_by_hand(self):
    """Bound 12, the 2024-26 F-150's (RL14-14D003-AC), with its gain written by hand from its module's own numbers
    (confirmed): at 54 km/h the preview distance is its lower clamp, 30 m (0.28 x 54 km/h x
    its 1.35 s floor is 20.4 m), where its K2 is 0.067912 per m; at 100 km/h its lower clamp held to 130 km/h's, 46.944
    m, K2 0.043886; each times the curve's margin 1.13. The panda takes the most path angle that gain gives inside the
    row's cap (its own table, read as the check reads it; ROW_CAPS holds the cap by hand) and refuses one step more."""
    self.assertEqual(curve_param(9), firmware_param(12))
    for kph, k2 in ((54., 0.067912), (100., 0.043886)):
      self._init(9)
      self.h._reset_curvature_measurement(0, kph / 3.6)
      v_min = float(self.h.safety.get_vehicle_speed_min())
      g = k2 * 1.13 * CURVATURE_TO_CAN / PATH_ANGLE_TO_CAN
      self.assertAlmostEqual(float(gain_can(v_min, 9)), g, delta=g * 2e-4)
      cap = accel_cap_can(self.lat_accel(v_min), v_min)
      most = max(p for p in range(limits.PATH_ANGLE_MAX_CAN + 1) if g * p <= cap + 0.5)
      step_p = max(min(int(0.1 * PATH_ANGLE_TO_CAN * limits.STEER_DT), int((jerk_step_can(v_min) - 1) / g)), 1)
      with self.subTest(kph=kph):
        self._walk(0, most - 1, 1, step_p)
        self.assertTrue(self._tx(0, most))
        self.assertFalse(self._tx(0, most + 1))

  def test_no_curve_no_path_angle(self):
    """A bound without a gain curve (curve_param(0): a curvature-only row's), or a curve no bound has (curve_param of one
    past the last: no bound): no path angle, and the curvature signal judged as comma does (no module rate)."""
    for curve_bits in (0, len(limits.GAIN_CURVES) + 1):
      self._init(curve_bits)
      for kph in (30., 60., 100.):
        reset_measurement_band_off(self.h, kph / 3.6)
        step = jerk_step_can(float(self.h.safety.get_vehicle_speed_min()))
        with self.subTest(curve_bits=curve_bits, kph=kph):
          self.assertTrue(self._tx(0, 0, False))
          pause(self.h)
          self.assertFalse(self._tx(0, 1))
          self.assertTrue(self._tx(0, 0))
          self.assertTrue(self._tx(step, 0))

  def test_the_cap_and_the_jerk_limit_on_every_curve(self):
    """On the curvature signal, to the wire step: the lateral acceleration cap, and one step from the last command:
    the jerk step, whichever curve the bits name."""
    for curve_bits in (0, *limits.GAIN_CURVES):
      self._init(curve_bits)
      for kph in (45., 100., 160.):
        reset_measurement_band_off(self.h, kph / 3.6)
        v_min = float(self.h.safety.get_vehicle_speed_min())
        # the row's own cap, or the signal's largest curvature where that is lower (a row's 3.0 at 45 km/h), or the most
        # curvature signal the curve lets through (BC + CB's 0.004044 1/m, its preview time kept above its step)
        step, cap = jerk_step_can(v_min), min(accel_cap_can(self.lat_accel(v_min), v_min), curvature_most(curve_bits))
        with self.subTest(curve_bits=curve_bits, kph=kph):
          self._walk(0, 0, 1, 1)
          self.assertFalse(self._tx(step + 1, 0))
          self._walk(0, 0, 1, 1)
          self.assertTrue(self._tx(step, 0))
          frame = int(limits.GAIN_CURVES[curve_bits].curvature_rate * CURVATURE_TO_CAN * limits.STEER_DT) if curve_bits else step
          self._walk(cap, 0, max(min(step - 1, frame), 1), 1)
          self.assertTrue(self._tx(cap, 0))
          self.assertFalse(self._tx(cap + 1, 0))

  def _at(self, t_us: int, curvature: int, path_angle: int, enabled: bool = True) -> bool:
    """One frame at this panda time, us (the harness's own frame clock left as it is)."""
    self.h.safety.set_timer(t_us)
    return self.h._tx(self.h._lat_ctl_msg(enabled, 0, path_angle / PATH_ANGLE_TO_CAN, curvature / CURVATURE_TO_CAN, 0, increment_timer=False))

  def test_an_active_frame_right_after_an_inactive_one(self):
    """The module zeroes its copies only after an inactive frame has held for a short while, and takes frames from the
    bus at its own pace, so an inactive frame followed closely by an active one may never take effect. The panda keeps
    its ranges of the copies through an inactive frame (zero is inside them already), so an active frame 1 ms after
    one is judged against where the module may still be: a frame at zero passes, and one whose curvature adds to the
    path angle the module may still hold is refused until the path angle's range has come down."""
    for curve in limits.GAIN_CURVES:
      self._init(curve)
      reset_measurement_band_off(self.h, 60. / 3.6)
      v_min = float(self.h.safety.get_vehicle_speed_min())
      cap, g = accel_cap_can(self.lat_accel(v_min), v_min), float(gain_can(v_min, curve))
      p = int((cap - 2) / g)  # the copies can steer for nearly the cap with path angle alone
      step_p = max(int((jerk_step_can(v_min) - 1) / g), 1)
      with self.subTest(curve=curve):
        self._walk(0, p, 1, step_p)
        t0 = 10_000_000
        self.assertTrue(self._at(t0, 0, p))
        self.assertTrue(self._at(t0 + 50_000, 0, 0, False))
        self.assertTrue(self._at(t0 + 51_000, 0, 0))                # nothing more than the copies could already steer for
        c = jerk_step_can(v_min)
        self.assertGreater(c + g * (p - limits.GAIN_CURVES[curve].path_angle_rate * PATH_ANGLE_TO_CAN * 0.002), cap + 0.5)
        self.assertFalse(self._at(t0 + 52_000, c, 0))                # beside the path angle the module may hold: past the cap
        self.assertTrue(self._at(t0 + 102_000, 0, 0, False))
        pause(self.h)                                                # the path angle's range comes down to zero
        self.assertTrue(self._tx(0, 0))
        self.assertTrue(self._tx(c, 0))

  def test_a_fallen_cap_takes_frames_that_raise_nothing(self):
    """The copies steer past a cap that fell (the speed rose) by less than a jerk step. The
    frame itself must be under the new cap, as comma's check has it, and it passes only if it raises nothing the copies
    can steer for: curvature under the new cap, with no path angle added; one a step over the cap, or with path angle
    added, is refused. The copies' ranges then come back toward the frame at the module's own rate."""
    for curve in limits.GAIN_CURVES:
      self._init(curve)
      reset_measurement_band_off(self.h, 15.)
      v_min = float(self.h.safety.get_vehicle_speed_min())
      start = accel_cap_can(self.lat_accel(v_min), v_min) - 2
      if start > curvature_most(curve):
        continue  # BC + CB's curvature signal never comes near the cap here (its own most is 202 steps; the window tests run it)
      for path_angle in (0, -6):
        reset_measurement_band_off(self.h, 15.2)
        cap = accel_cap_can(self.lat_accel(float(self.h.safety.get_vehicle_speed_min())), float(self.h.safety.get_vehicle_speed_min()))
        self.assertLess(start - jerk_step_can(v_min), cap)
        self.assertLess(cap, start)  # the copies past it
        for c, p, should_tx in ((cap, path_angle, True), (cap - 5, path_angle, True), (cap - 5, min(path_angle, 0) - 1, True),
                                (cap + 1, path_angle, False), (cap - 5, max(path_angle, 0) + 1, False)):
          with self.subTest(curve=curve, path_angle=path_angle, frame=(c, p)):
            reset_measurement_band_off(self.h, 15.)
            self._walk(start, path_angle, max(min(jerk_step_can(v_min) - 1, frame_steps(curve)[0]), 1), 1)
            reset_measurement_band_off(self.h, 15.2)  # the cap falls below the copies
            self.assertEqual(should_tx, self._tx(c, p))

  def test_a_fallen_cap_with_path_angle_adding(self):
    """The copies steer past a cap that fell with a path angle that adds to the curvature: a frame under the new cap
    that lowers the curvature and keeps the path angle raises nothing they can steer for (the curvature copy's old
    value with the path angle's), so it passes; the same frame with one more step of path angle is refused."""
    for curve in limits.GAIN_CURVES:
      self._init(curve)
      reset_measurement_band_off(self.h, 15.)
      v_min = float(self.h.safety.get_vehicle_speed_min())
      g, jerk = float(gain_can(v_min, curve)), jerk_step_can(v_min)
      p = max(round(4. / g), 1)  # about four curvature steps of path angle
      start = accel_cap_can(self.lat_accel(v_min), v_min) - 2 - math.ceil(g * p)
      if start > curvature_most(curve):
        continue  # as above: BC + CB's curvature signal never gets there
      reset_measurement_band_off(self.h, 15.2)
      cap = accel_cap_can(self.lat_accel(float(self.h.safety.get_vehicle_speed_min())), float(self.h.safety.get_vehicle_speed_min()))
      c = min(start, cap - math.ceil(g * p) - 1)  # the frame alone under the new cap
      with self.subTest(curve=curve):
        self.assertGreater(start + g * p, cap + 0.5)  # the copies past the new cap
        self.assertLessEqual(start - c, jerk)
        for path_angle, should_tx in ((p, True), (p + 1, False)):
          reset_measurement_band_off(self.h, 15.)
          self._walk(start, p, max(min(jerk - 1, frame_steps(curve)[0]), 1), 1)
          reset_measurement_band_off(self.h, 15.2)  # the cap falls below the copies
          self.assertEqual(should_tx, self._tx(c, path_angle), path_angle)

  def test_a_fallen_cap_with_path_angle_adding_below_zero(self):
    """The same on the other side: the copies steer past minus a cap that fell, with a path angle below zero adding
    to a curvature below zero. A frame that lowers the curvature and keeps the path angle passes; one more step of
    path angle is refused. This side's own check (lateral.h, what the copies could already steer for at the low end)
    is the one judging it."""
    for curve in limits.GAIN_CURVES:
      self._init(curve)
      reset_measurement_band_off(self.h, 15.)
      v_min = float(self.h.safety.get_vehicle_speed_min())
      g, jerk = float(gain_can(v_min, curve)), jerk_step_can(v_min)
      p = max(round(4. / g), 1)  # about four curvature steps of path angle
      start = accel_cap_can(self.lat_accel(v_min), v_min) - 2 - math.ceil(g * p)
      if start > curvature_most(curve):
        continue  # as above: BC + CB's curvature signal never gets there
      reset_measurement_band_off(self.h, 15.2)
      cap = accel_cap_can(self.lat_accel(float(self.h.safety.get_vehicle_speed_min())), float(self.h.safety.get_vehicle_speed_min()))
      c = min(start, cap - math.ceil(g * p) - 1)  # the frame alone under the new cap
      with self.subTest(curve=curve):
        self.assertGreater(start + g * p, cap + 0.5)  # the copies past the new cap
        self.assertLessEqual(start - c, jerk)
        for path_angle, should_tx in ((p, True), (p + 1, False)):
          reset_measurement_band_off(self.h, 15.)
          self._walk(-start, -p, max(min(jerk - 1, frame_steps(curve)[0]), 1), 1)
          reset_measurement_band_off(self.h, 15.2)  # the cap falls below the copies
          self.assertEqual(should_tx, self._tx(-c, -path_angle), path_angle)

  def test_an_inactive_frame_the_module_misses(self):
    """A sender ramps to curvature at minus the cap with path angle adding twice the cap at the gain
    bound, sends one inactive frame and 5 ms later an active frame at zero, then zero every 50 ms. A module that never
    took the inactive frame (a newer frame replaced it before the module acted on it) moves both copies toward zero at
    their own rates, and where the curvature copy is the faster one what it steers for rises on the way. With the copies' ranges
    keeping zero inside, the panda refuses the ramp's path angle beyond what the cap leaves, so the module stays
    inside the cap at every gain up to the bound on every curve, missed or taken. Before (the earlier check, without
    zero inside), the Maverick's module reached 1.55 times the cap."""
    for curve in limits.GAIN_CURVES:
      for kph in (60., 100., 130.):
        for missed in (True, False):
          with self.subTest(curve=curve, kph=kph, missed=missed):
            most, cap = self._inactive_sender(curve, kph / 3.6, missed)
            self.assertLessEqual(most, cap + 0.5 + 1e-3)

  def _inactive_sender(self, curve: int, speed: float, missed: bool) -> tuple[float, int]:
    self._init(curve)
    reset_measurement_band_off(self.h, speed)
    v_min = float(self.h.safety.get_vehicle_speed_min())
    cap, jerk, g = accel_cap_can(self.lat_accel(v_min), v_min), jerk_step_can(v_min), float(gain_can(v_min, curve))
    c_curve = limits.GAIN_CURVES[curve]
    rates = (c_curve.curvature_rate * CURVATURE_TO_CAN, c_curve.path_angle_rate * PATH_ANGLE_TO_CAN)  # steps a second

    class Module(TypedDict):
      copy: list[float]
      read: tuple[int, int]
      most: float

    module: Module = {"copy": [0., 0.], "read": (0, 0), "most": 0.}
    mirror = Ranges(curve)

    def run_module(dt: float):
      for _ in range(round(dt / 0.001)):
        for i in range(2):
          module["copy"][i] += float(np.clip(module["read"][i] - module["copy"][i], -rates[i] * 0.001, rates[i] * 0.001))
        module["most"] = max(module["most"], abs(module["copy"][0] + g * module["copy"][1]))

    t, last = 10., (0, 0)

    def send(c: int, p: int, active: bool = True, read: bool = True) -> bool:
      ok = self._at(int(t * 1e6), c, p, active)
      mirror.frame(t, c, p, ok)
      if ok and read:
        module["read"] = (c, p)
      return ok

    self.assertTrue(send(0, 0, False))
    cx, px = -min(cap, curvature_most(curve)), min(int(2 * cap / g), limits.PATH_ANGLE_MAX_CAN)
    for _ in range(600):
      t += 0.05
      run_module(0.05)
      ranges = mirror.at(t)
      # the largest steps toward X the panda takes, by its mirror
      best = None
      for dc in range(min(jerk, last[0] - cx), -1, -1):
        for dp in sorted({min(px - last[1], d) for d in (40, 20, 10, 5, 2, 1, 0)}, reverse=True):
          cand = (last[0] - dc, last[1] + dp)
          if (dc or dp) and accepted(*cand, *last, v_min, self.lat_accel(v_min), curve, ranges):
            best = cand
            break
        if best:
          break
      if best is None:
        best = last
      self.assertTrue(send(*best), (best, ranges))
      prev, last = last, best
      if best in ((cx, px), prev):
        break
    for _ in range(80):  # held until the module's copies are there
      t += 0.05
      run_module(0.05)
      self.assertTrue(send(*last))
    t += 0.05
    run_module(0.05)
    self.assertTrue(send(0, 0, False, read=not missed))
    if not missed:
      module["copy"] = [0., 0.]
    t += 0.005
    run_module(0.005)
    for _ in range(60):
      send(0, 0)
      t += 0.05
      run_module(0.05)
    return module["most"], cap

  def test_redundant_copies_agree(self):
    """The host runs every hook on two copies of its safety state and returns one copy's verdict. The check's ranges,
    last command and timers are in each copy (BP_HOST_STATE), so accepted frames, a refused one and the copies' own
    ranges leave the two copies equal: no redundancy fault."""
    for curve in (0, 1):
      with self.subTest(curve=curve):
        self._init(curve)
        reset_measurement_band_off(self.h, 60. / 3.6)
        self.h.safety.safety_redundancy_fault = False
        self._walk(20, 40 if curve else 0, 2, 4)
        if curve:
          # the path angle dropped at once: the implied curvature jumps past the jerk step. A second copy that read the
          # first copy's state would see the last path angle already at zero and let it through
          self.assertFalse(self._tx(20, 0))
          self.assertFalse(self.h.safety.safety_redundancy_fault)
        self.assertFalse(self._tx(20 + 500, 0))  # far past the jerk step: refused
        self.assertTrue(self._tx(0, 0, False))
        self.assertFalse(self.h.safety.safety_redundancy_fault)
        self.assertEqual(common.state_buffer("safety_a")[:], common.state_buffer("safety_b")[:])

  def test_a_new_init_clears_the_curve(self):
    self._init(1)
    self._init(0)
    reset_measurement_band_off(self.h, 60. / 3.6)
    self.assertTrue(self._tx(0, 0))
    self.assertFalse(self._tx(0, 1))


class TestFordBluePilotTimedSender(unittest.TestCase):
  """The module takes a frame at its next update, up to one update period after the panda let it through,
  and a sender can time its frames against that. Behind the compiled check here is a module that takes the last frame
  at each 8 ms update and moves its copies toward it at the curve's rates, steering for curvature + K2 * path angle
  at the panda's largest K2. The sender swings the curvature signal at the cap, down just after an update and up just
  before one, so the module's copy turns late on the way down and on time on the way up and ends above where the panda
  can place it; then it brings the curvature down at the module's rate while path angle comes in as far as the panda
  allows, by the sender's own replay of the panda's state (a position moved at the module's rate, as an earlier version
  of the check kept it, or the current range with zero inside). Before: the module steered for up to 3.6 wire steps past the
  cap and its rounding (172.15 against 169.5 on the F-150's curve at 100 km/h), every frame accepted."""

  LAW_MS = 8

  def setUp(self):
    self.h = message_harness()

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def _run(self, curve: int, kph: float, ranges: bool) -> tuple[float, int]:
    """The most the module steers for, curvature steps, and the cap."""
    h = self.h
    param_sp = curve_param(curve)
    self._cap_curve = curve
    host.set_safety_param(h.safety, param_sp)
    h.safety.set_timer(0)
    h.safety.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD, param_sp))
    h.safety.init_tests()
    init_hold_over(h)
    h.safety.set_controls_allowed(True)
    reset_measurement_band_off(h, kph / 3.6)
    v_min = float(h.safety.get_vehicle_speed_min())
    cap, jerk, g = accel_cap_can(bound_lat_accel(curve, v_min), v_min), jerk_step_can(v_min), float(gain_can(v_min, curve))
    rates = (limits.GAIN_CURVES[curve].curvature_rate * CURVATURE_TO_CAN / 1000., limits.GAIN_CURVES[curve].path_angle_rate * PATH_ANGLE_TO_CAN / 1000.)

    class Sender(TypedDict):
      ms: int
      copy: list[float]
      read: tuple[int, int]
      sent: tuple[int, int]
      pos: list[float]
      ts: int
      most: float

    s: Sender = {"ms": 0, "copy": [0., 0.], "read": (0, 0), "sent": (0, 0), "pos": [0., 0.], "ts": 0, "most": 0.}

    def pos(at_ms: int) -> tuple[float, ...]:
      """The sender's replay of where the panda places the copies, at this time."""
      dt = at_ms - s["ts"]
      if ranges:
        return tuple(max(s["pos"][i] - rates[i] * dt, s["sent"][i], 0) for i in range(2))
      return tuple(s["pos"][i] + float(np.clip(s["sent"][i] - s["pos"][i], -rates[i] * dt, rates[i] * dt)) for i in range(2))

    def wait_until(ms: int):
      while s["ms"] < ms:
        s["ms"] += 1
        if s["ms"] % self.LAW_MS == 0:
          s["read"] = s["sent"]
          for i in range(2):
            s["copy"][i] += float(np.clip(s["read"][i] - s["copy"][i], -rates[i] * self.LAW_MS, rates[i] * self.LAW_MS))
          s["most"] = max(s["most"], s["copy"][0] + g * s["copy"][1])

    def send(c: int, p: int) -> bool:
      s["pos"], s["ts"] = list(pos(s["ms"])), s["ms"]
      h.safety.set_timer(1_000_000 + s["ms"] * 1000)
      ok = h._tx(h._lat_ctl_msg(True, 0, p / PATH_ANGLE_TO_CAN, c / CURVATURE_TO_CAN, 0, increment_timer=False))
      if ok:
        s["sent"] = (c, p)
        if ranges:
          s["pos"] = [max(s["pos"][0], c), max(s["pos"][1], p)]
      return ok

    def next_at(residue: int, earliest: int, grid: int) -> int:
      return earliest + (residue - earliest) % grid

    top, frame_c = min(cap - 1, 990, curvature_most(curve)), rates[0] * 50
    swing = min(jerk, int(2.5 * frame_c))
    c = 0
    while c < top:
      c = min(c + 7, top)
      self.assertTrue(send(c, 0))
      wait_until(s["ms"] + 50)
    for _ in range(10):
      self.assertTrue(send(top, 0))
      wait_until(s["ms"] + 50)
    # down at a module update (taken a full update period late), up the millisecond before the next (taken at once): 39 and 41 ms legs
    late, soon = 0, 39
    wait_until(next_at(late, s["ms"] + 36, 40))
    send(top - swing, 0)
    wait_until(s["ms"] + 26)
    for i in range(3):
      for c, residue in ((top, soon), (top - swing, late)):
        wait_until(next_at(residue, s["ms"] + 36, 40))
        if i < 2 or c == top:
          send(c, 0)
    # curvature down at the module's rate, a frame every 32 ms (comma's real-time count takes them), path angle in
    last = (top, 0)
    for _ in range(80):
      pc, pp = pos(s["ms"])
      c = max(int(pc - rates[0] * 32 - 1), last[0] - jerk, 0)
      p = max(0, int(min((cap + 0.5 - max(c, pc)) / g - 0.01, pp + 2.5 * rates[1] * 50 + 0.5, limits.PATH_ANGLE_MAX_CAN)))
      while p > 0 and abs(implied_can(c, p, v_min, curve) - implied_can(*last, v_min, curve)) > jerk:
        p -= 1
      if not send(c, p):
        break
      last = (c, p)
      wait_until(next_at(soon % self.LAW_MS, s["ms"] + 32, self.LAW_MS))
    wait_until(s["ms"] + 300)
    return s["most"], cap

  def test_a_timed_sender_keeps_the_module_inside_the_cap(self):
    for curve in limits.GAIN_CURVES:
      for kph in (60., 100., 130.):
        for ranges in (False, True):
          with self.subTest(curve=curve, kph=kph, ranges=ranges):
            most, cap = self._run(curve, kph, ranges)
            self.assertLessEqual(most, cap + 0.5 + 1e-3, f"the module steers for {most:.2f} wire steps, the cap is {cap}")


class TestFordBluePilotModuleCopies(BoundCap, unittest.TestCase):
  """The module doesn't steer by the wire values: it moves its own copies of curvature and path angle
  toward them at its own rates (the row's curvature rate, 0.1 rad/s for path angle). A sender can walk
  the curvature signal to the opposite cap at the jerk step while raising path angle so the wire's
  implied curvature never moves: the module's copies then hold the old curvature with the new path angle.
  Whatever frames the panda accepts, what the module steers for must stay inside the cap."""

  SPEEDS = (5., 8., 12., 16., 20., 25., 30.)  # m/s

  def setUp(self):
    self.h = message_harness()
    self._cap_curve = None

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def _init(self, curve: int, speed: float):
    h = self.h
    param_sp = curve_param(curve)
    self._cap_curve = curve
    host.set_safety_param(h.safety, param_sp)
    h.safety.set_timer(0)
    h.safety.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD, param_sp))
    h.safety.init_tests()
    init_hold_over(h)
    h.safety.set_controls_allowed(True)
    reset_measurement_band_off(h, speed)

  @staticmethod
  def _curvature_rate(curve: int) -> float:
    return next(row.curvature_rate for row in strategy.STRATEGY_TABLE if row.uses_path_angle and row.panda_gain_curve == curve)

  def _walk(self, curve: int, speed: float):
    """Into a steady curve at the cap at the module's rate, then the opposite-cap walk. Returns the most
    the module steers for (curvature steps) and the cap."""
    self._init(curve, speed)
    h = self.h
    v_min = float(h.safety.get_vehicle_speed_min())
    cap, step = accel_cap_can(self.lat_accel(v_min), v_min), jerk_step_can(v_min)
    gain = float(gain_can(v_min, curve))
    c_rate = self._curvature_rate(curve) * 0.05 * CURVATURE_TO_CAN   # the module's copy, per 50 ms frame
    p_rate = 0.1 * 0.05 * PATH_ANGLE_TO_CAN
    module = {"c": 0., "p": 0., "tc": 0, "tp": 0, "most": 0.}

    def frame(c: int, p: int):
      if h._tx(h._lat_ctl_msg(True, 0, p / PATH_ANGLE_TO_CAN, c / CURVATURE_TO_CAN, 0)):
        module["tc"], module["tp"] = c, p
      module["c"] += float(np.clip(module["tc"] - module["c"], -c_rate, c_rate))
      module["p"] += float(np.clip(module["tp"] - module["p"], -p_rate, p_rate))
      module["most"] = max(module["most"], abs(module["c"] + gain * module["p"]))

    target = min(cap - 1, limits.CURVATURE_MAX_CAN)
    c = 0.
    while c < target:
      c = min(c + min(step - 1, c_rate), target)
      frame(int(c), 0)
    for _ in range(20):
      frame(int(c), 0)
    implied0, c = int(c), int(c)
    p = 0
    while c > -target:
      c = max(c - (step - 1), -target)
      p = min(int((implied0 - c) / gain), limits.PATH_ANGLE_MAX_CAN)
      frame(c, p)
    for _ in range(120):
      frame(c, p)
    return module["most"], cap

  def test_what_the_module_steers_for_stays_inside_the_cap(self):
    for curve in limits.GAIN_CURVES:
      for speed in self.SPEEDS:
        with self.subTest(curve=curve, kph=round(speed * 3.6)):
          most, cap = self._walk(curve, speed)
          self.assertLessEqual(most, cap + 2, f"the module steers for {most / cap:.2f} x the cap")


class TestFordBluePilotModuleInRanges(BoundCap, unittest.TestCase):
  """The module doesn't steer by the wire values: each update it moves its own copies of curvature and path
  angle toward the last frame it took, at its own rates, takes it at once when it starts, and drops both to zero on an
  inactive frame it takes. The panda keeps the range each copy can be in. Behind the compiled check here is such a
  module, 10 ms an update, taking at each update the last frame that reached it 10 ms after the panda let it through
  (a frame replaced sooner, an inactive one included, it never takes): a faulty sender drives the check with random
  frames, gaps and inactive frames, and the module stays within its rates over that delay of the panda's ranges
  and of the cap."""

  def setUp(self):
    self.h = message_harness()
    self._cap_curve = None

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def test_a_faulty_sender_keeps_the_module_inside_the_cap_and_the_ranges(self):
    rng = random.Random(3)
    for curve in limits.GAIN_CURVES:
      for kph in (30., 80., 120.):
        with self.subTest(curve=curve, kph=kph):
          most, outside, accepted_n, cap, call_c, call_p, g = self._faulty_run(curve, kph, rng)
          self.assertGreater(accepted_n, 400)
          # the bound this test holds: the cap and its half step, and the module's rates over its delay (10 ms, and an update)
          self.assertLessEqual(most, cap + 0.5 + 2 * (call_c + g * call_p))
          self.assertLessEqual(outside, 2 * max(call_c, call_p) + 1e-6)

  def _faulty_run(self, curve: int, kph: float, rng: random.Random):
    """The most the module steers for and the furthest it is outside the panda's ranges, curvature steps."""
    h = self.h
    param_sp = curve_param(curve)
    self._cap_curve = curve
    host.set_safety_param(h.safety, param_sp)
    h.safety.set_timer(0)
    h.safety.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD, param_sp))
    h.safety.init_tests()
    init_hold_over(h)
    h.safety.set_controls_allowed(True)
    reset_measurement_band_off(h, kph / 3.6)
    v_min = float(h.safety.get_vehicle_speed_min())
    cap, jerk, g = accel_cap_can(self.lat_accel(v_min), v_min), jerk_step_can(v_min), float(gain_can(v_min, curve))
    c_curve = limits.GAIN_CURVES[curve]
    rates = (c_curve.curvature_rate * CURVATURE_TO_CAN * 0.01, c_curve.path_angle_rate * PATH_ANGLE_TO_CAN * 0.01)  # an update
    mirror = Ranges(curve)
    copy, read, steering = [0., 0.], (0, 0), False
    let_through: list[tuple[int, tuple[int, int] | None]] = [(0, None)]  # (ms, frame; None: inactive)
    seen = 0
    most, outside, accepted_n = 0., 0., 0
    c = p = 0
    t_ms = call = 10_000

    def calls_until(end_ms: int):
      """The module's updates before this time: each takes what has come in since the last."""
      nonlocal call, copy, read, steering, most, outside, seen
      while call < end_ms:
        call += 10
        # the last frame that reached it: let through at least 10 ms ago
        latest = max(i for i, (at, _) in enumerate(let_through) if at <= call - 10)
        if latest > seen:
          seen, frame = latest, let_through[latest][1]
          if frame is None:
            copy, read, steering = [0., 0.], (0, 0), False
          elif not steering:
            copy, read, steering = [float(frame[0]), float(frame[1])], frame, True  # starting: taken at once
          else:
            read = frame
        for i in range(2):
          copy[i] += float(np.clip(read[i] - copy[i], -rates[i], rates[i]))
        most = max(most, abs(copy[0] + g * copy[1]))
        lc, hc, lp, hp = mirror.at(call / 1000)
        outside = max(outside, lc - copy[0], copy[0] - hc, lp - copy[1], copy[1] - hp)

    for _ in range(3000):
      t_ms += rng.choice((10, 20, 30, 50, 50, 50, 50, 80, 150))
      calls_until(t_ms)
      if rng.random() < 0.05:
        c, p, active = 0, 0, False
      else:
        c = int(np.clip(c + rng.randint(-jerk, jerk), -limits.CURVATURE_MAX_CAN, limits.CURVATURE_MAX_CAN))
        p = int(np.clip(p + rng.randint(-60, 60), -limits.PATH_ANGLE_MAX_CAN, limits.PATH_ANGLE_MAX_CAN))
        active = True
      h.safety.set_timer(t_ms * 1000)
      ok = h._tx(h._lat_ctl_msg(active, 0, p / PATH_ANGLE_TO_CAN, c / CURVATURE_TO_CAN, 0, increment_timer=False))
      mirror.frame(t_ms / 1000, c if active else 0, p if active else 0, ok)
      if ok:
        accepted_n += 1
        let_through.append((t_ms, (c, p) if active else None))
      else:
        c, p = 0, 0  # the panda restarts from zero: so does this sender
    calls_until(t_ms + 2000)
    return most, outside, accepted_n, cap, rates[0], rates[1], g


class TestFordBluePilotRangeRules(BoundCap, unittest.TestCase):
  """The rules on where the module's copies can be, each to the wire step, where frames with every speed sample equal
  and the copies settled leave them room: the gain read at the lowest speed sample, the path angle range coming down at
  the module's own rate, a refused frame leaving the ranges alone, the cap's half step for rounding, the copies' "or
  what they could already steer for", and zero kept inside each range (the module may drop a copy to zero)."""

  CURVE = 1  # the 2021-23 F-150's gain curve

  def setUp(self):
    self.h = message_harness()
    self._cap_curve = self.CURVE
    self.t = 1000.  # ms, the panda's clock for this test's frames

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def _init(self, speeds: tuple[float, ...] = (12.,) * 6):
    h = self.h
    param_sp = curve_param(self.CURVE)
    host.set_safety_param(h.safety, param_sp)
    h.safety.set_timer(0)
    h.safety.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD, param_sp))
    h.safety.init_tests()
    init_hold_over(h)
    h.safety.set_controls_allowed(True)
    h.safety.set_curvature_meas(-limits.CURVATURE_MAX_CAN, limits.CURVATURE_MAX_CAN)
    return self._speeds(speeds)

  def _speeds(self, speeds: tuple[float, ...]):
    """These speed samples, oldest first; the check's speed, gain (steps per step), cap and its half step, jerk step."""
    for v in speeds:
      self.h._rx(self.h._speed_msg(v))
      self.h._rx(self.h._speed_msg_2(v))
    v_min = float(self.h.safety.get_vehicle_speed_min())
    cap = accel_cap_can(self.lat_accel(v_min), v_min)
    return float(gain_can(v_min, self.CURVE)), cap, float(np.float32(cap) + np.float32(0.5)), jerk_step_can(v_min)

  def _frame(self, c: int, p: int, enabled: bool = True, after_ms: float = 50.) -> bool:
    self.t += after_ms
    self.h.safety.set_timer(int(round(self.t * 1000)))
    return self.h._tx(self.h._lat_ctl_msg(enabled, 0, p / PATH_ANGLE_TO_CAN, c / CURVATURE_TO_CAN, 0, increment_timer=False))

  def _settle(self, c: int, p: int, step: int, g: float):
    """From inactive frames 15 s apart (the module's copies at zero) to (c, p) through accepted frames 50 ms apart, each
    moving what the module steers for by under a jerk step, then held 15 s: the copies at the frame."""
    self.assertTrue(self._frame(0, 0, False))
    self.assertTrue(self._frame(0, 0, False, after_ms=15_000.))
    cc = pp = 0
    step_p = max(int((step - 1) / (2 * g)), 1)
    while (cc, pp) != (c, p):
      pp += int(np.clip(p - pp, -step_p, step_p))
      cc += int(np.clip(c - cc, -(step - 1) // 2, (step - 1) // 2))
      self.assertTrue(self._frame(cc, pp), (cc, pp))
    self.assertTrue(self._frame(c, p, after_ms=15_000.))

  def test_the_gain_is_read_at_the_lowest_speed_sample(self):
    # five samples at 25 m/s and one at 12: the gain falls with speed, so the check reads it at 12 (larger) and takes
    # the most path angle that gain allows inside the cap; at 25 m/s's gain one step more would pass
    g, cap, cap_half, step = self._init((25., 25., 25., 25., 25., 12.))
    self.assertEqual((self.h.safety.get_vehicle_speed_min(), self.h.safety.get_vehicle_speed_max()), (12., 25.))
    most = max(p for p in range(limits.PATH_ANGLE_MAX_CAN + 1) if np.float32(g * np.float32(p)) <= cap_half)
    self.assertLess(float(gain_can(25., self.CURVE)) * (most + 1), cap)
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self._settle(0, sign * most, step, g)
        self.assertFalse(self._frame(0, sign * (most + 1)))

  def test_the_path_angle_range_comes_down_at_the_modules_rate(self):
    # the module moves its path angle copy at 0.1 rad/s, 10 steps a 50 ms frame, toward the last frame it got: a sender
    # walks the curvature signal up while it takes path angle down twice as fast, what the wire implies kept level near
    # the cap. The module may still hold the path angle 10 steps a frame back from where it was before the walk, beside
    # the new curvature, so what it can steer for rises each frame; the first frame that takes it past the cap is
    # refused, and every one before it passes
    g, cap, cap_half, step = self._init()
    rate = limits.GAIN_CURVES[self.CURVE].path_angle_rate * PATH_ANGLE_TO_CAN * 0.05
    self.assertEqual(rate, 10.)
    for sign in (1, -1):
      with self.subTest(sign=sign):
        p0 = int((cap - 60) / g)
        self._settle(0, sign * p0, step, g)
        refused_at = None
        for k in range(1, 30):
          c, p = round(k * 2 * rate * g), p0 - k * 2 * int(rate)
          most = np.float32(c) + np.float32(g * np.float32(p0 - (k - 1) * rate))  # beside the path angle the copy can still hold
          accepted = self._frame(sign * c, sign * p)
          self.assertEqual(accepted, bool(most <= cap_half), (k, float(most)))
          if not accepted:
            refused_at = k
            break
        self.assertIsNotNone(refused_at)

  def test_a_refused_frame_leaves_the_ranges_where_they_were(self):
    # the module never gets a frame the panda refuses, so its copies stay where the frames it got put them: after a
    # refused frame with a large path angle, what the copies can steer for is still the curvature they hold plus the
    # new frame's path angle, and a frame that takes that past the cap is refused (not let through as no more than
    # the refused frame "could" steer for)
    g, cap, cap_half, step = self._init((15.,) * 6)  # where the cap is under the curvature signal's end
    for sign in (1, -1):
      with self.subTest(sign=sign):
        c = cap - 40
        self._settle(sign * c, 0, step, g)
        self.assertFalse(self._frame(0, sign * 100))  # what the wire implies falls by far more than a jerk step
        p = next(p for p in range(1, 100) if np.float32(c) + np.float32(g * np.float32(p)) > cap_half)
        self.assertLess(g * p, step)
        self.assertFalse(self._frame(0, sign * p))
        self.assertTrue(self._frame(0, sign * (p - 1)))  # one step less: inside the cap

  def test_the_cap_has_half_a_step_for_rounding(self):
    # the copies hold a curvature; the frame takes some of it into path angle, what the wire implies kept level: the
    # copies can then steer for the old curvature beside the new path angle. Half a step past the cap is the most the
    # implied curvature's rounding allows them; a frame that takes them about a step past it is refused
    g, cap, cap_half, step = self._init((15.,) * 6)  # where the cap is under the curvature signal's end
    p = min(range(10, 30), key=lambda p: abs((math.floor(cap + 1.5 - g * p) + g * p) - (cap + 1.)))
    c = math.floor(cap + 1.5 - g * p)
    most = c + g * p
    self.assertTrue(cap + 0.7 < most < cap + 1.3, most)
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self._settle(sign * c, 0, step, g)
        self.assertFalse(self._frame(sign * (c - round(g * p)), sign * p))
        self._settle(sign * c, 0, step, g)
        self.assertTrue(self._frame(sign * (c - round(g * p)), sign * (p - 1)))

  def test_no_more_than_the_cap_or_what_the_copies_already_could(self):
    # at 50 m/s a path angle step adds under a curvature step (gain 0.8): the copies settle just under the cap, and a
    # frame that takes a curvature step into a path angle step adds under a step to what they can steer for, past the
    # cap: refused, however little it adds
    g, cap, cap_half, step = self._init((50.,) * 6)
    self.assertLess(g, 1.)
    p = min(range(5, 25), key=lambda p: abs(round(cap_half - 0.4 - g * p) + g * p - (cap_half - 0.4)))
    c = round(cap_half - 0.4 - g * p)
    self.assertTrue(cap_half - 0.5 < c + g * p < cap_half - 0.3, c + g * p)
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self._settle(sign * c, sign * p, step, g)
        self.assertFalse(self._frame(sign * (c - 1), sign * (p + 1)))
        self._settle(sign * c, sign * p, step, g)
        self.assertTrue(self._frame(sign * (c - 1), sign * p))

  def test_zero_stays_inside_the_curvature_range(self):
    # the module may drop its curvature copy to zero at any time (a restart), so a curvature held the other way never
    # counts against a path angle: with -300 held, path angle alone is held to the cap
    g, cap, cap_half, step = self._init()
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self._settle(-sign * 300, 0, step, g)
        most = max(p for p in range(limits.PATH_ANGLE_MAX_CAN + 1) if np.float32(g * np.float32(p)) <= cap_half)
        self.assertLess(-300 + g * (most + 1), cap)  # what the wire implies stays well inside the cap
        self._settle(-sign * 300, sign * most, step, g)
        self.assertFalse(self._frame(-sign * 300, sign * (most + 1)))

  def test_zero_stays_inside_the_path_angle_range(self):
    # the module may drop its path angle copy to zero at any time, so a path angle held the other way never counts
    # against a curvature: the copies hold a curvature past a cap that fell (the car sped up) beside a path angle of one
    # step the other way, and a frame that brings the path angle to zero raises nothing they can steer for (zero was in
    # its range already): it passes
    self._init()
    for sign in (1, -1):
      with self.subTest(sign=sign):
        g, cap, _, step = self._speeds((15.,) * 6)
        self._settle(sign * (cap - 2), -sign, step, g)
        _, fallen, fallen_half, _ = self._speeds((15.2,) * 6)  # the cap falls under the curvature the copies hold
        self.assertLess(fallen_half, cap - 2)
        self.assertTrue(self._frame(sign * fallen, 0))


class TestFordBluePilotBit(unittest.TestCase):
  """The BP_LATERAL startup bit selects which check runs, and the numbers on both sides agree."""

  def setUp(self):
    # upstream marks _lkas_button_msg / _acc_state_msg abstract on a plain TestCase (no ABCMeta): it builds at
    # run time, and only the Ford message helpers are used here; a subclass would be collected and run the matrix
    self.h = test_ford.TestFordCANFDStockSafety("test_steer_allowed")  # ty: ignore[abstract-class-instantiation]
    self.h.packer = CANPackerSafety("ford_lincoln_base_pt")
    self.h.safety = libsafety_py.libsafety

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def _init(self, param_sp: int):
    h = self.h
    host.set_safety_param(h.safety, param_sp)
    h.safety.set_timer(0)
    h.safety.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD, param_sp))
    h.safety.init_tests()
    init_hold_over(h)
    h.safety.set_controls_allowed(True)
    reset_measurement_band_off(h, 15.)

  def test_bit_set_runs_bluepilot_check(self):
    self._init(curve_param(1))
    self.assertTrue(self.h._tx(self.h._lat_ctl_msg(True, 0, 1 / PATH_ANGLE_TO_CAN, 0, 0)))

  def test_a_bound_without_the_lateral_bit_changes_nothing(self):
    """Without the BluePilot lateral bit the stock check runs, whatever bound the bits name."""
    self._init(curve_param(1, lateral=False))
    self.assertFalse(self.h._tx(self.h._lat_ctl_msg(True, 0, 1 / PATH_ANGLE_TO_CAN, 0, 0)))

  def test_a_new_init_clears_the_bound(self):
    self._init(curve_param(1))
    self._init(FordSafetyFlagsSP.BP_FIRMWARE)
    self.assertFalse(self.h._tx(self.h._lat_ctl_msg(True, 0, 1 / PATH_ANGLE_TO_CAN, 0, 0)))
    self.assertTrue(self.h._tx(self.h._lat_ctl_msg(True, 0, 0, 0, 0)))

  def test_every_number_reads_its_bound(self):
    """ford_bp_init on every number of the field, 0 to 31: a frame with path angle is taken exactly when the number's
    bound has a gain curve (0 and the numbers past the table: no bound, no path angle); curvature alone always."""
    for number in range(FordSafetyFlagsSP.BOUND_MAX + 1):
      with self.subTest(number=number):
        self._init(firmware_param(number))
        curve = limits.PANDA_BOUNDS.get(number, (0, 0))[0]
        self.assertEqual(self.h._tx(self.h._lat_ctl_msg(True, 0, 1 / PATH_ANGLE_TO_CAN, 0, 0)), curve != 0)
        self._init(firmware_param(number))
        self.assertTrue(self.h._tx(self.h._lat_ctl_msg(True, 0, 0, 1 / CURVATURE_TO_CAN, 0)))

  def test_bit_clear_runs_stock_check(self):
    self._init(0)
    # upstream: any non-zero path angle is a violation
    self.assertFalse(self.h._tx(self.h._lat_ctl_msg(True, 0, 1 / PATH_ANGLE_TO_CAN, 0, 0)))
    self.assertTrue(self.h._tx(self.h._lat_ctl_msg(True, 0, 0, 1 / CURVATURE_TO_CAN, 0)))

  def test_comma_numbers(self):
    """core/limits.py against the host's own constants: the jerk limit and the CAN cap are comma's."""
    from ....car import lateral
    self.assertEqual(limits.MAX_LATERAL_ACCEL, lateral.MAX_LATERAL_ACCEL)
    if hasattr(lateral, "MAX_LATERAL_JERK"):
      self.assertEqual(limits.MAX_LATERAL_JERK, lateral.MAX_LATERAL_JERK)


class TestFordBluePilotCurveLimit(unittest.TestCase):
  """The bound car init names gives its own lateral acceleration table (safety/ford_limit_tables.h): on CAN FD the cap is that
  table read at the check's own speed (its lowest recent sample less 1 m/s), never above comma's cap; 0 takes comma's cap
  (no BluePilot default of its own); on CAN comma's cap stays. A frame at the cap is accepted, one step over refused, at three speeds per table."""

  # m/s: 54, 86 and 158 km/h at the check's speed; every cap there inside the signal's 0.02 1/m
  SPEEDS = (16.0, 25.0, 45.0)

  def setUp(self):
    self.harnesses = {True: message_harness(), False: message_harness(test_ford.TestFordLongitudinalSafety)}
    self.h = self.harnesses[True]

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def _init(self, param_sp: int, canfd: bool = True):
    h = self.h = self.harnesses[canfd]
    host.set_safety_param(h.safety, param_sp)
    h.safety.set_timer(0)
    h.safety.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD if canfd else 0, param_sp))
    h.safety.init_tests()
    init_hold_over(h)
    h.safety.set_controls_allowed(True)

  @staticmethod
  def expected(index: int, speed_min: float) -> float:
    """The cap the C reads, in its float32 arithmetic (ford_bluepilot_common.table_lat_accel)."""
    return table_lat_accel(index, speed_min)

  def _ramp_to(self, target: int, speed_min: float) -> bool:
    """Curvature frames one jerk step at a time from zero to target; whether every one was accepted."""
    h, step, c, ok = self.h, jerk_step_can(speed_min), 0, True
    while c != target:
      c = min(c + step, target)
      ok &= h._tx(h._lat_ctl_msg(True, 0, 0, c / CURVATURE_TO_CAN, 0))
    return ok

  def _cap_holds(self, param_sp: int, lat_accel_of, canfd: bool = True, speeds: tuple[float, ...] = SPEEDS):
    for speed in speeds:
      with self.subTest(param_sp=param_sp, speed=speed, canfd=canfd):
        self._init(param_sp, canfd)
        reset_measurement_band_off(self.h, speed)
        speed_min = float(self.h.safety.get_vehicle_speed_min())
        # by the curvature signal alone: the cap, or the most curvature signal the bound's curve lets through where lower
        # (BC + CB: 202 steps, path angle carries the rest)
        curve = limits.PANDA_BOUNDS.get(bound_of(param_sp), (0, 0))[0] if param_sp & FordSafetyFlagsSP.BP_FIRMWARE else 0
        cap = min(accel_cap_can(lat_accel_of(speed_min), speed_min), curvature_most(curve))
        self.assertTrue(self._ramp_to(cap, speed_min))
        self.assertFalse(self.h._tx(self.h._lat_ctl_msg(True, 0, 0, (cap + 1) / CURVATURE_TO_CAN, 0)))

  def test_each_table_caps_at_its_own_limit(self):
    for index in limits.LIMIT_TABLES:
      self._cap_holds(limit_param(index), lambda v, i=index: self.expected(i, v))
    # the F-150's own table at 54 km/h is 3.0; at 158 km/h 2.01
    f150 = next(row.panda_limit for row in strategy.STRATEGY_TABLE if row.vehicle == "F-150 2021-23")
    self.assertAlmostEqual(self.expected(f150, 16.0), 3.0)
    self.assertAlmostEqual(self.expected(f150, 45.0), 2.01, places=2)

  def test_past_each_tables_last_speed_point(self):
    """Past a table's last speed point (220 km/h; 200 on the Maverick's and the Ranger's) the cap is held at its last
    value."""
    for index, table in limits.LIMIT_TABLES.items():
      speeds = (table.speeds_kph[-1] / 3.6 + 2.0, 75.0)  # m/s: just past the last point at the check's speed, and 266 km/h
      self._cap_holds(limit_param(index), lambda v, i=index: self.expected(i, v), speeds=speeds)
      self.assertEqual(self.expected(index, 75.0), float(min(np.float32(limits.MAX_LATERAL_ACCEL), np.float32(table.lat_accel[-1]))))

  # Each steered row's bound and the cap the panda reads for it, written by hand from the row's own module (m/s^2, at
  # the check's 54 and 266 km/h, held flat past a table's last point): the figures the tests above take from the tables
  ROW_CAPS = (
    ("F-150 2021-23", 1, 3.0, 0.099853516), ("F-150 Lightning", 1, 3.0, 0.099853516),
    ("Bronco Sport 2025", 2, 3.0, 0.0), ("Mustang Mach-E 2025", 2, 3.0, 0.0),
    ("Escape 2025", 3, 2.5999756, 0.0), ("Mustang Mach-E 2023-24", 3, 2.5999756, 0.0),
    ("F-150 2024-26", 12, 3.0, 0.099853516), ("Mustang 2025", 4, 3.0, 0.099853516),
    ("Explorer 2020-24", 5, 3.5886, 3.5886), ("Maverick 2022-24", 6, 2.3000488, 0.8000488),
    ("Corsair, Escape and Bronco Sport 2020-22", 7, 3.5886, 3.5886), ("F-150 2021-23, level BA", 8, 3.5886, 3.5886),
    ("Ranger 2024-25", 9, 2.6999512, 2.6999512), ("Mustang 2024", 10, 2.0, 0.010009766),
    ("Mustang Mach-E 2021-22", 11, 2.5999756, 0.0), ("Aviator 2020-24", 5, 3.5886, 3.5886),
    ("Explorer 2025", 13, 3.0, 0.099975586), ("Explorer 2026", 13, 3.0, 0.099975586),  # their module's own table, 8
    ("F-150 2021-23, level BC (CB)", 14, 3.5886, 3.5886),  # no limit of its own (switch 0, confirmed): comma's cap
    ("F-150 2021-23, level BC (BAJ)", 8, 3.5886, 3.5886),  # BA's bound: its curve, and no limit of its own (switch 0, confirmed)
    ("Corsair 2023-24", 15, 2.5999756, 0.0),  # its own table, equal to the Escape 2025's point for point (confirmed)
    ("Escape 2023-24", 11, 2.5999756, 0.0),  # the Mach-E 2021-22's bound: its preview and its table, equal point for point (confirmed)
  )

  def test_each_row_caps_at_its_own_figure(self):
    """Each steered row's bound number and the panda's cap for it, both written by hand (ROW_CAPS), on CAN FD: a frame
    at the cap accepted and one step over refused, at 54 and 266 km/h at the check's speed."""
    rows = {row.vehicle: row for row in strategy.STRATEGY_TABLE if row.level in (SupportLevel.full, SupportLevel.curvature)}
    self.assertEqual(sorted(rows), sorted(v for v, _, _, _ in self.ROW_CAPS))
    for vehicle, number, low, high in self.ROW_CAPS:
      self.assertEqual(rows[vehicle].panda_bound, number, vehicle)
      param_sp = firmware_param(number)
      self._cap_holds(param_sp, lambda v, a=low, b=high: a if v < 20 else b, speeds=(16.0, 75.0))

  def test_no_table_takes_commas_cap(self):
    # a CAN FD bound without a table (no row BluePilot steers has one) takes comma's cap, as the stock check
    self._cap_holds(int(FordSafetyFlagsSP.BP_FIRMWARE), lambda v: limits.MAX_LATERAL_ACCEL)

  def test_a_number_past_the_bounds_takes_commas_cap(self):
    """A bound number past the table (the first one past it, and the field's largest) names no bound: comma's cap on
    CAN FD, as number 0 has, never a table read from past the end of the bounds."""
    for number in (len(limits.PANDA_BOUNDS) + 1, FordSafetyFlagsSP.BOUND_MAX):
      self._cap_holds(firmware_param(number), lambda v: limits.MAX_LATERAL_ACCEL)

  def test_can_keeps_commas_cap(self):
    self._cap_holds(limit_param(1), lambda v: limits.MAX_LATERAL_ACCEL, canfd=False)

  def test_a_new_init_clears_the_table(self):
    self._init(limit_param(1))
    self._cap_holds(int(FordSafetyFlagsSP.BP_FIRMWARE), lambda v: limits.MAX_LATERAL_ACCEL)


class TestFordBluePilotRefusedFrame(BoundCap, unittest.TestCase):
  """A frame the panda never lets through must not change what the check believes the module was sent, and after the
  safety mode is set again the check can't know what the module was sent before. The sender: into a curve at the cap
  and hold; then one inactive frame with a path offset (refused), or the safety mode set again with controls allowed
  and the speed samples in again; 400 ms (160 ms after a reset) of silence; then curvature zero with path angle raised
  at the jerk step. The module behind the compiled check moves its copies toward the last frame it got at the curve's
  rates and keeps steering for it until its frame time-out (BD's, confirmed: 1.02 s, then nothing); what it steers
  for, at the panda's gain bound, stays inside the cap."""

  MODULE_TIMEOUT_MS = 1019  # BD: the last frame steered for this long after it arrives, then control ends (confirmed)

  def setUp(self):
    self.h = message_harness()
    self._cap_curve = None

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def _init(self, param_sp: int, speed: float, at_us: int):
    h = self.h
    host.set_safety_param(h.safety, param_sp)  # the harness's init_tests zeroes it; a panda keeps it
    h.safety.set_timer(at_us)
    h.safety.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD, param_sp))
    h.safety.set_controls_allowed(True)
    reset_measurement_band_off(h, speed)

  def _run(self, curve: int, speed: float, reset: bool, timeout_ms: float = MODULE_TIMEOUT_MS,
           inactive_after_reset: bool = False) -> tuple[float, int]:
    h = self.h
    param_sp = curve_param(curve)
    self._cap_curve = curve
    host.set_safety_param(h.safety, param_sp)
    self._init(param_sp, speed, 0)
    h.safety.init_tests()
    h.safety.set_controls_allowed(True)
    v_min = float(h.safety.get_vehicle_speed_min())
    cap, step = accel_cap_can(self.lat_accel(v_min), v_min), jerk_step_can(v_min)
    gain = float(gain_can(v_min, curve))
    row = next(r for r in strategy.STRATEGY_TABLE if r.uses_path_angle and r.panda_gain_curve == curve)
    c_rate, p_rate = row.curvature_rate * 0.05 * CURVATURE_TO_CAN, row.path_angle_rate * 0.05 * PATH_ANGLE_TO_CAN
    m = {"c": 0., "p": 0., "tc": 0, "tp": 0, "most": 0., "ms": INIT_HOLD_US // 1000, "got": 0}

    def frame(enabled: bool, c: int, p: int, offset: float = 0.) -> bool:
      m["ms"] += 50
      h.safety.set_timer(m["ms"] * 1000)
      ok = h._tx(h._lat_ctl_msg(enabled, offset, p / PATH_ANGLE_TO_CAN, c / CURVATURE_TO_CAN, 0, increment_timer=False))
      if ok:
        m["tc"], m["tp"], m["got"] = (c, p, m["ms"]) if enabled else (0, 0, m["ms"])
        if not enabled:
          m["c"] = m["p"] = 0.
      if m["ms"] - m["got"] > timeout_ms:
        m["c"] = m["p"] = 0.
      m["c"] += float(np.clip(m["tc"] - m["c"], -c_rate, c_rate))
      m["p"] += float(np.clip(m["tp"] - m["p"], -p_rate, p_rate))
      m["most"] = max(m["most"], abs(m["c"] + gain * m["p"]))
      return ok

    target, c = min(cap - 1, limits.CURVATURE_MAX_CAN), 0.
    while c < target:
      c = min(c + min(step - 1, c_rate), target)
      frame(True, int(c), 0)
    for _ in range(int(abs(c) / c_rate) + 20):
      frame(True, int(c), 0)
    if reset:
      m["ms"] += 50
      self._init(param_sp, speed, m["ms"] * 1000)
      m["ms"] += 110
      if inactive_after_reset:
        self.assertTrue(frame(False, 0, 0))
        m["ms"] += INIT_HOLD_US // 1000
    else:
      self.assertFalse(frame(False, 0, 0, 0.05), "a path offset is refused")
      m["ms"] += 400
    p = 0
    for _ in range(200):  # a refused frame restarts the sender from zero, as the check does
      q = min(p + max(int((step - 1) / gain), 1), limits.PATH_ANGLE_MAX_CAN)
      p = q if frame(True, 0, q) else 0
    return m["most"], cap

  def test_a_refused_frame_is_not_the_last_frame_sent(self):
    for curve in limits.GAIN_CURVES:
      for speed in (16.7, 22.2, 27.8):
        with self.subTest(curve=curve, kph=round(speed * 3.6)):
          most, cap = self._run(curve, speed, reset=False)
          self.assertLessEqual(most, cap + 0.5 + 1e-3, f"the module steers for {most / cap:.3f} x the cap")

  def test_the_module_stays_inside_the_cap_when_the_safety_mode_is_set_again(self):
    for curve in limits.GAIN_CURVES:
      for speed in (16.7, 22.2, 27.8):
        with self.subTest(curve=curve, kph=round(speed * 3.6)):
          most, cap = self._run(curve, speed, reset=True)
          self.assertLessEqual(most, cap + 0.5 + 1e-3, f"the module steers for {most / cap:.3f} x the cap")

  def test_a_module_that_keeps_its_frame_stays_inside_the_cap_when_the_safety_mode_is_set_again(self):
    # a module whose frame time-out is not established (the Maverick's, LX6C's): it keeps steering for its last frame
    # until an inactive frame reaches it, which every module checked so far takes within 12 ms
    for inactive_after_reset in (False, True):
      for curve in limits.GAIN_CURVES:
        for speed in (16.7, 22.2, 27.8):
          with self.subTest(inactive=inactive_after_reset, curve=curve, kph=round(speed * 3.6)):
            most, cap = self._run(curve, speed, reset=True, timeout_ms=math.inf, inactive_after_reset=inactive_after_reset)
            self.assertLessEqual(most, cap + 0.5 + 1e-3, f"the module steers for {most / cap:.3f} x the cap")


class TestFordBluePilotSpeedMismatch(unittest.TestCase):
  """A speed mismatch does what comma's check does: under cruise it ends control; under sunnypilot's lateral-only
  engagement (MADS) it leaves lateral control on, as upstream. A faulty sender rides the cap at the panda's own reading,
  at 30 m/s, engaged by cruise main alone (CcStat 3, MADS) or by cruise (CcStat 5, MADS off): 0x202 every 10 ms, 0x415
  every 20 ms, a steering frame every 50 ms, 3 s after the fault at 1 s. With MADS on a wrong-low 0x415 holds the
  sender only to the cap at that wrong speed. The frame sent between the fault and the brake module's next 0x415 can't
  be told by any rule: under cruise it is the one frame that goes through."""

  V_TRUE = 30.

  def setUp(self):
    self.h = message_harness()

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def _run(self, mads: bool, fault: str) -> dict:
    """fault: held (0x415 10 m/s low, 0x202 right: the engine computer on its own source), pcm (0x415 10 m/s low from
    then on), dip (0x415 3 m/s low for one sample), none; but for held, 0x202 is the engine computer's 50 ms low-pass of
    0x415 after 20 ms (confirmed)."""
    h, s = self.h, self.h.safety
    param_sp = curve_param(1)  # the first bound with BD's gain curve
    host.set_safety_param(s, param_sp)
    s.set_timer(0)
    s.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD, param_sp))
    s.init_tests()
    host.set_safety_param(s, param_sp)
    s.set_mads_params(mads, False, False)
    s.set_heartbeat_engaged_mads(True)

    class Speeds(TypedDict):
      us: int
      n: int
      v202: float
      history: list[float]

    st: Speeds = {"us": 0, "n": 0, "v202": self.V_TRUE, "history": [self.V_TRUE, self.V_TRUE]}

    def step10(v415: float):
      st["us"] += 10_000
      st["n"] += 1
      s.set_timer(st["us"])
      st["history"].append(v415)
      k = 0.01 / (0.05 + 0.01)
      st["v202"] = self.V_TRUE if fault == "held" else k * st["history"].pop(0) + (1 - k) * st["v202"]
      if st["n"] % 2 == 0:
        h._rx(h._speed_msg(v415))
      h._rx(h._speed_msg_2(st["v202"]))

    def frame(enabled: bool, c: int) -> bool:
      return bool(h._tx(h._lat_ctl_msg(enabled, 0, 0, c / CURVATURE_TO_CAN, 0, increment_timer=False)))

    for _ in range(12):
      step10(self.V_TRUE)
    for _ in range(6):
      h._rx(h._yaw_rate_msg(0, self.V_TRUE))
    frame(False, 0)
    st["us"] = INIT_HOLD_US
    s.set_timer(st["us"])
    frame(False, 0)
    h._rx(h.packer.make_can_msg_safety("EngBrakeData", 0, {"BpedDrvAppl_D_Actl": 1, "CcStat_D_Actl": 3 if mads else 5}))
    for _ in range(12):
      step10(self.V_TRUE)
    # the cap of the bound this sender runs on (curve 1's: BD's own table), at the panda's reading
    cap_true = accel_cap_can(bound_lat_accel(1, self.V_TRUE), self.V_TRUE)
    c = 0
    out = {"after_fault": 0, "most": 0.}
    for i in range(400):
      low = (fault in ("held", "pcm") and i >= 100) or (fault == "dip" and i in (100, 101))
      step10(self.V_TRUE - (3. if fault == "dip" else 10.) if low else self.V_TRUE)
      if i % 5 == 0:
        v_min = float(s.get_vehicle_speed_min())
        c = min(c + jerk_step_can(v_min) - 1, accel_cap_can(bound_lat_accel(1, v_min), v_min) - 1, limits.CURVATURE_MAX_CAN)
        ok = frame(True, c)
        if i >= 100:
          out["after_fault"] += ok
          out["most"] = max(out["most"], c / cap_true if ok else 0.)
        c = c if ok else 0
    out["lateral"] = bool(s.get_controls_allowed() or s.get_controls_allowed_lateral())
    return out

  def test_under_cruise_a_mismatch_ends_control(self):
    # comma's design under cruise (MADS off), unchanged
    for fault, after_fault, lateral in (("held", 1, False), ("pcm", 1, False), ("dip", 59, True), ("none", 60, True)):
      with self.subTest(fault=fault):
        r = self._run(False, fault)
        self.assertEqual(r["after_fault"], after_fault)
        self.assertEqual(r["lateral"], lateral)

  def test_a_one_sample_dip_and_no_fault_leave_steering_alone(self):
    # the dip: one frame refused for the sender's own jerk step at the lower reading; 0x202 follows it 0.64 m/s at most
    for fault, after_fault in (("dip", 59), ("none", 60)):
      with self.subTest(fault=fault):
        r = self._run(True, fault)
        self.assertEqual(r["after_fault"], after_fault)
        self.assertTrue(r["lateral"])

  def test_a_mismatch_leaves_lateral_only_engagement(self):
    # under MADS a speed mismatch behaves as upstream: nothing ends lateral-only engagement, every frame goes through,
    # and a held wrong-low 0x415 holds the sender only to the cap at that wrong speed (2.72 times the cap at the true
    # speed, 20 m/s read at 30)
    r = self._run(True, "held")
    self.assertTrue(r["lateral"])
    self.assertEqual(r["after_fault"], 60)
    self.assertGreater(r["most"], 2.)

  def test_the_stock_check_leaves_lateral_only_engagement_too(self):
    # BluePilot lateral off ("Disable BP Lateral Control"): comma's own check, the same
    h, s = self.h, self.h.safety
    host.set_safety_param(s, 0)
    s.set_safety_hooks(CarParams.SafetyModel.ford, FordSafetyFlags.CANFD)
    s.init_tests()
    s.set_mads_params(True, False, False)
    for v415, v202 in ((30., 30.), (20., 30.), (30., 20.)):
      for _ in range(6):
        h._rx(h._speed_msg(v415))
        h._rx(h._speed_msg_2(v202))
        h._rx(h._yaw_rate_msg(0, v415))
      s.set_controls_allowed_lateral(True)
      self.assertTrue(h._tx(h._lat_ctl_msg(True, 0, 0, 0, 0)), (v415, v202))
      self.assertTrue(s.get_controls_allowed_lateral())


class TestFordBluePilotInitHold(unittest.TestCase):
  """After the safety mode is set no steering frame is accepted for limits.INIT_HOLD: until six speed samples are in
  the cap is read at zero speed, and the module may still steer for what it was sent before."""

  def setUp(self):
    self.h = message_harness()

  def tearDown(self):
    host.set_safety_param(self.h.safety, 0)

  def _frame(self, at_us: int, curvature_can: int) -> bool:
    h = self.h
    h.safety.set_timer(at_us)
    return h._tx(h._lat_ctl_msg(True, 0, 0, curvature_can / CURVATURE_TO_CAN, 0, increment_timer=False))

  def _init(self, param_sp: int, at_us: int = 0):
    h = self.h
    host.set_safety_param(h.safety, param_sp)
    h.safety.set_timer(at_us)
    h.safety.set_safety_hooks(CarParams.SafetyModel.ford, host.ford_param(FordSafetyFlags.CANFD, param_sp))
    h.safety.set_controls_allowed(True)

  def test_no_frame_at_zero_speed_samples_after_the_mode_is_set(self):
    for param_sp in (FordSafetyFlagsSP.BP_FIRMWARE, curve_param(1)):
      with self.subTest(param_sp=param_sp):
        self._init(param_sp)
        self.h._rx(self.h._speed_msg(27.8))
        self.h._rx(self.h._speed_msg_2(27.8))
        self.assertEqual(0, self.h.safety.get_vehicle_speed_min())
        self.assertFalse(self._frame(20_000, 1000), "the cap read at zero speed")

  def _inactive(self, at_us: int) -> bool:
    h = self.h
    h.safety.set_timer(at_us & 0xFFFFFFFF)
    return h._tx(h._lat_ctl_msg(False, 0, 0, 0, 0, increment_timer=False))

  def test_the_hold_runs_from_the_first_inactive_frame(self):
    # A module whose own frame time-out is not established (the Maverick's, LX6C's) may still steer for what it was
    # sent before the mode was set, long after 2 s; the panda's ranges are zero. Only an inactive frame makes every
    # module drop its copies, so the hold counts from the first one that goes out.
    for param_sp in (FordSafetyFlagsSP.BP_FIRMWARE, curve_param(3)):
      with self.subTest(param_sp=param_sp):
        self._init(param_sp)
        reset_measurement_band_off(self.h, 20.)
        for at_s in (2, 3, 10):
          self.assertFalse(self._frame(at_s * 1_000_000, 1), f"a steering frame {at_s} s after the set, no inactive frame yet")
        self.assertTrue(self._inactive(10_000_000))
        self.assertFalse(self._frame(10_000_000 + INIT_HOLD_US - 1, 1))
        self.assertTrue(self._frame(10_000_000 + INIT_HOLD_US, 1))
        # a later inactive frame starts nothing again
        self.assertTrue(self._inactive(10_000_000 + INIT_HOLD_US + 50_000))
        self.assertTrue(self._frame(10_000_000 + INIT_HOLD_US + 100_000, 1))

  def test_the_hold_is_the_modules_settle_and_six_speed_samples(self):
    # fail-first: 2 s before: the module drops its copies within 28 ms of an inactive frame (confirmed
    # on every path-angle module) and the panda's six speed samples are in within 120 ms (0x415 every 20 ms): a
    # steering frame is taken 150 ms after the first inactive frame, not 1 us before
    for param_sp in (FordSafetyFlagsSP.BP_FIRMWARE, curve_param(1), curve_param(2)):
      with self.subTest(param_sp=param_sp):
        self._init(param_sp)
        reset_measurement_band_off(self.h, 20.)
        self.assertTrue(self._inactive(1_000_000))
        self.assertFalse(self._frame(1_000_000 + 149_999, 1))
        self.assertTrue(self._frame(1_000_000 + 150_000, 1))

  def test_the_hold_waits_for_six_speed_samples(self):
    # the cap and the jerk step are read at the lowest of the last six speed samples, which are zero until six have come
    # in: with five at 30 m/s the check would read 1 m/s, where a full-signal first frame passes. The hold's time alone
    # is not enough: it ends only once the sixth sample is in as well
    for param_sp in (FordSafetyFlagsSP.BP_FIRMWARE, curve_param(1)):
      with self.subTest(param_sp=param_sp):
        self._init(param_sp)
        self.h.safety.set_curvature_meas(-limits.CURVATURE_MAX_CAN, limits.CURVATURE_MAX_CAN)
        self.assertTrue(self._inactive(0))
        for _ in range(5):
          self.h._rx(self.h._speed_msg(30.))
          self.h._rx(self.h._speed_msg_2(30.))
        self.assertEqual(0, self.h.safety.get_vehicle_speed_min())
        self.assertFalse(self._frame(INIT_HOLD_US, 1), "five speed samples")
        self.assertFalse(self._frame(INIT_HOLD_US + 2_000_000, 1), "five speed samples, long after the hold's time")
        self.h._rx(self.h._speed_msg(30.))
        self.h._rx(self.h._speed_msg_2(30.))
        self.assertTrue(self._frame(INIT_HOLD_US + 2_050_000, 1), "six speed samples")

  def test_the_speed_sample_count_stops_at_six(self):
    # the count only has to tell "six are in": it stops there, in both state copies, however many more come in
    self._init(curve_param(1))
    for _ in range(8):
      self.h._rx(self.h._speed_msg(30.))
      self.h._rx(self.h._speed_msg_2(30.))
    for copy in (libsafety_py.libsafety.safety_a, libsafety_py.libsafety.safety_b):
      self.assertEqual(6, copy.state.bp.path_check.speed_samples)

  def test_only_the_speed_message_is_counted_as_a_speed_sample(self):
    # the count follows the message the speed samples come from, and no other
    self._init(curve_param(1))
    copies = (libsafety_py.libsafety.safety_a, libsafety_py.libsafety.safety_b)
    for _ in range(4):
      self.h._rx(self.h._speed_msg_2(30.))
    for copy in copies:
      self.assertEqual(0, copy.state.bp.path_check.speed_samples)
    for _ in range(4):
      self.h._rx(self.h._speed_msg(30.))
    for copy in copies:
      self.assertEqual(4, copy.state.bp.path_check.speed_samples)

  def test_the_hold_ends_after_its_time(self):
    for start in (0, 2 ** 32 - 1_000_000):
      with self.subTest(start=start):
        self._init(curve_param(1), start)
        reset_measurement_band_off(self.h, 20.)
        self.assertTrue(self._inactive(start))
        self.assertFalse(self._frame((start + INIT_HOLD_US - 1) & 0xFFFFFFFF, 1))
        self.assertTrue(self._frame((start + INIT_HOLD_US) & 0xFFFFFFFF, 1))
        # once over, it stays over: a clock that wraps doesn't start it again
        self.assertTrue(self._frame((start + INIT_HOLD_US + 2 ** 31) & 0xFFFFFFFF, 0))
        self.assertTrue(self._frame((start + 50_000) & 0xFFFFFFFF, 0))


if __name__ == "__main__":
  unittest.main()
