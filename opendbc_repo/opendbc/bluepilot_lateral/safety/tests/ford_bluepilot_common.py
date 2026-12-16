"""
BluePilot: shared harness for the Ford lateral safety tests. Not a test module (no test_ prefix).

  * BluePilotLateralOn: a mixin over upstream's Ford safety test classes that sets the BP_FIRMWARE
    startup bit before ford_init, with or without a bound that has a gain curve, so upstream's whole Ford suite
    runs against BluePilot's check.
  * accepted: a mirror of ford_bp_path_cmd_checks' limits in the C's float32 arithmetic, so the
    tests assert the exact wire step on both x86 and ARM runners; Ranges: the panda's ranges of the module's copies,
    replayed from the frames it accepted.
"""
from typing import TYPE_CHECKING

import numpy as np

from ....safety.tests.libsafety import libsafety_py
from ...core import limits
from ...core.values_ext import FordSafetyFlagsSP
from ...tests import host

f32 = np.float32
CURVATURE_TO_CAN = limits.CURVATURE_TO_CAN
PATH_ANGLE_TO_CAN = limits.PATH_ANGLE_TO_CAN
FREQUENCY = 20  # Hz


def c_int(v) -> int:
  """C (int) cast: truncation toward zero."""
  return int(np.trunc(float(v)))


def c_round(v) -> int:
  """The safety's ROUND macro: half away from zero."""
  return c_int(float(v) + 0.5) if v > 0 else c_int(float(v) - 0.5)


def _interpolate(xs, ys, x: np.float32) -> np.float32:
  """lateral.h ford_bp_interpolate in float32."""
  xs, ys = [f32(v) for v in xs], [f32(v) for v in ys]
  if x <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if x <= xs[i]:
      return f32(ys[i - 1] + f32(f32(f32(ys[i] - ys[i - 1]) * f32(x - xs[i - 1])) / f32(xs[i] - xs[i - 1])))
  return ys[-1]


def gain_max(speed_min: float, curve: int = 0) -> np.float32:
  """ford_bp_path_angle_gain_max at vehicle_speed.min, 1/m per rad, for the gain curve the startup bits
  selected (0, or one the panda doesn't have: 0, no path angle)."""
  if curve not in limits.GAIN_CURVES:
    return f32(0.)
  c = limits.GAIN_CURVES[curve]
  kph = f32(f32(speed_min) * f32(3.6))
  d_high = _interpolate(c.speeds_kph, c.d_high, kph)
  d_low = _interpolate(c.speeds_kph, c.d_low, kph)
  # the clamp as lateral.h applies it and as the module does (confirmed on BD, RB3C, PR3C): past the upper distance it
  # is the upper one, below it at least the lower one, also where the lower is above the upper (the Mustang 2024 at 18-60 km/h)
  d_raw = f32(f32(f32(0.28) * kph) * min(f32(c.preview_time_min), f32(c.preview_time_at_start)))
  d = d_high if d_raw > d_high else max(d_raw, d_low)
  return f32(_interpolate(limits.GAIN_D_AXIS, c.k2, d) * f32(c.margin))


def gain_can(speed_min: float, curve: int = 0) -> np.float32:
  """Implied curvature steps per path angle step, as the C computes it at vehicle_speed.min."""
  return f32(f32(gain_max(speed_min, curve)) * f32(CURVATURE_TO_CAN) / f32(PATH_ANGLE_TO_CAN))


def implied_can(curvature: int, path_angle: int, speed_min: float, curve: int = 0) -> int:
  return c_round(f32(curvature) + gain_can(speed_min, curve) * f32(path_angle))


def reset_measurement_band_off(h, speed: float) -> None:
  """upstream's _reset_curvature_measurement(0, speed) on a harness of upstream's test classes, then the measurement
  spanning the whole curvature signal: comma's band (BluePilot's check on rows without path angle) is not the subject
  of the tests that use it (BluePilotLateralOn._band_off)"""
  h._reset_curvature_measurement(0, speed)
  h.safety.set_curvature_meas(-limits.CURVATURE_MAX_CAN, limits.CURVATURE_MAX_CAN)


def accel_cap_can(max_lateral_accel: float, speed_min: float) -> int:
  fudged = max(f32(speed_min) - f32(1.), f32(1.))
  return c_int(float(f32(f32(max_lateral_accel) / (fudged * fudged)) * f32(CURVATURE_TO_CAN)) + 1.)


def jerk_step_can(speed_min: float) -> int:
  fudged = max(f32(speed_min) - f32(1.), f32(1.))
  rate = f32(limits.MAX_LATERAL_JERK) / (fudged * fudged)
  return c_int(float(f32(f32(rate / f32(FREQUENCY)) * f32(CURVATURE_TO_CAN))) + 1.)


def curvature_most(curve: int) -> int:
  """The most curvature signal the panda lets through on this gain curve, wire steps, as lateral.h computes it
  ((int)(curvature_max * curvature_to_can)); the signal's own end without a curve, or on a curve with none of its own."""
  if curve not in limits.GAIN_CURVES:
    return limits.CURVATURE_MAX_CAN
  return min(c_int(float(f32(f32(limits.GAIN_CURVES[curve].curvature_max) * f32(CURVATURE_TO_CAN)))), limits.CURVATURE_MAX_CAN)


def accepted(curvature: int, path_angle: int, last_curvature: int, last_path_angle: int, speed_min: float,
             max_lateral_accel: float, curve: int = 0, ranges: tuple[float, float, float, float] = (0., 0., 0., 0.)) -> bool:
  """Whether ford_bp_path_cmd_checks' limits accept a steering frame (controls allowed, signals in range). With a
  curve (path angle on), ranges is where the panda holds the module's copies can be this frame (curvature low, high,
  path angle low, high; zero inside each): the most they can steer for once the module has the frame, each range at
  its worse end, must stay inside the cap with its half step, or no higher than it already was."""
  cap, step = accel_cap_can(max_lateral_accel, speed_min), jerk_step_can(speed_min)
  implied = implied_can(curvature, path_angle, speed_min, curve)
  implied_last = implied_can(last_curvature, last_path_angle, speed_min, curve)
  frame = abs(curvature) <= cap and abs(implied) <= cap and abs(curvature - last_curvature) <= step and abs(implied - implied_last) <= step
  if curve not in limits.GAIN_CURVES:
    return frame
  frame = frame and abs(curvature) <= curvature_most(curve)
  g = gain_can(speed_min, curve)
  lc, hc, lp, hp = (f32(x) for x in ranges)
  c, p, half_cap = f32(curvature), f32(path_angle), f32(cap) + f32(0.5)
  high = f32(max(hc, c) + f32(g * max(hp, p)))
  low = f32(min(lc, c) + f32(g * min(lp, p)))
  return bool(frame and high <= max(half_cap, f32(hc + f32(g * hp))) and low >= min(-half_cap, f32(lc + f32(g * lp))))


def settled(curvature: int, path_angle: int) -> tuple[float, float, float, float]:
  """The panda's ranges of the module's copies once they have reached a frame held long enough: the frame and zero."""
  return float(min(curvature, 0)), float(max(curvature, 0)), float(min(path_angle, 0)), float(max(path_angle, 0))


def frame_steps(curve: int) -> tuple[int, int]:
  """The whole wire steps the module's copies move in one frame, curvature and path angle (without a curve: no limit)."""
  if curve not in limits.GAIN_CURVES:
    return 10 ** 6, 10 ** 6
  c = limits.GAIN_CURVES[curve]
  return int(c.curvature_rate * CURVATURE_TO_CAN / FREQUENCY), int(c.path_angle_rate * PATH_ANGLE_TO_CAN / FREQUENCY)


def firmware_param(number: int) -> int:
  """The startup bits for firmware control's check with this bound number (core/values_ext.FordSafetyFlagsSP)."""
  return int(FordSafetyFlagsSP.BP_FIRMWARE | (number << FordSafetyFlagsSP.BP_BOUND_SHIFT))


def curve_param(curve: int, lateral: bool = True) -> int:
  """The startup bits naming the first bound with this gain curve (core/limits.py bound_with), with the
  BluePilot lateral bit unless lateral is False. A curve no bound has: no bound (no path angle, 2.4)."""
  return int((FordSafetyFlagsSP.BP_FIRMWARE if lateral else 0) | (limits.bound_with(curve=curve) << FordSafetyFlagsSP.BP_BOUND_SHIFT))


def limit_param(index: int) -> int:
  """The startup bits naming the first bound with this CAN FD limit table, BluePilot lateral on."""
  return firmware_param(limits.bound_with(limit=index))


def table_lat_accel(index: int, speed_min: float) -> float:
  """The CAN FD cap the C reads from limit table index, in its float32 arithmetic: the table at the check's speed in
  km/h, at most comma's cap; an index it doesn't have: comma's cap."""
  f32 = np.float32
  if index not in limits.LIMIT_TABLES:
    return limits.MAX_LATERAL_ACCEL
  t = limits.LIMIT_TABLES[index]
  kph = f32(max(float(f32(speed_min)) - 1.0, 1.0) * float(f32(3.6)))
  xs, ys = [f32(x) for x in t.speeds_kph], [f32(y) for y in t.lat_accel]
  y = ys[-1]
  for i in range(1, len(xs)):
    if kph <= xs[i]:
      y = f32(ys[i - 1] + f32(f32(f32(ys[i] - ys[i - 1]) * f32(kph - xs[i - 1])) / f32(xs[i] - xs[i - 1])))
      break
  return float(min(f32(limits.MAX_LATERAL_ACCEL), y))


def bound_lat_accel(curve: int | None, speed_min: float, canfd: bool = True) -> float:
  """The cap the panda reads for the bound curve_param(curve) names, at this speed: on CAN FD that bound's own limit table
  (comma's cap where it has none, or with no bound: curve None); on CAN comma's."""
  if not canfd:
    return limits.max_lateral_accel(False)
  number = 0 if curve is None else limits.bound_with(curve=curve)
  return table_lat_accel(limits.PANDA_BOUNDS.get(number, (0, 0))[1], speed_min)


class BoundCap:
  """The cap for the bound the test's startup bits name (set _cap_curve where they are set; None: no bound)."""
  _cap_curve: int | None = None

  def lat_accel(self, speed_min: float) -> float:
    return bound_lat_accel(self._cap_curve, speed_min)

class Ranges:
  """safety/lateral.h's ranges of the module's copies, replayed in float64 from the frames the panda accepted at its
  own times: both ends of each range move toward the last frame accepted at the curve's rates, that frame and zero
  always inside, and an accepted frame widens them to take it in. Wire steps; curvature low, high, path angle low, high."""

  def __init__(self, curve: int):
    c = limits.GAIN_CURVES[curve]
    self.rates = (c.curvature_rate * CURVATURE_TO_CAN, c.path_angle_rate * PATH_ANGLE_TO_CAN)  # steps a second
    self.ends = [0., 0., 0., 0.]
    self.sent = (0, 0)
    self.t = None

  def at(self, t: float) -> tuple[float, float, float, float]:
    """The ranges at this time, s, before a frame then."""
    dt = 0. if self.t is None else t - self.t
    (lc, hc, lp, hp), (sc, sp), (rc, rp) = self.ends, self.sent, self.rates
    return (min(lc + rc * dt, min(sc, 0)), max(hc - rc * dt, max(sc, 0)), min(lp + rp * dt, min(sp, 0)), max(hp - rp * dt, max(sp, 0)))

  def frame(self, t: float, curvature: int, path_angle: int, accepted: bool) -> None:
    """The panda saw a frame at this time (an inactive one has both zero)."""
    lc, hc, lp, hp = self.at(t)
    self.t = t
    if accepted:
      self.ends = [min(lc, curvature), max(hc, curvature), min(lp, path_angle), max(hp, path_angle)]
      self.sent = (curvature, path_angle)
    else:
      self.ends = [lc, hc, lp, hp]


def pause(test) -> None:
  """15 s without a steering frame, so the module's copies reach the last frame it was sent. The harness
  sets the panda's timer from its frame counter (50 ms a frame); it wraps before the 32-bit timer does,
  and a timer that goes back reads as a long pause too."""
  test.__class__.lat_ctl_frame = (test.lat_ctl_frame + 300) % 80000


INIT_HOLD_US = int(limits.INIT_HOLD * 1e6)


def init_hold_over(test) -> None:
  """The safety mode set at panda time 0, its hold waited out: one inactive frame at once (the hold runs from it), the
  six speed samples it also waits for counted in, and one inactive frame at the hold's end (which ends it). A test whose
  own clock then reads earlier sees a long pause, which moves nothing: everything starts at zero."""
  for at_us in (0, INIT_HOLD_US):
    test.safety.set_timer(at_us)
    test._tx(test._lat_ctl_msg(False, 0, 0, 0, 0, increment_timer=False))
    if at_us == 0:
      # the count, not speed frames: a frame would mark its RX check seen and move its counter, which upstream's RX
      # tests assert against; each test sets its own speeds (TestFordBluePilotInitHold counts real frames)
      for copy in (libsafety_py.libsafety.safety_a, libsafety_py.libsafety.safety_b):
        copy.state.bp.path_check.speed_samples = 6
  # the harness's steering frames set the timer from a counter its classes share across tests: from here, after the
  # hold (left to run on, it passes the 32-bit timer's end once enough tests have steered)
  type(test).lat_ctl_frame = INIT_HOLD_US // int(1e6 / test.LATERAL_FREQUENCY) + 1

if TYPE_CHECKING:
  # what the mixin's classes also inherit: upstream's Ford test class (imported for the type checker only, so its tests
  # are not collected here)
  from ....safety.tests.test_ford import TestFordSafetyBase as _FordTestBase
else:
  _FordTestBase = object


class BluePilotLateralOn(_FordTestBase):
  """Mixin for upstream's Ford test classes: BluePilot's check instead of the stock one.

  Class names must start with 'TestFord': common.py's cross-mode TX sweep only skips Ford-vs-Ford
  comparisons by that prefix."""

  CANFD = True
  PATH_ANGLE = True  # the startup bit of a car whose table row uses path angle
  GAIN_CURVE = 1     # and its module's gain curve, which path angle needs

  @property
  def PARAM_SP(self) -> int:
    return curve_param(self.GAIN_CURVE) if self.PATH_ANGLE else int(FordSafetyFlagsSP.BP_FIRMWARE)

  @property
  def curve(self) -> int:
    return self.GAIN_CURVE if self.PATH_ANGLE else 0

  @property
  def max_lateral_accel(self) -> float:
    return limits.max_lateral_accel(self.CANFD)

  def lat_accel(self, speed_min: float) -> float:
    """The cap the panda reads for this class's bound at this speed (bound_lat_accel)."""
    return bound_lat_accel(self.GAIN_CURVE if self.PATH_ANGLE else None, speed_min, self.CANFD)

  def setUp(self):
    self.safety = libsafety_py.libsafety
    host.set_safety_param(self.safety, self.PARAM_SP)
    # sunnypilot's setUp and _reset_safety_hooks set the second param from _safety_param_sp
    self._safety_param_sp = self.PARAM_SP
    # StarPilot: the bits ride the Ford param
    if hasattr(self, "SAFETY_PARAM"):
      self.SAFETY_PARAM = host.ford_param(self.SAFETY_PARAM, self.PARAM_SP)
    self.safety.set_timer(0)
    super().setUp()  # stock setUp: packer, set_safety_hooks, init_tests
    init_hold_over(self)
    self._band_off()

  def _reset_safety_hooks(self):
    self.safety.set_timer(0)
    super()._reset_safety_hooks()
    init_hold_over(self)
    self._band_off()

  # comma's band around the measured curvature, which BluePilot's check has on its rows without path angle: the tests of
  # the band (BAND_TESTS) set the measurement themselves; every other test bounds the command alone (the cap, the jerk
  # limit, the ranges, the restarts), so there the measurement spans the whole curvature signal and the band never binds
  BAND_TESTS = ("test_curvature_rate_limits", "test_learnt_yaw_offset", "test_band_only_without_path_angle",
                "test_yaw_rate_comp_no_value", "test_yaw_rate_raw_not_measured", "test_angle_measurements")

  def _band_off(self):
    if self._testMethodName not in self.BAND_TESTS:
      self.safety.set_curvature_meas(-limits.CURVATURE_MAX_CAN, limits.CURVATURE_MAX_CAN)

  def _reset_curvature_measurement(self, curvature, speed):
    super()._reset_curvature_measurement(curvature, speed)
    self._band_off()

  def tearDown(self):
    # stock classes in the same process must not inherit the bit
    host.set_safety_param(self.safety, 0)
    super().tearDown()

  # upstream's helpers, with the cap of this bus in place of comma's
  def _get_max_curvature_can(self, speed):
    fudged_speed = max(speed - 1.0, 1.0)
    return int(self.max_lateral_accel / (fudged_speed * fudged_speed) * self.DEG_TO_CAN) + 1

  def _get_max_curvature_relaxed_can(self, speed):
    # flipped fudge, as upstream's: the most the band requires the command to wind toward, under this bus's cap
    fudged_speed = speed + 1.0
    max_curvature_accel_can = int(self.max_lateral_accel / (fudged_speed * fudged_speed) * self.DEG_TO_CAN) - 1
    return min(max_curvature_accel_can, round(self.MAX_CURVATURE * self.DEG_TO_CAN))

  def speeds(self) -> tuple[float, float]:
    return float(self.safety.get_vehicle_speed_min()), float(self.safety.get_vehicle_speed_max())

  def path_msg(self, enabled: bool, curvature: int, path_angle: int = 0, path_offset: float = 0., curvature_rate: float = 0.):
    """A steering frame from wire steps."""
    return self._lat_ctl_msg(enabled, path_offset, path_angle / PATH_ANGLE_TO_CAN, curvature / CURVATURE_TO_CAN, curvature_rate)
