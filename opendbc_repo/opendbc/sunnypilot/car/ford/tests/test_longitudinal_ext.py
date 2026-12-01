"""Tests for LongitudinalExt: regen blend (BPLongRegenBlend) and lead detection."""
import pytest
from types import SimpleNamespace

from opendbc.car.ford.values import CarControllerParams
from opendbc.sunnypilot.car.ford.longitudinal_ext import Lead, LongitudinalExt, encode_gas, follow_limits

INACTIVE = CarControllerParams.INACTIVE_GAS


class FakeSM(dict):
  def __init__(self, lead=None):
    super().__init__()
    self.valid = {'radarState': lead is not None}
    self['radarState'] = SimpleNamespace(leadOne=lead)


class Ctrl(LongitudinalExt):
  def __init__(self, regen=False, lead=None, disable_bp_long=False):
    super().__init__(None, None)
    self.regen_blend_UI = regen
    self.disable_BP_long_UI = disable_bp_long
    self.sm = FakeSM(lead)


def cc(active=True, accel=0.0):
  # accel: the planner's raw request (CC.actuators.accel), before the carcontroller's limits
  return SimpleNamespace(longActive=active, actuators=SimpleNamespace(accel=accel))


def cs(v_ego=15.0, a_ego=0.0):
  # regen_power_limit_kw None: the car doesn't report the pack limit
  return SimpleNamespace(out=SimpleNamespace(vEgo=v_ego, aEgo=a_ego, gasPressed=False, brakePressed=False),
                         regen_power_limit_kw=None)


def step(c, accel, v_ego=15.0, stopping=False, active=True, pitch=0.0):
  # carcontroller passes the raw planner request as gas; LongitudinalExt encodes INACTIVE itself
  return c.update(cc(active, accel), cs(v_ego, a_ego=accel), accel, accel, pitch, v_ego * 2.23694, stopping, 0.0)


def test_stock_brake_flag_unchanged_when_off():
  c = Ctrl(regen=False)
  r = step(c, -0.2)
  assert r.brake_actuate and r.gas == INACTIVE and r.accel_pred_send == INACTIVE


def test_regen_handles_gentle_decel():
  c = Ctrl(regen=True)
  for a in (-0.05, -0.2, -0.4, -0.5):
    r = step(c, a)
    assert not r.brake_actuate and not r.precharge_actuate
    assert r.gas == a and r.accel_pred_send == a
    assert r.accel == a


def test_regen_brake_hysteresis():
  c = Ctrl(regen=True)
  assert step(c, -0.7).brake_actuate
  r = step(c, -0.7)
  assert r.gas == INACTIVE and r.accel_pred_send == INACTIVE
  assert step(c, -0.45).brake_actuate          # still inside the band
  r = step(c, -0.3)
  assert not r.brake_actuate and r.gas == -0.3  # released back to regen


def test_regen_never_positive_gas_while_decelerating():
  c = Ctrl(regen=True)
  r = c.update(cc(), cs(a_ego=-0.3), -0.3, 0.4, 0.0, 33.0, False, 0.0)
  assert r.gas <= 0.0 and r.gas == -0.3


def test_regen_positive_accel_passes_through():
  c = Ctrl(regen=True)
  r = step(c, 0.6)
  assert not r.brake_actuate and r.gas == 0.6 and r.accel_pred_send == 0.6


def test_regen_falls_back_when_stopping_or_slow():
  c = Ctrl(regen=True)
  assert step(c, -0.2, stopping=True).brake_actuate
  c = Ctrl(regen=True)
  assert step(c, -0.2, v_ego=2.0).brake_actuate


def test_inactive_long_sends_inactive_gas():
  c = Ctrl(regen=True)
  r = step(c, -0.2, active=False)
  assert r.gas == INACTIVE and not r.brake_actuate


def test_lead_present_is_read():
  # 60 mph, closing on a lead 1 s ahead: BP long must keep the brake request (not force accel 0)
  lead = SimpleNamespace(present=True, dRel=27.0, vRel=-3.0, vLead=24.0)
  c = Ctrl(regen=False, lead=lead)
  c.bpSpeedAllow = True
  r = step(c, -1.0, v_ego=27.0)
  assert r.bp_long_used and r.accel < 0.0

  no_lead = SimpleNamespace(present=False, dRel=0.0, vRel=0.0, vLead=0.0)
  c = Ctrl(regen=False, lead=no_lead)
  c.bpSpeedAllow = True
  r = step(c, -1.0, v_ego=27.0)
  assert r.accel == 0.0  # no lead: BP long coasts instead of braking (existing behavior)


def test_encode_gas():
  assert encode_gas(0.3, True, False) == 0.3
  assert encode_gas(-0.5, True, False) == -0.5          # MIN_GAS itself is allowed
  assert encode_gas(-0.51, True, False) == INACTIVE      # below what ford.h accepts
  assert encode_gas(0.3, False, False) == INACTIVE       # long off
  assert encode_gas(0.3, True, True) == INACTIVE         # never gas and brake together
  assert encode_gas(9.0, True, False) == CarControllerParams.ACCEL_MAX


def test_follow_limits_per_lead_state():
  g, a = -0.3, -0.4
  assert follow_limits(None, 999.0, g, a, 0.0) == (g, g, 0.0, 0.0)                    # no lead: coast
  assert follow_limits(Lead(20, -1.0, 20), 1.0, g, a, 0.0) == (0.0, 0.0, a, a)         # gaining, close
  assert follow_limits(Lead(60, -1.0, 20), 3.0, g, a, 0.0) == (g, g, a, a)             # gaining, far
  assert follow_limits(Lead(40, 1.0, 25), 2.0, g, a, 0.0) == (g, g, a, a)              # trailing
  assert follow_limits(Lead(40, 0.0, 25), 2.0, g, a, 0.1) == (0.0, 0.2 + 0.1, a, a)    # pacing cap + pitch


def test_follow_limits_pacing_cap_never_below_gas_floor():
  # steep downhill with downhill comp on: 0.2 - 0.9 would undercut MIN_GAS; the old sentinel path
  # sent MIN_GAS in that case, so the cap is clamped to keep the same output
  assert follow_limits(Lead(40, 0.0, 25), 2.0, -2.0, -1.0, -0.9)[1] == CarControllerParams.MIN_GAS


def _bp_ctrl():
  # 60 mph behind a pacing lead with BP long allowed: the BP follow path is in control
  c = Ctrl(regen=False, lead=SimpleNamespace(present=True, dRel=40.0, vRel=0.0, vLead=27.0))
  c.bpSpeedAllow = True
  c.following_accel_ROC = 99.0  # no ramp, so the test drives the request directly
  return c


def test_bp_path_brake_flag_has_real_hysteresis():
  """BP path used to reset its flag every call (no memory): inside the -0.14..-0.06 band it
  dropped out. It now shares the one brake hysteresis, so the flag holds in the band."""
  c = _bp_ctrl()
  r = step(c, -0.20, v_ego=27.0)
  assert r.bp_long_used and r.brake_actuate
  assert step(c, -0.10, v_ego=27.0).brake_actuate        # in the band: holds
  assert not step(c, -0.05, v_ego=27.0).brake_actuate    # above release: off
  assert not step(c, -0.10, v_ego=27.0).brake_actuate    # in the band from below: stays off


def test_precharge_follows_brake_flag_everywhere():
  for c, v in ((_bp_ctrl(), 27.0), (Ctrl(regen=False), 15.0), (Ctrl(regen=True), 15.0)):
    for a in (-0.1, -0.3, -0.7, -0.3, 0.2):
      r = step(c, a, v_ego=v)
      assert r.precharge_actuate == r.brake_actuate


def test_bp_path_brake_decision_includes_pitch():
  c = _bp_ctrl()
  assert not step(c, -0.10, v_ego=27.0, pitch=0.0).brake_actuate
  c = _bp_ctrl()
  assert step(c, -0.10, v_ego=27.0, pitch=-0.10).brake_actuate  # -0.2 with the (downhill) pitch


# ---- deep regen (FordSafetyFlagsBP.REGEN_BLEND set at car init) ----

from opendbc.sunnypilot.car.ford.values_ext import FordSafetyFlagsBP, REGEN_MIN_GAS


class DeepCtrl(Ctrl):
  def __init__(self, regen=True, flag=True, **kw):
    LongitudinalExt.__init__(self, None, SimpleNamespace(safetyParam=FordSafetyFlagsBP.REGEN_BLEND if flag else 0))
    self.regen_blend_UI = regen
    self.disable_BP_long_UI = kw.get('disable_bp_long', False)
    self.sm = FakeSM(kw.get('lead'))


def test_deep_regen_covers_medium_slowing_without_friction():
  c = DeepCtrl()
  for a in (-0.3, -0.6, -0.85, -0.9, -1.0, REGEN_PLAN_FLOOR):
    r = step(c, a)
    assert not r.brake_actuate, a
    assert r.gas == pytest.approx(regen_request(a)) and r.accel_pred_send == r.gas


def test_deep_regen_brake_flag_thresholds():
  """Propulsion regen is used down to a planned decel of ~1.17 (request -1.6); harder goes through the brake path, which
  the car blends regen-first (propulsion regen saturates around 1.0-1.4 whatever is asked)."""
  c = DeepCtrl()
  r = step(c, -1.15)                       # between the planned floor (-1.167) and the flag: regen at the panda floor
  assert not r.brake_actuate and r.gas == pytest.approx(regen_request(-1.15))
  assert step(c, -1.3).brake_actuate       # below -1.217: the brake path
  assert step(c, -1.15).brake_actuate      # band -1.217..-1.067 holds
  r = step(c, -1.0)
  assert not r.brake_actuate and r.gas == pytest.approx(regen_request(-1.0))
  r = step(c, -0.5)
  assert not r.brake_actuate and r.gas == pytest.approx(regen_request(-0.5))


def test_regen_request_calibration():
  """The car delivers ~0.63-0.66x of a regen request (+ drag): planned decels above the knee are asked for 1.5x deeper."""
  assert regen_request(-0.2) == -0.2 and regen_request(0.0) == 0.0 and regen_request(0.5) == 0.5   # light regen and gas: 1:1
  assert regen_request(-0.3) == pytest.approx(-0.3)                                               # continuous at the knee
  assert regen_request(-1.0) == pytest.approx(-1.35) and regen_request(-0.5) == pytest.approx(-0.6)
  assert regen_request(REGEN_PLAN_FLOOR) == pytest.approx(REGEN_MIN_GAS)                          # the planned floor is the panda floor
  assert REGEN_PLAN_FLOOR == pytest.approx(-1.1667, abs=1e-3) and REGEN_MIN_GAS == -1.6
  for d in (-0.1, -0.3, -0.7, -1.2, -1.9, -2.1):
    assert regen_decel(regen_request(d)) == pytest.approx(d)                                      # exact inverse
  steady = [0.63 * -regen_request(d) + 0.17 for d in (-0.5, -1.0, -1.15)]                         # measured delivered = 0.63 req + 0.17
  assert steady == pytest.approx([0.55, 1.02, 1.16], abs=0.12)                                    # so the plan is met within ~0.1


def test_deep_regen_needs_the_init_flag():
  """Toggled on without the init flag (panda still at -0.5): today's regen floor and thresholds."""
  c = DeepCtrl(flag=False)
  r = step(c, -0.6)
  assert r.brake_actuate                    # BRAKE_REGEN on at -0.55
  c = DeepCtrl(flag=False)
  assert step(c, -0.5).gas == -0.5 and step(c, -0.52).gas == -0.5


def test_deep_regen_flag_but_regen_off_is_stock():
  c = DeepCtrl(regen=False)
  r = step(c, -0.3)
  assert r.brake_actuate and r.gas == INACTIVE   # stock: flag below -0.14, gas inactive
  c = DeepCtrl(regen=False)
  assert step(c, -0.7).gas == INACTIVE           # never below -0.5 without regen active


def test_gas_never_below_what_the_panda_allows():
  for flag in (False, True):
    for regen in (False, True):
      c = DeepCtrl(regen=regen, flag=flag)
      floor = REGEN_MIN_GAS if (flag and regen) else CarControllerParams.MIN_GAS
      for a in [x / 20 for x in range(-60, 20)]:
        r = step(c, a)
        if r.gas != INACTIVE:
          assert r.gas >= floor - 1e-9
        if r.accel_pred_send != INACTIVE:
          assert r.accel_pred_send >= floor - 1e-9


# ---- regen limited by the pack (full battery / cold): live floor + shortfall monitor ----

from opendbc.sunnypilot.car.ford.longitudinal_ext import (BRAKE_REGEN, BRAKE_REGEN_DEEP, BRAKE_STOCK, REGEN_PLAN_FLOOR,
                                                           regen_decel, regen_floor, regen_request, regen_thresholds)


def cs_full(v_ego=25.0, limit_kw=None, a_ego=0.0):
  return SimpleNamespace(out=SimpleNamespace(vEgo=v_ego, aEgo=a_ego, gasPressed=False, brakePressed=False),
                         regen_power_limit_kw=limit_kw)


def step_lim(c, accel, v_ego=18.0, limit_kw=None, a_ego=None):  # 40 mph: below the BP-long switch
  a_ego = accel if a_ego is None else a_ego  # default: the car does what it is asked
  return c.update(cc(True), cs_full(v_ego, limit_kw, a_ego), accel, accel, 0.0, v_ego * 2.23694, False, 0.0)


def test_regen_floor_from_pack_limit():
  # unknown limit or plenty of regen: the panda floor, unchanged
  assert regen_floor(REGEN_PLAN_FLOOR, None, 25.0, 2500.0) == REGEN_PLAN_FLOOR
  assert regen_floor(REGEN_PLAN_FLOOR, 200.0, 25.0, 2500.0) == REGEN_PLAN_FLOOR
  # 20 kW at 25 m/s, 2500 kg, 0.95 margin -> regen can do ~0.304 m/s^2
  assert regen_floor(REGEN_PLAN_FLOOR, 20.0, 25.0, 2500.0) == pytest.approx(-0.304)
  # full battery: no regen at all
  assert regen_floor(REGEN_PLAN_FLOOR, 0.0, 25.0, 2500.0) == 0.0


def test_thresholds_follow_the_floor():
  assert regen_thresholds(REGEN_PLAN_FLOOR, REGEN_PLAN_FLOOR) == BRAKE_REGEN_DEEP     # not limited: exact constants
  assert regen_thresholds(CarControllerParams.MIN_GAS, CarControllerParams.MIN_GAS) == BRAKE_REGEN
  t = regen_thresholds(-0.304, REGEN_PLAN_FLOOR)
  assert t.on == pytest.approx(-0.354) and t.off == pytest.approx(-0.204)
  assert regen_thresholds(0.0, REGEN_PLAN_FLOOR) == BRAKE_STOCK                   # no regen: stock thresholds


def test_high_limit_changes_nothing():
  for flag in (False, True):
    a, b = DeepCtrl(flag=flag), DeepCtrl(flag=flag)
    for x in (-0.2, -0.45, -0.6, -0.85, -1.0, -0.3, 0.2):
      ra, rb = step_lim(a, x, limit_kw=None), step_lim(b, x, limit_kw=120.0)
      assert (ra.gas, ra.brake_actuate, ra.accel_pred_send) == (rb.gas, rb.brake_actuate, rb.accel_pred_send)


def test_limited_regen_hands_off_to_friction_early():
  c = DeepCtrl()
  r = step_lim(c, -0.2, limit_kw=20.0)      # within what regen can do (20 kW, 18 m/s, 3000 kg default, 0.95: -0.352)
  assert not r.brake_actuate and r.gas == -0.2
  r = step_lim(c, -0.5, limit_kw=20.0)      # beyond it: friction now, not after the PID winds up
  assert r.brake_actuate and r.gas == CarControllerParams.INACTIVE_GAS


def test_no_regen_at_all_behaves_like_stock():
  c = DeepCtrl()
  r = step_lim(c, -0.1, limit_kw=0.0)
  assert not r.brake_actuate and r.gas == 0.0   # never ask for regen that isn't there (and never positive gas)
  assert step_lim(c, -0.2, limit_kw=0.0).brake_actuate


def test_shortfall_monitor_forces_friction_after_seconds_not_instantly():
  """Regen asked, the car keeps coasting: friction only after ~2 s of clear shortfall (it can take a moment to build,
  and friction brakes are for emergencies and for regen that really is failing)."""
  c = DeepCtrl()
  forced_at = None
  for i in range(200):  # 4 s at 50 Hz
    r = step_lim(c, -0.6, a_ego=0.0)
    if r.brake_actuate:
      forced_at = i
      break
  assert forced_at is not None and 90 <= forced_at <= 130


def test_shortfall_monitor_is_quick_when_it_is_urgent():
  c = DeepCtrl(disable_bp_long=True)        # urgent is whatever the follow logic last said; pin it
  c.urgent = True
  forced_at = None
  for i in range(100):
    r = step_lim(c, -0.6, a_ego=0.0)
    if r.brake_actuate:
      forced_at = i
      break
  assert forced_at is not None and 40 <= forced_at <= 80


def test_no_friction_brake_flag_when_there_is_no_brake_request_to_deliver():
  """No lead on the highway: BP long holds the brake request at 0 and decel goes through regen only. Regen that is slow
  to deliver must not turn the brake flag on with a zero request: it brakes nothing and switches regen off for tens
  of seconds (route 56e: 58 s of flag with a zero request, controller wound up to -3.5)."""
  c = DeepCtrl()
  for i in range(400):                       # 8 s of regen asked and not delivered
    r = step_lim(c, -0.6, v_ego=30.0, a_ego=0.0)
    assert not r.brake_actuate, i
    assert r.gas == pytest.approx(regen_request(-0.6))      # and regen stays requested the whole time


def test_shortfall_monitor_quiet_when_regen_delivers():
  c = DeepCtrl()
  for _ in range(200):
    assert not step_lim(c, -0.6, a_ego=-0.6).brake_actuate


# ---- BP follow ramp and hand-back (route 52d t=342/529/658: harsh braking behind a slowing lead) ----

def _set_lead(c, lead):
  c.sm['radarState'] = SimpleNamespace(leadOne=lead)
  c.sm.valid['radarState'] = lead is not None


def _drops(seq):
  return [b - a for a, b in zip(seq, seq[1:], strict=False)]


def test_lead_appearing_at_highway_speed_brakes_within_a_second():
  """74 mph, a lead appears 55 m ahead closing at 4.5 m/s (TTC ~12 s) and the planner ramps to -1.5
  over 1 s. The old 0.002/scan limit sent ~-0.1 after a second while the car coasted; the request must
  now follow the planner closely, still without a step."""
  c = Ctrl(regen=False, lead=SimpleNamespace(present=False, dRel=0.0, vRel=0.0, vLead=0.0))
  c.bpSpeedAllow = True
  for _ in range(20):
    step(c, 0.0, v_ego=33.0)
  _set_lead(c, SimpleNamespace(present=True, dRel=55.0, vRel=-4.5, vLead=28.5))
  sent = []
  for i in range(60):
    r = step(c, -1.5 * min(1.0, (i + 1) / 50), v_ego=33.0)
    assert r.bp_long_used
    sent.append(r.accel)
  assert sent[49] <= -1.4
  assert min(_drops(sent)) >= -c.following_accel_ROC - 1e-9


def test_handoff_to_planner_ramps_instead_of_stepping():
  """BP holds -0.3 behind a lead; then the car slows below 45 mph and the planner (wound up) asks -2.4.
  The request must ramp at the follow rate, not jump to -2.4."""
  c = Ctrl(regen=False, lead=SimpleNamespace(present=True, dRel=40.0, vRel=-1.0, vLead=26.0))
  c.bpSpeedAllow = True
  for _ in range(100):
    r = step(c, -0.3, v_ego=27.0)
  assert r.bp_long_used and r.accel == pytest.approx(-0.3)
  sent = []
  for _ in range(100):
    r = step(c, -2.4, v_ego=19.5)  # 43.6 mph: BP long switches off
    assert not r.bp_long_used
    sent.append(r.accel)
  assert sent[0] >= -0.3 - c.following_accel_ROC - 1e-9
  assert min(_drops(sent)) >= -c.following_accel_ROC - 1e-9
  assert sent[-1] == pytest.approx(-2.4)  # caught up, then the planner's request passes through
  assert not c.handoff_ramp


def test_urgent_lead_is_not_ramped():
  c = Ctrl(regen=False, lead=SimpleNamespace(present=True, dRel=12.0, vRel=-6.0, vLead=21.0))  # TTC 2 s
  c.bpSpeedAllow = True
  r = step(c, -3.0, v_ego=27.0)
  assert r.bp_long_used and r.accel == pytest.approx(-3.0)


def test_city_driving_is_not_ramped():
  # below the BP-long speed BP never takes over, so nothing changes for the planner's request
  c = Ctrl(regen=False, lead=SimpleNamespace(present=True, dRel=20.0, vRel=-3.0, vLead=12.0))
  for _ in range(5):
    step(c, 0.0, v_ego=15.0)
  r = step(c, -2.0, v_ego=15.0)
  assert not r.bp_long_used and r.accel == pytest.approx(-2.0)


# ---- launch from a stop (route 537 t=373/501: green light, model asks +0.2..+0.34, car never moves,
#      model gives up after ~1 s and op holds the brake again until the driver presses the gas) ----

from opendbc.sunnypilot.car.ford.longitudinal_ext import LAUNCH_ACCEL, LAUNCH_CONFIRM_FRAMES, LAUNCH_END_SPEED, LAUNCH_MAX_FRAMES


def _hold_at_stop(c, frames=50):
  for _ in range(frames):
    r = step(c, -2.0, v_ego=0.0, stopping=True)
  return r


def _release(c, a=0.2, frames=LAUNCH_CONFIRM_FRAMES):
  """The planner releases the stop and asks `a` for `frames` frames; returns the sent accels."""
  return [step(c, a, v_ego=0.0).accel for _ in range(frames)]


def test_launch_gets_enough_to_roll():
  c = Ctrl(regen=True)
  _hold_at_stop(c)
  sent = _release(c, 0.15)
  assert sent[-1] == pytest.approx(LAUNCH_ACCEL)
  for a in (0.25, 0.34):
    r = step(c, a, v_ego=0.0)
    assert r.accel == pytest.approx(LAUNCH_ACCEL) and r.gas == pytest.approx(LAUNCH_ACCEL)
    assert not r.brake_actuate


def test_a_one_frame_blip_at_a_stop_does_not_launch():
  c = Ctrl()
  _hold_at_stop(c)
  sent = _release(c, 0.2, LAUNCH_CONFIRM_FRAMES - 1)
  assert all(a == pytest.approx(0.2) for a in sent)
  assert step(c, 0.05, v_ego=0.0).accel == pytest.approx(0.05)   # below the request threshold
  assert c.launch_frames_left == 0


def test_launch_boost_ends_once_rolling():
  c = Ctrl()
  _hold_at_stop(c)
  _release(c)
  r = step(c, 0.2, v_ego=LAUNCH_END_SPEED + 0.1)
  assert r.accel == pytest.approx(0.2)
  r = step(c, 0.2, v_ego=0.5)  # does not come back on its own while still moving slowly
  assert r.accel == pytest.approx(0.2)


def test_launch_boost_is_time_limited():
  c = Ctrl()
  _hold_at_stop(c)
  sent = _release(c, 0.2, LAUNCH_CONFIRM_FRAMES - 1 + LAUNCH_MAX_FRAMES + 20)[LAUNCH_CONFIRM_FRAMES - 1:]
  assert all(a == pytest.approx(LAUNCH_ACCEL) for a in sent[:LAUNCH_MAX_FRAMES])
  assert all(a == pytest.approx(0.2) for a in sent[LAUNCH_MAX_FRAMES:])


def test_launch_boost_stops_the_moment_the_planner_stops_again():
  c = Ctrl()
  _hold_at_stop(c)
  _release(c)
  r = step(c, -0.3, v_ego=0.0, stopping=True)
  assert r.accel < 0 and r.brake_actuate
  assert _release(c)[-1] == pytest.approx(LAUNCH_ACCEL)  # a new release from a stop boosts again


def test_launch_boost_ends_when_the_planner_brakes_even_if_the_rate_limited_accel_is_still_positive():
  """The carcontroller passes `accel` rate-limited down from what was last sent (0.6 -> 0.53 -> ...).
  The boost must follow the planner's raw request, or it keeps renewing itself."""
  c = Ctrl()
  _hold_at_stop(c)
  assert _release(c)[-1] == pytest.approx(LAUNCH_ACCEL)
  r = c.update(cc(True, -0.3), cs(0.2, 0.0), 0.53, 0.53, 0.0, 0.0, False, 0.0)
  assert r.accel == pytest.approx(0.53)
  assert c.launch_frames_left == 0


def test_launch_boost_never_lowers_a_bigger_request_or_applies_while_moving():
  c = Ctrl()
  _hold_at_stop(c)
  assert _release(c, 1.5)[-1] == pytest.approx(1.5)
  c = Ctrl()
  for _ in range(20):
    r = step(c, 0.2, v_ego=5.0)  # rolling, never stopped: untouched
  assert r.accel == pytest.approx(0.2)


def test_launch_boost_respects_the_pedals_and_disengage():
  c = Ctrl()
  _hold_at_stop(c)
  s = cs(0.0, 0.0)
  s.out.brakePressed = True
  for _ in range(LAUNCH_CONFIRM_FRAMES + 2):
    r = c.update(cc(True, 0.2), s, 0.2, 0.2, 0.0, 0.0, False, 0.0)
  assert r.accel == pytest.approx(0.2)
  c = Ctrl()
  _hold_at_stop(c)
  for _ in range(LAUNCH_CONFIRM_FRAMES + 2):
    r = step(c, 0.2, v_ego=0.0, active=False)
  assert r.gas == INACTIVE


def test_launch_boost_off_by_toggle():
  c = Ctrl()
  c.launch_boost_UI = False
  _hold_at_stop(c)
  assert _release(c, 0.2, LAUNCH_CONFIRM_FRAMES + 5)[-1] == pytest.approx(0.2)


def test_no_launch_boost_toward_a_stopped_car_close_ahead():
  c = Ctrl(lead=SimpleNamespace(present=True, dRel=5.0, vRel=0.0, vLead=0.0))
  _hold_at_stop(c)
  assert _release(c, 0.2, LAUNCH_CONFIRM_FRAMES + 5)[-1] == pytest.approx(0.2)


# ---- lane-change close gap (BPLaneChangeCloseGap): BP follow must not cap gas against the lead being left ----

def _lc(c, state='laneChangeStarting', direction='left', radar=True, close_gap=True, lead_accel=0.0):
  c.sm['modelV2'] = SimpleNamespace(meta=SimpleNamespace(laneChangeState=state, laneChangeDirection=direction))
  c.sm.valid['modelV2'] = True
  c.sm['radarState'].leadOne.radar = radar
  c.sm['radarState'].leadOne.aLeadK = lead_accel
  c.lane_change_close_gap_UI = close_gap


def _gaining_lead(d=33.0, v_rel=-3.0, v_lead=24.0):
  return SimpleNamespace(present=True, dRel=d, vRel=v_rel, vLead=v_lead)


def _cs_bs(v_ego=27.0, left=False, right=False):
  s = cs(v_ego)
  s.out.leftBlindspot, s.out.rightBlindspot, s.out.standstill = left, right, False
  return s


def _follow(c, op_gas=0.4, op_accel=0.4, **kw):
  c.bpSpeedAllow = True
  return c.update(cc(True), _cs_bs(**kw), op_accel, op_gas, 0.0, 27.0 * 2.23694, False, 0.0)


def test_lane_change_close_gap_is_off_by_default_and_caps_gas_as_before():
  c = Ctrl(regen=False, lead=_gaining_lead())               # 1.2 s behind a car it is gaining on
  r = _follow(c)
  assert r.bp_long_used and r.gas == pytest.approx(0.0)      # gaining within 1.5 s: no gas


def test_signaling_out_lifts_the_gas_cap_toward_the_lead_being_left():
  c = Ctrl(regen=False, lead=_gaining_lead())
  _lc(c)
  r = _follow(c)
  assert r.bp_long_used and r.gas == pytest.approx(0.4)      # the planner's request passes (it carries the shorter gap)


def test_every_lane_change_state_that_counts_and_not_the_others():
  for state, lifted in (('preLaneChange', True), ('laneChangeStarting', True), ('laneChangeFinishing', True), ('off', False)):
    c = Ctrl(regen=False, lead=_gaining_lead())
    _lc(c, state=state)
    assert (_follow(c).gas > 0.0) == lifted, state


def test_blind_spot_on_the_lane_change_side_keeps_the_cap():
  c = Ctrl(regen=False, lead=_gaining_lead())
  _lc(c, direction='left')
  assert _follow(c, left=True).gas == pytest.approx(0.0)
  c = Ctrl(regen=False, lead=_gaining_lead())
  _lc(c, direction='left')
  assert _follow(c, right=True).gas == pytest.approx(0.4)    # the other side doesn't matter
  c = Ctrl(regen=False, lead=_gaining_lead())
  _lc(c, direction='none')
  assert _follow(c, right=True).gas == pytest.approx(0.0)    # unknown direction: either side blocks


def test_a_close_or_fast_closing_lead_keeps_the_cap():
  for lead in (_gaining_lead(d=20.0), _gaining_lead(d=33.0, v_rel=-9.0, v_lead=18.0)):      # < 1 s ahead, TTC ~3.7 s
    c = Ctrl(regen=False, lead=lead)
    _lc(c)
    assert _follow(c).gas == pytest.approx(0.0)


def test_a_vision_only_lead_keeps_the_cap_and_the_missing_modelv2_does_not_crash():
  c = Ctrl(regen=False, lead=_gaining_lead())
  _lc(c, radar=False)
  assert _follow(c).gas == pytest.approx(0.0)
  c = Ctrl(regen=False, lead=_gaining_lead())
  c.lane_change_close_gap_UI = True                          # no modelV2 in the SubMaster at all
  assert _follow(c).gas == pytest.approx(0.0)


def test_the_planners_other_gates_apply_here_too():
  # the planner and the car share lane_change_gate.close_gap_ok, so a braking lead or a low speed cancels both
  c = Ctrl(regen=False, lead=_gaining_lead())
  _lc(c, lead_accel=-1.5)
  assert _follow(c).gas == pytest.approx(0.0)
  from opendbc.sunnypilot.car.ford.lane_change_gate import MIN_SPEED, close_gap_ok
  ok = dict(state='laneChangeStarting', direction='left', left_blindspot=False, right_blindspot=False, v_ego=27.0,
            lead_present=True, lead_radar=True, lead_brake=0.0, standstill=False)
  assert close_gap_ok(**ok)
  assert not close_gap_ok(**{**ok, 'v_ego': MIN_SPEED - 0.1})
  assert not close_gap_ok(**{**ok, 'standstill': True})


def test_lane_change_does_not_change_the_slow_lead_hand_back_rule():
  c = Ctrl(regen=False, lead=_gaining_lead(v_lead=12.0, v_rel=-15.0, d=60.0))   # a 27 mph lead: the planner owns it
  _lc(c)
  assert not _follow(c).bp_long_used


# ---- a BluePilot param the running params library doesn't know must never crash card (routes 53a/53b) ----

class _StaleParams:
  """A params library built before the BP keys existed: card keeps the library the manager started with."""

  def __init__(self, unknown, values=None):
    self.unknown, self.values = set(unknown), values or {}

  def get_bool(self, key, block=False):
    if key in self.unknown:
      from openpilot.common.params import UnknownKeyName
      raise UnknownKeyName(key.encode())
    return self.values.get(key, False)


def test_unknown_bp_keys_keep_their_defaults_and_do_not_raise():
  c = Ctrl()
  c.update_long_params(_StaleParams({'BPLaunchBoost', 'BPLaneChangeCloseGap'}, {'BPLongRegenBlend': True}))   # must not raise
  assert c.launch_boost_UI is True and c.lane_change_close_gap_UI is False      # the declared defaults
  assert c.regen_blend_UI is True                                                # known keys still read


def test_known_bp_keys_follow_the_param():
  c = Ctrl()
  c.update_long_params(_StaleParams(set(), {'BPLaunchBoost': False, 'BPLaneChangeCloseGap': True}))
  assert c.launch_boost_UI is False and c.lane_change_close_gap_UI is True


def test_the_real_exception_is_not_a_keyerror():
  from openpilot.common.params import UnknownKeyName
  assert not issubclass(UnknownKeyName, KeyError)


# ---- regen -> friction handover ramp (routes 5e4-5e6: the brakes bit 0.5-1.4 m/s^2 harder than asked at flag-on) ----

from opendbc.sunnypilot.car.ford.longitudinal_ext import FRICTION_RAMP_MAX_REQUEST, FRICTION_RAMP_STEP  # noqa: E402


def _step_a(c, accel, a_ego, v_ego=15.0):
  return c.update(cc(True, accel), cs(v_ego, a_ego=a_ego), accel, accel, 0.0, v_ego * 2.23694, False, 0.0)


def _handover(c, request=-2.0, a_ego=-0.5, frames=60):
  for _ in range(10):
    assert not _step_a(c, -0.3, -0.3).brake_actuate          # regen only
  return [_step_a(c, request, a_ego) for _ in range(frames)]


def test_handover_ramps_from_the_delivered_decel_to_the_request():
  c = Ctrl(regen=True)
  rs = _handover(c)
  assert all(r.brake_actuate for r in rs)
  sent = [r.accel for r in rs]
  assert sent[0] == pytest.approx(-0.5 - FRICTION_RAMP_STEP)
  assert all(b - a == pytest.approx(-FRICTION_RAMP_STEP) for a, b in zip(sent[:20], sent[1:20], strict=False))
  assert sent[-1] == -2.0 and min(sent) == -2.0               # reaches the request, never deeper


def test_handover_ends_when_the_planner_eases_off():
  c = Ctrl(regen=True)
  _handover(c, frames=5)
  r = _step_a(c, -0.7, -0.6)
  assert r.accel == -0.7 and c.friction_ramp is None


def test_no_ramp_for_a_deep_request():
  c = Ctrl(regen=True)
  rs = _handover(c, request=FRICTION_RAMP_MAX_REQUEST - 0.2)
  assert rs[0].accel == FRICTION_RAMP_MAX_REQUEST - 0.2


@pytest.mark.parametrize('d_rel,v_rel', [(12.0, -1.0),    # 0.8 s headway
                                         (30.0, -10.0)])  # 3 s to impact
def test_no_ramp_when_the_lead_is_urgent(d_rel, v_rel):
  c = Ctrl(regen=True)
  _set_lead(c, SimpleNamespace(present=True, dRel=d_rel, vRel=v_rel, vLead=15.0 + v_rel, radar=True, aLeadK=0.0))
  rs = _handover(c)
  assert rs[0].accel == -2.0


def test_no_ramp_when_regen_blend_is_off():
  c = Ctrl(regen=False)
  r = _step_a(c, -2.0, -0.5)
  assert r.brake_actuate and r.accel == -2.0


# ---- launch hand-off (route 5f5 t=789-793, 14:47:37): the car broke away after 1.75 s on the boost, jumped to 1.3 m/s^2,
#      controlsd's PID went negative against the planner's +0.2 and the friction brakes came back on while rolling ----

from opendbc.sunnypilot.car.ford.longitudinal_ext import LAUNCH_TAIL_FRAMES, LAUNCH_TAIL_SPEED  # noqa: E402


def _plan(c, a_target):
  c.sm['longitudinalPlan'] = SimpleNamespace(aTarget=a_target)
  c.sm.valid['longitudinalPlan'] = True


def _launched(c, plan=0.2):
  """Hold, release and boost until the car is just rolling (boost still on)."""
  _hold_at_stop(c)
  _plan(c, plan)
  _release(c, plan)
  assert c.launch_frames_left > 0
  return c


def _pid(c, raw_request, v_ego, plan=0.2, accel=None):
  """One scan where the planner asks `plan` but controlsd's PID outputs `raw_request` (and the rate limiter lags)."""
  _plan(c, plan)
  a = raw_request if accel is None else accel
  return c.update(cc(True, raw_request), cs(v_ego, a_ego=1.2), a, a, 0.0, v_ego * 2.23694, False, 0.0)


def test_boost_survives_the_pid_swinging_negative_after_breakaway():
  c = _launched(Ctrl(regen=True))
  r = _pid(c, -0.4, v_ego=0.4)                          # rolling slowly, PID negative, planner still +0.2
  assert r.accel == pytest.approx(LAUNCH_ACCEL) and not r.brake_actuate
  assert c.launch_frames_left > 0


def test_boost_still_ends_when_the_planner_itself_stops_asking_to_go():
  c = _launched(Ctrl(regen=True))
  r = _pid(c, -0.4, v_ego=0.4, plan=-0.3)
  assert c.launch_frames_left == 0 and r.accel == pytest.approx(-0.3 - 0.1) or r.accel < 0


def test_boost_waits_long_enough_for_a_slow_breakaway():
  c = _launched(Ctrl(regen=True))
  for _ in range(LAUNCH_MAX_FRAMES - LAUNCH_CONFIRM_FRAMES - 5):
    r = _pid(c, 0.2, v_ego=0.0)
  assert r.accel == pytest.approx(LAUNCH_ACCEL)         # was 2 s before; 5f5 took 1.75 s to move


def test_tail_keeps_the_pid_overshoot_from_braking():
  c = _launched(Ctrl(regen=True))
  _pid(c, 0.2, v_ego=LAUNCH_END_SPEED + 0.1)            # boost ends, tail starts
  assert c.launch_tail_frames > 0
  for v in (1.2, 1.4, 1.6):
    r = _pid(c, -0.42, v_ego=v)                         # the PID swing from the log
    assert not r.brake_actuate and r.accel >= 0.0 and r.gas >= 0.0


def test_tail_does_not_override_a_planner_that_brakes():
  c = _launched(Ctrl(regen=True))
  _pid(c, 0.2, v_ego=LAUNCH_END_SPEED + 0.1)
  r = _pid(c, -0.8, v_ego=1.3, plan=-0.5)
  assert r.accel < 0 and c.launch_tail_frames == 0


def test_tail_does_not_hold_back_braking_for_a_closing_lead():
  c = _launched(Ctrl(regen=True, lead=SimpleNamespace(present=True, dRel=12.0, vRel=-1.0, vLead=0.3)))
  _pid(c, 0.2, v_ego=LAUNCH_END_SPEED + 0.1)
  r = _pid(c, -0.9, v_ego=1.3)
  assert r.accel < -0.5


def test_tail_ends_by_speed_and_by_time():
  c = _launched(Ctrl(regen=True))
  _pid(c, 0.2, v_ego=LAUNCH_END_SPEED + 0.1)
  _pid(c, -0.4, v_ego=LAUNCH_TAIL_SPEED + 0.1)
  assert c.launch_tail_frames == 0
  c = _launched(Ctrl(regen=True))
  _pid(c, 0.2, v_ego=LAUNCH_END_SPEED + 0.1)
  for _ in range(LAUNCH_TAIL_FRAMES + 2):
    r = _pid(c, -0.4, v_ego=1.5)
  assert r.accel == pytest.approx(-0.4)


def test_no_tail_without_the_plan_or_with_the_toggle_off():
  c = Ctrl(regen=True)
  _hold_at_stop(c)
  _release(c, 0.2)
  r = step(c, -0.4, v_ego=1.3)                          # no longitudinalPlan available: stock behavior
  assert c.launch_tail_frames == 0 and r.accel == pytest.approx(-0.4)
  c = Ctrl(regen=True)
  c.launch_boost_UI = False
  c.launch_tail_frames = 50
  _plan(c, 0.2)
  assert _pid(c, -0.4, v_ego=1.3).accel == pytest.approx(-0.4)
