"""BluePilot: the regen -> friction handover ramp through the real CarController (long_harness).

The ramp's output must not feed back into the carcontroller's rate limiter or the brake flag decision: it did
(080838037), and the flag toggled on/off while the ramped value sat above the flag-off threshold.
"""
import numpy as np
import pytest

from opendbc.sunnypilot.car.ford.tests import long_harness as H


def _run(request, v_ego=20.0, car_no_regen=False, deep=True, seconds=6.0):
  params = {'BPLongRegenBlend': True, 'disable_BP_long_UI': False, 'disable_downhill_comp_UI': True,
            H.DEEP_REGEN: deep, H.CAR_NO_REGEN: car_no_regen}
  n = int(seconds / H.DT)
  frames = [H.Frame(accel=-0.2 if i < 200 else request, v_ego=v_ego) for i in range(n)]
  acc, _ = H.run_scenario(H.Scenario('handover', params, frames))
  d = H.decode(acc)
  return d['AccBrkDecel_B_Rq'].astype(int), d['AccBrkTot_A_Rq']


def _flag_ons(flag):
  return int(np.sum(np.diff(flag) == 1))


@pytest.mark.parametrize('request_', [-1.8, -2.5])
def test_the_flag_turns_on_once_and_stays_on_through_the_ramp(request_):
  flag, brk = _run(request_)
  assert _flag_ons(flag) == 1
  on = int(np.argmax(flag == 1))
  assert flag[on:].all()
  assert brk[-1] == pytest.approx(request_, abs=0.02)


def test_the_brake_request_is_ramped_in():
  flag, brk = _run(-2.5)
  on = int(np.argmax(flag == 1))
  steps = np.diff(brk[on:on + 10])
  assert np.all(steps > -0.12)                 # 0.05 m/s^2 per scan, never a step to the request
  assert np.all(steps <= 0.01)                 # and it only deepens


def test_the_no_regen_backup_latches_the_brakes():
  flag, brk = _run(-0.8, car_no_regen=True, deep=False, seconds=10.0)
  on = int(np.argmax(flag == 1))
  assert flag.any() and _flag_ons(flag) == 1 and flag[on:].all()
  assert brk[-1] == pytest.approx(-0.8, abs=0.02)
