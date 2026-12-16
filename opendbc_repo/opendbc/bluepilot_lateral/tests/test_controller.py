import math
import unittest

from ...car.ford.values import CAR
from ..core import carcontroller_ext, limits, strategy
from ..core.values_ext import ford_safety_param
from ..core.limits import DT_CTRL, INIT_HOLD
from ..host_types import LateralController, LateralInputs, PscmState, RequestState, SupportLevel
from ..layer.lateral import INIT_HOLD_FRAMES
from .harness import (
  CURVATURE_ONLY, EXPLORER, F150_2021, F150_2021_BA, F150_BC_CB, MACHE_2021, LX6C, MAVERICK, UNKNOWN, car_control, car_params, car_state, controller,
  CLASSIC, FIRMWARE, decode, firmware_bits, pscm_status, table,
)

MODE, CURVATURE, PATH_ANGLE = "LatCtl_D2_Rq", "LatCtlCurv_No_Actl", "LatCtlPath_An_Actl"


def run(bp, n, curvature=0.004, v_ego=20., status=None, lat_active=True):
  """n steering frames; the decoded frames."""
  frames = []
  for _ in range(n):
    msgs, _ = bp.step_lateral(car_control(lat_active, curvature), car_state(v_ego, -curvature * v_ego, status))
    frames.append(decode(msgs[0]))
  return frames


class TestCurvatureSignalMost(unittest.TestCase):
  def test_bc_cb_carries_a_curve_in_path_angle_past_its_most_curvature_signal(self):
    """BC + CB's curvature signal stays at or under its curve's most (202 steps, 0.00404 1/m), so its module's preview
    time never falls to its step; a tighter curve goes into path angle. Other rows send the curvature as before."""
    most = limits.GAIN_CURVES[10].curvature_max_can
    self.assertEqual(most, 202)
    bp = controller(module=F150_BC_CB, path_angle=None)
    frames = run(bp, 200, curvature=0.02, v_ego=8., status=pscm_status(PscmState.active))
    self.assertLessEqual(max(abs(f[CURVATURE]) for f in frames), most / limits.CURVATURE_TO_CAN + 1e-9)
    self.assertAlmostEqual(abs(frames[-1][CURVATURE]), most / limits.CURVATURE_TO_CAN)
    self.assertGreater(abs(frames[-1][PATH_ANGLE]), 0.1)
    bd = controller(module=F150_2021, path_angle=None)
    self.assertGreater(max(abs(f[CURVATURE]) for f in run(bd, 200, curvature=0.02, v_ego=8., status=pscm_status(PscmState.active))),
                       most / limits.CURVATURE_TO_CAN)


class TestRequest(unittest.TestCase):
  """Ask the steering module only while it can take a request (core/request.py)."""

  def test_never_asks_through_unavailable(self):
    """A module configured for hands-free driving stays Unavailable for as long as a request keeps
    arriving after a fault. Before: the request followed openpilot alone, so the truck recovered only
    because openpilot raised a steering fault and stopped asking."""
    bp = controller()
    self.assertTrue(all(f[MODE] == 1 for f in run(bp, 20, status=pscm_status(PscmState.active))))
    for state in (PscmState.unavailable, PscmState.ramp_out, PscmState.denied, 5, 6, 7):
      frames = run(bp, 5, status=pscm_status(state))
      self.assertTrue(all(f[MODE] == 0 and f[CURVATURE] == 0 and f[PATH_ANGLE] == 0 for f in frames), state)
    # Available again: ask, and ramp from zero
    frames = run(bp, 2, status=pscm_status(PscmState.available))
    self.assertEqual(frames[0][MODE], 1)
    self.assertLessEqual(abs(frames[0][CURVATURE]), limits.MAX_LATERAL_JERK / 400 * limits.STEER_DT + 2e-5)

  def test_request_states(self):
    bp = controller()
    for status, allowed, lat_active, expected in (
      (pscm_status(PscmState.available), True, False, RequestState.off),
      (pscm_status(PscmState.available), True, True, RequestState.requesting),
      (pscm_status(PscmState.active), True, True, RequestState.active),
      (pscm_status(PscmState.unavailable), True, True, RequestState.waiting_pscm),
      (pscm_status(PscmState.ramp_out), True, True, RequestState.waiting_pscm),
      (pscm_status(PscmState.denied), True, True, RequestState.denied),
      (pscm_status(PscmState.active), False, True, RequestState.waiting_panda),
      (None, True, True, RequestState.requesting),  # a car that doesn't report its status (CAN)
    ):
      bp.update(LateralInputs(pandaLateralAllowed=allowed))
      run(bp, 1, status=status, lat_active=lat_active)
      self.assertEqual(bp.status().requestState, expected)

  def test_panda_not_allowing_sends_the_inactive_frame(self):
    bp = controller()
    run(bp, 20, status=pscm_status(PscmState.active))
    bp.update(LateralInputs(pandaLateralAllowed=False))
    self.assertTrue(all(f[MODE] == 0 and f[CURVATURE] == 0 for f in run(bp, 5, status=pscm_status(PscmState.active))))
    self.assertEqual((bp.last_curvature, bp.last_path_angle), (0, 0))

  def test_steers_within_a_quarter_second_of_the_safety_mode(self):
    # fail-first: 2.06 s before: from the first panda state in the car's mode the controller asks to
    # steer as soon as the panda's 0.15 s hold, a steering period and a frame are over (0.21 s)
    bp = controller()
    run(bp, 20, status=pscm_status(PscmState.active))
    bp.update(LateralInputs(pandaCarSafety=False))
    frames = 0
    while not bp.panda_lateral_allowed and frames < 1000:
      bp.update(LateralInputs())
      frames += 1
    self.assertLessEqual(frames * DT_CTRL, 0.25)

  def test_waits_out_the_pandas_hold_after_its_safety_mode_is_set(self):
    bp = controller()
    run(bp, 20, status=pscm_status(PscmState.active))
    bp.update(LateralInputs(pandaCarSafety=False))  # a panda in another mode, or none current: the mode is set after
    self.assertFalse(bp.panda_lateral_allowed)
    for _ in range(INIT_HOLD_FRAMES - 1):  # from the first state in the car's mode, the panda's hold
      bp.update(LateralInputs())
      self.assertFalse(bp.panda_lateral_allowed)
    self.assertTrue(all(f[MODE] == 0 for f in run(bp, 5, status=pscm_status(PscmState.active))))
    bp.update(LateralInputs())
    self.assertTrue(bp.panda_lateral_allowed)
    self.assertGreaterEqual((INIT_HOLD_FRAMES - 1) * DT_CTRL, INIT_HOLD - 1e-9)
    run(bp, 1, status=pscm_status(PscmState.active))
    self.assertEqual(bp.status().requestState, RequestState.active)


class TestCommand(unittest.TestCase):
  def test_restarts_from_zero_after_an_inactive_frame(self):
    for module in (F150_2021, CURVATURE_ONLY):
      bp = controller(module=module)
      run(bp, 100)
      self.assertNotEqual(bp.last_curvature, 0)
      run(bp, 1, lat_active=False)
      self.assertEqual((bp.last_curvature, bp.last_path_angle), (0, 0))
      first = run(bp, 1)[0]
      step = limits.MAX_LATERAL_JERK / 400 * limits.STEER_DT
      self.assertLessEqual(abs(first[CURVATURE]), step + 2e-5, module)

  def test_no_row_is_bluepilots_own_lateral(self):
    """A module without a row, with firmware control on: BluePilot's own lateral (classic/) steers it, with its tuning
    at its defaults (curvature mode: no path offset, no curvature rate, Fast ramp), and the status says so beside the
    module's level."""
    for module in (UNKNOWN, None):
      bp = controller(module=module)
      self.assertIsNotNone(bp.classic)
      self.assertFalse(bp.active)  # firmware control doesn't steer it
      frames = run(bp, 400)
      self.assertTrue(all(f["LatCtlPathOffst_L_Actl"] == 0 and f["LatCtlCrv_NoRate2_Actl"] == 0 for f in frames))
      self.assertTrue(all(f["LatCtlRampType_D_Rq"] == 2 for f in frames if f[MODE] != 0))
      # bp-dev's predicted-curvature blend at its default 0.4, with no model frame (predicted 0): 0.6 of the request.
      # The wire's sign is the opposite
      self.assertAlmostEqual(-frames[-1][CURVATURE], 0.6 * 0.004, delta=2e-5)
      status = bp.status()
      self.assertEqual(status.supportLevel, SupportLevel.fallback)
      self.assertEqual(status.controller, LateralController.classic)
      self.assertTrue(status.active)

  def test_a_row_takes_the_request_as_it_is(self):
    """A row's module gets the request as it is, without comma's anti_overshoot: that filter is comma's stock code's,
    which steers every module without a row (values_ext.ford_safety_param)."""
    v, request = 25., 0.15 / 625.  # a request worth 0.15 m/s^2: inside one jerk step, so the panda's window doesn't hold it
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_F_150_MK14, CURVATURE_ONLY)):
      with self.subTest(car=car, module=module):
        bp = controller(car, module)
        frames = run(bp, 20, curvature=request, v_ego=v, status=pscm_status(PscmState.active))
        self.assertAlmostEqual(-frames[-1][CURVATURE], request, delta=1e-5)

  def test_level_ba_asks_for_ramp_type_3(self):
    bp = controller(module=F150_2021_BA)
    frames = run(bp, 200, status=pscm_status(PscmState.active))
    self.assertTrue(all(f["LatCtlRampType_D_Rq"] == 3 for f in frames if f[MODE] != 0))
    self.assertTrue(any(f[MODE] != 0 for f in frames))

  def test_a_disengage_carries_the_rows_ramp_type_and_a_restart_0(self):
    # the frame with request 0 sets the module's ramp-out after a disengage (BA 50 Nm/s on type 3 against 7 on 0,
    # the Explorer 9.8 on 2 against 2.5: confirmed); the one inactive frame of a restart sends 0
    for module, ramp_type in ((F150_2021_BA, 3), (EXPLORER, 2), (F150_2021, 0)):
      with self.subTest(module=module):
        bp = controller(module=module)
        run(bp, 100, status=pscm_status(PscmState.active))
        stop = run(bp, 20, lat_active=False, status=pscm_status(PscmState.active))
        self.assertTrue(all(f[MODE] == 0 and f["LatCtlRampType_D_Rq"] == ramp_type for f in stop))
        run(bp, 100, status=pscm_status(PscmState.active))
        bp._restart = True
        restart = run(bp, 1, status=pscm_status(PscmState.active))[0]
        self.assertEqual((restart[MODE], restart["LatCtlRampType_D_Rq"]), (0, 0))

  def test_row_without_a_preview_is_curvature_only_with_its_constants(self):
    bp = controller(module=CURVATURE_ONLY)
    frames = run(bp, 200)
    self.assertTrue(all(f[PATH_ANGLE] == 0 for f in frames))
    self.assertTrue(all(f["LatCtlRampType_D_Rq"] == 0 and f["LatCtlPrecision_D_Rq"] == 1 for f in frames))
    self.assertAlmostEqual(-frames[-1][CURVATURE], 0.004, delta=2e-5)

  def test_path_angle_is_off_until_the_rows_switch_is_on(self):
    """A row with a preview and its switch off: it steers by curvature alone, at comma's jerk limit as a
    row without one, with the row's own constants, and sends no path angle."""
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      with table(path_angle=False):
        # car init still sends the row's bound; the controller, not the panda, keeps path angle off here
        plan = strategy.match_car(car_params(car, module)).plan
        self.assertEqual(ford_safety_param(car_params(car, module), FIRMWARE), firmware_bits(plan.panda_bound))
      bp = controller(car, module, path_angle=False)
      self.assertFalse(bp.path_angle or bp.status().pathAngleEnabled)
      frames = [decode(bp.step_lateral(car_control(True, 0.004), car_state(12., -0.048))[0][0]) for _ in range(200)]
      self.assertTrue(all(f[PATH_ANGLE] == 0 for f in frames))
      self.assertTrue(all(f["LatCtlRampType_D_Rq"] == bp.row.ramp_type and f["LatCtlPrecision_D_Rq"] == 1 for f in frames))
      self.assertAlmostEqual(-frames[10][CURVATURE], 0.004, delta=2e-5)  # there in half a second: not held to the module's rate
      self.assertEqual(bp.status().supportLevel, SupportLevel.full)

  def test_path_angle_needs_the_switch_and_the_pandas_bit(self):
    """The switch on in the table: car init asks the panda for path angle on that row and no other,
    and the controller sends none unless the panda was told."""
    with table(path_angle=True):
      self.assertEqual(ford_safety_param(car_params(module=F150_2021), FIRMWARE),
                       firmware_bits(strategy.match_car(car_params(module=F150_2021)).plan.panda_bound))
      # a row without a preview: its bound, which has no curve
      plan = strategy.match_car(car_params(module=CURVATURE_ONLY)).plan
      self.assertEqual(ford_safety_param(car_params(module=CURVATURE_ONLY), FIRMWARE), firmware_bits(plan.panda_bound))
      self.assertEqual(limits.PANDA_BOUNDS[plan.panda_bound][0], 0)
      for module in (UNKNOWN, None):  # no row: BluePilot's own lateral and its check
        self.assertEqual(ford_safety_param(car_params(module=module), FIRMWARE), CLASSIC)
      self.assertEqual(ford_safety_param(car_params(module=F150_2021), {"disable_BP_lat_UI": "1"}), 0)
    bp = controller(module=F150_2021)
    self.assertTrue(bp.path_angle and bp.status().pathAngleEnabled)
    run(bp, 1)
    self.assertTrue(bp.status().pathAngleEnabled)
    bp = controller(module=F150_2021, bits=firmware_bits(0))
    self.assertFalse(bp.path_angle)
    self.assertTrue(all(f[PATH_ANGLE] == 0 for f in run(bp, 100, v_ego=12.)))

  def test_the_table_as_built_sends_path_angle_on_its_switched_on_rows_only(self):
    """Every row of the table as built, on a car of its own: every row BluePilot steers sends its bound at car init;
    one whose switch is on gets its module's gain curve from the panda's bound and sends path angle in a town-speed
    curve entry; every other row, and the fallback, gets no curve and no path angle."""
    cars = {"F-150 Lightning": CAR.FORD_F_150_LIGHTNING_MK1, "Explorer 2020-24": CAR.FORD_EXPLORER_MK6,
            "Ranger 2024-25": CAR.FORD_RANGER_MK2, "Maverick 2022-24": CAR.FORD_MAVERICK_MK1,
            "Corsair, Escape and Bronco Sport 2020-22": CAR.FORD_ESCAPE_MK4, "Mustang Mach-E 2021-22": CAR.FORD_MUSTANG_MACH_E_MK1,
            "Aviator 2020-24": CAR.FORD_EXPLORER_MK6, "Corsair 2023-24": CAR.FORD_ESCAPE_MK4_5,
            "Escape 2023-24": CAR.FORD_ESCAPE_MK4_5}
    on = []
    for row in strategy.STRATEGY_TABLE:
      strategy_pn, data_file = row.modules[0]
      module = (strategy_pn, "ML34-14D007-EDL" if data_file == strategy.ANY_DATA_FILE else data_file)
      car = cars.get(row.vehicle, CAR.FORD_F_150_MK14)
      with self.subTest(row=row.vehicle):
        expected = firmware_bits(row.panda_bound)
        self.assertEqual(limits.PANDA_BOUNDS.get(row.panda_bound, (0, 0)), (row.panda_gain_curve, row.panda_limit))
        if row.level in (SupportLevel.fallback, SupportLevel.not_supported):
          expected = CLASSIC  # kept on the fallback, or not supported: BluePilot's own lateral (values_ext.ford_safety_param)
        self.assertEqual(ford_safety_param(car_params(car, module), FIRMWARE), expected)
        bp = controller(car, module, path_angle=None)
        self.assertIs(bp.match.row, row)
        self.assertEqual((bp.path_angle, bp.status().pathAngleEnabled), (row.uses_path_angle, row.uses_path_angle))
        self.assertEqual(bp.gain_curve, row.panda_gain_curve if row.uses_path_angle else 0)
        sent = [f[PATH_ANGLE] for f in run(bp, 60, curvature=0.01, v_ego=8.)]
        self.assertEqual(any(p != 0 for p in sent), row.uses_path_angle)
        if row.uses_path_angle:
          on.append(row.vehicle)
    self.assertEqual(len(on), 15)
    for module in (UNKNOWN, None):
      self.assertEqual(ford_safety_param(car_params(module=module), FIRMWARE), CLASSIC)

  def test_status_carries_the_rows_limit_for_the_planner(self):
    """The row's lateral acceleration limit at the car's speed, none on the fallback; the lag entry reads 0
    on every car (no row carries one)."""
    bp = controller(module=F150_2021)
    run(bp, 5, curvature=0.001, v_ego=100 / 3.6)
    self.assertEqual(bp.status().lag, 0.)
    # the bound names the row's own table to the panda on every host, so its cap at this speed is the row's 2.5
    self.assertEqual(bp.limit_table, bp.row.panda_limit)
    self.assertAlmostEqual(bp.status().lateralAccelLimit, 2.5)
    bp = controller(module=UNKNOWN)
    run(bp, 5, curvature=0.001, v_ego=100 / 3.6)
    self.assertEqual(bp.status().lag, 0.)

  def test_status_carries_the_modules_limit_from_the_frame_it_is_sent_in(self):
    """The module's limit status in the log: on CAN FD 0x3CC's, on the 2020-24 Explorer 0x417's (the car state's
    pscm_limit, which wins where it is set); -1 where the module reports none."""
    from types import SimpleNamespace
    bp = controller(module=F150_2021)
    run(bp, 2, status=pscm_status(PscmState.active, limit=2))
    self.assertEqual((bp.pscm_limit, bp.status().pscmLimit), (2, 2))
    bp = controller(car=CAR.FORD_EXPLORER_MK6, module=EXPLORER)
    run(bp, 2)
    self.assertEqual((bp.pscm_limit, bp.status().pscmLimit), (None, -1))
    for limit in (0, 1, 2, 3):
      CS = car_state(20., -0.004 * 20.)
      CS.pscm_limit = limit
      bp.step_lateral(car_control(True, 0.004), CS)
      self.assertEqual(bp.status().pscmLimit, limit)
    CS = SimpleNamespace(out=car_state().out, pscm_status=pscm_status(PscmState.active, limit=0), pscm_limit=3)
    bp.step_lateral(car_control(True, 0.004), CS)
    self.assertEqual(bp.status().pscmLimit, 3)

  def test_status_carries_the_modules_control_state_from_0x417(self):
    """The module's lane-centering status in the log where it is read from 0x417 (the 2020-24 Explorer): the car
    state's pscm_lc_state, which the LKA rule reads too. Fail-first: -1 on every sample of the two drives on main,
    because only the CAN FD status frame filled it. -1 where the module
    reports none; the request rule is unchanged (it still reads the CAN FD status frame alone)."""
    bp = controller(car=CAR.FORD_EXPLORER_MK6, module=EXPLORER)
    for lc_state in (PscmState.available, PscmState.active, PscmState.ramp_out):
      CS = car_state(20., -0.004 * 20.)
      CS.pscm_lc_state, CS.pscm_limit = int(lc_state), 0
      bp.step_lateral(car_control(True, 0.004), CS)
      self.assertEqual(bp.status().pscmState, lc_state)
      self.assertEqual(bp.status().requestState, RequestState.requesting)
    CS = car_state(20., -0.004 * 20.)
    CS.pscm_lc_state = None
    bp.step_lateral(car_control(True, 0.004), CS)
    self.assertEqual(bp.status().pscmState, -1)
    bp = controller(module=F150_2021)  # CAN FD: the status frame's, as before
    run(bp, 2, status=pscm_status(PscmState.active))
    self.assertEqual(bp.status().pscmState, PscmState.active)

  def test_the_modules_that_send_their_status_on_0x417(self):
    """By program (module_tables.LIMIT_STATUS_ON_0X417): the 2020-24 Explorer's L1MC-AL and M1MC-AC. The 2023
    Explorer's P1MC, CAN FD modules and no answer: no."""
    self.assertTrue(strategy.limit_status_on_0x417(car_params(CAR.FORD_EXPLORER_MK6, EXPLORER)))
    self.assertTrue(strategy.limit_status_on_0x417(car_params(CAR.FORD_EXPLORER_MK6, ("L1MC-14D003-AL", "MB5C-14D007-BA"))))
    for car, module in ((CAR.FORD_EXPLORER_MK6, ("P1MC-14D003-AA", "PB5C-14D007-NB")), (CAR.FORD_F_150_MK14, F150_2021),
                        (CAR.FORD_EXPLORER_MK6, None)):
      self.assertFalse(strategy.limit_status_on_0x417(car_params(car, module)), module)

  def test_a_row_without_a_limiter_reports_commas_cap(self):
    """LX6C-14D003-AL has no lateral acceleration limiter of its own: at every speed its row reports
    comma's cap on CAN, the limit the planner's curvature clip and the curve speed then plan with, where
    the Maverick's row reports its module's 2.3 m/s^2."""
    for v_kph in (30., 60., 100., 130.):
      bp = controller(CAR.FORD_ESCAPE_MK4, LX6C)
      self.assertEqual(bp.match.level, SupportLevel.full)
      run(bp, 5, curvature=0.001, v_ego=v_kph / 3.6)
      self.assertAlmostEqual(bp.status().lateralAccelLimit, limits.MAX_LATERAL_ACCEL, msg=v_kph)
    bp = controller(CAR.FORD_MAVERICK_MK1, ("NZ6C-14D003-AL", "NZ6C-14D007-ABD"))
    run(bp, 5, curvature=0.001, v_ego=60 / 3.6)
    self.assertAlmostEqual(bp.status().lateralAccelLimit, 2.3, delta=1e-4)  # 2.3000488, its calibration's 1/8192 step

  def test_path_angle_carries_the_fast_part_and_hands_over_to_curvature(self):
    """On a row with a preview the curvature signal moves at the module's own rate, the path angle
    carries the rest at once, and in the steady curve everything is on curvature again."""
    bp = controller(module=F150_2021)
    row = bp.row
    frames = run(bp, 400, curvature=0.004, v_ego=12.)
    curvature = [-f[CURVATURE] for f in frames]
    path_angle = [-f[PATH_ANGLE] for f in frames]
    rate = row.curvature_rate * limits.STEER_DT
    self.assertTrue(all(b - a <= rate + 2e-5 for a, b in zip(curvature, curvature[1:], strict=False)))
    self.assertGreater(max(path_angle), 0.01)            # it took up the request the curvature rate held back
    self.assertGreater(curvature[-1], 0.004 - 4e-5)      # and curvature has it all in the end
    self.assertAlmostEqual(path_angle[-1], 0., delta=1e-3)
    # what the module is asked to steer for arrives sooner than curvature alone would bring it
    assert row.preview is not None
    k2 = row.preview.path_angle_gain(12., row.preview.preview_time(0., row.precision))
    asked_after_1s = curvature[19] + k2 * path_angle[19]
    self.assertGreater(asked_after_1s, 1.3 * 20 * rate)

  def test_the_preview_time_starts_where_the_modules_does(self):
    """The 2020-24 Explorer's preview time is 0 when the module starts and rises at 0.2 s/s, so for about 25 s it
    previews its lower distance (85 m) at every speed, where its gain is 0.0475: at 100 km/h 1.6 times the 0.0293 of
    its T max (confirmed). The controller's copy starts at 0 when the build starts, which
    is at or after the module starts, and rises at that rate whether or not it steers, so its gain is never under
    the module's. The 2021-23 F-150's, the 2022-24 Maverick's and LX6C's modules load T max at start (confirmed; the
    last two from power-up): there it starts at T max."""
    bp = controller(CAR.FORD_EXPLORER_MK6, EXPLORER)
    assert bp.row.preview is not None
    self.assertEqual(bp.preview_time, 0.)
    self.assertAlmostEqual(bp.row.preview.path_angle_gain(100 / 3.6, bp.preview_time), 0.0475, places=4)
    run(bp, 100, curvature=0., v_ego=100 / 3.6, lat_active=False)  # 5 s, not steering
    self.assertAlmostEqual(bp.preview_time, 100 * limits.STEER_DT * 0.2)
    run(bp, 400, curvature=0., v_ego=100 / 3.6)  # 20 s more, steering
    self.assertAlmostEqual(bp.preview_time, 5.)
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_MAVERICK_MK1, MAVERICK), (CAR.FORD_ESCAPE_MK4, LX6C)):
      bp = controller(car, module)
      assert bp.row.preview is not None
      self.assertEqual(bp.preview_time, bp.row.preview.t_max, module)

  def test_the_mach_e_2021_22_row_leaves_the_modules_other_preview_terms_at_zero(self):
    """The 2021-22 Mach-E's module (LJ9C) shortens its T for three things its row's preview leaves out (confirmed): a
    path offset over 0.1 m (5 s per meter and a rate term), and 0.15 s while it
    follows the camera's lane-keeping request (0x3CA LkaActvStats_D2_Req 1 or 6). The build sends no
    path offset and no curvature rate, and its 0x3CA carries no lane-keeping request (comma's panda refuses one and
    blocks the camera's), so the module's T is the row's. Here: an AMA car on its own curve (the eighth, through its
    bound, 11), its T at start the module's 3.5 s floor (confirmed), path angle sent into a town-speed curve
    and a highway one, offset and rate always 0."""
    bp = controller(CAR.FORD_MUSTANG_MACH_E_MK1, MACHE_2021, path_angle=None)
    assert bp.match.row is not None and bp.row.preview is not None
    self.assertEqual((bp.match.row.vehicle, bp.match.level), ("Mustang Mach-E 2021-22", SupportLevel.full))
    self.assertEqual((bp.bound, bp.path_angle, bp.gain_curve, bp.limit_table, bp.preview_time), (11, True, 8, 3, 3.5))
    frames = run(bp, 200, curvature=0.01, v_ego=8.) + run(bp, 200, curvature=0.002, v_ego=30.)
    self.assertTrue(any(f[PATH_ANGLE] != 0 for f in frames))
    self.assertTrue(all(f["LatCtlPathOffst_L_Actl"] == 0 and f["LatCtlCrv_NoRate2_Actl"] == 0 for f in frames))
    self.assertGreaterEqual(bp.preview_time, bp.row.preview.t_min)

  def test_curvature_moves_at_the_rows_rate_and_no_faster(self):
    """With path angle on, the design rests on the module's copy of the curvature signal being ours.
    The row's rate is 7.5 wire steps a frame; rounding each frame's target sent 8, 7 % faster than
    the module moves its copy."""
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      bp = controller(car, module)
      per_frame = bp.row.curvature_rate * limits.STEER_DT * limits.CURVATURE_TO_CAN
      sent = []
      for _ in range(41):
        bp.step_lateral(car_control(True, 0.012), car_state(8.3, 0.))
        sent.append(bp.last_curvature)
      for frames in range(1, 41):
        self.assertLessEqual(sent[frames] - sent[0], frames * per_frame + 0.5, (module, frames))
      self.assertGreaterEqual(sent[40] - sent[0], 40 * per_frame - 0.5)

  def _path_angle(self, bp, frames, request, v_ego=4., pressed=False):
    for _ in range(frames):
      bp.step_lateral(car_control(True, request), car_state(v_ego, 0., steering_pressed=pressed))
    return bp.last_path_angle / limits.PATH_ANGLE_TO_CAN

  def test_a_tight_slow_turn_is_asked_of_the_module(self):
    """A steady 25 m turn at 15 km/h asks for more than the curvature signal carries (0.02 1/m). The
    rest is path angle, held to what its rate takes back in PATH_ANGLE_UNWIND_TIME. At 1 s that held the
    module to 0.868 of the request; from 2 s it gets all of it."""
    bp = controller(module=F150_2021, path_angle=None)
    request, v = 1 / 25, 15 / 3.6
    for _ in range(160):  # 8 s
      _, asked = bp.step_lateral(car_control(True, request), car_state(v, 0., pscm_status(PscmState.active)))
    self.assertGreaterEqual(asked / request, 0.95)

  def test_path_angle_adds_no_more_than_a_second_of_its_rate(self):
    """A request far beyond what the curvature signal carries, at walking speed: the path angle stops
    at what its rate takes back in PATH_ANGLE_UNWIND_TIME, not at the signal's 0.5 rad."""
    bp = controller(module=F150_2021)
    held = bp.row.path_angle_rate * carcontroller_ext.PATH_ANGLE_UNWIND_TIME
    self.assertAlmostEqual(self._path_angle(bp, 400, 0.08), held, delta=0.0005)
    # and it is back at zero that long after the request is what curvature carries
    frames = round(carcontroller_ext.PATH_ANGLE_UNWIND_TIME / limits.STEER_DT) + 1
    self.assertEqual(self._path_angle(bp, frames, bp.last_curvature / limits.CURVATURE_TO_CAN), 0.)

  def test_no_path_angle_is_built_while_the_driver_steers(self):
    """A turn the driver makes by hand with lateral control engaged: the path angle stays at zero, and
    one that was there falls at its rate, whatever the request."""
    bp = controller(module=F150_2021)
    self.assertEqual(self._path_angle(bp, 100, 0.08, pressed=True), 0.)
    built = self._path_angle(bp, 100, 0.08)
    self.assertGreater(built, 0.05)
    one_frame = bp.row.path_angle_rate * limits.STEER_DT
    self.assertAlmostEqual(self._path_angle(bp, 1, 0.08, pressed=True), built - one_frame)
    # all of it gone in the time its rate takes back what it may add
    self.assertEqual(self._path_angle(bp, round(carcontroller_ext.PATH_ANGLE_UNWIND_TIME / limits.STEER_DT) + 1, 0.08, pressed=True), 0.)

  def test_path_angle_takes_back_what_the_curvature_signal_still_holds(self):
    """After the turn the curvature signal needs seconds to come back at the module's rate. The path
    angle goes the other way for exactly the difference, hands on or off, never past no command at
    all while the driver steers, and by more than a second of its rate."""
    for pressed in (False, True):
      bp = controller(module=F150_2021)
      self._path_angle(bp, 200, 0.08, pressed=True)
      self.assertEqual(bp.last_curvature, limits.CURVATURE_MAX_CAN)
      commanded = 0.
      for _ in range(30):
        _, commanded = bp.step_lateral(car_control(True, -0.01), car_state(4., 0., steering_pressed=pressed))
      self.assertLess(bp.last_path_angle / limits.PATH_ANGLE_TO_CAN, -bp.row.path_angle_rate * 1.0)
      if pressed:
        self.assertAlmostEqual(commanded, 0., delta=2e-4)    # no further: the request's side is the driver's
      else:
        self.assertLess(commanded, -0.002)                    # hands off, on toward the request

  def test_path_angle_carries_what_curvature_cant_in_whole_steps(self):
    """No dead band: path angle takes any part of the request the curvature's rate can't carry this
    frame, rounded to whole wire steps."""
    bp = controller(module=F150_2021)
    step = bp.row.curvature_rate * limits.STEER_DT
    assert bp.row.preview is not None
    gain = bp.row.preview.path_angle_gain(20., bp.row.preview.preview_time(0., 1))
    one_step_of_path_angle = gain / limits.PATH_ANGLE_TO_CAN
    for beyond, expected in ((0.4 * one_step_of_path_angle, 0), (0.9 * one_step_of_path_angle, 1), (3.2 * one_step_of_path_angle, 3)):
      bp = controller(module=F150_2021)
      bp.step_lateral(car_control(True, 0.), car_state(20., 0.))  # engaged at zero (BD's first frame is taken whole)
      bp.step_lateral(car_control(True, step + beyond), car_state(20., 0.))
      self.assertEqual(bp.last_path_angle, expected)

  def test_engaging_moves_at_the_modules_rate(self):
    """Engaging in a curve, on every row with path angle, with and without the module's status. On a row whose module
    takes the first frame after an inactive one whole (BD here: confirmed, StrategyRow.takes_frame_at_once) the first
    frame carries the request as far as the panda's window allows, a jerk step from zero (quick engage; the panda's check has
    no rate rule on the wire); on the others the curvature signal moves at the row's rate from the first frame, as the
    module itself does there. From the second frame the row's rate on every row."""
    v, request = 8.3, 0.012
    jerk_step = limits.MAX_LATERAL_JERK / (v * v) * limits.STEER_DT * limits.CURVATURE_TO_CAN
    for car, module, status in ((CAR.FORD_F_150_MK14, F150_2021, pscm_status(PscmState.available)), (CAR.FORD_ESCAPE_MK4, LX6C, None),
                                (CAR.FORD_EXPLORER_MK6, EXPLORER, None), (CAR.FORD_MAVERICK_MK1, MAVERICK, None)):
      bp = controller(car, module)
      row_step = bp.row.curvature_rate * limits.STEER_DT * limits.CURVATURE_TO_CAN
      bp.step_lateral(car_control(True, request), car_state(v, 0., status))
      first = bp.last_curvature
      if bp.row.takes_frame_at_once:
        self.assertGreaterEqual(first, math.floor(jerk_step) - 1, module)
        self.assertLessEqual(first, jerk_step + 1, module)
      else:
        self.assertLessEqual(first, row_step + 0.5, module)
        self.assertGreater(bp.last_path_angle, 0, module)
      bp.step_lateral(car_control(True, request), car_state(v, 0., pscm_status(PscmState.active) if status else None))
      self.assertLessEqual(bp.last_curvature - first, row_step + 0.5, module)

  def test_request_is_held_to_the_lateral_acceleration_the_module_gives(self):
    bp = controller(module=F150_2021)
    v = 34.  # 122 km/h: the module gives 2.5 m/s^2 at 100 km/h falling to 2.2 at 130, the panda's cap is 2.41
    run(bp, 600, curvature=0.01, v_ego=v)
    status = bp.status()
    self.assertLess(status.lateralAccelLimit, 2.5)
    self.assertAlmostEqual(status.commandedCurvature * v * v, status.lateralAccelLimit, delta=0.05)

  def test_a_sharp_curve_entry_gets_the_path_angle_it_asks_for(self):
    """A curve entry at 45 and 60 km/h, 0 to 2.4 m/s^2 in 0.7 s, just inside the panda's lateral jerk:
    the panda's window, at the module's own gain with its 10 % margin, sends at least 95 % of the path angle asked for. With
    one gain over every module it sent 86-92 % on the F-150. Not the
    Maverick: its curvature rate carries nearly all of it, and its few path angle frames are held by the
    bound at its shortest preview, which is longer than its preview there."""
    from unittest import mock
    from ...car.ford.values import CAR as C
    for car, module in ((C.FORD_F_150_MK14, F150_2021), (C.FORD_EXPLORER_MK6, EXPLORER), (C.FORD_ESCAPE_MK4, LX6C)):
      for kph in (45., 60.):
        bp = controller(car, module, path_angle=None)
        asked = sent = 0.

        def fit(curvature, path_angle, w, path_angle_on=True, fit_path=carcontroller_ext.fit_path):
          nonlocal asked, sent
          command = fit_path(curvature, path_angle, w, path_angle_on)
          if abs(path_angle) >= 1:
            asked, sent = asked + abs(path_angle), sent + abs(command.path_angle)
          return command
        v = kph / 3.6
        curvature = 2.4 / v ** 2
        requests = [0.] * 20 + [curvature * (i + 1) / 14 for i in range(14)] + [curvature] * 60
        with mock.patch.object(carcontroller_ext, "fit_path", fit):
          for request in requests:
            bp.step_lateral(car_control(True, request), car_state(v, 0., pscm_status(PscmState.active) if bp.canfd else None))
        with self.subTest(module=module, kph=kph):
          self.assertGreater(asked, 100)
          self.assertGreaterEqual(sent / asked, 0.95)

  def test_a_restart_takes_one_inactive_frame(self):
    """After the panda refuses a frame the controller restarts with one inactive frame and then steers from zero: the
    panda keeps zero inside each range of the module's copies, so it needs no run of inactive frames, and neither it
    nor the controller drops the ranges (the module may not have read the inactive frame)."""
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER), (CAR.FORD_MAVERICK_MK1, MAVERICK)):
      with self.subTest(module=module):
        bp = controller(car, module, path_angle=None)
        bp.update(LateralInputs(pandaLateralAllowed=True))
        for _ in range(30):
          bp.step_lateral(car_control(True, 0.02), car_state(5., 0., pscm_status(PscmState.active)))
        self.assertNotEqual(bp.copies, limits.Copies())
        bp.update(LateralInputs(pandaLateralAllowed=True, safetyTxBlocked=1))  # the panda refused a frame
        modes = []
        for _ in range(2):
          msgs, _ = bp.step_lateral(car_control(True, 0.02), car_state(5., 0., pscm_status(PscmState.active)))
          d = decode(msgs[0])
          modes.append(d[MODE] if MODE in d else int(d["LatCtl_D_Rq"]))
          if modes[-1] == 0:
            self.assertGreater(bp.copies.curvature_high, 0.)  # still where the module may be
        self.assertEqual(modes, [0, 1])  # the restart's inactive frame, then steering from zero
        # quick engage on a restart too where the module takes that frame whole: up to the panda's jerk step from zero
        # (359 steps at 5 m/s); elsewhere one step of the module's rate
        jerk_step = limits.MAX_LATERAL_JERK / 25. * limits.STEER_DT * limits.CURVATURE_TO_CAN
        self.assertLessEqual(abs(bp.last_curvature), jerk_step + 1 if bp.row.takes_frame_at_once else 30)

  def test_same_inputs_same_frames(self):
    def frames():
      bp = controller()
      out = []
      for i in range(300):
        c = 0.004 if (i // 60) % 2 else -0.002
        msgs, _ = bp.step_lateral(car_control(True, c), car_state(15. + i * 0.01, -c * 15., pscm_status(PscmState.active)))
        out.append(bytes(msgs[0][1]))
      return out
    self.assertEqual(frames(), frames())

  def test_inactive_when_the_panda_runs_the_stock_check(self):
    bp = controller(bits=0)
    self.assertFalse(bp.update(LateralInputs()))
    self.assertFalse(bp.status().active)
    self.assertTrue(controller(bits=firmware_bits(0)).update(LateralInputs()))
    self.assertTrue(controller(bits=CLASSIC).update(LateralInputs()))  # BluePilot's own lateral

  def test_status_before_the_first_frame_reports_the_match(self):
    """A host records how the car is steered once, at car start, before any steering frame: the
    status then already says BluePilot's controller steers, at which level and why. Before: the empty
    default, which a settings row read as "BluePilot lateral control is disabled"."""
    for module, level in ((F150_2021, SupportLevel.full), (UNKNOWN, SupportLevel.fallback), (None, SupportLevel.fallback)):
      bp = controller(module=module)
      status = bp.status()
      # a module without a row runs BluePilot's own lateral: the status says so, with the level and the reason
      self.assertTrue(status.active, module)
      self.assertEqual(status.controller, LateralController.firmware if level != SupportLevel.fallback else LateralController.classic)
      self.assertEqual(status.supportLevel, level, module)
      self.assertEqual(status.supportReason, bp.match.reason)
      self.assertNotEqual(status.supportReason, "")
      self.assertEqual((status.strategy, status.dataFile), module or ("", ""))
      self.assertEqual(status.laneMessage, "path")

  def test_the_counter_steps_every_frame(self):
    bp = controller()
    bp._counter = 14
    counters = [f["LatCtlPath_No_Cnt"] for f in run(bp, 4, status=pscm_status(PscmState.active))]
    self.assertEqual(counters, [14, 15, 0, 1])
    self.assertEqual(bp.status().laneMessage, "path")

  def test_can_car(self):
    bp = controller(car=CAR.FORD_EXPLORER_MK6, module=UNKNOWN)
    msgs, _ = bp.step_lateral(car_control(True, 0.004), car_state(20., 0.))
    self.assertEqual(msgs[0][0], 0x3D3)
    self.assertEqual(decode(msgs[0])["LatCtl_D_Rq"], 1)


if __name__ == "__main__":
  unittest.main()


class TestLedger(unittest.TestCase):
  """limits.Ledger: the panda's state rebuilt from the frames it returned, in the order it handled them."""

  def setUp(self):
    self.curve = limits.GAIN_CURVES[1]

  def test_a_frame_back_from_the_bus_was_taken_and_one_sent_before_it_never_reached_the_panda(self):
    led = limits.Ledger()
    for dat, c in ((b'a', 10), (b'b', 20), (b'c', 30)):
      led.frame(dat, c, 0, self.curve)
    led.returned([(b'a', True)], self.curve)
    self.assertEqual((led.sent, led.last, len(led.pending)), ((10, 0), (10, 0), 2))
    led.returned([(b'c', True)], self.curve)  # b never came back, and c, sent after it, came back from the bus
    self.assertEqual((led.sent, led.last, led.pending), ((30, 0), (30, 0), []))

  def test_a_refused_frame_moves_no_range_and_leaves_the_last_command_zero(self):
    led = limits.Ledger()
    led.frame(b'a', 10, 4, self.curve)
    led.returned([(b'a', True)], self.curve)
    before = led.copies.moved(10, 4, self.curve)
    led.frame(b'b', 20, 6, self.curve)
    led.returned([(b'b', False)], self.curve)
    self.assertEqual((led.copies, led.sent, led.last, led.refused), (before, (10, 4), (0, 0), 1))

  def test_a_refusal_before_an_earlier_frames_return_decides_nothing_about_it(self):
    # a refusal comes back at once, a frame put on the bus once it is sent: the earlier one may still come back
    led = limits.Ledger()
    led.frame(b'0', 0, 0, self.curve)
    led.returned([(b'0', True)], self.curve)  # this host returns frames from the bus
    led.frame(b'a', 10, 0, self.curve)
    led.frame(b'b', 20, 0, self.curve)
    led.returned([(b'b', False)], self.curve)
    self.assertEqual([f[3] for f in led.pending], [None, limits.Ledger.REFUSED])  # a's fate still unknown
    led.returned([(b'a', True)], self.curve)
    self.assertEqual((led.sent, led.last, led.pending), ((10, 0), (0, 0), []))

  def test_identical_frames_match_in_order_and_unknown_frames_count_as_sent(self):
    led = limits.Ledger()
    for _ in range(3):
      led.frame(b'z', 0, 0, self.curve)
    led.frame(b'y', 5, 0, self.curve)
    led.returned([(b'z', True), (b'z', True)], self.curve)
    self.assertEqual(len(led.pending), 2)
    copies, sent, last = led.now(self.curve)
    self.assertEqual((sent, last), ((5, 0), (5, 0)))

  def test_a_host_that_returns_nothing_from_the_bus_keeps_a_few_frames_only(self):
    led = limits.Ledger()
    for i in range(50):
      led.frame(bytes([i]), i, 0, self.curve)
    self.assertEqual(len(led.pending), limits.LEDGER_UNRETURNED)
    self.assertEqual(led.now(self.curve)[1:], ((49, 0), (49, 0)))  # every frame taken as sent, as without the ledger
