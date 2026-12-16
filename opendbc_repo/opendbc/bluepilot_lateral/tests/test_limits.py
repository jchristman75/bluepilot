import random
import unittest

from ..core import limits, strategy
from ..core.limits import fit_path, window
from ..host_types import SupportLevel


class TestLimits(unittest.TestCase):
  def test_window_is_one_jerk_step_inside_the_cap(self):
    for canfd in (True, False):
      for v in (0.5, 5., 15., 30.):
        w = window(0, 0, v, canfd)
        vv = max(v, 1.) ** 2
        step = limits.MAX_LATERAL_JERK / vv * limits.STEER_DT * limits.CURVATURE_TO_CAN
        self.assertAlmostEqual(w.curvature_high, step)
        self.assertAlmostEqual(w.implied_low, -step)
        cap = limits.max_lateral_accel(canfd) / vv * limits.CURVATURE_TO_CAN
        w = window(round(cap), 0, v, canfd)
        self.assertAlmostEqual(w.curvature_high, cap)

  def test_fit_never_leaves_the_window(self):
    rng = random.Random(1)
    for _ in range(20000):
      v = rng.uniform(0., 40.)
      curve, canfd = rng.choice((0, *limits.GAIN_CURVES)), rng.random() < 0.5
      # a last command the panda took: never past the curve's most curvature signal (BC + CB's 202 steps)
      most = min(300, limits.GAIN_CURVES[curve].curvature_max_can) if curve else 300
      last_c, last_p = rng.randint(-most, most), rng.randint(-300, 300)
      copies = limits.Copies(min(last_c, 0), max(last_c, 0), min(last_p, 0), max(last_p, 0))
      w = window(last_c, last_p, v, canfd, curve, copies)
      if w.wide is not None and max(w.wide.curvature_high + w.gain * w.wide.path_angle_high,
                                    -(w.wide.curvature_low + w.gain * w.wide.path_angle_low)) > w.cap:
        continue  # the copies past the cap: its own rules hold there (test_a_cap_that_fell_brings_the_copies_back)
      cmd = fit_path(rng.uniform(-1500, 1500), rng.uniform(-1500, 1500), w)
      self.assertLessEqual(abs(cmd.curvature), w.curvature_max)
      self.assertLessEqual(w.curvature_max, limits.CURVATURE_MAX_CAN)
      self.assertLessEqual(abs(cmd.path_angle), limits.PATH_ANGLE_MAX_CAN)
      # whole steps, at most one beyond each bound: the panda's own allowance
      self.assertGreaterEqual(cmd.curvature, w.curvature_low - 1)
      self.assertLessEqual(cmd.curvature, w.curvature_high + 1)
      implied = cmd.curvature + w.gain * cmd.path_angle
      if abs(last_c + w.gain * last_p) <= limits.CURVATURE_MAX_CAN:  # a reachable history
        self.assertGreaterEqual(implied, w.implied_low - 1 - w.gain)
        self.assertLessEqual(implied, w.implied_high + 1 + w.gain)

  def test_curvature_is_not_moved_to_make_room_for_path_angle(self):
    w = window(0, 0, 20., True, 1, limits.Copies())
    cmd = fit_path(680., 0., w)
    self.assertLessEqual(cmd.curvature, w.curvature_high + 1)
    self.assertEqual(cmd.path_angle, 0)
    self.assertTrue(cmd.limited)

  def test_a_car_without_path_angle_gets_none_from_rounding(self):
    """The cap fell more than a jerk step below the last command (the speed reading rose), so the curvature takes
    one whole step down and the implied curvature's range is a point between two wire steps. With a gain under
    0.8 curvature steps per path angle step, the nearest path angle to it is not zero; on a car whose path angle is
    off it must be zero, which the panda requires."""
    copies = limits.Copies(0., 100., 0., 0.)
    w = limits.Window(curvature_low=99.6, curvature_high=99.6, implied_low=99.6, implied_high=99.6, gain=0.6,
                      wide=copies, narrow=copies, cap=1000., curvature_frame=7.5)
    self.assertNotEqual(fit_path(120., 0., w, path_angle_on=True).path_angle, 0)
    self.assertEqual(fit_path(120., 0., w, path_angle_on=False).path_angle, 0)
    self.assertEqual(fit_path(120., 0., limits.Window(99.6, 99.6, 99.6, 99.6, 0.)).path_angle, 0)  # no copies: no path angle

  def test_a_command_inside_passes_unchanged(self):
    w = window(100, 10, 20., True, 1, limits.Copies(0., 100., 0., 10.))
    cmd = fit_path(105., 11., w)
    self.assertEqual((cmd.curvature, cmd.path_angle, cmd.limited), (105, 11, False))

  def test_the_ranges_move_at_the_modules_rates(self):
    """One steering frame on, both ends of each range move toward the last frame at the curve's own rates
    (safety/lateral.h): 7.5 curvature steps and 10 path angle steps a frame on the F-150's curve, 25 curvature steps on
    the Maverick's; that frame and zero stay inside, and a frame sent widens the range to take it in."""
    for curve, c_step in ((1, 7.5), (3, 25.)):
      c = limits.Copies(-500., 500., -500., 500.).moved(1000, -1000, limits.GAIN_CURVES[curve])
      self.assertEqual(c, limits.Copies(-500. + c_step, 1000., -1000., 490.))
      self.assertEqual(limits.Copies(-3., 4., -2., 1.).moved(5, -5, limits.GAIN_CURVES[curve]), limits.Copies(0., 5., -5., 0.))
      self.assertEqual(limits.Copies(-3., 4., -2., 1.).moved(0, 0, limits.GAIN_CURVES[curve]), limits.Copies())
      self.assertEqual(limits.Copies(-3., 4., -2., 1.).took(9, -7), limits.Copies(-3., 9., -7., 1.))

  def test_a_frame_far_from_the_copies_passes_while_they_steer_for_nothing_past_the_cap(self):
    """There is no rate rule: asked far from the copies, the frame is held by the jerk step and by the cap on what the
    copies' ranges can steer for, not by the module's rate."""
    w = window(0, 0, 15., True, 1, limits.Copies())
    cmd = fit_path(200., 0., w)
    self.assertEqual(cmd.curvature, int(w.curvature_high))
    self.assertGreater(cmd.curvature, 2.5 * w.curvature_frame)

  def test_a_cap_that_fell_brings_the_copies_back(self):
    """The copies can steer past the cap (the speed rose): curvature BACK_LEAD_FRAMES of the module's rate nearer zero
    than where its copy can be (or the jerk step where that is less), and no path angle added."""
    v = 25.
    cap = limits.max_lateral_accel(True) / v ** 2 * limits.CURVATURE_TO_CAN
    lead = limits.BACK_LEAD_FRAMES * 7.5
    w = window(round(cap + 20.), 5, v, True, 1, limits.Copies(0., round(cap + 20.), 0., 5.))
    assert w.wide is not None and w.narrow is not None
    cmd = fit_path(cap - 100., 50., w)
    # BACK_LEAD_FRAMES of the module's rate under where the copy can be, and no path angle added
    self.assertLessEqual(cmd.curvature, w.wide.curvature_high - lead)
    self.assertGreaterEqual(cmd.curvature, w.wide.curvature_high - lead - 1)
    self.assertLessEqual(cmd.path_angle, w.narrow.path_angle_high)
    # and on the other side
    w = window(-round(cap + 20.), -5, v, True, 1, limits.Copies(-round(cap + 20.), 0., -5., 0.))
    assert w.wide is not None and w.narrow is not None
    cmd = fit_path(-cap + 100., -50., w)
    self.assertGreaterEqual(cmd.curvature, w.wide.curvature_low + lead)
    self.assertLessEqual(cmd.curvature, w.curvature_high + 1)  # the jerk step, where it is less than the lead
    self.assertGreaterEqual(cmd.path_angle, w.narrow.path_angle_low)

  def test_what_the_copies_steer_for_stays_under_the_cap(self):
    """A path angle copy that adds holds the curvature under the cap by its share, and a curvature copy above the
    frame holds the path angle by its own."""
    v = 20.
    cap = limits.max_lateral_accel(True) / v ** 2 * limits.CURVATURE_TO_CAN
    w = window(round(cap) - 40, 30, v, True, 1, limits.Copies(0., round(cap) - 40., 0., 30.))
    assert w.wide is not None
    self.assertLessEqual(fit_path(cap, 30., w).curvature, cap - w.gain * w.wide.path_angle_high)
    # a curvature range that reaches the cap leaves a path angle only what the cap allows beside it
    w = window(round(cap) - 1, 0, v, True, 1, limits.Copies(0., round(cap) - 1., 0., 0.))
    assert w.wide is not None
    cmd = fit_path(cap - 1., 100., w)
    self.assertLessEqual(max(w.wide.curvature_high, cmd.curvature) + w.gain * cmd.path_angle, cap)

  def test_no_curve_no_gain(self):
    """Without a curve the panda accepts no path angle and its gain is 0 (safety/lateral.h); so are the window's."""
    from pathlib import Path
    src = (Path(__file__).resolve().parents[1] / "safety" / "lateral.h").read_text()
    self.assertRegex(src, r"float gain = 0\.0f;\n  if \(curve != NULL\) \{")
    for v in (0., 5., 20., 40.):
      for curve in (0, len(limits.GAIN_CURVES) + 1):
        self.assertEqual(limits.path_angle_gain_max(v, curve), 0.)
        self.assertEqual(window(0, 0, v, True, curve, limits.Copies()).gain, 0.)
        self.assertIsNone(window(0, 0, v, True, curve, limits.Copies()).wide)

  def test_bounds_are_the_pandas(self):
    """core/limits.py PANDA_BOUNDS against the generated safety/ford_bounds.h, number for number in the order ford_bp_init
    reads them; each names a curve and a table the panda has, and each row's bound is its own curve and table."""
    import re
    from pathlib import Path
    text = (Path(__file__).resolve().parents[1] / "safety" / "ford_bounds.h").read_text()
    header = [(int(c), int(t)) for c, t in re.findall(r"\{\.gain_curve = (\d+)U, \.limit_table = (\d+)U\}", text)]
    self.assertEqual(header, list(limits.PANDA_BOUNDS.values()))
    self.assertEqual(list(limits.PANDA_BOUNDS), list(range(1, len(header) + 1)))
    for curve, table in header:
      self.assertTrue(curve == 0 or curve in limits.GAIN_CURVES)
      self.assertTrue(table == 0 or table in limits.LIMIT_TABLES)
    for row in strategy.STRATEGY_TABLE:
      self.assertEqual(limits.PANDA_BOUNDS.get(row.panda_bound, (0, 0)), (row.panda_gain_curve, row.panda_limit), row.vehicle)

  def test_limit_tables_are_the_pandas(self):
    """core/limits.py LIMIT_TABLES against the generated safety/ford_limit_tables.h, table for table in the order
    ford_bp_init picks them by a bound's index; each row's table is its own module's confirmed limit (or comma's cap
    where it has none), and only rows whose module is confirmed name one."""
    import re
    from pathlib import Path
    safety = Path(__file__).resolve().parents[1] / "safety"

    def numbers(text):
      return tuple(float(x) for x in re.findall(r"-?[0-9]+\.[0-9]+", text))
    header = (safety / "ford_limit_tables.h").read_text()
    count = re.search(r"FORD_BP_LIMIT_TABLE_COUNT ([0-9]+)", header)
    assert count is not None
    self.assertEqual(int(count[1]), len(limits.LIMIT_TABLES))
    tables = re.findall(r"\.speeds = \{([^}]*)\}, \\\s*\.lat_accel = \{([^}]*)\}", header)
    self.assertEqual(len(tables), len(limits.LIMIT_TABLES))
    for index, (speeds, lat_accel) in enumerate(tables, start=1):
      table = limits.LIMIT_TABLES[index]
      self.assertEqual(numbers(speeds), table.speeds_kph)
      # comma's cap as the header writes it (float32's shortest decimal) for a module without a limit of its own
      self.assertEqual(numbers(lat_accel), tuple(round(x, 4) if x == limits.MAX_LATERAL_ACCEL else x for x in table.lat_accel))
      self.assertEqual(table.speeds_kph[0], 0.)  # the panda's lookup starts at the first point (lateral.h ford_bp_limit_at)
      self.assertTrue(all(b <= a for a, b in zip(table.lat_accel, table.lat_accel[1:], strict=False)), index)
    ford = (safety / "ford.h").read_text()
    self.assertTrue("((limit >= 1U) && (limit <= FORD_BP_LIMIT_TABLE_COUNT)) ? &FORD_BP_LIMIT_TABLES[limit - 1U] : NULL;" in ford)
    for row in strategy.STRATEGY_TABLE:
      if row.panda_limit:
        self.assertEqual(row.evidence, "confirmed", row.vehicle)
        table = limits.LIMIT_TABLES[row.panda_limit]
        if row.lat_accel_limit is None:
          self.assertEqual(set(table.lat_accel), {limits.MAX_LATERAL_ACCEL}, row.vehicle)
        else:
          self.assertEqual((table.speeds_kph, table.lat_accel), (row.lat_accel_limit.speeds_kph, row.lat_accel_limit.lat_accel), row.vehicle)

  def test_the_cap_by_row_is_the_rows_own_limit_and_never_above_commas(self):
    """On CAN FD a row's table at the car's speed, at most comma's 3.6; CAN keeps comma's cap; no table or one the
    panda doesn't have takes comma's cap too (BluePilot's 2.4 default dropped)."""
    for index, table in limits.LIMIT_TABLES.items():
      for v_kph in (20., 60., 100., 130., 160., 250.):
        v = v_kph / 3.6
        own = limits._interp(v_kph, table.speeds_kph, table.lat_accel)
        self.assertAlmostEqual(limits.max_lateral_accel(True, index, v), min(limits.MAX_LATERAL_ACCEL, own))
        self.assertEqual(limits.max_lateral_accel(False, index, v), limits.MAX_LATERAL_ACCEL)
    for index in (0, len(limits.LIMIT_TABLES) + 1):
      self.assertEqual(limits.max_lateral_accel(True, index, 20.), limits.MAX_LATERAL_ACCEL)
    f150 = next(row for row in strategy.STRATEGY_TABLE if row.vehicle == "F-150 2021-23")
    self.assertAlmostEqual(limits.max_lateral_accel(True, f150.panda_limit, 60 / 3.6), 3.0)
    self.assertAlmostEqual(limits.max_lateral_accel(True, f150.panda_limit, 160 / 3.6), 2.0)
    # every row BluePilot steers names a table of its own (comma's cap for a module without a limit): no CAN FD car it
    # steers falls to the bound-0 cap
    for row in strategy.STRATEGY_TABLE:
      if row.level in (SupportLevel.full, SupportLevel.curvature):
        self.assertTrue(row.panda_limit in limits.LIMIT_TABLES, row.vehicle)
    ba = next(row for row in strategy.STRATEGY_TABLE if row.vehicle == "F-150 2021-23, level BA")
    self.assertEqual(limits.max_lateral_accel(True, ba.panda_limit, 30.), limits.MAX_LATERAL_ACCEL)

  def test_gain_curves_are_the_pandas(self):
    """core/limits.py GAIN_CURVES, GAIN_D_AXIS and the module rates against the generated
    safety/ford_gain_curves.h, curve for curve, in the order ford_bp_init picks them by the startup bits, and
    each curve made from its module's generated numbers (core/module_tables.py)."""
    import re
    from pathlib import Path
    safety = Path(__file__).resolve().parents[1] / "safety"

    def numbers(text):
      return tuple(float(x) for x in re.findall(r"-?[0-9]+\.[0-9]+", text))
    header = (safety / "ford_gain_curves.h").read_text()
    axis, count = re.search(r"#define FORD_BP_GAIN_D_AXIS_INIT \{([^}]*)\}", header), re.search(r"FORD_BP_GAIN_CURVE_COUNT ([0-9]+)", header)
    assert axis is not None and count is not None
    self.assertEqual(numbers(axis[1]), limits.GAIN_D_AXIS)
    self.assertEqual(int(count[1]), len(limits.GAIN_CURVES))
    field = r"\.{} = \{{([^}}]*)\}}, \\\s*"
    pattern = (r"\.curvature_rate = ([0-9.]+), \\\s*\.path_angle_rate = ([0-9.]+), \\\s*" +
               r"\.preview_time_min = ([0-9.]+), \\\s*\.preview_time_at_start = ([0-9.]+), \\\s*\.margin = ([0-9.]+), \\\s*" +
               r"\.curvature_max = ([0-9.]+), \\\s*" +
               "".join(field.format(name) for name in ("speeds", "d_low", "d_high", "k2")))
    curves = re.findall(pattern, header)
    self.assertEqual(len(curves), len(limits.GAIN_CURVES))
    for index, (rate, p_rate, t, at_start, margin, most, speeds, d_low, d_high, k2) in enumerate(curves, start=1):
      self.assertEqual(limits.GainCurve(float(rate), float(p_rate), float(t), numbers(speeds), numbers(d_low), numbers(d_high), numbers(k2),
                                        float(at_start), float(margin), float(most)), limits.GAIN_CURVES[index])
    # ford_bp_init picks curve n (1-based) by the startup bits, and none outside them
    ford = (safety / "ford.h").read_text()
    self.assertTrue("(curve >= 1U) && (curve <= FORD_BP_GAIN_CURVE_COUNT)" in ford)
    self.assertTrue("BP_HOST_STATE.path_check.curve = path_angle ? &FORD_BP_GAIN_CURVES[curve - 1U] : NULL;" in ford)
    self.assertTrue("FORD_BP_GAIN_CURVES[FORD_BP_GAIN_CURVE_COUNT] = FORD_BP_GAIN_CURVES_INIT;" in ford)
    # every row with path angle on bounds by the curve made from its own module's numbers
    for row in strategy.STRATEGY_TABLE:
      if row.uses_path_angle:
        assert row.preview is not None and row.preview.module is not None  # narrows the type for ty
        curve = limits.GAIN_CURVES[row.panda_gain_curve]
        self.assertEqual(curve, limits.GainCurve.from_module(row.preview.module, curve.preview_time_at_start, curve.margin,
                                                             curve.curvature_max), row.vehicle)
    for m in limits._PANDA_MODULES:
      self.assertEqual(m.k2_distances, limits.GAIN_D_AXIS)

  def test_the_upper_distance_wins_where_it_is_under_the_lower(self):
    """As the modules do, confirmed on BD and RB3C: past the upper distance it is the upper one, and the
    lower is looked at only below it. A curve with the upper 40 m under the lower 50 m at 60 km/h (the early
    2024 Mustang's tables there) previews 40 m and steers for the K2 there, 0.100, not 50 m's 0.080. The
    panda's C (safety/lateral.h) has the same order."""
    from pathlib import Path
    curve = limits.GainCurve(0.003, 0.1, 3.0, (0., 7., 18., 30., 60., 100., 160., 200.), (50.,) * 8, (40.,) * 8,
                             (0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266))
    self.assertAlmostEqual(curve.gain(60 / 3.6), 0.1)
    self.assertAlmostEqual(curve.gain(10 / 3.6), 0.08)  # 8.4 m of travel, under the upper: at least the lower
    lateral = (Path(__file__).resolve().parents[1] / "safety" / "lateral.h").read_text()
    self.assertRegex(lateral, r"const float d = \(d_raw > d_high\) \? d_high : safety_max_float\(d_raw, d_low\);")

  def test_the_curvature_signal_keeps_the_preview_time_off_its_step(self):
    """Where a module's lower distance is above its upper, its preview distance steps at once as its T falls past
    T* = upper / (0.28 v) (BC + CB: K2 doubles at 20 km/h, confirmed). T is
    t_max - t_per_curvature * |curvature copy|, and the copy moves only toward the curvature signal, so a curve whose
    module has a step in reach holds the signal where T stays above every T* in reach, and a curve whose module has
    none holds nothing of its own (1.0). Derived here from each row's own preview, over 1 to 250 km/h."""
    for row in strategy.STRATEGY_TABLE:
      if not row.uses_path_angle:
        continue
      assert row.preview is not None and row.preview.module is not None
      p, curve = row.preview.module, limits.GAIN_CURVES[row.panda_gain_curve]
      reach = []
      for v10 in range(10, 2501):
        v_kph = v10 / 10
        lo, hi = strategy._interp(v_kph, p.speeds_kph, p.d_low), strategy._interp(v_kph, p.speeds_kph, p.d_high)
        if lo > hi and p.t_min <= hi / (0.28 * v_kph) <= p.t_max:
          reach.append(hi / (0.28 * v_kph))
      with self.subTest(row=row.vehicle):
        if not reach:
          self.assertEqual(curve.curvature_max, 1.0)
          continue
        # the signal at its most (whole wire steps, as the panda takes it): T stays above every step point in reach
        t_lowest = p.t_max - p.t_precision - p.t_per_curvature * curve.curvature_max_can / limits.CURVATURE_TO_CAN
        self.assertGreater(t_lowest, max(reach))
        # and the module previews at its upper distance at every T from there to T max (no step), at every speed in reach
        for v10 in range(10, 2501, 5):
          v_kph = v10 / 10
          ds = {row.preview.preview_distance(v_kph / 3.6, t_lowest + (p.t_max - t_lowest) * k / 10) for k in range(11)}
          if strategy._interp(v_kph, p.speeds_kph, p.d_low) > strategy._interp(v_kph, p.speeds_kph, p.d_high):
            self.assertEqual(len(ds), 1, v_kph)
    self.assertEqual([i for i, c in limits.GAIN_CURVES.items() if c.curvature_max != 1.0], [10])

  def test_a_curve_never_rises_with_speed(self):
    """The panda reads the gain at its lowest recent speed sample, so a curve must not rise with speed."""
    for index, curve in limits.GAIN_CURVES.items():
      gains = [curve.gain(v / 10) for v in range(700)]
      self.assertTrue(all(b <= a for a, b in zip(gains, gains[1:], strict=False)), index)

  def test_a_curve_is_the_most_its_module_steers_for(self):
    """At each speed, a curve is at or above what its module steers for per radian of path angle at that
    speed or any higher one, whatever its preview time, from the module's T when it starts to its T max: the
    module's own distance clamps (the row's preview tables), through the curve's K2 table. And no more than 8 %
    above the most it steers for at the speed itself over those T (at the curve's own lowest T on every module but
    BC + CB, whose upper distance is under its lower below about 90 km/h, so its shortest preview is at its T max; the
    F-150's lower distance at 100-130 km/h, held to the next point's so the curve doesn't rise), but where the module's
    own lower distance falls with speed: the 2024-26 F-150's, 25 m at 0 km/h to 16.7 m at 30, so below 30 km/h its curve
    covers the module at every higher speed it may read and is up to 1.6 times its gain at the speed itself (more than
    the module steers for: the panda is the stricter for it)."""
    for row in strategy.STRATEGY_TABLE:
      if not row.uses_path_angle:
        continue
      curve, preview = limits.GAIN_CURVES[row.panda_gain_curve], row.preview
      assert preview is not None
      # from the module's T when it starts (0 on the 2020-24 Explorer, confirmed; 0 where the start-up was not
      # confirmed), through its floor, to its T max
      start = min(preview.t_start, preview.t_min)
      most_at_v = {}
      for t in (start, preview.t_min, (preview.t_min + preview.t_max) / 2, preview.t_max):
        for v10 in range(0, 650, 5):
          v = v10 / 10
          v_kph = v * 3.6
          bound = curve.gain(v)
          at_v = None
          for u10 in range(v10, v10 + 60):
            d = 0.28 * (u10 / 10 * 3.6) * t
            d_high = strategy._interp(u10 / 10 * 3.6, preview.speeds_kph, preview.d_high)
            d = d_high if d > d_high else max(d, strategy._interp(u10 / 10 * 3.6, preview.speeds_kph, preview.d_low))
            module = limits._interp(d, limits.GAIN_D_AXIS, curve.k2)
            at_v = module if at_v is None else at_v
            self.assertLessEqual(module, bound * (1 + 1e-3), (row.vehicle, t, v_kph, u10 / 10 * 3.6))
          assert at_v is not None  # the loop above runs at least once
          most_at_v[v10] = max(most_at_v.get(v10, 0.), at_v)
      if start == min(curve.preview_time_min, curve.preview_time_at_start):
        for v10, most in most_at_v.items():
          if v10 == 0 and row.vehicle == "F-150 2021-23, level BC (CB)":
            continue  # standing, BC + CB previews at its lower (upper and preview both 0); past 0, at its upper, the curve's
          v_kph = v10 / 10 * 3.6
          close = 1.61 if row.vehicle == "F-150 2024-26" and v_kph < 30. else 1.08
          self.assertLessEqual(curve.gain(v10 / 10), most * close, (row.vehicle, v_kph))

  def test_the_bound_is_the_module_gain_with_its_margin(self):
    """The panda bounds path angle at its curve's margin times the module's own gain (safety/lateral.h reads
    curve->margin; the header's margins are the Python ones, test_gain_curves_are_the_pandas)."""
    import re
    from pathlib import Path
    lateral = (Path(__file__).resolve().parents[1] / "safety" / "lateral.h").read_text()
    self.assertTrue("* curve->margin;" in lateral)
    self.assertNotIn("BP_GAIN_CURVE_MARGIN", lateral)
    self.assertIsNone(re.search(r"static const float BP_GAIN[A-Z_]*MARGIN", lateral))
    for index, curve in limits.GAIN_CURVES.items():
      self.assertEqual(curve.margin, limits.module_tables.PANDA_CURVES_MARGIN[index - 1])
      for v10 in range(0, 700, 7):
        v = v10 / 10
        self.assertAlmostEqual(limits.path_angle_gain_max(v, index), curve.margin * curve.gain(v), msg=(index, v))

  def test_the_module_reads_its_speed_under_the_pandas(self):
    """The 2021-23 F-150's module speed, confirmed: it steers by the larger of the
    faster wheel of one axle and the brake module's speed the panda reads, slewed and truncated to 1/64 km/h. So the
    panda's over the module's is at most (v + a * age) / (v - 1/64 km/h): 1.068 at 5 km/h, 1.034 at 10, 1.017 at 20,
    1.007 at 50, 1.003 at 120 with a = 3 m/s^2 and a 30 ms sample age (the age is not confirmed)."""
    for kph, ratio in ((5., 1.068), (10., 1.034), (20., 1.017), (50., 1.007), (120., 1.003)):
      self.assertAlmostEqual(1 / (1 - limits.module_speed_allowance(kph / 3.6)), ratio, delta=6e-4, msg=kph)

  def test_the_margin_is_the_least_that_covers_the_modules_lookup(self):
    """Each curve's margin covers, for every row on it, the module's gain at its own speed, under the panda's,
    times the most its own K2 gain comes out above its table straight between the points (1.0045 on BD and the
    Lightning; rounding only on the older-library rows, confirmed), over 1 to 250 km/h: with BD's confirmed speed on BD
    (1.027 at about 22 km/h), the 6 % allowance where the module's speed was not confirmed (every other row, the Lightning included, so BD's
    curve takes 1.0949). Each margin is the least over its rows, rounded up to the hundredth: 1.10, the Explorer's
    1.01 (its curve is flat at its start; rounding alone), the Maverick's 1.09, LX6C's and BA's 1.10, the Ranger's 1.08, the Mustang
    2024's 1.12, BC + CB's 1.13 (its gain falls as 1/v below about 90 km/h, so 6 % of speed is about 6 % of gain), the
    2023-24 Corsair's 1.13 (EA's K2 gain up to 1.0044 above its table, and the same 1/v fall).
    Below 5 km/h, where BD's speed is not confirmed either, BD's curve does not move with speed, so no allowance
    changes it there."""
    import math

    def needed(curve, allowance, lookup=limits.MODULE_K2_FIXED_POINT):
      need = 1.0
      for v2 in range(2, 501):  # 1 to 250 km/h, every 0.5 km/h
        v = v2 / 2 / 3.6
        g = curve.gain(v)
        for k in range(101):
          need = max(need, curve.gain(v * (1 - allowance(v) * k / 100)) * lookup / g)
      return need

    def confirmed(v):
      return limits.module_speed_allowance(v) if v * 3.6 >= 5. else limits.MODULE_SPEED_ALLOWANCE

    def chosen(_v):
      return limits.MODULE_SPEED_ALLOWANCE

    self.assertAlmostEqual(needed(limits.GAIN_CURVES[1], confirmed), 1.0269, places=4)
    self.assertEqual(needed(limits.GAIN_CURVES[1], lambda v: 0. if v * 3.6 >= 5. else 1.), needed(limits.GAIN_CURVES[1], lambda v: 0.))
    margins = {}
    for index, basis in enumerate(limits.module_tables.PANDA_CURVES_MARGIN_BASIS, start=1):
      curve = limits.GAIN_CURVES[index]
      most = max(needed(curve, confirmed if chain == "bd" else chosen, lookup) for _, lookup, chain in basis)
      margins[index] = math.ceil(round(most * 100, 6)) / 100
      self.assertEqual(curve.margin, margins[index], index)
    self.assertEqual(tuple(margins.values()), (1.1, 1.01, 1.09, 1.1, 1.1, 1.08, 1.12, 1.1, 1.13, 1.13, 1.13))
    # every row with path angle has its basis, on its own curve
    for row in strategy.STRATEGY_TABLE:
      if row.uses_path_angle:
        self.assertTrue(row.vehicle in [v for v, _, _ in limits.module_tables.PANDA_CURVES_MARGIN_BASIS[row.panda_gain_curve - 1]])

  def test_the_windows_gain_is_never_under_the_pandas_on_a_curve(self):
    for curve in limits.GAIN_CURVES:
      for v10 in range(450):
        v = v10 / 10
        w = window(0, 0, v, True, curve, limits.Copies())
        for panda_sample in (v, v - 0.5, v - limits.PANDA_SPEED_MARGIN):
          panda = limits.path_angle_gain_max(panda_sample, curve) * limits.CURVATURE_TO_CAN / limits.PATH_ANGLE_TO_CAN
          self.assertGreaterEqual(w.gain, panda - 1e-12, (curve, v, panda_sample))


if __name__ == "__main__":
  unittest.main()
