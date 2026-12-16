import unittest
from unittest import mock

from ..core import module_tables as M, strategy
from ..core.strategy import DID_CALIBRATION, DID_DATA_FILE, DID_STRATEGY, Preview, PscmIdentity, match_car, match_strategy
from ..host_types import SupportLevel
from ...car import structs
from . import host
from .harness import CLASSIC, FIRMWARE, FIRMWARE_OFF, car_params
from ..core.values_ext import FordSafetyFlagsSP


class TestStrategyTable(unittest.TestCase):
  def test_exact_strategy_and_data_file(self):
    m = match_strategy(PscmIdentity("ML3V-14D003-BD", "ML34-14D007-EDL"))
    self.assertEqual((m.level, m.reason), (SupportLevel.full, strategy.MATCHED))
    self.assertIsNotNone(m.plan.preview)

  def test_path_angle_is_on_only_where_the_whole_steering_step_was_executed(self):
    """Path angle is one generated switch per row: on only where the row's whole lateral
    step was confirmed against the module (ModuleRow.path_angle_run says what was), with its preview and the T its
    start-up leaves; off on every other row and on the fallback. A row turns on by naming that in its generated row."""
    for row, r in zip(strategy.STRATEGY_TABLE, M.ROWS, strict=True):
      self.assertEqual(row.vehicle, r.vehicle)
      self.assertEqual(row.uses_path_angle, bool(r.path_angle_run) and r.preview is not None and r.t_start is not None, row.vehicle)
      self.assertEqual(row.uses_path_angle, row.preview is not None, row.vehicle)
      if row.uses_path_angle:
        assert r.preview is not None
        self.assertEqual((row.curvature_rate, row.path_angle_rate), (r.preview.curvature_rate, r.preview.path_angle_rate))
        # its panda curve is its module's preview as the panda holds it: the row's own, or one equal to it in every
        # number the panda holds (the Aviator's on the Explorer's: the panda holds no T per curvature)
        curve = M.PANDA_CURVES[row.panda_gain_curve - 1]
        if curve is not r.preview:
          for k in ("curvature_rate", "path_angle_rate", "t_min", "speeds_kph", "d_low", "d_high", "k2_distances", "k2"):
            self.assertEqual(getattr(curve, k), getattr(r.preview, k), (row.vehicle, k))
    self.assertEqual([row.vehicle for row in strategy.STRATEGY_TABLE if row.uses_path_angle],
                     ["F-150 2021-23", "F-150 Lightning", "Explorer 2020-24", "Maverick 2022-24",
                      "Corsair, Escape and Bronco Sport 2020-22", "F-150 2021-23, level BA", "Ranger 2024-25", "Mustang 2024",
                      "Mustang Mach-E 2021-22", "F-150 2024-26", "Aviator 2020-24", "F-150 2021-23, level BC (CB)",
                      "F-150 2021-23, level BC (BAJ)", "Corsair 2023-24", "Escape 2023-24"])
    self.assertFalse(strategy.FALLBACK_ROW.uses_path_angle)

  def test_every_path_angle_row_has_its_modules_gain_curve(self):
    """A row with path angle on names the panda's gain curve read from its module, whose preview floor
    and distance tables are the row's (each distance point at most the next ones'); no other row names
    one."""
    from ..core import limits
    for row in strategy.STRATEGY_TABLE:
      with self.subTest(row=row.vehicle):
        if not row.uses_path_angle:
          self.assertEqual(row.panda_gain_curve, 0)
          continue
        curve, preview = limits.GAIN_CURVES[row.panda_gain_curve], row.preview
        assert preview is not None
        self.assertEqual(curve.preview_time_min, preview.t_min)
        # and T no higher than the module's at power-up: the panda's bound covers the module's first seconds
        self.assertLessEqual(curve.preview_time_at_start, preview.t_start)
        # and no lower than the lowest of the rows on that curve: where every one of them starts at T max (confirmed),
        # the bound reads its floor, not 0
        starts = [r.preview.t_start for r in strategy.STRATEGY_TABLE
                  if r.uses_path_angle and r.preview is not None and r.panda_gain_curve == row.panda_gain_curve]
        self.assertEqual(curve.preview_time_at_start, min(starts))
        if preview.k2_table is not None:  # the row steers by the module's K2 table: the panda's is the same
          self.assertEqual((limits.GAIN_D_AXIS, curve.k2), preview.k2_table)
        # the module's lower distance, but its upper where its preview at T max (a straight road) reaches it: there it
        # steers at the upper whatever its lower is (BC + CB below about 90 km/h; core/limits.py GainCurve.from_module)
        lower = tuple(min(lo, hi) if 0.28 * s * preview.t_max >= hi else lo
                      for s, lo, hi in zip(preview.speeds_kph, preview.d_low, preview.d_high, strict=True))
        for mine, rows in ((curve.d_low, lower), (curve.d_high, preview.d_high)):
          for kph in range(231):
            later = min(strategy._interp(k, preview.speeds_kph, rows) for k in range(kph, 231))
            # never longer than the module's own (the row's tables are rounded: 122 m for 122.2), and close to it: within
            # 2 m, 2.5 on the 2024-26 F-150, whose lower distance falls from 50 m at 100 km/h to 46.9 at 130 (2.44 m
            # short at 92 km/h between the curve's points)
            self.assertLessEqual(strategy._interp(kph, curve.speeds_kph, mine), later + 0.25, kph)
            self.assertGreaterEqual(strategy._interp(kph, curve.speeds_kph, mine), later - (2.5 if row.vehicle == "F-150 2024-26" else 2.), kph)

  def test_data_files_with_the_same_numbers_share_a_row(self):
    for data_file in ("ML34-14D007-EDL", "ML34-14D007-BDL"):
      self.assertEqual(match_strategy(PscmIdentity("ML3V-14D003-BD", data_file)).level, SupportLevel.full)
    for data_file in ("SL34-14D007-ECD", "SL34-14D007-BCD", "SL34-14D007-CCD", "SL34-14D007-BAD", "SL34-14D007-EFD", "SL34-14D007-EAD",
                      "TL34-14D007-BCA", "TL34-14D007-BDA"):
      self.assertEqual(match_strategy(PscmIdentity("RL14-14D003-AC", data_file)).level, SupportLevel.full)
    # each read from its own file when the tables were generated, and equal to its row number for number: the row, not the fallback
    for strategy_part, data_file, sibling in (("RL14-14D003-AC", "SL34-14D007-EBD", "SL34-14D007-ECD"),
                                              ("RL14-14D003-AC", "SL34-14D007-EED", "SL34-14D007-ECD"),
                                              ("ML3V-14D003-BD", "ML34-14D007-EAL", "ML34-14D007-EDL"),
                                              ("ML3V-14D003-BD", "ML34-14D007-BGL", "ML34-14D007-BDL"),
                                              ("RB3C-14D003-AA", "RB3C-14D007-EEC", "RB3C-14D007-ECC"),
                                              ("LJ9C-14D003-FA", "LJ9C-14D007-VAA", "LJ9C-14D007-VDA"),
                                              ("SJ9C-14D003-BA", "SJ9C-14D007-CBA", "SJ9C-14D007-CAA"),
                                              ("V1MC-14D003-AA", "V1MC-14D007-ABB", "V1MC-14D007-GAA"),
                                              ("V1MC-14D003-AA", "V1MC-14D007-CBB", "V1MC-14D007-GAA"),
                                              ("V1MC-14D003-AA", "V1MC-14D007-CCB", "V1MC-14D007-GAA"),
                                              ("V1MC-14D003-AA", "V1MC-14D007-FAB", "V1MC-14D007-GAA"),
                                              ("LJ9C-14D003-GA", "LJ9C-14D007-AMA", "LJ9C-14D007-ANA"),
                                              ("LJ9C-14D003-GA", "LJ9C-14D007-ARA", "LJ9C-14D007-ANA")):
      with self.subTest(data_file=data_file):
        m, row = match_strategy(PscmIdentity(strategy_part, data_file)), match_strategy(PscmIdentity(strategy_part, sibling))
        self.assertEqual((m.reason, m.level), (strategy.MATCHED, row.level))
        self.assertIs(m.plan, row.plan)
    # the 2021-22 Mach-E's four pairs, each read and its path angle confirmed against the module: one row
    self.assertIs(match_strategy(PscmIdentity("LJ9C-14D003-HA", "LJ9C-14D007-KNB")).plan,
                  match_strategy(PscmIdentity("LJ9C-14D003-GA", "LJ9C-14D007-ANA")).plan)
    for data_file in ("SR3C-14D007-AA", "SR3C-14D007-DA"):
      self.assertEqual(match_strategy(PscmIdentity("SR3C-14D003-AA", data_file)).level, SupportLevel.curvature)
    # data files whose numbers differ from the row's (read: the Raptor, the Expedition and Navigator): no row
    for data_file in ("SL3V-14D007-BC", "SL3V-14D007-AC", "RL14-14D007-AE", "RL14-14D007-EE", "RL14-14D007-GE", "VL14-14D007-GA"):
      m = match_strategy(PscmIdentity("RL14-14D003-AC", data_file))
      self.assertEqual((m.reason, m.plan), (strategy.UNKNOWN_DATA_FILE, strategy.FALLBACK_ROW))

  def test_another_level_of_a_known_strategy_is_the_fallback(self):
    """Ford changes the module's software over the air: the level before or after a row isn't that row."""
    for strategy_part in ("ML3V-14D003-BB", "ML3V-14D003-BE", "ML3V-14D003-B", "ML3V-14D003-BDA"):
      m = match_strategy(PscmIdentity(strategy_part, "ML34-14D007-EDL"))
      self.assertEqual((m.level, m.reason, m.plan), (SupportLevel.fallback, strategy.UNKNOWN_STRATEGY, strategy.FALLBACK_ROW))

  def test_another_data_file_is_the_fallback(self):
    m = match_strategy(PscmIdentity("ML3V-14D003-BD", "ML34-14D007-EDM"))
    self.assertEqual((m.level, m.reason, m.plan), (SupportLevel.fallback, strategy.UNKNOWN_DATA_FILE, strategy.FALLBACK_ROW))

  def test_no_answer_is_the_fallback(self):
    for identity in (PscmIdentity(), PscmIdentity("ML3V-14D003-BD", ""), PscmIdentity("", "ML34-14D007-EDL")):
      m = match_strategy(identity)
      self.assertEqual((m.level, m.reason, m.plan), (SupportLevel.fallback, strategy.NO_ANSWER, strategy.FALLBACK_ROW))

  def test_one_platform_two_modules(self):
    """The Explorer platform lists R1MC strategies beside M1MC; R1MC may be the 2025 Explorer's other
    module. It has no row, so it must not get the 2020-24 Explorer's."""
    self.assertIsNot(match_strategy(PscmIdentity("M1MC-14D003-AC", "MB5C-14D007-BD")).plan, strategy.FALLBACK_ROW)
    for level in ("AE", "AF", "AG", "AH"):
      self.assertIs(match_strategy(PscmIdentity(f"R1MC-14D003-{level}", "MB5C-14D007-BD")).plan, strategy.FALLBACK_ROW)

  def test_the_explorer_row_is_its_four_pairs(self):
    """The 2020-24 Explorer's row serves the pair its numbers were read from, an earlier level that steers the same
    way (confirmed), the 2023 level (confirmed equal to the first in every path number) and the earlier level with
    the 2020 data file (other control gains and a quicker rack, every number the row carries equal, confirmed), each
    with its own data file. A pair across them has no row, and the Aviator's data files on these
    programs are the Aviator's row."""
    row = match_strategy(PscmIdentity("M1MC-14D003-AC", "MB5C-14D007-BD")).plan
    self.assertEqual(row.vehicle, "Explorer 2020-24")
    m = match_strategy(PscmIdentity("L1MC-14D003-AL", "MB5C-14D007-BA", "M1MC-14D004-AB"))
    self.assertEqual((m.plan, m.level, m.reason), (row, SupportLevel.full, strategy.MATCHED))
    m = match_strategy(PscmIdentity("L1MC-14D003-AL", "LB5C-14D007-BM", "L1MC-14D004-AL"))
    self.assertEqual((m.plan, m.level, m.reason), (row, SupportLevel.full, strategy.MATCHED))
    for pair in (("L1MC-14D003-AL", "MB5C-14D007-BD"), ("M1MC-14D003-AC", "MB5C-14D007-BA"), ("M1MC-14D003-AC", "LB5C-14D007-BM"),
                 ("P1MC-14D003-AA", "MC5C-14D007-AD"), ("M1MC-14D003-AC", "PC5C-14D007-AB"), ("L1MC-14D003-AL", "MC5C-14D007-AD")):
      m = match_strategy(PscmIdentity(*pair))
      self.assertEqual((m.reason, m.plan), (strategy.UNKNOWN_DATA_FILE, strategy.FALLBACK_ROW), pair)
    self.assertEqual(match_strategy(PscmIdentity("L1MC-14D003-AK", "MB5C-14D007-BA")).reason, strategy.UNKNOWN_STRATEGY)
    m = match_strategy(PscmIdentity("P1MC-14D003-AA", "PB5C-14D007-NB"))
    self.assertEqual((m.plan, m.level, m.reason), (row, SupportLevel.full, strategy.MATCHED))
    self.assertEqual(match_strategy(PscmIdentity("P1MC-14D003-AA", "MB5C-14D007-BD")).plan, strategy.FALLBACK_ROW)  # not confirmed
    for data_file in ("PC5C-14D007-AB", "PC5C-14D007-CB"):  # the 2024 Aviator's: its own row
      self.assertEqual(match_strategy(PscmIdentity("P1MC-14D003-AA", data_file)).plan.vehicle, "Aviator 2020-24", data_file)

  def test_maverick_generations(self):
    """The 2022-24 Maverick's module has a row at the level that was confirmed; the level before it, seen
    on trucks, has none, and neither row serves the other generation."""
    m = match_strategy(PscmIdentity("NZ6C-14D003-AL", "NZ6C-14D007-ABD"))
    self.assertEqual(m.level, SupportLevel.full)
    self.assertEqual(m.plan.curvature_rate, 0.01)  # over three times the others': path angle has little left to carry
    self.assertIs(match_strategy(PscmIdentity("NZ6C-14D003-AK", "NZ6C-14D007-ABD")).plan, strategy.FALLBACK_ROW)
    self.assertIs(match_strategy(PscmIdentity("SZ1C-14D003-AE", "NZ6C-14D007-ABD")).plan, strategy.FALLBACK_ROW)

  def test_one_steering_law_two_vehicles(self):
    """The 2025 Maverick's module (SZ1C-14D003-AE) may steer as the 2025 Mach-E's (SJ9C-14D003-AD) does, but its own
    data file was never read, so it keeps the fallback, a Mach-E data file included."""
    self.assertEqual(match_strategy(PscmIdentity("SJ9C-14D003-AD", "SJ9C-14D007-AAF")).level, SupportLevel.curvature)
    m = match_strategy(PscmIdentity("SZ1C-14D003-AE", "SZ1C-14D007-AAD"))
    self.assertEqual((m.level, m.reason, m.plan), (SupportLevel.fallback, strategy.KEPT_ON_FALLBACK, strategy.FALLBACK_ROW))
    self.assertIs(match_strategy(PscmIdentity("SZ1C-14D003-AE", "SJ9C-14D007-AAF")).plan, strategy.FALLBACK_ROW)

  def test_the_mach_e_2021_22_starts_at_its_preview_floor(self):
    """LJ9C's module takes no lane-centering input until its second 0x3D6 frame, so its T falls at -2 s/s to its 3.5 s
    floor in 0.75 s, before openpilot's first frame on a car, and rises at 0.2 s/s to T max only 7.5 s after the first
    good frame (confirmed on GA + ANA, from its 0x3D6 frames): the row starts at the floor, and so does its panda
    curve."""
    plans = {match_strategy(PscmIdentity(*pair)).plan for pair in (
      ("LJ9C-14D003-GA", "LJ9C-14D007-ANA"), ("LJ9C-14D003-GA", "LJ9C-14D007-AMA"), ("LJ9C-14D003-GA", "LJ9C-14D007-ARA"),
      ("LJ9C-14D003-HA", "LJ9C-14D007-KNB"))}
    self.assertEqual(len(plans), 1)
    plan = plans.pop()
    assert plan.preview is not None
    self.assertEqual((plan.preview.t_start, plan.preview.t_min), (3.5, 3.5))
    self.assertEqual(M.PANDA_CURVES_T_START[plan.panda_gain_curve - 1], 3.5)

  def test_the_aviator_2020_24_and_the_2020_explorer_have_their_rows(self):
    """The Lincoln Aviator 2020-24's data files on the Explorer's two programs (M1MC-14D003-AC with MC5C-14D007-AD, -CC,
    -CD, -DD; P1MC-14D003-AA with PC5C-14D007-AB, -CB) and the 2020 Explorer's LB5C-14D007-BM on L1MC-14D003-AL, each
    taken from its own file and its whole lateral step confirmed against the module: the Aviator's six pairs are one
    row with path angle, its module shortening its preview time 20 s per 1/m of curvature where the Explorer files'
    shorten it 40, on the Explorer's panda bound (its curve and comma's cap: equal in every number the
    panda holds); LB5C-BM is the Explorer row's (every number equal). Each fell to the fallback before."""
    explorer = match_strategy(PscmIdentity("M1MC-14D003-AC", "MB5C-14D007-BD")).plan
    pairs = [("M1MC-14D003-AC", "MC5C-14D007-" + d) for d in ("AD", "CC", "CD", "DD")] + [
      ("P1MC-14D003-AA", "PC5C-14D007-" + d) for d in ("AB", "CB")]
    plans = set()
    for pair in pairs:
      with self.subTest(pair=pair):
        m = match_strategy(PscmIdentity(*pair))
        self.assertEqual((m.reason, m.level), (strategy.MATCHED, SupportLevel.full))
        plans.add(m.plan)
    self.assertEqual(len(plans), 1)
    aviator = plans.pop()
    self.assertEqual(aviator.vehicle, "Aviator 2020-24")
    self.assertTrue(aviator.uses_path_angle)
    assert aviator.preview is not None and explorer.preview is not None
    self.assertEqual((aviator.preview.t_max, aviator.preview.t_min, aviator.preview.t_per_curvature, aviator.preview.t_start),
                     (5.0, 3.0, 20.0, 0.0))
    self.assertAlmostEqual(aviator.preview.preview_time(0.02, 1), 4.6)       # the Explorer's module: 4.2
    self.assertAlmostEqual(explorer.preview.preview_time(0.02, 1), 4.2)
    self.assertEqual((aviator.panda_bound, aviator.panda_gain_curve, aviator.panda_limit), (5, 2, 4))
    self.assertEqual((aviator.panda_bound, aviator.panda_gain_curve, aviator.panda_limit),
                     (explorer.panda_bound, explorer.panda_gain_curve, explorer.panda_limit))
    self.assertEqual((aviator.ramp_type, aviator.takes_frame_at_once, aviator.curvature_rate, aviator.path_angle_rate),
                     (2, False, 0.003, 0.1))
    m = match_strategy(PscmIdentity("L1MC-14D003-AL", "LB5C-14D007-BM"))
    self.assertEqual((m.reason, m.level), (strategy.MATCHED, SupportLevel.full))
    self.assertIs(m.plan, explorer)

  def test_the_f150_2024_26_steers_with_path_angle(self):
    """RL14-14D003-AC on each of the ten data files the 2024-26 F-150 row covers: one row, full, with path angle on its
    own gain curve and bound (the whole step confirmed on ECD and EED, the other eight equal to ECD on every
    measurement), starting at T max 2.1 s (confirmed from power-up, its 0x3D6 frames included), and its
    own lateral acceleration table, the F-150 2021-23's point for point."""
    files = ("SL34-14D007-ECD", "SL34-14D007-BCD", "SL34-14D007-CCD", "SL34-14D007-EBD", "SL34-14D007-BAD", "SL34-14D007-EFD",
             "SL34-14D007-EAD", "SL34-14D007-EED", "TL34-14D007-BCA", "TL34-14D007-BDA")
    plans = set()
    for data_file in files:
      with self.subTest(data_file=data_file):
        m = match_strategy(PscmIdentity("RL14-14D003-AC", data_file))
        self.assertEqual((m.reason, m.level, m.plan.vehicle), (strategy.MATCHED, SupportLevel.full, "F-150 2024-26"))
        self.assertTrue(m.plan.uses_path_angle)
        self.assertEqual((m.plan.panda_bound, m.plan.panda_gain_curve, m.plan.panda_limit), (12, 9, 1))
        assert m.plan.preview is not None
        self.assertEqual((m.plan.preview.t_start, m.plan.preview.t_min, m.plan.preview.t_max), (2.1, 1.35, 2.1))
        plans.add(id(m.plan))
    self.assertEqual(len(plans), 1)
    self.assertEqual(M.PANDA_CURVES_T_START[8], 2.1)
    self.assertEqual(M.PANDA_CURVES_MARGIN[8], 1.13)

  def test_the_2025_26_explorers_have_their_own_limit_and_bound(self):
    """V1MC-14D003-AA on its five data files and R1MC-14D003-AH on T1MC-14D007-ABC / -FAB: each row curvature, its
    whole step confirmed engaged, taking 0x3D6 and 0x3CA as 16-byte frames (confirmed), so its panda caps at its module's
    own mode-1 table, limit table 8 (it differs from the F-150 2021-23's only at 220 km/h, 0.099975586 against 0.099853516), on bound 13 (no curve). Both rows
    appended, so no other table or bound renumbers."""
    pairs = [("V1MC-14D003-AA", "V1MC-14D007-" + d) for d in ("GAA", "ABB", "CBB", "CCB", "FAB")]
    pairs += [("R1MC-14D003-AH", "T1MC-14D007-ABC"), ("R1MC-14D003-AH", "T1MC-14D007-FAB")]
    for strategy_part, data_file in pairs:
      with self.subTest(data_file=data_file):
        m = match_strategy(PscmIdentity(strategy_part, data_file))
        self.assertEqual((m.reason, m.level, m.plan.uses_path_angle), (strategy.MATCHED, SupportLevel.curvature, False))
        self.assertEqual((m.plan.evidence, m.plan.panda_bound, m.plan.panda_gain_curve, m.plan.panda_limit), ("confirmed", 13, 0, 8))
    self.assertEqual(M.PANDA_LIMITS[7].lat_accel, (3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0, 0.099975586))
    self.assertEqual(M.PANDA_LIMITS[0].lat_accel[-1], 0.099853516)

  def test_the_mach_e_generations_never_share_a_row(self):
    """The 2021-24 Mach-E's rows are exact pairs: a data file under the other program level has no row,
    and neither generation is steered by the other's. The 2021-22 row (GA with ANA, AMA, ARA; HA with KNB) has
    path angle on its own preview; the 2023-24 row (FA) is curvature only."""
    early = (("LJ9C-14D003-GA", "LJ9C-14D007-ANA"), ("LJ9C-14D003-GA", "LJ9C-14D007-AMA"), ("LJ9C-14D003-HA", "LJ9C-14D007-KNB"),
             ("LJ9C-14D003-GA", "LJ9C-14D007-ARA"))
    for pair in early + (("LJ9C-14D003-FA", "LJ9C-14D007-VDA"), ("LJ9C-14D003-FA", "LJ9C-14D007-VBA")):
      m = match_strategy(PscmIdentity(*pair))
      if pair in early:
        self.assertEqual(m.level, SupportLevel.full)
        assert m.plan.preview is not None
        self.assertIs(m.plan.preview.module, M.PREVIEW_MACHE_2021)
      else:
        self.assertEqual((m.level, m.plan.preview), (SupportLevel.curvature, None))
      self.assertIsNot(m.plan, match_strategy(PscmIdentity("SJ9C-14D003-AD", "SJ9C-14D007-AAF")).plan)
    for pair in (("LJ9C-14D003-GA", "LJ9C-14D007-VDA"), ("LJ9C-14D003-FA", "LJ9C-14D007-ANA"), ("LJ9C-14D003-FA", "LJ9C-14D007-AMA"),
                 ("LJ9C-14D003-GA", "SJ9C-14D007-AAF"), ("SJ9C-14D003-AD", "LJ9C-14D007-ANA"), ("LJ9C-14D003-HA", "LJ9C-14D007-ANA"),
                 ("LJ9C-14D003-GA", "LJ9C-14D007-VBA"), ("LJ9C-14D003-FA", "LJ9C-14D007-ARA")):
      m = match_strategy(PscmIdentity(*pair))
      self.assertEqual((m.reason, m.plan), (strategy.UNKNOWN_DATA_FILE, strategy.FALLBACK_ROW), pair)
    for level in ("EA", "CC", "AK", "AM"):  # levels cars run that were never confirmed
      self.assertIs(match_strategy(PscmIdentity(f"LJ9C-14D003-{level}", "LJ9C-14D007-ANA")).plan, strategy.FALLBACK_ROW)

  def test_a_replaced_level_says_what_to_do(self):
    """The 2024 F-150's first software level has no row. Its reason names Ford's service message on
    the trucks whose calibration the message covers, and says the software is old on the others."""
    old = "RL34-14D003-AD"
    cases = (
      (PscmIdentity(old, "RL34-14D007-ECC", "RL34-14D004-EE"), strategy.SERVICE_MESSAGE_53105),
      (PscmIdentity(old, "RL34-14D007-BCD", "RL34-14D004-BE"), strategy.OLDER_SOFTWARE),
      (PscmIdentity(old, "RL34-14D007-ECD"), strategy.OLDER_SOFTWARE),  # the calibration wasn't answered
      (PscmIdentity(old), strategy.OLDER_SOFTWARE),                     # nor the data file
    )
    for identity, reason in cases:
      with self.subTest(identity=identity):
        m = match_strategy(identity)
        self.assertEqual((m.level, m.reason, m.plan), (SupportLevel.fallback, reason, strategy.FALLBACK_ROW))
    # the level Ford replaced it with keeps its row, whatever its calibration
    self.assertEqual(match_strategy(PscmIdentity("RL14-14D003-AC", "SL34-14D007-ECD", "SL34-14D004-EB")).reason, strategy.MATCHED)

  def test_the_f150s_level_ba_has_its_own_row_with_path_angle(self):
    """ML3V-14D003-BA with ML34-14D007-BDE, a 2021 F-150's, its whole lateral step confirmed against the module from
    start-up: it steers by the older library's law. Its own row on that exact pair only: path
    angle on with its own panda curve, no lateral acceleration limit (its module applies none: its limiter is switched
    off in BDE), ramp type 3 in its steering frames (that type sets only the ramp-out the module starts itself after a bad
    frame or a fault: BA 7 to 10 Nm/s on types 0 to 2, 50 on type 3, BD's 50 on every type; a disengage ramps at the
    type of the frame carrying request 0), never BD's numbers."""
    m = match_strategy(PscmIdentity("ML3V-14D003-BA", "ML34-14D007-BDE"))
    self.assertEqual((m.level, m.reason), (SupportLevel.full, strategy.MATCHED))
    row = m.plan
    self.assertEqual((row.vehicle, row.evidence, row.uses_path_angle, row.preview is not None, row.lat_accel_limit, row.ramp_type),
                     ("F-150 2021-23, level BA", "confirmed", True, True, None, 3))
    self.assertIs(M.PANDA_CURVES[row.panda_gain_curve - 1], M.PREVIEW_F150_2021_BA)
    self.assertEqual(M.PANDA_CURVES_T_START[row.panda_gain_curve - 1], 5.0)
    self.assertIsNot(row, match_strategy(PscmIdentity("ML3V-14D003-BD", "ML34-14D007-EDL")).plan)
    self.assertEqual([(s.strategy, s.data_file) for s in M.PREVIEW_F150_2021_BA.sources], [("ML3V-14D003-BA", "ML34-14D007-BDE")])
    self.assertNotEqual(M.PREVIEW_F150_2021_BA.k2, M.PREVIEW_F150_2021.k2)
    for identity in (PscmIdentity("ML3V-14D003-BA", "ML34-14D007-EDL"), PscmIdentity("ML3V-14D003-BD", "ML34-14D007-BDE")):
      self.assertEqual(match_strategy(identity).reason, strategy.UNKNOWN_DATA_FILE, identity)

  def test_the_f150s_level_bc_runs_the_fallback(self):
    """Most 2021-23 F-150s run ML3V-14D003-BC. Its whole step was confirmed against the module, but its data files
    ML34-14D007-BDH, -BKH and -EAH are not held and every number a row carries is in the data file, so those three
    rows are on the fallback: on any data file but PL3V-14D007-CB and ML34-14D007-BAJ (their own rows, below) it runs
    comma's stock path until that data file is read. Every row is exact pairs: none lends another's numbers."""
    for data_file in ("ML34-14D007-BDH", "ML34-14D007-BKH", "ML34-14D007-EAH", "ML34-14D007-EDL"):
      m = match_strategy(PscmIdentity("ML3V-14D003-BC", data_file))
      self.assertIs(m.plan, strategy.FALLBACK_ROW, data_file)
      self.assertEqual(m.level, SupportLevel.fallback, data_file)
    self.assertEqual([row.vehicle for row in strategy.STRATEGY_TABLE if any(d == strategy.ANY_DATA_FILE for _, d in row.modules)], [])
    self.assertEqual([r.vehicle for r in M.ROWS if r.lent], [])

  def test_the_f150s_level_bc_with_cb_has_its_own_row_with_path_angle(self):
    """ML3V-14D003-BC with PL3V-14D007-CB, a 2023 F-150's, BC's steering and limiter confirmed against the module from
    start-up with CB: its own row on that exact pair only, path angle on with its
    own panda curve (the tenth) and bound (14), comma's cap (its module's limiter is switched off in CB, confirmed), ramp
    type 3 as on BA."""
    m = match_strategy(PscmIdentity("ML3V-14D003-BC", "PL3V-14D007-CB"))
    self.assertEqual((m.level, m.reason), (SupportLevel.full, strategy.MATCHED))
    row = m.plan
    self.assertEqual((row.vehicle, row.evidence, row.uses_path_angle, row.lat_accel_limit, row.ramp_type, row.panda_gain_curve,
                      row.panda_bound), ("F-150 2021-23, level BC (CB)", "confirmed", True, None, 3, 10, 14))
    self.assertIs(M.PANDA_CURVES[row.panda_gain_curve - 1], M.PREVIEW_F150_2021_BC_CB)
    self.assertEqual([(s.strategy, s.data_file) for s in M.PREVIEW_F150_2021_BC_CB.sources], [("ML3V-14D003-BC", "PL3V-14D007-CB")])

  def test_the_f150s_level_bc_with_baj_has_its_own_row_on_bas_curve(self):
    """ML3V-14D003-BC with ML34-14D007-BAJ, a 2023 F-150's, BC's steering and limiter confirmed against the module from
    start-up with BAJ: its own row on that exact pair only, path angle on. Its preview
    is BA's (BDE's) in every number the panda holds, so it shares BA's panda curve (the fifth) and bound (8): no curve,
    bound or curvature cap of its own. Comma's cap (its module's limiter is switched off in BAJ, confirmed), ramp type 3
    as on BA."""
    m = match_strategy(PscmIdentity("ML3V-14D003-BC", "ML34-14D007-BAJ"))
    self.assertEqual((m.level, m.reason), (SupportLevel.full, strategy.MATCHED))
    row = m.plan
    self.assertEqual((row.vehicle, row.evidence, row.uses_path_angle, row.lat_accel_limit, row.ramp_type, row.panda_gain_curve,
                      row.panda_bound), ("F-150 2021-23, level BC (BAJ)", "confirmed", True, None, 3, 5, 8))
    ba = match_strategy(PscmIdentity("ML3V-14D003-BA", "ML34-14D007-BDE")).plan
    self.assertEqual((row.panda_gain_curve, row.panda_bound), (ba.panda_gain_curve, ba.panda_bound))
    self.assertIs(M.PANDA_CURVES[row.panda_gain_curve - 1], M.PREVIEW_F150_2021_BA)
    self.assertEqual(M.PANDA_CURVES_CURVATURE_MAX[row.panda_gain_curve - 1], 1.0)
    self.assertEqual([(s.strategy, s.data_file) for s in M.PREVIEW_F150_2021_BC_BAJ.sources], [("ML3V-14D003-BC", "ML34-14D007-BAJ")])

  def test_the_escapes_earlier_level_has_its_own_row_on_the_corsairs_data_file_only(self):
    """PZ11-14D003-EA (2023-24 Escapes and Corsairs) doesn't steer by the 2025 Escape's control law: its own is a PID
    on curvature after the older path numbers. With the Corsair's data file PZ11-14D007-CBD, its whole step confirmed
    against the module, it has its own row on that exact pair, path
    angle on: its own curve (the eleventh) and bound (15), whose limit table equals the 2025 Escape's (the third), ramp
    type 0 (release 50 Nm/s on every type, confirmed), T at its 3 s floor at start. The Escape's own PZ11-14D007-ABC has
    its own row (the next test); any other data file on EA stays on the fallback, and the 2025 row stays its own."""
    m = match_strategy(PscmIdentity("PZ11-14D003-EA", "PZ11-14D007-CBD"))
    self.assertEqual((m.level, m.reason), (SupportLevel.full, strategy.MATCHED))
    row = m.plan
    self.assertEqual((row.vehicle, row.evidence, row.uses_path_angle, row.ramp_type, row.panda_gain_curve, row.panda_limit,
                      row.panda_bound, row.takes_frame_at_once), ("Corsair 2023-24", "confirmed", True, 0, 11, 3, 15, False))
    self.assertIs(row.lat_accel_limit, M.LIMIT_CORSAIR_2023)
    self.assertIs(M.PANDA_CURVES[row.panda_gain_curve - 1], M.PREVIEW_CORSAIR_2023)
    self.assertEqual(M.PANDA_CURVES_CURVATURE_MAX[row.panda_gain_curve - 1], 1.0)  # its upper preview distance is over its lower
    assert row.preview is not None
    self.assertEqual(row.preview.t_start, row.preview.t_min)
    self.assertEqual([(s.strategy, s.data_file) for s in M.PREVIEW_CORSAIR_2023.sources], [("PZ11-14D003-EA", "PZ11-14D007-CBD")])
    for data_file in ("PZ11-14D007-EAD",):
      m = match_strategy(PscmIdentity("PZ11-14D003-EA", data_file))
      self.assertEqual((m.level, m.plan), (SupportLevel.fallback, strategy.FALLBACK_ROW), data_file)
    fc = match_strategy(PscmIdentity("PZ11-14D003-FC", "PZ11-14D007-EAD")).plan
    self.assertEqual(fc.vehicle, "Escape 2025")
    self.assertIsNot(fc, row)

  def test_the_2023_escape_has_its_own_row_on_the_mache_2021s_curve_and_bound(self):
    """PZ11-14D003-EA with the Escape's own data file PZ11-14D007-ABC, a 2023 Escape's: its whole path-angle set
    confirmed against the module. ABC's preview
    equals the 2021-22 Mach-E's number for number (T 5 s, floor 3.5 s, 30 / 60 to 150 m, K2 = 4/d), so the row shares
    that curve (the eighth) and bound (11); its limit table is the 2025 Escape's (the third). Ramp type 0 (release
    3 Nm/s on every type, confirmed), T at its 3.5 s floor at start, no curvature cap (upper distance over lower)."""
    m = match_strategy(PscmIdentity("PZ11-14D003-EA", "PZ11-14D007-ABC"))
    self.assertEqual((m.level, m.reason), (SupportLevel.full, strategy.MATCHED))
    row = m.plan
    self.assertEqual((row.vehicle, row.evidence, row.uses_path_angle, row.ramp_type, row.panda_gain_curve, row.panda_limit,
                      row.panda_bound, row.takes_frame_at_once), ("Escape 2023-24", "confirmed", True, 0, 8, 3, 11, False))
    self.assertIs(row.lat_accel_limit, M.LIMIT_ESCAPE_2023)
    self.assertIs(M.PANDA_CURVES[row.panda_gain_curve - 1], M.PREVIEW_MACHE_2021)
    self.assertEqual(M.PANDA_CURVES_CURVATURE_MAX[row.panda_gain_curve - 1], 1.0)
    assert row.preview is not None
    self.assertEqual(row.preview.t_start, row.preview.t_min)
    fields = ("t_max", "t_min", "t_per_curvature", "t_precision", "t_rise", "t_fall", "speeds_kph", "d_low", "d_high",
              "k2_distances", "k2", "curvature_rate", "path_angle_rate")
    self.assertEqual([getattr(M.PREVIEW_ESCAPE_2023, f) for f in fields], [getattr(M.PREVIEW_MACHE_2021, f) for f in fields])
    self.assertEqual((M.LIMIT_ESCAPE_2023.speeds_kph, M.LIMIT_ESCAPE_2023.lat_accel), (M.LIMIT_ESCAPE_2025.speeds_kph, M.LIMIT_ESCAPE_2025.lat_accel))
    self.assertEqual([(s.strategy, s.data_file) for s in M.PREVIEW_ESCAPE_2023.sources], [("PZ11-14D003-EA", "PZ11-14D007-ABC")])
    mache = match_strategy(PscmIdentity("LJ9C-14D003-GA", "LJ9C-14D007-AMA")).plan
    self.assertEqual((mache.panda_gain_curve, mache.panda_bound), (row.panda_gain_curve, row.panda_bound))
    self.assertIsNot(mache, row)

  def test_lx6c_has_its_own_row_not_the_mavericks(self):
    """LX6C-14D003-AL steers as the 2022-24 Maverick's module does (confirmed), with its own data file's numbers: its own row, by the exact
    pair only, path angle on as on the other older-library rows, the module's own curvature rate and learner start,
    and no lateral acceleration limit of its own, so the panda's cap holds."""
    m = match_strategy(PscmIdentity("LX6C-14D003-AL", "LX6C-14D007-CAH"))
    maverick = match_strategy(PscmIdentity("NZ6C-14D003-AL", "NZ6C-14D007-ABD")).plan
    row = m.plan
    self.assertEqual((m.level, m.reason), (SupportLevel.full, strategy.MATCHED))
    self.assertIsNot(row, maverick)
    self.assertTrue(row.uses_path_angle)
    self.assertEqual((row.curvature_rate, row.lat_accel_limit), (0.003, None))
    assert row.preview is not None
    # its preview: 42 m at 30 km/h on a straight, 30 m at 30 km/h past a 1,230 m radius (T at its 3.5 s floor)
    self.assertAlmostEqual(row.preview.preview_distance(30 / 3.6, row.preview.preview_time(0., 1)), 42., places=1)
    t = row.preview.preview_time(1 / 1230., 1)
    self.assertAlmostEqual(t, 3.5, places=2)
    self.assertAlmostEqual(row.preview.preview_distance(30 / 3.6, t), 30., places=1)
    for pair in (("LX6C-14D003-AF", "LX6C-14D007-CAD"), ("LX6C-14D003-AH", "LX6C-14D007-CAE"), ("LX6C-14D003-AK", "LX6C-14D007-CAG"),
                 ("LX6C-14D003-AL", "LX6C-14D007-CAG"), ("LX6C-14D003-AL", "NZ6C-14D007-ABD")):
      self.assertIs(match_strategy(PscmIdentity(*pair)).plan, strategy.FALLBACK_ROW, pair)

  def test_a_row_can_pin_the_calibration(self):
    row = strategy.StrategyRow("test", (("AAAA-14D003-AA", "AAAA-14D007-AA"),), SupportLevel.curvature, "none",
                               calibrations=("AAAA-14D004-AB",))
    match = lambda cal: match_strategy(PscmIdentity("AAAA-14D003-AA", "AAAA-14D007-AA", cal), (row,)).plan  # noqa: E731
    self.assertIs(match("AAAA-14D004-AB"), row)
    self.assertIs(match("AAAA-14D004-AC"), strategy.FALLBACK_ROW)
    self.assertIs(match(""), strategy.FALLBACK_ROW)

  def test_the_fallback_is_a_plan_of_its_own(self):
    """A module without a row is steered by the fallback's row: the path message, comma's constants,
    and nothing of a module's own."""
    row = match_strategy(PscmIdentity("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA")).plan
    self.assertIs(row, strategy.FALLBACK_ROW)
    self.assertEqual((row.ramp_type, row.precision), (0, 1))
    self.assertEqual((row.preview, row.lat_accel_limit), (None, None))

  def test_part_numbers_in_fords_form(self):
    """Ford's part numbers use every letter but I and O, W included (e.g. the 2024-25 Ranger's
    camera calibrations T1WT-14H103-BBA and N1WT-14H103-BBE, a W in the prefix; SL3T-13D061-HAW, a W in the suffix).
    A read's answer is the part number padded with zeros."""
    for s in ("T1WT-14H103-BBA", "N1WT-14H103-BBE", "SL3T-13D061-HAW", "ML3V-14D003-BD", "RB3C-14D007-ECB"):
      with self.subTest(part=s):
        self.assertEqual(strategy.part_number(s.encode() + b"\x00" * 9), s)
    for s in ("ML3V-14D003-BO", "MI3V-14D003-BD", "ML3V-14DOO3-BD"):  # I and O are not Ford's letters
      with self.subTest(part=s):
        self.assertEqual(strategy.part_number(s.encode()), "")

  def test_rows_are_consistent(self):
    seen = set()
    for row in strategy.STRATEGY_TABLE:
      with self.subTest(row=row.vehicle):
        self.assertTrue(row.modules)
        for s, d in row.modules:
          self.assertNotIn((s, d), seen)
          seen.add((s, d))
          self.assertEqual(strategy.part_number(s.encode()), s)
          if d != strategy.ANY_DATA_FILE:
            self.assertEqual(strategy.part_number(d.encode()), d)
          self.assertNotIn(s, strategy.SUPERSEDED)
        self.assertTrue(row.ramp_type in range(4))
        self.assertTrue(row.precision in (0, 1))
        self.assertTrue(row.note)
        if row.lat_accel_limit is not None:
          self.assertEqual(len(row.lat_accel_limit.lat_accel), len(row.lat_accel_limit.speeds_kph))
        if row.preview is not None:
          # a preview only on a row that was confirmed against the module itself
          self.assertEqual(row.level, SupportLevel.full)
          self.assertGreater(row.curvature_rate, 0)
          self.assertGreater(row.path_angle_rate, 0)
          self.assertEqual((len(row.preview.d_low), len(row.preview.d_high)), (len(row.preview.speeds_kph),) * 2)
        if row.level == SupportLevel.fallback:
          self.assertEqual((row.ramp_type, row.precision), (strategy.FALLBACK_RAMP_TYPE, strategy.FALLBACK_PRECISION))

  def test_no_row_gain_is_above_the_pandas(self):
    """The panda bounds path angle with its module's own curve: no row's own gain may exceed it, at any speed, in
    the row's shortest preview, nor at the module's preview time when it starts (the 2020-24 Explorer's is 0: its
    lower distance at every speed, confirmed)."""
    from ..core.limits import path_angle_gain_max
    for row in strategy.STRATEGY_TABLE:
      if not row.uses_path_angle:
        continue
      assert row.preview is not None
      for v10 in range(620):  # to 220 km/h
        v = v10 / 10
        for t in (row.preview.preview_time(1., 0), row.preview.preview_time(1., 1), row.preview.t_start):
          gain = row.preview.path_angle_gain(v, t)
          self.assertLessEqual(gain, path_angle_gain_max(v, row.panda_gain_curve) + 1e-9, (row.vehicle, v, t))

  def test_preview(self):
    """The 2021 F-150's preview at points of its module's own calibration. Its K2 is the
    module's table by distance, 1.96 / d at 10, 20 ... 80, 100 and 150 m and straight between them, so
    at the 15 m of town speeds it is 0.147, not 1.96 / 15 = 0.131."""
    p = match_strategy(PscmIdentity("ML3V-14D003-BD", "ML34-14D007-EDL")).plan.preview
    assert p is not None
    self.assertAlmostEqual(p.preview_time(0., 1), 1.8)
    self.assertAlmostEqual(p.preview_time(0., 0), 2.0)
    self.assertAlmostEqual(p.preview_time(0.01, 1), 1.35)
    self.assertAlmostEqual(p.path_angle_gain(15 / 3.6, 2.0), 0.147, places=4)    # 15 m, between 10 and 20
    self.assertAlmostEqual(p.path_angle_gain(30 / 3.6, 1.8), 0.08165, places=4)  # 25 m, between 20 and 30
    self.assertAlmostEqual(p.path_angle_gain(100 / 3.6, 1.35), 0.0392, places=4)  # 50 m, a point of the table
    self.assertAlmostEqual(p.path_angle_gain(100 / 3.6, 2.0), 0.0392 + (0.0327 - 0.0392) * 5.6 / 10, places=4)  # 55.6 m
    self.assertAlmostEqual(p.path_angle_gain(60 / 3.6, 1.35), 0.049 + (0.0392 - 0.049) * 1.7 / 10, places=4)    # 41.7 m
    # BD starts at T max (confirmed). The same table is in the Lightning's data file, whose module is
    # confirmed too: its row takes BD's preview, its curve and T at start
    self.assertEqual(p.t_start, p.t_max)
    self.assertTrue(("RL38-14D003-AA", "RL38-14D007-DD") in [(s.strategy, s.data_file) for s in M.PREVIEW_F150_2021.sources])
    lightning = match_strategy(PscmIdentity("RL38-14D003-AA", "RL38-14D007-DD")).plan
    self.assertEqual((lightning.preview, lightning.uses_path_angle, lightning.panda_gain_curve), (p, True, 1))

  def test_the_rows_read_since_the_table_was_built(self):
    """Pairs read since the table was built: the 2026 Maverick on the 2025
    Bronco Sport's row (its steering confirmed against the module on AAG, confirmed; its own wheelbase and ratio the module applies itself), and
    the 2026 Explorer at curvature with its module's limit table, which holds the 2025 Explorer's numbers."""
    bronco = match_strategy(PscmIdentity("RZ1C-14D003-AC", "RZ1C-14D007-AAF")).plan
    m = match_strategy(PscmIdentity("SZ1C-14D003-AE", "SZ1C-14D007-AAG"))
    self.assertEqual((m.plan, m.level, m.reason), (bronco, SupportLevel.full, strategy.MATCHED))
    for data_file in ("SZ1C-14D007-AAD", "SZ1C-14D007-AAE", "SZ1C-14D007-ABE"):  # the 2025 Maverick's: still kept on the fallback
      self.assertEqual(match_strategy(PscmIdentity("SZ1C-14D003-AE", data_file)).level, SupportLevel.fallback)
    explorer_2025 = match_strategy(PscmIdentity("V1MC-14D003-AA", "V1MC-14D007-GAA")).plan
    for data_file in ("T1MC-14D007-ABC", "T1MC-14D007-FAB"):
      m = match_strategy(PscmIdentity("R1MC-14D003-AH", data_file))
      self.assertEqual((m.level, m.reason), (SupportLevel.curvature, strategy.MATCHED), data_file)
      self.assertEqual((m.plan.vehicle, m.plan.preview, m.plan.uses_path_angle), ("Explorer 2026", None, False))
      assert m.plan.lat_accel_limit is not None and explorer_2025.lat_accel_limit is not None  # narrows the type for ty
      self.assertEqual(m.plan.lat_accel_limit.lat_accel, explorer_2025.lat_accel_limit.lat_accel)
    self.assertIs(match_strategy(PscmIdentity("R1MC-14D003-AH", "V1MC-14D007-GAA")).plan, strategy.FALLBACK_ROW)
    # the 2026 Mach-E (SJ9C-14D003-BA with CAA), confirmed equal to the 2025's: its row
    mach_e_2025 = match_strategy(PscmIdentity("SJ9C-14D003-AD", "SJ9C-14D007-AAF")).plan
    m = match_strategy(PscmIdentity("SJ9C-14D003-BA", "SJ9C-14D007-CAA"))
    self.assertEqual((m.plan, m.level, m.reason), (mach_e_2025, SupportLevel.curvature, strategy.MATCHED))
    # and CBA with SJ9C-14D003-BA: confirmed, equal to CAA, its limit read from its own file
    self.assertIs(match_strategy(PscmIdentity("SJ9C-14D003-BA", "SJ9C-14D007-CBA")).plan, mach_e_2025)

  def test_the_transit_is_known_and_not_supported(self):
    """The 2024 Transit's module (KK21-14D003-AM) has no lane centering: it doesn't act on 0x3D3, and
    answers Denied whatever is sent (confirmed). Its pairs are still recognized, so
    the owner is told why; nothing of its own is sent. Another level (the vans' installed -AL) has no row."""
    for data_file in ("LK41-14D007-AH", "NK41-14D007-BC"):
      m = match_strategy(PscmIdentity("KK21-14D003-AM", data_file))
      self.assertEqual((m.row.vehicle if m.row else None, m.level, m.reason, m.plan),
                       ("Transit and E-Transit 2024", SupportLevel.not_supported, strategy.NOT_SUPPORTED, strategy.FALLBACK_ROW), data_file)
    self.assertEqual(match_strategy(PscmIdentity("KK21-14D003-AL", "LK41-14D007-AH")).reason, strategy.UNKNOWN_STRATEGY)

  def test_no_module_number_is_typed(self):
    """Every pair, table, rate and start time the library or the panda uses is an object of the generated files
    (core/module_tables.py, safety/ford_gain_curves.h), generated outside this repo from each module's own
    calibration and the confirmed results: the rows are the generated rows, strategy.py types no data file and no strategy outside the
    support row's superseded levels, and neither layer types a module's start time."""
    import pathlib
    import re
    lib = pathlib.Path(strategy.__file__).parent.parent
    src = (lib / "core" / "strategy.py").read_text()
    superseded = src[src.index("SUPERSEDED:"):src.index("def _superseded_reason")]
    code = "\n".join(line for line in src.replace(superseded, "").splitlines() if not line.lstrip().startswith("#"))
    self.assertEqual(re.findall(r"[A-Z0-9]{4}-14D00[0-9]-[A-Z]{2,3}", code), [])
    for path in ("core/limits.py", "safety/ford.h", "safety/lateral.h"):
      self.assertNotIn("PREVIEW_TIME_AT_START", (lib / path).read_text(), path)
    self.assertEqual([(r.vehicle, r.modules) for r in strategy.STRATEGY_TABLE], [(r.vehicle, r.pairs) for r in M.ROWS])
    for row in strategy.STRATEGY_TABLE:
      self.assertTrue(row.lat_accel_limit is None or any(row.lat_accel_limit is v for v in vars(M).values()), row.vehicle)
      self.assertTrue(row.preview is None or any(row.preview.module is v for v in vars(M).values()), row.vehicle)

  def test_each_rows_evidence_level(self):
    """The level of what each row rests on (confirmed: confirmed against the module itself before any drive; read:
    taken from its own calibration, not yet confirmed; unread: no file held), generated with the row: data only, the
    path angle switch is its own input."""
    expect = {"F-150 2021-23": "confirmed", "Ranger 2024-25": "confirmed", "Mustang 2024": "confirmed",
              "Explorer 2020-24": "confirmed",  # its lateral step confirmed against the module
              "Aviator 2020-24": "confirmed",  # its lateral step confirmed against the module
              "F-150 2024-26": "confirmed",  # its steering and limiter confirmed against the module
              # LJ9C-GA, -FA, -HA from start-up to engaged torque
              "Mustang Mach-E 2021-22": "confirmed", "Mustang Mach-E 2023-24": "confirmed",
              # confirmed on each row's own pairs
              "Bronco Sport 2025": "confirmed", "Escape 2025": "confirmed", "Mustang Mach-E 2025": "confirmed",
              # each its whole steering step from power-up: the Maverick's with NZ6C-14D007-ABD, LX6C-AL's with CAH
              "Maverick 2022-24": "confirmed", "Corsair, Escape and Bronco Sport 2020-22": "confirmed",
              "Transit and E-Transit 2024": "confirmed",  # KK21-AM from power-up
              "Super Duty 2023": "confirmed", "Super Duty 2025": "confirmed",  # PC3C-BG and -BH, each with its own data file
              "F-150 2021-23, level BA": "confirmed",  # BA + BJ + BDE, its whole lateral step from start-up
              "F-150 Lightning": "confirmed",  # RL38 + AC + DD / AD, its whole lateral step from start-up
              "Mustang 2025": "confirmed",  # SR3C + AB + AA / DA, steering and limiter from start-up
              # V1MC-AA + GAA and R1MC-AH + T1MC-ABC / FAB, the whole step engaged, taking 16-byte 0x3D6 and 0x3CA
              "Explorer 2025": "confirmed", "Explorer 2026": "confirmed",
              # level BC: every row number is in the pair's data file, which is not held: what the row rests on is
              # unread, and the row is the fallback
              "F-150 2021-23, level BC (BDH)": "unread", "F-150 2021-23, level BC (BKH)": "unread",
              "F-150 2021-23, level BC (EAH)": "unread",
              # BC + PL3V-AA + CB: steering and limiter from start-up with CB
              "F-150 2021-23, level BC (CB)": "confirmed",
              # BC + BAJ: the same with BAJ
              "F-150 2021-23, level BC (BAJ)": "confirmed",
              # EA + EAA + CBD: start-up, steering and limiter
              "Corsair 2023-24": "confirmed",
              # EA + EAA + ABC (the 2023 Escape's own data file): the same with ABC
              "Escape 2023-24": "confirmed"}
    for row in strategy.STRATEGY_TABLE:
      self.assertEqual(row.evidence, expect.get(row.vehicle, "read"), row.vehicle)

  def test_a_row_carries_one_timing_number(self):
    """No row carries a lag: the four ways the old lags were made (a model step with a fitted servo, a
    fleet delay fit, dead time plus a time constant, a model with a fitted plant) were each fitted, and
    nothing steers by it. The one timing number a row keeps is where the delay learner starts."""
    for row in strategy.STRATEGY_TABLE:
      self.assertFalse(hasattr(row, "lag") or hasattr(row, "learner_start"), row.vehicle)

  def test_a_row_with_a_proven_limit_table_carries_it(self):
    """The 2025 Mustang's limited-mode table is the F-150's."""
    mustang = match_strategy(PscmIdentity("SR3C-14D003-AA", "SR3C-14D007-AA")).plan
    f150 = match_strategy(PscmIdentity("ML3V-14D003-BD", "ML34-14D007-EDL")).plan
    assert mustang.lat_accel_limit is not None and f150.lat_accel_limit is not None  # narrows the type for ty
    self.assertEqual(mustang.lat_accel_limit.lat_accel, f150.lat_accel_limit.lat_accel)
    limit = mustang.lat_accel(130 / 3.6)
    assert limit is not None  # narrows the type for ty
    self.assertAlmostEqual(limit, 2.2, delta=1e-4)  # 2.1999512, its calibration's 1/8192 step

  def test_older_library_previews(self):
    """The older library's rows at points a model of each module gives: preview distance on a straight and in a curve that takes the preview time
    to its minimum."""
    # the generated previews, whether or not their row has path angle on
    rows = {"M1MC": Preview.from_module(M.PREVIEW_EXPLORER_2020, 0.), "RB3C": Preview.from_module(M.PREVIEW_RANGER, 5.),
            "NZ6C": Preview.from_module(M.PREVIEW_MAVERICK_2022, 5.)}
    cases = (  # row, km/h, curvature, distance
      ("M1MC", 30, 0., 85.), ("M1MC", 80, 0., 112.), ("M1MC", 130, 0., 140.), ("M1MC", 100, 0.05, 85.),
      ("RB3C", 15, 0., 29.17), ("RB3C", 20, 0., 31.67), ("RB3C", 30, 0., 42.), ("RB3C", 80, 0., 106.5), ("RB3C", 30, 0.01, 40.),
      ("RB3C", 100, 0.01, 84.),
      ("NZ6C", 15, 0., 30.), ("NZ6C", 60, 0., 84.), ("NZ6C", 130, 0., 150.), ("NZ6C", 60, 0.01, 58.8),
    )
    for name, v_kph, curvature, distance in cases:
      with self.subTest(row=name, v_kph=v_kph, curvature=curvature):
        p = rows[name]
        self.assertAlmostEqual(p.preview_distance(v_kph / 3.6, p.preview_time(curvature, 1)), distance, places=1)

  def test_upper_distance_wins_only_past_it(self):
    """The modules clamp in this order: past the upper table the distance is the upper table; below it,
    at least the lower one, also where the lower table is above the upper."""
    p = strategy.Preview(t_max=5., t_min=3., t_per_curvature=0., t_precision=0., t_rise=0.2, d_low=(50.,) * 8, d_high=(40.,) * 8,
                         k2_table=((10., 20., 30., 40., 50., 60.), (0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667)))
    self.assertAlmostEqual(p.preview_distance(10 / 3.6, 5.), 50.)   # 14 m of travel: the lower table
    self.assertAlmostEqual(p.path_angle_gain(10 / 3.6, 5.), 0.08)
    self.assertAlmostEqual(p.preview_distance(60 / 3.6, 5.), 40.)   # 84 m of travel: the upper table
    self.assertAlmostEqual(p.path_angle_gain(60 / 3.6, 5.), 0.1)


@unittest.skipUnless(host.NAME == "sunnypilot", "sunnypilot's car-init hook")
class TestNotSupported(unittest.TestCase):
  def test_a_module_that_takes_no_lane_message_runs_dashcam_only(self):
    """A row marked not supported: the car-init hook makes the car dashcam only. The 2024 Transit's is."""
    from ..hosts.sunnypilot import safety_param
    row = strategy.StrategyRow("test", (("AAAA-14D003-AA", "AAAA-14D007-AA"),), SupportLevel.not_supported, "none")
    for module, dashcam in ((("AAAA-14D003-AA", "AAAA-14D007-AA"), True), (("AAAA-14D003-AB", "AAAA-14D007-AA"), False)):
      with self.subTest(module=module):
        CP = car_params(module=module)
        with mock.patch.object(safety_param, "match_car", lambda CP: match_car(CP, (row,))):
          host.init_car(CP, structs.CarParamsSP(), FIRMWARE)
        self.assertEqual(CP.dashcamOnly, dashcam)
    CP = car_params(module=("KK21-14D003-AM", "LK41-14D007-AH"))
    host.init_car(CP, structs.CarParamsSP(), FIRMWARE)
    self.assertTrue(CP.dashcamOnly)
    # with firmware control switched off, BluePilot's own lateral steers it, as bp-dev does
    CP = car_params(module=("KK21-14D003-AM", "LK41-14D007-AH"))
    host.init_car(CP, structs.CarParamsSP(), FIRMWARE_OFF)
    self.assertFalse(CP.dashcamOnly)


class TestFirmwareQuery(unittest.TestCase):
  @host.needs("steering module firmware query")
  def test_the_rows_key_comes_from_the_firmware_query(self):
    """The row's key is the steering module's answers to Ford's firmware query: F188 matched, F10A and F124 logged,
    under the brand "ford" (car/ford/values.py FW_QUERY_CONFIG). Before: only the start-up read's own brand."""
    from .harness import ford_fw_entries
    from ...car.ford.values import FW_QUERY_CONFIG
    CP = car_params(module=None)
    CP.carFw = ford_fw_entries({DID_STRATEGY: b"ML3V-14D003-BD\x00", DID_DATA_FILE: b"ML34-14D007-EDL\x00",
                                DID_CALIBRATION: b"ML34-14D004-EP\x00"})
    m = match_car(CP)
    self.assertEqual((m.identity.strategy, m.identity.data_file, m.identity.calibration),
                     ("ML3V-14D003-BD", "ML34-14D007-EDL", "ML34-14D004-EP"))
    assert m.row is not None
    self.assertEqual(m.row.vehicle, "F-150 2021-23")
    asked = {bytes(r.request[-1]): r for r in FW_QUERY_CONFIG.requests if structs.CarParams.Ecu.eps in r.whitelist_ecus}
    for did in (DID_DATA_FILE, DID_CALIBRATION):
      r = asked[bytes([0x22]) + did.to_bytes(2, "big")]
      self.assertEqual((r.logging, r.bus, r.whitelist_ecus), (True, 0, [structs.CarParams.Ecu.eps]))

  @host.needs("no cached Ford firmware")
  def test_a_ford_never_starts_from_cached_firmware(self):
    """openpilot reuses its cached CarParams whenever the VIN is known; a Ford's steering module is updated over the
    air, so a Ford's firmware is queried at every start (car/car_helpers.py fingerprint)."""
    from ...car import car_helpers
    calls = []
    cached = car_params()
    cached.carVin = "test-car-1"
    with mock.patch.object(car_helpers, "get_vin", lambda *a: calls.append("vin") or (0, 0, cached.carVin)), \
         mock.patch.object(car_helpers, "get_present_ecus", lambda *a: set()), \
         mock.patch.object(car_helpers, "get_fw_versions_ordered", lambda *a: calls.append("fw") or []), \
         mock.patch.object(car_helpers, "can_fingerprint", lambda *a: (None, {})):
      for brand in ("ford", "toyota"):
        calls.clear()
        cached.brand = brand
        car_helpers.fingerprint(lambda wait_for_one=False: [], lambda *a: None, lambda *a: None, cached, None)
        self.assertEqual(calls, ["vin", "fw"] if brand == "ford" else [], brand)

  @host.needs("no cached Ford firmware")
  def test_a_replayed_ford_route_takes_its_cached_firmware(self):
    """Process replay (REPLAY=1) gives card the route's own CarParams and no module answers a query: a Ford keeps
    its cached firmware there, as every brand does (without it a replayed Ford route fingerprinted as nothing).
    REPLAY=0 is not process replay: the module is asked."""
    from ...car import car_helpers
    for replay, queried in (("1", []), ("0", ["vin", "fw"])):
      calls = []
      cached = car_params()
      cached.carVin = "test-car-1"
      with self.subTest(replay=replay), \
           mock.patch.object(car_helpers, "get_vin", lambda *a, calls=calls, cached=cached: calls.append("vin") or (0, 0, cached.carVin)), \
           mock.patch.object(car_helpers, "get_present_ecus", lambda *a: set()), \
           mock.patch.object(car_helpers, "get_fw_versions_ordered", lambda *a, calls=calls: calls.append("fw") or []), \
           mock.patch.object(car_helpers, "can_fingerprint", lambda *a: (None, {})), \
           mock.patch.dict("os.environ", {"REPLAY": replay}):
        cached.brand = "ford"
        out = car_helpers.fingerprint(lambda wait_for_one=False: [], lambda *a: None, lambda *a: None, cached, None)
        self.assertEqual(calls, queried)
        if not queried:
          self.assertEqual(len(out[3]), len(cached.carFw))


class TestLastAnswer(unittest.TestCase):
  """A steering module that misses the start-up read keeps its row: the part numbers it last answered on this car
  (the host's record, by VIN) are given back (strategy.fill_from_last_answer)."""
  VIN = "test-car-1"
  LAST = {"vin": VIN, "strategy": "ML3V-14D003-BD", "dataFile": "ML34-14D007-EDL", "calibration": "ML34-14D004-EP"}

  def _car(self, answers):
    from .harness import ford_fw_entries
    CP = car_params(module=None)
    CP.carVin = self.VIN
    CP.carFw = ford_fw_entries(answers)
    return CP

  def test_a_missed_strategy_is_given_back(self):
    """An F-150 start where F10A and F124 answered, F188 not. The row is the F-150's, path angle and all."""
    CP = self._car({DID_DATA_FILE: b"ML34-14D007-EDL\x00", DID_CALIBRATION: b"ML34-14D004-EP\x00"})
    self.assertEqual(match_car(CP).reason, strategy.NO_ANSWER)
    self.assertTrue(strategy.fill_from_last_answer(CP, self.LAST))
    m = match_car(CP)
    self.assertEqual((m.identity.strategy, m.identity.data_file), ("ML3V-14D003-BD", "ML34-14D007-EDL"))
    self.assertTrue(m.identity.from_last_answer)
    assert m.row is not None
    self.assertEqual(m.row.vehicle, "F-150 2021-23")
    given = [fw for fw in CP.carFw if bytes(fw.request[0]) == strategy.LAST_ANSWER_MARK]
    self.assertEqual(len(given), 3)
    self.assertTrue(all(fw.logging for fw in given))

  def test_no_answer_at_all_is_given_back(self):
    CP = self._car({})
    self.assertTrue(strategy.fill_from_last_answer(CP, self.LAST))
    row = match_car(CP).row
    assert row is not None
    self.assertEqual(row.vehicle, "F-150 2021-23")

  def test_an_answer_that_differs_from_the_record_gives_nothing_back(self):
    """A part number the module answered at this start that isn't the record's is a sign of new software: the record's
    others would pair with it into an identity the module never answered, so the start takes the fallback."""
    cases = {
      "another data file": {DID_DATA_FILE: b"ML34-14D007-EEE\x00"},
      "another strategy": {DID_STRATEGY: b"ML3V-14D003-BE\x00", DID_CALIBRATION: b"ML34-14D004-EP\x00"},
      # the same strategy, another calibration, no data file (a reflash the start-up read half missed)
      "another calibration": {DID_STRATEGY: b"ML3V-14D003-BD\x00", DID_CALIBRATION: b"ML34-14D004-EQ\x00"},
    }
    for name, answers in cases.items():
      with self.subTest(name):
        CP = self._car(answers)
        n = len(CP.carFw)
        before = match_car(CP)
        self.assertFalse(strategy.fill_from_last_answer(CP, self.LAST))
        self.assertEqual(len(CP.carFw), n)
        m = match_car(CP)
        self.assertEqual((m.level, m.reason), (before.level, before.reason))
        self.assertFalse(m.identity.from_last_answer)
        self.assertEqual(m.level, SupportLevel.fallback)

  def test_answers_that_match_the_record_fill_the_rest(self):
    """Strategy and calibration answered as the record has them, the data file missed: the row, path angle and all."""
    CP = self._car({DID_STRATEGY: b"ML3V-14D003-BD\x00", DID_CALIBRATION: b"ML34-14D004-EP\x00"})
    self.assertTrue(strategy.fill_from_last_answer(CP, self.LAST))
    m = match_car(CP)
    self.assertEqual((m.identity.strategy, m.identity.data_file), ("ML3V-14D003-BD", "ML34-14D007-EDL"))
    assert m.row is not None
    self.assertEqual(m.row.vehicle, "F-150 2021-23")

  def test_a_calibration_the_record_lacks_is_not_a_difference(self):
    CP = self._car({DID_CALIBRATION: b"ML34-14D004-EP\x00"})
    self.assertTrue(strategy.fill_from_last_answer(CP, dict(self.LAST, calibration="")))

  def test_nothing_is_given_back_when_it_answered(self):
    CP = self._car({DID_STRATEGY: b"ML3V-14D003-BD\x00", DID_DATA_FILE: b"ML34-14D007-EDL\x00"})
    n = len(CP.carFw)
    self.assertFalse(strategy.fill_from_last_answer(CP, self.LAST))
    self.assertEqual(len(CP.carFw), n)
    self.assertFalse(match_car(CP).identity.from_last_answer)

  def test_only_for_the_same_vin_and_a_whole_record(self):
    from ...car.vin import VIN_UNKNOWN
    cases = {
      "another VIN": dict(self.LAST, vin="test-car-2"),
      "no record": None,
      "no strategy kept": dict(self.LAST, strategy=""),
      "no data file kept": dict(self.LAST, dataFile=""),
      "not a part number": dict(self.LAST, strategy="no answer"),
    }
    for name, last in cases.items():
      with self.subTest(name):
        CP = self._car({})
        self.assertFalse(strategy.fill_from_last_answer(CP, last))
        self.assertEqual(match_car(CP).reason, strategy.NO_ANSWER)
    CP = self._car({})
    CP.carVin = VIN_UNKNOWN
    self.assertFalse(strategy.fill_from_last_answer(CP, dict(self.LAST, vin=VIN_UNKNOWN)))

  def test_car_init_gives_it_back_and_names_the_row_to_the_panda(self):
    """sunnypilot's car init reads the record from its init params (FordLateralSupport) before the row is chosen."""
    from ..hosts.sunnypilot import safety_param
    CP = self._car({DID_DATA_FILE: b"ML34-14D007-EDL\x00"})
    without = structs.CarParamsSP()
    host.init_car(self._car({DID_DATA_FILE: b"ML34-14D007-EDL\x00"}), without, FIRMWARE)
    given = structs.CarParamsSP()
    host.init_car(CP, given, {**FIRMWARE, safety_param.LAST_ANSWER_PARAM: self.LAST})
    self.assertEqual(without.safetyParam, CLASSIC)  # no row: BluePilot's own lateral and its check
    self.assertTrue(given.safetyParam & FordSafetyFlagsSP.BP_FIRMWARE)
    self.assertTrue(match_car(CP).identity.from_last_answer)


if __name__ == "__main__":
  unittest.main()
