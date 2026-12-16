"""The table rows take every number of a module's own from core/module_tables.py, generated from the modules'
own calibration, and type none of it."""
import unittest

from ..core import module_tables, strategy
from ..core.module_tables import ModuleLimit, ModulePreview

PREVIEWS = [v for v in vars(module_tables).values() if isinstance(v, ModulePreview)]
LIMITS = [v for v in vars(module_tables).values() if isinstance(v, ModuleLimit)]
ROW_LIMITS = [t for t in LIMITS if t is not module_tables.LIMIT_FALLBACK_CURVE_SPEED]  # each read from its own module
# Pairs a row serves whose data file is not held: the row takes the
# numbers of another pair, by the project's choice (the row's comment says which and why).
NOT_READ = {("ML3V-14D003-BC", strategy.ANY_DATA_FILE)}


def _interp(x, xs, ys):
  return strategy._interp(x, tuple(xs), tuple(ys))


def _table_for(row, tables):
  """The generated table read from one of the row's pairs; the BC row's is the BD row's (its comment)."""
  pairs = set(row.modules) - NOT_READ or {("ML3V-14D003-BD", "ML34-14D007-EDL")}
  found = [t for t in tables if pairs & {(s.strategy, s.data_file) for s in t.sources}]
  return found[0] if len(found) == 1 else None


class TestModuleTables(unittest.TestCase):
  def test_every_row_number_is_the_modules_own(self):
    """A row's preview, rates and limit table are the numbers of its module's own calibration, on the
    module's own speed axes: not rounded, not resampled."""
    for row in strategy.STRATEGY_TABLE:
      with self.subTest(row=row.vehicle):
        if row.preview is not None:
          t = _table_for(row, PREVIEWS)
          self.assertIsNotNone(t)
          p = row.preview
          for name in ("t_max", "t_min", "t_per_curvature", "t_precision", "t_rise", "speeds_kph", "d_low", "d_high"):
            self.assertEqual(getattr(p, name), getattr(t, name), name)
          self.assertEqual((row.curvature_rate, row.path_angle_rate), (t.curvature_rate, t.path_angle_rate))
        if row.lat_accel_limit is not None:
          t = _table_for(row, ROW_LIMITS)
          self.assertIsNotNone(t)
          for v_kph in range(251):
            v = v_kph / 3.6
            self.assertEqual(row.lat_accel(v), _interp(v * 3.6, t.speeds_kph, t.lat_accel), v_kph)

  def test_every_row_steers_by_its_modules_k2_table(self):
    """K2 is the module's own table read straight between its points at the module's preview distance
    (the clamps in the module's order: past the upper it is the upper, else at least the lower), not a
    K2 * d constant. Over each row's speeds, curvatures and precision bit."""
    for row in strategy.STRATEGY_TABLE:
      if row.preview is None:
        continue
      p, t = row.preview, _table_for(row, PREVIEWS)
      with self.subTest(row=row.vehicle):
        for v_kph in range(1, 221, 3):
          for curvature in (0., 0.0005, 0.002, 0.005, 0.02):
            for precision in (0, 1):
              T = p.preview_time(curvature, precision)
              d = 0.28 * v_kph * T
              d_high = _interp(v_kph, t.speeds_kph, t.d_high)
              d = d_high if d > d_high else max(d, _interp(v_kph, t.speeds_kph, t.d_low))
              self.assertAlmostEqual(p.path_angle_gain(v_kph / 3.6, T), _interp(d, t.k2_distances, t.k2), places=12,
                                     msg=(v_kph, curvature, precision, d))

  def test_the_limit_is_what_the_newer_library_applies(self):
    """The 2021-23 and 2024-26 F-150s' modules apply the mode-1 limit in 1/4096 steps, truncated: at 220 km/h they
    apply 0.0998535 where their calibration holds 0.0999756 (confirmed).
    The other points are even 1/8192 values, which they apply as they are."""
    for limit in (module_tables.LIMIT_F150_2021, module_tables.LIMIT_F150_2024):
      self.assertAlmostEqual(limit.lat_accel[-1], 0.0998535, places=7)
      self.assertEqual(limit.lat_accel[:-1], (3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0))

  def test_rows_refer_to_the_generated_tables(self):
    """Nothing of a module's own is typed in the table: each row holds the generated objects themselves."""
    for row in strategy.STRATEGY_TABLE:
      with self.subTest(row=row.vehicle):
        if row.preview is not None:
          self.assertIs(row.preview.module, _table_for(row, PREVIEWS))
        if row.lat_accel_limit is not None:
          self.assertIs(row.lat_accel_limit, _table_for(row, ROW_LIMITS))

  def test_the_fallback_curve_speed_is_the_lowest_module_limit(self):
    """The fallback's curve speed plans for the lowest of every held module's mode-1 limit at each speed: never above
    any module's table (read straight between its points), equal to the lowest at each of its own points, and
    sourced from every table. A row with a module keeps its own limit."""
    fallback = module_tables.LIMIT_FALLBACK_CURVE_SPEED
    self.assertEqual({(s.strategy, s.data_file) for s in fallback.sources},
                     {(s.strategy, s.data_file) for t in ROW_LIMITS for s in t.sources})
    for kph in range(251):
      lowest = min(_interp(kph, t.speeds_kph, t.lat_accel) for t in ROW_LIMITS)
      got = strategy.fallback_curve_speed_lat_accel(kph / 3.6)
      self.assertLessEqual(got, lowest + 1e-6, kph)
      if kph in fallback.speeds_kph:
        self.assertAlmostEqual(got, lowest, places=6, msg=kph)
    self.assertAlmostEqual(strategy.fallback_curve_speed_lat_accel(130 / 3.6), 1.75, places=4)

  def test_each_table_was_read_from_every_pair_it_serves(self):
    """Every pair of a row whose data file is held is among the sources of the row's tables."""
    for row in strategy.STRATEGY_TABLE:
      with self.subTest(row=row.vehicle):
        for table in (row.preview.module if row.preview is not None else None, row.lat_accel_limit):
          if table is not None:
            read = {(s.strategy, s.data_file) for s in table.sources}
            self.assertLessEqual(set(row.modules) - NOT_READ, read)

  def test_tables_name_their_sources(self):
    for table in PREVIEWS + LIMITS:
      self.assertTrue(table.sources)
      for s in table.sources:
        self.assertEqual(strategy.part_number(s.strategy.encode()), s.strategy)
        self.assertEqual(strategy.part_number(s.data_file.encode()), s.data_file)
        self.assertRegex(s.sha256, r"^[0-9a-f]{64}$")
      self.assertTrue(all(a < b for a, b in zip(table.speeds_kph, table.speeds_kph[1:], strict=False)))


if __name__ == "__main__":
  unittest.main()


class TestTableInvariants(unittest.TestCase):
  """What every generated table must hold, whatever a regeneration brings: no lateral acceleration limit above comma's
  cap, no part number a prefix of another in one lookup, and the panda's tables as many as the controller's."""

  def test_no_lateral_acceleration_limit_above_commas_cap(self):
    import re
    from pathlib import Path
    from ..core import limits
    for limit in LIMITS:
      self.assertLessEqual(max(limit.lat_accel), limits.MAX_LATERAL_ACCEL, limit.sources)
    header = (Path(__file__).resolve().parents[1] / "safety" / "ford_limit_tables.h").read_text()
    values = [float(x) for row in re.findall(r"\.lat_accel = \{([^}]*)\}", header) for x in row.split(",")]
    self.assertTrue(values)
    self.assertLessEqual(max(values), round(limits.MAX_LATERAL_ACCEL, 4))  # comma's cap as the header writes it

  def test_no_part_number_is_a_prefix_of_another_in_one_lookup(self):
    """A read part number is matched whole (strategy.part_number), but a key that is the start of another key in the
    same lookup would still name two modules by one answer cut short."""
    pairs = [pair for row in strategy.STRATEGY_TABLE for pair in row.modules]
    lookups = {
      "strategy": {s for s, _ in pairs} | set(strategy.SUPERSEDED),  # match_strategy reads both by the strategy
      "data file": {d for _, d in pairs if d != strategy.ANY_DATA_FILE},
      "status on 0x417": set(module_tables.LIMIT_STATUS_ON_0X417),
    }
    for name, keys in lookups.items():
      with self.subTest(lookup=name):
        self.assertTrue(keys)
        self.assertEqual([(a, b) for a in keys for b in keys if a != b and b.startswith(a)], [])

  def test_the_pandas_tables_are_as_many_as_the_controllers(self):
    import re
    from pathlib import Path
    safety = Path(__file__).resolve().parents[1] / "safety"
    for header, count, init, python in (("ford_bounds.h", "FORD_BP_BOUND_COUNT", "FORD_BP_BOUNDS_INIT", module_tables.PANDA_BOUNDS),
                                        ("ford_gain_curves.h", "FORD_BP_GAIN_CURVE_COUNT", "FORD_BP_GAIN_CURVES_INIT", module_tables.PANDA_CURVES),
                                        ("ford_limit_tables.h", "FORD_BP_LIMIT_TABLE_COUNT", "FORD_BP_LIMIT_TABLES_INIT", module_tables.PANDA_LIMITS)):
      with self.subTest(header=header):
        text = (safety / header).read_text()
        defined = re.search(rf"#define {count} ([0-9]+)U", text)
        assert defined is not None
        entries = text[text.index(f"#define {init}"):]
        entries = entries[:entries.index("\n}") + 2]
        self.assertEqual(int(defined[1]), len(python))
        self.assertEqual(len(re.findall(r"^\s*\{", entries, re.M)), len(python))  # one entry a line, each opening with {
