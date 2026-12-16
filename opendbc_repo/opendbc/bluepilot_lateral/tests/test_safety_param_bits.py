import re
import unittest
from pathlib import Path

from ...car import structs
from . import host
from ..core import limits, module_tables
from ..core.values_ext import FordSafetyFlagsSP, bound_of
from ...car.ford.values import CAR
from .harness import CLASSIC, EXPLORER, F150_2021, FIRMWARE, FIRMWARE_OFF, UNKNOWN, car_params, firmware_bits

# the 2025-26 Explorer's platform is BluePilot's Ford car code's (host.FORD_CAR_CODE): its rows skip on a host without it
EXPLORER_MK6_5 = getattr(CAR, "FORD_EXPLORER_MK6_5", None)

SAFETY = Path(__file__).resolve().parents[1] / "safety"


def _c_const(text, name):
  m = re.search(rf"{name}\s*=?\s*(\d+)U?\s*;?", text)
  assert m is not None, name
  return int(m.group(1))


def _name(table) -> str:
  """The module_tables constant this preview or limit table is ("comma's cap" for None: a module with no limit)."""
  if table is None:
    return "comma's cap"
  return next(n for n, v in vars(module_tables).items() if v is table)


# Every bound number assigned, as it was first given, written by hand: (gain curve, CAN FD limit table) by the names of
# their generated constants (None: none). Append a line for a new number; never change or remove one: a number is what
# car init sends the panda, so it must keep meaning the same bound
REGISTERED = (
  ("PREVIEW_F150_2021", "LIMIT_F150_2021"),         # 1: F-150 2021-23 (BD), F-150 Lightning
  (None, "LIMIT_BRONCO_SPORT_2025"),                # 2: Bronco Sport 2025, Mustang Mach-E 2025
  (None, "LIMIT_ESCAPE_2025"),                      # 3: Escape 2025, Mustang Mach-E 2023-24
  (None, "LIMIT_F150_2021"),                        # 4: F-150 2024-26, Mustang 2025
  ("PREVIEW_EXPLORER_2020", "comma's cap"),         # 5: Explorer 2020-24
  ("PREVIEW_MAVERICK_2022", "LIMIT_MAVERICK_2022"), # 6: Maverick 2022-24
  ("PREVIEW_LX6C", "comma's cap"),                  # 7: Corsair, Escape and Bronco Sport 2020-22
  ("PREVIEW_F150_2021_BA", "comma's cap"),          # 8: F-150 2021-23, level BA
  ("PREVIEW_RANGER", "LIMIT_RANGER"),               # 9: Ranger 2024-25
  ("PREVIEW_MUSTANG_2024", "LIMIT_MUSTANG_2024"),   # 10: Mustang 2024
  ("PREVIEW_MACHE_2021", "LIMIT_ESCAPE_2025"),      # 11: Mustang Mach-E 2021-22 (its own table equals the Escape 2025's)
  ("PREVIEW_F150_2024", "LIMIT_F150_2021"),         # 12: F-150 2024-26 (its own table equals the F-150 2021-23's)
  (None, "LIMIT_EXPLORER_2025"),                    # 13: Explorer 2025, Explorer 2026 (equal point for point)
  ("PREVIEW_F150_2021_BC_CB", "comma's cap"),       # 14: F-150 2021-23, level BC (CB)
  ("PREVIEW_CORSAIR_2023", "LIMIT_ESCAPE_2025"),    # 15: Corsair 2023-24 (its own table equals the Escape 2025's)
)


class TestSafetyParamBits(unittest.TestCase):
  """The startup bits are written on both sides (Python here, C in ford_bp_init). Pin them to each other."""

  def test_python_and_c_agree(self):
    ford_h = (SAFETY / "ford.h").read_text()
    classic_h = (SAFETY / "classic" / "ford.h").read_text()
    self.assertEqual(_c_const(ford_h, "FORD_PARAM_SP_BP_FIRMWARE"), FordSafetyFlagsSP.BP_FIRMWARE)
    self.assertEqual(_c_const(ford_h, "FORD_PARAM_SP_BP_BOUND_SHIFT"), FordSafetyFlagsSP.BP_BOUND_SHIFT)
    self.assertEqual(_c_const(ford_h, "FORD_PARAM_SP_BP_BOUND"), FordSafetyFlagsSP.BOUND_MAX)
    self.assertEqual(_c_const(ford_h, "FORD_PARAM_SP_BPC_BITS"),
                     FordSafetyFlagsSP.BP_LATERAL | FordSafetyFlagsSP.PINION_GEOMETRY | FordSafetyFlagsSP.STEER_ANGLE_CURVATURE)
    self.assertEqual(_c_const(classic_h, "FORD_PARAM_SP_BPC_LATERAL"), FordSafetyFlagsSP.BP_LATERAL)
    self.assertEqual(_c_const(classic_h, "FORD_PARAM_SP_BPC_STEER_ANGLE_CURVATURE"), FordSafetyFlagsSP.STEER_ANGLE_CURVATURE)
    self.assertEqual((FordSafetyFlagsSP.BP_BOUND, FordSafetyFlagsSP.BP_FIRMWARE, FordSafetyFlagsSP.BP_LATERAL,
                      FordSafetyFlagsSP.BOUND_MAX), (0x1F << 7, 0x40, 0x20, 31))
    # the three fields don't overlap: classic's 0-5, firmware's bit 6, the bound's 7-11
    fields = (FordSafetyFlagsSP.STEER_ANGLE_CURVATURE, FordSafetyFlagsSP.PINION_GEOMETRY, FordSafetyFlagsSP.BP_LATERAL,
              FordSafetyFlagsSP.BP_FIRMWARE, FordSafetyFlagsSP.BP_BOUND)
    for i, a in enumerate(fields):
      for b in fields[i + 1:]:
        self.assertEqual(a & b, 0)
    self.assertLess(FordSafetyFlagsSP.BP_BOUND, 1 << 16)  # inside sunnypilot's and IQ.Pilot's 16 bits
    # the generated bounds: Python's and the panda's the same size, inside the field
    bounds_h = (SAFETY / "ford_bounds.h").read_text()
    self.assertEqual(_c_const(bounds_h, "FORD_BP_BOUND_COUNT"), len(limits.PANDA_BOUNDS))
    self.assertLessEqual(len(limits.PANDA_BOUNDS), FordSafetyFlagsSP.BOUND_MAX)

  def test_the_numbers_are_append_only(self):
    """Every number assigned keeps the pair it was first given (REGISTERED, by hand): a new pair appends a number, and
    a number is never reused, renumbered or dropped. Every generated number has its pin: one added without a pin fails
    here, so its pair can't change afterwards unseen."""
    self.assertEqual(len(module_tables.PANDA_BOUNDS), len(REGISTERED))
    for number, (curve, limit) in enumerate(REGISTERED, start=1):
      c, lim = module_tables.PANDA_BOUNDS[number - 1]
      with self.subTest(number=number):
        self.assertEqual(None if c == 0 else _name(module_tables.PANDA_CURVES[c - 1]), curve)
        self.assertEqual(None if lim == 0 else _name(module_tables.PANDA_LIMITS[lim - 1]), limit)
    self.assertEqual(len(set(module_tables.PANDA_BOUNDS)), len(module_tables.PANDA_BOUNDS))  # one number a pair
    self.assertNotIn((0, 0), module_tables.PANDA_BOUNDS)  # no bound is 0, never a number

  def test_an_unpinned_or_changed_number_fails(self):
    """The append-only test above fails on a generated number that has no hand-written pin in REGISTERED (a pin must
    be added with every number) and on a pinned number whose pair changed; the tables as generated pass."""
    from unittest import mock

    def fails(bounds):
      with mock.patch.object(module_tables, "PANDA_BOUNDS", bounds):
        result = unittest.TestResult()
        TestSafetyParamBits("test_the_numbers_are_append_only").run(result)
      return not result.wasSuccessful()
    generated = tuple(module_tables.PANDA_BOUNDS)
    self.assertFalse(fails(generated))
    for unpinned in ((1, 2), (1, 3)):  # a new pair appended with no pin, and the same number given another pair
      with self.subTest(unpinned=unpinned):
        self.assertTrue(fails(generated + (unpinned,)))
    curve, limit = generated[-1]
    self.assertTrue(fails(generated[:-1] + ((curve, limit % len(module_tables.PANDA_LIMITS) + 1),)))  # the last pin's pair changed

  def test_every_number_round_trips(self):
    """Every number 1-31 comes back as itself beside the firmware bit, in bits 7-11 only, so it fits sunnypilot's and
    IQ.Pilot's 16 bits; 0 is no bound. BluePilot's own lateral's bits never carry one."""
    for number in range(FordSafetyFlagsSP.BOUND_MAX + 1):
      bits = firmware_bits(number)
      self.assertEqual(bound_of(bits), number)
      self.assertEqual(bits & ~(FordSafetyFlagsSP.BP_FIRMWARE | FordSafetyFlagsSP.BP_BOUND), 0)
      self.assertLess(bits, 1 << 16)
    self.assertEqual(bound_of(FordSafetyFlagsSP.BP_FIRMWARE), 0)
    self.assertEqual(bound_of(CLASSIC | FordSafetyFlagsSP.PINION_GEOMETRY | FordSafetyFlagsSP.STEER_ANGLE_CURVATURE), 0)

  def test_starpilot_carries_bluepilots_own_lateral(self):
    """StarPilot carries seven bits (hosts/starpilot/safety_param.py): BluePilot's own lateral's six. It doesn't read
    the steering module, and firmware control's bits don't fit, so firmware control is never asked for there."""
    from ..hosts.starpilot.safety_param import BP_SAFETY_PARAM_MASK
    all_classic = CLASSIC | FordSafetyFlagsSP.PINION_GEOMETRY | FordSafetyFlagsSP.STEER_ANGLE_CURVATURE
    self.assertEqual(all_classic & ~BP_SAFETY_PARAM_MASK, 0)
    self.assertNotEqual(firmware_bits(1) & ~BP_SAFETY_PARAM_MASK, 0)


def bound_bits(CP) -> int:
  """The row's bound number, as every host sends it."""
  from ..core.strategy import match_car
  return match_car(CP).plan.panda_bound


class TestInitFordSafetyParamSp(unittest.TestCase):
  """The startup bits the host adapter's car-init hook gives ford_bp_init."""

  def _param_sp(self, params_dict, brand="ford", fingerprint=CAR.FORD_F_150_MK14, module=F150_2021):
    CP = car_params(fingerprint, module) if brand == "ford" else structs.CarParams()
    CP.brand, CP.carFingerprint = brand, fingerprint
    return host.startup_bits(CP, params_dict)

  def test_bp_lateral_on_unless_disabled(self):
    # BD's row with firmware control on: its bound, 1 (path angle on its own curve, its own lateral acceleration table)
    on = firmware_bits(1)
    self.assertEqual(self._param_sp(FIRMWARE), on)
    for off in (True, 1, "1", "true", " True "):
      self.assertEqual(self._param_sp({**FIRMWARE, "disable_BP_lat_UI": off}), 0)
      self.assertEqual(self._param_sp({"disable_BP_lat_UI": off}), 0)
    for v in (False, 0, None, "0", "false", ""):
      self.assertEqual(self._param_sp({**FIRMWARE, "disable_BP_lat_UI": v}), on)
      self.assertEqual(self._param_sp({**FIRMWARE_OFF, "disable_BP_lat_UI": v}), CLASSIC)

  def test_firmware_control_is_off_by_default(self):
    """A fresh device (nothing stored), or a value that can't be read: "Database Tuning" is off (its default), so a
    module with a row keeps BluePilot's own lateral until the driver turns the setting on."""
    for v in (None, "", "maybe"):
      params = {} if v is None else {"FordPrefFirmwareLateral": v}
      self.assertEqual(self._param_sp(params), CLASSIC)

  def test_a_stored_off_keeps_bluepilots_own_lateral(self):
    """A driver who switched "Database Tuning" off keeps it off: BluePilot's own lateral on every Ford, a row's module
    included, with its pinion source where the setting asks for it and the platform has a geometry row."""
    for v in ("0", "false", False, 0):
      self.assertEqual(self._param_sp({"FordPrefFirmwareLateral": v}), CLASSIC)
    pinion = self._param_sp({**FIRMWARE_OFF, "FordPrefSteerAngleCurvature": "1"})
    self.assertEqual(pinion, CLASSIC | FordSafetyFlagsSP.STEER_ANGLE_CURVATURE | (8 << FordSafetyFlagsSP.PINION_GEOMETRY_SHIFT))
    # with firmware control on and a row, the pinion setting is not read: firmware control measures on 0x077
    self.assertEqual(self._param_sp({**FIRMWARE, "FordPrefSteerAngleCurvature": "1"}), firmware_bits(1))
    # with it on and no row, BluePilot's own lateral, the pinion source with it
    self.assertEqual(self._param_sp({**FIRMWARE, "FordPrefSteerAngleCurvature": "1"}, module=UNKNOWN), pinion)

  def test_a_module_without_a_row_runs_bluepilots_own_lateral(self):
    """A module without a table row (no answer, or software not in the table) gets BluePilot's own lateral and its
    check, with firmware control on or off. A row gets firmware control's bit and its bound, with it on."""
    for fingerprint in (CAR.FORD_F_150_MK14, CAR.FORD_EXPLORER_MK6, CAR.FORD_MAVERICK_MK1):
      for module in (UNKNOWN, None):
        self.assertEqual(self._param_sp(FIRMWARE, fingerprint=fingerprint, module=module), CLASSIC)
        self.assertEqual(self._param_sp({}, fingerprint=fingerprint, module=module), CLASSIC)
        self.assertEqual(self._param_sp(FIRMWARE_OFF, fingerprint=fingerprint, module=module), CLASSIC)
    rl14 = ("RL14-14D003-AC", "SL34-14D007-ECD")
    self.assertEqual(self._param_sp(FIRMWARE, fingerprint=CAR.FORD_F_150_MK14, module=rl14), firmware_bits(12))

  def test_a_row_whose_bound_the_panda_lacks_runs_bluepilots_own_lateral(self):
    """A row naming a bound number past the panda's table (or past the field's 5 bits) is unusable, as a row kept on
    the fallback: BluePilot's own lateral, never firmware control with another bound or none."""
    import dataclasses
    from unittest import mock
    from ..core import strategy
    for number in (len(module_tables.PANDA_BOUNDS) + 1, FordSafetyFlagsSP.BOUND_MAX + 1):
      rows = tuple(dataclasses.replace(r, panda_bound=number) if r.panda_bound == 1 else r for r in strategy.STRATEGY_TABLE)
      with self.subTest(number=number), mock.patch.object(strategy, "STRATEGY_TABLE", rows):
        self.assertEqual(self._param_sp(FIRMWARE), CLASSIC)
    self.assertEqual(self._param_sp(FIRMWARE), firmware_bits(1))  # the table as built: its bound

  def test_each_row_sends_its_bound(self):
    """Each row's bound number, and the curve and table the panda holds for it, written by hand; a row without one sends
    firmware control's bit alone, the fallback BluePilot's own lateral. The same on every host."""
    from .harness import F150_2021_BA, LIGHTNING, LX6C, MAVERICK, MUSTANG_2024, RANGER
    for car, module, number, curve, table in (
        (CAR.FORD_F_150_MK14, F150_2021, 1, 1, 1), (CAR.FORD_F_150_LIGHTNING_MK1, LIGHTNING, 1, 1, 1),
        (CAR.FORD_BRONCO_SPORT_MK1, ("RZ1C-14D003-AC", "RZ1C-14D007-AAF"), 2, 0, 2),
        (CAR.FORD_ESCAPE_MK4_5, ("PZ11-14D003-FC", "PZ11-14D007-EAD"), 3, 0, 3),
        (CAR.FORD_ESCAPE_MK4_5, ("PZ11-14D003-EA", "PZ11-14D007-CBD"), 15, 11, 3),  # the 2023-24 Corsair: its own curve
        (CAR.FORD_ESCAPE_MK4_5, ("PZ11-14D003-EA", "PZ11-14D007-ABC"), 11, 8, 3),  # the 2023 Escape: the Mach-E 2021-22's bound
        (CAR.FORD_F_150_MK14, ("RL14-14D003-AC", "SL34-14D007-ECD"), 12, 9, 1),
        (CAR.FORD_F_150_MK14, ("RL14-14D003-AC", "TL34-14D007-BDA"), 12, 9, 1),
        (EXPLORER_MK6_5, ("V1MC-14D003-AA", "V1MC-14D007-GAA"), 13, 0, 8),  # confirmed: its own table, no curve
        (EXPLORER_MK6_5, ("R1MC-14D003-AH", "T1MC-14D007-ABC"), 13, 0, 8),
        (CAR.FORD_F_150_MK14, ("SR3C-14D003-AA", "SR3C-14D007-AA"), 4, 0, 1),     # the Mustang 2025's module
        (CAR.FORD_MUSTANG_MACH_E_MK1, ("SJ9C-14D003-AD", "SJ9C-14D007-AAF"), 2, 0, 2),
        (CAR.FORD_MUSTANG_MACH_E_MK1, ("LJ9C-14D003-GA", "LJ9C-14D007-ANA"), 11, 8, 3),
        (CAR.FORD_MUSTANG_MACH_E_MK1, ("LJ9C-14D003-HA", "LJ9C-14D007-KNB"), 11, 8, 3),
        (CAR.FORD_MUSTANG_MACH_E_MK1, ("LJ9C-14D003-FA", "LJ9C-14D007-VDA"), 3, 0, 3),
        (CAR.FORD_EXPLORER_MK6, EXPLORER, 5, 2, 4), (CAR.FORD_MAVERICK_MK1, MAVERICK, 6, 3, 5),
        (CAR.FORD_EXPLORER_MK6, ("L1MC-14D003-AL", "LB5C-14D007-BM"), 5, 2, 4),  # the 2020 Explorer: the Explorer's row
        (CAR.FORD_EXPLORER_MK6, ("M1MC-14D003-AC", "MC5C-14D007-AD"), 5, 2, 4),  # the Aviator: the Explorer's bound
        (CAR.FORD_EXPLORER_MK6, ("P1MC-14D003-AA", "PC5C-14D007-CB"), 5, 2, 4),
        (CAR.FORD_ESCAPE_MK4, LX6C, 7, 4, 4), (CAR.FORD_F_150_MK14, F150_2021_BA, 8, 5, 4),
        (CAR.FORD_RANGER_MK2, RANGER, 9, 6, 6),
        (CAR.FORD_F_150_MK14, MUSTANG_2024, 10, 7, 7),  # no opendbc Mustang platform: its module on the F-150
        (CAR.FORD_F_150_MK14, ("ML3V-14D003-BC", "ML34-14D007-BDH"), "stock", 0, 0),  # no row: the fallback
        (CAR.FORD_F_150_MK14, UNKNOWN, "stock", 0, 0)):
      with self.subTest(module=module):
        if car is None:
          self.skipTest("the host has no FORD_EXPLORER_MK6_5")
        bits = host.startup_bits(car_params(car, module), FIRMWARE)
        if number == "stock":
          self.assertEqual(bits, CLASSIC)  # no row: BluePilot's own lateral
          continue
        self.assertEqual(bits, firmware_bits(number))
        self.assertEqual(limits.PANDA_BOUNDS.get(number, (0, 0)), (curve, table))
        if curve:
          self.assertTrue(curve in limits.GAIN_CURVES)

  def test_rows_send_their_own_limit_table(self):
    """A row's bound names its own confirmed lateral acceleration table (comma's cap for a module without one); a read
    row (none since the 2025-26 Explorer's were confirmed) and the fallback have none (comma's cap on CAN FD). Every
    host sends it: StarPilot's and IQ.Pilot's, which sent no table before bound numbers, now send the row's own."""
    from ..core.values_ext import ford_safety_param
    from .harness import F150_2021_BA, LIGHTNING, RANGER
    tables = {}
    for car, module, confirmed in ((CAR.FORD_F_150_MK14, F150_2021, True), (CAR.FORD_F_150_LIGHTNING_MK1, LIGHTNING, True),
                                  (CAR.FORD_F_150_MK14, F150_2021_BA, True), (CAR.FORD_RANGER_MK2, RANGER, True),
                                  (CAR.FORD_MUSTANG_MACH_E_MK1, ("LJ9C-14D003-GA", "LJ9C-14D007-ANA"), True),
                                  (EXPLORER_MK6_5, ("V1MC-14D003-AA", "V1MC-14D007-GAA"), True),
                                  (CAR.FORD_F_150_MK14, UNKNOWN, False)):
      with self.subTest(module=module):
        if car is None:
          self.skipTest("the host has no FORD_EXPLORER_MK6_5")
        CP = car_params(car, module)
        index = limits.PANDA_BOUNDS.get(bound_of(ford_safety_param(CP, FIRMWARE)), (0, 0))[1]
        self.assertEqual(bool(index), confirmed)
        self.assertEqual(bound_of(host.startup_bits(CP, FIRMWARE)), bound_bits(CP) if confirmed else 0)
        tables[module] = limits.LIMIT_TABLES.get(index)
    self.assertEqual(tables[F150_2021], tables[LIGHTNING])
    ba, ranger = tables[F150_2021_BA], tables[RANGER]
    assert ba is not None and ranger is not None
    self.assertEqual(set(ba.lat_accel), {limits.MAX_LATERAL_ACCEL})  # BA: no module limit, comma's cap
    self.assertEqual(set(ranger.lat_accel), {2.6999512})

  def test_other_brands_untouched(self):
    self.assertEqual(self._param_sp({}, brand="toyota"), 0)


@unittest.skipUnless(host.NAME == "sunnypilot", "sunnypilot's car-init hook")
class TestDelayLearnerStart(unittest.TestCase):
  """openpilot's delay learner starts at its own 0.4 s (CarParams.steerActuatorDelay plus its 0.2 s) on every row:
  no row sets it from logged drives."""

  def _delay(self, car, module, params_dict=None):
    from ..hosts.sunnypilot.safety_param import init_ford_lateral_sp
    CP = car_params(car, module)
    init_ford_lateral_sp(CP, structs.CarParamsSP(), params_dict or {})
    return CP.steerActuatorDelay

  def test_every_row_starts_at_openpilots_own(self):
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_MUSTANG_MACH_E_MK1, ("LJ9C-14D003-GA", "LJ9C-14D007-ANA")),
                        (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      with self.subTest(module=module):
        self.assertEqual(self._delay(car, module), car_params(car, module).steerActuatorDelay)

  def test_openpilots_own_start_without_a_logged_drive(self):
    stock = car_params(CAR.FORD_F_150_MK14, UNKNOWN).steerActuatorDelay
    self.assertEqual(self._delay(CAR.FORD_F_150_MK14, UNKNOWN), stock)  # the fallback
    bronco_sport = ("RZ1C-14D003-AC", "RZ1C-14D007-AAF")  # a row, and no logged drive of its module
    self.assertEqual(self._delay(CAR.FORD_BRONCO_SPORT_MK1, bronco_sport), car_params(CAR.FORD_BRONCO_SPORT_MK1, bronco_sport).steerActuatorDelay)
    self.assertEqual(self._delay(CAR.FORD_F_150_MK14, F150_2021, {"disable_BP_lat_UI": "1"}), stock)  # the stock path


class TestLateralInputsRequired(unittest.TestCase):
  """The host adapter tells the host to fill the per-frame lateralInputs for every Ford, whether
  BluePilot lateral is on or off, and for no other brand."""

  def test_the_switch_reaches_the_car_controller_on_sunnypilot(self):
    """"Disable BP Lateral Control" sets FordLateralFlagsSP.BP_LATERAL_SWITCHED_OFF in CarParamsSP.flags, so comma's car
    controller runs as comma wrote it; the fallback (a module without a row, the switch off) leaves it clear."""
    from ..core.values_ext import FordLateralFlagsSP
    from ..hosts.sunnypilot.safety_param import init_ford_lateral_sp
    for module, params_dict, flagged in ((F150_2021, {"disable_BP_lat_UI": "1"}, True), (UNKNOWN, {"disable_BP_lat_UI": "1"}, True),
                                         (F150_2021, {}, False), (UNKNOWN, {}, False)):
      with self.subTest(module=module, params=params_dict):
        CP = car_params(CAR.FORD_F_150_MK14, module)
        CP_SP = structs.CarParamsSP()
        init_ford_lateral_sp(CP, CP_SP, params_dict)
        self.assertEqual(bool(CP_SP.flags & FordLateralFlagsSP.BP_LATERAL_SWITCHED_OFF), flagged)

  def _required(self, params_dict, brand="ford"):
    CP = structs.CarParams()
    CP.brand, CP.carFingerprint = brand, CAR.FORD_F_150_MK14
    return host.lateral_inputs_required(CP, params_dict)

  def test_every_ford(self):
    self.assertTrue(self._required({}))
    self.assertTrue(self._required({"disable_BP_lat_UI": "1"}))

  def test_other_brands(self):
    self.assertFalse(self._required({}, brand="toyota"))


if __name__ == "__main__":
  unittest.main()
