# ---- plain-English guide ----
# At car start, BluePilot picks ONE of three lateral controllers and tells the panda which safety check to run, by
# setting bits in a number sent over USB (the "second safety param"). This file defines those bits and makes the choice:
#   disable_BP_lat_UI on            -> 0 (comma's stock controller and check)
#   Database Tuning on + a row      -> bit 6 + the row's bound number (firmware control, core/)
#   anything else                   -> bit 5 + pinion bits (BluePilot's classic lateral, classic/ = bp-dev's)
# The choice holds for the whole drive; a setting changed while driving takes effect at the next start.
# ---------------------------------
from ...car import structs  # openpilot's message types
from ..params.manifest import startup_value  # reads a setting as it was at car start
from .module_tables import PANDA_BOUNDS  # the panda's bounds (safety/ford_bounds.h), numbered from 1
from .strategy import FALLBACK_ROW, match_car  # the fallback row and the database lookup


class FordSafetyFlagsSP:
  """BluePilot's Ford safety flags: the bits of the second safety param a host sends the panda
  (current_safety_param_sp, USB control 0xdf), not the main safetyConfigs[].safetyParam (HOSTS.md).
  ford_bp_init reads it with GET_FLAG(current_safety_param_sp, ...), same pattern as Subaru
  STOP_AND_GO (subaru_common.h). Plain int constants, not IntFlag: the param must stay a plain int
  through the host's serialization. Pinned to ford_bp_init by tests/test_safety_param_bits.py.

  Three checks, chosen at car init, and at most one runs:
    - bit 6 set: firmware control, the panda's check for this car's steering module (safety/ford.h ford_bp_lmc_tx), with
      the module's bound in bits 7-11;
    - else bit 5 set: BluePilot's own lateral (classic/), its check (safety/classic/ford.h ford_bpc_lmc_tx), with bits
      0-4 its pinion source, in bp-dev's layout (BluePilotDev/bluepilot-lateral);
    - neither: the host's stock check, verbatim.
  """
  # classic (bp-dev's layout, unchanged): bit 0 the pinion-sourced curvature measurement, bits 1-4 its geometry index
  # (classic/values.py FORD_PINION_GEOMETRY_INDEX), bit 5 BluePilot's own check
  STEER_ANGLE_CURVATURE = 1  # bit 0: classic measures curvature from the pinion angle
  PINION_GEOMETRY_SHIFT = 1  # the geometry index starts at bit 1
  PINION_GEOMETRY = 0xF << PINION_GEOMETRY_SHIFT  # bits 1-4: which steering geometry (4 bits)
  BP_LATERAL = 1 << 5  # bit 5: run classic's panda check
  # bit 6: firmware control, the panda runs the check for this car's steering module (ford_bp_lmc_tx). It wins over bit 5
  BP_FIRMWARE = 1 << 6  # bit 6: run firmware control's panda check
  # bits 7-11: the number of the panda's bound for this car's steering module (StrategyRow.panda_bound; core/module_tables.py
  # PANDA_BOUNDS, safety/ford_bounds.h). Each number names one pair, the module's own path angle gain curve and its own
  # CAN FD lateral acceleration table, taken from its own calibration, confirmed and reviewed; the panda, not the host, holds the pair.
  # 0, or a number the panda doesn't have: no bound, so no path angle and comma's cap on CAN FD. Numbers are
  # assigned once and never reused (tests/test_safety_param_bits.py pins each to its pair). One contiguous field and no
  # marker bit: pandad flashes the panda from the same tree before it sets the safety mode, so the panda and the host
  # always read one layout. Read only with bit 6
  BP_BOUND_SHIFT = 7  # the bound number starts at bit 7
  # 5 bits: bound numbers 0-31
  BOUND_MAX = 0x1F              # 31 numbers
  BP_BOUND = BOUND_MAX << BP_BOUND_SHIFT  # bits 7-11


# read the bound number out of the bits
def bound_of(bits: int) -> int:
  """The bound number these startup bits name, as safety/ford.h ford_bp_init reads it (0: none)."""
  return (bits & FordSafetyFlagsSP.BP_BOUND) >> FordSafetyFlagsSP.BP_BOUND_SHIFT  # mask bits 7-11 and shift down


# is bit 6 (firmware control) set?
def firmware_control(bits: int) -> bool:
  """These startup bits run firmware control (the panda's check for the module, core/carcontroller_ext.py)."""
  return bool(bits & FordSafetyFlagsSP.BP_FIRMWARE)


# is bit 5 set without bit 6 (classic)?
def classic_control(bits: int) -> bool:
  """These startup bits run BluePilot's own lateral (classic/): bit 5 without bit 6."""
  return bool(bits & FordSafetyFlagsSP.BP_LATERAL) and not firmware_control(bits)


class FordLateralFlagsSP:
  """BluePilot's Ford bits in CarParamsSP.flags (the host's car-specific flags, never sent to the panda), set at car
  init by the host adapter."""
  # "Disable BP Lateral Control" was on at car init: comma's stock car controller runs exactly as comma wrote it,
  # its smoothing (anti_overshoot) included. Clear, with no BluePilot lateral: the fallback, which leaves that out
  BP_LATERAL_SWITCHED_OFF = 1 << 0  # bit 0 of CarParamsSP.flags


# build the host-only flag bits
def ford_lateral_flags(CP: structs.CarParams, params_dict: dict[str, str]) -> int:
  """The bits of FordLateralFlagsSP for this car, from the startup setting."""
  if CP.brand != 'ford':  # not a Ford: none
    return 0  # (none)
  # "Disable BP Lateral Control" on: set the flag; else none
  return FordLateralFlagsSP.BP_LATERAL_SWITCHED_OFF if startup_value(params_dict, "disable_BP_lat_UI") else 0


# does firmware control steer this car?
def firmware_row_matched(CP: structs.CarParams, params_dict: dict[str, str]) -> bool:
  """Firmware control steers this car: the setting is on and the steering module has a row of its own (not the
  fallback) whose bound the panda has (0, none, or a number in its table). Call it after the firmware query (CP.carFw)."""
  if CP.brand != 'ford' or startup_value(params_dict, "disable_BP_lat_UI"):  # not a Ford, or BP lateral disabled: no
    return False  # (no)
  if not startup_value(params_dict, "FordPrefFirmwareLateral"):  # "Database Tuning" off: no
    return False  # (no)
  plan = match_car(CP).plan  # this module's row (or the fallback)
  # yes only if the database has a real row for this module (not the fallback) and the panda has its bound, which fits
  # the field: one it lacks would run the panda's check on another bound or none, so that row is unusable, as the fallback
  return plan is not FALLBACK_ROW and 0 <= plan.panda_bound <= min(len(PANDA_BOUNDS), FordSafetyFlagsSP.BOUND_MAX)


# ===== the one decision at car start: which bits to send the panda =====
def ford_safety_param(CP: structs.CarParams, params_dict: dict[str, str]) -> int:
  """The startup safety bits for this car, from the startup settings (HOSTS.md). A host ORs them into the
  second safety param it sends the panda (current_safety_param_sp, USB 0xdf) at car init. The controller
  reads the same bits (layer/lateral.py), so the two layers run the same check for the whole drive: a setting changed
  while driving takes effect at the next start. Call it after the firmware query (CP.carFw).
    - "Disable BP Lateral Control": 0, comma's stock controller and check;
    - "Database Tuning" on and a row for the steering module: bit 6 and the row's bound (bits 7-11);
    - otherwise (the setting off, or no row: no answer, software not in the table, a row kept on the fallback):
      BluePilot's own lateral, bit 5 and its pinion source (classic/values.py)."""
  # classic's own bit builder (imported here to avoid a circular import)
  from ..classic.values import classic_safety_param  # classic/ imports this module
  if CP.brand != 'ford' or startup_value(params_dict, "disable_BP_lat_UI"):  # not a Ford, or BP lateral disabled...
    return 0  # ...0: comma's stock controller and check
  if firmware_row_matched(CP, params_dict):  # Database Tuning on and the module has a row...
    plan = match_car(CP).plan  # ...take its row...
    # ...bit 6 plus the row's bound number in bits 7-11 (one the panda has: firmware_row_matched)
    return FordSafetyFlagsSP.BP_FIRMWARE | (plan.panda_bound << FordSafetyFlagsSP.BP_BOUND_SHIFT)
  return classic_safety_param(CP, params_dict)  # otherwise: classic (bit 5 + pinion bits)
