"""Shared pieces for the tests: a car with a given steering module, a controller on it, and the plain
objects the controller reads each frame. Not a test module."""
import dataclasses
from contextlib import contextmanager
from types import SimpleNamespace
from unittest import mock

from ...can import CANPacker
from ...car.ford import fordcan
from ...car.ford.interface import CarInterface
from ...car.ford.values import CAR
from ..layer.lateral import BluePilotLateral
from ...car import structs, uds
from ..core import strategy
from ..core.strategy import DID_DATA_FILE, DID_STRATEGY
from ..core.values_ext import FordSafetyFlagsSP, ford_safety_param
from ..host_types import PscmStatus

DBC = "ford_lincoln_base_pt"
F150_2021 = ("ML3V-14D003-BD", "ML34-14D007-EDL")   # a row with a preview: path angle where its switch is on
F150_BC = ("ML3V-14D003-BC", "ML34-14D007-BDH")      # level BC: three rows (one per data file), on the fallback (the
#   data files not held: unread)
F150_BC_CB = ("ML3V-14D003-BC", "PL3V-14D007-CB")  # level BC with its data file CB, confirmed: its own path angle row
F150_BC_BAJ = ("ML3V-14D003-BC", "ML34-14D007-BAJ")  # level BC with its data file BAJ, confirmed: its own row on BA's curve
F150_2021_BA = ("ML3V-14D003-BA", "ML34-14D007-BDE")  # level BA: the older library's law, its own path angle row
F150_2024 = ("RL14-14D003-AC", "SL34-14D007-ECD")   # the 2024-26 F-150 (RL14), its own curve (the ninth)
CURVATURE_ONLY = ("SR3C-14D003-AA", "SR3C-14D007-AA")  # a row without a preview: curvature only (the 2025 Mustang's
#   module; no opendbc platform: on a CAN FD car)
EXPLORER = ("M1MC-14D003-AC", "MB5C-14D007-BD")     # the older library, a row with a preview
RANGER = ("RB3C-14D003-AA", "RB3C-14D007-ECC")      # the older library, its largest path angle gain at low speed
LX6C = ("LX6C-14D003-AL", "LX6C-14D007-CAH")        # the older library, no lateral acceleration limiter of its own
LIGHTNING = ("RL38-14D003-AA", "RL38-14D007-DD")    # the F-150's preview, in the Lightning's own data file
MAVERICK = ("NZ6C-14D003-AL", "NZ6C-14D007-ABD")    # the older library, a curvature rate over three times the others'
MUSTANG_2024 = ("PR3C-14D003-AD", "PR3C-14D007-BF")  # an older-library program, its own curve (the seventh); no opendbc platform
MACHE_2021 = ("LJ9C-14D003-GA", "LJ9C-14D007-AMA")  # the 2021-22 Mach-E (PID on curvature), its own curve (the eighth)
CORSAIR_2023 = ("PZ11-14D003-EA", "PZ11-14D007-CBD")  # the 2023-24 Corsair (EA's PID on curvature), its own curve (the eleventh)
ESCAPE_2023 = ("PZ11-14D003-EA", "PZ11-14D007-ABC")  # the 2023 Escape (EA with its own data file), the Mach-E 2021-22's curve
UNKNOWN = ("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA")      # no row: the fallback

# the startup settings with "Database Tuning" on: a module with a row steers by it (core/values_ext.py)
FIRMWARE = {"FordPrefFirmwareLateral": "1"}
# the startup settings with "Database Tuning" stored off ("0"), as a driver who switched it off has it
FIRMWARE_OFF = {"FordPrefFirmwareLateral": "0"}
# the startup bits BluePilot's own lateral gets with its settings at their defaults (classic/values.py)
CLASSIC = FordSafetyFlagsSP.BP_LATERAL


def firmware_bits(bound: int) -> int:
  """The startup bits firmware control gets for this bound number (core/values_ext.ford_safety_param)."""
  return FordSafetyFlagsSP.BP_FIRMWARE | (bound << FordSafetyFlagsSP.BP_BOUND_SHIFT)


def ford_fw_entries(answers: dict[int, bytes]) -> list:
  """The steering module's answers as Ford's firmware query records them in CarParams.carFw (car/ford/values.py
  FW_QUERY_CONFIG): data identifier -> the answer's data."""
  entries = []
  for did, data in answers.items():
    fw = structs.CarParams.CarFw()
    fw.ecu = structs.CarParams.Ecu.eps
    fw.fwVersion = data
    fw.address = strategy.PSCM_ADDR
    fw.responseAddress = uds.get_rx_addr_for_tx_addr(strategy.PSCM_ADDR)
    fw.request = [b"\x3e\x00", bytes([0x22]) + did.to_bytes(2, "big")]
    fw.brand = "ford"
    fw.bus = 0
    fw.logging = did != DID_STRATEGY
    entries.append(fw)
  return entries


def car_params(car=CAR.FORD_F_150_MK14, module=F150_2021):
  """CarParams for a platform whose steering module answered with these part numbers (None: no answer)."""
  CP = CarInterface.get_non_essential_params(car)
  if module is not None:
    CP.carFw = ford_fw_entries({DID_STRATEGY: module[0].encode() + b"\x00" * 10, DID_DATA_FILE: module[1].encode() + b"\x00" * 9})
  return CP


@contextmanager
def table(path_angle: bool | None):
  """The table with every row's path angle switch on (True), for the tests of the path angle itself;
  with every switch off (False), as a row steers by curvature alone; or (None) the table as built."""
  rows = strategy.STRATEGY_TABLE
  if path_angle is not None:
    rows = tuple(dataclasses.replace(row, path_angle=path_angle) for row in rows)
  with mock.patch.object(strategy, "STRATEGY_TABLE", rows):
    yield


def controller(car=CAR.FORD_F_150_MK14, module=F150_2021, bits=None, path_angle: bool | None = True) -> BluePilotLateral:
  """bits: the startup safety bits; None: what car init gives this car with firmware control on."""
  with table(path_angle):
    CP = car_params(car, module)
    return BluePilotLateral(CP, ford_safety_param(CP, FIRMWARE) if bits is None else bits, CANPacker(DBC), fordcan.CanBus(CP))


def pscm_status(state=1, capability=1, limit=0) -> PscmStatus:
  return PscmStatus(state=state, limit=limit, capability=capability, available=3, deny=False, hands_off=False,
                    hands_on_confidence=True)


def car_state(v_ego=20., yaw_rate=0., status=None, standstill=False, steering_pressed=False, steering_torque=0.,
              steering_angle=0.):
  out = SimpleNamespace(vEgoRaw=v_ego, yawRate=yaw_rate, standstill=standstill, steeringPressed=steering_pressed,
                        steeringTorque=steering_torque, steeringAngleDeg=steering_angle)
  return SimpleNamespace(out=out, pscm_status=status)


def car_control(lat_active=True, curvature=0.):
  return SimpleNamespace(latActive=lat_active, actuators=SimpleNamespace(curvature=curvature))


def decode(msg) -> dict:
  """The steering frame's signals, by DBC name, physical values."""
  from ...can.dbc import DBC as DBCFile
  addr, dat, _ = msg
  dbc = DBCFile(DBC)
  m = dbc.addr_to_msg[addr]
  out = {}
  for name, sig in m.sigs.items():
    raw = 0
    # big-endian (Motorola) signals, as every signal of these two messages is
    bit = sig.msb
    for _ in range(sig.size):
      raw = (raw << 1) | ((dat[bit // 8] >> (bit % 8)) & 1)
      bit = bit - 1 if bit % 8 else bit + 15
    out[name] = raw * sig.factor + sig.offset
  return out
