"""The host's own names, for the tests that touch them: what carries the per-frame inputs, where
its safety bits ride, its adapter (hosts/), and its libsafety setters. Detected from the host's opendbc, so
the same tests run on every host (HOSTS.md, "Running the tests")."""
import importlib.util
import re
import unittest
from pathlib import Path
from typing import Any

from ...car import structs
from ...car.ford.values import CAR, FW_QUERY_CONFIG

if hasattr(structs, "CarControlSP"):  # sunnypilot
  from ..hosts.sunnypilot.lateral import BluePilotLateral, params_from_cc_sp as params_from_cc
  from ..hosts.sunnypilot.safety_param import init_ford_lateral_sp

  NAME = "sunnypilot"
  CarControlX = structs.CarControlSP
  SET_SAFETY_PARAM = "set_current_safety_param_sp"
  SET_CONTROLS_ALLOWED_LAT = "set_controls_allowed_lateral"

  def _init(CP, params_dict):
    CP_SP = structs.CarParamsSP()
    init_ford_lateral_sp(CP, CP_SP, params_dict)
    return CP_SP.safetyParam, CP_SP.lateralInputsRequired
elif hasattr(structs, "IQCarControl"):  # IQ.Pilot
  from ..hosts.iqpilot.lateral import BluePilotLateral, params_from_cc_iq as params_from_cc
  from ..hosts.iqpilot.safety_param import init_ford_safety_param_iq

  NAME = "iqpilot"
  CarControlX = structs.IQCarControl
  SET_SAFETY_PARAM = "set_current_safety_param_iq"
  SET_CONTROLS_ALLOWED_LAT = "set_controls_allowed_lat"

  def _init(CP, params_dict):
    CP_IQ = structs.IQCarParams()
    init_ford_safety_param_iq(CP, CP_IQ, params_dict)
    return CP_IQ.iqSafetyFlags, CP_IQ.lateralInputsRequired
elif importlib.util.find_spec(__package__.rsplit(".", 2)[0] + ".car.ford.aol"):  # StarPilot: its Ford AOL
  from ..hosts.starpilot.lateral import BluePilotLateral, FrameInputs as CarControlX, params_from_frame as params_from_cc
  from ..hosts.starpilot.safety_param import (BP_SAFETY_PARAM_SHIFT, bp_safety_param, init_ford_safety_param_starpilot,
                                              lateral_inputs_required as lateral_inputs_required_starpilot)

  NAME = "starpilot"
  SET_SAFETY_PARAM = None  # no second param: the bits ride the Ford param (ford_param)
  SET_CONTROLS_ALLOWED_LAT = None  # no lateral-only setter: AOL is off in these tests, so lateral follows controls_allowed

  def _init(CP, params_dict):
    CP.safetyConfigs = [structs.CarParams.SafetyConfig(safetyModel=structs.CarParams.SafetyModel.ford)]
    init_ford_safety_param_starpilot(CP, params_dict)
    return bp_safety_param(CP), lateral_inputs_required_starpilot(CP)
else:
  raise ImportError("unknown host: add it to tests/host.py and hosts/")

__all__ = ["BluePilotLateral", "CarControlX", "params_from_cc"]

_PKG = Path(__file__).resolve().parents[2]  # the host's opendbc package


def _source(rel: str) -> str:
  try:
    return (_PKG / rel).read_text()
  except OSError:
    return ""


_FORD_H = _source("safety/modes/ford.h")
_TEST_FORD = _source("safety/tests/test_ford.py")
_EPS_DIDS = {bytes(r.request[-1]) for r in FW_QUERY_CONFIG.requests if structs.CarParams.Ecu.eps in r.whitelist_ecus}

# What BluePilot's Ford car code (ford-op/opendbc's bp-full) adds to its host and some tests here need. A host with the
# hook patch alone (bp-opendbc, and the tree this repo's CI builds from it) has none of it: those tests skip there and run on bp-full.
# tests/test_host_features.py fails a host that has only part of it, so a feature bp-full loses fails its tests instead
# of skipping them.
FORD_CAR_CODE: dict[str, bool] = {
  # modes/ford.h binds comma's band around the curvature it measures on 0x077 (HOSTS.md, BP_HOST_CURVATURE_BAND_LIMITS)
  "curvature band": re.search(r"^#define BP_HOST_CURVATURE_BAND_LIMITS\b", _FORD_H, re.M) is not None,
  # the car controller's stock path ("Disable BP Lateral Control") sends its inactive frame under MADS while the panda
  # withdraws lateral control, as the BluePilot paths do
  "stock path follows the panda": "pandaLateralAllowed" in _source("car/ford/carcontroller.py"),
  # test_ford's class for the 2020-24 Explorer's programs that send their lane-centering status on 0x417
  "0x417 stock safety tests": "class TestFordCANStatus417StockSafety" in _TEST_FORD,
  # test_ford's compensated yaw rate message (0x077), the band's measurement
  "compensated yaw rate (0x077)": "def _yaw_rate_comp_msg" in _TEST_FORD,
  # test_ford's test of the yaw offset the band allows for
  "learnt yaw offset test": "def test_learnt_yaw_offset" in _TEST_FORD,
  # the car state reads the module's limit status on 0x417 where the module sends it there (pscm_limit)
  "limit status on 0x417": "limit_status_on_0x417" in _source("car/ford/carstate.py"),
  # car_helpers queries a Ford's firmware at every start instead of taking it from the cache
  "no cached Ford firmware": re.search(r'brand != "ford"', _source("car/car_helpers.py")) is not None,
  # the firmware query asks the steering module for its data file (F10A) and calibration (F124)
  "steering module firmware query": {b"\x22\xf1\x0a", b"\x22\xf1\x24"} <= _EPS_DIDS,
  # its platforms (FORD_EXPLORER_MK6_5 and the others classic/values.py's FORD_HOST_ONLY_PLATFORMS marks bp-full's)
  "BluePilot's platforms": hasattr(CAR, "FORD_EXPLORER_MK6_5"),
}


def needs(feature: str):
  """Skips a test on a host without this part of BluePilot's Ford car code (FORD_CAR_CODE)."""
  return unittest.skipUnless(FORD_CAR_CODE[feature], f"the host has no {feature} (BluePilot's Ford car code, ford-op/opendbc bp-full)")


def init_car(CP, CP_X, params_dict: dict[str, Any]) -> None:
  """The host's car-init hook on its own structs (sunnypilot only: the simulation in sim.py)."""
  init_ford_lateral_sp(CP, CP_X, params_dict)


def startup_bits(CP, params_dict: dict[str, str]) -> int:
  """What the host's car-init hook gives ford_bp_init (values_ext.ford_safety_param's bits)."""
  return _init(CP, params_dict)[0]


def lateral_inputs_required(CP, params_dict: dict[str, str]) -> bool:
  """Whether the host fills the per-frame inputs and settings for this car."""
  return _init(CP, params_dict)[1]


def set_safety_param(safety, bits: int) -> None:
  """libsafety: the second safety param, the one ford_bp_init reads (current_safety_param_sp / _iq). A host
  without one carries the bits in the Ford param instead (ford_param)."""
  if SET_SAFETY_PARAM is not None:
    getattr(safety, SET_SAFETY_PARAM)(bits)


def ford_param(base: int, bits: int) -> int:
  """The Ford safety param set_safety_hooks takes for these startup bits: unchanged on a host with a second
  param, the bits shifted in on StarPilot."""
  return base | (bits << BP_SAFETY_PARAM_SHIFT) if NAME == "starpilot" else base


def set_controls_allowed_lat(safety, allowed: bool) -> None:
  """libsafety: the host's lateral-only engagement (sunnypilot MADS, IQ.Pilot AOL)."""
  if SET_CONTROLS_ALLOWED_LAT is not None:
    getattr(safety, SET_CONTROLS_ALLOWED_LAT)(allowed)
