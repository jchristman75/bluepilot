"""
BluePilot Ford CAN message builders for the steering command, and the angle-mode bits BluePilot's own lateral
(classic/) adds to the host's Lane_Assist_Data1 (LANE_ASSIST_DATA1.md).

The stock fordcan.py builders with two additions: the ramp type and precision are parameters (stock
hardcodes them), and every path signal is clamped to its DBC range before it is packed.

The clamp is here, on the value in the wire's sign, because the ranges are lopsided (path angle is
-0.5 to +0.5235 rad) and the packer wraps a value outside the range to the other end of it: +0.5235
in the controller's sign is -0.5235 on the wire, which went out as +0.5005. One clamp where the frame
is packed covers every signal, whatever a controller computes.
"""

from ...car.ford.fordcan import CanBus  # the bus-number helper from stock fordcan.py

# DBC ranges of the path signals, on the wire (ford_lincoln_base_pt.dbc; tests/test_wire_clamp.py reads
# them back from the DBC)
PATH_OFFSET_RANGE = (-5.12, 5.11)                     # LatCtlPathOffst_L_Actl, m
PATH_ANGLE_RANGE = (-0.5, 0.5235)                     # LatCtlPath_An_Actl, rad
CURVATURE_RANGE = (-0.02, 0.02094)                    # LatCtlCurv_No_Actl, 1/m
CURVATURE_RATE_RANGE = (-0.001024, 0.00102375)        # LatCtlCurv_NoRate_Actl (CAN), 1/m^2
CURVATURE_RATE_RANGE_CANFD = (-0.001024, 0.001023)    # LatCtlCrv_NoRate2_Actl (CAN FD), 1/m^2

# BluePilot: the Lane_Assist_Data1 side channel, see LANE_ASSIST_DATA1.md. safety/classic/ford_declarations.h has the
# same values (tests/test_classic_lane_assist_data1.py).
BP_LKA_ANGLE_MODE_BYTE = 4  # byte 4 bit 0: angle mode engaged
BP_LKA_ANGLE_MODE_MASK = 0x1  # (the bit mask)
# bytes 5-6: angle mode's target curvature
BP_LKA_SHADOW_MSB_BYTE = 5  # shadow curvature: int16, big-endian, bytes 5-6
BP_LKA_SHADOW_LSB_BYTE = 6
# 1 count = 0.000001 1/m
BP_LKA_SHADOW_CURVATURE_SCALE = 1e-6  # 1/meter per raw unit


# add the angle-mode bits to a Lane_Assist_Data1 message the host already built
def with_angle_mode_bits(msg, angle_mode_engaged: bool, shadow_curvature: float):
  """A Lane_Assist_Data1 frame (addr, data, bus) the host built, with angle_mode_engaged and shadow_curvature (Ford
  sign) in its bits that carry no DBC signal: the layout and what the panda does with them are in LANE_ASSIST_DATA1.md.
  bp-dev built its own frame for them (create_lka_msg); here they ride on the host's, which carries Ford's own lane
  keeping while openpilot isn't steering."""
  addr, dat, bus = msg  # the message: address, data bytes, bus
  dat = bytearray(dat)  # make the bytes editable
  shadow_curvature_raw = int(round(shadow_curvature / BP_LKA_SHADOW_CURVATURE_SCALE))  # target curvature in counts
  shadow_curvature_raw = max(-32768, min(32767, shadow_curvature_raw)) & 0xFFFF  # clamp to a signed 16-bit number, then store as unsigned
  # byte 4: clear bit 0, then set it if angle mode is engaged
  dat[BP_LKA_ANGLE_MODE_BYTE] = (dat[BP_LKA_ANGLE_MODE_BYTE] & ~BP_LKA_ANGLE_MODE_MASK & 0xFF) | \
                                (BP_LKA_ANGLE_MODE_MASK if angle_mode_engaged else 0)
  dat[BP_LKA_SHADOW_MSB_BYTE] = (shadow_curvature_raw >> 8) & 0xFF  # byte 5: high byte of the curvature
  dat[BP_LKA_SHADOW_LSB_BYTE] = shadow_curvature_raw & 0xFF  # byte 6: low byte
  return addr, bytes(dat), bus  # the edited message


# bp-dev's own Lane_Assist_Data1 builder (kept for its callers)
def create_lka_msg(packer, CAN: CanBus, lat_active: bool, hud_control,
                   angle_mode_engaged: bool = False, shadow_curvature: float = 0.0):
  """bp-dev's Lane_Assist_Data1: upstream's all-zero frame with the angle-mode bits (with_angle_mode_bits). Frequency
  is 33Hz. lat_active and hud_control are unused (kept for bp-dev's callers)."""
  # an all-zero frame with the angle-mode bits added
  return with_angle_mode_bits(packer.make_can_msg("Lane_Assist_Data1", CAN.main, {}), angle_mode_engaged, shadow_curvature)


# clamp a value to (low, high)
def _clamp(value: float, limits: tuple[float, float]) -> float:
  return min(max(value, limits[0]), limits[1])


# build LateralMotionControl (CAN cars, 0x3D3)
def create_lat_ctl_msg(packer, CAN: CanBus, lat_active: bool, ramp_type: int, precision_type: int,
                       path_offset: float, path_angle: float, curvature: float, curvature_rate: float):
  """
  Creates a CAN message for the Ford TJA/LCA Command (non-CAN FD).

  Ford lane centering uses a third-order polynomial to describe the road centerline:
    c0 (path_offset): lateral offset between vehicle and centerline (positive is right)
    c1 (path_angle): heading angle between vehicle and centerline (positive is right)
    c2 (curvature): curvature of the centerline (positive is left)
    c3 (curvature_rate): rate of change of curvature

  Frequency is 20Hz.
  """
  # the signals and their values (each clamped to its signal range so it can't wrap)
  values = {
    "LatCtlRng_L_Max": 0,                       # Unknown [0|126] meter
    "HandsOffCnfm_B_Rq": 0,                     # Unknown: 0=Inactive, 1=Active [0|1]
    "LatCtl_D_Rq": 1 if lat_active else 0,      # Mode: 0=None, 1=ContinuousPathFollowing, 2=InterventionLeft,
                                                 #       3=InterventionRight, 4-7=NotUsed [0|7]
    "LatCtlRampType_D_Rq": ramp_type,           # Ramp speed: 0=Slow, 1=Medium, 2=Fast, 3=Immediate [0|3]
    "LatCtlPrecision_D_Rq": precision_type,     # Precision: 0=Comfortable, 1=Precise, 2/3=NotUsed [0|3]
    "LatCtlPathOffst_L_Actl": _clamp(path_offset, PATH_OFFSET_RANGE),         # Path offset [-5.12|5.11] meter
    "LatCtlPath_An_Actl": _clamp(path_angle, PATH_ANGLE_RANGE),               # Path angle [-0.5|0.5235] radians
    "LatCtlCurv_NoRate_Actl": _clamp(curvature_rate, CURVATURE_RATE_RANGE),   # Curvature rate [-0.001024|0.00102375] 1/meter^2
    "LatCtlCurv_No_Actl": _clamp(curvature, CURVATURE_RANGE),                 # Curvature [-0.02|0.02094] 1/meter
  }
  return packer.make_can_msg("LateralMotionControl", CAN.main, values)  # pack them into a message on the main bus


# build LateralMotionControl2 (CAN FD trucks)
def create_lat_ctl2_msg(packer, CAN: CanBus, mode: int, ramp_type: int, precision_type: int,
                        path_offset: float, path_angle: float, curvature: float,
                        curvature_rate: float, counter: int):
  """
  Creates a CAN message for the Ford Lane Centering command (CAN FD).

  This message replaces LateralMotionControl on CAN FD platforms and includes
  counter and checksum fields.

  Frequency is 20Hz.
  """
  # the signals and their values (each clamped)
  values = {
    "LatCtl_D2_Rq": mode,                       # Mode: 0=None, 1=PathFollowingLimitedMode, 2=PathFollowingExtendedMode,
                                                 #       3=SafeRampOut, 4-7=NotUsed [0|7]
    "LatCtlRampType_D_Rq": ramp_type,           # 0=Slow, 1=Medium, 2=Fast, 3=Immediate [0|3]
    "LatCtlPrecision_D_Rq": precision_type,     # 0=Comfortable, 1=Precise, 2/3=NotUsed [0|3]
    "LatCtlPathOffst_L_Actl": _clamp(path_offset, PATH_OFFSET_RANGE),               # [-5.12|5.11] meter
    "LatCtlPath_An_Actl": _clamp(path_angle, PATH_ANGLE_RANGE),                     # [-0.5|0.5235] radians
    "LatCtlCurv_No_Actl": _clamp(curvature, CURVATURE_RANGE),                       # [-0.02|0.02094] 1/meter
    "LatCtlCrv_NoRate2_Actl": _clamp(curvature_rate, CURVATURE_RATE_RANGE_CANFD),   # [-0.001024|0.001023] 1/meter^2
    "HandsOffCnfm_B_Rq": 0,                     # 0=Inactive, 1=Active [0|1]
    "LatCtlPath_No_Cnt": counter,               # [0|15]
    "LatCtlPath_No_Cs": 0,                      # [0|255]
  }

  # Computed here, not left to the packer: upstream's packer fills Ford checksums itself (and overwrites
  # this with the same value), but a host's packer may not (IQ.Pilot's doesn't), and the PSCM drops a
  # frame whose checksum is wrong.
  dat = packer.make_can_msg("LateralMotionControl2", CAN.main, values)[1]  # pack once to get the bytes
  values["LatCtlPath_No_Cs"] = lat_ctl2_checksum(mode, counter, dat)  # compute the checksum from those bytes
  return packer.make_can_msg("LateralMotionControl2", CAN.main, values)  # pack again with the checksum in place


# Ford's checksum for LateralMotionControl2
def lat_ctl2_checksum(mode: int, counter: int, dat: bytes) -> int:
  """LatCtlPath_No_Cs of a packed LateralMotionControl2: upstream's ford_checksum over the message's
  checksum fields (mode, counter, curvature, curvature rate, path angle, path offset)."""
  curvature = (dat[2] << 3) | (dat[3] >> 5)  # raw curvature (11 bits) from bytes 2-3
  curvature_rate = (dat[6] << 3) | (dat[7] >> 5)  # raw curvature rate (11 bits) from bytes 6-7
  path_angle = ((dat[3] & 0x1F) << 6) | (dat[4] >> 2)  # raw path angle (11 bits) from bytes 3-4
  path_offset = ((dat[4] & 0x3) << 8) | dat[5]  # raw path offset (10 bits) from bytes 4-5

  checksum = mode + counter  # start with mode + counter
  for sig_val in (curvature, curvature_rate, path_angle, path_offset):  # for each signal...
    checksum += sig_val + (sig_val >> 8)  # ...add its value and its high byte
  return 0xFF - (checksum & 0xFF)  # checksum = 255 minus the low byte of the sum
