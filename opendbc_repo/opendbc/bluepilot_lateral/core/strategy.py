"""
BluePilot: which steering module this is, and how BluePilot steers it.

A Ford steering module (PSCM) runs a strategy (its program, part number F188) with a data file (F10A)
that holds every vehicle number: one program serves several vehicle lines, and one platform name
covers different modules. So the table is keyed on the module's own answers, the strategy and the data
file together, never on the platform or the model year:

  - a row lists the exact pairs of strategy and data file it is for, and is used only for one
    of them. A newer or older level of a known strategy, another data file, or a strategy with a data
    file from another of its pairs is not that row: Ford changes these over the air and at the dealer;
  - no answer, an answer in another format, or part numbers without a row: the fallback, for that
    drive. The next start reads again.

Every car is steered by curvature. The fallback is that alone, with comma's stock constants. A row
adds the module's own constants. Where a row's preview is in the table and its path angle switch is
on, path angle carries the part of the request that the module's curvature rate limit would hold
back (core/carcontroller_ext.py). The switch is on for every row whose preview, curvature rate and
path angle rate are in the row (StrategyRow.path_angle), and off on every other row and the fallback.
Path offset and curvature rate are sent inactive on every car.
"""
# ---- plain-English guide ----
# This file is the database lookup. At every start openpilot reads the steering module's part numbers over
# diagnostics (F188 = software/strategy, F10A = data file, F124 = calibration). Here they are matched against the
# rows in core/module_tables.py. A match gives the module's own constants (rates, preview, gain table, limits); no
# match gives the "fallback" row: curvature only, comma's stock constants.
# ---------------------------------
import re  # regular expressions, to find a part number inside the raw answer bytes
from dataclasses import dataclass, replace  # small fixed record types

from ..host_types import SupportLevel  # support levels: supported / fallback / not supported...
from . import module_tables as M  # the generated database tables
from .module_tables import ModuleLimit, ModulePreview  # record types for the module's lateral-acceleration limit and preview numbers

# Ford part number: prefix-base-suffix, e.g. ML3V-14D003-BD. Every letter but I and O, W included (Ford's own records
# hold N1WT-14H103-BBE and SL3T-13D061-HAW; none holds an I or an O in a part number)
# the pattern a Ford part number must match (e.g. ML3V-14D003-BD)
_PART_NUMBER = re.compile(rb"[A-HJ-NP-Z][0-9A-HJ-NP-Z]{3}-[0-9A-HJ-NP-Z]{5,6}-[A-HJ-NP-Z]{2,}")

# The data identifiers the steering module answers to Ford's firmware query (car/ford/values.py FW_QUERY_CONFIG)
# software/program part number
DID_STRATEGY = 0xF188     # the program
# data file part number
DID_DATA_FILE = 0xF10A    # the data file with the vehicle numbers
# calibration part number
DID_CALIBRATION = 0xF124  # the calibration
DID_OTA_COUNTER = 0xD02B  # over-the-air update counter; not every module answers it
PSCM_DIDS = (DID_STRATEGY, DID_DATA_FILE, DID_CALIBRATION, DID_OTA_COUNTER)  # all the identifiers read from the steering module
PSCM_ADDR = 0x730  # the steering module's diagnostic address on the bus
READ_DATA_BY_IDENTIFIER = 0x22  # the diagnostic service "read data by identifier"


# pull a part number out of a raw diagnostic answer
def part_number(response: bytes | None) -> str:
  """The part number in a read's answer, or "" for no answer or another format."""
  match = _PART_NUMBER.search(response or b"")  # search the bytes for something shaped like a part number
  return match.group().decode() if match else ""  # return it as text, or "" if none


# The first element of a CarParams.carFw request that fill_from_last_answer added: the part number is the one the
# module answered at an earlier start (or to the settings' re-read), not this start. A module that answers no
# request carries this marker, so a log tells a part number given back from one the module answered.
LAST_ANSWER_MARK = b"BluePilot: last answered"  # a tag written into a firmware entry that was filled in from a previous drive's answer


# the part numbers the steering module answered at this start, as one record
@dataclass(frozen=True)
class PscmIdentity:
  """What the steering module answered this start. "" = no answer, or not a part number."""
  strategy: str = ""  # F188, the software
  data_file: str = ""  # F10A, the data file
  calibration: str = ""  # F124, the calibration
  ota_counter: str = ""  # the raw answer as hex: its layout isn't established
  # the strategy or data file is the one the module last answered, given back because it didn't answer at this
  # start (fill_from_last_answer)
  from_last_answer: bool = False

  # build the record from raw answers (identifier -> bytes)
  @classmethod
  def from_responses(cls, responses: dict[int, bytes]) -> "PscmIdentity":
    """responses: data identifier -> the answer's data bytes, for the identifiers that were answered."""
    return cls(
      strategy=part_number(responses.get(DID_STRATEGY)),  # software part number from its answer
      data_file=part_number(responses.get(DID_DATA_FILE)),  # data file part number from its answer
      calibration=part_number(responses.get(DID_CALIBRATION)),  # calibration part number from its answer
      ota_counter=responses.get(DID_OTA_COUNTER, b"").hex(),  # OTA counter as hex, kept for the log only
    )

  # build the record from openpilot's firmware list (CarParams.carFw)
  @classmethod
  def from_car_fw(cls, car_fw) -> "PscmIdentity":
    """From CarParams.carFw: the steering module's answers to Ford's firmware query (car/ford/values.py
    FW_QUERY_CONFIG: F188, and F10A and F124 logged), which a Ford never takes from the cache (car/car_helpers.py)."""
    responses: dict[int, bytes] = {}  # identifier -> answer, filled below
    given_back: set[int] = set()  # identifiers whose answer is a last answer (LAST_ANSWER_MARK)
    for fw in car_fw:  # look at every firmware answer openpilot collected...
      request = bytes(fw.request[-1]) if len(fw.request) else b""  # ...take the request that was sent (last element), as bytes
      # keep only Ford steering module answers to a 3-byte "read data by identifier" request
      if fw.address == PSCM_ADDR and fw.brand == "ford" and len(request) == 3 and request[0] == READ_DATA_BY_IDENTIFIER:
        did = int.from_bytes(request[1:], "big")  # the identifier number (e.g. 0xF188)
        # keep only the first answer for each identifier
        if did not in responses:  # the first answer: this start's own come before any given back
          responses[did] = bytes(fw.fwVersion)  # store its answer
          if bytes(fw.request[0]) == LAST_ANSWER_MARK:  # was it filled in from a previous drive?
            given_back.add(did)  # note that
    # build the record; mark it if the software or data file came from a previous drive
    return replace(cls.from_responses(responses), from_last_answer=bool(given_back & {DID_STRATEGY, DID_DATA_FILE}))


# The host's record of what this car's steering module last answered (on sunnypilot the FordLateralSupport param,
# kept by BluePilot's openpilot side): these keys, under the car's VIN.
# the fields saved per car (VIN) in the FordLateralSupport param
LAST_ANSWER_KEYS = ((DID_STRATEGY, "strategy"), (DID_DATA_FILE, "dataFile"), (DID_CALIBRATION, "calibration"))


# if the module was late to answer this start, reuse the part numbers it gave on an earlier start (same VIN only)
def fill_from_last_answer(CP, last: dict | None) -> bool:
  """At car init, after the firmware query: when the steering module didn't answer its strategy or data file at this
  start, give back the part numbers it last answered on this car, so the drive keeps its row (path angle included)
  instead of the fallback. A module that wakes late after the engine is cranked misses the query's first requests
  (seen on an F-150 drive). Given back only for the same VIN as the record, only part numbers the record
  holds in full, and only when every part number the module did answer at this start is the record's: one that
  differs is a sign of new software, so nothing is given back. The entries are added to CP.carFw, marked
  (LAST_ANSWER_MARK), so the panda's bound, the controller and the support row all read the same identity. Returns
  whether any were added."""
  from ...car import structs  # openpilot's message types
  from ...car.vin import VIN_UNKNOWN  # the "VIN not read" value
  if CP.brand != "ford" or not isinstance(last, dict):  # not a Ford, or nothing saved: nothing to do
    return False
  vin = str(CP.carVin)  # this car's VIN
  if not vin or vin == VIN_UNKNOWN or last.get("vin") != vin:  # no VIN, or the saved record is for a different VIN: do nothing
    return False
  now = PscmIdentity.from_car_fw(CP.carFw)  # what the module answered this start
  if now.strategy and now.data_file:  # it did answer both software and data file: keep them, do nothing
    return False
  numbers = {did: str(last.get(key) or "") for did, key in LAST_ANSWER_KEYS}  # the saved part numbers, by identifier
  # both software and data file must be saved and well-formed, or do nothing
  if not all(numbers[did] and part_number(numbers[did].encode()) == numbers[did] for did in (DID_STRATEGY, DID_DATA_FILE)):
    return False
  # a part number the module did answer that isn't the record's says its software may have changed since: the rest of
  # the record would pair this start's answer with another software's, a pair the table may hold but the module doesn't
  # run. The fallback, and the next start (or a re-read the host asks for) reads again
  answered = {DID_STRATEGY: now.strategy, DID_DATA_FILE: now.data_file, DID_CALIBRATION: now.calibration}  # what it answered now
  if any(number and numbers[did] and number != numbers[did] for did, number in answered.items()):  # one differs from the record:
    return False  # give nothing back
  given = []  # the firmware entries to add
  for did, number in numbers.items():  # for each saved part number...
    if number and part_number(number.encode()) == number:  # ...if it is a well-formed part number...
      fw = structs.CarParams.CarFw()  # ...make a new firmware entry
      fw.ecu = structs.CarParams.Ecu.eps  # marked as the power steering ECU
      fw.fwVersion = number.encode()  # the part number
      fw.address = PSCM_ADDR  # the module's address (0x730)
      fw.responseAddress = PSCM_ADDR + 8  # its reply address (0x738)
      fw.request = [LAST_ANSWER_MARK, bytes([READ_DATA_BY_IDENTIFIER]) + did.to_bytes(2, "big")]  # the request, with the "last answered" tag in front
      fw.brand = "ford"  # brand
      fw.bus = 0  # bus 0
      fw.logging = True  # never matched: the car is fingerprinted already
      given.append(fw)  # collect it
  # a new list of copies: CarParams is a capnp builder here, whose lists don't grow, and a list set from its own
  # elements would copy from the list it replaces
  # add them to the end of the car's firmware list (this start's real answers stay first)
  CP.carFw = [fw.copy() if hasattr(fw, "copy") else fw for fw in CP.carFw] + given
  return True  # report that something was added


# speed breakpoints, km/h, used by the database's tables
SPEEDS_KPH = (0., 15., 30., 60., 100., 130., 160., 220.)  # the speed breakpoints of the newer library's tables


# straight-line interpolation in a table (like a characterizer / function generator block); flat beyond the ends
def _interp(x: float, xs: tuple[float, ...], ys: tuple[float, ...]) -> float:
  if x <= xs[0]:  # below the first point: first value
    return ys[0]  # walk the breakpoints...
  for i in range(1, len(xs)):  # ...find the segment x falls in...
    if x <= xs[i]:
      return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])  # ...and interpolate within it
  return ys[-1]  # past the last point: last value


# the module's "preview" model: how one unit of path angle becomes curvature (gain K2), which depends on speed and on
# how far ahead the module looks (preview distance = speed x preview time T)
@dataclass(frozen=True)
class Preview:
  """How a module turns path angle into curvature: K2(d), its own K2 table read straight between its
  points at its preview distance d. A row's preview is made from its module's generated numbers
  (from_module); nothing of it is typed here.

  The module looks ahead a time T that shortens with the curvature it is following, and clamps the
  distance traveled in T between two tables by speed. The controller keeps its own copy of T from
  the curvature it has sent (carcontroller_ext._path): it falls at once and recovers at the module's
  rate. Where the module's T falls more slowly, the controller's K2 is the higher of the two. That is
  the side to err on: a K2 held too high sends less path angle and costs a little tracking, and one
  held too low overshoots. For the same reason the copy starts
  at the module's T at power-up (t_start) when the build starts, which is at or after the module starts,
  and rises at the module's rate from then on, steering or not."""
  # longest preview time
  t_max: float                     # s
  # shortest preview time
  t_min: float                     # s
  # how much curvature shortens it
  t_per_curvature: float           # s per 1/m: how much a curvature shortens T
  # how much the precision bit shortens it
  t_precision: float               # s: how much the precision bit shortens T
  # recovery rate
  t_rise: float                    # s/s: how fast T recovers
  # lower distance limit by speed
  d_low: tuple[float, ...]         # m at speeds_kph
  # upper distance limit by speed
  d_high: tuple[float, ...]        # m at speeds_kph
  # The module's K2 table: (distances, m; K2, 1/m per rad), read straight between its points
  k2_table: tuple[tuple[float, ...], tuple[float, ...]]
  speeds_kph: tuple[float, ...] = SPEEDS_KPH  # the speed points of the two distance tables
  # How fast the module's T falls, s/s (negative). The controller's copy falls at once instead (the side
  # of less path angle; carcontroller_ext._path), so nothing reads it.
  t_fall: float = 0.
  # The generated numbers this preview was made from (core/module_tables.py)
  module: ModulePreview | None = None
  # T when the module starts, s: what its start-up leaves it at, not a table in its calibration (PREVIEW_TIME_AT_START)
  t_start: float = 0.

  @classmethod
  def from_module(cls, m: ModulePreview, t_start: float) -> "Preview":
    """The module's own preview, with its T at power-up."""
    # copy the generated numbers into this record
    return cls(t_max=m.t_max, t_min=m.t_min, t_per_curvature=m.t_per_curvature, t_precision=m.t_precision, t_rise=m.t_rise,
               t_fall=m.t_fall, d_low=m.d_low, d_high=m.d_high, speeds_kph=m.speeds_kph, k2_table=(m.k2_distances, m.k2), module=m,
               t_start=t_start)

  def preview_time(self, curvature: float, precision: int) -> float:  # the preview time the module settles at for a steady curvature
    """T for a curvature (1/m) held steady."""
    # start from the longest, subtract for curvature and for the precision bit
    t = self.t_max - self.t_per_curvature * abs(curvature) - (self.t_precision if precision else 0.)
    return min(max(t, self.t_min), self.t_max)  # clamp between shortest and longest

  def preview_distance(self, v_ego: float, t: float) -> float:  # how far ahead the module looks, in meters
    """d, m, at a speed (m/s) and preview time."""
    v_kph = v_ego * 3.6  # m/s to km/h
    d = 0.28 * v_kph * t  # distance = speed x time (0.28 ~ 1/3.6, so km/h back to m/s)
    d_high = _interp(v_kph, self.speeds_kph, self.d_high)  # the upper distance limit at this speed
    # as the modules do: past the upper table it is the upper table, else at least the lower one
    return d_high if d > d_high else max(d, _interp(v_kph, self.speeds_kph, self.d_low))

  def path_angle_gain(self, v_ego: float, t: float) -> float:  # the path angle gain K2 at this speed and preview time
    """K2, 1/m per rad, at a speed (m/s) and preview time."""
    return _interp(self.preview_distance(v_ego, t), *self.k2_table)  # look up K2 from the module's own table at that preview distance


# one row of the database: what BluePilot knows about one steering module software
@dataclass(frozen=True)
class StrategyRow:
  # a human-readable vehicle description
  vehicle: str                 # the vehicles the row is for, for people
  modules: tuple[tuple[str, str], ...]  # (F188 strategy, F10A data file): the exact pairs the row is for
  level: SupportLevel  # supported, fallback or not supported
  # which software the row is for, for people
  note: str                    # the strategies (F188) its pairs run
  calibrations: tuple[str, ...] = ()  # F124, exact, for a row that depends on calibration values; empty: any
  # LatCtlRampType_D_Rq while steering and in the inactive frames that end a request (the restart frame sends
  # FALLBACK_RAMP_TYPE). The frame carrying request 0 selects how fast the module ramps its torque out after a
  # disengage, and the steering frames' the ramp-out it starts itself, on some strategies; it does nothing on others
  # (confirmed per row in core/module_tables.py).
  ramp_type: int = 0  # ramp type bits sent on the wire
  # LatCtlPrecision_D_Rq. It shortens the preview on some strategies and does nothing on others.
  precision: int = 1  # precision bit sent on the wire
  # How the module turns path angle into curvature, with its own curvature rate and path angle rate:
  # what path angle needs to carry what curvature can't deliver in time.
  preview: Preview | None = None  # the module's preview model (None: no path angle)
  # how fast the module moves curvature
  curvature_rate: float = 0.   # 1/m per s: how fast the module moves its copy of the curvature signal
  # how fast it moves path angle
  path_angle_rate: float = 0.  # rad/s: the same for the path angle signal
  # The module takes the first frame after an inactive one whole, at no rate, whenever in its cycle the frame arrives, with the
  # frame a steering period after the inactive one (confirmed per row: module_tables.ModuleRow.at_once). So that frame can
  # carry the whole request, as far as the panda's window allows (quick engage); on every other row the first frame
  # ramps at the module's rate, as the module itself does there. Whole only once the module no longer reports Active:
  # BD's and the Lightning's once their torque has ramped out (under 0.1 Nm, at 50 Nm/s), the Ranger's once it is
  # under 20 Nm (confirmed). Still Active, the module takes the frame at its active rates from where the inactive frame left its copies; the panda's window
  # holds the frame to a jerk step from zero, so the controller is ahead of the module by that step at most, while the
  # module's ramp back lasts
  takes_frame_at_once: bool = False  # True: module accepts a step on the first frame after an inactive frame
  # The switch for path angle on this row. Off: the row steers by curvature alone, as a row without a
  # preview does, and its bound has no curve, so the panda refuses any path angle.
  # On: its bound has its module's curve. It is on for a row whose preview, curvature rate and path
  # angle rate are all known (tests/test_strategy.py checks every row).
  path_angle: bool = False  # path angle on/off for this row
  # Which of the panda's gain curves is this module's own (core/limits.py GAIN_CURVES, from its own
  # calibration), the curve of this row's bound (panda_bound). 0: none, no path angle.
  panda_gain_curve: int = 0  # which panda gain curve this module uses
  # The module's own lateral acceleration limit in the mode BluePilot requests, on its own speed axis
  # (core/module_tables.py). None: it has none, or it wasn't read.
  lat_accel_limit: ModuleLimit | None = None  # this module's own lateral acceleration limit table
  # What the row's numbers rest on: 'confirmed' (checked against the module itself before any drive), 'read' (taken
  # from the module's own calibration, not yet confirmed against the module) or 'unread' (no file for the module is
  # held yet); generated with the row (module_tables.ModuleRow)
  evidence: str = "unread"  # how well-proven the row is
  # Which of the panda's lateral acceleration tables caps the curvature on CAN FD (core/limits.py LIMIT_TABLES, the
  # module's own confirmed limit, or comma's cap where it has none), the table of this row's bound (panda_bound). 0:
  # comma's cap (the limit not confirmed)
  panda_limit: int = 0  # which panda lateral acceleration table applies on CAN FD
  # The number of the panda's bound for this row, which car init sends it (values_ext.FordSafetyFlagsSP.BP_BOUND;
  # core/module_tables.py PANDA_BOUNDS, the panda's safety/ford_bounds.h): the pair (panda_gain_curve, panda_limit).
  # Rows whose modules share both share the number. 0: none (no path angle, comma's cap)
  panda_bound: int = 0  # the bound number sent to the panda at car start

  # every distinct software part number this row covers
  @property
  def strategies(self) -> tuple[str, ...]:
    return tuple(dict.fromkeys(strategy for strategy, _ in self.modules))

  @property
  # path angle is used only when the switch is on and a preview model exists
  def uses_path_angle(self) -> bool:
    return self.path_angle and self.preview is not None

  # this row's lateral acceleration limit at a speed (m/s), or None
  def lat_accel(self, v_ego: float) -> float | None:
    limit = self.lat_accel_limit
    return None if limit is None else _interp(v_ego * 3.6, limit.speeds_kph, limit.lat_accel)  # look it up by km/h


FALLBACK_RAMP_TYPE = 0  # ramp type used without a row (and on restart frames)
FALLBACK_PRECISION = 1  # precision used without a row

# The plan for a module without a row, and for a row kept on the fallback: curvature alone, comma's
# stock constants, nothing of a module's own.
FALLBACK_ROW = StrategyRow("no row", (), SupportLevel.fallback, "", ramp_type=FALLBACK_RAMP_TYPE,  # the "no row" plan: curvature only, comma's stock constants
                           precision=FALLBACK_PRECISION)

# The lateral acceleration the planner's curve speed plans for on the fallback (a module without a row, or whose row
# is kept on the fallback or not supported), m/s^2: at each speed the lowest of every held module's mode-1 limit
# (generated: core/module_tables.py LIMIT_FALLBACK_CURVE_SPEED), as this project's choice for a module whose own
# limit is unknown. Modules without a lateral-acceleration limit (the 2020-24 Explorer, LX6C) don't enter it. A row
# with a module keeps its own limit. The curve speed alone reads it, not the curvature clip.
def fallback_curve_speed_lat_accel(v_ego: float) -> float:  # curve-speed planning on the fallback uses the lowest limit of all known modules (conservative)
  t = M.LIMIT_FALLBACK_CURVE_SPEED  # the generated fallback table
  return _interp(v_ego * 3.6, t.speeds_kph, t.lat_accel)  # look it up by km/h


# A row's data file '*': any data file, only where the generated row names the loan (module_tables.ModuleRow.lent)
ANY_DATA_FILE = "*"  # wildcard data file


# convert one generated row into the StrategyRow used here
def _row(r: M.ModuleRow) -> StrategyRow:
  """A table row from its generated module row: nothing of a module is typed here (tests/test_strategy.py
  test_no_module_number_is_typed). Path angle is the generated row's one switch: on only where its whole lateral
  step was confirmed against the module, with its preview and the T its start-up leaves (ModuleRow.path_angle)."""
  preview = None if r.preview is None or r.t_start is None else Preview.from_module(r.preview, r.t_start)  # the preview model, if the row has one
  return StrategyRow(
    # description, part numbers, level, note, ramp type, precision
    r.vehicle, r.pairs, SupportLevel[r.level], r.note, ramp_type=r.ramp_type, precision=FALLBACK_PRECISION,
    preview=preview if r.path_angle else None,  # preview only if path angle is on
    curvature_rate=r.preview.curvature_rate if r.path_angle and r.preview else 0.,  # curvature rate only if path angle is on
    path_angle_rate=r.preview.path_angle_rate if r.path_angle and r.preview else 0.,  # path angle rate only if path angle is on
    takes_frame_at_once=r.path_angle and r.at_once,  # quick-engage only if path angle is on
    path_angle=r.path_angle, panda_gain_curve=r.panda_curve, lat_accel_limit=r.limit,  # switch, gain curve, limit table
    evidence=r.evidence, panda_limit=r.panda_limit, panda_bound=r.panda_bound)  # evidence, CAN FD table, bound number


STRATEGY_TABLE: tuple[StrategyRow, ...] = tuple(_row(r) for r in M.ROWS)  # the whole database, built once at import


# the result of a lookup
@dataclass(frozen=True)
class StrategyMatch:
  identity: PscmIdentity  # what the module answered
  # the matched row (None: no row)
  row: StrategyRow | None  # None: no row for these part numbers
  # why, in words (shown in Settings)
  reason: str              # why this level, for the support row and the log

  @property  # (property)
  def level(self) -> SupportLevel:  # the support level: the row's, or fallback if none
    return self.row.level if self.row is not None else SupportLevel.fallback

  @property  # (property)
  def plan(self) -> StrategyRow:
    """The row to steer by: the module's own, or the fallback's when it has none, its row is kept on the
    fallback, or its row is not supported (nothing of that module's own is sent)."""
    # the row to steer with: the module's own, or the fallback row if none / fallback / not supported
    return self.row if self.row is not None and self.level not in (SupportLevel.fallback, SupportLevel.not_supported) else FALLBACK_ROW


# the reasons shown in Settings
NO_ANSWER = "The steering module didn't answer"
UNKNOWN_STRATEGY = "This steering software isn't in BluePilot's database yet"
UNKNOWN_DATA_FILE = "This steering software is in BluePilot's database, with another data file or calibration"
KEPT_ON_FALLBACK = "This steering software is known, and not yet supported"
NOT_SUPPORTED = "This steering module has no lane centering, so BluePilot can't steer it"
MATCHED = "Steering software and data file match BluePilot's database"
OLDER_SOFTWARE = "This steering software is older than Ford's current level"
SERVICE_MESSAGE_53105 = ("Ford has a service message for wheel oscillation with lane centering on some 2024 F-150s (SSM 53105). " +
                         "Ask a Ford dealer to update the power steering module")

# old software levels Ford has replaced: shown with a message telling the owner to get the update
# Software levels Ford has replaced. They have no row and stay on the fallback; the reason says what
# the owner can do. Strategy -> the reason by calibration prefix, "" for any other calibration or none.
# The 2024 F-150's first level: Ford's update for it is the level the 2024-26 row is for, and
# its service message (SSM 53105) names the trucks whose calibration is in this family.
SUPERSEDED: dict[str, dict[str, str]] = {
  "RL34-14D003-AD": {"RL34-14D004-E": SERVICE_MESSAGE_53105, "": OLDER_SOFTWARE},
}


# is this an old, replaced level? returns the message, or ""
def _superseded_reason(identity: PscmIdentity) -> str:
  reasons = SUPERSEDED.get(identity.strategy, {})  # messages for this software, if any
  # pick the one matching the calibration prefix, else the general one
  return next((reason for prefix, reason in reasons.items() if prefix and identity.calibration.startswith(prefix)), reasons.get("", ""))


# the lookup itself, in order:
def match_strategy(identity: PscmIdentity, table: tuple[StrategyRow, ...] | None = None) -> StrategyMatch:
  """The table row for a steering module: one of its exact pairs of strategy and data file, or none."""
  table = STRATEGY_TABLE if table is None else table  # the real database unless a test passes another
  if superseded := _superseded_reason(identity):  # replaced software: fallback, with the "update it" message
    return StrategyMatch(identity, None, superseded)  # (no row)
  if not identity.strategy or not identity.data_file:  # software or data file missing: fallback, "didn't answer"
    return StrategyMatch(identity, None, NO_ANSWER)  # (no row)
  if not any(identity.strategy in row.strategies for row in table):  # software not in any row: fallback, "not in the database"
    return StrategyMatch(identity, None, UNKNOWN_STRATEGY)  # (no row)
  for row in table:  # look through every row...
    # ...for this exact software + data file pair (or software + any data file)
    paired = (identity.strategy, identity.data_file) in row.modules or (identity.strategy, ANY_DATA_FILE) in row.modules
    if paired and (not row.calibrations or identity.calibration in row.calibrations):  # ...and the calibration, if the row needs one
      # pick the message for the row's level
      reason = {SupportLevel.fallback: KEPT_ON_FALLBACK, SupportLevel.not_supported: NOT_SUPPORTED}.get(row.level, MATCHED)
      return StrategyMatch(identity, row, reason)  # found it
  return StrategyMatch(identity, None, UNKNOWN_DATA_FILE)  # software known, but not with this data file/calibration: fallback


# look up this car (reads the part numbers from openpilot's firmware list)
def match_car(CP, table: tuple[StrategyRow, ...] | None = None) -> StrategyMatch:
  """The row for the car's steering module, from the start-up read in CarParams.carFw."""
  return match_strategy(PscmIdentity.from_car_fw(CP.carFw), table)


# some modules send their lane-centering status in 0x417 byte 2 instead of 0x3CC
def status_on_0x417(car_fw) -> bool:
  """Whether the steering module of this firmware list (CarParams.carFw, or the list car init has before it is
  stored) sends its lane-centering status on 0x417 (TrailerAid_Data2) byte 2 rather than 0x3CC, by its software
  part number (module_tables.LIMIT_STATUS_ON_0X417)."""
  return PscmIdentity.from_car_fw(car_fw).strategy in M.LIMIT_STATUS_ON_0X417  # true if this software is one of them


# same question, asked from the car's parameters
def limit_status_on_0x417(CP) -> bool:
  """Whether the car's steering module sends its lane-centering status on 0x417 (TrailerAid_Data2) byte 2 rather than
  0x3CC, by its software part number as read at start (module_tables.LIMIT_STATUS_ON_0X417).
  The car state reads the module's limit status from there on these modules only; on CAN FD it is 0x3CC's."""
  return status_on_0x417(CP.carFw)
