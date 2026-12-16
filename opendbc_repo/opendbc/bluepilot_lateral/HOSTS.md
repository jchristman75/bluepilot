# Hosting the BluePilot lateral

A host is an opendbc fork with this library at `<pkg>/bluepilot_lateral/` and the hook patch applied, plus the openpilot on top of it that fills the library's inputs each frame. `<pkg>` is the fork's opendbc package: `opendbc` on sunnypilot/opendbc (ford-op/opendbc, under bp-sunnypilot), `iqdbc` on IQ.Pilot, `opendbc` on StarPilot. This page is what a host provides and what it gets back.

## Mounting the library

A host mounts this repo at `<pkg>/bluepilot_lateral/`, directly inside its opendbc package, as a git submodule (ford-op/opendbc) or, in a host that takes no submodules (IQPilot, at `artifacts/package_sources/iqdbc/iqdbc/bluepilot_lateral/`), as a stamped copy of a release. Updating is a bump of the submodule's commit, or vendoring the new release (below). The hook patch below carries every file ford-op/opendbc adds or changes outside the library, so since it mounts the library it also carries the mount's `.gitmodules` entry.

The library never names its host's package. Python imports are relative: the library's own modules by `.`/`..`, the host's opendbc by one more level (`from ...car.ford.values import CarControllerParams` in `core/`), and `tests/test_core_imports.py` fails on any absolute `opendbc`/`iqdbc`/`openpilot` import. Safety headers include each other as `../safety/<file>.h` and the host's declarations as `../../safety/declarations.h`, relative to the including file. The host includes the library's safety as `"<pkg>/bluepilot_lateral/safety/ford.h"`.

### Without submodules: a stamped copy

From a clone of this repo, `tools/vendor.sh <release tag> <host>/<pkg>/bluepilot_lateral` makes the folder exactly the library at that tag (files it no longer has are removed), without `.github/` (`.gitattributes`), plus a `VERSION` file: the tag and the commit. Nothing inside the folder is ever edited: a change goes into this repo, gets released, and the host vendors the new tag. `tools/check_vendored.sh <folder>` lists anything in the folder that differs from the release in its `VERSION` and fails if there is something; a host can run it in its CI, and this repo's IQPilot checks run it on IQPilot's copy.

### Host bindings

The safety headers are written against upstream opendbc's names. A host whose names differ defines these before it includes `safety/ford.h` (`safety/lateral_declarations.h` has the defaults):

| macro | default (upstream, sunnypilot) | IQ.Pilot |
|---|---|---|
| `BP_HOST_CURVATURE_LIMITS` | `CurvatureSteeringLimits` | `NativeCurvatureSteeringLimits` |
| `BP_HOST_CURVATURE_STATE` | `safety.curvature_state` | `native_curvature_state` |
| `BP_HOST_RT_CURVATURE_RATE_CHECK` | `rt_curvature_rate_limit_check` | `rt_native_curvature_rate_limit_check` |
| `BP_HOST_STATE` | `safety.bp` | none: old layout, stays on v0.2.4 |
| `BP_HOST_LAT_ALLOWED()` | `(safety.controls_allowed \|\| safety.controls_allowed_lateral)` | `is_lat_active()` |
| `BP_HOST_SPEED_MISMATCH_CHECK()` | `speed_mismatch_check(safety.vehicle_speed_2 ...)`: comma's check, which ends `controls_allowed` and leaves lateral-only engagement (MADS) as it is. `bp-full` and `bp-opendbc` keep the default | `((void)0)`: IQ's `ford_rx_hook` runs it |
| `BP_HOST_CURVATURE_BAND_LIMITS` | undefined: no band on any row. BluePilot's Ford car code on `bp-full` defines it as `FORD_STEERING_LIMITS`: it measures the curvature on 0x077, so the rows without path angle get comma's band there. `bp-opendbc` and StarPilot leave it undefined. The flag alone is not enough: see "Turning the band on" below | undefined |

The limits struct needs only `max_curvature`, `curvature_to_can` and `frequency`.

**Turning the band on.** comma's band around the measured curvature (firmware control, rows without path angle) needs three things from the host, all together, as BluePilot's Ford car code on `bp-full` has them:

- `BP_HOST_CURVATURE_BAND_LIMITS` defined as a curvature limits struct that also has `max_curvature_error` and `curvature_error_min_speed` (`bp-full`: `FORD_STEERING_LIMITS`);
- in its panda RX hook, the measured curvature (`BP_HOST_CURVATURE_STATE.meas`) taken from the brake module's compensated yaw rate on 0x077 (`BrakeSnData_3`, `VehYawComp_W_Actl`), divided by the newest speed sample, while firmware control runs (not 0x091: the band would drift with the brake module's learned offset). `bp-full` requires 0x077 only when firmware control was selected at car start; the stock check and BluePilot's own lateral measure on 0x091;
- in its car state, `yaw_rate_meas` (that 0x077 sample, rad/s, the car's sign) and `yaw_rate_meas_speeds` (every speed the panda can have divided it by), which the controller keeps its command inside the band with (below).

A host with the flag but not the other two has a panda that refuses frames the controller sends: the controller keeps no band without `yaw_rate_meas`, and the panda's band then sits on whatever its RX hook measures. A host without the flag (`bp-opendbc`) has no band on any row, and the controller keeps none.

`BP_HOST_STATE` is the library's own safety state, a `FordBpSafetyState` (`safety/ford_state.h`). Upstream runs every safety hook on two copies of its state and compares them, so the host keeps one `FordBpSafetyState` in its per-copy state struct (upstream's `SafetyState`), and the library reads and writes it only through this macro.

### Upstream's safety layout: v0.3.0 and later

v0.3.0 and every later release need upstream opendbc's reworked safety code: the safety state in one `safety` struct (commaai/opendbc#3922) and the MISRA series that removed `SAFETY_MAX` / `SAFETY_MIN` / `SAFETY_CLAMP` for typed helpers. The library reads the new names directly; it does not compile against the old layout.

- A host on the old layout stays on v0.2.4 or earlier.
- To move past v0.2.4, a host takes upstream's safety rework first, then bumps the library and reapplies the hook patch for that release.
- There are no backports and no v0.2 maintenance branch: v0.2.4 is the last v0.2 release, and a host that wants a later fix upgrades.

## The hook patch

`tools/make_hook_patch.sh` prints it: every file outside the library that ford-op/opendbc changes from `master`, minus its own `.github/` (its CI). It fails unless the edited files are exactly the non-`.github` entries of `.github/bluepilot-hooks.txt`.

| file | what the hook does |
|---|---|
| `opendbc/car/ford/carcontroller.py` | Builds one `BluePilotLateral(CP, CP_SP, packer, CAN)`, the sunnypilot adapter (`hosts/sunnypilot/lateral.py`, below). Each frame `bp.update(CC_SP)` says whether BluePilot lateral is active (firmware control or its own lateral); if it is, `bp.step_lateral(CC, CS, apply_curvature_last)` builds the steering message at `STEER_STEP` and returns the curvature asked of the module. The library no longer builds Lane_Assist_Data1: the host builds its own, and while BluePilot's own lateral steers, `bp.lka_bits()` gives the angle-mode bits it adds to that frame (`can/fordcan_ext.with_angle_mode_bits`); None otherwise. Otherwise the stock path runs. The library replaces none of the host's other messages: the host sends its lane-keeping and cluster messages as it always does. |
| `opendbc/car/ford/carstate.py` | Reads Lane_Assist_Data3_FD1 into `pscm_status` (`host_types.PscmStatus.from_can`) on cars that carry it, and keeps the `steering_tx_blocked` count and the `steering_returns` list that `interface.py` fills. The module's limit status from 0x417 into `pscm_limit`, where the module sends it there (`core/strategy.py` `limit_status_on_0x417`), is BluePilot's Ford car code's (`bp-full`); without it the steering-limit alert reads 0x3CC only. |
| `opendbc/car/ford/interface.py` | Counts the steering frames (0x3D3, 0x3D6) the panda refused into `CarState.steering_tx_blocked`: pandad returns each refused frame on its bus + 0xC0. Appends every steering frame that came back, refused or sent on the bus, with its bytes, to `CarState.steering_returns` (the newest few kept): a path-angle row's controller reads and clears that list every steering frame (`core/carcontroller_ext.py`), so it knows which of its frames the panda took. |
| `opendbc/car/structs.py` | Imports `LateralInputs` from `host_types.py` and adds `CarControlSP.lateralInputs` and `CarParamsSP.lateralInputsRequired`. |
| `opendbc/sunnypilot/car/interfaces.py` | Calls `init_ford_lateral_sp(CP, CP_SP, params_dict)` (`hosts/sunnypilot/safety_param.py`) at car init, after the firmware query, the startup safety bit, `lateralInputsRequired` for every Ford, and dashcam only for a module the table marks not supported. |
| `opendbc/safety/declarations.h` | Includes `safety/ford_state.h` and adds one member, `FordBpSafetyState bp`, to `SafetyState`: the library's state, in both of the safety's redundant copies. |
| `opendbc/safety/tests/libsafety/libsafety_py.py` | Adds `safety/ford_state.h` to the headers the test bindings parse, so `SafetyState`'s `bp` member has a type. |
| `opendbc/safety/modes/ford.h` | Includes `safety/ford.h` and calls two checks, at most one of them running. On each of the two steering messages: `ford_bp_lmc_tx` (firmware control) when `BP_HOST_STATE.firmware` is set, else `ford_bpc_lmc_tx` (BluePilot's own lateral, `safety/classic/ford.h`) when `BP_HOST_STATE.lateral` is set, else the stock check unchanged. On Lane_Assist_Data1 it calls `ford_bpc_lka_tx` (angle mode's state, from the frame's unused bits); in its RX hook `ford_bpc_rx_hook` (the pinion angle_meas source, and firmware control's count of the speed samples on `FORD_BrakeSysFeatures`, which its start-up hold waits for), and it skips the yaw-rate measurement while `BP_HOST_STATE.pinion_curvature` is set; `ford_init` calls `ford_bp_init`, which sets up whichever check the bits name (`ford_bpc_init` for classic's). |
| `opendbc/safety/tests/test_bluepilot_lateral.py` | New: hands the library's `safety/tests/` to upstream's test discovery, so upstream's `test.sh` and `mutation.py` run the BluePilot safety tests. |

## At car start

- **The steering module's part numbers** come from Ford's firmware query (`opendbc/car/ford/values.py` `FW_QUERY_CONFIG`: F188 matched, F10A and F124 logged, all from 0x730 on bus 0), which a Ford never takes from openpilot's cache (`opendbc/car/car_helpers.py`): its steering software changes over the air. `strategy.PscmIdentity.from_car_fw` reads them from `CP.carFw`; a replayed route keeps the drive's. That query and the cache rule are BluePilot's Ford car code's (`bp-full`): on a host without them (`bp-opendbc`) the module's data file is never read, so no row matches and BluePilot's own lateral steers with "Database Tuning" on too.
- **The settings.** `params/manifest.py` holds every setting; `python -m <pkg>.bluepilot_lateral.params.manifest` prints their `params_keys.h` lines. `disable_BP_lat_UI`, `FordPrefFirmwareLateral` and `FordPrefSteerAngleCurvature` are read from the car-init params dict; the rest, BluePilot's own lateral's tuning, every frame from the host's published settings (`CarControlSP.params`; `BP_LATERAL_PARAMS` in `classic/values.py`). `TUNING_KEYS` are the ones a host grays out while firmware control steers.
- **The safety bits.** `values_ext.ford_safety_param(CP, params_dict)`, called after the firmware query, returns 0 with "Disable BP Lateral Control" on. With "Database Tuning" on and a row for the module: bit 6, `BP_FIRMWARE`, and the number of the matched row's bound in bits 7-11, `BP_BOUND` (`StrategyRow.panda_bound`; 0: none). Otherwise bit 5, `BP_LATERAL` (BluePilot's own lateral), with its pinion source in bits 0-4 (bp-dev's layout). The panda's own table of bounds (`safety/ford_bounds.h`, generated with `core/module_tables.py` `PANDA_BOUNDS`) gives that number's gain curve (`safety/ford_gain_curves.h`; none: the panda refuses any path angle) and its CAN FD lateral acceleration table (`safety/ford_limit_tables.h`; none: 2.4). Each number names one (curve, table) pair taken from the module's own calibration, confirmed and reviewed, rows whose modules share both share the number, and a number is never reused or renumbered; so the host names a bound but never sends one, and the curves and tables are not limited by the bits (31 numbers). The host sends the bits to the panda in its second safety param (sunnypilot: the adapter ORs them into `CP_SP.safetyParam`; IQ.Pilot: `CP_IQ.iqSafetyFlags`, whose other bits IQ.Pilot sets only for other brands). StarPilot has no second param: its adapter shifts the bits into bits 9-15 of its Ford `safetyParam` (`hosts/starpilot/safety_param.py`), and its `ford_init` hands `(param >> 9) & 0x7F` to `ford_bp_init`. Firmware control's bits don't fit there, and StarPilot doesn't read the module: its adapter asks for BluePilot's own lateral on every Ford. The controller reads the same bits, so both layers run the same check for the whole drive.
- **The pinion source on the Expedition.** Use it with angle mode: on a platform with a fitted row only angle mode keeps its command inside the panda's own pinion measurement band (`PINION_SHADOW_BAND` in `classic/values.py`). The Expedition is the only such platform today; on every other platform neither mode keeps the command inside the band, so the advice does not apply there. The Expedition's row (`FORD_PINION_FITTED_GEOMETRY` in `classic/values.py`) is fitted on one standard-wheelbase truck: provisional, and not checked on the Expedition MAX, which gets the same row (#52).
- **The switch, for comma's car controller.** `values_ext.ford_lateral_flags(CP, params_dict)` returns `FordLateralFlagsSP.BP_LATERAL_SWITCHED_OFF` when "Disable BP Lateral Control" is on; the sunnypilot adapter ORs it into `CP_SP.flags` (never sent to the panda), and the Ford car controller then runs comma's stock path exactly, its `anti_overshoot` included. Clear (the fallback: a module without a row, the switch off), the smoothing is left out. Other hosts do not set it.

## Every frame: inputs

A host fills `CarControlSP.lateralInputs` (`host_types.LateralInputs`) for a car whose `lateralInputsRequired` is set: every Ford, BluePilot lateral on or off.

| fields | from | read |
|---|---|---|
| `pandaLateralAllowed` | `pandaStates`: every panda in a car's safety mode allows lateral control (`controlsAllowed`, or the host's lateral-only engagement); a second panda the car isn't on (no output) doesn't count. True until a panda state was seen | yes: the controller sends the inactive frame while it is false |
| `safetyTxBlocked` | `pandaStates.safetyTxBlocked`, summed over the pandas: every refused message, a button press too | on a host whose car state has no `steering_tx_blocked`, any rise restarts and counts; on one that counts them it is not used (it names no message: a refused button press is not a refused steering frame) |
| `pandaCarSafety` | `pandaStates` is current (alive) and a panda runs a car's safety mode (not silent, no output, ELM327 or all output). True until a panda state was seen | by firmware control only: after it was false the controller waits out the panda's hold after its safety mode is set (`limits.INIT_HOLD`) before it asks to steer |
| `lateralDelay` | `lateralDelay.lateralDelay`, openpilot's delay learner | by classic/ only (angle mode's lookahead) |
| the model path, lane lines, lane change state, vehicle parameters, `valid` | `modelV2`, `vehicleParameters` | by BluePilot's own lateral (classic/) only, every frame it steers: its curvature and angle strategies and lane centering run on them. Firmware control does not read them |

Firmware control builds its command from `CarControl.actuators.curvature` and the car state alone. The car state carries `pscm_status` on cars whose module reports it (CAN FD); `None` elsewhere. It may carry `pscm_limit`, the module's limit status from another frame (the 2020-24 Explorer's 0x417), which then wins over `pscm_status.limit`; `None` or absent elsewhere. It may carry `pscm_lc_state`, the module's lane-centering status as the car state reads it (0x417 there, 0x3CC on CAN FD), which the status's `pscmState` takes over `pscm_status.state`; the request rule reads `pscm_status` alone. It also carries `steering_tx_blocked`, the steering frames the panda refused so far: only a rise in it restarts the steering (one inactive frame). A refused button press (a cancel the panda refuses once cruise is off) is not a refused steering frame. On a row without path angle it reads `yaw_rate_meas`, the newest compensated yaw rate sample from 0x077 (rad/s, the car's sign), and `yaw_rate_meas_speeds`, every speed the panda can have divided that sample by, and keeps its command inside comma's band around the measured curvature (`core/limits.curvature_band`); absent or `None` on a host whose panda has no band.

## Reading status

`BluePilotLateral.status()` returns `host_types.LateralStatus`, the last steering frame's values, plain values a host can copy into its own message type field by field (BluePilot: `ControllerStateBP.lateral`). From construction, before the first steering frame, it already carries `active`, the support level, its reason, the part numbers and the lane message, so a host can record how the car is steered at car start.

| fields | |
|---|---|
| `active` | BluePilot's controller ran (false: the stock command did) |
| `supportLevel`, `supportReason`, `strategy`, `dataFile`, `calibration`, `laneMessage` | how this car is steered and why (`core/strategy.py`), and the part numbers read this start |
| `requestState`, `pscmState`, `pscmLimit`, `pscmCapability` | what the controller is doing about lane centering, and what the module says |
| `pscmLimitAlert` | the module has reported its torque limit reached (limit status 2) on every steering frame for `PSCM_LIMIT_DWELL` (0.3 s) while the controller asks it to steer: a host raises its steering-limit alert from it (BluePilot: selfdrived's "Turn Exceeds Steering Limit"). Always false where the module reports no limit status |
| `requestedCurvature`, `commandedCurvature`, `curvature`, `pathAngle`, `measuredCurvature`, `limited` | the planner's request, what the module is asked to steer for, the two signals sent, the measurement, and whether the panda's window held the command back |
| `pathAngleEnabled` | path angle is switched on for this module's table row and the panda was told so at car init |
| `lateralAccelLimit`, `lag` | for a planner: the most lateral acceleration asked of the module at this speed, and a lag entry kept for the layout, 0 (no row carries one) |
| `degraded`, `degradedReason` | the health check: the module answers Denied, or reports its lane-centering inputs Faulty |

On the stock path it carries the support level, its reason and the part numbers, with `active` false.

While BluePilot's own lateral steers, `BluePilotLateral.classic_status()` returns `host_types.ClassicStatus`, its own values as bp-dev publishes them (`ControllerStateBP`'s first six fields and the lateral mode: uncertainty, rate and deviation clips, the driver's-turn pause, the stall blip); None otherwise. `status()` is filled on both paths.

## What the library uses from the host's opendbc

Every host is an opendbc fork, so the library uses these directly:

- `<pkg>.car`: `structs`, `DT_CTRL`, `ACCELERATION_DUE_TO_GRAVITY`, `uds`, `carlog`, `fw_query_definitions`, `isotp_parallel_query`, `lateral.ISO_LATERAL_ACCEL`, `ford.fordcan.CanBus`, `ford.values` (`CarControllerParams`, `FordFlags`).
- `can/fordcan_ext.py` sets LateralMotionControl2's checksum itself: upstream's packer fills Ford checksums (and overwrites it with the same value), IQ.Pilot's doesn't. It clamps every path signal to its DBC range, in the wire's sign.
- The safety headers use `modes/ford.h`'s Ford constants and upstream's safety helpers, through the bindings above. `safety/lateral.h` and `can/fordcan_ext.py` copy upstream functions, pinned per host package by `tests/test_bluepilot_upstream_copies.py`, so a host where one changed fails that test (a host with no pins skips it).
- The safety tests use the host's test harness: `<pkg>.safety.tests.test_ford`, `common` and `libsafety.libsafety_py`. `tests/host.py` names the host's own structs, adapter and libsafety setters for the tests that touch them. `tests/sim.py` drives sunnypilot's real Ford car interface against the compiled safety and skips on other hosts.

## The core's API, and the host adapters

The core takes only the library's types:

- `layer.lateral.BluePilotLateral(CP, safety_param, packer, CAN)` (over the core, `core.carcontroller_ext.PathController`): `safety_param` is the startup bits (`ford_safety_param`). It matches the car's module against the table from `CP.carFw`.
- `update(inputs, params)`: `inputs` is a `host_types.LateralInputs`, `params` the settings published this frame ((key, value) pairs or a `params/param_store.ParamStore`). Returns whether BluePilot lateral is active. Then `step_lateral(CC, CS)`, `status()`, `classic_status()` and `lka_bits()` as above.

Changes from the hosts of v0.3.x:

- `update()` no longer takes `frame`: the layer counts frames itself.
- `step_lka` is gone: the host builds its own Lane_Assist_Data1 and adds `lka_bits()`.
- `LateralStatus` lost classic's fields (`lateralUncertainty`, the rate and deviation clips, `humanTurnLateralPaused`, `stallBlipActive`, `primary_lateral_control`) to `ClassicStatus`, from `classic_status()`; `disable_BP_lat_UI` is gone from it.
- `disable_BP_lat_UI` is read at car start only (no longer in `PER_FRAME_KEYS`): a change takes effect at the next start.

Nothing under `core/`, `can/`, `params/` or `safety/` imports a host (`tests/test_core_imports.py`).

- `hosts/sunnypilot/`: `lateral.py`, a `BluePilotLateral(CP, CP_SP, packer, CAN)` with `update(CC_SP)`; `safety_param.py`, `init_ford_lateral_sp` (above).
- `hosts/iqpilot/`: `lateral.py`, `BluePilotLateral(CP, CP_IQ, packer, CAN)` with `update(CC_IQ)`; `safety_param.py`, `init_ford_safety_param_iq(CP, CP_IQ, params_dict)`, which ORs the bit into `CP_IQ.iqSafetyFlags` and sets `lateralInputsRequired`. Edited to match this version, not run: IQ.Pilot is still on the old safety layout, and `hooks.patch` there still calls hooks this version no longer has; it needs redoing on an IQPilot tree before that host runs.
- `hosts/starpilot/`: `lateral.py`, `BluePilotLateral(CP, packer, CAN)` with `update(frame_inputs)`, where `FrameInputs` carries `lateralInputs` in place of a CarControl extension; `safety_param.py`, `init_ford_safety_param_starpilot`, `bp_safety_param` and `lateral_inputs_required`. StarPilot's Transit (`FordFlags.LKA_STEERING`) gets neither. Edited to match this version, not run on a StarPilot tree.

Another host writes its own adapter against the same API.

## Running the tests

- Python tests: `python -m unittest discover -s <pkg>/bluepilot_lateral/tests -t .`, from the directory that holds `<pkg>`.
- Safety tests: the host's `<pkg>/safety/tests/test.sh` runs them, through a loader (ford-op/opendbc's `test_bluepilot_lateral.py`) or by naming `../../bluepilot_lateral/safety/tests` (IQ.Pilot: its cross-mode TX sweep reads `TX_MSGS` off every `Test*` class in its directory, so a loader there breaks it). Coverage of the BluePilot headers and `modes/ford.h`: `safety/tests/bluepilot_coverage.sh`, which runs the library's tests itself where the host has no loader; mutation: `safety/tests/bluepilot_mutation.py` (needs the host's `mutation.py`, which IQ.Pilot doesn't have).
- What BluePilot's Ford car code (ford-op/opendbc `bp-full`) adds to its host: the band around the curvature measured on 0x077 (with firmware control), the stock path's inactive frame while the panda withdraws lateral control under MADS, the module's limit status on 0x417, the steering module's firmware query, its platforms and test_ford's tests of them. The tests that need it skip on a host without it, such as a host with the hook patch alone (`bp-opendbc` and the tree this repo's CI builds from it). `tests/host.py` `FORD_CAR_CODE` probes each part, and `tests/test_host_features.py` fails a host that has only some of them.
- The simulations, the real car controller against the compiled check (`safety/tests/sim_ford_bluepilot_window.py`): named outside `test*.py`, so the safety suite, its coverage run and mutation skip them (each would run them again, and they are most of the suite's time). From the directory that holds `<pkg>`, one test per process on every CPU the machine lets the job use: `unittest-parallel --level test --disable-process-pooling -j "$(nproc)" -s <pkg>/bluepilot_lateral/safety/tests -t . -p 'sim_*.py'`.
- On a clean sunnypilot/opendbc checkout: `tools/test_on_host.sh <checkout>`, from a ford-op/opendbc checkout. It copies the library as committed and applies the hook patch to a temporary clone, then runs both.
- On IQPilot: `hosts/iqpilot/host.sh tree <dir>` builds iqdbc from IQ.Lvbs's repo at the pinned commit with `hosts/iqpilot/hooks.patch` (IQPilot's hooks, kept here until IQPilot carries them) and the library, vendored; `host.sh test <dir>` runs the library tests, IQPilot's safety suite with the BluePilot ones (minus `known_failures.txt`, IQPilot's own) and coverage; `host.sh make <dir>` writes the hook patch back after editing the hooks in `<dir>/host`. CI's `iqpilot` job runs tree and test. Every night `iqpilot pin check` tries IQ.Lvbs's latest `beta`: green moves the pin in a PR it merges itself (dropping `hooks.patch` once IQPilot carries the hooks), red keeps one issue open saying which step failed.
