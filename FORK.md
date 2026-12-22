# SoRadGaming/opendbc: fork notes

This is sunnypilot's opendbc, carried on branch `sp-master` for one car: the 2013–2015 Honda Accord V6 (AU),
`HONDA_ACCORD_9G_AU`, platform flag `HondaFlags.ELESYS`, with a comma pedal and an aftermarket EPS-LKAS gateway board.
`SoRadGaming/sunnypilot` pins this branch through its `opendbc_repo` submodule (`.gitmodules`: this URL,
`branch = sp-master`).

The full merge guide and the per-area documents live in the sunnypilot repo, under `docs/fork/`:

* local: `S:/OP/sp-live/docs/fork/` (WSL: `~/sp-merge/docs/fork/`)
* GitHub: `SoRadGaming/sunnypilot` → `docs/fork/`

| document | covers |
|---|---|
| `README.md` | index, inventory with conflict risk, collision checks, merge procedure |
| `GATEWAY-UPDATE.md` | area A: updating the board's firmware from the comma over CAN |
| `LKAS-GATEWAY-PROTOCOL.md` | area B: openpilot steering the EPS through the board |
| `CAR-HONDA-ACCORD-9G-AU.md` | area C: the car |
| `UPSTREAM-2026-12.md` | the last sync, openpilot 1.0: what arrived, what it does on this car, the decisions, the first drive, going back |
| `UPSTREAM-2026-09.md` | the 2026-09 upstream sync |

## Where it stands (2026-12-23, after the openpilot 1.0 sync)

| | |
|---|---|
| upstream | `sunnypilot/opendbc` `master` at `4cae2ae0`, the opendbc that sunnypilot `fa0c401a4` (openpilot 1.0) pins; the commands below fetch it to `refs/upstream/master` |
| fork point | **`4cae2ae0`**, merged in two steps into push20's `34841713` (branch `sync1207-merge`): `c9f9841e` (`d356eeab`), then the seven commits after it (`fd551e97`). The fork point before the sync was `f95f996f` (2026-09-27), and `b9712d20` (2026-06-08) before that. |
| fork HEAD | `fd551e97` and this file's commit on `sync1207-merge`. After the owner's port (below) that becomes `sp-master` and sunnypilot's pinned pointer when the sync lands. |
| upstream commits not in the fork | 0 on 2026-12-23 (the sync brought 290) |
| fork commits since the fork point | 126 at `fd551e97` (112 excluding merges). A merge keeps history, so this counts every fork commit since `b9712d20`; use the diff to see what the fork carries. |
| files changed | 61 against `4cae2ae0`, this file and `.codespellignore` included (31 plus this file after the 2026-09 sync) |

**Branches.** This fork's GitHub default branch is `master` (`fe144714`), not `sp-master`. The submodule clone in the
Windows checkout (`S:/OP/sp-live/opendbc_repo`) fetches only `master`
(`remote.origin.fetch = +refs/heads/master:refs/remotes/origin/master`), so there is no local `origin/sp-master`,
`origin/HEAD` is `origin/master`, and the local `sp-master` has no upstream configured. The WSL clone used for the sync
fetches every branch. Check the remote with `git ls-remote origin sp-master` and push with `git push origin sp-master`
(`GIT_LFS_SKIP_PUSH=1` in front if the LFS pre-push hook complains about objects the clone never downloaded).

```bash
git fetch --no-tags https://github.com/sunnypilot/opendbc.git +master:refs/upstream/master
git merge-base HEAD refs/upstream/master                            # 4cae2ae0 until upstream moves on
git rev-list --count refs/upstream/master..HEAD                     # 126 at fd551e97
git rev-list --count HEAD..refs/upstream/master                     # 0 on 2026-12-23: the next merge's size
git diff --name-status refs/upstream/master HEAD                    # 61 files on 2026-12-23, this one included
MB=$(git merge-base HEAD refs/upstream/master)
git rev-list --count $MB..refs/upstream/master -- <file>            # conflict risk of one file
git grep -n -E "FORK(\(|:)" -- opendbc | wc -l                      # 233 after the 2026-12 sync (230 at push20; 107 on 2026-10-05, 31 after the 2026-09 sync)
```

## Files by area

The number after each file is the count of upstream commits touching it since the fork point, which is **0 for every
file** right after the sync; re-run the command above before the next merge. **Bold** marks a file that conflicted in
the 2026-09 merge.

### A. Gateway update: board firmware identity

* **`opendbc/car/honda/carstate.py`** (0): registers `GW_VERSION` (`0x707`) and `GW_BUILD` (`0x70F`) liveness-exempt
  (`float("nan")`). The file is also in B and C.
* `opendbc/sunnypilot/car/honda/carstate_ext.py` (0): `_update_linbus_firmware()` latches the `fw*` fields. The file is
  also in B and C.
* `opendbc/car/structs.py` (0): `CarStateSP.LinbusGateway.fwValid`, `fwGitHash`, `fwDirty`, `fwAppSlot`,
  `fwBootloader`, `fwReadOnly`, `boardUid` and `fwBuildValid`. The **names** must match sunnypilot's `custom.capnp`:
  card converts with `new_message(**asdict)`, so a missing or extra name raises on a drive. Order is not load-bearing.
  The sunnypilot test `test_capnp_and_dataclass_agree` pins the eight `fw*` names and their relative order only.
* `opendbc/dbc/generator/honda/_sunnypilot_linbus_gw.dbc` (0): `GW_VERSION` and `GW_BUILD`, including
  `BUILD_SP_FRESH`.

### B. LKAS gateway protocol

* **`opendbc/car/honda/carcontroller.py`** (0):
  * `BRAKE_RELEASE_FRAMES` / `brake_release_scale()`, the brake-release ceiling;
  * `serial_gateway` LDW bits on `0x0E4`;
  * the reported torque (2026-10): `linbus_gateway_actuating(CS)`, and after `new_actuators.torque = self.last_torque`
    a `FORK(HONDA_ELESYS)` hunk that reports `0.0` while `CS.out_sp.linbusGateway.actuating` is False. torqued, the
    `steer_limited_by_safety` check in controlsd and the torque bar read it; `last_torque`, the rate limiter,
    `torqueOutputCan` and `0x0E4` are untouched. A missing or odd `out_sp` answers "actuating", i.e. the old report,
    so `update()` cannot raise on it. The board's lane-change ceiling (`0x704 INH_BLINKER`) is deliberately NOT
    reported: clipped to it, the report made the ceiling "limited by safety" and stopped `steerSaturated` for as
    long as the blinker was on (lcalert, tried and dropped 2026-10-12; the hunk's comment says why);
  * `SP_HUD_STATUS` sent on bus 0 with `lat_ready = CC_SP.mads.enabled or CC.latActive` and `op_state`;
  * `LKAS_HUD` is not sent. The board's Stage 10 image owns `0x33D` on bus 0 (board `df42a0d`), and openpilot reads `LKAS_PROBLEM` back from it.
* **`opendbc/car/honda/hondacan.py`** (0): `create_steering_control(..., serial_gateway, ldw_left, ldw_right)`,
  `SP_HUD_PROTOCOL_VERSION = 3`, `SP_OP_STATE_*`, `SP_HUD_MAX_TORQUE = 0`, `create_sp_hud_status()`. Since
  2026-10-12 `OP_SATURATED` carries `CC_SP.lateralControl.steerSaturated` (selfdrived's conditions), not `saturated`.
* **`opendbc/car/honda/carstate.py`** (0): registers `GW_ACTIVE`, `GW_STEER_GRANT` and `EPS_LIN_RAW`
  liveness-exempt, and changes the call to `CarStateExt.update_ext(self, ret, ret_sp, can_parsers)` (`update()` until
  the 2026-12 sync renamed the mixin methods).
* `opendbc/sunnypilot/car/honda/carstate_ext.py` (0):
  * `_update_linbus_gateway()` decodes `0x704`. It sets `linbusGateway.present = True` every frame on every
    `HONDA_ELESYS` car, board or no board; since 2026-10-12 also `blinkerCapped` (`INH_BLINKER` and fresh; logged,
    nothing acts on it);
  * `_update_linbus_grant()` decodes `0x70B`, and since 2026-10-06 counts the frames that arrive (`grantSeq`, one
    step per new frame; MADS ends its driver-override pause only when it moves);
  * `_update_driver_torque_validity()` and `_eps_lin_driver_torque_valid()` substitute `0x700 EPS_LIN_RAW` when
    `0x18F` is latched (`SERIAL_TORQUE_TO_CAN = -64.5`);
  * constants `LINBUS_*_STALE_FRAMES`, `STEER_TORQUE_STALE_FRAMES`, `GRANT_STATES_STEERING`, `GRANT_RETRY_KEY_CYCLE`.
* `opendbc/car/structs.py` (0): `CarControlSP.LateralControl`, `CarStateSP.driverTorqueStale`, and the
  `CarStateSP.LinbusGateway` control fields (since 2026-10-06 also `grantSeq`, sunnypilot `custom.capnp` `@27`; since
  2026-10-12 `blinkerCapped` `@28` and `CarControlSP.LateralControl.steerSaturated` `@3`). (Area C, 2026-10-03: `CarStateSP.vsaFault` and `vsaStoredFault`; the names
  must match sunnypilot's `custom.capnp` `@3`/`@4`, pinned by its `test_vsa_fault_alert.py`.)
* `opendbc/dbc/generator/honda/_sunnypilot_linbus_gw.dbc` (0): `0x500 SP_HUD_STATUS`, `0x700 EPS_LIN_RAW`,
  `0x704 GW_ACTIVE` (`ENGAGED`, `DRY_RUN`, since 2026-10-12 `INH_BLINKER`), `0x70B GW_STEER_GRANT`. It must not use a signal named `COUNTER` or `CHECKSUM` on the board's
  frames (a `honda_` DBC makes the parser validate a Honda checksum on those names); `0x500`, which openpilot sends,
  does use them.
* `opendbc/dbc/generator/honda/_steering_control_e.dbc` (0): `0x0E4` byte 2 (`LDW_RIGHT`, `LDW_LEFT`,
  `SET_ME_X00_3` held at zero), and `STEER_STATUS.STEER_CONTROL_ACTIVE`.
* `opendbc/safety/modes/honda.h` (0): `0x500` on bus 0 in the stand-down TX lists. The file is also in C.
* `opendbc/safety/tests/common.py` (0): `0x500` is exempt between the two `TestHondaElesys*` classes only (both
  stand-down lists carry it), tagged `FORK(LKAS-GATEWAY)`. Added in the sync; it fixed two cross-mode failures that
  predate it.
* `opendbc/sunnypilot/car/honda/test_dynamic_tuning_integration.py` (0): sections [7], [8] and [10]–[15].

### C. The car

* **`opendbc/car/honda/values.py`** (0):
  * `HondaFlags.ELESYS = 8192` (1024 until the 2026-12 sync: upstream took 1024 for `HAS_BSM`),
    `HondaSafetyFlags.ELESYS_SCM_STANDDOWN = 32`, `CAR.HONDA_ACCORD_9G_AU`;
  * `HONDA_ELESYS = frozenset(c for c in CAR if c.config.flags & HondaFlags.ELESYS)`, after the `HONDA_BOSCH*` sets
    (it was `CAR.with_flags(...)` before the sync);
  * `STEER_THRESHOLD` 600;
  * FW query `non_essential_ecus`.
* **`opendbc/car/honda/interface.py`** (0):
  * gearbox `0x188` → automatic;
  * `longitudinalActuatorDelay` 0.6, `stopAccel` -0.8. **No `vEgoStopping`**: upstream deprecated it (assigning it
    raises), and the car's 0.8 m/s stopping speed now lives in sunnypilot's
    `openpilot/sunnypilot/selfdrive/controls/lib/stopping_tune.py`;
  * `steerActuatorDelay` 0.18 (0.38 until 2026-10), `steerAtStandstill`. The car's delay is ~0.38 s; both readers of
    the bare value (lagd's `initial_lag` and the LagdToggle-off path) add 0.2, so 0.18 lands them on 0.38, not 0.58;
  * `lateralTuning.torque.latAccelOffset = -0.43`, the seed torqued and the torque controllers start from (the
    sunnypilot `torqued.py` FORK hunk reads it, and sunnypilot's `interfaces.py` FORK hunk keeps it when
    EnforceTorqueControl or NNLC re-runs `configure_torque_tune()`). `configure_torque_tune()` sets 0.0 for every
    other car;
  * the stand-down safety parameter;
  * `minEnableSpeed` 19 mph, and in `_get_params_sp()` the exemption that keeps it: upstream `4455464a` sets `-1` for
    every gas-interceptor car, `candidate not in HONDA_ELESYS` keeps this one at 19 mph.
* **`opendbc/car/honda/carcontroller.py`** (0):
  * `compute_gb_honda_elesys()`, reached through `compute_gas_brake(accel, speed, CP)`'s
    `elif CP.carFingerprint in HONDA_ELESYS`;
  * `brake_pump_hysteresis_elesys()` and `ELESYS_PUMP_*`;
  * dynamic-tuner hooks (`hill_accel`/`adjust_accel`, `brake_gain`, `wind_scale` (a constant 1.0 since 2026-10)) and
    the 32-count brake release.
    These are gated by the tuner (toggle on, and Nidec with openpilot longitudinal), not by `HONDA_ELESYS`;
  * the soft final stop (2026-10): `self.soft_stop = ElesysSoftStop()` only for `HONDA_ELESYS` with the tuner on, and
    `apply_brake = self.soft_stop.update(...)` between the learned brake gain and the 32-count release, all
    `FORK(HONDA_ACCORD_9G_AU)`. Every other car, and this one with the toggle off, never builds it;
  * a NaN-`vEgo` guard in the Nidec brake block (2026-10): a non-finite `vEgo` made the `int()` raise, which means no
    0x1FA and a `BRAKE_ERROR` a second later; it now falls back to the brake without the aero credit. Finite values are
    untouched;
  * a `FORK(HONDA_ACCORD_9G_AU)` decision comment above `pcm_override = True`: `CRUISE_OVERRIDE` stays the constant 1
    (sunnypilot `CAR-HONDA-ACCORD-9G-AU.md` 7.7). Nothing on the wire changed;
  * `SCM_BUTTONS` re-sent on `CAN.camera` every 4th frame, only when `openpilotLongitudinalControl`;
  * `pcm_accel` computed from `adjust_accel` (pitch feed-forward, 0 with the tuner off), and a `FORK:` comment
    explaining why there is no PCM crossfade (history in sunnypilot `CHANGELOG-elesys.md` section 14). No upstream code
    was removed there.
* **`opendbc/car/honda/hondacan.py`** (0): the `BRAKE_COMMAND` units bit, through two keyword arguments at the end of
  upstream's signature, `create_brake_command(..., stock_brake, CP_SP, is_metric=True, elesys=False)`, and
  `create_scm_buttons_no_cruise()`, which copies `SCM_BUTTONS` with `MAIN_ON = 0` and `CRUISE_BUTTONS = 0`.
* **`opendbc/car/honda/carstate.py`** (0): `update_gear_elesys()` / `SPORT_DWELL`, taken only when the gearbox frame
  has `GEAR` (a fingerprint with 0x191 and no 0x188 raised `KeyError('GEAR')` under fuzzing; 2026-10); `VEHICLE_DYNAMICS`
  registered liveness-exempt with the gateway frames (2026-10-03), for the VSA fault monitor - nothing else on any Honda
  reads 0x1EA - and with `ignore_counter` set on its `MessageState` (a hunk after the parsers are built; its checksum is
  still checked), so a provisional signal can never cost `canValid`; the ELESYS `stockAeb`, which also
  sets `carFaultedNonCritical = True` when stock AEB fires with `ACC_HUD.ACC_ON == 0`; `LKAS_PROBLEM` from bus 0,
  inside upstream's `if not (self.CP.flags & HondaFlags.BOSCH):`; `scm_buttons` and `econ_on`.
* `opendbc/sunnypilot/car/honda/carstate_ext.py` (0): `fuelGauge` from `SCM_BUTTONS.FUEL_LEVEL` / 105; since 2026-10-03
  `_update_vsa_fault()`, the last call of the `HONDA_ELESYS` block (after upstream has set `accFaulted`), which fills
  `carStateSP.vsaFault` / `vsaStoredFault` from `vsa_fault.py` and **never raises** (anything unexpected reads False,
  logged once).
* `opendbc/sunnypilot/car/honda/vsa_fault.py` (new, 2026-10-03): `VsaFaultMonitor`, the VSA's own fault from
  **provisional** bits named from timing (incident 2026-10-01, Honda DTC 32-11; sunnypilot `CAR-HONDA-ACCORD-9G-AU.md`
  6.6). `vsaFault` = 0x1A4 b2.2/b2.3, or 0x1EA b6.2 with `accFaulted` once the start-up window is over; `vsaStoredFault`
  = any of 0x1A4 b3.3/b4.0/b6.0 (`FAULT_ONLY_LAMP_SIGNALS`, never in a bulb check nor anywhere outside routes 110-113:
  counted from the first frame) or b3.6/b3.7 (`BULB_LAMP_SIGNALS`, counted after a 5 s start-up window; the bulb check
  lights b3.4-b3.7 for up to 3.08 s), 0.5 s set and clear debounce; both False after 0.5 s without a 0x1A4 frame, and the
  window restarts. On a stored start the flag rises 0.5 s after card's first frame. b3.5/b4.1 are left out on purpose:
  they also sit on for minutes on 45 earlier routes where the VSA braked normally. Replayed over all 166 logged routes
  it flags 110-113 only.
* `opendbc/sunnypilot/car/honda/vsa_switch.py` (new, push20, 2026-11-18): `VsaSwitchMonitor`, the driver's VSA OFF
  switch told apart from a VSA fault - `carStateSP.vsaOffSwitch` from an ESP_DISABLED (0x1A4 b3.4) rising edge, after the
  start-up window, with the SCM's `VSA_TOGGLE` (0x1A6 b0.4, new in `_nidec_scm_group_a_elesys.dbc`) held 0.25-1.5 s at
  it and no fault indication this drive, until ESP_DISABLED clears. brake320 holds 255 while it is set instead of
  latching (`Brake320Fallback.hold`, until ESP_DISABLED reads clear; a hold ending under a request that earns more than
  255 keeps 255 until it no longer does, `ElesysBrakeCeiling.post_hold`), and `hondacan.create_scm_buttons_no_cruise()`
  zeroes `VSA_TOGGLE` so the radar's stand-down 0x1A6 stays byte-identical. Tests: `test_vsa_switch.py` with `fixtures/vsa_switch_frames.json.gz` (routes
  06 and 191, and push19's own stand-down output). sunnypilot `docs/fork/VSA-OFF-SWITCH.md`.
* `opendbc/car/honda/fingerprints.py` (0): FW versions for fwdRadar and srs.
* `opendbc/car/honda/radar_interface.py` (0): Elesys radar parser and fault states. Since 2026-10-24 the Elesys track
  slots take their own branch, `_update_elesys_track()`: a slot is empty only at raw `LONG_DIST` 0x7FFF (the test was
  `< 255`, which dropped real returns at 255.0-255.98 m), the update fires on 0x424, the last track frame of the radar's
  cycle (it fired on 0x423, which left slot 0x424 one cycle stale when it came in the next CAN batch), a rising
  `NEW_TRACK` is always a new trackId, one held on a second frame keeps the slot's trackId only when that frame
  continues the same object (`elesys_same_object()`: 92% of held flags are another object), and `deprecated.measured`
  is `not COASTING`. The Nidec branch is upstream's. `test_elesys_radar.py` pins each of these on logged frames.
* `opendbc/car/car_helpers.py` (0): the `skip_fw_query` argument on `fingerprint()` and `get_car()`.
* `opendbc/car/tests/routes.py` (0): test route `00000019--dd0700eac9`.
* `opendbc/car/torque_data/override.toml` (0): the car's own torqued prior, `"HONDA_ACCORD_9G_AU" = [1.25, 1.25, 0.18]`
  (2026-10; 1.1 until 2026-10-03). Torque 1.0 = 2560 on `0x0E4` = 160 serial counts at board authority 160; **any
  change of the board's authority or full scale must change this prior too**, because the prior is torqued's cache key.
  The learnable window is 0.875-1.625: the highway routes' 1.2-1.5 (fc/fd/103) sit inside it, the commute's 1.63-1.66
  (10f) at its ceiling, and town drives (raw 0.67-0.9) are clipped at the floor by design.
* `opendbc/car/torque_data/substitute.toml` (0): a `FORK` comment where `HONDA_ACCORD_9G_AU = HONDA_ACCORD` used to be.
  The substitute pinned torqued at its 1.18 floor; `test_elesys.py` fails if a merge brings it back. sunnypilot's NNLC
  model lookup (`nnlc/helpers.py`) also reads this file as a fallback. Without the line it still picks
  `HONDA_ACCORD.json` (fuzzy, by name similarity), the same model as before; NNLC is off on this car anyway.
* `opendbc/sunnypilot/car/car_list.json` (0): `"Honda Accord 2013-15"`. Regenerate it with
  `python opendbc/sunnypilot/car/platform_list.py`.
* `opendbc/sunnypilot/car/honda/dynamic_tuning.py` (0): `HondaDynamicTuner`. Its params are `HondaDynamicTuningEnabled`,
  `HondaDynBrakeGain` and the per-drive-mode totals `HondaDynModeSecD`/`ECON`/`S`. The pedal-gain and aero learners
  (`HondaDynPedalGain0`–`5`, `HondaDynWindFactor`) were retired in 2026-10: `wind_scale()` is 1.0, `update_wind()` a
  no-op, and `observe_pedal()` only counts per-mode data for the `hondadyn` line. `filtered_pitch()` (2026-10) hands
  the filtered pitch to the soft final stop. `_is_applicable()` limits it to
  `openpilotLongitudinalControl and carFingerprint not in HONDA_BOSCH`.
* `opendbc/sunnypilot/car/honda/elesys_stop.py` (new, 2026-10): the soft final stop. `soft_stop_ceiling()` holds the
  brake at `max(125 + ~17/deg downhill, the command at entry)` while the car still rolls in the stopping state, and
  rises at 250 counts/s 0.55 s after the wheels read zero (or on the wheels turning again, weak deceleration after
  0.3 s at the ceiling, or 1.9 s after entry, absolute), so the hold is today's 189. No ceiling when stopping is
  entered above 1.2 m/s (`vEgo`; measured entries reach 1.08). It only lowers the command. `ElesysSoftStop`
  wraps it for `CarController`: reads `CC`/`CS` and `HondaDynamicTuner.filtered_pitch()`, logs one `hondastop` line per
  stop, never raises. Design and numbers: sunnypilot `CAR-HONDA-ACCORD-9G-AU.md` 7.8.
* `opendbc/sunnypilot/car/honda/elesys_gas.py` (new, 2026-10): this car's gas law. v1 is the previous law
  (`ELESYS_GAS_BP`/`ELESYS_GAS_V`, `elesys_gas_multiplier()`); v2 (`ELESYS_FF_*`, `elesys_pedal_v2()`) uses the measured
  pedal response, keeps v1 below 3 m/s and v1's offset below ~16.9 m/s; `HondaElesysGasLawV2` (read once, default on)
  picks one. Drive-mode slots, `MODE_K` (all 1.0) and the slot crossfade (`ElesysGasLaw`).
* Brake law v2 (`elesys_brake.py`, `test_elesys_brake.py`, batch 3, 2026-10-05, behind `HondaElesysBrakeLawV2`) was
  removed on 2026-10-09: it failed acceptance and never ran in the car. Its three `carcontroller.py` call sites,
  `elesys_gas.elesys_pedal_v2_window()` and the tuner's gain hold went with it; CarParamsSP flag 32 is reserved, never
  set, and ignored. git keeps it (`8f844a79`, `41993458`); sunnypilot `CAR-HONDA-ACCORD-9G-AU.md` 7.10.
* `opendbc/sunnypilot/car/honda/gas_interceptor.py` (0): imports `HONDA_ELESYS` and `elesys_gas` (re-exporting the v1
  names); on `HONDA_ELESYS` builds `ElesysGasLaw` and calls it instead of upstream's line; the `tuner` hook
  `observe_pedal`. Every other car runs upstream's line unchanged.
* `opendbc/safety/modes/honda.h` (0): `ELESYS_SCM_STANDDOWN` TX lists (which deliberately leave out `0x33D`
  `LKAS_HUD`), AEB bit 43, the `pcm_gas` 198 exception, blocking `0x1A6` from bus 0 to bus 2, and
  `honda_bosch_init()` resetting `honda_elesys_scm_standdown = false`.
* `opendbc/safety/tests/test_honda.py` (0): `TestHondaElesysScmStanddownSafety`,
  `TestHondaElesysStanddownGasInterceptorSafety`.
* `opendbc/safety/tests/common.py` (0): scanned-range exceptions for these tests (`0x30C`, `0x1A6`).
* **Stock ACC mode** (2026-10-04, `FORK(HONDA_ACCORD_9G_AU)`; sunnypilot `CAR-HONDA-ACCORD-9G-AU.md` section 15): the
  sunnypilot param `HondaElesysStockAcc` hands the car's own ACC the gas and brake while openpilot steers.
  * `opendbc/sunnypilot/car/interfaces.py` (upstream file): `_initialize_honda()`, called last in `setup_interfaces()`,
    the mode's one writer - openpilot long off, `pcmCruise`, no interceptor (`CP_SP` and SP param bit 2),
    `autoResumeSng` False, safety param `(p & ~32) | 64` = 68, `HondaFlagsSP.ELESYS_STOCK_ACC`, and the carlog line.
    A no-op with the param off;
  * `values.py` `HondaSafetyFlags.ELESYS_STOCK_ACC = 64`; `opendbc/sunnypilot/car/honda/values_ext.py` (upstream file)
    `HondaFlagsSP.ELESYS_STOCK_ACC = 8`;
  * `carcontroller.py`: with the flag, neither longitudinal branch (no `0x1FA`/`0x200`/`0x30C`, no cancel/resume
    `0x1A6`, no `0xE5`) and no stand-down: only `0x0E4` and `0x500` go out. `carstate.py`: `accFaulted` from
    `BRAKE_ERROR` also with the flag;
  * `honda.h`: param 64 forces the interceptor off, has its own TX list (`0xE4`, `0x194` relay-checked, `0x500`),
    and its fwd hook blocks nothing. Since nothing on the car's side sends `0xE4`/`0x194`, the radar's own `0x1FA`
    and `0x30C` on bus 0 are relay-checked too (`HONDA_N_ELESYS_STOCK_ACC_RELAY_CHECK`: `disable_static_blocking`,
    and `honda_tx_hook` refuses them in this mode), so a harness relay that did not open is a relay malfunction
    instead of every frame forwarded back onto the same wire. 32 and 64 together transmit nothing, keep that relay
    check and forward everything;
  * `safety/tests/libsafety/safety.c` / `libsafety_py.py`: the getter `get_honda_elesys_stock_acc()`;
    `test_honda.py`: `TestHondaElesysStockAccSafety`, `TestHondaElesysStockAccStanddownConflictSafety`;
    `car/honda/tests/test_elesys_stock_acc.py` (new): the hook, toggle-off identity, the sends, `accFaulted`.
* **Batch 2** (2026-10-04, merged beside stock ACC mode on 2026-10-05; sunnypilot `CAR-HONDA-ACCORD-9G-AU.md` 6.4,
  8.5, 9.2 and 9.3):
  * `opendbc/safety/sunnypilot/mads.h` (upstream file, `FORK(UPSTREAM-FIX)`, every MADS car): a lateral grant zeroes
    `heartbeat_engaged_mads_mismatches`, as `safety.h` does for `heartbeat_engaged_mismatches`.
    `safety/tests/mads_common.py` (upstream file): the regrant and heartbeat-traffic tests, run by every MADS safety
    class; `test_honda.py`: route 114's `0x1A6` frames (`HondaElesysRoute114Regrant`, run under both the stand-down,
    param 36, 164 since brake320 (bit 128: panda's max_brake 320, 2026-10-24), and stock ACC mode, param 68);
  * `carstate.py`: `STEER_STATUS` 1 at a standstill in P is not a steering fault on `HONDA_ELESYS`
    (`TestElesysKeyOffSteerStatus` in `test_elesys.py`);
  * `elesys_gas.py`: the v2 launch cap below 6 m/s (`TestLaunchCap` in `test_elesys_gas.py`);
  * `shadow_learn.py` (new) and `test_shadow_learn.py` (new): the brake response table and the launch multiplier,
    logged as `hondashadow` lines and applied to nothing. `dynamic_tuning.py` builds them (`_build_shadow()`) and feeds
    them from `update_wind()`; `carstate_ext.py` records `pcm_pedal_gas` (`0x17C`) for the launch learner.
  * With stock ACC mode on, none of the longitudinal parts run: `_is_applicable()` needs openpilot long, so the tuner
    is off and builds no shadow learners (which also need the interceptor), and no `0x200` means no launch cap
    (`TestStockAccBesideBatch2` in `test_elesys_stock_acc.py`, with the tuner's toggle on). The `mads.h` and
    `STEER_STATUS` changes apply in both modes.
* DBC: `honda_accord_au_2015_can.dbc` (since 2026-10-03 also `VSA_1AA` 0x1AA and `VSA_3D9` 0x3D9, provisional VSA-fault
  frames that carstate does not read; their Honda checksum and counter were checked on 7.6 and 0.76 million logged
  frames), `_honda_elesys_base.dbc`, `_lkas_hud_4byte.dbc`,
  `_nidec_scm_group_a_elesys.dbc`, `_gearbox_legacy.dbc`, `honda_accord_2015au_radar.dbc` (all 0).
  `honda_accord_2015au_radar.dbc` (hand-written): since 2026-10-09 `REL_SPEED` on the 13 track messages is 1/64 m/s.
  It was 1/128, which halved every radar `vRel`: on the logged bus 1, d(`LONG_DIST`)/dt was 2.01-2.03 x the old
  decode (sunnypilot `CAR-HONDA-ACCORD-9G-AU.md` 4.8). Since 2026-10-24 byte 2 bit 6 (`FLAG_B22`) is `COASTING` (the
  radar extrapolated the track that cycle), and `LONG_DIST` (raw 0x7FFF = empty slot), `NEW_TRACK` and `COASTING` carry
  comments on all 13 track messages.
  `_honda_elesys_base.dbc` is a *modified* copy of `_honda_common.dbc`. The intended differences are: 7-byte
  `CAMERA_MESSAGES` (`0x35E`) and `STALK_STATUS` (`0x374`, no `WIPER_SWITCH`, `COUNTER`/`CHECKSUM` at 53/51), no
  `STEER_MOTOR_TORQUE.UNKNOWN_TORQUE_STATE_BIT`, `CM_ BO_` for 304/316, a header comment, and (2026-10-03) the
  provisional `VSA_FAULT_*` signals on `VSA_STATUS` and `VEHICLE_DYNAMICS` with their comments. Anything else in
  `diff _honda_common.dbc _honda_elesys_base.dbc` is drift from upstream; there was none at `f95f996f`.
* **Shared** DBC fragments that other Nidec cars also use: `_nidec_common.dbc` (read-only `CMBS_BRAKE`,
  `CMBS_DISABLED`, `AEB_REQ_3`) and `_nidec_scm_group_a.dbc` (read-only `CMBS_BUTTON`), both 0.
* Tests: `opendbc/car/honda/tests/test_elesys.py` (since 2026-10 also the torque prior, offset seed, reported torque,
  2560 scale and steering delay), `opendbc/sunnypilot/car/honda/test_dynamic_tuning.py`,
  `test_dynamic_tuning_integration.py` (C: sections 1-6, 9, 16-19 and 17b), `test_elesys_gas.py`, `test_elesys_stop.py`,
  `test_vsa_fault.py` (2026-10-03; real frames of routes 110-113, 10f and comma route 69 from
  `fixtures/vsa_fault_frames.json.gz`, through the real `CarInterface`), `car/honda/tests/test_elesys_radar.py`
  (2026-10-09; the radar's `REL_SPEED` scale on logged frames of route 113, through the real `RadarInterface`; since
  2026-10-24 also the track slots on logged frames of routes 113, 141 and dd: the empty slot, a return at 255.3 m, the
  update on a late 0x424, a held `NEW_TRACK` on the same object and on three different ones, and `COASTING`).

### D. Brake-lamp relay board (BLR-v1), 2026-10-14

A second aftermarket board, which lights the brake lamps from openpilot's own `0x1FA BRAKE_LIGHTS` bit (the car
ignores it) and reports itself on bus 0 at `0x620`-`0x62F`. Diagnostics only: **nothing it sends may feed
`brakePressed`, `brakeLights`, a controls decision or panda safety** (the board repo's `blr/docs/DESIGN.md` E.7), and
`test_blr.py` checks it on the running code and in the source. Markers `FORK(BRAKE-LAMP-RELAY)`.

* `opendbc/dbc/generator/honda/_sunnypilot_blr.dbc` (new): `BLR_STATUS` `0x620`, `BLR_ANALOG` `0x621`, `BLR_HEALTH`
  `0x622`, `BLR_COUNTERS` `0x623`, `BLR_COUNTERS2` `0x624`, `BLR_VERSION` `0x627`, `BLR_BUILD` `0x62F` - cut verbatim
  from the firmware's `blr/dbc/blr.dbc` (board repo `S:/Software/EPS-LKAS`, branch `blr-v1`, read at `31c138f`); the
  boot channel `0x628`-`0x62A` is not copied. All Intel (`@1+`); no `COUNTER`/`CHECKSUM` names. Imported by
  `honda_accord_au_2015_can.dbc` after `_sunnypilot_linbus_gw.dbc`. **Change the firmware's file first, then copy.**
* **`opendbc/car/honda/carstate.py`** (0): registers the seven liveness-exempt (`float("nan")`), `HONDA_ELESYS` only.
* `opendbc/sunnypilot/car/honda/carstate_ext.py` (0): `_update_blr(ret_sp, cp)` - never handed `ret`. `0x620` and
  `0x621` are valid while less than 1 s old (`BLR_*_STALE_FRAMES = 100`, frame-counted); `0x627`/`0x62F` latch on
  first sight like `_update_linbus_firmware()`. Never raises: a failure leaves the defaults, logged once.
  `BLR_FAULT_SIGNALS` (0x620 bits 16-23 in order) and `BLR_LATCH_REASONS` are imported by sunnypilot's `blr_board.py`.
* `opendbc/car/structs.py` (0): `CarStateSP.brakeLampRelay` / `BrakeLampRelay`, 23 fields; the names and order must
  match sunnypilot's `custom.capnp` `brakeLampRelay @6` (pinned by sunnypilot `test_blr_board.py`).
* Tests: `opendbc/sunnypilot/car/honda/test_blr.py` with `fixtures/blr_golden_frames.json`, a byte-for-byte copy of
  the firmware's `blr/tools/golden_frames.json` (the bytes the shipping `blr_pack()` produces). With the firmware tree
  reachable (`BLR_FIRMWARE_DIR`, or the S: drive from WSL) `test_the_copies_are_the_firmwares_files` compares both
  copies with the firmware's own files: `_sunnypilot_blr.dbc` line for line for the seven frames, the vector byte for
  byte. Elsewhere it skips.

### E. The 0x17C BRAKE_SWITCH mirror, 2026-10-29

openpilot brakes through `0x1FA` and the lamp board of section D lights the brake lamps off it, but the pedal never
moved, so the car's own `0x17C` still says `BRAKE_SWITCH = 0` and the Elesys radar sees lit lamps with no brake switch.
openpilot re-sends `0x17C` to the radar on bus 2, every signal copied, `BRAKE_SWITCH` forced on while the board reports
lit lamps. Every frame, with the car's own copy blocked to bus 2, since the radar checks the `COUNTER`. On for this
variant with no toggle, like the stand-down and brake320: the car's safety param goes from 164 to **420**. The why is
in `brake_switch_mirror.py`; markers `FORK(BRAKE-SWITCH-MIRROR)`.

* `opendbc/sunnypilot/car/honda/brake_switch_mirror.py` (new): `brake_switch_mirror_on(CP)`, `honda_nidec_init()`'s
  rule read off `CarParams` as `panda_max_brake()` is; `brake_lamps_lit(CS)`, the gate. **The one deliberate exception
  to the lamp board's DESIGN E.7** (owner decision 2026-10-29): fail-safe, and it decides this one bit only.
  `test_blr.py`'s source guard lists it.
* `opendbc/car/honda/hondacan.py`, **`carcontroller.py`**, `carstate.py` (0): `create_brake_switch_on()`, its send
  beside the `0x1A6` stand-down, and `CS.powertrain_data` - `None` until a real `0x17C` is decoded, so an all-zero
  copy (engine-off) never goes out. `BRAKE_PRESSED` is a commented-out line in case `BRAKE_SWITCH` alone is not enough.
* **`opendbc/car/honda/interface.py`**, `values.py` (0): `HondaSafetyFlags.ELESYS_BRAKE_SWITCH_MIRROR = 256`, set beside
  the stand-down and brake320. `opendbc/sunnypilot/car/interfaces.py` (0): stock ACC mode clears it (param 68).
* **`opendbc/safety/modes/honda.h`** (0): `HONDA_PARAM_ELESYS_BRAKE_SWITCH_MIRROR`, on only with the stand-down;
  `0x17C` on bus 2 in two new TX lists, and the car's `0x17C` blocked in `honda_nidec_fwd_hook`. The four stand-down
  lists share `HONDA_N_ELESYS_STANDDOWN_COMMON_TX_MSGS`.
* Tests: `test_brake_switch_mirror.py` (new) and `TestHondaElesysBrakeSwitchMirror*` in `safety/tests/test_honda.py`;
  `common.py` lets the two mirror classes share `0x17C` as the stand-down classes share `0x500`.
  `test_elesys_brake320.py` and `test_elesys_stock_acc.py` move from 164 to 420, and the CarController doubles gain
  `powertrain_data`.

## Merging upstream: the short version

Merge opendbc **before** sunnypilot, push `sp-master`, and only then move sunnypilot's submodule pointer.

**What the 2026-09 merge did.** Merging `f95f996f` into `c61cfd9b` conflicted in five files: `values.py`,
`hondacan.py`, `carstate.py`, `interface.py` and `carcontroller.py`, resolved in that order. The causes were upstream's,
and the fork's code now has this shape:

* **`HONDA_*` sets.** Upstream removed `HONDA_NIDEC_ALT_PCM_ACCEL`, `HONDA_NIDEC_ALT_SCM_MESSAGES` and
  `HONDA_BOSCH_TJA_CONTROL`, and made the remaining `HONDA_BOSCH*` sets `frozenset(c for c in CAR if c.config.flags & ...)`
  after `DBC = CAR.create_dbc_map()`. `HONDA_ELESYS` is re-created there in the same style. `radar_interface.py`,
  `gas_interceptor.py`, `carstate_ext.py` and `test_elesys.py` import it and merge without conflict, so they fail to
  import if it is missing.
* **New signatures.** `compute_gas_brake(accel, speed, CP)` takes `CP`, and `create_brake_command(...)` no longer
  takes `car_fingerprint`. The fork's `is_metric` and `elesys` are at the end, by keyword, and `test_elesys.py` uses
  both signatures.
* **Fork lines outside the markers.** In `carcontroller.py`, `compute_gb_honda_elesys()` (fork side of hunk 2) and
  `adjust_accel = accel + hill_accel` (fork side of hunk 4; the later `pcm_accel` line reads it) were kept, and the
  context line `elif fingerprint in HONDA_ELESYS:` became `elif CP.carFingerprint in HONDA_ELESYS:`. In `hondacan.py`,
  `... if car_fingerprint in HONDA_ELESYS else 1` became `... if elesys else 1`. `ruff check` (F821) catches any that
  survive.
* **A deprecated field.** `ret.vEgoStopping = 0.8` would raise on upstream's `car.capnp`; it is deleted, and sunnypilot
  carries the car's stopping speed and ramp in `stopping_tune.py`.
* **Behavior.** Upstream `4455464a` sets `minEnableSpeed = -1` for gas-interceptor Hondas; `_get_params_sp()` exempts
  `HONDA_ELESYS`, so this car keeps 19 mph.
* **A test that kept passing but stopped testing.** `test_dynamic_tuning_integration.py` section [15] passed
  `driver_torque_stale` positionally, where upstream now has `left_edge_detected`. It passes it by keyword.

**What the 2026-12 merge did.** Merging upstream `c9f9841e` (the opendbc that sunnypilot `4dcf9b00f` pins) into
push20's `34841713` conflicted in 14 files: `carcontroller.py`, `carstate.py`, `values.py`, `radar_interface.py`,
`sunnypilot/car/interfaces.py`, `sunnypilot/car/honda/carstate_ext.py`, `sunnypilot/car/honda/gas_interceptor.py`,
`safety/modes/honda.h`, `safety/tests/test_honda.py`, `safety/sunnypilot/mads.h`, `safety/tests/mads_common.py`,
`safety/tests/libsafety/libsafety_py.py`, `car/tests/routes.py` and `car/torque_data/substitute.toml`. The upstream
changes the fork's code was moved onto:

* **A flag value.** Upstream `326d848a` added `HondaFlags.HAS_BSM = 1024`, the fork's `ELESYS` value, and replaced
  `CP.enableBsm` with `has_bsm(CP, CP_SP)` in `sunnypilot/car/interfaces.py`. `ELESYS` is now `8192`; `has_bsm()` is
  false on this car (upstream detects BSM on the CR-V 5G only). Routes logged before the sync carry 1024 in
  `carParams.flags`: read them with the old table. `test_elesys.py` `TestElesysFlagsSync1207` requires one bit per name
  in `HondaFlags`, `HondaFlagsSP`, `HondaSafetyFlags` and `HondaSafetyFlagsSP`.
* **Renamed mixin methods.** `MadsCarController.update_mads()`, `GasInterceptorCarController.update_gas_interceptor()`
  (the fork's `tuner` argument stays last), `CarStateExt.update_ext()` and `update_icbm()`; `CarController` also takes
  upstream's new `EpsModCarController` base (`sunnypilot/car/honda/eps_mod.py`), whose lookup is `None` on this car,
  modified-EPS flag or not.
* **No more `CarParams.lateralParams` or `mass`** (upstream `cdf27c4b`). `STEER_MAX` comes from `CarControllerParams`
  (the default 2560 here) and upstream's wire is `int(clip(-torque, -1, 1) * STEER_MAX)`. On `HONDA_ELESYS` a
  `FORK(HONDA_ACCORD_9G_AU)` branch keeps push20's `np.interp`: the two differ by one count where the torque sits a hair
  under a whole count (the brake-release ceiling's 1 - 16/20 gives -512 against -511). `TestElesysSteerMaxSync1207`
  checks `0x0E4` against push20's arithmetic frame by frame, and that the sequence tells the two apart.
* **`CC_SP` is a capnp reader.** Since sunnypilot #2146 card hands `CI.apply` the reader of `carControlSP`
  (`convert_carControlSP()` is gone): read-only, schema defaults, capnp enums. The Honda code only reads attributes.
  `TestElesysCarControlSPReader` runs `CarController` on a reader (a copy of `custom.capnp`'s `CarControlSP`, the fork's
  `lateralControl` and `speedLimitNowFlash` included) and on the dataclass, and requires identical frames.

**The second step, to openpilot 1.0** (`4cae2ae0`, seven Hyundai, Kia and Toyota commits) had no conflict and touched nothing of
Honda's. Three safety changes of the first step are worth knowing, all found by running both safeties on the same random
frames: openpilot's `0x1FA` is refused if it carries AEB bits (#3744; the fork sends 0 and must keep doing so); the pedal's
`0x201` rolling counter is no longer checked (#3964); a message rejected for a second ends lateral control too.

Next time: the same five files are where upstream's Honda work lands. Re-run the conflict-risk command first. The
complete steps, checks and on-car verification are in the sunnypilot `docs/fork/README.md`.

## Tests

Run from this directory with `PYTHONPATH=.` (in the sunnypilot venv, which has opendbc's dependencies):

```bash
python -m unittest opendbc.car.honda.tests.test_honda opendbc.car.honda.tests.test_elesys   # 152 tests (151 in test_elesys; 2026-12)
python -m unittest opendbc.car.honda.tests.test_elesys_brake320                           # 35 tests: brake320 (builds libsafety)
python -m unittest opendbc.car.honda.tests.test_elesys_pump_brake_flags                   # 7 tests: the pump rule's flag
python -m unittest opendbc.sunnypilot.car.honda.test_elesys_gas                            # 38 tests: the gas law and the launch cap
python -m unittest opendbc.sunnypilot.car.honda.test_elesys_stop                           # 38 tests: the soft final stop
python -m unittest opendbc.car.honda.tests.test_elesys_stock_acc                          # 18 tests: stock ACC mode
python -m unittest opendbc.car.honda.tests.test_elesys_radar                              # 12 tests: the radar's REL_SPEED scale and track slots
python -m unittest opendbc.sunnypilot.car.honda.test_shadow_learn                          # 31 tests: the shadow learners
python -m unittest opendbc.sunnypilot.car.honda.test_vsa_fault                             # 33 tests: the VSA's own fault
python -m unittest opendbc.sunnypilot.car.honda.test_vsa_switch                            # 24 tests: the driver's VSA OFF switch (push20)
python -m unittest opendbc.sunnypilot.car.honda.test_blr                                   # 15 tests: the brake-lamp board's telemetry
python -m unittest opendbc.safety.tests.test_honda                                          # builds libsafety; it does not build until the owner's port lands (below)
python -m unittest opendbc.car.tests.test_car_interfaces -k HONDA_ACCORD_9G_AU
python -m unittest discover -s opendbc/sunnypilot/car -t .                                  # 218 tests (2026-12-10), including the integration script
python opendbc/sunnypilot/car/honda/test_dynamic_tuning.py
python opendbc/sunnypilot/car/honda/test_dynamic_tuning_integration.py                      # §15 SKIPs without openpilot on PYTHONPATH
python -m unittest discover                                                                 # 2026-12-10: 14390 run, 13053 errors (every one the libsafety build, below), 413 skipped
./test.sh                                                                                   # uv lock check, then ruff, ty, codespell, cpplint, MISRA, unittest-parallel
```

**After the 2026-12 sync.** The owner's own brake-switch mirror lines (section E) went through the merge byte-identical
and are ported to upstream's API by the owner. What is left is `safety/modes/honda.h` lines 443, 474 and 502: the variable is
`safety_setup.honda_elesys_scm_standdown` since `c9f9841e`. Until that lands libsafety does not compile (`safety/modes/honda.h`), so
every safety test, `test_elesys.py` `TestElesysNowFlash.test_panda_allows_every_flashed_frame`, `test_elesys_brake320.py`
`TestCarSideNeverExceedsPanda`, MISRA and the coverage gate stop at the build; nothing else fails. In a throwaway copy
without those lines everything passes: `discover` 14234 run, OK (skipped=1494); the safety suite 12888 run, OK,
100 % line and branch coverage (both at `fd551e97`); MISRA, cpplint and codespell clean.

**No known failure after the 2026-09 sync.** The section [10] check that failed before it ("v3: enabled, lateral available,
not asking -> READY and LAT_READY") predated `43a98b9d`, which made `LAT_READY` follow `CC_SP.mads.enabled`. The test
now sets `mads.enabled` for that case and adds a MADS-off case that expects `LAT_READY` clear. The two cross-mode
failures of `test_tx_hook_on_wrong_safety_mode` on `0x500` between the Elesys stand-down modes are fixed by the
`common.py` exemption.

**The tuner scripts still run at import.** `test_dynamic_tuning_integration.py` runs its checks when it is imported,
but calls `sys.exit(1)` only under `__main__`, and `TestDynamicTuningIntegration.test_all_checks_pass` asserts that
nothing failed, so `unittest-parallel` discovery reports a real test instead of an import error. It still monkeypatches
`dt._open_params` at import. `test_dynamic_tuning.py` still calls `sys.exit(1)` at import on a failure; it passes today,
but a failure would show up as a module that failed to import.

`ty check` (ty 0.0.104 since the 2026-12 sync) reports findings only on the owner's own lines, in `test_honda.py`
and `test_brake_switch_mirror.py`. The tuner scripts' 4 `invalid-assignment` errors are ignored inline.
