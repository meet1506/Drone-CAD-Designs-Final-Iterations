# Precision Landing — Params to Set

Compared against **`yeraateyemausam16thaugust.param`** (2026-08-16 dump — latest; supersedes `AUG_13.param`). Only params that are **missing, wrong, or need changing** get a row; ✅ = confirmed matching target on this dump.

---

## Custom firmware (custom.ardupilot.org)

Your FC may **not expose every param below** if the build omits `AC_PrecLand`, `WPNAV_*`, or MAVLink flow/rangefinder drivers. That is expected — plan for it.

**Update 2026-08-16: `PLND_*` is no longer hypothetical.** The full `PLND_*` group is now present in this dump (`PLND_ENABLED=1`, `PLND_TYPE=1`, plus 12 other `PLND_*` params at FC defaults) — this build does have `AC_PrecLand`. The table below now reflects real gaps against that live param set, not "might not exist."

| If missing | What still works | What degrades |
|------------|------------------|---------------|
| All `PLND_*` | GUIDED alignment + `LANDING_TARGET` stream from Pi | FC may ignore vision during LAND → **vertical drift** on touchdown |
| `WPNAV_*` (this build uses renamed `WP_*`, see Step 3) | Takeoff, align, land still run | Default speeds may overshoot during approach |
| MAVLink flow / rangefinder params | GPS/bar-only modes | Indoor hover/position less reliable |

**Before first flight:** In Mission Planner → Config → Full Parameter List, search `PLND`. If none appear, set `PLND_ENABLED=1` + reboot once; if still none, your build has no precision-landing params. *(No longer needed — confirmed present as of the 16-Aug dump.)*

**`drone_test_1.py`/`drone_test_2.py` behaviour:** Try to set params at mission start. Log `WARNING: … not confirmed` for each failure and **continue the test** so you can still validate camera, takeoff, and alignment.

**Report back after test:**
1. ArduCopter version / custom build name (Mission Planner banner or `AUTOPILOT_VERSION`)
2. Which params from this file **exist** in MP (Y/N per group: PLND, WPNAV, RNGFND, FLOW)
3. Mission log lines from Pi (`mission_status` / last 5 log lines)
4. Did marker show `Visible: YES`? Final horizontal offset?
5. Land result: on marker / drifted / overshot / other
6. FC mode at touchdown (`LAND`, `GUIDED`, etc.)

---

## Step 1 — Enable precision landing first

| Parameter | Set to | Current (16-Aug) | Status |
|-----------|--------|-------------------|--------|
| `PLND_ENABLED` | `1` | `1` | ✅ done |

---

## Step 2 — PLND

| Parameter | Set to | Current (16-Aug) | Status |
|-----------|--------|-------------------|--------|
| `PLND_TYPE` | `1` | `1` | ✅ done — MAVLink / companion computer |
| `PLND_STRICT` | `1` | `1` | ✅ done — retry if target lost |
| `PLND_XY_DIST_MAX` | `0` | `2` | ⚠️ still 2 m, not "always descend" — PLND will ignore vision corrections if horizontal error exceeds 2 m at the start of descent. Probably fine given `ALIGN_TOL_M`/30 cm-radius alignment gets you well inside 2 m first, but set to `0` if you want it unconditional |
| `PLND_ALT_MIN` | `0.6` | `0.6` | ✅ done — needs rangefinder |
| `PLND_ALT_MAX` | `2.5` | `7` | ⚠️ still FC default (7 m), not capped to indoor cage height |
| `PLND_CAM_POS_X` | measure | `0` | ❌ **still unmeasured** — Brio mount offset from CG not entered |
| `PLND_CAM_POS_Y` | `0` | `0` | ✅ (assuming camera is centered left/right — confirm) |
| `PLND_CAM_POS_Z` | measure | `0` | ❌ **still unmeasured** |

Other `PLND_*` present at FC defaults, not yet reviewed: `PLND_ACC_P_NSE=2.5`, `PLND_BUS=-1`, `PLND_EST_TYPE=1`, `PLND_LAG=0.02`, `PLND_LAND_OFS_X/Y=0`, `PLND_OPTIONS=0`, `PLND_RET_BEHAVE=0`, `PLND_RET_MAX=3`, `PLND_TIMEOUT=4`, `PLND_YAW_ALIGN=0`.

---

## Step 3 — Landing & approach (anti-overshoot)

**Confirmed on this build: WPNAV_* params are renamed to `WP_*` in SI units (m, m/s, m/s²), not the old cm-based names.** `drone_test_2.py`'s `set_param_first_match()` fallback chain already accounts for this.

| Parameter | Set to | Current (16-Aug) | Status |
|-----------|--------|-------------------|--------|
| `LAND_SPD_MS` | `0.4` | `0.5` | ⚠️ unchanged — still faster than recommended |
| `WP_YAW_BEHAVIOR` | `0` | `0` | ✅ done (was `2` in the old dump — now locked, matches script expectations) |
| `WP_SPD` (was `WPNAV_SPEED`) | `0.25` | `0.5` | ⚠️ unchanged — 2x recommended approach speed |
| `WP_ACC` (was `WPNAV_ACCEL`) | `0.35` | `0.5` | ⚠️ unchanged |
| `WP_ACC_Z` (was `WPNAV_ACCEL_Z`) | `0.30` | `0.5` | ⚠️ unchanged |

---

## Step 4 — Rangefinder (required for PLND altitude logic)

MTF-01P laser ToF via MAVLink on the same UART as optical flow. See `docs/HARDWARE-CONFIG.MD`.

| Parameter | Set to | Current (16-Aug) | Status |
|-----------|--------|-------------------|--------|
| `RNGFND1_TYPE` | `10` | `10` | ✅ MAVLink rangefinder (MTF-01P) |
| `RNGFND1_ORIENT` | `25` | `25` | ✅ Downward |
| `RNGFND1_MAX` | `8.0` outdoor / `12.0` indoor | `7` | ⚠️ unchanged from old dump |
| `RNGFND1_MIN` | `0.02` | `0.09` | ⚠️ improved from `0.2` but still not the 2 cm dead zone spec |
| `SURFTRAK_MODE` | `1` | `1` | ✅ |

---

## Step 5 — Optical flow + sensor UART (MicoAir MTF-01P)

| Parameter | Set to | Current (16-Aug) | Status |
|-----------|--------|-------------------|--------|
| `SERIAL3_BAUD` | `115` | `115` | ✅ 115200 |
| `SERIAL3_PROTOCOL` | `1` | `1` | ✅ MAVLink1 |
| `SERIAL3_OPTIONS` | `1024` | `0` | ❌ **still not set** — required on ArduPilot 4.5+ (don't forward MAVLink) |
| `FLOW_TYPE` | `5` | `5` | ✅ MAVLink optical flow |
| `FLOW_ORIENT_YAW` | `0` | `0` | ✅ confirmed arrow-forward |
| `FLOW_FXSCALER` | tune | `0` | ❌ still untuned |
| `FLOW_FYSCALER` | tune | `0` | ❌ still untuned |

**MicoAssistant (sensor side):** protocol `Mavlink_APM` or `AUTO`; **`MAV_ID = 200`** (not 1) for ArduPilot 4.5+ — not visible in this FC-side dump, confirm on sensor separately.

---

## Step 6 — EKF sources (GPS + flow + rangefinder)

⚠️ **Regressed vs `docs/HARDWARE-CONFIG.MD`, needs a decision, not just a param bump:**

| Parameter | Set to | Current (16-Aug) | Status |
|-----------|--------|-------------------|--------|
| `GPS1_TYPE` | `1` | `0` | ❌ GPS disabled again — hardware doc says this was already flipped to `1` (AUTO) |
| `EK3_SRC1_POSXY` | `3` | `0` | ❌ **no absolute XY position source at all** — EKF is running on pure optical-flow-integrated dead reckoning from the script's spoofed origin. Position will drift unboundedly the longer it's airborne; this is a bigger deal for precision landing than any of the above rows since `align_over_marker()`'s single-shot move target is computed in this same drifting local frame |

This may be intentional for indoor-only bench testing (no sky view = no GPS fix anyway), but it contradicts what `docs/HARDWARE-CONFIG.MD` currently states as the live config. Flag for the user to confirm before assuming `HARDWARE-CONFIG.MD`'s EKF section is still accurate.

| Parameter | Current (16-Aug) | Status |
|-----------|-------------------|--------|
| `EK3_SRC1_POSZ` | `2` | ✅ rangefinder |
| `EK3_SRC1_VELXY` | `5` | ✅ optical flow |
| `EK3_SRC1_YAW` | `1` | ⚠️ set to compass, but `COMPASS_ENABLE=0` in this same dump — yaw source may have nothing to fuse. Worth checking in Mission Planner whether EKF yaw is actually healthy, not just assuming from this param |

---

## Already OK (no change)

| Parameter | Current (16-Aug) |
|-----------|-------------------|
| `SERIAL0_PROTOCOL` | `2` (MAVLink2 to Pi) |
| `SERIAL0_BAUD` | `115` (= 921600) |
| `LAND_REPOSITION` | `1` |

---

## Optional (jury / testing)

| Parameter | Set to | Current (16-Aug) | Notes |
|-----------|--------|-------------------|-------|
| `RC7_OPTION` | land switch | `0` | Still unset — pick from Mission Planner dropdown before saving |
| `RC8_OPTION` | takeoff switch | `0` | Same |
| `PILOT_TKO_ALT_M` (renamed from `PILOT_TKOFF_ALT`, now **meters** not cm) | e.g. `1.0` | `0` | Unset; note the unit change if reusing the old cm-based target value |
| `FLTMODE4` | `5` (Loiter) | `22` (FlowHold) | Switch once optical flow confirmed working |
| `FLTMODE6` | — | `4` (**GUIDED**) | ⚠️ `docs/HARDWARE-CONFIG.MD` documents this switch position as `9` (Land). It is currently mapped to GUIDED instead — the RC "land switch" zone will NOT trigger LAND mode as the hardware doc implies. Verify intentionally before relying on it as an emergency land switch |

---

## Summary of what actually changed since the last dump

- **New:** Full `PLND_*` group now present and `PLND_ENABLED=1`/`PLND_TYPE=1` — precision landing is live on this firmware, not just planned.
- **New:** `WP_YAW_BEHAVIOR` now `0` (was `2`) — yaw lock confirmed active.
- **Regression:** `GPS1_TYPE` back to `0` and `EK3_SRC1_POSXY` back to `0` — no absolute XY position source; contradicts `docs/HARDWARE-CONFIG.MD`.
- **New finding:** `COMPASS_ENABLE=0` while `EK3_SRC1_YAW=1` (compass) is still configured as the yaw source.
- **New finding:** `FLTMODE6=4` (GUIDED), not `9` (Land) as documented in the hardware doc.
- **Still outstanding, unchanged:** `SERIAL3_OPTIONS`, `RNGFND1_MAX`, `FLOW_FXSCALER`/`FLOW_FYSCALER`, `WP_SPD`/`WP_ACC`/`WP_ACC_Z`, `LAND_SPD_MS`, `PLND_CAM_POS_X`/`Z` (camera offsets never measured), `RC7_OPTION`/`RC8_OPTION`.
