# `safety/` — Vehicle-side safety layer

See [the safety design](../docs/safety-design.md) for the rationale. This directory contains the ArduPilot-side safety mechanisms.

| File | Step | Purpose |
|---|---|---|
| `patrol_safety.parm` | Step 1 (configuration) | Standard failsafes and geofence settings that map hazards to RTL or LAND |
| `patrol_safety.lua` | Step 2 (Lua) | Custom pre-arm authorization plus in-flight attitude, battery, and range monitoring that can request RTL |

## Enabling it in SITL

```bash
# 1) Copy the script into SITL's scripts directory (example).
cp safety/patrol_safety.lua ~/GitHub/ardupilot/scripts/

# 2) Start SITL, then load the settings from MAVProxy.
param load /absolute/path/to/safety/patrol_safety.parm
reboot
```

After startup, `PatrolSafety 0.1 loaded` in the GCS confirms that Lua is active. While disarmed, inadequate battery or an unresolved position blocks takeoff with a reason such as `PS: batt 20%<40%` or `no position (GPS/EKF)`. During AUTO or GUIDED flight, crossing an attitude, battery, or range threshold automatically switches to RTL with a message such as `PatrolSafety: out of range 60m>54m -> RTL`.

GCS messages are deliberately short, technical, and ASCII-only. MAVLink STATUSTEXT has a 50-byte limit, and multibyte text can be truncated or rendered incorrectly. Plain-English explanations for nontechnical users belong in the Web UI; vehicle-side messages remain technical.

The vehicle-side layer protects state known by the vehicle: battery, attitude, GPS, and range. Map- and regulation-based preflight checks, such as densely inhabited districts (DID) and building height, belong to the planning layer in the `src/` web backend.
