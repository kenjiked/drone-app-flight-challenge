--[[
Patrol safety script (patrol_safety.lua) — Safety layer, Step 2 (Lua)

Responsibilities:
  L1 Pre-arm: block arming through aux-auth when battery or position is inadequate.
  L2 In flight: monitor attitude, battery, and patrol range; switch to RTL when unsafe.

See docs/safety-design.md for the rationale. This custom, user-friendly monitor
partly overlaps ArduPilot's standard fence, battery, GCS, and EKF failsafes
(configured in Step 1). Its main distinct value is supplemental early detection
of abnormal attitude followed by an RTL request.

Usage (SITL):
  1) Set vehicle parameter SCR_ENABLE = 1.
  2) Put this file in SITL's scripts/ directory.
  3) Reboot. The script is active when "PatrolSafety x.y loaded" appears in the GCS.
  Range monitoring reads FENCE_RADIUS, so load safety/patrol_safety.parm first.

All bindings used here were verified in libraries/AP_Scripting/docs/docs.lua.
--]]

local SCRIPT_NAME    = "PatrolSafety"
local SCRIPT_VERSION = "0.1"

-- GCS message severity
local MAV_SEVERITY = { EMERGENCY=0, ALERT=1, CRITICAL=2, ERROR=3, WARNING=4, NOTICE=5, INFO=6, DEBUG=7 }

-- ArduCopter flight-mode numbers (ArduCopter/mode.h)
local MODE_AUTO, MODE_GUIDED, MODE_RTL, MODE_LAND = 3, 4, 6, 9

-- ===== Tuning values (constants in v0.1; may become script parameters later) =====
local ARM_MIN_BATT_PCT = 40     -- Block takeoff below this level (%)
local FLY_LOW_BATT_PCT = 30     -- Request RTL below this level in flight (%)
local ATT_LIMIT_DEG    = 45     -- Request RTL above this roll/pitch angle (degrees)
local DIST_FRAC        = 0.9    -- RTL beyond this fraction of FENCE_RADIUS, before the standard fence
local LOOP_MS          = 1000   -- Monitoring interval (ms)
local STARTUP_MS       = 15000  -- Wait for AP initialization after startup to avoid spam
local ARM_BATT_UNKNOWN_FAIL = true   -- Future parameter: reject unknown pre-arm battery level
local FLY_BATT_UNKNOWN_WARN = true   -- Future parameter: warn once in flight; do not RTL

-- Allocate these only once at runtime.
local auth_id = arming:get_aux_auth_id()
local FENCE_RADIUS = Parameter("FENCE_RADIUS")  -- Always present on Copter
local intervened = false        -- Avoid sending RTL every second after intervening
local batt_unknown_warned = false

-- ---- Switch to RTL when unsafe ----
-- Keep GCS text short and ASCII-only.
-- Reason 1: MAVLink STATUSTEXT is limited to 50 bytes; multibyte text can be cut.
-- Reason 2: some GCS applications and tools cannot display non-ASCII reliably.
-- Plain-English guidance belongs in the Web UI; these are technical vehicle messages.
local function trigger_rtl(reason)
  gcs:send_text(MAV_SEVERITY.WARNING,
    string.format("%s: %s -> RTL", SCRIPT_NAME, reason))
  if vehicle:set_mode(MODE_RTL) then
    intervened = true
  else
    gcs:send_text(MAV_SEVERITY.ERROR, SCRIPT_NAME .. ": RTL switch FAILED")
  end
end

-- ---- L1: pre-arm check (reported every cycle while disarmed) ----
local function pre_arm_report()
  local ok = true
  local reasons = {}

  -- Battery level (evaluate when available; otherwise defer to standard checks)
  local pct = battery:capacity_remaining_pct(0)
  if not pct and ARM_BATT_UNKNOWN_FAIL then
    ok = false
    reasons[#reasons+1] = "batt unknown"
  elseif pct and pct < ARM_MIN_BATT_PCT then
    ok = false
    reasons[#reasons+1] = string.format("batt %d%%<%d%%", pct, ARM_MIN_BATT_PCT)
  end

  -- Confirm position estimate to prevent accidental flight around Null Island (0,0)
  local loc = ahrs:get_location()
  if not loc then
    ok = false
    reasons[#reasons+1] = "no position (GPS/EKF)"
  end

  if ok then
    arming:set_aux_auth_passed(auth_id)
  else
    -- ArduPilot prepends "Arm: "; keep the PS-tagged ASCII text within 50 bytes.
    arming:set_aux_auth_failed(auth_id, "PS: " .. table.concat(reasons, " / "))
  end
end

-- ---- L2: in-flight monitoring ----
local function in_flight_monitor()
  -- Intervene only during this application's automated patrol (AUTO/GUIDED).
  -- Do not interfere after a pilot or standard failsafe has selected RTL/LAND.
  local mode = vehicle:get_mode()
  if mode ~= MODE_AUTO and mode ~= MODE_GUIDED then return end
  if intervened then return end

  -- Attitude disturbance (roll/pitch)
  local roll  = math.abs(math.deg(ahrs:get_roll_rad()))
  local pitch = math.abs(math.deg(ahrs:get_pitch_rad()))
  if roll > ATT_LIMIT_DEG or pitch > ATT_LIMIT_DEG then
    trigger_rtl(string.format("attitude %.0f/%.0f deg", roll, pitch))
    return
  end

  -- Battery: return earlier than the standard voltage failsafe.
  local pct = battery:capacity_remaining_pct(0)
  if not pct and FLY_BATT_UNKNOWN_WARN and not batt_unknown_warned then
    gcs:send_text(MAV_SEVERITY.WARNING, "PatrolSafety: batt unknown")
    batt_unknown_warned = true
  elseif pct and pct < FLY_LOW_BATT_PCT then
    trigger_rtl(string.format("battery low %d%%", pct))
    return
  end

  -- Range: return before the standard fence at FENCE_RADIUS * DIST_FRAC from home.
  local fr = FENCE_RADIUS:get()
  if fr and fr > 0 then
    local home = ahrs:get_home()
    local loc  = ahrs:get_location()
    if home and loc then
      local d = home:get_distance(loc)   -- Horizontal distance (m)
      if d > fr * DIST_FRAC then
        trigger_rtl(string.format("out of range %.0fm>%.0fm", d, fr * DIST_FRAC))
        return
      end
    end
  end
end

-- ---- Main loop ----
local function update()
  if not arming:is_armed() then
    intervened = false          -- Reset after landing/disarm for the next flight
    batt_unknown_warned = false
    pre_arm_report()
  else
    in_flight_monitor()
  end
  return update, LOOP_MS
end

-- ---- Startup ----
if not auth_id then
  gcs:send_text(MAV_SEVERITY.ERROR, SCRIPT_NAME .. ": no aux_auth id (ARMING_CHECK)")
  return
end
gcs:send_text(MAV_SEVERITY.INFO, string.format("%s %s loaded", SCRIPT_NAME, SCRIPT_VERSION))
return update, STARTUP_MS
