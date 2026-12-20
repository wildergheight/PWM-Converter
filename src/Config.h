#pragma once

#include <Arduino.h>

// --- Flash flight recorder ---
#define FLASH_LOG true
constexpr unsigned long LOG_PERIOD_MS            = 100;    // one row per 100 ms in AUTO
constexpr size_t        LOG_RAM_RECORDS          = 3000;   // 22 B each (~66 KB); shrinks itself if heap is short
constexpr size_t        LOG_FLUSH_CHUNK_RECORDS  = 93;     // ~2 KB per idle tick
constexpr size_t        LOG_MIN_FREE_BYTES       = 65536;  // keep this much flash free

// --- Tuning Mode ---
#define TUNING_MODE false

// --- UWB Reliability Eval ---
// Logs every incoming UWB packet the instant it arrives over ESP-NOW (NOT
// gated to the 20ms control loop), so packet rate, dropout gaps, and per-
// reading noise can be measured independent of drive state. Doesn't require
// STATE_VELOCITY_AUTO -- just power the cart and wear the tag.
#define UWB_EVAL_LOG false

// --- Raw UWB CSV Log ---
// Emits one CSV row per control cycle with the raw, unfiltered UWB input
// -- for feeding replay_harness.py. Independent of AUTO_DRY_RUN so you can
// run both at once (dry run for eyeballing live, CSV for later replay).

#define RAW_UWB_CSV_LOG false

// Config.h — new flag alongside RAW_UWB_CSV_LOG
#define FULL_STATE_CSV_LOG false

// --- Auto Dry Run ---
#define AUTO_DRY_RUN false

// --- ODrive Serial ---
#define ODRIVE_SERIAL Serial2
constexpr int  ODRIVE_RX_PIN    = 16;
constexpr int  ODRIVE_TX_PIN    = 17;
constexpr long ODRIVE_BAUD_RATE = 115200;

// --- USB Serial ---
#define AUTO_SERIAL Serial
constexpr long AUTO_BAUD_RATE = 115200;

// --- Status LEDs ---
constexpr int RIGHT_LED = 18;
constexpr int LEFT_LED  = 19;
constexpr int BATT_LED  = 21;

// --- ODrive Polling ---
constexpr unsigned long QUERY_INTERVAL_MS = 100;

// --- Torque Control ---
constexpr float MAX_TORQUE           = 30.0f;
constexpr float STEERING_SENSITIVITY = 0.5f;
constexpr float THROTTLE_EXPO        = 2.3f;
constexpr float TORQUE_RAMP_RATE     = 2.0f;

// --- Velocity Control ---
constexpr float MAX_VELOCITY_RPS = 3.0f;
constexpr float VEL_ACCEL_LIMIT  = 3.0f;  // was 1.5 -- 2s to reach max was too slow to catch a quick walk
constexpr float VEL_DECEL_LIMIT  = 10.0f;

// --- Bearing / Steering ---
// Hysteresis-gated turn state, not a continuous PID -- the UWB bearing is
// noisy/dropout-prone and the drivetrain has enough static friction that
// small continuous differential commands are unreliable (do nothing, then
// lurch). See ControlLogic.cpp's STATE_VELOCITY_AUTO for how these combine.

// Light smoothing on raw bearing before comparing against zones -- just
// enough to average out sensor jitter. No derivative term.
constexpr float BEARING_LPF_ALPHA = 0.3f;

// Enter/exit thresholds for "turn toward the tag" (hysteresis: exit < enter,
// so noise near the boundary doesn't flicker the turn state).
constexpr float BEARING_DEADBAND_RAD      = 0.30f;  // ~17 deg, enter a turn
constexpr float BEARING_DEADBAND_EXIT_RAD = 0.15f;  // ~9 deg, exit to straight

// Enter/exit thresholds for "wide angle" -- cap forward speed while the tag
// is far off to one side (or bearing is invalid) instead of closing
// distance while barely turning and losing the tag entirely.
constexpr float BEARING_WIDE_ANGLE_RAD      = 0.8f;  // ~46 deg
constexpr float BEARING_WIDE_ANGLE_EXIT_RAD = 0.6f;  // ~34 deg

// Forward-speed caps. 8" wheels: 1 rps = 0.64 m/s, so 3 rps = 1.9 m/s and normal
// walking (1.3-1.5 m/s) is about 2.0-2.3 rps. A cap below walking pace makes the
// cart fall behind and lose the tag (the old 1.5 rps cap = 0.96 m/s did exactly that).
//
// Wide angle but bearing still valid: barely a cap, stay faster than a walker.
constexpr float WIDE_ANGLE_MAX_VEL = 0.85f * MAX_VELOCITY_RPS;   // 2.55 rps = 1.6 m/s
// Bearing invalid (steering blind): moderate cap. BEARING_LOST_STOP_MS is the backstop.
constexpr float SEARCH_MAX_VEL     = 0.65f * MAX_VELOCITY_RPS;   // 1.95 rps = 1.24 m/s

// Never attempt a turn below this forward speed -- go straight until
// moving; the drivetrain can't turn reliably at a standstill.
constexpr float MIN_TURN_VEL = 0.3f;

// Inside wheel speed as a fraction of the outside wheel during a turn.
constexpr float TURN_INSIDE_RATIO = 0.72f; // 70-75% range

// Inside-wheel ratio at/after the wide-angle threshold. The ratio blends
// linearly from TURN_INSIDE_RATIO (at BEARING_DEADBAND_RAD) down to this
// value (at BEARING_WIDE_ANGLE_RAD), so bigger misses get a harder turn.
// Start conservative (0.25); work toward 0.0 (full inside-wheel stop) if
// the cart still turns too slowly on wide angles.
constexpr float TURN_INSIDE_RATIO_WIDE = 0.25f;

// Minimum outside-wheel speed (RPS) during a wide-angle turn, so the turn
// doesn't depend on the distance PID happening to output enough speed.
constexpr float WIDE_TURN_OUTSIDE_MIN = 0.8f;

// --- Turn anticipation: release a turn early when the bearing is closing fast ---
// The bearing rate is a least-squares slope over the last few UWB packets. When
// |bearing| is closing on zero faster than BEARING_LEAD_DEADZONE, the exit test
// ("bearing < BEARING_DEADBAND_EXIT_RAD") gets credit for (rate - deadzone) * LEAD_S,
// capped at BEARING_LEAD_MAX_RAD. Entering a turn is NOT affected.
// Set BEARING_LEAD_S to 0 to disable and get the previous behavior exactly.
constexpr float BEARING_LEAD_S        = 0.4f;   // seconds of lead on the release test
constexpr float BEARING_LEAD_DEADZONE = 0.25f;  // rad/s: ignore closing rates below this (noise)
constexpr float BEARING_LEAD_MAX_RAD  = 0.25f;  // cap on how much lead can add

// How long bearing can stay invalid before treating the tag as lost and
// braking, rather than continuing to guess a direction indefinitely.
constexpr unsigned long BEARING_LOST_STOP_MS = 2000;

// --- Battery & LVC ---
constexpr bool  ENABLE_LOW_VOLTAGE_CUTOFF = true;
constexpr float LOW_VOLTAGE_CUTOFF        = 32.0f;
constexpr int   LVC_CONSECUTIVE_READINGS  = 10;

// --- Failsafe Timing ---
constexpr unsigned long COMMAND_INTERVAL_MS        = 20;
constexpr unsigned long ESPNOW_FAILSAFE_TIMEOUT_MS = 500;
constexpr unsigned long AUTO_FAILSAFE_TIMEOUT_MS   = 500;
constexpr unsigned long UWB_FAILSAFE_TIMEOUT_MS    = 1000;
// --- Status Broadcast (to tag, via ESP-NOW) ---
constexpr unsigned long STATUS_BROADCAST_INTERVAL_MS = 120;
constexpr unsigned long FAULT_PERSIST_MS = 120;

// --- ESP-NOW Channel Scanning ---
constexpr unsigned long SCAN_INTERVAL_MS    = 150;
constexpr unsigned long SCAN_START_DELAY_MS = 2000;

// --- Derived ---
constexpr float MAX_TORQUE_CHANGE_PER_CYCLE =
    TORQUE_RAMP_RATE * (COMMAND_INTERVAL_MS / 1000.0f);