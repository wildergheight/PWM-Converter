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
// Top wheel speed in AUTO. 8" wheels: 1 rps = 0.64 m/s, so 4 rps = 2.55 m/s. The distance PID only
// asks for more than 3 rps when the tag is >2.85 m ahead, i.e. only when catching up. ODrive vel_limit
// is 20, so this software limit is the only one. Watch for ODrive axis errors / LVC on the first runs.
constexpr float MAX_VELOCITY_RPS = 4.0f;
constexpr float VEL_ACCEL_LIMIT  = 3.0f;  // was 1.5 -- 2s to reach max was too slow to catch a quick walk
constexpr float VEL_DECEL_LIMIT  = 10.0f;

// --- Bearing / Steering ---
// Hysteresis-gated turn state, not a continuous PID -- the UWB bearing is
// noisy/dropout-prone and the drivetrain has enough static friction that
// small continuous differential commands are unreliable (do nothing, then
// lurch). See ControlLogic.cpp's STATE_VELOCITY_AUTO for how these combine.

// Smoothing on raw bearing before comparing against zones. Runs every 20 ms control tick,
// so alpha 0.03 is a time constant of about 0.65 s. (The old 0.3 was effectively no
// smoothing: replayed on logged data it let the turn state chatter 18x/min, 61% of the
// turns lasting under a second; ~0.7 s smoothing cut that to ~5x/min.)
constexpr float BEARING_LPF_ALPHA = 0.03f;
// After the filter (re)starts, track faster for a short warm-up so one bad first sample
// (common when the tag is close to the anchors) doesn't linger.
constexpr float BEARING_LPF_ALPHA_FAST   = 0.3f;
constexpr int   BEARING_LPF_WARMUP_TICKS = 25;   // 0.5 s

// Enter/exit thresholds for "turn toward the tag" (hysteresis: exit < enter,
// so noise near the boundary doesn't flicker the turn state).
constexpr float BEARING_DEADBAND_RAD      = 0.30f;  // ~17 deg, enter a turn
constexpr float BEARING_DEADBAND_EXIT_RAD = 0.15f;  // ~9 deg, exit to straight

// Enter/exit thresholds for "wide angle" -- cap forward speed while the tag
// is far off to one side (or bearing is invalid) instead of closing
// distance while barely turning and losing the tag entirely.
constexpr float BEARING_WIDE_ANGLE_RAD      = 0.8f;  // ~46 deg
constexpr float BEARING_WIDE_ANGLE_EXIT_RAD = 0.6f;  // ~34 deg

// Forward-speed caps (8" wheels: 1 rps = 0.64 m/s; normal walking 1.3-1.5 m/s = 2.0-2.3 rps).
// A cap below walking pace makes the cart fall behind and lose the tag (the old 1.5 rps cap
// = 0.96 m/s did exactly that).
//
// Wide angle with a valid bearing, and bearing invalid (steering blind), deliberately use the
// SAME cap: at 7-8 m the bearing drops in and out, and two different caps made the speed
// flutter between them (3-16 toggles per run). BEARING_LOST_STOP_MS is the blind-driving backstop.
constexpr float WIDE_ANGLE_MAX_VEL = 0.85f * MAX_VELOCITY_RPS;   // 3.4 rps = 2.2 m/s
constexpr float SEARCH_MAX_VEL     = WIDE_ANGLE_MAX_VEL;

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
constexpr float BEARING_LEAD_S        = 0.0f;   // OFF (was 0.4): on unsmoothed bearing the rate is mostly noise
constexpr float BEARING_LEAD_DEADZONE = 0.25f;  // rad/s: ignore closing rates below this (noise)
constexpr float BEARING_LEAD_MAX_RAD  = 0.25f;  // cap on how much lead can add

// --- Walker-speed feedforward ---
// Pure proportional distance control has to fall behind by (walker speed / kp) before it matches
// your speed -- ~0.9 m at a brisk walk -- so the cart trails at ~2.5 m and surges. The tag's speed
// away from the cart (range rate + the cart's own closing speed) is estimated from the last few
// UWB packets and added directly to the PID output.
constexpr float WHEEL_CIRCUMFERENCE_M = 0.638f;  // 8" wheel: pi * 0.2032 m
constexpr float FOLLOW_DISTANCE_M     = 1.5f;    // target follow distance (DistanceController setpoint)
constexpr float FF_GAIN               = 0.6f;    // fraction of the estimated walker speed fed forward (0.8 coasted too close after stops in simulation)
constexpr float FF_DEADZONE_MPS       = 0.15f;   // ignore estimates below this (range-rate noise ~0.08 m/s)
constexpr float FF_FADE_M             = 1.0f;    // ramps in over this distance beyond FOLLOW_DISTANCE_M, so
                                                 // the cart doesn't run into you when you stop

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