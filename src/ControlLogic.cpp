#include "ControlLogic.h"
#include "Config.h"
#include "OdriveComm.h"
#include "DistanceController.h"
#include "DataLog.h"

// --- DistanceController ---
static DistanceController distController = []() {
    DistanceControllerConfig cfg;
    cfg.kp = 2.5f;
    cfg.desired_distance = FOLLOW_DISTANCE_M;
    cfg.max_output_vel   = MAX_VELOCITY_RPS;   // header default is 3.0; must match the firmware limit
    return DistanceController(cfg);
}();

// Discrete turn state, hysteresis-gated against the BEARING_* zone
// thresholds in Config.h -- not a continuously varying PID output.
enum TurnState { TURN_STRAIGHT, TURN_LEFT, TURN_RIGHT };

// --- State ---
static bool      distControllerReady = false;
static float     g_bearing_filtered  = 0.0f;
static bool      g_bearing_lpf_ready = false;
static TurnState g_turn_state        = TURN_STRAIGHT;
static bool      g_wide_angle        = false; // cautious/speed-cap hysteresis
static uint8_t g_brake_reason = EV_BRAKE_FAILSAFE;

// --- Bearing rate estimate (for turn anticipation) ---
constexpr int RATE_N = 5;                          // packets in the regression window (~0.5 s)
static unsigned long s_rate_t_ms[RATE_N];
static float         s_rate_b[RATE_N];
static int           s_rate_count       = 0;
static unsigned long s_rate_last_pkt_ms = 0;
static float         s_rate_d[RATE_N];
static float         g_bearing_rate     = 0.0f;    // rad/s; positive = bearing increasing
static float         g_range_rate       = 0.0f;    // m/s;   positive = tag moving away from the cart
static float         g_v_ff             = 0.0f;    // rps feedforward added this cycle (for the log)
static int           g_lpf_warmup       = 0;       // ticks of fast bearing smoothing left

//================================================================================
// Helpers
//================================================================================

float applyAsymmetricRamp(float target, float current) {
    float delta = target - current;
    float max_change = (fabsf(target) > fabsf(current))
        ? VEL_ACCEL_LIMIT * (COMMAND_INTERVAL_MS / 1000.0f)
        : VEL_DECEL_LIMIT * (COMMAND_INTERVAL_MS / 1000.0f);
    return current + constrain(delta, -max_change, max_change);
}

//================================================================================
// State machine
//================================================================================

ControlState determineDesiredState() {
    bool espnow_failsafe = (millis() - g_last_espnow_command_time > ESPNOW_FAILSAFE_TIMEOUT_MS);
    bool auto_override   = (millis() - g_last_auto_command_time   < AUTO_FAILSAFE_TIMEOUT_MS);
    bool uwb_fresh       = (millis() - g_last_uwb_data_time       < UWB_FAILSAFE_TIMEOUT_MS);
    bool bearing_lost    = (millis() - g_last_bearing_valid_time   > BEARING_LOST_STOP_MS);

    g_bearing_fault = bearing_lost;

    if (espnow_failsafe || espnowData.button_state) {
        g_brake_reason = espnow_failsafe ? EV_BRAKE_FAILSAFE : EV_BRAKE_BUTTON;
        return STATE_BRAKING;
    } else if (ENABLE_LOW_VOLTAGE_CUTOFF && g_lvc_consecutive_count >= LVC_CONSECUTIVE_READINGS) {
        return STATE_LOW_VOLTAGE_CUTOFF;
    } else if (auto_override || espnowData.auto_mode) {
        if (espnowData.auto_mode && !uwb_fresh) {
            AUTO_SERIAL.println("AUTO: UWB stale - braking");
            g_brake_reason = EV_BRAKE_UWB_STALE;
            return STATE_BRAKING;
        }
        if (espnowData.auto_mode && !g_uwb_data.valid) {
            AUTO_SERIAL.println("AUTO: UWB invalid - braking");
            g_brake_reason = EV_BRAKE_UWB_INVALID;
            return STATE_BRAKING;
        }
        if (espnowData.auto_mode && bearing_lost) {
            AUTO_SERIAL.println("AUTO: bearing lost - braking");
            g_brake_reason = EV_BRAKE_BEARING_LOST;
            return STATE_BRAKING;
        }
        return STATE_VELOCITY_AUTO;
    } else {
        return STATE_TORQUE_ESPNOW;
    }
}

void handleStateTransition(ControlState desired_state) {
    if (desired_state == g_control_state) return;

    // Log the AUTO entry before anything else.
    if (desired_state == STATE_VELOCITY_AUTO && g_control_state != STATE_VELOCITY_AUTO) {
        datalogEvent(EV_AUTO_ENTER);
    }

    if (g_control_state == STATE_VELOCITY_AUTO && desired_state != STATE_VELOCITY_AUTO) {
        // Log the exit (with the reason) BEFORE the resets below zero the
        // velocities and controller state.
        datalogEvent(desired_state == STATE_BRAKING            ? g_brake_reason
                   : desired_state == STATE_LOW_VOLTAGE_CUTOFF ? EV_EXIT_LVC
                                                               : EV_EXIT_TORQUE);

        distController.reset();
        g_bearing_lpf_ready = false;
        g_bearing_filtered  = 0.0f;
        g_turn_state        = TURN_STRAIGHT;
        g_wide_angle        = false;
        s_rate_count        = 0;
        g_bearing_rate      = 0.0f;
        g_range_rate        = 0.0f;
        g_v_ff              = 0.0f;
        g_lpf_warmup        = 0;
        g_current_vel_left  = 0.0f;
        g_current_vel_right = 0.0f;
    }

    // Entering torque mode from anywhere else should start the torque ramp
    // from a known-zero baseline, matching the "c 0 0"/"c 1 0" sent in
    // sendOdriveModeTransition, so software and hardware agree.
    if (desired_state == STATE_TORQUE_ESPNOW && g_control_state != STATE_TORQUE_ESPNOW) {
        g_last_sent_right_torque = 0.0f;
        g_last_sent_left_torque  = 0.0f;
    }

#if !TUNING_MODE
    sendOdriveModeTransition(g_control_state, desired_state);

    if (desired_state == STATE_LOW_VOLTAGE_CUTOFF && !g_lvc_activated) {
        g_lvc_activated = true;
        AUTO_SERIAL.println("!!! LOW VOLTAGE CUTOFF ACTIVATED !!!");
        AUTO_SERIAL.println("Voltage: " + String(g_bus_voltage) + "V. System halted.");
        digitalWrite(BATT_LED, HIGH);
    }
    delay(5);
#endif
}

//================================================================================
// Execute
//================================================================================

// Least-squares slope of raw bearing (rad/s) and distance (m/s) over the last few UWB
// packets. Called every control tick; only does work when a new packet has arrived.
// Both share one history: when the bearing is invalid the anchors are in single-anchor mode
// (the distance geometry changes), so the history restarts.
static void updateBearingRate() {
    unsigned long pkt_ms = g_last_uwb_data_time;
    if (pkt_ms == s_rate_last_pkt_ms) return;      // no new packet
    s_rate_last_pkt_ms = pkt_ms;

    if (!g_uwb_data.bearing_valid) {               // dropout: history no longer contiguous
        s_rate_count   = 0;
        g_bearing_rate = 0.0f;
        g_range_rate   = 0.0f;
        return;
    }

    if (s_rate_count == RATE_N) {                  // drop the oldest sample
        for (int i = 1; i < RATE_N; i++) {
            s_rate_t_ms[i - 1] = s_rate_t_ms[i];
            s_rate_b[i - 1]    = s_rate_b[i];
            s_rate_d[i - 1]    = s_rate_d[i];
        }
        s_rate_count--;
    }
    s_rate_t_ms[s_rate_count] = pkt_ms;
    s_rate_b[s_rate_count]    = g_uwb_data.bearing_rad;
    s_rate_d[s_rate_count]    = g_uwb_data.distance_m;
    s_rate_count++;

    if (s_rate_count < 3) { g_bearing_rate = 0.0f; g_range_rate = 0.0f; return; }

    // Times relative to the newest sample (keeps float precision at any uptime)
    float t[RATE_N];
    float t_mean = 0.0f, b_mean = 0.0f, d_mean = 0.0f;
    for (int i = 0; i < s_rate_count; i++) {
        t[i] = -(float)(pkt_ms - s_rate_t_ms[i]) * 0.001f;
        t_mean += t[i];
        b_mean += s_rate_b[i];
        d_mean += s_rate_d[i];
    }
    t_mean /= s_rate_count;
    b_mean /= s_rate_count;
    d_mean /= s_rate_count;

    float num_b = 0.0f, num_d = 0.0f, den = 0.0f;
    for (int i = 0; i < s_rate_count; i++) {
        float dt = t[i] - t_mean;
        num_b += dt * (s_rate_b[i] - b_mean);
        num_d += dt * (s_rate_d[i] - d_mean);
        den   += dt * dt;
    }
    g_bearing_rate = (den > 1e-6f) ? (num_b / den) : 0.0f;
    g_range_rate   = (den > 1e-6f) ? (num_d / den) : 0.0f;
}

void executeControlState() {
    switch (g_control_state) {

        case STATE_LOW_VOLTAGE_CUTOFF:
#if !TUNING_MODE
            sendOdriveBrake();
            if (g_lvc_activated) {
                datalogFlushBlocking();
                while (1) { sendOdriveBrake(); delay(5); }
            }
#endif
            break;

        case STATE_BRAKING:
#if !TUNING_MODE
            sendOdriveBrake();
#endif
            // AUTO_SERIAL.println("BRAKE");
            break;

        case STATE_VELOCITY_AUTO: {
            if (!distControllerReady) {
                distController.reset();
                distControllerReady = true;
            }

            // --- USB serial override ---
            if (millis() - g_last_auto_command_time < AUTO_FAILSAFE_TIMEOUT_MS) {
                float right_vel = g_auto_right_norm * MAX_VELOCITY_RPS;
                float left_vel  = g_auto_left_norm  * MAX_VELOCITY_RPS;
                g_current_vel_right = applyAsymmetricRamp(right_vel, g_current_vel_right);
                g_current_vel_left  = applyAsymmetricRamp(left_vel,  g_current_vel_left);
#if !TUNING_MODE && !AUTO_DRY_RUN
                sendOdriveVelocity(-g_current_vel_right, g_current_vel_left);
#endif
                AUTO_SERIAL.println("USB_AUTO | R=" + String(-g_current_vel_right, 2)
                                  + " L=" + String(g_current_vel_left, 2));
                break;
            }

            // --- Distance PID → v_forward ---
            float dist = g_uwb_data.distance_m;
            float v_forward = distController.update(dist);
            if (v_forward < 0.0f) {
                distController.reset();
                v_forward = 0.0f;
            }

            #if RAW_UWB_CSV_LOG
                AUTO_SERIAL.print("CSV,");
                AUTO_SERIAL.print(millis());              AUTO_SERIAL.print(",");
                AUTO_SERIAL.print(dist, 4);                AUTO_SERIAL.print(",");
                AUTO_SERIAL.print(g_uwb_data.bearing_rad, 5); AUTO_SERIAL.print(",");
                AUTO_SERIAL.println(g_uwb_data.bearing_valid ? 1 : 0);
            #endif

            updateBearingRate();

            // --- Walker-speed feedforward (see Config.h) ---
            g_v_ff = 0.0f;
            if (g_uwb_data.bearing_valid && s_rate_count >= 3 && millis() - g_last_uwb_data_time < 400) {
                float cart_mps   = 0.5f * (g_current_vel_left + g_current_vel_right) * WHEEL_CIRCUMFERENCE_M;
                float cart_los   = cart_mps * cosf(g_bearing_filtered);   // cart's closing speed along the line of sight
                float walker_mps = g_range_rate + cart_los;               // tag's speed away from the cart
                float excess     = walker_mps - FF_DEADZONE_MPS;
                if (excess > 0.0f) {
                    float fade = constrain((dist - FOLLOW_DISTANCE_M) / FF_FADE_M, 0.0f, 1.0f);
                    g_v_ff = FF_GAIN * (excess / WHEEL_CIRCUMFERENCE_M) * fade;
                }
            }
            v_forward = constrain(v_forward + g_v_ff, 0.0f, MAX_VELOCITY_RPS);

            float abs_bearing = fabsf(g_bearing_filtered);

            // --- Bearing: light smoothing, no derivative ---
            if (g_uwb_data.bearing_valid) {
                float bearing_raw = g_uwb_data.bearing_rad;
                if (!g_bearing_lpf_ready) {
                    g_bearing_filtered  = bearing_raw;
                    g_bearing_lpf_ready = true;
                    g_lpf_warmup        = BEARING_LPF_WARMUP_TICKS;
                } else {
                    float a = (g_lpf_warmup > 0) ? BEARING_LPF_ALPHA_FAST : BEARING_LPF_ALPHA;
                    if (g_lpf_warmup > 0) g_lpf_warmup--;
                    g_bearing_filtered = a * bearing_raw + (1.0f - a) * g_bearing_filtered;
                }
                abs_bearing = fabsf(g_bearing_filtered);

                

                // --- Turn state: hysteresis, no continuous scaling ---
                // Turn anticipation: lead applies only to RELEASING a turn. Entering a
                // turn still uses the filtered bearing alone (lead there makes the state
                // flicker near the thresholds).
                float lead_left  = 0.0f;   // added to bearing when deciding to release a LEFT turn
                float lead_right = 0.0f;   // ... a RIGHT turn
                if (millis() - g_last_uwb_data_time < 400) {   // rate is stale if packets stopped
                    float closing_left  = -g_bearing_rate;     // bearing > 0 and shrinking => rate < 0
                    float closing_right =  g_bearing_rate;     // bearing < 0 and rising to 0 => rate > 0
                    if (closing_left > BEARING_LEAD_DEADZONE)
                        lead_left  = -fminf(BEARING_LEAD_S * (closing_left  - BEARING_LEAD_DEADZONE), BEARING_LEAD_MAX_RAD);
                    if (closing_right > BEARING_LEAD_DEADZONE)
                        lead_right =  fminf(BEARING_LEAD_S * (closing_right - BEARING_LEAD_DEADZONE), BEARING_LEAD_MAX_RAD);
                }

                // Sign convention (bench-verified 9/26): bearing > 0 means
                // the tag is to the LEFT, not the right as first assumed --
                // dry-run testing showed L/R were swapped.
                switch (g_turn_state) {
                    case TURN_STRAIGHT:
                        if (g_bearing_filtered > BEARING_DEADBAND_RAD) {
                            g_turn_state = TURN_LEFT;
                        } else if (g_bearing_filtered < -BEARING_DEADBAND_RAD) {
                            g_turn_state = TURN_RIGHT;
                        }
                        break;
                    case TURN_LEFT:
                        if (g_bearing_filtered < -BEARING_DEADBAND_RAD) {
                            g_turn_state = TURN_RIGHT; // strong reversal, skip straight
                        } else if (g_bearing_filtered + lead_left < BEARING_DEADBAND_EXIT_RAD) {
                            g_turn_state = TURN_STRAIGHT;
                        }
                        break;
                    case TURN_RIGHT:
                        if (g_bearing_filtered > BEARING_DEADBAND_RAD) {
                            g_turn_state = TURN_LEFT; // strong reversal, skip straight
                        } else if (g_bearing_filtered + lead_right > -BEARING_DEADBAND_EXIT_RAD) {
                            g_turn_state = TURN_STRAIGHT;
                        }
                        break;
                }

                // --- Wide-angle / cautious gate ---
                float wide_thresh = g_wide_angle ? BEARING_WIDE_ANGLE_EXIT_RAD : BEARING_WIDE_ANGLE_RAD;
                g_wide_angle = abs_bearing > wide_thresh;
            } else {
                // Dropout: hold the last turn_state (don't snap to
                // straight) and go cautious. determineDesiredState's
                // BEARING_LOST_STOP_MS is the real backstop if this drags on.
                g_wide_angle = true;
            }

            bool cautious = g_wide_angle || !g_uwb_data.bearing_valid;
            if (!g_uwb_data.bearing_valid) {
                v_forward = fminf(v_forward, SEARCH_MAX_VEL);        // steering blind: moderate cap
            } else if (g_wide_angle) {
                v_forward = fminf(v_forward, WIDE_ANGLE_MAX_VEL);    // wide angle: stay faster than a walker
            }

            // --- Mix: angle-scaled inside ratio ---
            float v_left, v_right;
            if (g_turn_state != TURN_STRAIGHT) {
                // Wide-angle turn: guarantee the outside wheel has enough speed to
                // turn with, but only if the distance loop wants to move at all
                // (don't drive into the golfer at the setpoint).
                float v_outer = v_forward;
                if (g_wide_angle && v_forward > 0.05f) {
                    v_outer = fmaxf(v_outer, WIDE_TURN_OUTSIDE_MIN);
                }

                if (v_outer >= MIN_TURN_VEL) {
                    float t = constrain((abs_bearing - BEARING_DEADBAND_RAD) /
                                        (BEARING_WIDE_ANGLE_RAD - BEARING_DEADBAND_RAD), 0.0f, 1.0f);
                    float ratio = TURN_INSIDE_RATIO + t * (TURN_INSIDE_RATIO_WIDE - TURN_INSIDE_RATIO);
                    float v_inner = v_outer * ratio;

                    if (g_turn_state == TURN_RIGHT) { v_right = v_inner; v_left = v_outer; }
                    else                            { v_left  = v_inner; v_right = v_outer; }
                } else {
                    v_left = v_right = v_forward;
                }
            } else {
                v_left = v_right = v_forward;
            }

            g_current_vel_right = applyAsymmetricRamp(v_right, g_current_vel_right);
            g_current_vel_left  = applyAsymmetricRamp(v_left,  g_current_vel_left);

            // --- Output ---

// ControlLogic.cpp — add just before the existing AUTO_DRY_RUN block,
// inside STATE_VELOCITY_AUTO, after g_current_vel_right/left are computed
#if FULL_STATE_CSV_LOG
            AUTO_SERIAL.print("FSLOG,");
            AUTO_SERIAL.print(millis());                          AUTO_SERIAL.print(",");
            AUTO_SERIAL.print(dist, 4);                            AUTO_SERIAL.print(",");
            AUTO_SERIAL.print(g_uwb_data.bearing_rad, 5);          AUTO_SERIAL.print(",");
            AUTO_SERIAL.print(v_forward, 4);                       AUTO_SERIAL.print(",");
            AUTO_SERIAL.print(-g_current_vel_right, 4);            AUTO_SERIAL.print(",");
            AUTO_SERIAL.println(g_current_vel_left, 4);
#endif

#if FLASH_LOG
            {
                LogSample ls;
                ls.brg_filt_rad = g_bearing_filtered;
                ls.v_forward    = v_forward;
                ls.vR           = -g_current_vel_right;
                ls.vL           = g_current_vel_left;
                ls.dErr_m       = g_v_ff;           // NOTE: the dErr_m column now holds the feedforward added this cycle (rps)
                ls.turn         = (uint8_t)g_turn_state;
                ls.wide_angle   = g_wide_angle;
                ls.cautious     = cautious;
                datalogSample(ls);
            }
#endif

#if AUTO_DRY_RUN
            AUTO_SERIAL.print("DRY | dist=");   AUTO_SERIAL.print(dist, 2);
            AUTO_SERIAL.print("m | brg=");      AUTO_SERIAL.print(g_bearing_filtered * 180.0f / PI, 1);
            if (!g_uwb_data.bearing_valid) AUTO_SERIAL.print("(lost)");
            AUTO_SERIAL.print("deg | turn=");
            AUTO_SERIAL.print(g_turn_state == TURN_RIGHT ? "R" : g_turn_state == TURN_LEFT ? "L" : "-");
            if (cautious) AUTO_SERIAL.print("(caution)");
            AUTO_SERIAL.print(" | vfwd=");      AUTO_SERIAL.print(v_forward, 2);
            AUTO_SERIAL.print(" | vR=");        AUTO_SERIAL.print(-g_current_vel_right, 2);
            AUTO_SERIAL.print(" | vL=");        AUTO_SERIAL.print(g_current_vel_left, 2);
            AUTO_SERIAL.print(" | dErr=");      AUTO_SERIAL.println(distController.getLastError(), 2);
#else
    #if !TUNING_MODE
            sendOdriveVelocity(-g_current_vel_right, g_current_vel_left);
    #endif
#endif
            break;
        }

        case STATE_TORQUE_ESPNOW: {
#if TUNING_MODE
            break;
#else
            float throttle_input = espnowData.steering;
            float steering_input = espnowData.throttle;

            float steering_scale_factor = 1.0f - (STEERING_SENSITIVITY * fabsf(throttle_input));
            float scaled_steering = steering_input * steering_scale_factor;

            float right_norm = constrain(throttle_input - scaled_steering, -1.0f, 1.0f);
            float left_norm  = constrain(throttle_input + scaled_steering, -1.0f, 1.0f);

            float curved_right = copysignf(powf(fabsf(right_norm), THROTTLE_EXPO), right_norm);
            float curved_left  = copysignf(powf(fabsf(left_norm),  THROTTLE_EXPO), left_norm);

            float desired_right = curved_right * MAX_TORQUE;
            float desired_left  = curved_left  * MAX_TORQUE;

            float right_delta = desired_right - g_last_sent_right_torque;
            float left_delta  = desired_left  - g_last_sent_left_torque;

            float right_change = (fabsf(desired_right) > fabsf(g_last_sent_right_torque))
                ? constrain(right_delta, -MAX_TORQUE_CHANGE_PER_CYCLE, MAX_TORQUE_CHANGE_PER_CYCLE)
                : right_delta;
            float left_change = (fabsf(desired_left) > fabsf(g_last_sent_left_torque))
                ? constrain(left_delta, -MAX_TORQUE_CHANGE_PER_CYCLE, MAX_TORQUE_CHANGE_PER_CYCLE)
                : left_delta;

            g_last_sent_right_torque += right_change;
            g_last_sent_left_torque  += left_change;

            sendOdriveTorque(g_last_sent_right_torque, g_last_sent_left_torque);
            break;
#endif
        }
    }
}