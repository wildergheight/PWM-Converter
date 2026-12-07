#pragma once

/*
 * DataLog.h -- flash flight recorder for STATE_VELOCITY_AUTO.
 *
 * Design rules (so it can't hurt loop timing):
 *   1. While driving, logging is a ~22-byte copy into a RAM FIFO. No flash I/O.
 *   2. Flash is only written when the cart is idle (BRAKING, or TORQUE with
 *      ~zero torque), a couple KB per 20 ms tick, via datalogService().
 *   3. If the RAM FIFO fills during a long AUTO stretch, the OLDEST rows are
 *      dropped (the most recent history is what you want after a failure).
 *
 * Serial commands (handled in AutoSerial.cpp, only while BRAKING):
 *   dump     print the whole log as CSV
 *   erase    delete the log file
 *   logstat  file size / flash free / RAM pending / dropped rows
 *
 * LED feedback (no laptop needed): after a flush completes, both motor-fault
 * LEDs blink 3x slowly. 8 fast blinks means flash is full or a write failed.
 */

#include <Arduino.h>

// Event codes written into the "event" column.
enum LogEvent : uint8_t {
    EV_NONE               = 0,
    EV_AUTO_ENTER         = 1,   // entered STATE_VELOCITY_AUTO
    EV_EXIT_TORQUE        = 2,   // left AUTO -> torque (remote) mode
    EV_EXIT_LVC           = 3,   // left AUTO -> low-voltage cutoff
    EV_BRAKE_FAILSAFE     = 10,  // left AUTO -> BRAKING: ESP-NOW remote lost
    EV_BRAKE_BUTTON       = 11,  // ... remote brake button
    EV_BRAKE_UWB_STALE    = 12,  // ... no UWB packet for UWB_FAILSAFE_TIMEOUT_MS
    EV_BRAKE_UWB_INVALID  = 13,  // ... UWB packet flagged invalid
    EV_BRAKE_BEARING_LOST = 14,  // ... bearing invalid for BEARING_LOST_STOP_MS
};

// Controller-side values ControlLogic hands the logger each AUTO cycle.
// Raw UWB values and packet age are read by the logger itself.
struct LogSample {
    float   brg_filt_rad;   // smoothed bearing
    float   v_forward;      // distance-loop output after the cautious cap
    float   vR;             // right wheel command as sent to ODrive (sign included)
    float   vL;             // left wheel command as sent to ODrive
    float   dErr_m;         // distance controller's (deadband-adjusted) error
    uint8_t turn;           // 0 straight, 1 left, 2 right
    bool    wide_angle;
    bool    cautious;
};

void datalogInit();                       // call from setup() BEFORE initEspNow()
void datalogSample(const LogSample& s);   // call every AUTO cycle; rate-limits itself
void datalogEvent(uint8_t code);          // push a marker row now
void datalogService();                    // call once per control tick; flushes when idle
void datalogFlushBlocking();              // drain RAM -> flash now (LVC halt, dump)
void datalogDump();
void datalogErase();
void datalogStatus();

// True while the logger is blinking the two motor-fault LEDs (3 slow blinks =
// flushed to flash, 8 fast = flash full / write failed). OdriveComm must not
// overwrite the LEDs while this is true.
bool datalogLedActive();