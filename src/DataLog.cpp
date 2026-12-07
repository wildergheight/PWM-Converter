#include "DataLog.h"
#include "Config.h"
#include "Globals.h"

#if FLASH_LOG

#include <LittleFS.h>

namespace {

// Bump the version in the name if LogRecord's layout ever changes.
constexpr const char* LOG_PATH = "/flog_v1.bin";

struct __attribute__((packed)) LogRecord {
    uint32_t t_ms;
    int16_t  dist_cm;        // raw UWB distance
    int16_t  brg_raw_mrad;   // raw UWB bearing
    int16_t  brg_filt_mrad;  // smoothed bearing
    int16_t  v_fwd_c;        // rps * 100
    int16_t  vR_c;           // rps * 100, as sent to ODrive
    int16_t  vL_c;
    int16_t  dErr_cm;
    uint16_t age_ms;         // ms since the last UWB packet arrived
    uint8_t  flags;          // b0-1 turn, b2 wide, b3 cautious, b4 bearing_valid, b5 uwb_valid
    uint8_t  event;          // LogEvent
};
static_assert(sizeof(LogRecord) == 22, "LogRecord layout changed -- bump LOG_PATH version");

void startBlink(uint8_t blinks, unsigned long period_ms);

bool        s_fs_ok        = false;
bool        s_full         = false;
LogRecord*  s_buf          = nullptr;
size_t      s_cap          = 0;
size_t      s_head         = 0;     // oldest unflushed row
size_t      s_count        = 0;     // unflushed rows
uint32_t    s_dropped      = 0;
bool        s_flushing     = false;
bool        s_budget_valid = false;
size_t      s_budget       = 0;

LogSample   s_last         = {};
bool        s_have_last    = false; // s_last belongs to the current AUTO session
bool        s_row_due_now  = true;
unsigned long s_next_row_ms = 0;

int16_t q(float v, float scale) {
    float x = v * scale;
    if (x != x) return 0;                       // NaN
    if (x >  32767.0f) x =  32767.0f;
    if (x < -32768.0f) x = -32768.0f;
    return (int16_t)lroundf(x);
}

void pushRow(uint8_t event) {
    if (!s_buf || s_full) return;

    UWBData u = g_uwb_data;                     // written from the ESP-NOW task; snapshot it
    unsigned long now = millis();
    unsigned long age = now - g_last_uwb_data_time;

    LogRecord r = {};
    r.t_ms         = (uint32_t)now;
    r.dist_cm      = q(u.distance_m, 100.0f);
    r.brg_raw_mrad = q(u.bearing_rad, 1000.0f);
    r.age_ms       = age > 65535UL ? 65535 : (uint16_t)age;
    r.event        = event;

    uint8_t flags = 0;
    if (u.bearing_valid) flags |= (1 << 4);
    if (u.valid)         flags |= (1 << 5);
    if (s_have_last) {
        r.brg_filt_mrad = q(s_last.brg_filt_rad, 1000.0f);
        r.v_fwd_c       = q(s_last.v_forward,    100.0f);
        r.vR_c          = q(s_last.vR,           100.0f);
        r.vL_c          = q(s_last.vL,           100.0f);
        r.dErr_cm       = q(s_last.dErr_m,       100.0f);
        flags |= (s_last.turn & 0x3);
        if (s_last.wide_angle) flags |= (1 << 2);
        if (s_last.cautious)   flags |= (1 << 3);
    }
    r.flags = flags;

    if (s_count == s_cap) {                     // FIFO full: drop the oldest row
        s_head = (s_head + 1) % s_cap;
        s_count--;
        s_dropped++;
    }
    s_buf[(s_head + s_count) % s_cap] = r;
    s_count++;
}

void discardAll() {
    s_head = 0;
    s_count = 0;
    s_flushing = false;
    s_budget_valid = false;
}

void markFull() {
    s_full = true;
    AUTO_SERIAL.println("LOG: flash full -- 'dump' then 'erase'. Recording stopped.");
    discardAll();
    startBlink(8, 60);
}

// Writes up to max_records from the FIFO tail to flash. Always either makes
// progress or empties the FIFO, so callers can loop on s_count safely.
bool flushChunk(size_t max_records) {
    if (s_count == 0) return true;
    if (s_full) { discardAll(); return false; }

    size_t n = s_count < max_records ? s_count : max_records;
    if (n > s_cap - s_head) n = s_cap - s_head;     // contiguous segment only
    size_t bytes = n * sizeof(LogRecord);

    if (!s_budget_valid) {                           // usedBytes() is slow; once per flush
        size_t total  = LittleFS.totalBytes();
        size_t used   = LittleFS.usedBytes();
        size_t free_b = (total > used) ? (total - used) : 0;
        s_budget = (free_b > LOG_MIN_FREE_BYTES) ? (free_b - LOG_MIN_FREE_BYTES) : 0;
        s_budget_valid = true;
    }
    if (bytes > s_budget) { markFull(); return false; }

    File f = LittleFS.open(LOG_PATH, FILE_APPEND);
    if (!f) {
        AUTO_SERIAL.println("LOG: open failed, dropping buffered rows");
        discardAll();
        return false;
    }
    size_t w = f.write((const uint8_t*)&s_buf[s_head], bytes);
    f.close();
    if (w != bytes) { markFull(); return false; }

    s_budget -= bytes;
    s_head = (s_head + n) % s_cap;
    s_count -= n;
    return true;
}

void noteFlushProgress() {
    if (s_count == 0 && s_flushing) {
        s_flushing = false;
        s_budget_valid = false;
        AUTO_SERIAL.printf("LOG: flushed to flash (dropped so far: %lu)\n", (unsigned long)s_dropped);
        startBlink(3, 150);
    }
}

// True when nothing is driving the wheels, so a flash stall is harmless.
bool cartIdle() {
    if (g_control_state == STATE_BRAKING) return true;
    if (g_control_state == STATE_TORQUE_ESPNOW) {
        return fabsf(g_last_sent_right_torque) < 0.5f &&
               fabsf(g_last_sent_left_torque)  < 0.5f;
    }
    return false;
}

// --- LED confirmation blink (non-blocking, driven from datalogService) ---
uint8_t       s_blink_toggles_left = 0;   // remaining LED state changes
unsigned long s_blink_period_ms    = 0;
unsigned long s_blink_next_ms      = 0;
bool          s_blink_on           = false;

void startBlink(uint8_t blinks, unsigned long period_ms) {
    s_blink_toggles_left = blinks * 2;
    s_blink_period_ms    = period_ms;
    s_blink_next_ms      = millis();
    s_blink_on           = false;
}

void restoreFaultLeds() {                 // hand the LEDs back to checkODriveStatus
    digitalWrite(RIGHT_LED, g_axis0_fault ? HIGH : LOW);
    digitalWrite(LEFT_LED,  g_axis1_fault ? HIGH : LOW);
}

void updateBlink() {
    if (s_blink_toggles_left == 0) return;
    if (!cartIdle()) {                    // cart is about to move: cancel, show real faults
        s_blink_toggles_left = 0;
        restoreFaultLeds();
        return;
    }
    unsigned long now = millis();
    if ((long)(now - s_blink_next_ms) < 0) return;
    s_blink_on = !s_blink_on;
    digitalWrite(RIGHT_LED, s_blink_on ? HIGH : LOW);
    digitalWrite(LEFT_LED,  s_blink_on ? HIGH : LOW);
    s_blink_next_ms = now + s_blink_period_ms;
    if (--s_blink_toggles_left == 0) restoreFaultLeds();
}

size_t fileBytes() {
    File f = LittleFS.open(LOG_PATH, FILE_READ);
    if (!f) return 0;
    size_t s = f.size();
    f.close();
    return s;
}

} // namespace

//------------------------------------------------------------------------------

void datalogInit() {
    if (!LittleFS.begin(true)) {   // true = format on first use
        AUTO_SERIAL.println("LOG: LittleFS mount failed (no spiffs/littlefs partition?) -- flash logging disabled");
        return;
    }
    size_t cap = LOG_RAM_RECORDS;
    while (cap >= 256) {
        s_buf = (LogRecord*)malloc(cap * sizeof(LogRecord));
        if (s_buf) break;
        cap /= 2;
    }
    if (!s_buf) {
        AUTO_SERIAL.println("LOG: could not allocate RAM buffer -- flash logging disabled");
        return;
    }
    s_cap = cap;
    s_fs_ok = true;
    AUTO_SERIAL.printf("LOG: ready | RAM fifo %u rows | existing file %u bytes\n",
                       (unsigned)s_cap, (unsigned)fileBytes());
}

void datalogEvent(uint8_t code) {
    if (!s_fs_ok) return;
    if (code == EV_AUTO_ENTER) {
        s_have_last = false;          // don't carry controller values from a previous session
        s_row_due_now = true;         // log the first real sample immediately
    }
    pushRow(code);
}

void datalogSample(const LogSample& s) {
    if (!s_fs_ok) return;
    s_last = s;
    s_have_last = true;
    unsigned long now = millis();
    if (!s_row_due_now && (long)(now - s_next_row_ms) < 0) return;
    s_row_due_now = false;
    s_next_row_ms = now + LOG_PERIOD_MS;
    pushRow(EV_NONE);
}

void datalogService() {
    if (!s_fs_ok) return;
    updateBlink();
    if (s_count == 0 || !cartIdle()) return;
    s_flushing = true;
    flushChunk(LOG_FLUSH_CHUNK_RECORDS);
    noteFlushProgress();
}

void datalogFlushBlocking() {
    if (!s_fs_ok) return;
    while (s_count > 0) {
        s_flushing = true;
        flushChunk(LOG_FLUSH_CHUNK_RECORDS * 4);
        yield();
    }
    noteFlushProgress();
}

bool datalogLedActive() { return s_blink_toggles_left > 0; }

void datalogStatus() {
    if (!s_fs_ok) { AUTO_SERIAL.println("LOG: disabled"); return; }
    size_t bytes = fileBytes();
    size_t total = LittleFS.totalBytes(), used = LittleFS.usedBytes();
    AUTO_SERIAL.printf("LOG: file %u bytes (%u rows) | flash free %u B | RAM pending %u/%u | dropped %lu%s\n",
                       (unsigned)bytes, (unsigned)(bytes / sizeof(LogRecord)),
                       (unsigned)(total > used ? total - used : 0),
                       (unsigned)s_count, (unsigned)s_cap,
                       (unsigned long)s_dropped, s_full ? " | FULL" : "");
}

void datalogErase() {
    if (!s_fs_ok) return;
    if (g_control_state != STATE_BRAKING) {
        AUTO_SERIAL.println("LOG: erase only allowed while BRAKING (turn the tag off)");
        return;
    }
    LittleFS.remove(LOG_PATH);
    s_full = false;
    s_dropped = 0;
    discardAll();
    AUTO_SERIAL.println("LOG: erased");
}

void datalogDump() {
    if (!s_fs_ok) { AUTO_SERIAL.println("LOG: disabled"); return; }
    if (g_control_state != STATE_BRAKING) {
        AUTO_SERIAL.println("LOG: dump only allowed while BRAKING (turn the tag off)");
        return;
    }
    datalogFlushBlocking();

    File f = LittleFS.open(LOG_PATH, FILE_READ);
    if (!f) { AUTO_SERIAL.println("LOG: no data"); return; }

    AUTO_SERIAL.printf("# FLOG v1 rows=%u\n", (unsigned)(f.size() / sizeof(LogRecord)));
    AUTO_SERIAL.println("# events: 1=auto_enter 2=exit_torque 3=exit_lvc 10=failsafe 11=button 12=uwb_stale 13=uwb_invalid 14=bearing_lost");
    AUTO_SERIAL.println("# turn: 0=straight 1=left 2=right | dErr_m is deadband-adjusted | t_ms resets each boot");
    AUTO_SERIAL.println("t_ms,event,dist_m,brg_raw_rad,brg_filt_rad,v_fwd,vR,vL,dErr_m,age_ms,turn,wide,cautious,brg_valid,uwb_valid");

    LogRecord r;
    char line[160];
    unsigned i = 0;
    while (f.read((uint8_t*)&r, sizeof(r)) == sizeof(r)) {
        snprintf(line, sizeof(line),
                 "%lu,%u,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%u,%u,%u,%u,%u,%u\n",
                 (unsigned long)r.t_ms, r.event,
                 r.dist_cm / 100.0f, r.brg_raw_mrad / 1000.0f, r.brg_filt_mrad / 1000.0f,
                 r.v_fwd_c / 100.0f, r.vR_c / 100.0f, r.vL_c / 100.0f, r.dErr_cm / 100.0f,
                 r.age_ms, r.flags & 0x3, (r.flags >> 2) & 1, (r.flags >> 3) & 1,
                 (r.flags >> 4) & 1, (r.flags >> 5) & 1);
        AUTO_SERIAL.print(line);
        if ((++i & 63) == 0) yield();
    }
    f.close();
    AUTO_SERIAL.println("# END");
}

#else  // FLASH_LOG == false: everything compiles away

void datalogInit() {}
void datalogEvent(uint8_t) {}
void datalogSample(const LogSample&) {}
void datalogService() {}
void datalogFlushBlocking() {}
void datalogStatus() {}
void datalogErase() {}
void datalogDump() {}
bool datalogLedActive() { return false; }

#endif