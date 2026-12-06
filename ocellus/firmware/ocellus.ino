// KAlintech OCELLUS 2 - our own triangulation lidar.   Board: Raspberry Pi Pico (RP2040)
// Core: "Raspberry Pi Pico/RP2040" by Earle Philhower (arduino-pico). Both cores are used:
//   core 0: TSL1401 line sensor + laser + dot finding + USB link to the laptop
//   core 1: AS5600 encoder, spin-motor speed control, pan stepper (TMC2209)
//
// Wiring (see README "OCELLUS 2 hardware"):
//   GP26/ADC0 <- TSL1401 AO     GP2 -> TSL1401 SI     GP3 -> TSL1401 CLK
//   GP4 -> laser MOSFET gate (high = laser on)
//   GP8 SDA / GP9 SCL -> AS5600 (I2C0, 1 MHz)
//   GP10 / GP11 -> DRV8833 AIN1 / AIN2 (spin motor)
//   GP13 -> TMC2209 EN (low = enabled)   GP14 -> STEP   GP15 -> DIR   GP16 <- pan home switch (to GND)
//   TSL1401 runs from 3V3 so AO never goes above what the ADC can take.
//
// Laptop protocol (USB serial, any baud): ASCII commands in, binary packets out.
//   PING | RAW | LIVE | STOP | SPIN <rev/s> | EXP <us> | BIN <1-4> | PAN <deg> | HOME
//   (LIVE streams at whatever spin is set: SPIN 5 then LIVE for a live slice, SPIN 0 + LIVE for calibration)
//   SCAN <slices> <step_deg> <start_deg> <revs_per_slice>
//   packet = A5 5A type len_lo len_hi payload... crc8(type..payload)

#include <Arduino.h>
#include <Wire.h>
#include <hardware/adc.h>
#include <hardware/gpio.h>
#include <hardware/sync.h>
#include "ocellus_dsp.h"

// ---------------------------------------------------------------- pins + mechanics
constexpr uint PIN_AO = 26, PIN_SI = 2, PIN_CLK = 3, PIN_LASER = 4;
constexpr uint PIN_SDA = 8, PIN_SCL = 9, PIN_M1 = 10, PIN_M2 = 11;
constexpr uint PIN_EN = 13, PIN_STEP = 14, PIN_DIR = 15, PIN_HOME = 16;

constexpr float PAN_STEPS_PER_DEG = 200.0f * 16 * 3 / 360.0f;  // NEMA 17, 1/16 microstep, 20T->60T belt
constexpr float PAN_MAX_DEG = 95.0f;
constexpr float HOME_DEG = -95.0f;          // where the home switch sits
constexpr float PAN_MAX_SPEED = 120.0f;     // deg/s
constexpr float PAN_ACCEL = 400.0f;         // deg/s^2
constexpr uint32_t SETTLE_MS = 550;         // let the head stop shaking after a pan step

constexpr uint8_t AS5600_ADDR = 0x36;

enum Pkt : uint8_t { P_SAMPLES = 1, P_FRAME = 2, P_STATUS = 3, P_SLICE_DONE = 4, P_TEXT = 5 };
enum Mode : uint8_t { M_IDLE = 0, M_RAW = 1, M_LIVE = 2, M_SCAN = 3 };

// ---------------------------------------------------------------- shared between cores
struct EncSnap { uint32_t t0, t1; float a0, a1; };        // two latest readings for interpolation
volatile uint32_t enc_seq = 0;
EncSnap enc_snap;
volatile bool magnet_ok = false;
volatile float spin_target = 0.0f;        // rev/s
volatile float spin_measured = 0.0f;
volatile float pan_target_deg = 0.0f;
volatile float pan_now_deg = 0.0f;
volatile bool pan_moving = false;
volatile bool homed = false;
volatile bool home_request = false;
volatile int32_t revs = 0;                 // whole revolutions counted by core 1

// ---------------------------------------------------------------- core 0 state
Mode mode = M_IDLE;
uint16_t exposure_us = 200;
ocellus::Params dsp;
ocellus::Binner binner;
uint8_t bin_max = 4;                     // range boost: up to 4 faint frames added into one point (BIN 1 = off)
int32_t last_scale = 256;
uint16_t bufA[ocellus::NPIX], bufB[ocellus::NPIX];

struct Scan { uint16_t slices = 0, slice = 0, revs_per = 2; float step = 0.75f, start = -90.0f;
              int phase = 0; uint32_t t = 0; int32_t rev0 = 0; } scan;

uint8_t sample_buf[5 + 4 + 1 + 48 * 6];
uint8_t n_samples = 0;
uint32_t stat_samples = 0, stat_valid = 0, stat_t = 0;

// ---------------------------------------------------------------- packets
void send_packet(uint8_t type, const uint8_t* payload, uint16_t len) {
    uint8_t head[5] = {0xA5, 0x5A, type, uint8_t(len & 0xFF), uint8_t(len >> 8)};
    uint8_t crc = ocellus::crc8(head + 2, 3);
    crc = ocellus::crc8(payload, len, crc);
    Serial.write(head, 5);
    Serial.write(payload, len);
    Serial.write(&crc, 1);
}

void send_text(const char* s) { send_packet(P_TEXT, (const uint8_t*)s, strlen(s)); }

static inline void put16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }

void flush_samples(uint16_t slice_id) {
    if (!n_samples) return;
    uint8_t* p = sample_buf;
    put16(p, slice_id);
    put16(p + 2, uint16_t(int16_t(lroundf(pan_now_deg * 100))));
    p[4] = n_samples;
    send_packet(P_SAMPLES, p, 5 + n_samples * 6);
    n_samples = 0;
}

void add_sample(uint16_t angle16, const ocellus::Dot& d, uint16_t slice_id) {
    uint8_t* q = sample_buf + 5 + n_samples * 6;
    put16(q, angle16);
    put16(q + 2, d.centroid_q6);
    put16(q + 4, uint16_t((d.peak > 0x7FFF ? 0x7FFF : d.peak) | (d.saturated ? 0x8000 : 0)));
    if (++n_samples == 48) flush_samples(slice_id);
}

// ---------------------------------------------------------------- TSL1401
static inline void tick() { busy_wait_at_least_cycles(24); }   // ~190 ns at 125 MHz

// Reads the 128 pixels that integrated since the last readout. Switches the laser to `laser_next`
// at clock 18: per the datasheet the next integration period starts at the 19th clock.
void tsl_read(uint16_t* buf, bool laser_next) {
    gpio_put(PIN_SI, 1); tick();
    gpio_put(PIN_CLK, 1); tick();
    gpio_put(PIN_SI, 0);
    for (int i = 0; i < ocellus::NPIX; ++i) {
        tick();                                  // AO settles (~120 ns)
        buf[i] = adc_read();                     // ~2 us
        gpio_put(PIN_CLK, 0); tick();
        if (i == 17) gpio_put(PIN_LASER, laser_next);
        gpio_put(PIN_CLK, 1);
    }
    tick(); gpio_put(PIN_CLK, 0); tick();        // 129th clock ends the readout
    gpio_put(PIN_CLK, 1); tick(); gpio_put(PIN_CLK, 0);
}

// Encoder angle (0..4096 counts) at time t, interpolated between core 1's last two readings.
float angle_at(uint32_t t) {
    EncSnap s;
    uint32_t q;
    do { q = enc_seq; __dmb(); s = enc_snap; __dmb(); } while (q != enc_seq || (q & 1));
    float da = s.a1 - s.a0;
    if (da < -2048) da += 4096; else if (da > 2048) da -= 4096;
    float dt = float(int32_t(s.t1 - s.t0));
    float a = s.a1 + (dt > 0 ? da * float(int32_t(t - s.t1)) / dt : 0.0f);
    while (a < 0) a += 4096;
    while (a >= 4096) a -= 4096;
    return a;
}

// One measurement. Frames run back to back, alternating laser ON / OFF:
//   ... [OFF readout: laser on from clock 18] exposure [ON readout: laser off] exposure [OFF readout: laser on] ...
// ON minus OFF (scaled by the two integration times) leaves only the laser dot.
uint32_t t_si_prev = 0;                  // SI time of the previous OFF readout (= start of this ON integration)

ocellus::Dot measure(uint16_t& angle16) {
    if (exposure_us) delayMicroseconds(exposure_us);
    uint32_t t_on_si = micros();
    tsl_read(bufB, false);               // laser-ON frame; laser OFF for the next integration
    if (exposure_us) delayMicroseconds(exposure_us);
    uint32_t t_off_si = micros();
    tsl_read(bufA, true);                // laser-OFF frame (room light only); laser ON again
    uint32_t t_on = t_on_si - t_si_prev, t_off = t_off_si - t_on_si;
    if (t_si_prev == 0 || t_on > 50000) t_on = t_off;     // first frame / long pause: assume equal
    t_si_prev = t_off_si;
    int32_t scale = t_off ? int32_t((uint64_t(t_on) * 256 + t_off / 2) / t_off) : 256;
    last_scale = scale;
    angle16 = uint16_t(lroundf(angle_at(t_on_si - t_on / 2 + 40) * 16)) & 0xFFFF;   // middle of the ON integration
    return ocellus::find_dot(bufB, bufA, dsp, scale);
}

// One reported sample: a normal dot, or (range boost) several faint frames added together.
void take_sample(uint16_t slice_id) {
    uint16_t ang;
    ocellus::Dot d = measure(ang);
    if (d.reason == ocellus::WEAK && bin_max > 1) {
        binner.add(bufB, bufA, last_scale, ang);
        ocellus::Dot b = binner.result(dsp);
        if (b.reason == ocellus::OK || binner.n >= bin_max) {
            stat_samples++; stat_valid += b.centroid_q6 != 0;
            add_sample(binner.mean_angle(), b, slice_id);
            binner.reset();
        }
        return;
    }
    if (binner.n) {                              // a strong dot arrived: close the faint run first
        ocellus::Dot b = binner.result(dsp);
        stat_samples++; stat_valid += b.centroid_q6 != 0;
        add_sample(binner.mean_angle(), b, slice_id);
        binner.reset();
    }
    stat_samples++; stat_valid += d.centroid_q6 != 0;
    add_sample(ang, d, slice_id);
}

// ---------------------------------------------------------------- commands
char line[64];
uint8_t line_n = 0;

void command(char* s) {
    char* cmd = strtok(s, " ");
    if (!cmd) return;
    for (char* c = cmd; *c; ++c) *c = toupper(*c);
    auto arg = [](float def) { char* a = strtok(nullptr, " "); return a ? atof(a) : def; };
    if (!strcmp(cmd, "PING")) send_text("OCELLUS 2 v1 ready");
    else if (!strcmp(cmd, "RAW")) mode = M_RAW;
    else if (!strcmp(cmd, "LIVE")) mode = M_LIVE;
    else if (!strcmp(cmd, "STOP")) { flush_samples(0xFFFF); mode = M_IDLE; spin_target = 0; gpio_put(PIN_LASER, 0); }
    else if (!strcmp(cmd, "SPIN")) spin_target = constrain(arg(5.0f), 0.0f, 10.0f);
    else if (!strcmp(cmd, "EXP")) exposure_us = uint16_t(constrain(arg(200), 0, 5000));
    else if (!strcmp(cmd, "BIN")) { bin_max = uint8_t(constrain(arg(4), 1, 4)); binner.reset(); }
    else if (!strcmp(cmd, "PAN")) pan_target_deg = constrain(arg(0), -PAN_MAX_DEG, PAN_MAX_DEG);
    else if (!strcmp(cmd, "HOME")) home_request = true;
    else if (!strcmp(cmd, "SCAN")) {
        scan.slices = uint16_t(arg(240)); scan.step = arg(0.75f); scan.start = arg(-90.0f); scan.revs_per = uint16_t(arg(2));
        scan.slice = 0; scan.phase = 0;
        if (spin_target < 1) spin_target = 5.0f;
        mode = M_SCAN;
    } else send_text("? commands: PING RAW LIVE STOP SPIN EXP BIN PAN HOME SCAN");
}

void read_commands() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') { if (line_n) { line[line_n] = 0; command(line); line_n = 0; } }
        else if (line_n < sizeof(line) - 1) line[line_n++] = c;
    }
}

void send_status() {
    uint8_t p[11];
    uint32_t now = millis();
    float dt = (now - stat_t) / 1000.0f;
    put16(p, uint16_t(lroundf(spin_measured * 100)));
    put16(p + 2, uint16_t(int16_t(lroundf(pan_now_deg * 100))));
    p[4] = mode;
    put16(p + 5, exposure_us);
    put16(p + 7, uint16_t(dt > 0 ? stat_samples / dt : 0));
    p[9] = stat_samples ? uint8_t(100 * stat_valid / stat_samples) : 0;
    p[10] = (magnet_ok ? 1 : 0) | (homed ? 2 : 0) | (pan_moving ? 4 : 0);
    send_packet(P_STATUS, p, sizeof(p));
    stat_samples = stat_valid = 0;
    stat_t = now;
}

// ---------------------------------------------------------------- core 0
void setup() {
    Serial.begin(921600);
    gpio_init(PIN_SI); gpio_set_dir(PIN_SI, GPIO_OUT);
    gpio_init(PIN_CLK); gpio_set_dir(PIN_CLK, GPIO_OUT);
    gpio_init(PIN_LASER); gpio_set_dir(PIN_LASER, GPIO_OUT); gpio_put(PIN_LASER, 0);
    adc_init(); adc_gpio_init(PIN_AO); adc_select_input(0);
    for (int i = 0; i < 3; ++i) tsl_read(bufA, false);   // flush power-up charge
    stat_t = millis();
}

void loop() {
    read_commands();
    static uint32_t last_status = 0;
    if (millis() - last_status >= 200) { last_status = millis(); send_status(); }

    if (mode == M_RAW) {                         // for lining up the optics: full frames, 20 per second
        static uint32_t last = 0;
        if (millis() - last < 50) return;
        last = millis();
        uint16_t ang;
        measure(ang);
        uint8_t p[ocellus::NPIX * 4 + 2];
        for (int i = 0; i < ocellus::NPIX; ++i) { put16(p + 2 * i, bufB[i]); put16(p + 256 + 2 * i, bufA[i]); }
        put16(p + 512, ang);
        send_packet(P_FRAME, p, sizeof(p));
        return;
    }
    if (mode == M_LIVE) {                        // stream at the current pan angle (SPIN 0 + LIVE = calibration)
        take_sample(0xFFFF);
        return;
    }
    if (mode == M_SCAN) {
        switch (scan.phase) {
        case 0:                                  // move to the slice's pan angle
            pan_target_deg = scan.start + scan.slice * scan.step;
            scan.phase = 1; scan.t = millis();
            return;
        case 1:                                  // wait for the move, then let it settle
            if (pan_moving || fabsf(pan_now_deg - pan_target_deg) > 0.01f) { scan.t = millis(); return; }
            if (millis() - scan.t < SETTLE_MS || spin_measured < 0.8f * spin_target) return;
            scan.rev0 = revs; scan.phase = 2; binner.reset();
            return;
        case 2: {                                // capture whole revolutions
            take_sample(scan.slice);
            if (revs - scan.rev0 >= scan.revs_per) {
                binner.reset();                  // don't let a faint run leak into the next slice
                flush_samples(scan.slice);
                uint8_t p[4]; put16(p, scan.slice); put16(p + 2, scan.slices);
                send_packet(P_SLICE_DONE, p, 4);
                if (++scan.slice >= scan.slices) { mode = M_IDLE; spin_target = 0; gpio_put(PIN_LASER, 0); send_text("scan done"); }
                else scan.phase = 0;
            }
            return;
        }
        }
    }
}

// ---------------------------------------------------------------- core 1: encoder, spin motor, pan stepper
bool read_as5600(uint16_t& raw) {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(0x0C);                            // RAW ANGLE
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(AS5600_ADDR, (uint8_t)2) != 2) return false;
    raw = ((Wire.read() << 8) | Wire.read()) & 0x0FFF;
    return true;
}

bool check_magnet() {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(0x0B);                            // STATUS: bit5 = magnet detected
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(AS5600_ADDR, (uint8_t)1) != 1) return false;
    return Wire.read() & 0x20;
}

int32_t pan_steps = 0;
float pan_vel = 0;                               // deg/s

void pan_service(float dt) {
    if (home_request) {                          // creep towards the switch, then set the zero
        home_request = false;
        gpio_put(PIN_DIR, 0);
        uint32_t guard = 0;
        while (gpio_get(PIN_HOME) && guard++ < uint32_t(200 * PAN_STEPS_PER_DEG)) {
            gpio_put(PIN_STEP, 1); busy_wait_us(3); gpio_put(PIN_STEP, 0); busy_wait_us(400);
        }
        pan_steps = lroundf(HOME_DEG * PAN_STEPS_PER_DEG);
        pan_vel = 0; homed = !gpio_get(PIN_HOME);
        pan_target_deg = 0;
    }
    float pos = pan_steps / PAN_STEPS_PER_DEG;
    float err = pan_target_deg - pos;
    // trapezoid: speed limited so we can still stop in time
    float vmax = sqrtf(2 * PAN_ACCEL * fabsf(err));
    float want = constrain(err > 0 ? fminf(vmax, PAN_MAX_SPEED) : -fminf(vmax, PAN_MAX_SPEED), -PAN_MAX_SPEED, PAN_MAX_SPEED);
    float dv = constrain(want - pan_vel, -PAN_ACCEL * dt, PAN_ACCEL * dt);
    pan_vel += dv;
    int32_t target_steps = lroundf((pos + pan_vel * dt) * PAN_STEPS_PER_DEG);
    if (fabsf(err) < 0.5f / PAN_STEPS_PER_DEG) { target_steps = lroundf(pan_target_deg * PAN_STEPS_PER_DEG); pan_vel = 0; }
    int32_t n = target_steps - pan_steps;
    gpio_put(PIN_DIR, n > 0);
    for (int32_t i = 0; i < abs(n) && i < 64; ++i) {
        gpio_put(PIN_STEP, 1); busy_wait_us(2); gpio_put(PIN_STEP, 0); busy_wait_us(2);
        pan_steps += n > 0 ? 1 : -1;
    }
    pan_now_deg = pan_steps / PAN_STEPS_PER_DEG;
    pan_moving = pan_vel != 0 || pan_steps != lroundf(pan_target_deg * PAN_STEPS_PER_DEG);
}

void setup1() {
    Wire.setSDA(PIN_SDA); Wire.setSCL(PIN_SCL);
    Wire.setClock(1000000);
    Wire.begin();
    analogWriteFreq(20000); analogWriteRange(1000);
    pinMode(PIN_M1, OUTPUT); pinMode(PIN_M2, OUTPUT);
    analogWrite(PIN_M1, 0); analogWrite(PIN_M2, 0);
    gpio_init(PIN_EN); gpio_set_dir(PIN_EN, GPIO_OUT); gpio_put(PIN_EN, 0);
    gpio_init(PIN_STEP); gpio_set_dir(PIN_STEP, GPIO_OUT);
    gpio_init(PIN_DIR); gpio_set_dir(PIN_DIR, GPIO_OUT);
    gpio_init(PIN_HOME); gpio_set_dir(PIN_HOME, GPIO_IN); gpio_pull_up(PIN_HOME);
    magnet_ok = check_magnet();
}

void loop1() {
    static uint16_t last_raw = 0;
    static bool first = true;
    static float acc_counts = 0, integ = 0, duty = 0;
    static int64_t total_counts = 0;
    static uint32_t t_ctrl = micros(), t_pan = micros(), t_mag = millis();

    uint16_t raw;
    uint32_t t = micros();
    if (read_as5600(raw)) {
        enc_seq++; __dmb();                      // seqlock: odd = being written
        enc_snap.t0 = enc_snap.t1; enc_snap.a0 = enc_snap.a1;
        enc_snap.t1 = t; enc_snap.a1 = raw;
        __dmb(); enc_seq++;
        if (!first) {
            int d = int(raw) - int(last_raw);
            if (d < -2048) d += 4096; else if (d > 2048) d -= 4096;
            acc_counts += d;
            total_counts += d;
            revs = int32_t((total_counts < 0 ? -total_counts : total_counts) / 4096);   // either spin direction
        }
        first = false;
        last_raw = raw;
    }

    // spin speed: PI + feed-forward, every 20 ms
    if (t - t_ctrl >= 20000) {
        float dt = (t - t_ctrl) / 1e6f;
        t_ctrl = t;
        spin_measured = 0.7f * spin_measured + 0.3f * fabsf(acc_counts / 4096.0f / dt);
        acc_counts = 0;
        float target = spin_target;
        if (target < 0.1f) { duty = 0; integ = 0; }
        else {
            float err = target - spin_measured;
            integ = constrain(integ + err * dt, -50.0f, 50.0f);
            duty = constrain(80.0f * target + 120.0f * err + 60.0f * integ, 0.0f, 1000.0f);
        }
        analogWrite(PIN_M1, int(duty)); analogWrite(PIN_M2, 0);
    }
    if (t - t_pan >= 1000) { pan_service((t - t_pan) / 1e6f); t_pan = t; }
    if (millis() - t_mag > 1000) { t_mag = millis(); magnet_ok = check_magnet(); }
}
