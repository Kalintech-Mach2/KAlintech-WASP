// KAlintech OCELLUS 2 - finding the laser dot on the TSL1401 line.
// Plain C++, no Arduino calls, so it can be unit-tested on a laptop (tests/test_ocellus.py builds it).
#pragma once
#include <stdint.h>

namespace ocellus {

constexpr int NPIX = 128;
constexpr int ADC_MAX = 4095;

struct Dot {
    uint16_t centroid_q6;   // dot centre in pixels * 64 (0 = no valid dot)
    uint16_t peak;          // height of the dot above room light (ADC counts)
    bool saturated;         // the laser frame clipped: centre is less accurate
    uint8_t reason;         // why it was rejected (see below), 0 = ok
};

enum : uint8_t { OK = 0, WEAK = 1, TOO_WIDE = 2, TWO_DOTS = 3, AT_EDGE = 4 };

struct Params {
    int16_t min_peak = 60;      // counts above room light needed to trust a dot
    uint8_t max_width = 9;      // pixels above half height; wider = smeared/edge, not a dot
    uint8_t half_window = 4;    // pixels each side used for the centroid
    uint8_t second_ratio_pct = 60;  // another dot this strong (away from the first) = ambiguous
};

// laser-on minus (scaled) laser-off, clipped at 0
inline void diff_frame(const uint16_t* on, const uint16_t* off, int32_t off_scale_q8, int32_t* d) {
    for (int i = 0; i < NPIX; ++i) {
        int32_t v = int32_t(on[i]) - ((int32_t(off[i]) * off_scale_q8 + 128) >> 8);
        d[i] = v > 0 ? v : 0;
    }
}

// The dot finder proper, on a difference frame (or the sum of several: see Binner).
inline Dot find_dot_diff(const int32_t* d, bool saturated, const Params& p, int32_t min_peak) {
    int m = 0;
    for (int i = 1; i < NPIX; ++i) if (d[i] > d[m]) m = i;
    Dot out{0, uint16_t(d[m] > 0xFFFF ? 0xFFFF : d[m]), saturated, OK};
    if (d[m] < min_peak) { out.reason = WEAK; return out; }
    if (m == 0 || m == NPIX - 1) { out.reason = AT_EDGE; return out; }

    // width at half height
    int32_t half = d[m] / 2;
    int lo = m, hi = m;
    while (lo > 0 && d[lo - 1] >= half) --lo;
    while (hi < NPIX - 1 && d[hi + 1] >= half) ++hi;
    if (hi - lo + 1 > p.max_width) { out.reason = TOO_WIDE; return out; }

    // a second, separate dot (glass, mirror, beam split across an edge) makes the range ambiguous
    int32_t second = 0;
    for (int i = 0; i < NPIX; ++i)
        if ((i < lo - 2 || i > hi + 2) && d[i] > second) second = d[i];
    if (int64_t(second) * 100 > int64_t(d[m]) * p.second_ratio_pct) { out.reason = TWO_DOTS; return out; }

    // centroid over the window, counting only the part above 25 % of the peak (ignores the skirt)
    int32_t floor_v = d[m] / 4;
    int64_t sw = 0, swx = 0;
    int a = m - p.half_window < 0 ? 0 : m - p.half_window;
    int b = m + p.half_window > NPIX - 1 ? NPIX - 1 : m + p.half_window;
    for (int i = a; i <= b; ++i) {
        int32_t w = d[i] - floor_v;
        if (w > 0) { sw += w; swx += int64_t(w) * i; }
    }
    if (sw <= 0) { out.reason = WEAK; return out; }
    int64_t q6 = (swx * 64 + sw / 2) / sw;          // pixels * 64, rounded
    out.centroid_q6 = uint16_t(q6 < 1 ? 1 : q6);    // 0 is reserved for "no dot"
    return out;
}

// on  = frame integrated with the laser on, off = with it off (same exposure).
// Subtracting removes room light, lamps and windows - most of what an expensive optical filter does.
// off_scale_q8: (laser-on integration time / laser-off integration time) * 256, so room light
// cancels even if the two frames integrated for slightly different times.
inline Dot find_dot(const uint16_t* on, const uint16_t* off, const Params& p = Params(), int32_t off_scale_q8 = 256) {
    int32_t d[NPIX];
    diff_frame(on, off, off_scale_q8, d);
    int m = 0;
    for (int i = 1; i < NPIX; ++i) if (d[i] > d[m]) m = i;
    return find_dot_diff(d, on[m] >= ADC_MAX - 16, p, p.min_peak);
}

// RANGE BOOST. A far or dark target gives a dot too faint to trust in one frame. Adding N frames
// adds the dot N times but the noise only sqrt(N) times, so the threshold rises by sqrt(N) only.
// Signal falls with range^2, so 4 frames reach sqrt(sqrt(4)) = 1.41x further. Cost: 4 samples -> 1 point.
struct Binner {
    int32_t acc[NPIX];
    uint8_t n = 0;
    bool sat = false;
    int32_t angle_sum = 0;          // unwrapped, relative to the first sample (angle16 units)
    uint16_t angle_first = 0;

    void reset() { n = 0; sat = false; angle_sum = 0; }

    void add(const uint16_t* on, const uint16_t* off, int32_t off_scale_q8, uint16_t angle16) {
        int32_t d[NPIX];
        diff_frame(on, off, off_scale_q8, d);
        if (n == 0) { for (int i = 0; i < NPIX; ++i) acc[i] = 0; angle_first = angle16; }
        for (int i = 0; i < NPIX; ++i) { acc[i] += d[i]; if (on[i] >= ADC_MAX - 16) sat = true; }
        angle_sum += int16_t(uint16_t(angle16 - angle_first));    // wraps correctly through 0
        ++n;
    }

    Dot result(const Params& p) const {
        static const uint16_t SQRT_Q8[5] = {256, 256, 362, 443, 512};   // sqrt(n) * 256
        int32_t thr = (int32_t(p.min_peak) * SQRT_Q8[n > 4 ? 4 : n] + 128) >> 8;
        return find_dot_diff(acc, sat, p, thr);
    }

    uint16_t mean_angle() const { return uint16_t(angle_first + angle_sum / (n ? n : 1)); }
};

// CRC-8 (poly 0x07) for the serial packets. The host checks it and drops broken packets.
inline uint8_t crc8(const uint8_t* buf, int n, uint8_t crc = 0) {
    for (int i = 0; i < n; ++i) {
        crc ^= buf[i];
        for (int b = 0; b < 8; ++b) crc = (crc & 0x80) ? uint8_t((crc << 1) ^ 0x07) : uint8_t(crc << 1);
    }
    return crc;
}

}  // namespace ocellus
