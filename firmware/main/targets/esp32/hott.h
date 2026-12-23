// SPDX-License-Identifier: GPL-3.0-or-later
// Graupner HoTT sensors to CRSF telemetry. Frame layout and scales as in ExpressLRS' SerialHoTT_TLM. Also builds on a PC (tests/).
// The bus: one wire, 19200 baud. The receiver asks (0x80, device number), the sensor answers with 45 bytes: 0x7C, device, ..., 0x7D, sum.
#pragma once
#include "serial_frames.h"
enum { HOTT_GPS, HOTT_EAM, HOTT_GAM, HOTT_ESC, HOTT_VARIO, HOTT_DEVICES, HOTT_FRAMES=8 };
static const uint8_t hott_id[HOTT_DEVICES] = {0x8A, 0x8E, 0x8D, 0x8C, 0x89};
typedef struct { uint8_t b[45]; int n; uint8_t d[HOTT_DEVICES][45]; bool present[HOTT_DEVICES]; } hott_t;
static int hott_byte(hott_t *h, uint8_t in) {          // returns the device's place in hott_id when a valid answer is complete, else -1
    if (h->n == 45) { memmove(h->b, h->b + 1, 44); h->n = 44; }
    h->b[h->n++] = in; if (h->n < 45 || h->b[0] != 0x7C || h->b[43] != 0x7D) return -1;
    uint8_t sum = 0; for (int k = 0; k < 44; k++) sum += h->b[k];
    if (sum != h->b[44]) return -1;
    for (int k = 0; k < HOTT_DEVICES; k++) if (h->b[1] == hott_id[k]) { memcpy(h->d[k], h->b, 45); h->present[k] = true; h->n = 0; return k; }
    return -1;
}
static int hott_16(const uint8_t *d, int at) { return d[at] | d[at + 1] << 8; }
static uint8_t *hott_put(uint8_t *p, int32_t v, int bytes) { while (bytes--) *p++ = (uint8_t)((uint32_t)v >> (8 * bytes)); return p; }
static int32_t hott_angle(const uint8_t *d) { const int dm = hott_16(d, 1); const int32_t v = dm / 100 * 10000000 + (int32_t)((int64_t)(dm % 100 * 10000 + hott_16(d, 3)) * 1000 / 60); return d[0] ? -v : v; }
// Telemetry frame number k (0 to HOTT_FRAMES-1) from the newest answers; returns its length, 0 if no sensor has those values.
static int hott_frame(const hott_t *h, int k, uint8_t *out) {
    const uint8_t *const gps = h->d[HOTT_GPS], *const eam = h->d[HOTT_EAM], *const gam = h->d[HOTT_GAM], *const esc = h->d[HOTT_ESC], *const var = h->d[HOTT_VARIO];
    const bool g = h->present[HOTT_GPS], v = h->present[HOTT_VARIO];
    const int use = h->present[HOTT_EAM] ? HOTT_EAM : h->present[HOTT_GAM] ? HOTT_GAM : h->present[HOTT_ESC] ? HOTT_ESC : -1;       // one source for the electric values
    const bool E = use == HOTT_EAM, G = use == HOTT_GAM, turbine = use == HOTT_ESC && esc[42] == 0xC8;
    uint8_t b[40], *p = b; int type = 0;
    if (k == 0 && (v || g || E || h->present[HOTT_GAM])) {     // height, 500 = 0 m; climb, 30000 = 0
        const uint8_t *d = v ? var : g ? gps : E ? eam : gam; type = 0x09;
        p = hott_put(p, hott_16(d, v ? 5 : g ? 21 : E ? 26 : 23) * 10 + 5000, 2); p = hott_put(p, hott_16(d, v ? 11 : g ? 23 : E ? 34 : 25) - 30000, 2);
    } else if (k == 1 && g) {
        type = 0x02; p = hott_put(p, hott_angle(gps + 9), 4); p = hott_put(p, hott_angle(gps + 14), 4); p = hott_put(p, hott_16(gps, 7) * 10, 2);
        p = hott_put(p, gps[6] * 200, 2); p = hott_put(p, hott_16(gps, 36) + 1000, 2); *p++ = gps[26];
    } else if (use < 0) return 0;
    else if (k == 2) {
        type = 0x08; p = hott_put(p, E ? hott_16(eam, 30) : G ? hott_16(gam, 30) : hott_16(esc, 6), 2); p = hott_put(p, E ? hott_16(eam, 28) : G ? hott_16(gam, 28) : hott_16(esc, 14), 2);
        p = hott_put(p, 10 * (E ? hott_16(eam, 32) : G ? hott_16(gam, 32) : hott_16(esc, 10)), 3); *p++ = G ? gam[18] : 0;
    } else if (k == 3) {
        type = 0x0C; *p++ = (uint8_t)use; p = hott_put(p, 10 * (E ? hott_16(eam, 37) : G ? hott_16(gam, 21) : hott_16(esc, 18)), 3);
        if (!E) p = hott_put(p, 10 * (G ? hott_16(gam, 38) : hott_16(esc, 20)), 3);
        if (turbine) { p = hott_put(p, esc[34] | esc[35] << 8, 3); p = hott_put(p, hott_16(esc, 32), 3); }        // fuel, fuel flow
    } else if (k == 4) {
        static const uint8_t from[5] = {12, 34, 22, 40, 37}; type = 0x0D; *p++ = (uint8_t)use;
        if (E || G) { const uint8_t *t = E ? eam + 24 : gam + 16; p = hott_put(p, (t[0] - 20) * 10, 2); p = hott_put(p, (t[1] - 20) * 10, 2); }
        else for (int i = 0; i < 5; i++) p = hott_put(p, (esc[from[i]] - 20) * 10, 2);
        if (turbine) { p = hott_put(p, esc[29] * 10, 2); p = hott_put(p, (int8_t)esc[41] * 10, 2); }
    } else if (k == 5 && (E || G)) { type = 0x0E; *p++ = (uint8_t)use; for (int i = 0; i < (E ? 14 : 6); i++) p = hott_put(p, (E ? eam : gam)[6 + i] * 20, 2); }        // cells, mV
    else if (k == 6) {
        type = 0x0E; *p++ = (uint8_t)(128 + use);
        if (E || G) { const uint8_t *d = E ? eam + 20 : gam + 12; p = hott_put(p, hott_16(d, 0) * 100, 2); p = hott_put(p, hott_16(d, 2) * 100, 2); p = hott_put(p, hott_16(E ? eam : gam, 30) * 100, 2); }
        else { p = hott_put(p, hott_16(esc, 6) * 100, 2); p = hott_put(p, esc[30] * 100, 2); }
    } else if (k == 7) { type = 0x0A; p = hott_put(p, E ? hott_16(eam, 41) * 10 : G ? hott_16(gam, 34) * 20 : hott_16(esc, 24) * 10, 2); }
    return type ? frame_crsf((uint8_t)type, b, (int)(p - b), out) : 0;
}
