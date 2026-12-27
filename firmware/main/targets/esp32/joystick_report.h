// SPDX-License-Identifier: GPL-3.0-or-later
// The USB joystick's report (usb_joystick.c): channels 1 to 8 as axes, 9 to 16 as buttons. Also builds on a PC (tests/).
#pragma once
#include "channels.h"
#include "../esp32s3/usb_joystick.h"
// Channels in CRSF units: 172 to 1811 becomes 0 to 2047, the middle (992) 1024. A button is pressed above the middle.
// lost: no packets any more. Sticks to the middle, throttle (channel 3) down, channel 5 (arm) off and its copy, button 6, too; the others stay.
static joy_report_t joy_report(const uint16_t ch[CHANNELS], bool lost) {
    joy_report_t r = {0};
    for (int k = 0; k < CHANNELS; k++) {
        int v = ch[k]; if (lost && (k < 5 || k == 13)) v = k == 2 || k > 3 ? 172 : 992;
        if (k >= JOY_AXES) { if (v > 1100) r.buttons |= (uint8_t)(1 << (k - JOY_AXES)); continue; }
        v = scale_to(v, 172, 1811, 0, JOY_MAX); r.axis[k] = (uint16_t)(v < 0 ? 0 : v > JOY_MAX ? JOY_MAX : v);
    }
    return r;
}
