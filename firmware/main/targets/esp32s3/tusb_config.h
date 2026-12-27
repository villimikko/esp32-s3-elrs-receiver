// SPDX-License-Identifier: GPL-3.0-or-later
// TinyUSB: one serial port (CDC) and one joystick (HID).
#pragma once
#define CFG_TUD_ENABLED        1
#define CFG_TUD_MAX_SPEED      OPT_MODE_FULL_SPEED
#define CFG_TUSB_OS            OPT_OS_FREERTOS
#define CFG_TUSB_DEBUG         0
#define CFG_TUD_ENDPOINT0_SIZE 64
#define CFG_TUD_CDC            1
#define CFG_TUD_CDC_RX_BUFSIZE 256
#define CFG_TUD_CDC_TX_BUFSIZE 1024
#define CFG_TUD_HID            1
#define CFG_TUD_HID_EP_BUFSIZE 32
