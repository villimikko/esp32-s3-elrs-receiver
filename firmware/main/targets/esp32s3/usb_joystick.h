// SPDX-License-Identifier: GPL-3.0-or-later
// USB as a serial port and a joystick at once (TXJOY 1). The chip's built-in USB Serial/JTAG unit can only be a serial port, so this uses the other USB unit
// (OTG) with TinyUSB. Both share the same two pins: only one of them is connected at a time.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
enum { JOY_AXES = 8, JOY_MAX = 2047 };
typedef struct __attribute__((packed)) { uint16_t axis[JOY_AXES]; uint8_t buttons; } joy_report_t;
extern bool usb_joy_on;                                  // running; otherwise USB is the Serial/JTAG unit
bool usb_joy_wanted(void);                               // the stored setting
bool usb_joy_store(bool on);
void usb_joy_start(void);
bool usb_joy_send(const joy_report_t *r);                // false: try again later. The same values are not sent twice
bool usb_joy_known(void);                                // the host has the last values (not after it was connected anew)
bool usb_joy_connected(void);                            // running, and a computer has set it up (also while that sleeps)
int usb_joy_text(char *h, size_t size);
void usb_joy_bootloader(void);                           // restarts into the chip's own loader, for flashing
// The serial port. None of these wait.
int usb_joy_available(void);
int usb_joy_read(void *data, size_t size);
int usb_joy_write(const void *data, size_t size);
