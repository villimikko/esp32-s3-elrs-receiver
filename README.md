# Bare ESP32 ExpressLRS receiver

**▶ Watch the video: ["We" Made an ESP32 Talk Back to ExpressLRS](https://youtu.be/-Q_I4WU8P2A)** (14 min)

Bare ESP32-S3, classic ESP32 and ESP32-C3 chips (and, as a demonstration, the ESP8266) working as **ExpressLRS 2.4 GHz receivers, with no LoRa chip**. They decode stock ELRS 4.0
control packets from raw samples of the chip's own Wi-Fi radio, follow the frequency hopping, and can **send
telemetry replies back** that a stock ELRS radio accepts. The ESP32-S3 does this in [ten 2.4 GHz modes](#all-modes-on-the-esp32-s3), from 50 Hz
to F1000, LoRa and FLRC; the classic ESP32 and the ESP32-C3 at 250 and 500 Hz.

> **Warning: an experiment that can damage your board.**
> - It drives the radio through **undocumented registers and test functions**, outside anything the chip maker describes or supports.
> - **The board runs hot.** The highest value seen with a heat camera was 104.9 °C on the surface of the ESP32-S3 board (camera board on, no
>   heatsink). The sensor inside the chip settled at 92 °C like that, and at 64 °C with a small heatsink and without the camera board. **Use a
>   heatsink and do not leave it running unattended.** `TXHEAT?` shows the chip temperature. It may damage the board.
> - **Output power, spectrum and unwanted emissions have not been measured.** You are responsible for following your local radio rules.
>   Transmitting is off until you send `TXON`. On the ESP32-S3, `TXAUTO 1` makes it answer your transmitter from every power-on.
> - **Not for flying**, and not for anything else that can hurt someone or break something when the link fails.

| Control packets/s from a stock RadioMaster Boxer | 250 Hz (234 sent) | 500 Hz (469 sent) | Telemetry |
|---|---:|---:|---|
| ESP32-S3, same room | 234 | 430 (468 when only listening) | yes |
| Classic ESP32, same room | 234 | 435 | yes |
| ESP32-C3, one floor away | 233 | 463 (listening) | yes, at 250 Hz |
| ESP8266, same room | 234 | not supported | yes, at 250 Hz |

Outdoors, ESP32-S3 with its stock antenna and the Boxer at 25 mW, 250 Hz, telemetry 1:16: **201 m, both directions, never lost** (one walk, clear view
from a small hill, close to a best case). [Details](#outdoors). Range has been measured at 250 Hz only.

Experimental bench firmware, not a flight or vehicle receiver. If you need a receiver, buy one with a Semtech chip: it is better in every way.
Not affiliated with ExpressLRS or Semtech. LoRa® is a registered trademark of Semtech Corporation, and parts of LoRa are covered by its patents. This project can't grant rights to them. This is a hobby experiment, not a product. If you hold rights and see a problem, please open an issue and it will be looked at first. Read
[Safety and law](#safety-and-law) first.

**Newest version: v0.3.2** (tested on the bench only; since v0.3.0 only the ESP32-S3 changed). [What changed](CHANGELOG.md) · [All versions](https://github.com/villimikko/esp32-s3-elrs-receiver/releases). The video shows v0.1.0.

## Results

### Version 0.3.0

24 December 2026, indoors, one board of each kind, short runs except where stated. The transmitter module sends 246 packets/s at 250 Hz and 496 at 500 Hz.

| Packets/s while replying | 250 Hz | 500 Hz | Data replies confirmed |
|---|---:|---:|---|
| ESP32-S3 | 245.5 (10 hours, no restart) | 485 | not counted |
| Classic ESP32 | 243 | 488 | 57 of 57, 34 of 35 |
| ESP32-C3, another room | 245 | 467 | 39 of 42, 31 of 32 |

Not tried with this version: range, a really weak transmitter, real servos or a flight controller. The list is in the [changes](CHANGELOG.md).

### Version 0.2.0 on the ESP32-S3

23 December 2026, one board, indoors, short runs (15 seconds to a minute), a stock ELRS 4.0 transmitter module. Except for these two versions, every table on this page was measured with v0.1.0 or earlier.

| | 250 Hz | 500 Hz |
|---|---:|---:|
| Packets/s, only listening (sent: 246 and 496) | 246 | 496 |
| Packets/s while replying | 243–246 | 491 |
| Link back after a loss of 5 s | 0.10–0.15 s | 0.10 s |
| Share received in artificial noise, before → v0.2.0 ¹ | -8 dB: 88 → 89 %<br>-8.5 dB: 77 → 87 %<br>-9 dB: 73 → 78 % | -4.5 dB: 94 → 95 %<br>-5.5 dB: 79 → 87 %<br>-6 dB: 63 → 65 % |

¹ Mean of two rounds, both versions in turn. "Before" is a development version from the same morning, not v0.1.0. Single readings varied by up to 30 points at the weakest level.

### Earlier measurements

Board: Seeed XIAO ESP32-S3 Sense (the camera version; the camera is not used), stock antenna. Transmitter: an ELRS
4.0 2.4 GHz module at 100 mW, 250 Hz mode (LoRa SF6, 812.5 kHz, coding rate 4/8, 80 hopping channels, telemetry 1:64).
One indoor bench; signal levels are the S3's uncalibrated RSSI.

| Test | Valid uplink packets/s (of about 246) | Data replies acknowledged |
|---|---:|---:|
| Next room, 1 hour | 237–238 in every 5-minute block, no restart | 96 % of 5507 |
| One floor up, RSSI about −76 dBm | 232 | 66 % of 1207 (78 % away from Wi-Fi channel 6) |
| Walk around the house (earlier build) | held through walls; lost at about 25 m through two block walls with a body in the way | |

After a reset it locked in 5–26 s (15 of 15 tries, Boxer in the same room); after a drop it locks again in about 0.6 s.

With a stock **RadioMaster Boxer** (ELRS 4.x, same room, telemetry 1:16), while replying:

| Rate | Uplink packets/s | Replies sent | Data replies acknowledged |
|---|---:|---:|---:|
| 250 Hz | 234 of 234 | 1129 of 1130 | 169 of 172 (72 seconds) |
| 500 Hz | 430 of 469 (468 when only listening) | 1869 of 1873 | 156 of 158 (one minute) |

It finds the mode by itself: it listens 5 to 13 seconds per mode and returns to the last good one after every other, so a restart takes seconds, a change to an unannounced mode up to about three minutes; `TXRATE n`
is quicker, see below. It follows the telemetry ratio and confirms uplink data. With Model Match on, it reads the radio's receiver number and reports a match after `MODEL n`; how the radio shows this has not been checked.

### All modes on the ESP32-S3

Bench results from 22 December 2026: indoors, strong signal, **short runs (6 to 30 seconds)**, one S3 board. They show that a mode works, not how
well it holds up over time or distance. The transmitter was a stock 2.4 GHz ELRS remote, for F1000 a RadioMaster Boxer, mostly one floor away. The numbers come
from a few successive versions of the code.

| Mode | Modulation | Packets/s received, of those sent (about) | Data replies confirmed by the transmitter |
|---|---|---:|---:|
| 50 Hz | LoRa SF8 | 43 of 50 ¹ | 24 of 25 |
| 100 Hz Full | LoRa SF7, 13 bytes | 97 of 100 ¹ | 22 of 22 |
| 150 Hz | LoRa SF7 | 144 of 150 ¹ | 35 of 39 |
| 250 Hz | LoRa SF6 | 246 of 250 ¹ | 31 of 36 |
| 333 Hz Full | LoRa SF5, 13 bytes | 322 of 330 | 19 of 21 |
| 500 Hz | LoRa SF5 | 460 of 500 ¹ | 30 of 34 |
| D250 | FLRC, each packet 4 times | 469 of 1000 ¹ ² | 36 of 39 |
| D500 | FLRC, each packet twice | 959 of 992 ² | 38 of 43 |
| F500 | FLRC | 456 of 500 ¹ | 30 of 32 |
| F1000 | FLRC | 887–903 of 937 | 86 of 91 |

¹ "Sent" is all slots per second, including the few telemetry slots in which the transmitter is silent. D250 and F500 were measured before the
FLRC decoder became faster, and not again since.<br>
² Copies included. How many *different* packets arrived was not counted.

- The packet rates are for listening only. Except at 250 Hz, each reply costs at least the packet before it. In F1000, answering every telemetry
  slot (1:16) left 594 packets/s.
- Not measured in the new modes: range, weak signals over the air, long runs.
- Full modes: all channels are used since v0.2.0; 8 channels checked at 333 Hz, 12 and 16 only on a PC.
- The code was cleaned up after these measurements. They have not been repeated with this version.

### Outdoors

One walk with the ESP32-S3 (22 December 2026), logged with a phone and GPS: 201 m out and back in 6 minutes. The radio stood on a tripod on a small hill,
with a clear view all the way; the board was carried at about chest height.

| Distance | Control packets/s (234 sent), mean | Data replies confirmed by the Boxer |
|---|---:|---:|
| 0–100 m | 233–234 | 433 of 480 (90 %) |
| 100–175 m | 232–234 | 266 of 366 (73 %) |
| 175–201 m | 233 | 116 of 303 (38 %) |

The lowest half second was 214 packets/s and the longest time without a confirmation 1 second. On an earlier walk on another route, with the radio
0.5 m above the ground and its antenna facing away, only 10 % of the replies were confirmed beyond 100 m. Place the radio well.

### Other chips


- **Classic ESP32** ([firmware-classic](firmware-classic)): also a working two-way link. 238 packets/s while replying, 444 of 450 data replies acknowledged in 5
  minutes (strong signal, remote one floor up). It cannot play IQ samples as far as we found, so it makes the LoRa chirps by
  stepping the PHY's tone generator in software. With the remote further away (about
  −76 dBm, 3.5 minutes each way): 228 packets/s and 311 of 325 replies acknowledged, against the S3's 239 and 309 of 343.
  Tested with a stock **RadioMaster Boxer** (ELRS 4.x, same room), which shows the telemetry on its screen:

  | Rate, telemetry ratio | Uplink packets/s while replying | Data replies acknowledged |
  |---|---:|---:|
  | 250 Hz, 1:16 | 234 of 234 sent | 419 of 426 (72 seconds) |
  | 500 Hz, 1:16 | 435 of 469 sent | 420 of 433 (one minute, no failed replies) |

  It finds the rate (250 or 500 Hz) by itself, follows the telemetry ratio and confirms uplink data, so the radio's ELRS Lua
  script works normally. Model Match (`MODEL n`) is written but not tested on the classic.
  The classic sends demo telemetry: a moving battery voltage and a flight mode text.
- **ESP8266EX** ([firmware-esp8266](firmware-esp8266)), **a demonstration that gets no more work or tests**; one core at 160 MHz without floating point: **a two-way link at 250 Hz**. While
  replying for one minute it received 234 packets/s, sent 890 of 891 planned replies, and the Boxer confirmed 324 of 344 data replies. Listening for one minute it decoded 13958 of
  about 13959 packets from the same Boxer (250 Hz), with no bad CRC. A measuring unit in its radio adds up samples in hardware, which
  leaves 1.25 MS/s to process; an integer decoder needs 1.9 of the 4 ms per packet. It reads only the 64 data bits, not the error
  correction, and interrupts are off while it follows the link: a demonstration, not a usable receiver.
  Replies come from the PHY's tone generator, stepped in software as on the classic ESP32, at the weakest setting. The Wi-Fi library leaves different
  transmit gains behind, so the gain is set and read back before each reply. The correction that keeps the carrier leak low was measured on one board;
  another board may leak more. Weak signals are not tested.
- **ESP32-C3** ([firmware-c3](firmware-c3)), one RISC-V core at 160 MHz without floating point: receives at 250 and 500 Hz, and **answers at
  250 Hz**. Same Boxer, one floor away, one minute each: 233 of 234 packets/s at 250 Hz, also while replying (telemetry 1:16; 903 of 903
  replies sent, 328 of 350 data replies confirmed), and 463 of 469 at 500 Hz while listening. It uses the same kind of integer
  decoder as the ESP8266 (data symbols only), and repairs some packets by trying the second-best value of the least certain symbols.
  The packet before a reply is recorded into a second memory bank and decoded after the reply. Reusing each channel's PLL capacitor code cut a
  hop from 0.6 to 0.07 ms. After locking it measures the
  transmitter's frequency offset again from the down- and up-chirps; a rough first value cost up to 10 % of the packets. (All of this was v0.1.0. Since v0.3.0
  it has a new decoder with error correction and works as a receiver without a time limit, see [below](#build-and-use).)

## How it works

1. **Capture.** [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) reads raw IQ samples from the Wi-Fi receiver through
   an undocumented debug path. We record the data part of every packet (1.93 ms, 22 symbols) into two SRAM banks in
   turn, tuned a quarter of the sample rate off the channel so the DC spike stays out of the way.
2. **Follow the hops.** The binding phrase gives the same UID, hop sequence and CRC seed as ExpressLRS. SYNC packets
   give the position in the sequence; the radio is retuned before each hop without a full recalibration. The S3 reuses each
   channel's PLL capacitor code and checks the lock (0.1 ms instead of 0.7, sometimes 3 ms).
3. **Demodulate.** Core 0 filters the first half of the packet while the second half is still recording; core 1
   finishes, de-chirps and decodes. The filters use the S3's PIE vector instructions.
4. **Decode.** ELRS uses Semtech's long interleaver with an (8,4) code. Every symbol becomes soft bits; if the CRC
   still fails, the least certain nibbles are retried. A result must pass the 14-bit CRC and give plausible stick values.
5. **Reply.** At 250 Hz the packet before a reply is recorded first and decoded after it, so no uplink packet is lost. The S3 replies only if
   the PLL reports that it is in range. In the telemetry slot the S3 plays LoRa chirps from SRAM through the Wi-Fi transmitter's
   DAC on the right hop channel. It sends link statistics and the telemetry that comes in on the serial port.
6. **The other modes** (S3). Core 0 filters the samples while they arrive and core 1 decodes along; at the faster rates the next packet is recorded
   while the last one is decoded. FLRC bits are read by comparing samples two bits apart, which needs no phase; undamaged packets are decoded directly,
   damaged ones with a soft Viterbi search.

### Demo note

The battery value the ESP32-S3 sent in the video (8.4 V, 77 %) was a **placeholder, not a measurement**. It is off now unless you ask for it (`TXDEMO 1`). The text seen in the video was sent the same way, as
a CRSF flight mode frame (type 0x21) in the data replies; that demo is not part of this firmware. To send your own values, change `data_demo()` in
[crsf_frame.h](firmware/main/targets/esp32/crsf_frame.h): it fills the next frame, of up to 60 bytes, and the rest of the code cuts it into pieces,
sends them and waits for the transmitter's confirmations.

## Build and use

Needs [ESP-IDF](https://github.com/espressif/esp-idf) 6.2 (tested at commit 25fe69f9) and Python with pyserial for the tools.

```
idf.py -C firmware set-target esp32s3 build
idf.py -C firmware -p /dev/ttyACM0 flash
```

- **Bind** on the USB serial port: `BIND <your binding phrase>`, then reset the board. `BIND -` clears it. Or use the
  Wi-Fi page, see [below](#serial-port-and-settings-esp32-s3).
- It starts receiving at every boot, **with transmit off**. `TXON` turns telemetry replies on until the next reset, `TXAUTO 1` from every power-on (stored; `TXAUTO 0` undoes it).
- Status: `TXN?` (packets, replies and acknowledgements), `TXACQ?` (lock), `TXHEAT?` (chip temperature).
- `TXRATE n` stays at one mode, `TXRATE 0` searches again. n is the ExpressLRS number: 21 = 50 Hz, 23 = 100 Hz Full, 24 = 150 Hz, 27 = 250 Hz,
  28 = 333 Hz Full, 29 = 500 Hz, 30 = D250, 31 = D500, 32 = F500, 33 = F1000.
- `python3 tools/soak.py OUT.txt MINUTES` logs a long run; `python3 tools/ctl.py "CMD"` sends commands (Linux port names).

- `tests/run.sh` checks the decoders on a PC with generated signals (needs only gcc).

> v0.2.0 and older: about half of all binding phrases do not work on the classic ESP32, ESP32-C3 and ESP8266. Fixed in v0.3.0; checked with generated signals and
> builds, not yet with a real transmitter on such a phrase.

**Classic ESP32** (original dual-core chip, 4 MB flash, USB serial at 2 Mbaud):

```
idf.py -C firmware-classic set-target esp32 build
idf.py -C firmware-classic -p /dev/ttyUSB0 flash
```

Without a stored binding it opens a Wi-Fi setup page (network `ELRS-SDR-…`, password `expresslrs`, http://192.168.4.1). `BIND`,
`TXON` and `TXOFF` work as above; status is `TXN?`. `python3 tools/classic.py "CMD"` sends commands.

Control outputs, off as delivered and stored once set: `TXSER 0` CRSF, 1 inverted CRSF, 2 SBUS, 3 inverted SBUS on GPIO19 (output only), `TXSER -1` off.
Up to four servo outputs on GPIO 4, 21, 22, 23, 25, 26, 27, 32 or 33: `TXOUT n gpio channel failsafe_us [reverse] [needs_arm]`, for example
`TXOUT 1 25 1 1500 0 0`; `TXOUT n 0` turns one off, `TXOUT?` shows them. failsafe_us 0: no pulses. An output waits for the arm switch (channel 5, off once, then on) unless
the last number is 0. Failsafe 0.4 s after the last packet (`TXOUTFS`, 100 to 450 ms). Checked on the board by reading its own pins, not with real servos or a flight controller.

**ESP32-C3** (its own USB port):

```
idf.py -C firmware-c3 set-target esp32c3 build
idf.py -C firmware-c3 -p /dev/ttyACM0 flash
```

`BIND <your binding phrase>` stores the binding. From then on it works as a receiver from power-on: it finds 250 or 500 Hz by itself and comes back after a loss.
`RUN?` shows the link and `TXSERCH?` the channels while it runs; any other command stops it, and it goes on 10 seconds after the last one (`STOP`: not until `RUN`
or the next power-on). `TXSER 0` puts CRSF (420000 baud), `TXSER 2` SBUS on GPIO4, `TXSER -1` nothing (the default). Nothing comes out before the transmitter's
first SYNC packet, which can take 5 seconds, nor when packets stop. The output was tested only with the chip listening to itself, not with a flight controller.
`LINK 60 250` or `LINK 60 500` listens for 60 seconds at one rate and then prints the packet counts, for comparisons. `TXON` before `LINK` turns telemetry replies on (off at boot); 500 Hz replies were tested on the air twice,
for 15 seconds each. A hardware watchdog restarts the chip if a reply hangs.

`SCAN 100` shows how busy the 2.4 GHz band is; `python3 tools/scan.py` draws it live.

**ESP8266** (demonstration only, no longer developed; 4 MB flash, USB serial at 921600 baud). Needs the Arduino ESP8266 core 3.1.2; arduino-cli example:

```
arduino-cli compile -b esp8266:esp8266:generic:xtal=160,eesz=4M,ip=lm2f firmware-esp8266
arduino-cli upload  -b esp8266:esp8266:generic:xtal=160,eesz=4M,ip=lm2f -p /dev/ttyUSB0 firmware-esp8266
```

`BIND <your binding phrase>` stores the binding, `RUN 60` listens for 60 seconds and prints the packet counts and the last stick
positions, `BIND -` forgets the binding. `TXON` before `RUN` turns telemetry replies on for that one run (at most 60 seconds). The sampling speed depends on the compiled loop, so `RUN` checks it first and
reports an error if it is off.

## Serial port and settings (ESP32-S3)

Like an ordinary receiver, on the XIAO's pads D6 (out) and D7 (in): `TXSER 0` CRSF, 1 inverted CRSF, 2 SBUS, 3 inverted SBUS, 4 SUMD,
5 DJI RS Pro, 6 HoTT sensors (one wire on D6), 7 MAVLink, 8 DisplayPort, 9 GPS receiver in, `TXSER -1` off (as delivered). Telemetry that comes in goes to the radio.
The same settings, servo outputs, team race and binding are in the radio's ELRS script under the other devices, once replies are on (`TXON` or `TXAUTO 1`).
If no transmitter is heard for 60 seconds after power-on (as ELRS does), the Wi-Fi page opens by itself (`TXSERWIFI seconds`, 0: never); not after a link has been there.
BOOT button: 1 to 4 s bind mode, longer: Wi-Fi page for the binding phrase and, with `partitions_ota.csv`, program updates. Not yet tried: a flight controller, real servos, a real bind packet, an update from a phone.

### USB joystick (ESP32-S3)

`TXJOY 1` makes the board appear as a **joystick and a serial port** at the same time, for example for a simulator. It is stored and restarts the board; `TXJOY 0` goes back to the serial port only
(as delivered). The serial port takes the same commands as before, but the computer sees a new device, so it gets **another port name** (another COM number on Windows).

- Channels 1 to 8 are the axes X, Y, Z, Rx, Ry, Rz and two sliders (0 to 2047), channels 9 to 16 the buttons 1 to 8.
- When the link is lost: sticks to the middle, channel 3 (throttle) and channel 5 (arm) down, the others stay.
- `TXJOY?` shows the state and the values.
- **Flashing** with the joystick on: send `TXBOOT` (or open and close the port at 1200 baud). The board then waits in its boot loader under its usual port name; flash it there as always.
  Holding BOOT while plugging in also works. `idf.py flash` cannot restart the board by itself through the joystick's port.
- The Wi-Fi page always uses the usual port, so the joystick is gone while it is open. It does not open by itself while a computer is connected to the joystick; `SETUP` or the BOOT button still open it.

The first build downloads [TinyUSB](https://github.com/hathach/tinyusb) (MIT) with ESP-IDF's component manager.

## Safety and law

- **Transmitting (`TXON`) is your responsibility.** Raw IQ playback is outside the radio's documented operating modes;
  output power, unwanted emissions and regulatory compliance were **not** measured or established. Use it only where
  that is legal for you.
- **Heat:** use a heatsink and stay with it, see the warning at the top.
- **Never for flight, vehicles or anything safety-critical.** No failsafe, no diversity, one bench.
- Use only your own transmitter and binding phrase, and not at the same time as a real receiver bound to it.

## Credits and earlier work

- [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) (GPL-3.0-or-later): raw IQ capture; `firmware/` is based on it.
  [eSpDR](https://github.com/h0m3us3r/eSpDR) by h0m3us3r first disclosed S3 IQ capture.
- [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) (GPL-3.0): the protocol.
- [LoRa-Long-Interleaver](https://github.com/lvttt/LoRa-Long-Interleaver) and [gr-lora_sdr](https://github.com/tapparelj/gr-lora_sdr): LoRa decoding references.
- [esp32-iq-tx](https://github.com/whstudio123/esp32-iq-tx) and [esp32-sdr-trx](https://github.com/jochenhammes/esp32-sdr-trx/tree/research/iq-tx): S3 and C3 transmit setup and timing.
- [esp32-classic-zigbee](https://github.com/Bezouro/esp32-classic-zigbee): stepping the classic ESP32's tone generator to modulate; our classic transmitter uses the same technique, as does [ESP-AnalogRadio](https://github.com/kaboom748/ESP-AnalogRadio).
- [ESP-AnalogRadio](https://github.com/kaboom748/ESP-AnalogRadio) (GPL-3.0) and [ESP8266_2.4GHz_SSB_TRX](https://github.com/SP8ESA/ESP8266_2.4GHz_SSB_TRX) (MIT): raw samples, tuning, gain and tone transmit on the ESP8266.
- [esp-dsp](https://github.com/espressif/esp-dsp) (Apache-2.0): included component.
- Earlier LoRa without a LoRa chip: [LORA32](https://github.com/lozaning/LORA32) (LoRa-style messaging on the S3's
  Wi-Fi radio, own framing), [zsdr](https://github.com/cyber-murmel/zsdr) (ESP32-S3 talking both ways with an SX1280),
  [CrossPad SDR](https://github.com/CrossPad/crosspad-sdr), [ESPsoup](https://github.com/pit711/ESPsoup) (detects
  ELRS), [LoLRa](https://github.com/cnlohr/lolra) (900 MHz from MCU peripherals), [Wi-Lo](https://arxiv.org/abs/2105.04998)
  (LoRa from Wi-Fi cards).
- **Receive on the ESP32-S3 was published before us:** [elrs-s3](https://github.com/jsky2530/elrs-s3) (18 December 2026) is an
  independent ExpressLRS receiver on the S3's own radio (ELRS 3.3.1, 50 Hz, PWM outputs, no telemetry yet).
  [ChiplessLRS](https://github.com/HoarderSam/ChiplessLRS) by Hoarder Sam (22 December 2026) receives ELRS 3.x at 250 Hz on the same chip and drives
  six servos; watch [his video](https://www.youtube.com/watch?v=8ECmnNXgV04).
  [esp32-bare-lora](https://github.com/offcats/esp32-bare-lora) sends and receives LoRa-style frames between two S3 boards.
- What we have not found elsewhere (searched 22 December 2026): telemetry replies from a bare ESP32 that a stock ELRS
  transmitter accepts, and a two-way ELRS link on the classic ESP32, the ESP32-C3 or the ESP8266. Corrections are welcome.
  See [firmware/NOTICE](firmware/NOTICE) for details.

## How this was made

A hobby project developed with AI help. **Claude Opus 5.5** (Anthropic, Claude Code) wrote most of the code and ran
the bench tests; **Opus 5.6** did the classic ESP32 link, 500 Hz, the ESP8266 and C3 links. Reviews came from **GPT-6.3 Astra** (OpenAI), **Gemini 4 Neon** (Google), **DeepSeek V4 Pro** and
**DeepSeek Flash 4.1 (1214)**. Disputed points were settled by measurement.

## License

GPL-3.0, see [LICENSE](LICENSE), the NOTICE file in each firmware folder, such as [firmware/NOTICE](firmware/NOTICE) and [firmware-esp8266/NOTICE](firmware-esp8266/NOTICE). esp-dsp keeps its Apache-2.0 license.
