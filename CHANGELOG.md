# Changes

Versions are `v0.x.0`: experimental, anything may still change. Each one is a [release](https://github.com/villimikko/esp32-s3-elrs-receiver/releases) with
its source. The chips have separate folders; a version says which of them it changes. Numbers were measured indoors on one board unless stated otherwise.

## Not released yet

**Fixed**
- **All binding phrases on the classic ESP32, ESP32-C3 and ESP8266 too**, for receiving and for replies. Each chip's own decoder receives both kinds equally well on
  a PC. On the boards the classic ESP32 and the ESP32-C3 were checked with a phrase that already worked; a phrase of the other kind has not been tried
  with a real transmitter on any chip.
- **ESP32-C3: 244 instead of 196 packets/s at 250 Hz** with an ESP8285 transmitter module (246 sent). That module sends a packet 17 us late every 25 ms, and the
  decoder refused those. The ESP8266 code has the same change, not tried on the board.
- The ESP8266 version stays as a demonstration and is not developed further.

**Measured with this version** (one short run each, indoors, 23 December 2026)

| | 250 Hz, replying | 500 Hz, replying | Data replies confirmed |
|---|---:|---:|---|
| Classic ESP32 | 246/s | 463/s | 56 of 57, 33 of 33 |
| ESP32-C3, another room | 244/s | 489/s | 39 of 42, 30 of 32 |

500 Hz replies from the ESP32-C3 were on the air for the first time.

**Classic ESP32: steadier link**
- After a loss of 2.5 to 9 seconds the link is back in 0.05 to 0.4 s (before: 1 to 15 s). Tested by replacing recordings with noise on the board, 250 Hz only.
- Found again without any memory of the old link in 0.5 to 1.2 s (before: 1 to 15 s). The search mistook the start of a packet for its middle most of the time.
- 246 instead of 242 packets/s with a strong signal: the slots in which the transmitter listens are skipped. When packets are lost, the one after is no longer
  lost with them: with 30 % of the recordings replaced by noise, 181 instead of 140 packets/s.
- Noise can no longer become stick commands after a lost link, nor in the slots in which the transmitter listens.
- The search starts at the last good rate.

**Classic ESP32: weaker signals and Wi-Fi bursts**

| Signal-to-noise ratio for 50 % / 90 % of the packets, made-up signals on a PC | before | now |
|---|---:|---:|
| 250 Hz | -6.2 / -4.2 dB | -8.7 / -7.2 dB |
| 500 Hz | -3.4 / -1.3 dB | -5.3 / -3.3 dB |

- On the board, with a strong transmitter and noise added to the recordings (250 Hz, 246 sent): at -4.5 dB 129 → 234 packets/s, at -6.5 dB 24 → 179. With a
  Wi-Fi-like burst of 0.15 ms in every second packet 95 → 229. Strong signals as before, and decoding takes 0.8 instead of 3.1 ms per packet. No range test yet.
- How: the packet's time comes from its fixed chirp, both parts of a chirp are added in phase, short bursts are cleared, and errors are corrected. While packets are
  being lost at 250 Hz a packet is recorded in two parts, which adds most of its error correction; such a packet is known about 2 ms later.
- The receiver retunes to the transmitter's crystal. The module used here was about 140 kHz off.
- `TXWEAK 4` brings the old decoder back, `TXTWO 0` the single recording. 500 Hz was tested on a PC only.

**Cooler (ESP32-S3)**
- At 250 Hz the sensor inside the chip settled at 49 °C instead of 56 °C (same board, same place, 8 minutes per setting, same number of packets). The receiver is
  off between recordings, only half of each packet is recorded while the signal is strong, and Wi-Fi packets are no longer handled. At 500 Hz about 1 °C, short test only.
  The receiver's own noise did not change. `TXREST 0 100 0` turns the first two off.
- The signal strength and signal-to-noise figures sent to the radio come from the recorded packet; the chip's own meter was wrong after replies.

**Classic ESP32: outputs, cooler**
- CRSF or SBUS on GPIO19 and up to four servo outputs with failsafe, off as delivered (`TXSER`, `TXOUT`, see the README). A packet that differs much from the last one
  counts only when the next one agrees, so noise after a lost link does not move anything. Not tried with real servos or a flight controller.
- At 250 Hz the receiver is off 71 % of the time and core 0 sleeps 50 % of the time (before: 0 %), with the same number of packets. The temperature was not measured. `TXREST 0`
  and `TXNAP 0` turn this off.
- Signal strength and signal-to-noise come from the recorded packet, as on the ESP32-S3.

## v0.2.0 (23 December 2026): ESP32-S3 only

**Fixed**
- **All binding phrases work now.** With about half of them the LoRa modes received nothing, because ExpressLRS turns the signal around for those keys. Checked with
  generated signals, not yet with a real transmitter on such a phrase. **The classic ESP32, ESP32-C3 and ESP8266 versions still have this fault.**
- Noise can no longer become stick commands after a lost link: a single packet that fits by chance does not count.
- The battery voltage shown on the radio was made up. Now only real telemetry is sent.

**Better reception**
- 500 Hz: 496 of about 496 packets/s when only listening, 491 while replying, strong signal.
- Weak signals: more packets decoded at 250 Hz, slightly more at 500 Hz ([table](README.md#version-020-on-the-esp32-s3)).
- After a loss of 5 seconds the link is back in about 0.1 s (before: up to 5 s). After the transmitter restarts it is found again in 3 to 11 s.

**New**
- Serial port like an ordinary receiver: CRSF, SBUS, SUMD, DJI RS Pro, MAVLink, DisplayPort, HoTT sensors, GPS receiver in; telemetry back to the radio.
- Four servo outputs with failsafe, up to 16 channels, team race.
- Settings menu on the radio, binding from the radio, Wi-Fi page for the binding phrase and for updates, status LED, button.
- `TXAUTO 1`: answer the transmitter from every power-on. **Transmitting is still off until you turn it on.**

**Not tried yet:** a flight controller, real servos, a real bind packet, an update from a phone, any range test of this version.

## v0.1.0 (22 December 2026)

The version of the [video](https://youtu.be/-Q_I4WU8P2A): ten modes on the ESP32-S3, 250 and 500 Hz on the classic ESP32 and ESP32-C3, 250 Hz on the ESP8266, telemetry replies.
