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
- **ESP32-C3: a new decoder for following the link** (`c3fine.h`). It uses the whole packet with error correction instead of only the half with the message bits, sets its
  filter to each packet's exact time, removes the receiver's constant offset (often stronger than its noise) and sets the gain itself. On a PC with noise it needs 8 to 9 dB
  less signal than before for half of the packets, at 250 and 500 Hz, and it corrects packets that lose up to four symbols to a Wi-Fi burst.
- **ESP32-C3: some links were bad from start to end** (187 packets/s, sometimes 136): the measured frequency offset could end up 50 kHz wrong when the first packet
  heard was one of the late ones. Fixed; measuring the offset no longer costs packets either.
- **The ESP32-C3 works as a receiver** and no longer only for a set time: starts at power-on, finds 250 or 500 Hz, follows a change of rate, comes back after a
  loss, gives channels with a failsafe and CRSF or SBUS on GPIO4 (off by default), restarts if it hangs. First packet of the link after 0.06 to 1.7 s, mostly
  0.2 s (before: 0.5 to 7 s). 500 Hz and the change of rate only on a PC so far.
- **ESP32-C3: finding a strong transmitter.** Sampling at 16 MS/s, the chip also hears a strong transmitter 16 channels away, with nothing odd about the
  packet, and then looked for the next ones in the wrong places. On the bench a third to a half of all searches began with such a ghost. Those channels are
  tried too now.
- **ESP32-C3: a scanner for the 2.4 GHz band** (`SCAN`, and `tools/scan.py` for a live picture on a computer).
- The ESP8266 version stays as a demonstration and is not developed further.

**Measured with this version** (one short run each, indoors, 23 December 2026)

| | 250 Hz, replying | 500 Hz, replying | Data replies confirmed |
|---|---:|---:|---|
| Classic ESP32 | 246/s | 463/s | 56 of 57, 33 of 33 |
| ESP32-C3, another room | 244/s | 489/s | 39 of 42, 30 of 32 |

500 Hz replies from the ESP32-C3 were on the air for the first time.

**Cooler (ESP32-S3)**
- At 250 Hz the sensor inside the chip settled at 49 °C instead of 56 °C (same board, same place, 8 minutes per setting, same number of packets). The receiver is
  off between recordings, only half of each packet is recorded while the signal is strong, and Wi-Fi packets are no longer handled. At 500 Hz about 1 °C, short test only.
  The receiver's own noise did not change. `TXREST 0 100 0` turns the first two off.
- The signal strength and signal-to-noise figures sent to the radio come from the recorded packet; the chip's own meter was wrong after replies.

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
