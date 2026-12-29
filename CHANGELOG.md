# Changes

Versions are `v0.x.y`: experimental, anything may still change (y: a small fix). Each one is a [release](https://github.com/villimikko/esp32-s3-elrs-receiver/releases) with
its source. The chips have separate folders; a version says which of them it changes. Numbers were measured indoors on one board unless stated otherwise.

## v0.3.3 (29 December 2026): a wrong packet can no longer arm the ESP32-S3

Only the ESP32-S3 changes. The fault is also in v0.3.2: **update the ESP32-S3 if you use its outputs or serial port.** Still an experiment, not for flight or vehicles.

- **ESP32-S3: one wrong packet could switch arm on and move the outputs, until the next good packet.** Now and then a damaged packet passes the 14 bit checksum. [Cachaza](https://github.com/Cachaza/esp32-s3-elrs-tx/blob/main/docs/incident.md)
  saw it once: arm on and throttle up for about 4 ms. A change of the arm switch or a jump of the sticks now counts only when the next packet says the same, as on the classic ESP32 already. It comes one packet
  later for that; at 50 Hz with telemetry 1:2 a very fast stick can wait up to 6 packets (0.24 s). Wrong values on channels 9 to 16 in the 16 channel mode are not caught. That packet is now one of the PC tests.

## v0.3.2 (24 December 2026): the ESP32-S3 no longer loses 7 % of the packets

Only a build setting of the ESP32-S3 changes. Tested on the bench only.

- **ESP32-S3: v0.3.1 lost about 7 % of the packets when built from this repository** (about 230 instead of 246 packets/s at 250 Hz; v0.3.0 has the same setting, not measured): the settings gave the chip a 16 KB
  instruction cache, while the bench tests had run with 32 KB. Now the settings say 32 KB. If you have built before, delete `firmware/sdkconfig` first, or the old setting stays.

## v0.3.1 (24 December 2026): the ESP32-S3 finds the transmitter faster

Only the ESP32-S3 changes. Tested on the bench only, like v0.3.0.

- **ESP32-S3: finds the transmitter faster.** From nothing in 0.47 s on average and at most 1.1 s at 250 Hz (before: 1.29 and 3.4 s), in 0.26 s and at most 0.35 s at 500 Hz
  (20 and 14 tries, strong signal). The search took the start of a packet for its middle in most cases, the same fault as in the classic ESP32 before v0.3.0; false starts
  per lock went from 6.4 to none. 50, 100, 150 and 333 Hz and the FLRC modes search in another way and are unchanged.

## v0.3.0 (24 December 2026): cooler ESP32-S3, much better classic ESP32 and ESP32-C3

**Tested on the bench only.** Everything below was measured indoors on one board of each kind, mostly in short runs. It looks good there, but these have **not** been tried:

- a real servo, motor or flight controller on any chip
- range outdoors with this version (the 201 m walk was v0.1.0 on the ESP32-S3)
- the new weak-signal decoders of the classic ESP32 and the ESP32-C3 with a really weak transmitter (made-up signals and added noise only)
- a real transmitter with the other kind of binding phrase on the classic ESP32 and the ESP32-C3 (made-up signals only)
- hours of running on the classic ESP32 and the ESP32-C3

If something got worse for you: [v0.2.0](https://github.com/villimikko/esp32-s3-elrs-receiver/releases/tag/v0.2.0) is still there, and please open an issue. As before: an
experiment, not for flying.

**ESP8266: no more work on it.** It was nice to see that it runs at all. The code stays here as a demonstration, but it gets no more development or tests. This version contains
two changes for it (all binding phrases, late packets) that were never tried on the board.

**Measured with this version**, 24 December 2026, an ESP8285 transmitter module that sends 246 and 496 packets/s

| | 250 Hz, listening | 250 Hz, replying | 500 Hz, listening | 500 Hz, replying | Data replies confirmed |
|---|---:|---:|---:|---:|---|
| ESP32-S3 | - | 245.5/s for 10 hours | - | 485/s | not counted |
| Classic ESP32 | 246/s | 243/s | 488-492/s | 488/s | 57 of 57, 34 of 35 |
| ESP32-C3, another room | 246/s | 245/s | 495/s | 467/s | 39 of 42, 31 of 32 |

The ESP32-S3's 10 hours were without a restart; no minute was below 244.9 packets/s.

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
  0.2 s (before: 0.5 to 7 s). The change of rate was tested on a PC only. The old test command `LINK` can still need up to 15 s to find the transmitter.
- **ESP32-C3: finding a strong transmitter.** Sampling at 16 MS/s, the chip also hears a strong transmitter 16 channels away, with nothing odd about the
  packet, and then looked for the next ones in the wrong places. On the bench a third to a half of all searches began with such a ghost. Those channels are
  tried too now.
- **ESP32-C3: a scanner for the 2.4 GHz band** (`SCAN`, and `tools/scan.py` for a live picture on a computer).

**Classic ESP32: steadier link**
- After a loss of 2.5 to 9 seconds the link is back in 0.05 to 0.4 s (before: 1 to 15 s). Tested by replacing recordings with noise on the board, 250 Hz only.
- Found again without any memory of the old link in 0.5 to 1.2 s (before: 1 to 15 s). The search mistook the start of a packet for its middle most of the time.
- 246 instead of 242 packets/s with a strong signal: the slots in which the transmitter listens are skipped. When packets are lost, the one after is no longer
  lost with them: with 30 % of the recordings replaced by noise, 181 instead of 140 packets/s.
- Noise hardly ever passes for a stick command any more, neither after a lost link nor in the slots in which the transmitter listens: right after a loss 5 of 30000
  made-up noise recordings passed the checksum, and the outputs have a second check of their own.
- The search starts at the last good rate.

**Classic ESP32: 500 Hz**
- 488 to 492 of 496 packets/s instead of 463, also while replying: it retunes only when the channel changes, and core 1 does that while core 0 is still busy with the last
  packet.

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
- `TXWEAK 4` brings the old decoder back, `TXTWO 0` the single recording.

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
