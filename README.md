# esp32-s3-elrs-receiver

A bare ESP32-S3 working as an **ExpressLRS 2.4 GHz receiver, with no LoRa chip**. It decodes the 250 Hz ELRS link from
raw radio samples taken from the chip's own Wi-Fi radio, follows the frequency hopping, and **sends ELRS telemetry
replies back** that a stock ELRS transmitter module accepts. A full two-way link on one ESP32-S3.

This is a proof of concept for the bench, not a flight or vehicle receiver. Read [Safety and law](#safety-and-law) first.

## Results

Board: Seeed XIAO ESP32-S3 Sense (the camera version; the camera is not used), stock antenna. Transmitter: a stock
ELRS 4.0 2.4 GHz TX module at 100 mW, 250 Hz mode (LoRa SF6, 812.5 kHz, coding rate 4/8, 80 hopping channels). All indoors.

| Test | Control packets/s (max about 246) | Telemetry replies confirmed by the TX module |
|---|---:|---:|
| Next room, 1 hour | 237–238 in every 5-minute block, no restart | 96 % |
| One floor up, about −76 dBm | 232 | 66 % (78 % away from Wi-Fi channel 6) |
| Walk around the house (earlier build) | link held through walls; lost at about 25 m through two block walls with a body in the way | |

After boot it finds the link in about 13 s; after a drop it locks again in about 0.6 s. Random packets that pass the 14-bit
CRC by chance (about 1 in 16,000 failed decodes, as a 14-bit CRC predicts) are caught by extra checks.

Other chips, same receive code (no transmit): **classic ESP32** about 120 packets/s with both cores and hopping,
**ESP32-C3** about 40 packets/s (one core, no floating point). The classic ESP32 has no known raw transmit path; the C3
has one in principle but was too slow to be worth it. The S3's vector instructions and two cores are what make it work.

## How it works

1. **Capture.** [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) found an undocumented debug path that gives raw IQ
   samples from the Wi-Fi receiver. We record one whole ELRS packet (1.93 ms, 22 data symbols) per slot, into two SRAM
   banks in turn, tuned a quarter of the sample rate away from the channel so the DC spike stays out of the way.
2. **Follow the hops.** The binding phrase gives the same UID, hop sequence and CRC seed as ExpressLRS. SYNC packets
   give the position in the sequence; the radio is retuned before each hop without a full recalibration.
3. **Demodulate.** Core 0 filters the first half of the packet while the second half is still recording; core 1
   finishes, de-chirps and decodes. The filters use the S3's PIE vector instructions.
4. **Decode.** ELRS uses Semtech's long interleaver with a (8,4) code. Every symbol becomes soft bits, the code picks
   the best word, and if the CRC still fails a short list of the least certain nibbles is tried. A candidate must pass
   the 14-bit CRC and give plausible stick values, so a wrong packet is very unlikely to slip through.
5. **Reply.** In the telemetry slot the S3 plays LoRa chirps from SRAM through the Wi-Fi transmitter's DAC: gated
   chirps, on the right hop channel. It sends link statistics and a test battery
   value; the TX module shows the link as up.

## Build and use

Needs [ESP-IDF](https://github.com/espressif/esp-idf) 6.2.

```
idf.py -C firmware set-target esp32s3 build
idf.py -C firmware -p /dev/ttyACM0 flash
```

- **Bind:** type `BIND <your binding phrase>` on the USB serial port, or wait 60 s without a link: the S3 starts a Wi-Fi
  access point `ELRS-SDR-xxxx` (password `expresslrs`) with a setup page at http://192.168.4.1/.
- It starts receiving at every boot. Telemetry replies are on by default; `TXOFF` stops them, `TXON` starts them.
- Status over USB: `TXB?` (packets and failures), `TXACQ?` (lock), `TXFA?` (false-accept checks).
- `tools/soak.py OUT.txt MINUTES` logs a long run and counts confirmed replies; `tools/ctl.py "CMD"` sends commands.

## Safety and law

- **Transmitting is your responsibility.** The S3 sends LoRa-shaped signals from a radio certified only for Wi-Fi and
  Bluetooth. Output power and out-of-band emissions were **not** measured with an instrument. Check your local rules
  for the 2.4 GHz band before you turn replies on; `TXOFF` makes it receive-only.
- **Not for flying or driving.** No failsafe testing, no diversity, single bench, uncalibrated measurements.
- Only use it with your own ELRS transmitter and binding phrase.

## Credits and inspiration

- [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) (GPL-3.0): raw IQ capture; the `firmware/` tree is based on it.
- [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) (GPL-3.0): the protocol (packet format, hopping, CRC, binding).
- [LoRa-Long-Interleaver](https://github.com/lvttt/LoRa-Long-Interleaver): reference for the SX128x long interleaver.
- [gr-lora_sdr](https://github.com/tapparelj/gr-lora_sdr): reference LoRa receiver.
- [esp32-iq-tx](https://github.com/whstudio123/esp32-iq-tx) (GPL-3.0-or-later): S3 transmit setup, adapted.
- [esp32-sdr-trx, research/iq-tx](https://github.com/jochenhammes/esp32-sdr-trx/tree/research/iq-tx): single-shot DAC playback.
- [esp-dsp](https://github.com/espressif/esp-dsp) (Apache-2.0): included component.
- Earlier work on LoRa without a LoRa chip: [LoLRa](https://github.com/cnlohr/lolra) (900 MHz from MCU peripherals) and
  [Wi-Lo](https://arxiv.org/abs/2105.04998) (LoRa from Wi-Fi cards). What is new here is decoding on the ESP32 itself
  and a working two-way ELRS link.

## How this was made

Built by one hobbyist with AI help. **Claude Opus 5.5** (Anthropic, in Claude Code) wrote most of the code and ran the
bench tests. Outside reviews of the design, code and findings came from **GPT-6.3 Astra** (OpenAI), **Gemini 4 Neon**
(Google) and **DeepSeek V4 Pro**; disputed points were settled by measurement, not by vote.

## License

GPL-3.0, see [LICENSE](LICENSE). The esp-dsp component keeps its Apache-2.0 license.
