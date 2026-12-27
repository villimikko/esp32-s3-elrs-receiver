#!/bin/sh
# Builds and runs the PC tests (gcc, a few seconds). No hardware needed; all signals are generated here.
cd "$(dirname "$0")" || exit 1
out=$(mktemp -d) || exit 1
gcc -O2 -Wall -Wno-unused-function -I../firmware/main/elrs -I../firmware/main/targets/esp32 host_test.c -o "$out/host_test" -lm && "$out/host_test" && "$out/host_test" frames | python3 frames.py
status=$?
chip() { gcc -O2 -Wall -Wno-unused-function -Wno-unused-variable "$@" -o "$out/chip" -lm && "$out/chip" || status=1; }      # decoders of the other chips
chip -DCHIP_8266 -I../firmware-esp8266 chips_test.c
chip -DCHIP_C3 -I../firmware-c3/main/targets/esp32c3 chips_test.c
chip -finstrument-functions -I../firmware-c3/main/targets/esp32c3 c3_run_test.c      # its receiver loop with a made-up radio, 15 s
chip -I../firmware-classic/main/elrs -I../firmware-classic/main/targets/esp32 chips_test.c ../firmware-classic/main/elrs/elrs_lora.c
gcc -O2 -Wall -I../firmware-classic/main/elrs -I../firmware-classic/main/targets/esp32 classic_link.c ../firmware-classic/main/elrs/elrs_lora.c -o "$out/noise" -lm 2>/dev/null && "$out/noise" || status=1     # noise against the checksum, finding the SFD
C="-I../firmware-classic/main/elrs -I../firmware-classic/main/targets/esp32"
gcc -O2 -ffast-math -Wall -Wno-unused-function $C weak_bench.c ../firmware-classic/main/elrs/elrs_lora.c -o "$out/weak" -lm && "$out/weak" 250 60 new 1 -6.5 && "$out/weak" 250 60 new 4 -7 329 && "$out/weak" 500 60 new 2 -4 && "$out/weak" 250 400 new 6 0 && "$out/weak" 500 400 new 6 0 || status=1      # weak signals
mkdir "$out/driver"; : > "$out/driver/ledc.h"; : > "$out/driver/gpio.h"          # the test brings its own small stand-ins
# serial frames of the classic ESP32: the same as the ESP32-S3's
gcc -O2 -Wall -Wno-unused-function -DCHIP_S3 -I../firmware/main/elrs -I../firmware/main/targets/esp32 ports_test.c -o "$out/s3" -lm &&
gcc -O2 -Wall -Wno-unused-function -I"$out" -I../firmware-classic/main/elrs -I../firmware-classic/main/targets/esp32 ports_test.c ../firmware-classic/main/elrs/elrs_lora.c -o "$out/classic" -lm &&
"$out/s3" frames > "$out/a" && "$out/classic" frames > "$out/b" && cmp "$out/a" "$out/b" && echo "ok      classic ESP32, CRSF and SBUS frames equal the ESP32-S3's ($(wc -l < "$out/a") lines)" && "$out/classic" || status=1
# outputs of the ESP32-S3: a single wrong packet must not arm. The memory barrier is left out on the PC
sed 's/__asm__ volatile("memw" ::: "memory");//' ../firmware/main/targets/esp32/outputs.h > "$out/outputs.h"; mkdir "$out/s3inc"; mv "$out/outputs.h" "$out/s3inc/"; cp ../firmware/main/targets/esp32/channels.h "$out/s3inc/"; : > "$out/esp_rom_gpio.h"
gcc -O2 -Wall -Wno-unused-function -I"$out/s3inc" -I"$out" s3_outputs_test.c -o "$out/s3out" && "$out/s3out" || status=1
rm -r "$out"; exit $status
