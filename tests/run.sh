#!/bin/sh
# Builds and runs the PC tests (gcc, a few seconds). No hardware needed; all signals are generated here.
cd "$(dirname "$0")" || exit 1
out=$(mktemp -d) || exit 1
gcc -O2 -Wall -Wno-unused-function -I../firmware/main/elrs -I../firmware/main/targets/esp32 host_test.c -o "$out/host_test" -lm && "$out/host_test" && "$out/host_test" frames | python3 frames.py
status=$?; rm -r "$out"; exit $status
