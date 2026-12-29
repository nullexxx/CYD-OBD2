#!/bin/bash
# Usage: test/sim/run.sh [libdeps folder]   (run "pio run -e cyd" once first, it downloads the libraries)
set -e
cd "$(dirname "$0")"
LIBS=${1:-../../.pio/libdeps/cyd}
mkdir -p out
ELM=$(ls -d "$LIBS"/ELMDuino/src "$LIBS"/ELMduino/src 2>/dev/null | head -1)
g++ -std=gnu++17 -O1 -g -fsanitize=address,undefined -w -DTOUCH_CS=33 -DESP32 -Istubs -I../../src -I"$ELM" -I"$LIBS/TFT_eSPI/Fonts" \
  sim.cpp "$ELM/ELMduino.cpp" -o out/sim
ASAN_OPTIONS=detect_leaks=0 ./out/sim
