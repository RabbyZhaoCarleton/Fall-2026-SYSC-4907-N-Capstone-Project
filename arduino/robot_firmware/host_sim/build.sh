#!/usr/bin/env bash
# Builds the simulated ESP32. Usage: build.sh [output file]   (default: /tmp/robot_sim)
set -euo pipefail
cd "$(dirname "$0")"
OUT="${1:-/tmp/robot_sim}"
"${CXX:-g++}" -std=c++17 -O1 -Wall -Wextra -I. -include Arduino.h -x c++ ../robot_firmware.ino sim_main.cpp -lutil -o "$OUT"
echo "Built $OUT"
