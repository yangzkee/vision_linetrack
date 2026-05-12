#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

# Automatically find paths for this system
GCC_BIN_PATH="/Applications/ArmGNUToolchain/15.2.rel1/arm-none-eabi/bin"
export PATH="/opt/homebrew/bin:$PATH"

make GCC_PATH="$GCC_BIN_PATH" -j8
st-flash --reset write build/example_Linetrack.bin 0x08000000
