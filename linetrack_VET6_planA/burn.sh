#!/bin/bash

# Exit on error
set -e

echo "Building project..."
make -j$(sysctl -n hw.ncpu)

echo "Flashing linetrack_VET6_planA..."
st-flash write build/linetrack_VET6_planA.bin 0x08000000

echo "Done!"
