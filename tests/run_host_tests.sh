#!/bin/sh
# Build host-only executables in a temporary folder; leave firmware sources intact.
# Requires a POSIX shell plus cc and c++; no MCU connection is used.
set -eu
p=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
f="$p/STM32_Orientation_Heading_Node"
b=$(mktemp -d)
trap 'rm -rf "$b"' EXIT HUP INT TERM
cc -std=c11 -Wall -Wextra -Werror -I"$f/Core/Inc" "$p/tests/test_heading_reference.c" "$f/Core/Src/heading_reference.c" -lm -o "$b/heading"
"$b/heading"
cc -std=c11 -Wall -Wextra -Werror -I"$f/Core/Inc" "$p/tests/test_bias_retry.c" "$f/Core/Src/gyro_bias.c" -lm -o "$b/bias"
"$b/bias"
cc -std=c11 -Wall -Wextra -Werror -D__MAIN_H -include "$p/tests/mocks/main.h" -I"$p/tests/mocks" -I"$f/Core/Inc" "$p/tests/test_i2c_async.c" "$f/Core/Src/i2c_async.c" -o "$b/i2c"
"$b/i2c"
cc -std=c11 -Wall -Wextra -Werror -I"$f/Core/Inc" "$p/tests/test_irq_fusion.c" "$f/Core/Src/fusion_irq.c" "$f/Core/Src/orientation.c" "$f/Core/Src/gyro_bias.c" "$f/Core/Src/basic_vqf.c" "$f/Core/Src/sensor_frame.c" "$f/Core/Src/calibration.c" -lm -o "$b/fusion"
"$b/fusion"
cc -std=c11 -O2 -Wall -Wextra -Werror -I"$f/Core/Inc" -c "$f/Core/Src/basic_vqf.c" -o "$b/basic_vqf.o"
c++ -std=c++11 -O2 -Wall -Wextra -Werror -DVQF_SINGLE_PRECISION -I"$f/Core/Inc" -I"$p/tests/reference" "$p/tests/test_reference.cpp" "$p/tests/reference/basicvqf.cpp" "$b/basic_vqf.o" -lm -o "$b/reference"
"$b/reference"
