#!/usr/bin/env bash
# Compile only; uploading is a separate, explicit hardware operation.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cli="${ARDUINO_CLI:-arduino-cli}"
output_dir="${ARES_ARDUINO_BUILD_DIR:-$script_dir/build/main}"
"$cli" compile --clean --fqbn arduino:avr:mega \
  --build-property compiler.cpp.extra_flags=-DSERIAL_RX_BUFFER_SIZE=256 \
  --output-dir "$output_dir" "$script_dir/main"
