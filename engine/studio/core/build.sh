#!/bin/bash
# Compiles flightcore and puts flightcore.so next to the engine. build.sh [OUTPUT_FOLDER]
# It runs on every PC processor since about 2015; CPU=native tunes it for this one only.
set -e
cd "$(dirname "$(readlink -f "$0")")"
export PATH="$HOME/.cargo/bin:$PATH" CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/.cache/flightcore}" RUSTFLAGS="-C target-cpu=${CPU:-x86-64-v3}"
command -v cargo >/dev/null || { echo "Rust is missing, see https://rustup.rs"; exit 1; }
nice cargo build --release -j "${JOBS:-6}"
out="${1:-..}"
cp "$CARGO_TARGET_DIR/release/libflightcore.so" "$out/flightcore.so.new" && mv "$out/flightcore.so.new" "$out/flightcore.so" # a running app keeps its old copy
echo "built $(readlink -f "$out/flightcore.so")"
