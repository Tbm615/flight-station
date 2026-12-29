#!/bin/bash
# Builds the Linux app and the Windows exe inside WSL or on Linux: build-wsl.sh [linux|windows|both] [extra cargo arguments]
# Windows needs: apt install gcc-mingw-w64-x86-64; rustup target add x86_64-pc-windows-gnu
export PATH=$HOME/.cargo/bin:$PATH
here=$(dirname "$(readlink -f "$0")"); what=${1:-both}; shift; b=${FS_BUILD:-$HOME/.cache/flight-station}; mkdir -p "$b"
rsync -a --delete --exclude target "$here/" "$b/app/"; [ -d "$here/../engine" ] && rsync -a --delete "$here/../engine/" "$b/engine/"
cd "$b/app" || exit 1
one() { nice cargo build --release -j "${JOBS:-7}" --target "$1" --target-dir "$b/$2" "${@:3}" 2>&1 | grep -vE '^ *(Compiling|Downloaded|Downloading|Adding|Locking|Updating|Blocking)' > "$b/$2.log"; echo "$2: $(tail -n 1 "$b/$2.log")"; }
[ "$what" != windows ] && one x86_64-unknown-linux-gnu linux "$@" &
chmod +x ld-windows.sh; export CARGO_TARGET_X86_64_PC_WINDOWS_GNU_RUSTFLAGS="-C link-arg=-wrapper -C link-arg=$b/app/ld-windows.sh"
[ "$what" != linux ] && one x86_64-pc-windows-gnu windows "$@" &
wait; cp -f Cargo.lock "$here/" 2>/dev/null; exit 0
