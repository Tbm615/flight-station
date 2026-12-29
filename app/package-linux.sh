#!/bin/bash
# Makes dist/ with a .deb and a .tar.gz of the Linux app: package-linux.sh [BINARY]
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"; v=$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -1); out=$PWD/../dist; mkdir -p "$out"
bin=${1:-}; [ -n "$bin" ] || { cargo build --release --locked; bin=target/release/flight-station; }
t=$(mktemp -d); trap 'rm -rf "$t"' EXIT; d=$t/deb
install -Dm755 "$bin" "$d/usr/bin/flight-station"
install -Dm644 assets/icon.png "$d/usr/share/icons/hicolor/256x256/apps/flight-station.png"
install -Dm644 assets/flight-station.desktop "$d/usr/share/applications/flight-station.desktop"
install -Dm644 ../THIRD-PARTY.md "$d/usr/share/doc/flight-station/THIRD-PARTY.md"
mkdir -p "$d/DEBIAN"; cat > "$d/DEBIAN/control" <<C
Package: flight-station
Version: $v
Architecture: amd64
Maintainer: Flight Station <flight-station@localhost>
Depends: libc6, libudev1, libgl1, libxkbcommon0
Section: science
Priority: optional
Description: Desktop control station for PX4 and ROS 2 drone simulations
C
dpkg-deb --root-owner-group -b "$d" "$out/flight-station_${v}_amd64.deb" >/dev/null
p=$t/flight-station-$v; mkdir "$p"; cp "$bin" "$p/flight-station"; cp assets/icon.png assets/flight-station.desktop ../THIRD-PARTY.md "$p/"
tar czf "$out/flight-station-$v-linux-x64.tar.gz" -C "$t" "flight-station-$v"; ls -la "$out"
