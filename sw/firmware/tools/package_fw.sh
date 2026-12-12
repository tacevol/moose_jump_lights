#!/usr/bin/env bash
# Build the firmware and stage a BLE update for the tuner page:
#   docs/fw/app.bin, docs/fw/app.dat, docs/fw/fw.json
# The page (Update firmware) sends these to the board over Bluetooth.
# Commit and push docs/fw to publish them on GitHub Pages.
set -euo pipefail

APP_DIR=$(cd "$(dirname "$0")/.." && pwd)
REPO=$(cd "$APP_DIR/../.." && pwd)
OUT=$REPO/docs/fw
NRFUTIL=${NRFUTIL:-$HOME/venvs/moose-tools/bin/adafruit-nrfutil}  # pip install adafruit-nrfutil
HEX=$APP_DIR/build/firmware/zephyr/zephyr.hex
BIN=$APP_DIR/build/firmware/zephyr/zephyr.bin

"$APP_DIR/build.sh"

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
"$NRFUTIL" dfu genpkg --dev-type 0x0052 --sd-req 0xFFFE --application "$HEX" "$TMP/app.zip" >/dev/null
(cd "$TMP" && python3 -m zipfile -e app.zip pkg)

mkdir -p "$OUT"
cp "$TMP/pkg/zephyr.bin" "$OUT/app.bin"
cp "$TMP/pkg/zephyr.dat" "$OUT/app.dat"

# The build ID the firmware reports (FW_BUILD_ID = __DATE__ " " __TIME__).
BUILD=$(grep -aoE '[A-Z][a-z]{2} [ 0-9][0-9] [0-9]{4} [0-9]{2}:[0-9]{2}:[0-9]{2}' "$BIN" | head -1)
SIZE=$(stat -c %s "$OUT/app.bin")
printf '{\n  "build": "%s",\n  "size": %s\n}\n' "$BUILD" "$SIZE" > "$OUT/fw.json"
echo "Staged build \"$BUILD\" ($SIZE bytes) in $OUT"
