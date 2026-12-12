#!/usr/bin/env bash
# Build (and optionally flash) the v2 firmware with the nRF Connect SDK.
#   ./build.sh          build
#   ./build.sh flash    build, then flash over USB. If the app is running it is
#                       sent BOOTLOADER to enter the UF2 bootloader; otherwise
#                       double-tap reset when asked.
set -euo pipefail

NCS_VERSION=${NCS_VERSION:-v3.4.3}
BOARD=${BOARD:-xiao_ble/nrf52840/sense}
APP_DIR=$(cd "$(dirname "$0")" && pwd)

UF2=$APP_DIR/build/firmware/zephyr/zephyr.uf2
DRIVE=${DRIVE:-/media/$USER/XIAO-SENSE}
PORT=${PORT:-/dev/ttyACM0}

nrfutil sdk-manager toolchain launch --ncs-version "$NCS_VERSION" -- \
    bash -c "export ZEPHYR_BASE=\$HOME/ncs/$NCS_VERSION/zephyr; west build -b $BOARD -d $APP_DIR/build $APP_DIR"

[[ "${1:-}" == "flash" ]] || exit 0

if [[ ! -d "$DRIVE" && -e "$PORT" ]]; then
    echo "Asking the running app to enter the bootloader..."
    stty -F "$PORT" 115200 raw -echo 2>/dev/null || true
    printf 'BOOTLOADER\n' > "$PORT" || true
fi

echo "Waiting for $DRIVE (double-tap reset if it doesn't appear)..."
for _ in $(seq 1 120); do
    [[ -d "$DRIVE" ]] && break
    sleep 0.5
done
[[ -d "$DRIVE" ]] || { echo "Bootloader drive not found." >&2; exit 1; }
sleep 1

# The board reboots as soon as the copy completes, so errors from the drive
# disappearing mid-copy are expected.
cp "$UF2" "$DRIVE/" 2>/dev/null || true
sync
echo "Flashed $UF2"
