#!/usr/bin/env bash
# Build (and optionally flash) the v2 firmware with the nRF Connect SDK.
#   ./build.sh          build
#   ./build.sh flash    build, then flash MCUboot + app over USB. If the app is
#                       running it is sent BOOTLOADER to enter the UF2
#                       bootloader; otherwise double-tap reset when asked.
#
# Images are signed with the MCUboot key in $KEY (outside the repo; created on
# first build). Keep a backup: without it, BLE updates of boards that carry
# its public half are refused, and they must be reflashed over USB.
set -euo pipefail

NCS_VERSION=${NCS_VERSION:-v3.4.3}
BOARD=${BOARD:-xiao_ble/nrf52840/sense}
APP_DIR=$(cd "$(dirname "$0")" && pwd)

KEY=${KEY:-$HOME/.config/moose_lights/mcuboot-ecdsa-p256.pem}
UF2=$APP_DIR/build/moose_lights.uf2
DRIVE=${DRIVE:-/media/$USER/XIAO-SENSE}
PORT=${PORT:-/dev/ttyACM0}

NCS=$HOME/ncs/$NCS_VERSION
if [[ ! -f "$KEY" ]]; then
    echo "Creating MCUboot signing key $KEY (back it up)"
    mkdir -p "$(dirname "$KEY")"
    nrfutil sdk-manager toolchain launch --ncs-version "$NCS_VERSION" -- \
        python3 "$NCS/bootloader/mcuboot/scripts/imgtool.py" keygen -k "$KEY" -t ecdsa-p256
    chmod 600 "$KEY"
fi

nrfutil sdk-manager toolchain launch --ncs-version "$NCS_VERSION" -- \
    bash -c "export ZEPHYR_BASE=$NCS/zephyr; west build -b $BOARD -d $APP_DIR/build $APP_DIR -- -DSB_CONFIG_BOOT_SIGNATURE_KEY_FILE=\\\"$KEY\\\""

python3 -I "$APP_DIR/tools/make_uf2.py" "$UF2" \
    "$APP_DIR/build/mcuboot/zephyr/zephyr.hex" "$APP_DIR/build/firmware/zephyr/zephyr.signed.hex"

[[ "${1:-}" == "flash" ]] || exit 0

if [[ ! -d "$DRIVE" && -e "$PORT" ]]; then
    echo "Asking the running app to enter the bootloader..."
    python3 -I "$APP_DIR/tools/enter_bootloader.py" "$PORT" || true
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
