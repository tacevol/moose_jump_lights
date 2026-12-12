# v2 firmware (Zephyr / nRF Connect SDK)

Runs on the XIAO nRF52840 Sense breadboard prototype now, and on the custom v2 board later
(a new board definition, same app). Pins follow `hw/v2/parts_and_pinmap.md` section 4.

## Breadboard wiring

| Signal | XIAO pad | nRF pin |
|---|---|---|
| LED data | D3 (through ~330 Ω) → LED1 DIN; LED1 DOUT → LED2 DIN | P0.29 |
| Button S1 | D1 → button → GND | P0.03 |
| LED VDD | BAT+ rail (battery connected); 10–47 µF across +/− at the strip input | — |
| IMU | onboard | — |

## Behavior

- LEDs: v1 "mode 3": filtered |accel| mapped blue (rest) → red (≥20 m/s²); LED2 is 180° from LED1.
- Hold S1 for 0.5 s: LEDs off, chip enters System OFF. Press S1: wakes, LEDs on within ~50 ms.
- USB serial console prints acceleration every 0.5 s. Send `BOOTLOADER` + Enter to reboot into the UF2 bootloader.

## Tuning from a phone (BLE)

The board advertises as **Moose Lights** while it's on. Use a generic BLE app such as
**nRF Connect for Mobile** (iOS/Android): scan, connect, open the service `6d6f6f73-6500-...`.
Each characteristic shows its name; values are little-endian unsigned integers (in nRF Connect,
tap the up-arrow, pick UINT8 or UINT16, enter a decimal number).

| Setting | Type | Range | Default | Notes |
|---|---|---|---|---|
| Brightness | UINT8 | 1–255 | 255 | |
| Accel min, blue | UINT16 | 0–1599 | 50 | 0.1 m/s² (50 = 5.0 m/s²); must be < max |
| Accel max, red | UINT16 | 1–1600 | 200 | 0.1 m/s²; must be > min |
| Smoothing alpha | UINT8 | 1–100 | 10 | % per sample at 100 Hz; lower = smoother |
| LED2 hue offset | UINT16 | 0–359 | 180 | degrees from LED1 |
| Live accel (read/notify) | UINT16 | — | — | filtered \|a\|, 0.1 m/s², 10 Hz; use it to pick min/max |

Writes apply immediately and are saved to flash (they survive power-off and reflashing).
Out-of-range values are rejected. There is no pairing yet, so anyone nearby with a BLE app can
change the settings while the device is on.

## Build and flash

One-time setup: `nrfutil` in `~/.local/bin`, SDK + toolchain installed with
`nrfutil sdk-manager install v3.4.3` (into `~/ncs`).

```sh
sw/firmware/build.sh          # build
sw/firmware/build.sh flash    # build + flash over USB (sends BOOTLOADER to the running app)
sw/firmware/tools/monitor.py  # serial console (Ctrl-C to quit)
```

The USB switch must pass **power**, not just data: the nRF52840's USB only runs when VBUS (5 V) is present.

Output: `sw/firmware/build/firmware/zephyr/zephyr.uf2`.

**Over USB (UF2 bootloader):** `build.sh flash` sends `BOOTLOADER` over serial, which reboots the app into
the bootloader (the `XIAO-SENSE` drive), then copies `zephyr.uf2` to it. If the app isn't running
(first flash, or it crashed), double-tap reset when asked.

**Over SWD (probe on the back pads):** `west flash -d sw/firmware/build -r jlink` (or `-r pyocd`)
inside the toolchain shell. A full chip erase also removes the UF2 bootloader.

VS Code: install the nRF Connect extension pack; it finds `~/ncs` automatically. Open
`sw/firmware`, "Add build configuration", board `xiao_ble/nrf52840/sense`.

Serial console: `tools/monitor.py`, or `screen /dev/ttyACM0 115200`. Boot never waits for a
terminal; the app prints a status banner whenever one opens the port.
