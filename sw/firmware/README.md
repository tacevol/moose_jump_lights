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

| Recording info (read) | 16 bytes | — | — | u32 uptime ms, u32 oldest slot, u32 newest slot, u32 count (slot = 10 ms of uptime) |
| Recording data (write, notify) | 6 bytes | — | — | write u32 start slot + u16 count; notifies u32 slot + n × (i16 x, y, z in 0.01 m/s²), then u32 0xFFFFFFFF |

The lights keep the last ~4 minutes of acceleration in RAM (`src/trace.c`; 100 Hz, each record the
strongest 1 kHz sample of its 10 ms, so spikes keep their height; lost at power-off). The tuner
page's flag buttons (Catch / Miss / Other) store the phone time; on connect the page downloads the
30 s before each flag and saves it as a v1-format CSV plus a summary in Copy results.

Writes apply immediately and are saved to flash (they survive power-off and reflashing).
Out-of-range values are rejected. There is no pairing yet, so anyone nearby with a BLE app can
change the settings while the device is on (but can't install firmware: updates must be signed).

## Build and flash

One-time setup: `nrfutil` in `~/.local/bin`, SDK + toolchain installed with
`nrfutil sdk-manager install v3.4.3` (into `~/ncs`).

```sh
sw/firmware/build.sh          # build
sw/firmware/build.sh flash    # build + flash over USB (sends BOOTLOADER to the running app)
sw/firmware/tools/monitor.py  # serial console (Ctrl-C to quit)
```

The USB switch must pass **power**, not just data: the nRF52840's USB only runs when VBUS (5 V) is present.

Output: `sw/firmware/build/moose_lights.uf2` (MCUboot + signed app, made by `tools/make_uf2.py`).

**Over USB (UF2 bootloader):** `build.sh flash` sends `BOOTLOADER` over serial, which reboots the app into
the bootloader (the `XIAO-SENSE` drive), then copies `moose_lights.uf2` to it. If the app isn't running
(first flash, or it crashed), double-tap reset when asked. If a copy doesn't make the board restart,
double-tap reset and copy again: the bootloader stalls after a rejected or mismatched file.

**Over BLE (tuner page):** `tools/package_fw.sh` builds and stages `docs/fw/moose_lights.bin` and
`fw.json`; push them, then tap **Update firmware** on the tuner page.

## Boot chain and updates

```
Adafruit UF2 bootloader (0xf4000)  ->  MCUboot (0x27000)  ->  app (slot 0, 0x33000)
```

- The XIAO's UF2 bootloader stays: USB recovery always works (double-tap reset).
- MCUboot (`sysbuild.conf`, `sysbuild/mcuboot.conf`) uses swap-using-move with two slots; the layout
  is in `boards/flash_layout.dtsi`. The settings/peak storage partition (0xec000) is unchanged.
- BLE updates use MCUmgr SMP (service `8d53dc1d-1db7-4cd3-868b-8a527460aa84`). The new image goes
  into slot 1 while the app runs; MCUboot installs it only if it is complete and signed with our
  key. The page marks it for a test boot and resets; MCUboot swaps it in (~20 s, LEDs dim white)
  and the new build confirms itself once its IMU and BLE are up (`src/dfu.c`). If it never gets
  there, the next reset swaps the previous build back.
- MCUboot doesn't re-check the running image on each boot (`BOOT_VALIDATE_SLOT0=n`), so wake stays
  instant.
- **Signing key:** `~/.config/moose_lights/mcuboot-ecdsa-p256.pem`, outside the repo (created by
  `build.sh` if missing). Back it up. Boards flashed with one key only accept BLE updates signed
  with it; with a new key, reflash once over USB.

**Over SWD (probe on the back pads):** `west flash -d sw/firmware/build -r jlink` (or `-r pyocd`)
inside the toolchain shell. A full chip erase also removes the UF2 bootloader.

VS Code: install the nRF Connect extension pack; it finds `~/ncs` automatically. Open
`sw/firmware`, "Add build configuration", board `xiao_ble/nrf52840/sense`.

Serial console: `tools/monitor.py`, or `screen /dev/ttyACM0 115200`. Boot never waits for a
terminal; the app prints a status banner whenever one opens the port.
