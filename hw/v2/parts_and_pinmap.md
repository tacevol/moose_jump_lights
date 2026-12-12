# v2 board: parts list and pin map (DRAFT r6)

Custom nRF52840 board, designed as a **drop-in replacement** for the old v2.2.0 board (photos in `old_board/`). It reuses the existing enclosure, optics and mechanical parts.

**Approach:** copy the XIAO nRF52840 Sense circuit (same MCU, motion sensor and charger, with the same GPIO assignments) so firmware developed on the XIAO carries over. Keep every feature of the old board that the enclosure depends on in the same place.

## 0. Changes in r6 (from the breadboard prototype, 2026-12-12)

The XIAO prototype (`sw/firmware`) ran on the dog with peak capture and a 4-minute 1 kHz recording. That changed five things:

1. **IMU: ±16 g → ±32 g (LSM6DSO32).** With the board strapped tight to the harness, running clipped the ±16 g LSM6DS3TR-C on almost every stride (17–28 g |a|, one axis at the limit, about every 200 ms). A shake (14 g) and a small-jump landing (~15 g) stayed under 16 g. Big jump landings haven't been measured yet; **revisit after the next park session with jumps**. If they clip ±32 g too, look at the LSM6DSV32X or a separate high-g accelerometer.
2. **Boot and updates: MCUboot at 0x0, BLE updates (SMP), no Adafruit bootloader** (section 3c). This is proven on the XIAO: one-tap updates from the tuner page, the old build kept until the new one is verified, rollback if it doesn't start. Wake stays instant.
3. **The mount must be rigid.** A loose board rattled: a shake read 22 g loose versus 14 g tight. The enclosure must clamp the PCB with no play, and the battery needs foam or tape so a 600 mAh pouch isn't bouncing on its wires at 20+ g every stride.
4. **S1 must not be held by accident.** Hold-to-off is 500 ms, and an off press also wipes the RAM recording. Squeezing the breadboard did that once. Check that a strapped-in enclosure can't keep S1 pressed.
5. **J3 (SWD) is now required, not optional:** it's how MCUboot gets onto a blank board. Choose the probe before boards arrive (section 6).

> Pins marked † are copied from the XIAO nRF52840 Sense. Values marked **[cal]** are caliper measurements and are authoritative. Values marked ≈ are relative placements estimated from photos (±0.5–1 mm).

---

## 1. What the old board tells us (v2.2.0, dated 02.04.25)

Coordinates are measured from the **USB end** of the board (0 mm) to the button end (37.6 mm). The **"tab edge"** is the long edge with the two protruding tabs.

| Old feature | Where | Constraint on v2 |
|---|---|---|
| Board outline: **13.25 × 37.6 mm body [cal]** **plus two tabs** on one long edge, flush with each end (**3.0 mm along the board × 5.5 mm sticking out [cal]**). Small hole ≈1 mm from the button end, ≈4.2 mm from the tab edge. Half-round notch on the non-tab edge, ≈6.5 mm from the USB end. | — | Copy exactly. The tabs probably hold the board in the enclosure. |
| **USB-C receptacle**, top face, centered on the end (≈) | **8.84 W × 6.76 D × 2.85 H mm, overhangs the end by 0.40 mm [cal]** → occupies −0.40 to 6.36 mm | Standard 16-pin USB-C body size. Same position; the enclosure has an opening for it. Its 4 through-hole shell legs are the oval slots on the bottom face. |
| **LED3**, side-view indicator next to the USB-C, on the corner away from the tabs | ≈ 1–3 mm | Charge light. The enclosure is translucent white, so it shows through without a window. Keep it in the same spot. |
| **LED1**, 5050 RGB (PLCC-6), top face | **4.85 × 4.85 mm, exactly centered along the length: 16.375–21.225 mm, center 18.80 mm [cal]**. Across the width: **1.08–5.93 mm from the tab edge [cal]** (center 3.505 mm). | **v2 LEDs are 5050 size (not 2020)** so the existing optics line up. |
| **LED2**, 5050 RGB, bottom face | Same as LED1, back to back: **center 18.80 mm, 1.08–5.93 mm from tab edge [cal]** | Same as above. |
| **S1**, **side-actuated momentary tact button** (4 SMD pads; photo `old_board/s1_button.jpg`), top face, centered on the end (≈) | **4.66 W × 4.50 L (along the push axis) × 1.58 H mm; 4.07 mm L when pressed (≈0.43 mm travel); overhangs the end by 0.38 mm [cal]** → occupies 33.48–37.98 mm | Keep the same part and position; the enclosure presses it. It's a push button, not a power switch, so the old board was **soft-power**: the MCU slept and woke on a press. v2 does the same. |
| **J2**, battery connector, **JST ZH 1.5 mm, 3-pin, vertical** (B3B-ZR style; the ≈6 mm body width matches ZH), bottom face, button end, long axis across the board | **Nearest face 4.0 mm from the button-end edge; 1.6 mm from the tab edge [cal]** (≈29.3–33.6 mm along the length). Position isn't critical. | Keep the same connector and position so the existing battery plugs in. |
| **J3**, 6-pin programming footprint with 2 locating holes (Tag-Connect style), bottom face, USB end | ≈ 5–12 mm | Reuse it for SWD. |
| **IC1** SOIC-8 (probably a TP4056-type charger), **IC2/L1/D1** boost converter (likely 5 V for the LEDs), Q1–Q3 LED driver transistors, **IC3** Nuvoton MS51FB9AE (8051 MCU, no radio) | — | All replaced. |

**Biggest consequence:** with USB-C at one end, the button at the other, and the 5 × 5 mm LEDs at the center of both faces, the longest free stretch is **12.25 × 13.25 mm** (top face, 21.225–33.48 mm, between LED1 and S1). The **MDBT50Q module (10 × 15 mm) from r1 no longer fits.** r2 switches to the **Insight SiP ISP1807 (8 × 8 mm)**.

---

## 2. Parts list

### Required

| Ref | Part | Package / size | Qty | Notes |
|---|---|---|---|---|
| U1 | **Insight SiP ISP1807** (nRF52840 SiP, antenna built in) | 8 × 8 × 1 mm LGA | 1 | Certified. Has the crystals and DC/DC parts built in (verify against the datasheet). Check the antenna keep-out it needs, and whether it requires a 4-layer stack-up. |
| U2 | ST **LSM6DSO32** 6-axis IMU, **±32 g** | LGA-14, 2.5 × 3 × 0.83 mm | 1 | **Changed in r6** from the LSM6DS3TR-C (±16 g, clipped while running). Same size and ST family. I²C address 0x6A (SA0 low); WHO_AM_I 0x6C. Check its pinout against the LSM6DS3TR-C before reusing the XIAO's wiring. Firmware: Zephyr `st,lsm6dso32` driver, full scale 32 g, ODR 1666 Hz; raise the clip threshold in `peak.h` to match. Check stock (LCSC/Digikey). |
| U3 | TI **BQ21040** LiPo charger | SOT-23-6 | 1 | **Changed from BQ25101**, which tops out at 250 mA: too slow for the 600 mAh cell (~3 h+). BQ21040 does up to 800 mA, has a TS input for the battery's thermistor, and a CHG pin that drives LED3. Set ~300–400 mA (≈0.5C, ~2 h charge, safe on any USB port). Firmware is unaffected. |
| U4 | **USBLC6-2P6** USB ESD protection | SOT-666, 1.6 × 1.6 mm | 1 | |
| J1 | USB-C 16-pin receptacle with 4 through-hole shell legs | ~8.9 × 6.8 × 2.9 mm, same 0.4 mm overhang | 1 | Must have D+/D− (serial console, and MCUboot USB recovery). The old board was probably power-only. |
| J2 | **JST ZH 1.5 mm 3-pin vertical header** (B3B-ZR) | 6.0 × ~4 mm | 1 | Same position as the old J2. **Pinout: 1 = black (GND), 2 = yellow (NTC → TS), 3 = red (BAT+)**; pin 1 marked by the silkscreen arrow, as on the old board. |
| J3 | Tag-Connect **TC2030** SWD footprint | Same as the old J3 | 1 | VDD, SWDIO, SWCLK, RESET, GND (+1 spare). **Required:** first flash of MCUboot, REGOUT0 setup, recovery of last resort. |
| S1 | Side-actuated SMD tact button | **4.66 × 4.50 × 1.58 mm, ~0.4 mm travel** (search LCSC/Digikey for side-push SMD tact switches near this size; match the 0.38 mm overhang and actuation height) | 1 | To a GPIO with internal pull-up, to GND. Wakes the nRF from System OFF; also used for mode change and long-press off. |
| U5 | **TPS22916** (WCSP-4, 0.8 × 0.8 mm) or **TPS22917** (SOT-23-6) load switch | — | 1 | **New, required:** cuts LED power when "off". Each WS2812B draws ~0.5–1 mA even when dark, which would flatten the battery in ~2–4 weeks. A load switch is used instead of a bare P-FET because a 3.3 V GPIO can't fully turn off a P-FET whose source is at 4.2 V. |
| LED1, LED2 | **WS2812B** addressable RGB, 5050 (confirmed: same part as v1) | 5 × 5 × 1.6 mm | 2 | Same body size as the old LEDs. Chained LED1 → LED2; firmware unchanged from v1. |
| LED3 | Side-view indicator LED | **Same as the old LED3** | 1 | Charge indicator. VBUS → resistor → LED → BQ21040 CHG. |
| R1, R2 | 5.1 kΩ (CC1/CC2) | 0402 | 2 | |
| R3 | 33 Ω (LED data series) | 0402 | 1 | |
| R4 | ISET resistor | 0402 | 1 | For ~300–400 mA, per the BQ21040 datasheet formula. |
| R5 | TS network | 0402 | 0 | Not fitted: the battery's yellow wire is a **confirmed 10 kΩ NTC**, wired straight to TS. Optional DNP 10 kΩ pad for running without a battery thermistor. |
| R6 | LED3 current limit (~1 kΩ) | 0402 | 1 | |
| R7, R8 | 4.7 kΩ I²C pull-ups | 0402 | 2 | |
| C1–C4 | 4.7 µF: VBUS, BAT, VDDH, VDD | 0402/0603 | 4 | Follow the ISP1807 reference circuit. |
| C5 | 100 nF VDD | 0402 | 1 | |
| C6, C7 | 1 µF charger IN/OUT | 0402 | 2 | |
| C8 | 100 nF IMU | 0402 | 1 | |
| C9, C10 | 100 nF, one per LED | 0402 | 2 | Plus one 4.7–10 µF bulk cap near the LEDs. |

### Optional / dropped

| Part | Status |
|---|---|
| PDM microphone | Footprint only, if space allows next to the module |
| QSPI flash | Dropped. Use the nRF52840's internal 1 MB flash (plenty for activity stats). |
| NFC antenna pads | Dropped unless there's spare edge space |
| Reset button | Dropped. RESET is on J3, and MCUboot recovery can be entered from firmware. |

**About 30 parts in total.** The old board had about 40, including a boost converter and inductor that v2 doesn't need.

---

## 3. Power architecture

```
USB-C VBUS ──┬── U1.VBUS (USB detect / PHY)
             ├── LED3 + R6 ── U3.CHG     (charge light, works even when switched off)
             └── U3 BQ21040 IN ── OUT ── BAT node ── J2 (600 mAh protected LiPo)
                         TS ───────────────────────── J2 yellow (10 kΩ NTC, confirmed)
                                                          │
                                       BAT node ──┬── U1.VDDH          (always powered; nRF sleeps in System OFF)
                                                  └── U5 load switch ── LED1/LED2 VDD
                                                        EN ← LED_PWR_EN GPIO
U1.VDD (REG0 output, set to 3.3 V) ── IMU (via GPIO power pin), I²C pull-ups
S1 button ── GPIO (pull-up) ── GND        (wakes from System OFF)
```

- **No boost converter.** The old board boosted to ~5 V for its LEDs. WS2812B is rated down to ~3.5 V, so v2 runs them straight from the battery. They'll be slightly dimmer, mostly in blue, at the bottom of the charge. Firmware should treat ≈3.5 V as "empty" and switch to low-battery behavior.
- **⚠ REGOUT0 must be set to 3.3 V once** (it defaults to 1.8 V). Do it while flashing MCUboot over J3: `nrfjprog --memwr 0x10001304 --val 0xFFFFFFFD`, or have firmware write it on first boot and reset.
- **Battery voltage** is read inside the chip on the SAADC VDDHDIV5 input, so no divider is needed.
- **Soft power (no hard switch).** "Off" means the nRF is in System OFF (~0.4 µA, check the ISP1807 datasheet), the IMU is unpowered or in low-power wake-on-motion (tens of µA), and the LED load switch is open. Even at ~30 µA, a 600 mAh battery lasts more than a year in standby. For shipping or long storage, unplug J2. The battery's protection board also stops over-discharge.
- **LED power-down order:** drive LED data low *before* opening U5. Otherwise the WS2812Bs can be partly powered through their data pin.
- **Charge detection:** firmware sees USB power via the nRF's VBUS detect. The CHG pin is used only for LED3, so it doesn't cost a GPIO.

---

## 3b. Battery (from `old_board/battery.jpg`)

- **YJ503040: 600 mAh, 3.7 V, 2.22 Wh**, 5 × 30 × 40 mm pouch. It has a protection board inside the wrap (visible under the yellow tape), so no protection circuit is needed on our board.
- **Three wires: red (+), black (−), yellow.** The yellow wire is a **10 kΩ NTC thermistor** (confirmed with a meter: ≈10 kΩ at room temperature, dropping when warmed). It's wired to the charger's TS pin so charging pauses if the cell is too hot or cold.
- **J2 pin order: 1 = black (GND), 2 = yellow (NTC), 3 = red (BAT+)**, with pin 1 at the silkscreen arrow. Battery pinouts vary between suppliers, so copy this exactly and check any replacement cell before plugging it in.
- **Rough runtime:** two 5050 LEDs at brightness 255 with mostly one or two color channels on ≈ 30–60 mA, plus the nRF and IMU ≈ 2–3 mA. That's about **10–15 h** per charge, versus a few hours with the ESP32's Wi-Fi.

---

## 3c. Boot, updates and flash layout (new in r6)

Same scheme as the XIAO prototype, minus the Adafruit UF2 bootloader and the SoftDevice (Zephyr's own BLE controller is used):

```
0x00000  MCUboot                                  48 KB   flashed once over J3 (SWD)
0x0C000  slot 0: running app                    ~472 KB
         slot 1: incoming update                ~468 KB   slot 0 = slot 1 + one 4 KB sector (swap using move)
0xF8000  storage: settings + peak stats           32 KB
```

- **Normal updates:** the tuner page's **Update firmware** (MCUmgr SMP over BLE, signed with the key in `~/.config/moose_lights/`). The app is ~194 KB today, so there's plenty of room.
- **Instant wake:** MCUboot doesn't re-verify slot 0 on each boot, and there's no 500 ms bootloader delay at all (the XIAO's Adafruit bootloader had one).
- **Recovery without a probe:** MCUboot USB serial recovery (`mcumgr` over USB CDC), entered by a serial command from the app, or by holding S1 at boot when slot 0 is invalid. Decide whether that's worth MCUboot's extra size and USB code, or whether SWD via J3 is enough as the fallback.
- **Board definition:** a custom Zephyr board (`boards/moose/v2`) with the same pin names as the XIAO overlay, so `sw/firmware` builds for both. New on v2: LED_PWR_EN (U5) has to be driven, and the LED data pin set low, before power-off (section 3).

---

## 4. Pin map

| Function | nRF52840 pin | XIAO name | Dir | Notes |
|---|---|---|---|---|
| LED data → LED1 DIN | **P0.29** | D3 † | out | Same `D3` as v1 firmware |
| IMU SDA | P0.07 | Wire1 † | I/O | |
| IMU SCL | P0.27 | Wire1 † | out | |
| IMU INT1 | P0.11 | internal † | in | Wake on motion, tap |
| IMU INT2 | P0.02 | D0 | in | New. Free fall/jump on its own line. |
| Button S1 | **P0.03** | D1 | in | Internal pull-up, active low, GPIO SENSE wake from System OFF |
| LED power enable (U5 EN) | **P0.28** | D2 | out | High = LEDs powered. Add a 100 kΩ pull-down so LEDs stay off during boot. |
| IMU power | P1.08 | internal † | out | |
| USB D+ / D− | dedicated | — | — | |
| VBUS | U1.VBUS | — | in | |
| RESET / SWDIO / SWCLK | P0.18 / dedicated | — | — | On J3 |
| Battery voltage | VDDHDIV5 (internal) | — | — | |
| Mic CLK / DATA / PWR (opt.) | P1.00 / P0.16 / P1.10 | † | — | Only if fitted |

Check every pin against the ISP1807 pinout. A SiP exposes fewer GPIOs than the bare chip, so confirm each one above is available, and remap (keeping the same XIAO names in firmware) if not.

---

## 5. Placement sketch (0 = USB end, tab edge at the bottom of each drawing)

```
TOP  -0.4      6.36        16.375   21.225                33.48   37.98
        | USB-C  | U3 charger, | IMU     | U1 ISP1807 (8x8)     | S1 btn |
        | LED3*  | U4 ESD, CC  |---------| antenna toward the   |      |
        |        | resistors   | LED1    | non-tab edge/corner  |      |
tab edge└────────┴─────────────┴─────────┴──────────────────────┴──────┘
                                                        * LED3 on the non-tab corner

BOTTOM  | shell  | J3 SWD      |  LED2 + bulk cap    | passives | J2 battery |
        | legs   | (TC2030)    |                     |          |            |
```

- The IMU sits beside LED1, near the board center, so the readings aren't skewed by an off-center mount. Mark its axes on the silkscreen and update the axis mapping in firmware.
- Keep copper out of the area under U1's antenna on all layers, and keep it as far from S1's metal body as the datasheet allows. **Test BLE range inside the closed enclosure on the harness early.**

---

## 6. Open questions

1. **Remaining caliper measurements:** small hole near the button end and the half-round notch on the non-tab edge near the USB end (positions and diameters), if the enclosure uses them. Everything else is now measured.
2. **Were the old LEDs plain RGB** (6-pad 5050 driven by Q1–Q3)? If the optics depend on the exact light-emitting point, compare the WS2812B die position against the old LED.
3. **S1 part selection:** find a side-push tact switch matching 4.66 × 4.50 × 1.58 mm with ~0.4 mm travel, and check its pad layout against the old footprint. Prefer a firm actuation force (≥ 1.6 N), so the enclosure can't hold it down by accident (r6 item 4).
4. **ISP1807 pin check (before the schematic):** confirm every pin in section 4 is brought out (P0.29, P0.07, P0.27, P0.11, P0.02, P0.03, P0.28, P1.08) and read the antenna keep-out and layer requirements. Remap where needed, keeping the XIAO names in firmware.
5. **LSM6DSO32 pinout and stock** (r6 item 1).
6. **SWD probe:** nRF52840-DK (has an onboard J-Link with debug-out; also a reference board), J-Link EDU Mini (non-commercial only), or Raspberry Pi Debug Probe (CMSIS-DAP via pyOCD). Add a Tag-Connect TC2030-CTX-NL cable plus an adapter for whichever probe.
7. **Jump landings vs ±32 g:** measure at the next park session; may change U2 (r6 item 1).
8. **Enclosure fit for a rigid mount:** how the PCB and battery are clamped (r6 item 3).

---

## 7. KiCad project (`kicad/`)

- `moose_lights_v2.kicad_pro / .kicad_sch / .kicad_pcb`, KiCad 9, **4-layer** stack-up.
- `scripts/place_fixed_parts.py` generates the board outline (body + tabs) and places the **locked** fixed parts at the measured positions: J1 USB-C, S1, LED1 (top), LED2 (bottom), J2 (bottom). It also draws reference outlines on **User.1**: the old USB-C and S1 envelopes, the proposed U1 and IMU areas. Re-running it **overwrites the PCB**, so only use it before real layout work starts.
- J1 (HRO TYPE-C-31-M-12) and S1 (Alps SKRTLAE010) are **placeholder footprints** in the right positions. Swap them for the final parts and line them up against the User.1 outlines.
- **J2 is through-hole** (as on the old board: its 3 pins are the holes next to S1 on the top face). The pins take up top-face space at ≈30–33.6 mm, so U1 is proposed at 21.6–29.6 mm.
- When the schematic is drawn, give the symbols the same references (J1, J2, S1, LED1, LED2). Then "Update PCB from Schematic" with *re-link footprints by reference* keeps these placements.
