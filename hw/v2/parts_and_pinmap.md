# v2 board: parts list and pin map (DRAFT r7)

Custom nRF52840 board, designed as a **drop-in replacement** for the old v2.2.0 board (photos in `old_board/`). It reuses the existing enclosure, optics and mechanical parts.

**Approach:** copy the XIAO nRF52840 Sense circuit (same MCU, motion sensor and charger, with the same GPIO assignments) so firmware developed on the XIAO carries over. Keep every feature of the old board that the enclosure depends on in the same place.

## 0a. Changes in r7 (ISP1807 and LSM6DSO32 datasheet check, 2026-12-12)

Sources: ISP1807 data sheet R10 (May 3 2021, `isp_ble_DS1807_R10`), LSM6DSO32 DocID032891 Rev 1, LSM6DS3TR-C DocID030071 Rev 3.

1. **The ISP1807 has one supply pin, VCC_nRF, rated 1.7–3.6 V, and no VDDH pin** (VDDH is tied to VDD inside). It **can't run straight from the battery** (up to 4.2 V). Add an **external 3.3 V LDO** (U6) from the battery node to VCC_nRF. As a result:
   - REGOUT0 setup is no longer needed (REG0 is bypassed).
   - VDDHDIV5 battery sensing isn't available: add a resistor divider to an analog pin.
   - Enable the internal DC/DC (REG1) in firmware; its inductors are inside the module.
   - The module also contains the 32 MHz and 32.768 kHz crystals, the decoupling capacitors and the RF matching.
2. **Every GPIO we need exists, but several sit on inner pad rows.** At 0.65 mm pitch no trace fits between pads, so inner pads need via-in-pad. **Remap to outer pads where possible** (section 4). **USB D+/D−/VBUS (pads 8/10/12) are inner and can't be moved**, so the board needs **plugged and capped via-in-pad** (datasheet §4.2) for those, or else USB data is dropped. Check the fab's via-in-pad option and its cost.
3. **Antenna keep-out:** the module's antenna half (pads 65–78, mounting-only NC pads) must sit at a board edge (module ≤ 1 mm from the edge). Keep a band **≥ 18 mm long** along that edge, covering the antenna half, free of metal, traces and parts **on every layer**. On our 13.25 mm board this means U1 sits **flush on the non-tab edge** (section 5).
4. **LSM6DSO32 is pin-for-pin compatible with the LSM6DS3TR-C:** all 14 pins have the same names and functions, pins 10/11 are NC, and CS (pin 12) is high for I²C. Changes: WHO_AM_I 0x6C (was 0x6A), full-scale options ±4/8/16/32 g, 100 nF on VDD and VDDIO. Leave INT1 low or floating at power-up: the I3C note says INT1 = 1 is for I3C-only use.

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
| U1 | **Insight SiP ISP1807** (nRF52840 SiP, antenna built in) | 8 × 8 × 1 mm LGA, 78 pads, 0.65 mm pitch | 1 | Certified. Crystals, DC/DC inductors, decoupling and RF matching are inside (DS R10). **Supply: VCC_nRF 1.7–3.6 V only**, via U6. Pads 20 (OUT_ANT) and 22 (OUT_MOD) must be joined. Pads 65–78 are NC mounting pads, soldered to isolated copper. Land pattern: 0.4 × 0.4 mm pads (0.8 × 0.8 mm at the corners), NSMD with 50 µm solder-mask extension. |
| U6 | **3.3 V LDO, nA quiescent current**, e.g. TI **TPS7A0233** (200 mA, ~25 nA Iq; SOT-23-5 or 1 × 1 mm X2SON) | — | 1 | **New in r7.** Battery node → VCC_nRF; also feeds the IMU power pin and the I²C pull-ups. Below ~3.5 V battery it drops out and tracks the battery, which is fine (the nRF runs to 1.7 V). Keep the LED data at 3.3 V logic: WS2812B VIH = 0.7 × VDD = 2.94 V at a full 4.2 V battery, so a 3.0 V rail would be marginal. Check its dropout and stock; 1 µF in and out (per its datasheet). |
| R9, R10 | Battery divider, 1 MΩ + 1 MΩ, plus 100 nF across the lower resistor | 0402 | 2 + 1 | **New in r7** (VDDHDIV5 isn't available on the ISP1807). Battery → R9 → AIN pin → R10 → GND. ~2 µA standby drain, negligible against 600 mAh. |
| U2 | ST **LSM6DSO32** 6-axis IMU, **±32 g** | LGA-14, 2.5 × 3 × 0.83 mm | 1 | **Changed in r6** from the LSM6DS3TR-C (±16 g, clipped while running). **Pin-for-pin compatible** (checked in r7): same wiring as the XIAO, with CS high, SDx/SCx to GND, and pins 10/11 NC. I²C address 0x6A (SA0 low); WHO_AM_I 0x6C. Firmware: Zephyr `st,lsm6dso32` driver, full scale 32 g, ODR 1666 Hz; raise the clip threshold in `peak.h` to match. Check stock (LCSC/Digikey). |
| U3 | TI **BQ21040** LiPo charger | SOT-23-6 | 1 | **Changed from BQ25101**, which tops out at 250 mA: too slow for the 600 mAh cell (~3 h+). BQ21040 does up to 800 mA, has a TS input for the battery's thermistor, and a CHG pin that drives LED3. Set ~300–400 mA (≈0.5C, ~2 h charge, safe on any USB port). Firmware is unaffected. |
| U4 | **USBLC6-2P6** USB ESD protection | SOT-666, 1.6 × 1.6 mm | 1 | |
| J1 | USB-C 16-pin receptacle with 4 through-hole shell legs | ~8.9 × 6.8 × 2.9 mm, same 0.4 mm overhang | 1 | Must have D+/D− (serial console, and MCUboot USB recovery). The old board was probably power-only. |
| J2 | **JST ZH 1.5 mm 3-pin vertical header** (B3B-ZR) | 6.0 × ~4 mm | 1 | Same position as the old J2. **Pinout: 1 = black (GND), 2 = yellow (NTC → TS), 3 = red (BAT+)**; pin 1 marked by the silkscreen arrow, as on the old board. |
| J3 | Tag-Connect **TC2030** SWD footprint | Same as the old J3 | 1 | VDD, SWDIO, SWCLK, RESET, GND (+1 spare). **Required:** first flash of MCUboot, recovery of last resort. RESET may stay NC (section 4). |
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
| C1–C4 | 4.7 µF: VBUS, BAT, VCC_nRF (at pad 26), LDO output | 0402/0603 | 4 | The module has its own internal decoupling; these are bulk caps. Check U6 datasheet for its in/out minimums. |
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
                                       BAT node ──┬── U6 3.3 V LDO ── U1.VCC_nRF   (always powered; nRF sleeps in System OFF)
                                                  ├── R9/R10 divider ── AIN (battery voltage)
                                                  └── U5 load switch ── LED1/LED2 VDD
                                                        EN ← LED_PWR_EN GPIO
USB VBUS ── U1.VBUS (pad 12)              3.3 V ── IMU (via GPIO power pin), I²C pull-ups
S1 button ── GPIO (pull-up) ── GND        (wakes from System OFF)
```

- **No boost converter.** The old board boosted to ~5 V for its LEDs. WS2812B is rated down to ~3.5 V, so v2 runs them straight from the battery. They'll be slightly dimmer, mostly in blue, at the bottom of the charge. Firmware should treat ≈3.5 V as "empty" and switch to low-battery behavior.
- **Supply (r7):** battery node → **U6 3.3 V LDO** → U1.VCC_nRF. The ISP1807 has no VDDH pin, so it can't take the battery directly, and REGOUT0 doesn't apply. U1.VBUS (pad 12, 4.35–5.5 V) goes straight to USB VBUS for the module's USB regulator. Enable the DC/DC (REG1) in the board's Kconfig.
- **Battery voltage (r7):** R9/R10 divider to an analog pin (P0.05/AIN3, section 4), read by the SAADC.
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

## 4. Pin map (r7: ISP1807 pads; inner-row pins moved to outer pads)

Outer pads can be routed on the top layer. Inner pads (2nd row and further in) need via-in-pad. The firmware board definition maps these pins to the same functions as the XIAO overlay, so the app code doesn't change.

| Function | nRF52840 pin | ISP1807 pad | Row | XIAO pin (prototype) | Dir | Notes |
|---|---|---|---|---|---|---|
| LED data → LED1 DIN | **P0.29** | 46 | outer | P0.29 (D3) | out | unchanged |
| Button S1 | **P0.03** | 38 | outer | P0.03 (D1) | in | Internal pull-up, active low, SENSE wake from System OFF |
| LED power enable (U5 EN) | **P0.28** | 48 | outer | P0.28 (D2) | out | 100 kΩ pull-down so LEDs stay off during boot |
| IMU INT2 | **P0.02** | 40 | outer | P0.02 (D0) | in | |
| IMU SDA | **P0.08** | 32 | outer | P0.07 | I/O | **Moved** (P0.07 is pad 33, inner) |
| IMU SCL | **P0.06** | 34 | outer | P0.27 | out | **Moved** (P0.27 is pad 39, inner) |
| IMU INT1 | **P0.30** | 44 | outer | P0.11 | in | **Moved** (P0.11 is pad 43, inner) |
| IMU power | **P0.26** | 6 | outer (left) | P1.08 | out | **Moved** (P1.08 is pad 55, inner). Powers the IMU directly, like the XIAO. |
| Battery voltage (R9/R10) | **P0.05 / AIN3** | 36 | outer | — | analog | New in r7 |
| SWDIO / SWDCLK | dedicated | 28 / 30 | outer (right) | — | — | To J3 |
| VCC_nRF | — | 26 | outer (right) | — | power | From U6, with local bulk cap |
| GND | — | 1, 7, 14, 16, 18, 21, 23–25, 31 | mixed | — | — | All to the ground plane |
| OUT_ANT ↔ OUT_MOD | — | 20 ↔ 22 | inner | — | RF | Join with the shortest possible link |
| USB D+ / D− | dedicated | 8 / 10 | **inner** | — | — | **Via-in-pad**; route as a 90 Ω pair on an inner layer |
| VBUS | — | 12 | **inner** | — | power | **Via-in-pad** |
| RESET | P0.18 | 13 | inner | — | — | **Optional.** nRF52 SWD works without nRESET, so leave it unrouted and J3's RESET pin NC unless via-in-pad is used anyway |
| Mic (opt.) | — | — | — | — | — | Dropped unless outer pads remain (P0.31/42, P0.09/2, P0.10/4, P0.24/24 are free outer pads) |

**Free outer pads after this:** 2 (P0.09/NFC1), 4 (P0.10/NFC2), 42 (P0.31/AIN7), 24 (P0.24, bottom signal row). P0.09/P0.10 need `CONFIG_NFCT_PINS_AS_GPIOS`.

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

- **U1 placement (r7):** flush against the **non-tab edge**, antenna half (pads 65–78) toward that edge, at about **21.3–29.3 mm** along the board (clear of LED1, which ends at 21.225). **Keep-out:** a band 4 mm deep from the non-tab edge (9.25–13.25 mm from the tab edge) along **16.3–34.3 mm** (≥ 18 mm), with no copper, traces or parts on any layer. Fit check against fixed parts: LED1/LED2 (1.08–5.93 mm from the tab edge) clear it; S1 (≈4.3–8.96 mm across, from 33.48 mm along) clears its 9.25 mm edge; J2 (bottom, ≈1.6–7.6 mm across) clears it; USB-C and LED3 sit at the other end. Confirm all of this in KiCad.
- The IMU sits beside LED1 near the board center, outside the keep-out (for example 12–16 mm along, on the non-tab side), so the readings aren't skewed by an off-center mount. Mark its axes on the silkscreen and update the axis mapping in firmware.
- Keep copper out of the area under U1's antenna on all layers, and keep it as far from S1's metal body as the datasheet allows. **Test BLE range inside the closed enclosure on the harness early.**

---

## 6. Open questions

1. **Remaining caliper measurements:** small hole near the button end and the half-round notch on the non-tab edge near the USB end (positions and diameters), if the enclosure uses them. Everything else is now measured.
2. **Were the old LEDs plain RGB** (6-pad 5050 driven by Q1–Q3)? If the optics depend on the exact light-emitting point, compare the WS2812B die position against the old LED.
3. **S1 part selection:** find a side-push tact switch matching 4.66 × 4.50 × 1.58 mm with ~0.4 mm travel, and check its pad layout against the old footprint. Prefer a firm actuation force (≥ 1.6 N), so the enclosure can't hold it down by accident (r6 item 4).
4. ~~ISP1807 pin check~~ **Done in r7** (section 0a). Still to settle: the **fab's via-in-pad option and cost** (needed for USB), and whether to keep USB data at all. Without it: no USB serial console or recovery; charging and BLE updates still work.
5. ~~LSM6DSO32 pinout~~ **Done in r7: pin-for-pin compatible.** Still to check: **stock** (LCSC/Digikey).
9. **U6 LDO choice:** confirm TPS7A0233 (or an equivalent nA-Iq 3.3 V LDO) dropout, package and stock.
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
