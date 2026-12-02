# Smart golf grip — Seeed Studio XIAO ESP32C3

The firmware scans the existing tactile sensor (now 9 × 7: lead A9 is broken and unused) through two multiplexers
and reads an LSM6DSOX IMU. USB-C carries the data to `heatmap.py`.

These directions assume **two CD74HC4067 / 74HC4067 16-channel breakout boards**
and a passive resistive tactile matrix, inferred from the original sketch. Check
the markings on your mux chips before wiring. The **74HCT4067** requires a higher
supply voltage and is unsuitable for this 3.3 V wiring. See the
[TI datasheet](https://www.ti.com/lit/ds/symlink/cd74hc4067.pdf).

## Why the connections change

The XIAO has **14 edge pins: 11 GPIO + 5V + 3V3 + GND**. The original sketch
used 12 GPIO: eight mux select lines, one sensor drive, one analog input, and
two I²C lines. A breadboard distributes connections but adds no GPIO.

The new wiring needs **10 GPIO**:

- Mux A's SIG was always driven HIGH; connect it directly to **3V3** instead.
- Mux B only uses channels 0–6; hold its **S3 at GND** and control only S0–S2.
- D1 reads the sensor; seven GPIO select mux channels; two run I²C (SDA on D0, SCL on D5).
- D4 is unused: on this build its header joint is faulty, so IMU SDA moved to D0.

The board labels and GPIO mapping below follow
[Seeed's XIAO ESP32C3 pinout](https://wiki.seeedstudio.com/XIAO_ESP32C3_Getting_Started/).

## Wiring

Disconnect USB and any battery before rewiring. For initial testing, power the
XIAO through USB-C and use its **3V3** and **GND** pins as breadboard rails.
Connect every module to these same rails. **Leave the XIAO's 5V pin unused.**
Bridge split breadboard rails where needed; opposite-side rails are usually
separate. Each connected group of five breadboard holes is one electrical node.

### Battery: PKCELL LP801735, 3.7 V, 400 mAh

This build uses the PKCELL battery covered by the user-supplied
[Adafruit-hosted 2016 datasheet](https://cdn-shop.adafruit.com/product-files/3898/3898_specsheet_LP801735_400mAh_3.7V_20161129.pdf).
The XIAO accepts a single-cell 3.7 V lithium battery through its **underside battery +/−
pads**, separate from the 14 edge pins. Use a mating battery connector with
leads soldered to those pads, checking polarity against
[Seeed's battery connection diagram](https://files.seeedstudio.com/wiki/XIAO_WiFi/battery_connect.png).
Do not solder directly to the pouch cell. The power path is:

```text
Battery + ── XIAO battery + pad
Battery − ── XIAO battery − pad

XIAO 3V3 ── shared 3.3 V rail / wire branches ── muxes, IMU, Mux A SIG
XIAO GND ── shared ground rail / wire branches
```

The XIAO regulates the battery voltage for the circuit. **Do not connect the
battery directly to the 3V3 rail, the muxes, or a GPIO.** A full cell reaches
4.2 V. A breadboard or prototyping board is not needed electrically; soldered,
insulated wire branches can provide the shared power connections.

**The published charging ratings are compatible.** Page 2 of the supplied
datasheet lists a 4.2 V charge cutoff, 200 mA standard charging current (0.5C),
and **400 mA maximum charging current (1C)**. Seeed specifies approximately
**380 mA** charging current for the XIAO ESP32C3: faster than the cell's standard
charge rate, but below its stated maximum. An additional charging board is not
required for this battery/board combination on these published specifications.

Connect the battery through a matching connector/pigtail to the underside
battery pads, observing the marked +/− polarity. USB-C powers the XIAO's
built-in charger; Seeed permits USB and a battery to be connected together.
The cell's specified charging temperature is **0–45°C**. These directions apply
to the supplied datasheet, not every battery sharing the LP801735 model name.

Sources: [Seeed specifications and battery usage](https://wiki.seeedstudio.com/XIAO_ESP32C3_Getting_Started/),
[supplied PKCELL specification, page 2](https://cdn-shop.adafruit.com/product-files/3898/3898_specsheet_LP801735_400mAh_3.7V_20161129.pdf).

The current firmware sends data over **USB only**. A battery can power the grip,
but battery-only operation will not deliver heatmap data to the computer;
untethered streaming needs a future BLE or Wi-Fi transport change.

### Board orientation

Component side facing you, USB-C at the top. This shows the XIAO edge pins;
use the labels on each mux breakout rather than assuming a matching pin order.

```text
                          USB-C
                    ┌───────────────┐
 IMU SDA      D0/2  │               │ 5V       unused
 sensor ADC   D1/3  │     XIAO      │ GND      ground rail
 Mux A S0     D2/4  │   ESP32C3     │ 3V3      3.3 V rail
 Mux A S1     D3/5  │               │ D10/10   Mux B S2
 unused       D4/6  │               │ D9/9     Mux B S1
 IMU SCL      D5/7  │               │ D8/8     Mux B S0
 Mux A S2     D6/21 │               │ D7/20    Mux A S3
                    └───────────────┘
                    label/GPIO number
```

### Move the old ESP32 wires

“Old” numbers are GPIO numbers from the original `tactile_stream.ino`.
**D labels and GPIO numbers differ**: for example, XIAO D1 is GPIO3.

| Connection | Old ESP32 GPIO | New XIAO connection | New GPIO |
| --- | --- | --- | --- |
| Mux A S0 | 18 | D2 | 4 |
| Mux A S1 | 19 | D3 | 5 |
| Mux A S2 | 21 | D6 | 21 |
| Mux A S3 | 22 | D7 | 20 |
| Mux A SIG / COM | 13 | **3V3 rail** | — |
| Mux B S0 | 23 | D8 | 8 |
| Mux B S1 | 25 | D9 | 9 |
| Mux B S2 | 26 | D10 | 10 |
| Mux B S3 | 27 | **GND rail** | — |
| Mux B SIG / COM | 34 | **4.7 kΩ resistor → D1**, as below | 3 |
| IMU SDA | 33 | **D0** (D4 is faulty on this board) | 2 |
| IMU SCL | 32 | D5 | 7 |

Keep the two mux select buses separate. Do not connect their S0–S2 pins together:
the firmware selects the row and column independently.

### Power, enable, and sensor leads

| Module connection | Connect to |
| --- | --- |
| Both mux VCC pins | 3V3 rail |
| Both mux GND pins | GND rail |
| Both mux EN / E pins | GND rail; LOW enables the switches |
| Mux A SIG / COM | 3V3 rail |
| Mux B S3 | GND rail |
| Sensor A0–A8, the long side | Mux A channels C0–C8, respectively (A9 / C9 is broken and no longer scanned) |
| Sensor B0–B6, the seven-lead side | Mux B channels C0–C6, respectively |
| Unused mux channels | Leave unconnected |
| Adafruit LSM6DSOX VIN | 3V3 rail |
| LSM6DSOX GND | GND rail |
| LSM6DSOX SDA / SCL | XIAO D0 / D5 |

Channel labels may read `C0`, `CH0`, or `I0`. “Sensor A0” means a sensor lead,
not the XIAO's analog A0 pin. The mux enable and select behavior is documented in
the [TI truth table](https://www.ti.com/lit/ds/symlink/cd74hc4067.pdf).

For the Adafruit IMU breakout, use **VIN**, not the regulator output `3Vo`.
Its standard I²C setup can leave CS and the address pin at their default levels;
the firmware tries both 0x6A and 0x6B. If using a different LSM6DSOX module,
follow its power labels, hold CS HIGH for I²C, and ensure SDA/SCL pull-ups go to
3.3 V. INT1/INT2 are unused. See
[Adafruit's pinout guide](https://learn.adafruit.com/lsm6dsox-and-ism330dhc-6-dof-imu/pinouts).

### Analog readout: two resistors

Use this exact network for the documented build. If the old setup has a
pull-down resistor, remove or relocate it so the final circuit matches this
diagram; do not leave an extra resistor from Mux B SIG directly to ground.

```text
 3V3 ── Mux A SIG
           │ selected row channel
       sensor A lead
           │
     pressure-sensitive resistance
           │
       sensor B lead
           │ selected column channel
       Mux B SIG ──[ 4.7 kΩ ]──┬── XIAO D1 / GPIO3
                              │
                           [ 10 kΩ ]
                              │
                             GND
```

The 10 kΩ resistor provides a defined LOW reading with no conductive sensor
path. Pressure should lower the sensor resistance and raise the reading. The
4.7 kΩ resistor also limits the maximum ADC voltage to about
`3.3 × 10 / (4.7 + 10) = 2.24 V`, ignoring mux and sensor resistance.

This matters because the ESP32-C3 ADC's documented range at 11 dB attenuation
is about **0–2.5 V**, even though the board uses 3.3 V logic. The firmware sets
that attenuation and retains 12-bit readings (0–4095). See
[Espressif's ADC reference](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html).
With this resistor network, even a strong press need not reach 4095.

D8/GPIO8 and D9/GPIO9 are boot strapping pins. Connect them only to the mux
select inputs shown; do not add pull-downs or other loads. Release the BOOT
button during normal operation. If attached hardware prevents startup,
disconnect those two select wires and check the mux power and connections.
D0/GPIO2 is another strapping pin. It now carries IMU SDA because D4 is faulty on
this board; the IMU breakout's pull-up holds it HIGH at reset, which is safe. See
[Seeed's strapping pin notes](https://wiki.seeedstudio.com/XIAO_ESP32C3_Getting_Started/#strapping-pins).

## Upload the firmware

1. In Arduino IDE's Boards Manager, install **esp32 by Espressif Systems**.
   This project targets the **XIAO_ESP32C3** board definition; the local core
   inspected during this migration was 3.3.12.
2. Install **Adafruit LSM6DS** in Library Manager, including its dependencies:
   **Adafruit BusIO** and **Adafruit Unified Sensor**.
3. Open `tactile_stream.ino`. Arduino expects it in a folder named
   `tactile_stream`; accept its offer to create/move it into that folder if
   prompted. `heatmap.py` stays in this project directory.
4. Select **Tools → Board → esp32 → XIAO_ESP32C3** and
   **USB CDC On Boot → Enabled**. Select its USB port and upload.
5. If it will not upload, hold **BOOT**, press and release **RESET**, then
   release BOOT. Select the USB port again if it changed, and retry.
6. Open Serial Monitor at **460800**. Per scan, expect a `T,` timestamp line,
   an `F,` line with 63 numbers, then nine `T,` + `I,` pairs (six IMU values each),
   plus `#` status messages (see [Serial format](#serial-format)). If the IMU is
   absent, tactile scanning still runs. Reset after opening the monitor to see startup
   messages if needed, then **close Serial Monitor** before running Python.

The board selection and USB setup are described in
[Seeed's getting started guide](https://wiki.seeedstudio.com/XIAO_ESP32C3_Getting_Started/).
The code uses native USB `Serial`; D6 and D7 are mux control pins, so do not
attach a UART adapter to them.

## Run the heatmap

From this project directory:

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python heatmap.py
```

Auto-detection supports the XIAO's native USB port on macOS (`cu.usbmodem*`),
Linux (`ttyACM*`), and Windows (Espressif/Seeed USB vendor ID). Legacy ESP32
USB-to-UART names still work. If several possible boards are connected, specify
one explicitly. List ports with `python -m serial.tools.list_ports -v`.

```sh
python heatmap.py --port /dev/cu.usbmodemXXXX  # macOS: replace with actual port
python heatmap.py --port /dev/ttyACM0         # Linux example
python heatmap.py --port COM3                # Windows example
python heatmap.py --demo                     # exercise UI without hardware
```

On Windows, activate the environment with `.venv\Scripts\activate` instead.
Leave the grip untouched during initial calibration. Press **c** to recalibrate,
**r** to inspect raw values, **n** for cell numbers, and **+ / -** for sensitivity.
The displayed percentage is a relative signal above baseline, not calibrated
force or physical pressure.

## First hardware check

1. Check both breadboard power rails and all grounds. Confirm both EN pins
   and **only Mux B's S3** are grounded; Mux A's S3 goes to D7.
2. With a multimeter, check approximately 3.3 V between the rails and confirm
   the ADC readout is wired through the two resistors above.
3. Run the heatmap, let it calibrate, then press different sensor locations.
   Raw readings should rise under pressure. Constant/noisy readings suggest
   a missing pull-down, disabled mux, or incorrect SIG/select wiring.
4. If row A8 fails, check Mux A S3 → D7 (A8 is the only row that sets S3 HIGH). If columns fail, check Mux B
   S3 → GND and the order S0 → D8, S1 → D9, S2 → D10.
5. Tilt the IMU and look for changing acceleration values. An IMU warning
   calls for checking VIN, GND, SDA/D0, SCL/D5, and its I²C mode.
6. If the map is mirrored or upside down, change `B0_ON_RIGHT` or `A0_AT_TOP`
   in `heatmap.py` to match the physical lead orientation.

This migration preserves the existing passive-matrix scan method; it does not
correct matrix ghosting when multiple points conduct at once. Final noise,
settling time, resistor tuning, and IMU behavior need verification on the
assembled grip.

## Serial format

One text line per item over USB serial (460800 baud). For every scan the firmware sends:

```text
T,<start_us>,<end_us>            capture time of the NEXT line (micros() since boot)
F,<63 raw readings>              0-4095, row-major: A0B0, A0B1 ... A0B6, A1B0 ... A8B6
T,<start_us>,<end_us>            } nine times: one IMU sample read after each row,
I,ax,ay,az,gx,gy,gz              }   accel m/s^2 (±16 g), gyro rad/s (±2000 dps)
```

- `F` and `I` lines have exactly the same format as before, so `heatmap.py`
  works unchanged: it skips lines it doesn't recognise (`T`) and keeps the
  latest `I` sample.
- For an `F` line, `start_us`/`end_us` are the start and end of the scan. Rows
  are evenly spaced in time, so row *a* was read at about
  `start + (a + 0.5) / 9 × (end − start)`. For an `I` line they bracket the
  I²C read.
- `micros()` wraps every ~71.6 minutes; readers must unwrap it
  (`swing_dashboard.py` does).
- Status lines start with `#`. At boot the firmware sends
  `#CFG,rows=9,cols=7,accel_g=16,gyro_dps=2000,odr_hz=833,imu_per_frame=9,ts=us`.
  The dashboard checks rows/cols against `dashboard_config.json` and warns on a mismatch.
- Every 5 s the firmware also sends `#IMU,ok` or `#IMU,missing - ...`. A missing IMU is
  retried every 2 s, so fixing a loose wire doesn't need a RESET. The dashboard's status
  light turns amber ("Live · no IMU data") when pressure frames arrive without IMU samples,
  and the Record button refuses to start until IMU data comes back.
- The IMU runs at 833 Hz (accel and gyro). The firmware scans continuously
  (the old `delay(10)` is gone). The LSM6DSOX's true full scale is about
  156.9 m/s² (16 g) and 40.0 rad/s (2294 °/s). A full-speed swing can still
  reach that near impact; the dashboard flags clipped samples.

Changes from the original firmware (commit `5f6f757`): IMU set to ±16 g /
±2000 dps / 833 Hz (library defaults were ±4 g / 104 Hz); IMU read after every
row instead of once per frame; `delay(10)` removed; `T` timestamp lines added.

## Validation performed

The updated port detection passed eight scenarios covering native USB on
macOS/Linux/Windows, legacy serial adapters, and ambiguous or missing boards.
A pseudo-terminal stream verified the 70-cell order, IMU parsing, and malformed
frame handling. The demo heatmap also rendered successfully.

The GPIO, mux scan, ADC, USB serial, and I²C setup compiled against the installed
XIAO ESP32C3 core 3.3.12 in a temporary copy with IMU calls removed. No physical
hardware was tested or flashed during this migration. (Update: the complete sketch,
including the Adafruit LSM6DS calls and the timestamp changes above, compiles with
core 3.3.12 and the Adafruit LSM6DS / BusIO / Unified Sensor libraries.)

## Swing dashboard

`swing_dashboard.py` is a browser dashboard (Dash + Plotly) that records and
replays swings: a stick-figure golfer driven by the IMU's timing, the tapered
pressure map, a sweet-spot gauge, and a pressure timeline. Settings live in
`dashboard_config.json` (keys starting with `_` are notes).

```sh
python -m pip install -r requirements.txt
python swing_dashboard.py                    # live from the grip; opens http://127.0.0.1:8050
python swing_dashboard.py --port /dev/cu.usbmodemXXXX
python swing_dashboard.py --replay           # no hardware: a synthetic golfer swings every ~10 s
python swing_dashboard.py --replay swings/FILE.json   # stream a saved swing through detection
python swing_dashboard.py --measure          # report the real frame / IMU rate and exit
python swing_dashboard.py --generate 4       # headless: 4 synthetic swings, checked against truth
python swing_dashboard.py --verify swings/*.json      # headless: re-detect saved swings, compare
```

The dashboard needs **dash ≥ 4.5.2 and plotly ≥ 5.15** (tested with dash 4.5.2 +
plotly 5.15.0 and 7.2.0). Anaconda often ships an older plotly; in that
environment run `python -m pip install -U -r requirements.txt`. The dashboard
checks the versions at startup and says what to upgrade.

Close the Arduino Serial Monitor (and `heatmap.py`) first: only one program can
own the port. Live swings are saved in `swings/`; demo and replay swings go to
`swings_demo/` so they never mix with real data. Deleted swings are moved to
`<folder>/deleted/`, not erased.

**Calibrate** (sidebar) runs the team procedure per player:
1. 3 s hands-off baseline.
2. 5 s max comfortable squeeze.
3. 3 s address hold: address pressure plus the IMU's rest reference (gravity, gyro offset, noise).
4. Three warm-up swings at ~60% speed, which tune the swing-detection thresholds.

The profile is saved under `players` in the config with a timestamp, and becomes
`active_player`. All pressures are then shown as **% of that player's range**:
0% = baseline, 100% = max squeeze, per node and in total. Lead and trail are each
% of that hand's own max. Until a player is calibrated, the dashboard falls back
to heatmap.py's scale (100% = ADC 4095) and says "uncalibrated".

**Lead / trail:** rows from the butt end up to `hands.split_row` (A0–A4) are the
lead hand, the rest (A5–A8) are the trail hand. The lead hand is the top hand for
left-handed golfers too. `handedness` only changes the hand labels and mirrors
the golfer; swing detection works in either direction.

**Detection** (from the IMU, same code live and in replay):
- *Address* is |gyro| below `still_gyro_rads`.
- *Takeaway* is where motion starts after the last still moment.
- *Top* is where rotation about the swing's main axis (found with SVD) reverses.
- *Impact* is the sharpest acceleration jolt near the gyro peak, or near the
  clipped stretch if the gyro clipped. If there's no jolt, it falls back to the
  gyro peak or the centre of the clipped stretch. A pressure spike is recorded as
  a supporting cue.
- *Follow-through* runs from impact until the grip is still again.

Each swing keeps 2.0 s before and 1.0 s after impact (`capture` in the config).

**Record swing button (slow swings).** Automatic detection only fires when rotation
passes 12 rad/s (about 2 turns per second) and the downswing takes under 0.6 s, so
slow, careful swings (for example while the grip is tethered by wires) are never
picked up. For those, press **Record swing** in the sidebar, or the **R** key:

1. A 3 s countdown gives you time to take your address.
2. Recording runs until the club has turned at least 180° in total and then stays
   still for 1 s. Picking the club up doesn't stop it. **Stop** (or **R** again)
   ends it early; it always stops after 12 s.
3. The same analysis runs on the recording, with no speed trigger: the peak is the
   fastest moment, and the "moving" and "still" thresholds are 12% and 6% of that
   peak. Timing limits are relaxed (downswing up to 4 s).

The swing is saved like any other, with `trigger.mode = "manual"` and the recording's
start/stop times. Its window runs from 1 s before takeaway to 0.5 s after the finish,
so it can be longer than the automatic 2 s + 1 s. Automatic detection is paused while
recording. All settings are in the `manual` section of the config. In `--replay`
mode the button makes the synthetic golfer do a slow swing.

**Sweet-spot bands** in `dashboard_config.json` are **placeholders**. Each one has
a `basis` note saying which reported pattern it follows (Mucklow / Golf Digest;
Zhang et al. 2024, *Sci. Rep.*). Tune them with real swings.

### Swing file format

One JSON file per swing, `swings/<YYYYMMDDTHHMMSS>_<player>_<NNNN>.json`.
`format` = `"smart-golf-grip-swing"`, `format_version` = 1. All times are
**seconds relative to impact** (impact = 0). Absolute device time is
`window.t_ref_device_us + t × 10⁶` µs.

| Field | Contents |
|---|---|
| `swing_id`, `swing_number`, `player`, `handedness`, `recorded_at` | identity; `recorded_at` is ISO-8601 local time of impact |
| `source` | `live`, `synthetic` or `replay` (`replay_of` = original id) |
| `trigger` | `{mode: "auto"}`, or for the Record button `{mode: "manual", stop_reason, start, stop, settings}` (times relative to impact) |
| `timestamps` | `device_us` (firmware `T` lines) or `host` (old firmware: PC arrival time) |
| `sensor` | rows, cols, orientation flags, dimensions, `order` (index = a·cols + b), `split_row`, `lead_nodes` |
| `imu_config` | ranges, data rate, clip thresholds used for the flags below |
| `window` | `pre_impact_s`, `post_impact_s` (2.0 / 1.0 for automatic swings, variable for Record-button swings), `t_ref_device_us` |
| `calibration` | the full player profile used: per-node `baseline`, `max`, `span`; `total/lead/trail_max_adc`; `address` pressures; `imu_rest`; tuned `detection`; `created_at` |
| `detection_settings`, `processing` | thresholds and noise settings in effect |
| `pressure.t` | frame time = middle of the scan; `t_scan_start` / `t_scan_end` give per-row timing |
| `pressure.raw` | frames × 63 raw ADC readings (unsmoothed) |
| `pressure.norm_pct` | frames × 63: `(raw − baseline) / span × 100`, unclipped, unsmoothed |
| `pressure.total_pct`, `lead_pct`, `trail_pct` | sum of above-baseline counts / calibrated max × 100 (no deadband or smoothing) |
| `pressure.lead_share` | lead / (lead + trail) above-baseline counts, `null` when no pressure |
| `imu.t`, `accel_ms2`, `gyro_rads` | samples × 3, chip axes, as sent by the firmware |
| `imu.accel_clipped`, `gyro_clipped` | samples × 3 of 0/1: \|value\| ≥ clip threshold |
| `imu.progress` | swing progress used by the golfer: 0 address, 1 top, 2 impact, 3 finish |
| `phases` | list of `{name, start, end}`: address, backswing, top, downswing, impact, follow_through |
| `events` | `takeaway`, `top`, `finish` (null if not still within the window), `impact.method` (`accel_jolt` / `gyro_peak` / `gyro_clip_center`) and `impact.cues`, `backswing_s`, `downswing_s`, `peak_gyro_rads`, `gyro_clipped`, `swing_axis` |
| `metrics` | `peak_*_pct`, `sweet_spot_fraction` (share of frames in band), `sweet_spot_dot`, `steadiness` (RMS / max drift from address total, score) |

Metrics use the configured noise settings; the stored `raw`, `norm_pct` and
`*_pct` arrays never do, so models can be trained on the unprocessed signal.
