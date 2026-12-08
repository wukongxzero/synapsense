# SynapSense firmware: what every part does

Board: Seeed XIAO nRF52840 Sense (LSM6DS3TR-C IMU), Arduino framework on the mbed core, PlatformIO.
Line numbers refer to commit `2da57a6`. Spec = `docs/SynapSense_Seizure_Detection_Project_Description.pdf`.

## The whole thing in one picture

```
Ticker ISR (every 10 ms)          loop()  (normal code, runs as fast as it can)
  isrTickCount++   ────────►  new tick? ──► count missed ticks
                                  │
                                  ▼
                            readIMUBurst()  ── one 12-byte I2C read: gyro + accel
                                  │
                                  ▼
                            pushSample()    ── ring buffer of the last 250 samples (2.5 s)
                                  │ every 125 samples (1.25 s)
                                  ▼
                            extractFeatures() ── RMS of the shaking + dominant frequency (FFT)
                                  │
                                  ▼
                            detector.update() ── candidate? 3 in a row? → ALERT
                                  │
                                  ▼
                            onSeizureAlert()  ── red LED on, #ALERT line, event queued for the phone
```

Three numbers are design choices; everything else follows from them or from the datasheet:
**100 Hz** sampling, **2.5 s** windows (250 samples), **50 % overlap** (a new window every 125 samples).

---

## `src/main.cpp`

### Settings (lines 1–25)
| Line | What | Why |
|---|---|---|
| 9 | `#define RECORD_CSV` | prints every sample + one `#FEAT` line per window over USB. Comment it out for the final watch: less work, and nothing waits on USB |
| 11 | `LSM6DS3 myIMU(I2C_MODE, 0x6A)` | the onboard IMU at I2C address 0x6A (on the internal bus `Wire1`) |
| 13–15 | `SAMPLE_RATE_HZ = 100`, period 10,000 µs / 10 ms | choice: spec allows 25–100 Hz; seizure shaking is a few Hz, so 100 Hz is far above Nyquist |
| 17–18 | `WINDOW_SIZE = 250`, `STEP_SIZE = 125` | choice: 2.5 s windows (spec allows 2–5 s), new decision every 1.25 s |
| 19 | `FFT_SIZE = 256` | FFT needs a power of 2; 250 samples are zero-padded to 256 → bin width 100/256 ≈ 0.39 Hz |
| 22–23 | register addresses `CTRL3_C` 0x12, `OUTX_L_G` 0x22 | from the datasheet register map; gyro data starts at 0x22, accel follows at 0x28 |
| 24–25 | `ACCEL_SCALE_G` (0.000122 g per count), `GYRO_SCALE_DPS` (0.0175 dps per count) | datasheet Table 3 sensitivities for ±4 g and ±500 dps. Looked up, not computed |

### Data types (lines 27–40)
- **`ImuSample`**: one reading: time in ms + accel x/y/z (g) + gyro x/y/z (deg/s). 28 bytes.
- **`WindowFeatures`**: the numbers computed for one 2.5 s window: mean magnitude, energy, RMS, dominant frequency, FFT peak size, and whether the window is valid (no gaps).

### Ring buffer (lines 42–71)
- **`ringBuffer[250]`**: always holds the latest 2.5 s. New samples overwrite the oldest.
- **`pushSample(sample)`** (l.55): stores the sample at `writeIndex`, moves the index on with `% 250` (wraps 249 → 0 like a clock), and returns **true** when a window is ready: first at sample 250, then every 125 samples.
- **`getWindowSample(i)`** (l.68): reads the window in time order; `i = 0` is the oldest sample, `i = 249` the newest. Hides the wrap-around.
- **`prevHalfErrors` / `currHalfErrors`** (l.48–49): gap counts for the two 125-sample halves of the current window. A window is valid only if **both** are 0 (overlapping windows share halves, so one count per window would forget a gap).

### `toInt16(low, high)` (line 51)
Joins two bytes from the IMU (low byte first) into one signed 16-bit number. Casts up before shifting so nothing is lost.

### `computeFFT(vReal, vImag, n)` (line 73)
A standard radix-2 FFT, in place:
1. **Bit-reversal reorder** (first loop): puts the samples in the order the butterflies need.
2. **Butterflies** (nested loops): combines pairs of values with rotating "twiddle" factors (cos/sin), doubling the block size each pass.
After it runs, `vReal[k]` and `vImag[k]` are the real (cosine) and imaginary (sine) parts of frequency bin `k`.
Same result as the course's CMSIS `arm_rfft_fast_f32` (Rec 8) or arduinoFFT's `compute()` (FFT/BLE guide).

### `extractFeatures(isWindowValid)` (line 117)
Turns 250 samples into a few numbers:
1. For each sample, **acceleration magnitude** √(ax² + ay² + az²): one number per sample, independent of how the wrist is turned.
2. **Subtract the window mean**: removes gravity (≈ 1 g), so only motion remains.
3. **Energy / RMS** of what's left: how hard the wrist is moving.
4. **Hann window** on the samples: tapers the ends so the FFT doesn't smear energy across bins.
5. **Zero-pad** 250 → 256, run `computeFFT`.
6. **Peak search** over bins 1…128 (skip bin 0 = DC): magnitude √(re² + im²); the biggest bin × 100 / 256 = **dominant frequency** in Hz.
Returns a `WindowFeatures`. The arrays are `static` so the 3 KB of buffers aren't on the stack.

### Alert output (lines 168–180)
- **`detector`**: the S4 detector object (see `detector.h`).
- **`onSeizureAlert(timestamp_ms)`** turns on the active-low red LED, queues the event time in `phoneAlerts`, and prints `#ALERT,t_ms=…` when USB logging is open.
- **`phoneAlerts.poll()`** services ArduinoBLE between sampling ticks. A subscribed phone gets `ALERT,<timestamp_ms>` once for each queued event. While disconnected the newest unsent event replaces the previous one. The [phone test](../README.md#test-the-watch-with-a-phone) lists the device name, UUIDs, and expected output.

### Timer (lines 182–189)
- **`sampleTicker`**: hardware timer, fires `onSampleTick()` every 10 ms.
- **`onSampleTick()`**: the only interrupt handler. It does one thing: `isrTickCount++`. Everything slow (I2C, printing, maths) happens in `loop()`, never in the interrupt.
- A **counter, not a true/false flag**: if `loop()` is ever late, it sees "3 new ticks" and counts 2 as missed, instead of silently losing them.

### `readIMUBurst(tickIndex, out)` (line 191)
1. **One I2C transaction** reads all 12 data bytes from 0x22: gyro X/Y/Z then accel X/Y/Z, all from the same instant.
2. If the read fails it returns `false` and decodes nothing (no garbage samples).
3. Timestamp = tick number × 10 ms (exact; not "when the loop got round to it").
4. Each pair of bytes → `toInt16` → × sensitivity → g or deg/s.

### `setup()` (line 208)
In this order, and the order matters:
1. Serial (only if `RECORD_CSV`), LEDs off.
2. **IMU settings before `begin()`**: ±4 g, ±500 dps, 104 Hz output rate, 50 Hz anti-alias filter (half of 100 Hz = Nyquist). The library's own defaults (416 Hz, ±16 g, ±2000 dps) would be wrong.
3. `myIMU.begin()`: if the IMU doesn't answer, blink red forever (fail loudly).
4. `Wire1.setClock(400000)`: fast I2C on the IMU's own bus (`Wire1`, not `Wire`).
5. **BDU on** (CTRL3_C bit 6): the IMU won't update a value halfway through our read.
6. Start BLE advertising, then start the 10 ms sampling timer. A failed radio startup leaves local detection and the red LED available.

### `loop()` (line 244)
Runs over and over; does real work only when a new tick has arrived:
1. Copy the tick count with interrupts briefly off (so the copy can't be torn).
2. `!=` check for new ticks; **missed = new ticks − 1**, added to `currHalfErrors`.
3. Read the IMU. If it fails: count it as a read error **and** as a gap, skip this sample.
4. At sample 125 (only once, at start-up): shift the error count into `prevHalfErrors` so the first window is judged correctly.
5. `pushSample()`. With `RECORD_CSV`, print the sample as a CSV line.
6. When a window is ready:
   - toggle the blue LED (heartbeat: every 1.25 s),
   - validity = both halves error-free,
   - `extractFeatures()` (timed with `micros()` → `calc_us`),
   - `detector.update(...)`; on an alert, `onSeizureAlert()`; red LED off again once the detector is back to Normal,
   - slide the half-window error counts,
   - print one `#FEAT` line: `valid, mean_g, energy, rms_g, dom_hz, peak_mag, read_err, state, count, calc_us`.

---

## `src/detector.h`: the S4 detector

Pure C++ (no Arduino), so the same code runs in the laptop tests.

### Settings (lines 17–22): starting values, tune from recordings
| Name | Value | Meaning |
|---|---|---|
| `RMS_ON_G` | 0.30 g | shaking must be at least this strong to *start* suspecting |
| `RMS_OFF_G` | 0.20 g | once suspecting, this lower level is enough to *keep* counting (hysteresis: no flicker around one threshold) |
| `BAND_LO_HZ` / `BAND_HI_HZ` | 2.5–6.5 Hz | the rhythm must be in this band (walking is slower, small vibrations faster) |
| `CONFIRM_WINDOWS` | 3 | windows in a row before alerting ≈ 5 s of shaking |
| `COOLDOWN_WINDOWS` | 24 | Minimum valid windows after an alert. Rearming also requires a valid window at or below the reset threshold, or outside the frequency band. |

### States
```
NORMAL ──candidate──► SUSPECT (count 1, 2, …) ──3 in a row──► ALERT ──► COOLDOWN (24 windows + release seen) ──► NORMAL
   ▲                      │
   └── not a candidate ───┘ (count resets)
```
- **Candidate** = rhythm in the band **and** RMS above 0.30 g to start an episode, or above 0.20 g to keep it active.
- **`update(valid, rms, hz)`** is called once per window and returns `Event::Alert` **only on the one window** where the confirm count is reached.
- **Invalid windows** (gaps) return immediately: they neither count towards an alert nor reset the count, because a window with missing samples is no evidence either way.
- `state()`, `count()`, `alerts()` are read-only views used for printing and tests.

---

## `test/test_detector/test_detector.cpp`: 12 laptop tests
Run: `pio test -e native`. Each test is one rule:

| Test | Rule it proves |
|---|---|
| rest never alerts | 200 calm windows → 0 alerts |
| alert after exactly confirm windows | 2 shaking windows → nothing; the 3rd → alert |
| long seizure gives one alert | continuous shaking across 12 cooldown periods → exactly 1 alert |
| rearming requires a valid release | motion above the lower threshold and invalid quiet windows keep the original episode active |
| release during cooldown allows a separate event | a valid release is remembered even if the next motion starts before the cooldown expires |
| rearms after cooldown | after the cooldown a new seizure alerts again (2 total) |
| short burst does not alert | 2 shaking windows then calm → back to normal, no alert |
| wrong frequency is not candidate | strong but 1.5 Hz (walking) or 12 Hz → no alert |
| weak rhythm is not candidate | right frequency, just under 0.30 g → no alert |
| hysteresis | between 0.20 and 0.30 g keeps counting once started |
| invalid windows hold state | gap windows don't reset the count |
| band edges inclusive | exactly 2.5 Hz and 6.5 Hz count |

---

## `tools/feat_summary.py`: tuning the thresholds
Reads recorded serial logs (one per activity), takes the `#FEAT` lines, and prints per activity: RMS spread, median dominant frequency, % of windows that would be candidates with the current `detector.h` values, the longest run of candidates, and the number of alerts.
**Goal:** shaking → long runs and ≥ 1 alert; rest / walking / typing / brushing teeth → longest run below 3 and 0 alerts.

```
pio device monitor -b 115200 > logs/shaking.log     # ~60 s per activity, Ctrl+C
python3 tools/feat_summary.py logs/*.log
```

---

## Known limitations (say these in the report)
- The 100 Hz timer and the IMU's own 104 Hz clock are two clocks; about 4 IMU samples per second are never read. Fix if needed: the IMU's data-ready interrupt (INT1, pin P0.11).
- The mbed Ticker runs from the 32.768 kHz RTC, so "10 ms" is really about 9.98 or 10.01 ms (≈ 0.2 % off). Harmless for the detector.
- Thresholds are starting values until tuned on recordings.
- Only accelerometer features are used; the gyro is read but not yet in the decision.
