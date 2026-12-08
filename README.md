# SynapSense

RTES (ECE-GY 6483) project: wrist-worn IMU device on the Seeed XIAO nRF52840 Sense (PlatformIO, Arduino framework).

## Build and flash

```bash
pio run                      # build
pio run -t upload            # flash (double-tap reset if the port doesn't show up)
pio device monitor           # serial monitor at 115200
```

On the prepared Windows checkout, run `.\.venv\Scripts\pio.exe` from this folder in place of `pio`. The project caches its board packages in `.pio/core`.

## Test the watch with a phone

1. Power the XIAO nRF52840 Sense and open the serial monitor at 115200. After the first full sampling window, the blue LED toggles about every 1.25 seconds. A rapidly blinking red LED at startup signals an IMU initialization failure.
2. In nRF Connect for Mobile, scan for **SynapSense** and connect. Open service `a81c0001-8a38-4de4-9770-0ac1aab72d9b` and enable **Notify** on characteristic `a81c0002-8a38-4de4-9770-0ac1aab72d9b`. Select text or UTF-8 to read messages. Its initial readable value is `READY`.
3. Start at rest, then move the board rhythmically by hand. On a confirmed event the red LED lights, the serial monitor prints a line such as `#ALERT,t_ms=6250`, and the phone receives `ALERT,6250`. The number is milliseconds since sampling started. Save the matching serial line and phone notification for the report.
4. Keep the same motion going past 30 seconds. The red LED should stay on and the phone should still show just one alert. Stop moving the board. The detector rearms after at least 30 seconds of valid windows and one valid window showing the motion has ended. When the serial state returns to `normal`, repeat the motion and check for a second notification.

Sampling and the red LED continue without a phone. The board keeps the latest unsent alert in RAM until a phone subscribes and the BLE stack accepts the notification. A reconnect alone does not replay a sent alert. If BLE startup fails, the serial diagnostic is `#BLE,start_failed`.

Run the detector and notification unit tests with `pio test -e native` on a computer with GCC and G++ on its PATH.

## Layout

- `src/` firmware
- `platformio.ini` board and build settings
