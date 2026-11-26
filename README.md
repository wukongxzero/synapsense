# SynapSense

RTES (ECE-GY 6483) project: wrist-worn IMU device on the Seeed XIAO nRF52840 Sense (PlatformIO, Arduino framework).

## Build and flash
```bash
pio run                      # build
pio run -t upload            # flash (double-tap reset if the port doesn't show up)
pio device monitor           # serial monitor at 115200
```

## Layout
- `src/` firmware
- `platformio.ini` board and build settings
