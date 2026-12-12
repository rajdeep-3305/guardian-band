# Guardian Band — Autonomous Wrist-Worn Fall Detection System

> **Ongoing B.Tech Final Year Project** — Dept. of Electrical Engineering, NIT Durgapur (Sep 2026 – Apr 2027).

Guardian Band is a wrist-worn fall detector built around the Seeed XIAO ESP32-C3. It samples a 6-axis IMU at 100 Hz, runs a three-path kinematic fall detector on the device, and raises an alert with an RGB LED. A TTP223 capacitive touch pad cancels the alert. The repository contains an Arduino C++ implementation, a MicroPython port, and a Wi-Fi/HTTP telemetry module for the MicroPython variant.

Fall detection runs entirely on the wrist unit. No cloud service is required for the alert decision.

## Repository layout

```
.
├── firmware/
│   ├── arduino/
│   │   └── FallDetector/
│   │       ├── FallDetector.ino   # Arduino C++ firmware
│   │       └── sketch.yaml        # arduino-cli board config
│   └── micropython/
│       ├── boot.py
│       ├── main.py                # detection loop
│       ├── wifi.py                # Wi-Fi connect/reconnect
│       ├── uploader.py            # HTTP JSON telemetry (standalone)
│       ├── config.py              # hardware config + secrets import
│       ├── config.example.py      # placeholder configuration
│       ├── test.py                # REPL debug snippet
│       └── lib/                   # urequests compatibility package
├── hardware/
│   ├── circuit.pdf                # wiring schematic and pinout
│   ├── prototype_top.jpg
│   └── prototype_worn.jpg
├── scripts/
│   └── open_serial_monitor.sh
├── .gitignore
└── README.md
```

`secrets.py`, the academic drafts, and the raw phone photos are local-only and gitignored.

## Hardware

- **MCU:** Seeed XIAO ESP32-C3, RISC-V, 160 MHz, 3.3 V logic, Wi-Fi/BLE, USB-C.
- **IMU:** MPU6050/MPU6500-compatible 6-axis sensor over I2C. The prototype uses a GY-91 breakout (MPU6500 + BMP280); the BMP280 barometer is not used.
- **Touch:** TTP223 capacitive touch sensor, active-high output, used as the alert reset.
- **Indicator:** common-cathode RGB LED with 220 Ω series resistors. Firmware uses red for alert and green for normal; the blue channel is held off.
- **Power:** 3.7 V LiPo soldered to the XIAO BAT+ / BAT− pads; USB-C charging is handled by the onboard controller.
- **Prototype:** perfboard and elastic strap.

| Prototype | Mounted on strap |
|---|---|
| ![Prototype top view](hardware/prototype_top.jpg) | ![Prototype on strap](hardware/prototype_worn.jpg) |

Full wiring and pinout reference: [`hardware/circuit.pdf`](hardware/circuit.pdf).

## Pinout

| Function | XIAO pin | ESP32-C3 GPIO | Arduino sketch | MicroPython config |
|---|---|---|---|---|
| I2C SDA | D4 | 6 | `SDA_PIN = 6` | `main.py`: `sda=Pin(6)` |
| I2C SCL | D5 | 7 | `SCL_PIN = 7` | `main.py`: `scl=Pin(7)` |
| TTP223 OUT | D2 | 4 | `TOUCH_PIN = 4` | `TOUCH_PIN = 2` |
| Red LED | D8 | 8 | `RED_LED_PIN = 8` | `RED_LED_PIN = 20` |
| Green LED | D9 | 9 | `GREEN_LED_PIN = 9` | `GREEN_LED_PIN = 21` |
| Blue LED | D10 | 10 | `BLUE_LED_PIN = 10` (off) | not defined |
| LiPo | BAT+ / BAT− | — | — | — |

The Arduino sketch is the reference wiring used in `circuit.pdf`. The MicroPython pin constants are independent defaults; set them to match your own board. On the reference hardware they are `TOUCH_PIN = 4`, `RED_LED_PIN = 8`, and `GREEN_LED_PIN = 9`.

## Firmware

### Arduino C++

Source: `firmware/arduino/FallDetector/FallDetector.ino`

- 100 Hz sampling loop (`SAMPLE_INTERVAL_MS = 10`).
- I2C at 100 kHz on D4/D5. IMU configured for ±8 g (`ACCEL_SCALE = 4096`), ±1000 dps (`GYRO_SCALE = 32.8`), a 42 Hz digital low-pass filter, and a 100 Hz sample-rate divider.
- Startup calibration: 100 acceleration samples over about 1 s, averaged into an upright gravity baseline. Recalibration is available on demand.
- Three detection paths:
  1. **Hard impact:** acceleration ≥ 5.0 g triggers immediately.
  2. **Freefall + impact:** acceleration < 0.50 g for at least 80 ms, followed by ≥ 3.0 g within 1.5 s.
  3. **Tumble + posture + stillness:** rapid rotation ≥ 300 dps with ≥ 2.2 g, followed by ≥ 65° tilt from the baseline and 1.5 s of stillness (gyro < 35 dps, acceleration within 0.18 g of 1 g) inside a 4 s window.
- Alert state: red LED; normal state: green LED; blue channel held off.
- Touch reset: a HIGH tap held for 150 ms clears the alert, followed by a 500 ms cooldown.
- Serial commands at 115200 baud: `c` recalibrate, `t` trigger a test alert, `r` reset.
- Serial telemetry every 500 ms: acceleration magnitude, peak acceleration, gyro magnitude, posture angle, touch state, alert state, and LED state.

### MicroPython

Source: `firmware/micropython/`

- `main.py`: 100 Hz sensor loop, one-second baseline calibration, three detection paths, LED state, and touch reset. Thresholds and timing differ from the Arduino sketch; see the constants at the top of the file and in `config.py`.
- The MicroPython touch reset is a 3-second hold (`TOUCH_HOLD_TIME_MS`), not the quick tap used by the Arduino sketch.
- `wifi.py`: station-mode connect and reconnect with a 20-second timeout.
- `uploader.py`: JSON POST helpers for `start`, `data`, and `stop` messages through `urequests`. It reconnects Wi-Fi before each send. The module is standalone; `main.py` does not currently call it.
- `lib/`: local `urequests` / `requests` compatibility package.

Telemetry payloads produced by `uploader.py`:

```json
{"version": "1.0", "type": "start"}
{"version": "1.0", "type": "data", "samples": []}
{"version": "1.0", "type": "stop"}
```

The contents of `samples` are supplied by the caller. No receiver or Google Apps Script server code is included in this repository.

## Setup

### Arduino

1. Install Arduino IDE 2.x or `arduino-cli`.
2. Install the ESP32 board package:

   ```bash
   arduino-cli core update-index
   arduino-cli core install esp32:esp32
   ```

3. Wire the IMU, touch sensor, LEDs, and LiPo according to `hardware/circuit.pdf`.
4. Open `firmware/arduino/FallDetector/FallDetector.ino`, select **XIAO_ESP32C3**, and upload. Or use the command line:

   ```bash
   cd firmware/arduino/FallDetector
   arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C3
   arduino-cli upload -p /dev/ttyACM0 --fqbn esp32:esp32:XIAO_ESP32C3
   ```

5. Open the serial monitor at 115200 baud:

   ```bash
   ./scripts/open_serial_monitor.sh
   ```

   Or run `arduino-cli monitor -p /dev/ttyACM0 -c baudrate=115200`. Change the port for your system.

The sketch waits up to 1.5 s for the USB serial port, then prints its banner. Keep the device still during calibration.

### MicroPython

1. Flash a MicroPython build for the ESP32-C3:

   ```bash
   esptool.py --chip esp32c3 erase_flash
   esptool.py --chip esp32c3 --baud 460800 write_flash -z 0x0 ESP32_GENERIC_C3-<version>.bin
   ```

   Enter download mode by holding **BOOT**, tapping **RESET**, then releasing **BOOT**.

2. Install `mpremote`:

   ```bash
   pip install mpremote
   ```

3. Create the local credential file:

   ```bash
   cd firmware/micropython
   cat > secrets.py <<'EOF'
   WIFI_SSID = "YOUR_WIFI_SSID"
   WIFI_PASSWORD = "YOUR_WIFI_PASSWORD"
   WEB_APP_URL = "YOUR_WEBHOOK_URL"
   EOF
   ```

   Edit `secrets.py` with your values. Never commit it. Alternatively, copy `config.example.py` over `config.py` and edit the placeholders there.

4. Copy the firmware to the board:

   ```bash
   mpremote cp boot.py main.py wifi.py uploader.py config.py secrets.py :
   mpremote cp -r lib :
   mpremote reset
   ```

5. Open the REPL:

   ```bash
   mpremote repl
   ```

   `main.py` starts automatically after `boot.py`.

To enable telemetry, call `uploader.sendStart()`, `uploader.sendData(samples)`, and `uploader.sendStop()` from `main.py` and supply the sample batches.

## Configuration and secrets

- `config.py` imports `WIFI_SSID`, `WIFI_PASSWORD`, and `WEB_APP_URL` from `secrets.py` when that file exists.
- If `secrets.py` is missing, placeholder strings are used. Wi-Fi and upload will not work until real values are supplied.
- `config.example.py` shows the expected names and hardware settings with placeholder values.
- `.gitignore` excludes `secrets.py`, Python caches, PlatformIO/Arduino build output, the final-year report, the presentation, and the raw phone photos.

## Current limitations

- Detection thresholds are hand-tuned for the prototype. No accuracy, precision, false-alarm rate, or clinical validation metrics are claimed.
- `uploader.py` is not connected to the `main.py` loop; telemetry requires explicit integration.
- No server-side receiver, dashboard, or notification service is included.
- The BMP280 barometer on the GY-91 board is unused.
- The hardware is a perfboard and strap prototype, not a finished enclosure.
