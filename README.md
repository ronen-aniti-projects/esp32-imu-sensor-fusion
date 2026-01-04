# ESP32 IMU Sensor Fusion Demo (MPU-9250/9255 class)

Public-facing demo project showing basic embedded skills with ESP-IDF and a 9-axis IMU.

## What this project does

- Initializes I2C on an ESP32 dev board.
- Reads accelerometer and gyroscope data from an MPU-9250-class IMU (6-axis fusion).
- Runs a simple complementary filter to estimate roll and pitch, with yaw from gyro integration.
- Logs fused orientation over serial.
- Demonstrates FreeRTOS tasks and queues (sensor, fusion, logging).

## Hardware

- ESP32 dev board (ESP32, ESP32-S3, etc.).
- MPU-9250/MPU-9255/MPU-9250-compatible 9-axis IMU breakout.
- Jumper wires, common ground, and stable 3.3V supply.

### Default wiring (I2C)

| IMU pin | ESP32 pin | Notes |
| --- | --- | --- |
| VCC | 3.3V | Use 3.3V only |
| GND | GND | Common ground |
| SDA | GPIO21 | Change in `main/app_main.c` if needed |
| SCL | GPIO22 | Change in `main/app_main.c` if needed |
| AD0 | GND | Sets I2C address to 0x68 |

## Build and flash

1) Set up ESP-IDF (official docs): https://docs.espressif.com/projects/esp-idf/en/stable/esp32/get-started/
2) Set the target (example for ESP32): `idf.py set-target esp32`
3) Build and flash: `idf.py -p PORT flash monitor`

## Configuration

- I2C pins and IMU I2C address are defined in `main/app_main.c`.
- Sample rate and logging rate are configurable in `main/app_main.c`.
- Filter constants live in `main/fusion.c`.

## How the fusion works (high level)

- Accelerometer provides gravity reference for roll/pitch.
- Gyroscope integrates fast motion for smooth tracking.
- Complementary filter blends both for a stable estimate.
- Yaw is gyro-integrated (magnetometer is not used to avoid field assumptions).

See `main/fusion.c` and `main/mpu9250.c` for implementation details.

## Repo structure

```
├── CMakeLists.txt
├── main
│   ├── app_main.c
│   ├── fusion.c
│   ├── fusion.h
│   ├── mpu9250.c
│   ├── mpu9250.h
│   └── CMakeLists.txt
└── README.md
```

## Roadmap ideas

- Add sensor calibration (bias + scale) and persistent storage in NVS.
- Add Madgwick or Mahony filter for improved 9-axis fusion.
- Log data to SD card or stream via Wi-Fi/BLE.
- Add unit tests for math utilities and parsing helpers.

## Notes

- MPU-9250 variants differ; if your IMU is not detected, confirm the `WHO_AM_I` register and wiring.
- Magnetometer axes may need remapping depending on breakout orientation.
