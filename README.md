# Lab-2 IMU Streaming (Wi-Fi TCP/UDP)

## Overview
This project runs on ESP32-S3 and streams LSM6DSV16X IMU data over Wi-Fi (SoftAP + TCP/UDP) using ESP-IDF.

It collects raw acceleration, raw gyroscope, and quaternion vector data, packs everything into a compact 33-byte binary payload, and publishes that payload through:
- UDP stream
- TCP socket stream

## Key Source Files
- `main/IMU_I2C.c` – sensor setup, acquisition loop, packet packing, Wi-Fi AP/server startup
- `tools/imu_receiver.py` – optional PC-side UDP/TCP packet receiver (standalone)
- `main/CMakeLists.txt` – main component registration and dependencies

## Developer Documentation
Full implementation walkthrough (development process + architecture + packet format + troubleshooting):

- [BLE IMU Development Guide](docs/BLE_IMU_DEVELOPMENT.md) (legacy notes from earlier BLE version)

## Quick Run
1. Build and flash with ESP-IDF.
2. Open monitor and confirm the Wi-Fi AP starts.
3. Connect the mobile app or test client to the ESP32-S3 AP.
4. Connect to the data path selected by the control command.
5. Verify incoming packets begin with `AA AA AA`.

## Wi-Fi AP + Network Streaming

On boot, firmware starts a Wi-Fi Access Point:
- SSID: `ESP32S3_IMU_AP`
- Password: `esp32imu`
- Channel: `6`
- Default AP IP: `192.168.4.1`

IMU packets are streamed over:
- UDP destination IP: `255.255.255.255` on port `3333`
- TCP server: port `3334`

Default transmission mode is `UDP`.

## Runtime Wi-Fi Control

The firmware accepts runtime configuration commands from the mobile app over either:
- TCP control server: port `3335`
- UDP control listener: port `3336`

Supported commands:
- `GET`
- `HELP`
- `SET MODE=UDP`
- `SET MODE=TCP`
- `SET UDP_PORT=4000`
- `SET TCP_PORT=5000`
- `SET AP_IP=192.168.4.1`
- `SET UDP_DEST_IP=192.168.4.2`
- `SET SSID=MyIMU PASSWORD=mysecurepw CHANNEL=6`

Multiple settings can be combined in one `SET` command, for example:

- `SET MODE=TCP TCP_PORT=5001 AP_IP=192.168.5.1`

Responses are returned as text lines beginning with `OK` or `ERR`.

## Packet Format (33 bytes)

- Bytes `0..2`: Header `AA AA AA`
- Bytes `3..6`: `uint32` counter
- Bytes `7..14`: `uint64` timestamp (us)
- Bytes `15..20`: `int16[3]` accel raw
- Bytes `21..26`: `int16[3]` gyro raw
- Bytes `27..32`: `uint16[3]` quaternion `qx,qy,qz` half-float

## Optional PC Receiver Script

The script is standalone and does not affect firmware runtime unless you run it manually.

Examples:
- UDP receive:
	- `python tools/imu_receiver.py --mode udp`
- TCP receive:
	- `python tools/imu_receiver.py --mode tcp --tcp-host 192.168.4.1 --tcp-port 3334`