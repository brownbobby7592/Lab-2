# BLE IMU Streaming Development Guide

## 1) Project Goal

This project reads motion data from the **LSM6DSV16X IMU** over I2C and streams it over **BLE (NimBLE on ESP-IDF)** as a compact binary packet every cycle.

The implementation lives primarily in:
- `main/IMU_I2C.c`
- `main/ble_gatt_svr.c`
- `main/ble_gatt_svr.h`
- `main/CMakeLists.txt`

---

## 2) Development Process (What was built, in order)

1. **Sensor bring-up over I2C**
   - Configured I2C master (ESP32-S3) and validated bus/devices.
   - Connected ST driver context (`platform_read`, `platform_write`, `platform_mdelay`) to ESP-IDF I2C APIs.
   - Verified device ID (`WHO_AM_I`) to ensure IMU communication was valid.

2. **IMU data pipeline**
   - Enabled accelerometer + gyroscope at 120 Hz.
   - Enabled SFLP game rotation vector output via FIFO.
   - Read accel/gyro raw samples and quaternion vector components from FIFO tags.
   - Derived quaternion scalar (`qw`) and computed Euler angles for logging visibility.

3. **BLE server setup with NimBLE**
   - Enabled NimBLE in project config.
   - Initialized NVS and NimBLE host.
   - Added a custom primary GATT service and one notify characteristic for IMU packets.
   - Started advertising with device name `ESP32_IMU`.

4. **Binary packet format transition**
   - Replaced separate float accel/gyro notifications with one compact 33-byte packet.
   - Implemented `float_to_half()` conversion for quaternion vector components.
   - Packed header/counter/timestamp/raw accel/raw gyro/quat-half into a single notification payload.

5. **Continuous notification behavior fix**
   - Switched to NimBLE-managed subscription behavior using `ble_gatts_chr_updated()`.
   - Kept characteristic flags `READ | NOTIFY`, letting NimBLE manage CCCD automatically.
   - This is what enables app-side subscription and continuous packet updates.

---

## 3) How the Code Works End-to-End

## 3.1 Boot and Initialization (`app_main`)

In `main/IMU_I2C.c`:
1. Start logs and initialize I2C/GPIO ISR.
2. Scan expected IMU addresses and read `WHO_AM_I`.
3. Configure IMU ODR/FIFO/SFLP routing.
4. Initialize NVS, NimBLE host, and GATT server (`gatt_svr_init`).
5. Start NimBLE host task (`nimble_port_freertos_init`).
6. Enter infinite loop for acquisition + packet transmit.

---

## 3.2 BLE Setup

### GAP (Advertising / Connections)
Handled in `ble_gap_event()` + `ble_app_advertise()`:
- Advertises in general discoverable mode.
- Restarts advertising on disconnect / adv complete.
- Logs subscribe/connect/disconnect events.

### GATT (Service/Characteristic)
Defined in `main/ble_gatt_svr.c`:
- **Service UUID**: `12345678-9abc-def0-1234-56789abcdef0`
- **Data characteristic UUID**: `12345678-9abc-def3-1234-56789abcdef3`
- Characteristic flags: `READ | NOTIFY`

Data flow in GATT server:
- `gatt_svr_send_imu_notification()` copies packet into `imu_data_buffer`.
- Calls `ble_gatts_chr_updated(imu_data_val_handle)`.
- NimBLE notifies all subscribed clients for that characteristic.
- If client reads manually, `gatt_svr_chr_access(...READ_CHR...)` returns same buffer.

---

## 3.3 Data Acquisition and Fusion Inputs

Each loop iteration in `main/IMU_I2C.c`:
- Reads accel raw: `lsm6dsv16x_acceleration_raw_get`
- Reads gyro raw: `lsm6dsv16x_angular_rate_raw_get`
- Reads SFLP FIFO tag for game rotation vector:
  - Parses three float16 values (x, y, z vector part)
  - Converts to float32
  - Reconstructs `qw = sqrt(1 - x² - y² - z²)` when valid
- Computes Euler angles for logs (not sent in BLE payload)

---

## 3.4 BLE Packet Format (33 bytes)

| Offset | Size | Type | Field |
|---|---:|---|---|
| 0 | 3 | `uint8[3]` | Header `0xAA 0xAA 0xAA` |
| 3 | 4 | `uint32` | Sample counter |
| 7 | 8 | `uint64` | Timestamp (`esp_timer_get_time`, µs) |
| 15 | 6 | `int16[3]` | Raw accel X/Y/Z |
| 21 | 6 | `int16[3]` | Raw gyro X/Y/Z |
| 27 | 6 | `uint16[3]` | Quaternion `qx,qy,qz` in half-float |

### Half-float conversion
`float_to_half()` converts 32-bit float to IEEE 754 half precision (16-bit) for compact transmission.

### Decoding and scaling (client-side)

The BLE payload contains a mix of **raw counts** and **encoded quaternion vector values**:

- **Accel (`int16[3]` at offset 15):** raw LSB counts from IMU registers.
   - Firmware converts these to m/s² only for logs.
   - Packet keeps raw counts; client must apply sensitivity based on active accelerometer full-scale setting.
- **Gyro (`int16[3]` at offset 21):** raw LSB counts from IMU registers.
   - Firmware converts these to dps only for logs.
   - Packet keeps raw counts; client must apply sensitivity based on active gyroscope full-scale setting.
- **Quaternion (`uint16[3]` at offset 27):** `qx, qy, qz` in IEEE-754 half-float.
   - No extra LSB scaling factor is applied in the packet.
   - Client decodes each `uint16` as half-float to recover `qx, qy, qz`.

Recommended decode flow on the client:
1. Parse packet fields as little-endian.
2. Accel/Gyro: interpret as signed `int16` raw values, then apply sensor sensitivity for the configured FS range.
3. Quaternion: convert each `uint16` half-float to float32 (`qx,qy,qz`).
4. Optionally reconstruct `qw = sqrt(max(0, 1 - qx^2 - qy^2 - qz^2))` if a full quaternion is needed.

Notes:
- Euler angles are **not** transmitted; they are computed in firmware for logging only.
- Because accel/gyro are sent as raw counts, packet format stays compact and independent of selected engineering units.

---

## 3.5 Why Streaming is Continuous

Streaming is continuous because:
1. The main loop runs forever.
2. A new packet is built each cycle.
3. `gatt_svr_send_imu_notification()` updates the characteristic and signals NimBLE.
4. Any connected client with notifications enabled receives updates as they are produced.

**Client requirement:** nRF Connect must enable notifications for the IMU characteristic (subscribe).

---

## 4) Build/Run Notes

## Build dependencies
`main/CMakeLists.txt` includes required components:
- `driver`, `spi_flash`, `lsm6dsv16x`, `esp_timer`, `bt`, `nvs_flash`

## Typical run flow
1. Build/flash project.
2. Open monitor and verify BLE advertising logs.
3. Connect from nRF Connect to `ESP32_IMU`.
4. Open custom service/characteristic and enable notifications.
5. Observe recurring hex packets beginning with `AA AA AA`.

---

## 5) Debugging Guide

## Symptom: only manual read (down-arrow) works
- Cause: app is reading characteristic but not subscribed.
- Fix: enable notifications in app; ensure correct service/characteristic selected.

## Symptom: notify errors / no updates
- Check monitor logs for connect/subscription events.
- Reconnect and clear BLE cache in client app if UUID view appears stale.

## Symptom: packet looks static
- Verify timestamp/counter bytes change in each packet.
- Confirm loop delay and task execution are active.

---

## 6) Current Design Notes

- Euler angles are for logs only; packet sends raw accel/gyro + quaternion vector.
- `sample_counter` is incremented in ISR and in main loop currently, so step behavior may not be strictly +1 per BLE frame.
- Packet is little-endian because fields are copied from native values with `memcpy` on ESP32.

---

## 7) Key Functions Quick Reference

### `main/IMU_I2C.c`
- `app_main()` – system bring-up and main acquisition/transmit loop
- `ble_gap_event()` – connection/subscription/advertising events
- `ble_app_advertise()` – advertisement fields + start
- `float_to_half()` – float32 to half conversion
- `quaternion_to_euler()` – log visualization helper

### `main/ble_gatt_svr.c`
- `gatt_svr_init()` – register GAP/GATT services and custom IMU service
- `gatt_svr_chr_access()` – serve current characteristic value on reads
- `gatt_svr_send_imu_notification()` – publish latest packet to subscribers

---

## 8) BLE-Based Sensor Data Transmission (Source-Code Referenced)

This section explains how BLE transmission is implemented in firmware, with direct references to the relevant source files and functions.

### A) BLE stack and host initialization
- In `main/IMU_I2C.c`, `app_main()` initializes NVS and NimBLE:
   - `nvs_flash_init()`
   - `nimble_port_init()`
   - `ble_hs_cfg.sync_cb = ble_app_on_sync`
   - `ble_hs_cfg.gatts_register_cb = gatt_svr_register_cb`
   - `gatt_svr_init()`
   - `nimble_port_freertos_init(nimble_host_task)`
- This sequence boots the BLE host, registers GATT objects, and starts the host task loop.

### B) Advertising and connection handling
- In `main/IMU_I2C.c`:
   - `ble_app_advertise()` configures advertising fields and starts advertising with `ble_gap_adv_start(...)`.
   - `ble_gap_event()` handles BLE lifecycle events:
      - `BLE_GAP_EVENT_CONNECT`
      - `BLE_GAP_EVENT_DISCONNECT` (restarts advertising)
      - `BLE_GAP_EVENT_ADV_COMPLETE` (restarts advertising)
      - `BLE_GAP_EVENT_SUBSCRIBE` (logs client subscription activity)
- This keeps the device continuously connectable and recoverable after disconnects.

### C) GATT service/characteristic definition
- In `main/ble_gatt_svr.h`:
   - `IMU_SVC_UUID_128`
   - `IMU_DATA_CHR_UUID_128`
- In `main/ble_gatt_svr.c`:
   - `gatt_svr_svcs[]` defines one primary service and one data characteristic.
   - Characteristic flags are `BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY`.
   - `gatt_svr_chr_access()` returns the latest packet from `imu_data_buffer` on read requests.

### D) Sensor acquisition and packet construction
- In `main/IMU_I2C.c`, the main loop does:
   - Read raw accel (`lsm6dsv16x_acceleration_raw_get`)
   - Read raw gyro (`lsm6dsv16x_angular_rate_raw_get`)
   - Parse SFLP quaternion vector from FIFO tag
   - Convert quaternion vector float32 to float16 via `float_to_half()`
   - Build a 33-byte packet using `memcpy` into fixed offsets
- Packet structure implementation is directly visible near the loop-end packet assembly block (`packet[0..32]`).

### E) Notification publishing path
- In `main/IMU_I2C.c`, the packet is forwarded via:
   - `gatt_svr_send_imu_notification(packet)`
- In `main/ble_gatt_svr.c`:
   - `gatt_svr_send_imu_notification()` copies packet bytes into `imu_data_buffer`
   - Calls `ble_gatts_chr_updated(imu_data_val_handle)`
- With client notifications enabled, NimBLE pushes updates continuously as new packets are produced.

### F) Why this design works continuously
- The producer loop in `app_main()` runs forever with a fixed delay.
- BLE payload is regenerated each cycle from fresh IMU data.
- Characteristic update signaling (`ble_gatts_chr_updated`) triggers notifications to subscribed clients.
- GAP logic restarts advertising automatically after disconnect/advertising completion.

---

## 9) AI Q&A Summary (Implementation Decisions)

Below is a concise summary of key AI-assisted questions and answers that influenced implementation.

1. **Q:** How should IMU data be sent over BLE efficiently?
    **A:** Replace multiple float notifications with one compact binary packet carrying raw int16 accel/gyro and compact quaternion representation.

2. **Q:** What packet format should be used?
    **A:** Use a fixed 33-byte format: `0xAA 0xAA 0xAA` header, `uint32` counter, `uint64` timestamp, raw accel/gyro int16 vectors, quaternion `qx,qy,qz` as half-float `uint16`.

3. **Q:** How to convert quaternion float32 values to compact representation?
    **A:** Implement a local `float_to_half()` routine in firmware and store each converted value as `uint16`.

4. **Q:** Why did nRF Connect require manual reads instead of continuous updates?
    **A:** Client was reading characteristic value but subscription/notify path was not aligned with NimBLE behavior.

5. **Q:** What notification method should be used with NimBLE?
    **A:** Use stack-managed characteristic updates (`ble_gatts_chr_updated`) with a notify-capable characteristic and client subscription enabled.

6. **Q:** How to resolve push/branch workflow issues without merging to main?
    **A:** Commit and push only `feature/nimble-data-transmission`; use branch-only push (and force-with-lease only when intentionally overriding remote branch state).

---

## 10) AI Usage Statement

AI tools were used as a development copilot to accelerate firmware implementation and troubleshooting, while keeping all final integration and validation in the project repository.

AI support contributed to:
- structuring the BLE architecture (GAP/GATT flow and characteristic strategy),
- refining binary packet design for efficient transport,
- generating and iterating C code patches for ESP-IDF/NimBLE integration,
- debugging compiler/API mismatches and notification behavior,
- producing developer-facing documentation of the final design.

Final firmware behavior was validated through build logs, runtime monitor output, BLE client behavior (nRF Connect), and repository branch-state checks.
