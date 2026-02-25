/*
 * IMU I2C example using LSM6DSV16X library
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "lsm6dsv16x_reg.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "ble_gatt_svr.h"

static const char *TAG = "IMU_I2C";

#define I2C_PORT           I2C_NUM_0
#define I2C_SDA_GPIO       GPIO_NUM_8
#define I2C_SCL_GPIO       GPIO_NUM_9
#define INT2_GPIO          GPIO_NUM_2
#define I2C_FREQ_HZ        400000
#define IMU_I2C_ADDR_7BIT  (LSM6DSV16X_I2C_ADD_H >> 1)

static volatile uint32_t sample_counter = 0;
static volatile uint64_t last_interrupt_time = 0;

static void i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
    };
    i2c_param_config(I2C_PORT, &conf);
    i2c_driver_install(I2C_PORT, conf.mode, 0, 0, 0);
}

static int32_t platform_write(void *handle, uint8_t reg, const uint8_t *bufp, uint16_t len)
{
    i2c_port_t port = (i2c_port_t)(intptr_t)handle;
    uint8_t *tmp = malloc(len + 1);
    if (!tmp) return -1;
    tmp[0] = reg;
    memcpy(tmp + 1, bufp, len);
    esp_err_t ret = i2c_master_write_to_device(port, IMU_I2C_ADDR_7BIT, tmp, len + 1, pdMS_TO_TICKS(1000));
    free(tmp);
    return (ret == ESP_OK) ? 0 : -1;
}

static int32_t platform_read(void *handle, uint8_t reg, uint8_t *bufp, uint16_t len)
{
    i2c_port_t port = (i2c_port_t)(intptr_t)handle;
    esp_err_t ret = i2c_master_write_read_device(port, IMU_I2C_ADDR_7BIT, &reg, 1, bufp, len, pdMS_TO_TICKS(1000));
    return (ret == ESP_OK) ? 0 : -1;
}

static void platform_mdelay(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

// Convert quaternion to Euler angles (roll, pitch, yaw in radians)
static void quaternion_to_euler(float qw, float qx, float qy, float qz, float *roll, float *pitch, float *yaw)
{
    // Roll (x-axis rotation)
    float sinr_cosp = 2.0f * (qw * qx + qy * qz);
    float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
    *roll = atan2f(sinr_cosp, cosr_cosp);

    // Pitch (y-axis rotation)
    float sinp = 2.0f * (qw * qy - qz * qx);
    if (fabsf(sinp) >= 1.0f)
        *pitch = copysignf(M_PI / 2.0f, sinp);
    else
        *pitch = asinf(sinp);

    // Yaw (z-axis rotation)
    float siny_cosp = 2.0f * (qw * qz + qx * qy);
    float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
    *yaw = atan2f(siny_cosp, cosy_cosp);
}

// Convert float to half-precision float (uint16_t)
static uint16_t float_to_half(float f) {
    uint32_t x = *(uint32_t*)&f;
    uint32_t sign = (x >> 31) & 0x1;
    uint32_t exp = (x >> 23) & 0xFF;
    uint32_t mant = x & 0x7FFFFF;

    if (exp == 0xFF) { // Inf or NaN
        return (uint16_t)((sign << 15) | 0x7C00 | (mant ? 0x3FF : 0));
    } else if (exp == 0) { // Denormal
        return (uint16_t)(sign << 15);
    } else {
        exp -= 127;
        exp += 15;
        if (exp >= 31) { // Overflow to Inf
            return (uint16_t)((sign << 15) | 0x7C00);
        } else if (exp <= 0) { // Underflow to 0
            return (uint16_t)(sign << 15);
        } else {
            return (uint16_t)((sign << 15) | (exp << 10) | (mant >> 13));
        }
    }
}

static void IRAM_ATTR int2_isr_handler(void *arg)
{
    last_interrupt_time = esp_timer_get_time();
    sample_counter++;
}

static void gpio_int_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << INT2_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(INT2_GPIO, int2_isr_handler, (void*)(intptr_t)INT2_GPIO);
}

static void i2c_scan(void)
{
    ESP_LOGI(TAG, "Scanning I2C bus...");
    uint8_t test_addrs[] = {0x6A, 0x6B};
    for (int i = 0; i < sizeof(test_addrs); i++) {
        uint8_t addr = test_addrs[i];
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t ret = i2c_master_cmd_begin(I2C_PORT, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Found device at 0x%02X", addr);
        } else {
            ESP_LOGI(TAG, "No device at 0x%02X (error: %s)", addr, esp_err_to_name(ret));
        }
    }
}

static void ble_app_advertise(void);

// BLE event callbacks
static int ble_gap_event(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(TAG, "BLE connected");
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "BLE disconnected, reason %d", event->disconnect.reason);
        ble_app_advertise();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(TAG, "BLE advertise complete");
        ble_app_advertise();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "BLE subscribe event");
        break;
    default:
        break;
    }
    return 0;
}

static void ble_app_advertise(void) {
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    const char *name;
    int rc;

    memset(&fields, 0, sizeof fields);
    name = ble_svc_gap_device_name();
    fields.name = (uint8_t *)name;
    fields.name_len = strlen(name);
    fields.name_is_complete = 1;
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;
    fields.tx_pwr_lvl_is_present = 1;

    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "error setting advertisement data; rc=%d", rc);
        return;
    }

    memset(&adv_params, 0, sizeof adv_params);
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER, &adv_params, ble_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "error enabling advertisement; rc=%d", rc);
        return;
    }
}

static void ble_app_on_sync(void) {
    ble_app_advertise();
}

static void nimble_host_task(void *param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting IMU I2C example");

    i2c_master_init();
    gpio_int_init();
    i2c_scan();

    stmdev_ctx_t dev_ctx;
    memset(&dev_ctx, 0, sizeof(dev_ctx));
    dev_ctx.write_reg = platform_write;
    dev_ctx.read_reg  = platform_read;
    dev_ctx.mdelay    = platform_mdelay;
    dev_ctx.handle    = (void*)(intptr_t)I2C_PORT;

    uint8_t who = 0;
    if (lsm6dsv16x_device_id_get(&dev_ctx, &who) == 0) {
        ESP_LOGI(TAG, "WHO_AM_I = 0x%02X", who);
        if (who != LSM6DSV16X_ID) {
            ESP_LOGW(TAG, "Unexpected WHO_AM_I (expected 0x%02X)", LSM6DSV16X_ID);
        }
    } else {
        ESP_LOGE(TAG, "Failed to read WHO_AM_I");
    }

    /* Configure sensor: gyro ODR 120Hz, enable SFLP @120Hz, route gyro DRDY to INT2 */
    int32_t ret;
    ret = lsm6dsv16x_gy_data_rate_set(&dev_ctx, LSM6DSV16X_ODR_AT_120Hz);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_gy_data_rate_set failed: %d", ret);
    }
    /* Enable accelerometer at 120Hz as well (was missing) */
    ret = lsm6dsv16x_xl_data_rate_set(&dev_ctx, LSM6DSV16X_ODR_AT_120Hz);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_xl_data_rate_set failed: %d", ret);
    }

    /* Keep SFLP and other settings */
    ret = lsm6dsv16x_sflp_data_rate_set(&dev_ctx, LSM6DSV16X_SFLP_120Hz);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_sflp_data_rate_set failed: %d", ret);
    }
    /* Enable SFLP Game Rotation vector batching into FIFO */
    lsm6dsv16x_fifo_sflp_raw_t sflp_batch = {0};
    sflp_batch.game_rotation = 1;
    sflp_batch.gravity = 0;
    sflp_batch.gbias = 0;
    ret = lsm6dsv16x_fifo_sflp_batch_set(&dev_ctx, sflp_batch);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_fifo_sflp_batch_set failed: %d", ret);
    }
    /* Enable SFLP algorithm output */
    ret = lsm6dsv16x_sflp_game_rotation_set(&dev_ctx, 1);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_sflp_game_rotation_set failed: %d", ret);
    }
    /* Enable FIFO and stream SFLP output into FIFO */
    ret = lsm6dsv16x_fifo_watermark_set(&dev_ctx, 1);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_fifo_watermark_set failed: %d", ret);
    }
    ret = lsm6dsv16x_fifo_mode_set(&dev_ctx, LSM6DSV16X_STREAM_TO_FIFO_MODE);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_fifo_mode_set failed: %d", ret);
    }
    lsm6dsv16x_pin_int_route_t pin_route;
    memset(&pin_route, 0, sizeof(pin_route));
    pin_route.drdy_g = 1;
    ret = lsm6dsv16x_pin_int2_route_set(&dev_ctx, &pin_route);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_pin_int2_route_set failed: %d", ret);
    }

    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "Ready to read sensor data...");

    // Initialize BLE
    esp_err_t ret_ble = nvs_flash_init();
    if (ret_ble == ESP_ERR_NVS_NO_FREE_PAGES || ret_ble == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret_ble = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret_ble);

    ret_ble = nimble_port_init();
    if (ret_ble != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init NimBLE: %d", ret_ble);
        return;
    }

    ble_hs_cfg.sync_cb = ble_app_on_sync;
    ble_hs_cfg.gatts_register_cb = gatt_svr_register_cb;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    int rc = gatt_svr_init();
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to init GATT server: %d", rc);
        return;
    }

    nimble_port_freertos_init(nimble_host_task);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));

        // Read acceleration raw counts and convert using driver helpers
        int16_t acceleration_raw[3] = {0};
        lsm6dsv16x_acceleration_raw_get(&dev_ctx, acceleration_raw);
        lsm6dsv16x_xl_full_scale_t xl_fs;
        lsm6dsv16x_xl_full_scale_get(&dev_ctx, &xl_fs);
        float accel_x, accel_y, accel_z;
        switch (xl_fs) {
            case LSM6DSV16X_2g:
                accel_x = lsm6dsv16x_from_fs2_to_mg(acceleration_raw[0]) / 1000.0f * 9.81f;
                accel_y = lsm6dsv16x_from_fs2_to_mg(acceleration_raw[1]) / 1000.0f * 9.81f;
                accel_z = lsm6dsv16x_from_fs2_to_mg(acceleration_raw[2]) / 1000.0f * 9.81f;
                break;
            case LSM6DSV16X_4g:
                accel_x = lsm6dsv16x_from_fs4_to_mg(acceleration_raw[0]) / 1000.0f * 9.81f;
                accel_y = lsm6dsv16x_from_fs4_to_mg(acceleration_raw[1]) / 1000.0f * 9.81f;
                accel_z = lsm6dsv16x_from_fs4_to_mg(acceleration_raw[2]) / 1000.0f * 9.81f;
                break;
            case LSM6DSV16X_8g:
                accel_x = lsm6dsv16x_from_fs8_to_mg(acceleration_raw[0]) / 1000.0f * 9.81f;
                accel_y = lsm6dsv16x_from_fs8_to_mg(acceleration_raw[1]) / 1000.0f * 9.81f;
                accel_z = lsm6dsv16x_from_fs8_to_mg(acceleration_raw[2]) / 1000.0f * 9.81f;
                break;
            case LSM6DSV16X_16g:
                accel_x = lsm6dsv16x_from_fs16_to_mg(acceleration_raw[0]) / 1000.0f * 9.81f;
                accel_y = lsm6dsv16x_from_fs16_to_mg(acceleration_raw[1]) / 1000.0f * 9.81f;
                accel_z = lsm6dsv16x_from_fs16_to_mg(acceleration_raw[2]) / 1000.0f * 9.81f;
                break;
            default:
                accel_x = (float)acceleration_raw[0] / 1000.0f * 9.81f;
                accel_y = (float)acceleration_raw[1] / 1000.0f * 9.81f;
                accel_z = (float)acceleration_raw[2] / 1000.0f * 9.81f;
                break;
        }

        // Read angular velocity raw counts and convert using driver helpers
        int16_t gyro_raw[3] = {0};
        lsm6dsv16x_angular_rate_raw_get(&dev_ctx, gyro_raw);
        lsm6dsv16x_gy_full_scale_t gy_fs;
        lsm6dsv16x_gy_full_scale_get(&dev_ctx, &gy_fs);
        float gyro_x, gyro_y, gyro_z;
        switch (gy_fs) {
            case LSM6DSV16X_125dps:
                gyro_x = lsm6dsv16x_from_fs125_to_mdps(gyro_raw[0]) / 1000.0f;
                gyro_y = lsm6dsv16x_from_fs125_to_mdps(gyro_raw[1]) / 1000.0f;
                gyro_z = lsm6dsv16x_from_fs125_to_mdps(gyro_raw[2]) / 1000.0f;
                break;
            case LSM6DSV16X_250dps:
                gyro_x = lsm6dsv16x_from_fs250_to_mdps(gyro_raw[0]) / 1000.0f;
                gyro_y = lsm6dsv16x_from_fs250_to_mdps(gyro_raw[1]) / 1000.0f;
                gyro_z = lsm6dsv16x_from_fs250_to_mdps(gyro_raw[2]) / 1000.0f;
                break;
            case LSM6DSV16X_500dps:
                gyro_x = lsm6dsv16x_from_fs500_to_mdps(gyro_raw[0]) / 1000.0f;
                gyro_y = lsm6dsv16x_from_fs500_to_mdps(gyro_raw[1]) / 1000.0f;
                gyro_z = lsm6dsv16x_from_fs500_to_mdps(gyro_raw[2]) / 1000.0f;
                break;
            case LSM6DSV16X_1000dps:
                gyro_x = lsm6dsv16x_from_fs1000_to_mdps(gyro_raw[0]) / 1000.0f;
                gyro_y = lsm6dsv16x_from_fs1000_to_mdps(gyro_raw[1]) / 1000.0f;
                gyro_z = lsm6dsv16x_from_fs1000_to_mdps(gyro_raw[2]) / 1000.0f;
                break;
            case LSM6DSV16X_2000dps:
                gyro_x = lsm6dsv16x_from_fs2000_to_mdps(gyro_raw[0]) / 1000.0f;
                gyro_y = lsm6dsv16x_from_fs2000_to_mdps(gyro_raw[1]) / 1000.0f;
                gyro_z = lsm6dsv16x_from_fs2000_to_mdps(gyro_raw[2]) / 1000.0f;
                break;
            case LSM6DSV16X_4000dps:
                gyro_x = lsm6dsv16x_from_fs4000_to_mdps(gyro_raw[0]) / 1000.0f;
                gyro_y = lsm6dsv16x_from_fs4000_to_mdps(gyro_raw[1]) / 1000.0f;
                gyro_z = lsm6dsv16x_from_fs4000_to_mdps(gyro_raw[2]) / 1000.0f;
                break;
            default:
                gyro_x = (float)gyro_raw[0] / 1000.0f;
                gyro_y = (float)gyro_raw[1] / 1000.0f;
                gyro_z = (float)gyro_raw[2] / 1000.0f;
                break;
        }

        // Default quaternion (identity)
        float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
        // Try to read FIFO and extract SFLP game rotation vector (three float16 values)
        lsm6dsv16x_fifo_out_raw_t fifo_raw;
        if (lsm6dsv16x_fifo_out_raw_get(&dev_ctx, &fifo_raw) == 0) {
            if (fifo_raw.tag == LSM6DSV16X_SFLP_GAME_ROTATION_VECTOR_TAG) {
                uint16_t h0 = ((uint16_t)fifo_raw.data[1] << 8) | fifo_raw.data[0];
                uint16_t h1 = ((uint16_t)fifo_raw.data[3] << 8) | fifo_raw.data[2];
                uint16_t h2 = ((uint16_t)fifo_raw.data[5] << 8) | fifo_raw.data[4];
                uint32_t fbits0 = lsm6dsv16x_from_f16_to_f32(h0);
                uint32_t fbits1 = lsm6dsv16x_from_f16_to_f32(h1);
                uint32_t fbits2 = lsm6dsv16x_from_f16_to_f32(h2);
                float vx, vy, vz;
                memcpy(&vx, &fbits0, sizeof(float));
                memcpy(&vy, &fbits1, sizeof(float));
                memcpy(&vz, &fbits2, sizeof(float));
                // Rotation vector -> quaternion: (x,y,z) are vector part; scalar can be recovered
                qx = vx;
                qy = vy;
                qz = vz;
                float t = 1.0f - (qx*qx + qy*qy + qz*qz);
                if (t > 0.0f) qw = sqrtf(t);
            }
        }

        // Convert quaternion to Euler angles
        float roll, pitch, yaw;
        quaternion_to_euler(qw, qx, qy, qz, &roll, &pitch, &yaw);

        // Convert to degrees
        roll = roll * 180.0f / M_PI;
        pitch = pitch * 180.0f / M_PI;
        yaw = yaw * 180.0f / M_PI;

        uint64_t timestamp = esp_timer_get_time();
        ESP_LOGI(TAG, "[%llu us] #%u | Accel: %.2f, %.2f, %.2f m/s² | Gyro: %.2f, %.2f, %.2f dps | Euler: %.2f°, %.2f°, %.2f°",
                 timestamp, sample_counter,
                 accel_x, accel_y, accel_z,
                 gyro_x, gyro_y, gyro_z,
                 roll, pitch, yaw);

        // Send data via BLE
        // Pack IMU data into 33-byte binary packet
        uint8_t packet[33];
        packet[0] = 0xAA;
        packet[1] = 0xAA;
        packet[2] = 0xAA;
        uint32_t counter = sample_counter;
        memcpy(packet + 3, &counter, 4);
        memcpy(packet + 7, &timestamp, 8);
        memcpy(packet + 15, acceleration_raw, 6); // 3 int16 accel raw
        memcpy(packet + 21, gyro_raw, 6); // 3 int16 gyro raw
        uint16_t qx_half = float_to_half(qx);
        uint16_t qy_half = float_to_half(qy);
        uint16_t qz_half = float_to_half(qz);
        memcpy(packet + 27, &qx_half, 2);
        memcpy(packet + 29, &qy_half, 2);
        memcpy(packet + 31, &qz_half, 2);

        int ble_rc = gatt_svr_send_imu_notification(packet);
        ESP_LOGD(TAG, "BLE notify attempt #%u: rc=%d", sample_counter, ble_rc);

        sample_counter++;
    }
}
