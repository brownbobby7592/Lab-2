/*
 * IMU I2C example using LSM6DSV16X library
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "lsm6dsv16x_reg.h"

static const char *TAG = "IMU_I2C";

#define I2C_PORT           I2C_NUM_0
#define I2C_SDA_GPIO       GPIO_NUM_9
#define I2C_SCL_GPIO       GPIO_NUM_8
#define INT2_GPIO          GPIO_NUM_2
#define I2C_FREQ_HZ        400000
#define IMU_I2C_ADDR_7BIT  (LSM6DSV16X_I2C_ADD_L >> 1)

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

static void IRAM_ATTR int2_isr_handler(void *arg)
{
    (void)arg;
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

void app_main(void)
{
    ESP_LOGI(TAG, "Starting IMU I2C example");

    i2c_master_init();
    gpio_int_init();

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
    ret = lsm6dsv16x_sflp_data_rate_set(&dev_ctx, LSM6DSV16X_SFLP_120Hz);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_sflp_data_rate_set failed: %d", ret);
    }
    lsm6dsv16x_pin_int_route_t pin_route;
    memset(&pin_route, 0, sizeof(pin_route));
    pin_route.drdy_g = 1;
    ret = lsm6dsv16x_pin_int2_route_set(&dev_ctx, &pin_route);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_pin_int2_route_set failed: %d", ret);
    }

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
