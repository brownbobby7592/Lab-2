idf_component_register(SRCS "IMU_I2C.c" "ble_gatt_svr.c"
                       PRIV_REQUIRES driver spi_flash lsm6dsv16x esp_timer bt nvs_flash
                       INCLUDE_DIRS "")
