idf_component_register(SRCS "IMU_I2C.c"
                       PRIV_REQUIRES driver spi_flash lsm6dsv16x esp_timer nvs_flash esp_wifi esp_event esp_netif lwip
                       INCLUDE_DIRS "")
