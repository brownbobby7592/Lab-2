/*
 * IMU I2C example using LSM6DSV16X library
 */

#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdint.h>
#include <ctype.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "lsm6dsv16x_reg.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "lwip/ip4_addr.h"

static const char *TAG = "IMU_I2C";

#define I2C_PORT           I2C_NUM_0
#define I2C_SDA_GPIO       GPIO_NUM_8
#define I2C_SCL_GPIO       GPIO_NUM_9
#define INT2_GPIO          GPIO_NUM_2
#define I2C_FREQ_HZ        400000
#define IMU_I2C_ADDR_7BIT  (LSM6DSV16X_I2C_ADD_H >> 1)
#define LOG_EVERY_N_INTERRUPTS    120
#define DEFAULT_WIFI_AP_SSID      "ESP32S3_IMU_AP"
#define DEFAULT_WIFI_AP_PASSWORD  "esp32imu"
#define DEFAULT_WIFI_AP_CHANNEL   6
#define DEFAULT_WIFI_AP_MAX_CONN  4
// Default destination port for IMU telemetry when the firmware is in UDP transmit mode.
// A UDP receiver on the phone/PC listens on this port to receive the streamed sensor packets.
#define DEFAULT_IMU_UDP_PORT      3333
// Default TCP server port for IMU telemetry when the firmware is in TCP transmit mode.
// A client connects to this port on the ESP32 AP IP to receive the IMU byte stream.
#define DEFAULT_IMU_TCP_PORT      3334
// TCP port for the text-based control channel.
// A client can connect here and send commands like GET or SET MODE=TCP to reconfigure networking at runtime.
#define IMU_CONTROL_TCP_PORT      3335
// UDP port for the connectionless control channel.
// A client can send one UDP command datagram to this port and receive an OK/ERR response back.
#define IMU_CONTROL_UDP_PORT      3336
#define DEFAULT_AP_IP_ADDR        "192.168.4.1"
#define DEFAULT_UDP_DEST_IP_ADDR  "255.255.255.255"
#define TCP_CONTROL_RX_BUFFER_SIZE 256
#define CONTROL_RESPONSE_BUFFER_SIZE 256

typedef enum {
    IMU_TX_MODE_UDP = 0,
    IMU_TX_MODE_TCP = 1,
} imu_tx_mode_t;

typedef struct {
    char ap_ssid[33];
    char ap_password[65];
    uint8_t ap_channel;
    uint8_t ap_max_conn;
    uint16_t udp_port;
    uint16_t tcp_port;
    ip4_addr_t ap_ip;
    ip4_addr_t udp_dest_ip;
    imu_tx_mode_t tx_mode;
} imu_net_config_t;

static volatile uint32_t sample_counter = 0;
static volatile uint64_t last_interrupt_time = 0;
static TaskHandle_t imu_task_handle = NULL;
static esp_netif_t *wifi_ap_netif = NULL;
static imu_net_config_t g_net_cfg;
static int udp_data_sock = -1;
static int udp_control_sock = -1;
static int tcp_data_listen_sock = -1;
static int tcp_data_client_sock = -1;
static int tcp_control_listen_sock = -1;
static int tcp_control_client_sock = -1;
static char tcp_control_rx_buffer[TCP_CONTROL_RX_BUFFER_SIZE];
static size_t tcp_control_rx_len = 0;
static struct sockaddr_in udp_dest_addr;

// Configure ESP32 as I2C master for talking to the IMU over SDA/SCL.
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

// Driver callback used by ST's sensor library to write one register transaction over I2C.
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

// Driver callback used by ST's sensor library to read IMU registers over I2C.
static int32_t platform_read(void *handle, uint8_t reg, uint8_t *bufp, uint16_t len)
{
    i2c_port_t port = (i2c_port_t)(intptr_t)handle;
    esp_err_t ret = i2c_master_write_read_device(port, IMU_I2C_ADDR_7BIT, &reg, 1, bufp, len, pdMS_TO_TICKS(1000));
    return (ret == ESP_OK) ? 0 : -1;
}

// Driver delay hook so the sensor library can wait in milliseconds when needed.
static void platform_mdelay(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

// Convert quaternion to Euler angles (roll, pitch, yaw in radians).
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

// ISR for IMU INT2: tracks when new data-ready edges happen.
// It also notifies the processing task so sampling/report logic is interrupt-driven.
static void IRAM_ATTR int2_isr_handler(void *arg)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    last_interrupt_time = esp_timer_get_time();
    sample_counter++;

    if (imu_task_handle != NULL) {
        vTaskNotifyGiveFromISR(imu_task_handle, &higher_priority_task_woken);
        if (higher_priority_task_woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

// Configure GPIO interrupt input connected to IMU INT2 pin.
// Using falling-edge trigger per board wiring/signal behavior.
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

// Basic bus probe to confirm the IMU address responds before full configuration.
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

static void net_config_init_defaults(void)
{
    memset(&g_net_cfg, 0, sizeof(g_net_cfg));
    // Seed the runtime network config with the compile-time defaults.
    // Every later network function reads from this one shared structure.
    snprintf(g_net_cfg.ap_ssid, sizeof(g_net_cfg.ap_ssid), "%s", DEFAULT_WIFI_AP_SSID);
    snprintf(g_net_cfg.ap_password, sizeof(g_net_cfg.ap_password), "%s", DEFAULT_WIFI_AP_PASSWORD);
    g_net_cfg.ap_channel = DEFAULT_WIFI_AP_CHANNEL;
    g_net_cfg.ap_max_conn = DEFAULT_WIFI_AP_MAX_CONN;
    g_net_cfg.udp_port = DEFAULT_IMU_UDP_PORT;
    g_net_cfg.tcp_port = DEFAULT_IMU_TCP_PORT;
    g_net_cfg.tx_mode = IMU_TX_MODE_UDP;
    ip4addr_aton(DEFAULT_AP_IP_ADDR, &g_net_cfg.ap_ip);
    ip4addr_aton(DEFAULT_UDP_DEST_IP_ADDR, &g_net_cfg.udp_dest_ip);
}

static const char *tx_mode_to_string(imu_tx_mode_t mode)
{
    return (mode == IMU_TX_MODE_TCP) ? "TCP" : "UDP";
}

static void format_ip4_addr(const ip4_addr_t *addr, char *buffer, size_t buffer_len)
{
    snprintf(buffer, buffer_len, IPSTR, IP2STR(addr));
}

static char *trim_whitespace(char *value)
{
    while (*value != '\0' && isspace((unsigned char)*value)) {
        value++;
    }

    size_t len = strlen(value);
    while (len > 0 && isspace((unsigned char)value[len - 1])) {
        value[--len] = '\0';
    }

    return value;
}

static bool parse_u16_value(const char *value, uint16_t *out)
{
    char *end = NULL;
    long parsed = strtol(value, &end, 10);
    if (value[0] == '\0' || end == NULL || *end != '\0' || parsed < 1 || parsed > 65535) {
        return false;
    }

    *out = (uint16_t)parsed;
    return true;
}

static bool parse_u8_value(const char *value, uint8_t min_value, uint8_t max_value, uint8_t *out)
{
    char *end = NULL;
    long parsed = strtol(value, &end, 10);
    if (value[0] == '\0' || end == NULL || *end != '\0' || parsed < min_value || parsed > max_value) {
        return false;
    }

    *out = (uint8_t)parsed;
    return true;
}

static bool parse_ip4_value(const char *value, ip4_addr_t *out)
{
    return ip4addr_aton(value, out) != 0;
}

static void set_socket_nonblocking(int sock)
{
    int flags = fcntl(sock, F_GETFL, 0);
    if (flags >= 0) {
        fcntl(sock, F_SETFL, flags | O_NONBLOCK);
    }
}

static void close_socket_if_open(int *sock)
{
    if (*sock >= 0) {
        close(*sock);
        *sock = -1;
    }
}

static void build_status_response(char *response, size_t response_len)
{
    char ap_ip_str[16];
    char udp_dest_ip_str[16];

    // Convert binary IP values into text because the control interfaces are human-readable.
    format_ip4_addr(&g_net_cfg.ap_ip, ap_ip_str, sizeof(ap_ip_str));
    format_ip4_addr(&g_net_cfg.udp_dest_ip, udp_dest_ip_str, sizeof(udp_dest_ip_str));

    // Report the full current network state so a client can discover exactly how data/control are configured.
    snprintf(response, response_len,
             "OK mode=%s ssid=%s channel=%u ap_ip=%s udp_dest_ip=%s udp_port=%u tcp_port=%u control_tcp_port=%u control_udp_port=%u\n",
             tx_mode_to_string(g_net_cfg.tx_mode),
             g_net_cfg.ap_ssid,
             g_net_cfg.ap_channel,
             ap_ip_str,
             udp_dest_ip_str,
             g_net_cfg.udp_port,
             g_net_cfg.tcp_port,
             IMU_CONTROL_TCP_PORT,
             IMU_CONTROL_UDP_PORT);
}

static bool apply_config_token(char *key, char *value, bool *wifi_reconfig, bool *socket_reconfig,
                               char *response, size_t response_len)
{
    // This function is the config "switchboard": each KEY=VALUE token updates g_net_cfg,
    // and then tells the caller whether the Wi-Fi layer or only the sockets must be rebuilt.
    if (strcasecmp(key, "MODE") == 0) {
        if (strcasecmp(value, "UDP") == 0) {
            g_net_cfg.tx_mode = IMU_TX_MODE_UDP;
            return true;
        }
        if (strcasecmp(value, "TCP") == 0) {
            g_net_cfg.tx_mode = IMU_TX_MODE_TCP;
            return true;
        }
        snprintf(response, response_len, "ERR MODE must be TCP or UDP\n");
        return false;
    }

    if (strcasecmp(key, "UDP_PORT") == 0) {
        uint16_t port = 0;
        if (!parse_u16_value(value, &port)) {
            snprintf(response, response_len, "ERR UDP_PORT must be 1..65535\n");
            return false;
        }
        if (g_net_cfg.udp_port != port) {
            g_net_cfg.udp_port = port;
            *socket_reconfig = true;
        }
        return true;
    }

    if (strcasecmp(key, "TCP_PORT") == 0) {
        uint16_t port = 0;
        if (!parse_u16_value(value, &port)) {
            snprintf(response, response_len, "ERR TCP_PORT must be 1..65535\n");
            return false;
        }
        if (g_net_cfg.tcp_port != port) {
            g_net_cfg.tcp_port = port;
            *socket_reconfig = true;
        }
        return true;
    }

    if (strcasecmp(key, "AP_IP") == 0) {
        ip4_addr_t ip_addr;
        if (!parse_ip4_value(value, &ip_addr)) {
            snprintf(response, response_len, "ERR AP_IP must be a valid IPv4 address\n");
            return false;
        }
        if (g_net_cfg.ap_ip.addr != ip_addr.addr) {
            // AP IP changes require a full SoftAP reconfiguration because the netif and DHCP server use it.
            g_net_cfg.ap_ip = ip_addr;
            *wifi_reconfig = true;
        }
        return true;
    }

    if (strcasecmp(key, "UDP_DEST_IP") == 0) {
        ip4_addr_t ip_addr;
        if (!parse_ip4_value(value, &ip_addr)) {
            snprintf(response, response_len, "ERR UDP_DEST_IP must be a valid IPv4 address\n");
            return false;
        }
        // The UDP destination can change at runtime without rebuilding the AP itself.
        g_net_cfg.udp_dest_ip = ip_addr;
        udp_dest_addr.sin_addr.s_addr = g_net_cfg.udp_dest_ip.addr;
        return true;
    }

    if (strcasecmp(key, "SSID") == 0) {
        size_t len = strlen(value);
        if (len == 0 || len >= sizeof(g_net_cfg.ap_ssid)) {
            snprintf(response, response_len, "ERR SSID length must be 1..32\n");
            return false;
        }
        if (strcmp(g_net_cfg.ap_ssid, value) != 0) {
            snprintf(g_net_cfg.ap_ssid, sizeof(g_net_cfg.ap_ssid), "%s", value);
            *wifi_reconfig = true;
        }
        return true;
    }

    if (strcasecmp(key, "PASSWORD") == 0) {
        size_t len = strlen(value);
        if (len >= sizeof(g_net_cfg.ap_password) || (len > 0 && len < 8)) {
            snprintf(response, response_len, "ERR PASSWORD length must be 0 or 8..63\n");
            return false;
        }
        if (strcmp(g_net_cfg.ap_password, value) != 0) {
            snprintf(g_net_cfg.ap_password, sizeof(g_net_cfg.ap_password), "%s", value);
            *wifi_reconfig = true;
        }
        return true;
    }

    if (strcasecmp(key, "CHANNEL") == 0) {
        uint8_t channel = 0;
        if (!parse_u8_value(value, 1, 13, &channel)) {
            snprintf(response, response_len, "ERR CHANNEL must be 1..13\n");
            return false;
        }
        if (g_net_cfg.ap_channel != channel) {
            g_net_cfg.ap_channel = channel;
            *wifi_reconfig = true;
        }
        return true;
    }

    snprintf(response, response_len, "ERR Unknown key '%s'\n", key);
    return false;
}

static bool handle_control_command(const char *command, char *response, size_t response_len,
                                   bool *wifi_reconfig, bool *socket_reconfig)
{
    char local_buffer[TCP_CONTROL_RX_BUFFER_SIZE];
    snprintf(local_buffer, sizeof(local_buffer), "%s", command);

    // Both TCP control and UDP control feed into this same parser so there is only one command language.
    char *trimmed = trim_whitespace(local_buffer);
    *wifi_reconfig = false;
    *socket_reconfig = false;

    if (trimmed[0] == '\0') {
        snprintf(response, response_len, "ERR Empty command\n");
        return false;
    }

    if (strcasecmp(trimmed, "GET") == 0 || strcasecmp(trimmed, "STATUS") == 0) {
        build_status_response(response, response_len);
        return true;
    }

    if (strcasecmp(trimmed, "HELP") == 0) {
        snprintf(response, response_len,
                 "OK Commands: GET | SET MODE=<TCP|UDP> UDP_PORT=<n> TCP_PORT=<n> AP_IP=<a.b.c.d> UDP_DEST_IP=<a.b.c.d> SSID=<name> PASSWORD=<pass> CHANNEL=<1..13>\n");
        return true;
    }

    if (strncasecmp(trimmed, "SET", 3) != 0) {
        snprintf(response, response_len, "ERR Unsupported command\n");
        return false;
    }

    char *args = trim_whitespace(trimmed + 3);
    bool saw_assignment = false;
    char *save_ptr = NULL;
    for (char *token = strtok_r(args, " ,;\t", &save_ptr);
         token != NULL;
         token = strtok_r(NULL, " ,;\t", &save_ptr)) {
        // Support compound commands like:
        // SET MODE=TCP TCP_PORT=5001 AP_IP=192.168.5.1
        char *equals = strchr(token, '=');
        if (equals == NULL) {
            snprintf(response, response_len, "ERR Expected KEY=VALUE token, got '%s'\n", token);
            return false;
        }

        *equals = '\0';
        char *key = trim_whitespace(token);
        char *value = trim_whitespace(equals + 1);
        size_t value_len = strlen(value);
        if (value_len >= 2 && value[0] == '"' && value[value_len - 1] == '"') {
            value[value_len - 1] = '\0';
            value++;
        }

        if (!apply_config_token(key, value, wifi_reconfig, socket_reconfig, response, response_len)) {
            return false;
        }
        saw_assignment = true;
    }

    if (!saw_assignment) {
        snprintf(response, response_len, "ERR SET requires at least one KEY=VALUE pair\n");
        return false;
    }

    build_status_response(response, response_len);
    return true;
}

static void wifi_ap_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    // The SoftAP publishes station join/leave events through the ESP-IDF event loop.
    // Logging them helps verify that clients actually associate with the AP before attempting sockets.
    if (event_base != WIFI_EVENT) {
        return;
    }

    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *ev = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "AP STA connected: %02X:%02X:%02X:%02X:%02X:%02X, aid=%d",
                 ev->mac[0], ev->mac[1], ev->mac[2], ev->mac[3], ev->mac[4], ev->mac[5], ev->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *ev = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGI(TAG, "AP STA disconnected: %02X:%02X:%02X:%02X:%02X:%02X, aid=%d",
                 ev->mac[0], ev->mac[1], ev->mac[2], ev->mac[3], ev->mac[4], ev->mac[5], ev->aid);
    }
}

static esp_err_t wifi_init_softap(void)
{
    static bool wifi_stack_initialized = false;

    if (!wifi_stack_initialized) {
        // One-time bootstrap: networking core, event loop, netif object, and Wi-Fi driver.
        // This is required before the ESP32 can behave as a Wi-Fi access point at all.
        // Bring up the TCP/IP adapter layer once so the Wi-Fi driver has a network interface to bind to.
        esp_err_t rc = esp_netif_init();
        if (rc != ESP_OK) {
            return rc;
        }

        // Create the default ESP-IDF event loop used by the Wi-Fi driver to publish connection events.
        esp_err_t loop_rc = esp_event_loop_create_default();
        if (loop_rc != ESP_OK && loop_rc != ESP_ERR_INVALID_STATE) {
            return loop_rc;
        }

        // Create the default network interface object for SoftAP mode.
        // This is the logical interface that will own the AP IP address and DHCP server.
        wifi_ap_netif = esp_netif_create_default_wifi_ap();
        if (wifi_ap_netif == NULL) {
            return ESP_FAIL;
        }

        // Initialize the Wi-Fi driver with ESP-IDF's standard default settings.
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        esp_err_t init_rc = esp_wifi_init(&cfg);
        if (init_rc != ESP_OK) {
            return init_rc;
        }

        // Register one handler for all Wi-Fi events so we can log when stations join or leave the AP.
        esp_err_t register_rc = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_ap_event_handler, NULL);
        if (register_rc != ESP_OK) {
            return register_rc;
        }

        // Mark the one-time driver/bootstrap work complete so later reconfiguration only updates runtime settings.
        wifi_stack_initialized = true;
    }

    // Stop the Wi-Fi driver before changing AP settings.
    // This lets the code safely reapply SSID/password/channel/IP settings at runtime.
    esp_err_t stop_rc = esp_wifi_stop();
    if (stop_rc != ESP_OK) {
        ESP_LOGD(TAG, "esp_wifi_stop returned %s", esp_err_to_name(stop_rc));
    }

    // Stop the DHCP server before changing the AP interface address.
    // The DHCP service must be restarted after the new AP IP/gateway is applied.
    esp_err_t dhcps_stop_rc = esp_netif_dhcps_stop(wifi_ap_netif);
    if (dhcps_stop_rc != ESP_OK) {
        ESP_LOGD(TAG, "esp_netif_dhcps_stop returned %s", esp_err_to_name(dhcps_stop_rc));
    }

    esp_netif_ip_info_t ip_info;
    memset(&ip_info, 0, sizeof(ip_info));
    // Use the configured AP IP as both the interface address and gateway.
    // Clients connecting to this SoftAP will treat the ESP32 as their local gateway.
    ip4_addr_copy(ip_info.ip, g_net_cfg.ap_ip);
    ip4_addr_copy(ip_info.gw, g_net_cfg.ap_ip);
    // Use a /24 network so clients get addresses on the same 192.168.x.x subnet as the ESP32 AP.
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);

    // Apply the new IP settings to the SoftAP network interface.
    esp_err_t ip_rc = esp_netif_set_ip_info(wifi_ap_netif, &ip_info);
    if (ip_rc != ESP_OK) {
        return ip_rc;
    }

    // Restart the DHCP server so newly connecting stations receive an address on the updated subnet.
    esp_err_t dhcps_start_rc = esp_netif_dhcps_start(wifi_ap_netif);
    if (dhcps_start_rc != ESP_OK) {
        return dhcps_start_rc;
    }

    size_t ssid_len = strlen(g_net_cfg.ap_ssid);
    size_t password_len = strlen(g_net_cfg.ap_password);
    wifi_config_t wifi_config;
    memset(&wifi_config, 0, sizeof(wifi_config));
    // Copy the user-configured SSID/password into the driver config structure.
    memcpy(wifi_config.ap.ssid, g_net_cfg.ap_ssid, ssid_len);
    memcpy(wifi_config.ap.password, g_net_cfg.ap_password, password_len);
    wifi_config.ap.ssid_len = ssid_len;
    // Set radio channel and the max number of stations allowed to associate at once.
    wifi_config.ap.channel = g_net_cfg.ap_channel;
    wifi_config.ap.max_connection = g_net_cfg.ap_max_conn;
    // Use an open AP if the password is empty; otherwise require WPA2-PSK authentication.
    wifi_config.ap.authmode = (password_len == 0) ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    // PMF is left optional so common mobile/desktop clients can join without extra requirements.
    wifi_config.ap.pmf_cfg.required = false;

    // Select Access Point mode explicitly.
    // This means the ESP32 advertises its own SSID instead of attempting to join another router.
    esp_err_t mode_rc = esp_wifi_set_mode(WIFI_MODE_AP);
    if (mode_rc != ESP_OK) {
        return mode_rc;
    }

    // Apply the completed AP configuration to the AP interface.
    // This commits SSID, password, channel, auth mode, and connection limit to the Wi-Fi driver.
    esp_err_t cfg_rc = esp_wifi_set_config(WIFI_IF_AP, &wifi_config);
    if (cfg_rc != ESP_OK) {
        return cfg_rc;
    }

    // Start beaconing the AP so clients can discover the SSID, associate, and request an IP address.
    esp_err_t start_rc = esp_wifi_start();
    if (start_rc != ESP_OK) {
        return start_rc;
    }

    char ap_ip_str[16];
    format_ip4_addr(&g_net_cfg.ap_ip, ap_ip_str, sizeof(ap_ip_str));
    // Once this log appears, the Wi-Fi layer is ready and the socket layer can be created on top of it.
    ESP_LOGI(TAG, "WiFi AP started. SSID=%s PASSWORD=%s CHANNEL=%u IP=%s MODE=%s",
             g_net_cfg.ap_ssid,
             g_net_cfg.ap_password,
             g_net_cfg.ap_channel,
             ap_ip_str,
             tx_mode_to_string(g_net_cfg.tx_mode));

    return ESP_OK;
}

static int create_tcp_server_socket(uint16_t port, const char *label)
{
    // TCP server sockets are used when the ESP32 must wait for a client to connect first
    // (telemetry in TCP mode and the line-based TCP control channel).
    int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create %s socket: errno=%d", label, errno);
        return -1;
    }

    int opt = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in listen_addr;
    memset(&listen_addr, 0, sizeof(listen_addr));
    listen_addr.sin_family = AF_INET;
    listen_addr.sin_port = htons(port);
    listen_addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(sock, (struct sockaddr *)&listen_addr, sizeof(listen_addr)) != 0) {
        ESP_LOGE(TAG, "%s bind failed: errno=%d", label, errno);
        close_socket_if_open(&sock);
        return -1;
    }

    if (listen(sock, 1) != 0) {
        ESP_LOGE(TAG, "%s listen failed: errno=%d", label, errno);
        close_socket_if_open(&sock);
        return -1;
    }

    set_socket_nonblocking(sock);
    return sock;
}

static int create_udp_listener_socket(uint16_t port, const char *label)
{
    // UDP listener sockets are used for stateless request/response control traffic.
    // No handshake is required; a client sends one datagram and waits for a reply.
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create %s socket: errno=%d", label, errno);
        return -1;
    }

    int opt = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in listen_addr;
    memset(&listen_addr, 0, sizeof(listen_addr));
    listen_addr.sin_family = AF_INET;
    listen_addr.sin_port = htons(port);
    listen_addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(sock, (struct sockaddr *)&listen_addr, sizeof(listen_addr)) != 0) {
        ESP_LOGE(TAG, "%s bind failed: errno=%d", label, errno);
        close_socket_if_open(&sock);
        return -1;
    }

    set_socket_nonblocking(sock);
    return sock;
}

static void close_all_network_sockets(void)
{
    // Centralized cleanup makes runtime reconfiguration safe:
    // ports can change without leaving old listeners or stale clients behind.
    close_socket_if_open(&udp_data_sock);
    close_socket_if_open(&udp_control_sock);
    close_socket_if_open(&tcp_data_client_sock);
    close_socket_if_open(&tcp_data_listen_sock);
    close_socket_if_open(&tcp_control_client_sock);
    close_socket_if_open(&tcp_control_listen_sock);
    tcp_control_rx_len = 0;
}

static void net_stream_init(void)
{
    // This function is the transport-layer bring-up.
    // It runs after Wi-Fi starts and any time a control command changes ports/destinations.
    // Tear down any old sockets first so a runtime config change does not leave stale ports open.
    close_all_network_sockets();

    // Create the UDP socket used for telemetry in UDP mode.
    // UDP is connectionless, so packets can be sent immediately without waiting for a client handshake.
    udp_data_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (udp_data_sock < 0) {
        ESP_LOGE(TAG, "Failed to create UDP data socket: errno=%d", errno);
    } else {
        int broadcast = 1;
        // Enable broadcast so the default destination 255.255.255.255 is allowed.
        setsockopt(udp_data_sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));
        set_socket_nonblocking(udp_data_sock);

        memset(&udp_dest_addr, 0, sizeof(udp_dest_addr));
        udp_dest_addr.sin_family = AF_INET;
        // Point the UDP sender at the currently configured destination IP and port.
        udp_dest_addr.sin_port = htons(g_net_cfg.udp_port);
        udp_dest_addr.sin_addr.s_addr = g_net_cfg.udp_dest_ip.addr;
    }

    // Open a TCP server for telemetry mode so a PC/phone can connect and receive a byte stream.
    tcp_data_listen_sock = create_tcp_server_socket(g_net_cfg.tcp_port, "TCP data server");
    // Open a separate TCP server for text-based control commands.
    tcp_control_listen_sock = create_tcp_server_socket(IMU_CONTROL_TCP_PORT, "TCP control server");
    // Also listen for control commands over UDP for clients that prefer connectionless request/response.
    udp_control_sock = create_udp_listener_socket(IMU_CONTROL_UDP_PORT, "UDP control listener");

    char ap_ip_str[16];
    char udp_dest_ip_str[16];
    format_ip4_addr(&g_net_cfg.ap_ip, ap_ip_str, sizeof(ap_ip_str));
    format_ip4_addr(&g_net_cfg.udp_dest_ip, udp_dest_ip_str, sizeof(udp_dest_ip_str));
    ESP_LOGI(TAG,
             "Network ready: mode=%s ap_ip=%s udp_dest_ip=%s udp_port=%u tcp_port=%u control_tcp_port=%u control_udp_port=%u",
             tx_mode_to_string(g_net_cfg.tx_mode),
             ap_ip_str,
             udp_dest_ip_str,
             g_net_cfg.udp_port,
             g_net_cfg.tcp_port,
             IMU_CONTROL_TCP_PORT,
             IMU_CONTROL_UDP_PORT);
}

static void accept_client_if_available(int listen_sock, int *client_sock, const char *label)
{
    if (listen_sock < 0) {
        return;
    }

    struct sockaddr_in source_addr;
    socklen_t addr_len = sizeof(source_addr);
    // Nonblocking accept lets the main loop poll for new clients without stalling sensor acquisition.
    int new_client_sock = accept(listen_sock, (struct sockaddr *)&source_addr, &addr_len);
    if (new_client_sock < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK) {
            ESP_LOGD(TAG, "%s accept failed: errno=%d", label, errno);
        }
        return;
    }

    set_socket_nonblocking(new_client_sock);
    // Keep only the most recent client connection for each server.
    // If a new client connects, the previous one is dropped and replaced.
    close_socket_if_open(client_sock);
    *client_sock = new_client_sock;

    ESP_LOGI(TAG, "%s client connected: %s:%d",
             label,
             inet_ntoa(source_addr.sin_addr),
             ntohs(source_addr.sin_port));
}

static void apply_runtime_network_config(bool wifi_reconfig, bool socket_reconfig)
{
    // Control commands do not directly touch driver/socket internals.
    // Instead they flip flags, and this function performs the required rebuild sequence in one place.
    if (wifi_reconfig) {
        // Rebuild the SoftAP when SSID/password/channel/IP changes were requested by a control command.
        esp_err_t wifi_rc = wifi_init_softap();
        if (wifi_rc != ESP_OK) {
            ESP_LOGE(TAG, "Failed to reconfigure WiFi AP: %s", esp_err_to_name(wifi_rc));
            return;
        }
        // A Wi-Fi restart can invalidate the network state, so recreate sockets afterward as well.
        socket_reconfig = true;
    }

    if (socket_reconfig) {
        // Reopen sockets so port changes and destination changes take effect immediately.
        net_stream_init();
    }
}

static void process_udp_control_commands(void)
{
    if (udp_control_sock < 0) {
        return;
    }

    while (1) {
        // Poll and drain all pending UDP control datagrams in this iteration so commands are handled promptly.
        struct sockaddr_in source_addr;
        socklen_t source_len = sizeof(source_addr);
        char command_buffer[TCP_CONTROL_RX_BUFFER_SIZE];
        // Read one UDP control datagram if available.
        // Because the socket is nonblocking, a lack of data simply ends this polling pass.
        ssize_t recv_len = recvfrom(udp_control_sock,
                                    command_buffer,
                                    sizeof(command_buffer) - 1,
                                    MSG_DONTWAIT,
                                    (struct sockaddr *)&source_addr,
                                    &source_len);
        if (recv_len < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                ESP_LOGD(TAG, "UDP control recv failed: errno=%d", errno);
            }
            break;
        }

        command_buffer[recv_len] = '\0';

        char response[CONTROL_RESPONSE_BUFFER_SIZE];
        bool wifi_reconfig = false;
        bool socket_reconfig = false;
        // Parse commands such as GET or SET MODE=TCP and compute whether Wi-Fi or sockets need rebuilding.
        handle_control_command(command_buffer, response, sizeof(response), &wifi_reconfig, &socket_reconfig);

        // Send a plain-text OK/ERR response back to the same host/port that sent the command.
        sendto(udp_control_sock,
               response,
               strlen(response),
               0,
               (struct sockaddr *)&source_addr,
               source_len);

        // Apply any requested runtime changes after responding.
        apply_runtime_network_config(wifi_reconfig, socket_reconfig);
    }
}

static void process_tcp_control_client(void)
{
    if (tcp_control_client_sock < 0) {
        return;
    }

    while (1) {
        // TCP is a byte stream, not a message protocol, so commands may arrive split across multiple recv() calls.
        char recv_buffer[96];
        // Read available bytes from the active TCP control client without blocking the sampling loop.
        ssize_t recv_len = recv(tcp_control_client_sock, recv_buffer, sizeof(recv_buffer), MSG_DONTWAIT);
        if (recv_len < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                ESP_LOGI(TAG, "TCP control client disconnected (recv errno=%d)", errno);
                close_socket_if_open(&tcp_control_client_sock);
                tcp_control_rx_len = 0;
            }
            break;
        }

        if (recv_len == 0) {
            ESP_LOGI(TAG, "TCP control client disconnected");
            close_socket_if_open(&tcp_control_client_sock);
            tcp_control_rx_len = 0;
            break;
        }

        if (tcp_control_rx_len + (size_t)recv_len >= sizeof(tcp_control_rx_buffer)) {
            static const char *too_long_msg = "ERR command too long\n";
            // Reject oversized commands instead of overflowing the command assembly buffer.
            send(tcp_control_client_sock, too_long_msg, strlen(too_long_msg), MSG_DONTWAIT);
            tcp_control_rx_len = 0;
            continue;
        }

        // Append this chunk to the persistent receive buffer because TCP may deliver commands in pieces.
        memcpy(tcp_control_rx_buffer + tcp_control_rx_len, recv_buffer, (size_t)recv_len);
        tcp_control_rx_len += (size_t)recv_len;
        tcp_control_rx_buffer[tcp_control_rx_len] = '\0';

        char *line_start = tcp_control_rx_buffer;
        char *newline = NULL;
        // Process one complete newline-terminated command at a time.
        while ((newline = strchr(line_start, '\n')) != NULL) {
            *newline = '\0';
            char response[CONTROL_RESPONSE_BUFFER_SIZE];
            bool wifi_reconfig = false;
            bool socket_reconfig = false;
            handle_control_command(line_start, response, sizeof(response), &wifi_reconfig, &socket_reconfig);
            // Return a human-readable result line to the connected TCP control client.
            send(tcp_control_client_sock, response, strlen(response), MSG_DONTWAIT);
            apply_runtime_network_config(wifi_reconfig, socket_reconfig);
            line_start = newline + 1;
        }

        // Keep any trailing partial command bytes for the next TCP read.
        size_t remaining = strlen(line_start);
        memmove(tcp_control_rx_buffer, line_start, remaining + 1);
        tcp_control_rx_len = remaining;
    }
}

static void net_poll(void)
{
    // This is the top-level network service function called from the IMU loop.
    // It ties the listeners and control handlers together without creating a separate networking task.
    // Poll both TCP listeners and both control paths once per main-loop iteration.
    // Everything is nonblocking so networking work can coexist with the interrupt-driven IMU loop.
    accept_client_if_available(tcp_data_listen_sock, &tcp_data_client_sock, "TCP data");
    accept_client_if_available(tcp_control_listen_sock, &tcp_control_client_sock, "TCP control");
    process_tcp_control_client();
    process_udp_control_commands();
}

static void net_stream_send_packet(const uint8_t *packet, size_t len)
{
    // Single dispatch point for outgoing telemetry.
    // The IMU code builds one packet format; this function decides whether it goes out over UDP or TCP.
    if (g_net_cfg.tx_mode == IMU_TX_MODE_UDP) {
        if (udp_data_sock < 0) {
            return;
        }

        // In UDP mode, immediately send the packet to the configured destination.
        // No client connection is required; listeners simply need to be bound to the right port.
        ssize_t udp_ret = sendto(udp_data_sock, packet, len, 0,
                                 (struct sockaddr *)&udp_dest_addr, sizeof(udp_dest_addr));
        if (udp_ret < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            ESP_LOGD(TAG, "UDP send failed: errno=%d", errno);
        }
        return;
    }

    if (tcp_data_client_sock >= 0) {
        // In TCP mode, only send when a client has already connected to the telemetry server socket.
        ssize_t tcp_ret = send(tcp_data_client_sock, packet, len, MSG_DONTWAIT);
        if (tcp_ret < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            ESP_LOGI(TAG, "TCP client disconnected (send errno=%d)", errno);
            close_socket_if_open(&tcp_data_client_sock);
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting IMU I2C example");

    // Overall startup order:
    // 1) bring up NVS/Wi-Fi/AP,
    // 2) create sockets,
    // 3) configure IMU + interrupt path,
    // 4) on each interrupt, service networking, build a packet, and transmit it.

    // Initialize NVS because the Wi-Fi stack depends on it for internal storage/calibration data.
    esp_err_t ret_nvs = nvs_flash_init();
    if (ret_nvs == ESP_ERR_NVS_NO_FREE_PAGES || ret_nvs == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret_nvs = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret_nvs);

    // Load default SSID/IP/port/mode settings into the runtime network config structure.
    net_config_init_defaults();
    // Start the ESP32 as a SoftAP so external clients can connect directly to it.
    ESP_ERROR_CHECK(wifi_init_softap());
    // Create the data and control sockets after the AP is up.
    net_stream_init();

    // Capture this task handle so ISR can wake the processing loop on each IMU interrupt.
    imu_task_handle = xTaskGetCurrentTaskHandle();

    i2c_master_init();
    gpio_int_init();
    i2c_scan();

    // Create sensor driver context so ST library calls route through platform_read/write.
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

    /* Configure sensor for 120 Hz operation and route DRDY events to INT2. */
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

    /* Explicitly enable interrupt generation and use pulsed DRDY for edge-triggered GPIO ISR. */
    lsm6dsv16x_interrupt_mode_t int_mode = {0};
    int_mode.enable = 1;
    int_mode.lir = 0;
    ret = lsm6dsv16x_interrupt_enable_set(&dev_ctx, int_mode);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_interrupt_enable_set failed: %d", ret);
    }
    ret = lsm6dsv16x_data_ready_mode_set(&dev_ctx, LSM6DSV16X_DRDY_PULSED);
    if (ret != 0) {
        ESP_LOGW(TAG, "lsm6dsv16x_data_ready_mode_set failed: %d", ret);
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

    // Short startup settle delay before entering the read/notify loop.
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "Ready to read sensor data...");

    while (1) {
        // Service any pending network work before waiting on the next IMU interrupt.
        // This keeps control commands responsive while the same task also handles sensor sampling.
        net_poll();

        // Wait for INT2 interrupts; warn if none are seen for 2 seconds.
        uint32_t pending_interrupts = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000));
        if (pending_interrupts == 0) {
            ESP_LOGW(TAG, "No INT2 interrupts detected in 2s (check IMU DRDY route/wiring/edge)");
            continue;
        }

        // Snapshot total interrupts and derive exact sequence number for each pending event.
        uint32_t total_interrupts = sample_counter;
        uint32_t first_interrupt_in_batch = (total_interrupts >= pending_interrupts)
            ? (total_interrupts - pending_interrupts + 1)
            : 1;

        // Process each pending capture so acquisition is interrupt-driven at the sensor's ODR.
        for (uint32_t interrupt_index = 0; interrupt_index < pending_interrupts; interrupt_index++) {
            uint32_t current_interrupt_count = first_interrupt_in_batch + interrupt_index;

            // Use each interrupt event as a trigger so Wi-Fi packet sends track the 120Hz data-ready cadence.

            // Read accelerometer raw counts, then convert to m/s^2 for human-readable logs.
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

            // Read gyro raw counts, then convert to dps for easier interpretation in logs.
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
            // Read FIFO and extract SFLP game rotation vector (3x float16) when available.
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
                    // Rotation vector -> quaternion: (x,y,z) are vector part; scalar is recovered as qw.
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

            // Timestamp is captured from the latest interrupt when this report is emitted.
            uint64_t timestamp = last_interrupt_time;
            if ((current_interrupt_count % LOG_EVERY_N_INTERRUPTS) == 0) {
                ESP_LOGI(TAG, "[%llu us] IRQ#%u | Accel: %.2f, %.2f, %.2f m/s² | Gyro: %.2f, %.2f, %.2f dps | Euler: %.2f°, %.2f°, %.2f°",
                         timestamp, current_interrupt_count,
                         accel_x, accel_y, accel_z,
                         gyro_x, gyro_y, gyro_z,
                         roll, pitch, yaw);
            }

            // Pack telemetry into a fixed 33-byte network packet for consistent host-side decoding.
            // Layout: [0..2]=header, [3..6]=interrupt count, [7..14]=interrupt timestamp,
            // [15..20]=accel raw xyz int16, [21..26]=gyro raw xyz int16, [27..32]=quat xyz float16.
            uint8_t packet[33];
            packet[0] = 0xAA;
            packet[1] = 0xAA;
            packet[2] = 0xAA;
            uint32_t counter = current_interrupt_count;
            memcpy(packet + 3, &counter, 4);
            memcpy(packet + 7, &timestamp, 8);
            memcpy(packet + 15, acceleration_raw, 6); // 3 int16 accel raw
            memcpy(packet + 21, gyro_raw, 6); // 3 int16 gyro raw
            // Quaternion x/y/z are compressed to float16 to fit the compact packet budget.
            uint16_t qx_half = float_to_half(qx);
            uint16_t qy_half = float_to_half(qy);
            uint16_t qz_half = float_to_half(qz);
            memcpy(packet + 27, &qx_half, 2);
            memcpy(packet + 29, &qy_half, 2);
            memcpy(packet + 31, &qz_half, 2);

            // Send the finished packet using the currently selected transport (UDP broadcast/unicast or TCP stream).
            // This is where the sensor pipeline hands off to the network pipeline.
            net_stream_send_packet(packet, sizeof(packet));
        }
    }
}
