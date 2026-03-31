#include "ble_gatt_svr.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include <string.h>
#include "os/os_mbuf.h"
#include "esp_log.h"

static const char *TAG = "BLE_GATT";

static const ble_uuid128_t imu_svc_uuid = BLE_UUID128_INIT(IMU_SVC_UUID_128);
static const ble_uuid128_t imu_data_chr_uuid = BLE_UUID128_INIT(IMU_DATA_CHR_UUID_128);

static uint16_t imu_data_val_handle;
static uint8_t imu_data_buffer[33];  // Buffer to hold current IMU data packet
static uint16_t imu_conn_handle = BLE_HS_CONN_HANDLE_NONE;

static int gatt_svr_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    switch (ctxt->op) {
        case BLE_GATT_ACCESS_OP_READ_CHR:
            os_mbuf_append(ctxt->om, imu_data_buffer, sizeof(imu_data_buffer));
            return 0;
        default:
            return BLE_ATT_ERR_UNLIKELY;
    }
}

static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &imu_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &imu_data_chr_uuid.u,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &imu_data_val_handle,
            },
            { 0 }
        }
    },
    { 0 }
};

void gatt_svr_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg) {
    char buf[BLE_UUID_STR_LEN];

    switch (ctxt->op) {
    case BLE_GATT_REGISTER_OP_SVC:
        MODLOG_DFLT(DEBUG, "registered service %s with handle=%d\n",
                    ble_uuid_to_str(ctxt->svc.svc_def->uuid, buf),
                    ctxt->svc.handle);
        break;

    case BLE_GATT_REGISTER_OP_CHR:
        MODLOG_DFLT(DEBUG, "registering characteristic %s with "
                    "def_handle=%d val_handle=%d\n",
                    ble_uuid_to_str(ctxt->chr.chr_def->uuid, buf),
                    ctxt->chr.def_handle,
                    ctxt->chr.val_handle);
        break;

    case BLE_GATT_REGISTER_OP_DSC:
        MODLOG_DFLT(DEBUG, "registering descriptor %s with handle=%d\n",
                    ble_uuid_to_str(ctxt->dsc.dsc_def->uuid, buf),
                    ctxt->dsc.handle);
        break;

    default:
        assert(0);
        break;
    }
}

int gatt_svr_init(void) {
    int rc;

    ble_svc_gap_device_name_set("ESP32_IMU");
    ble_svc_gap_init();
    ble_svc_gatt_init();

    rc = ble_gatts_count_cfg(gatt_svr_svcs);
    if (rc != 0) {
        return rc;
    }

    rc = ble_gatts_add_svcs(gatt_svr_svcs);
    if (rc != 0) {
        return rc;
    }

    return 0;
}

void gatt_svr_set_conn_handle(uint16_t conn_handle) {
    imu_conn_handle = conn_handle;
}

void gatt_svr_clear_conn_handle(void) {
    imu_conn_handle = BLE_HS_CONN_HANDLE_NONE;
}

int gatt_svr_send_imu_notification(uint8_t data[33]) {
    memcpy(imu_data_buffer, data, 33);

    if (imu_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        struct os_mbuf *om = ble_hs_mbuf_from_flat(imu_data_buffer, sizeof(imu_data_buffer));
        if (om == NULL) {
            ESP_LOGE(TAG, "Failed to allocate mbuf for notification");
            return BLE_HS_ENOMEM;
        }

        int rc = ble_gatts_notify_custom(imu_conn_handle, imu_data_val_handle, om);
        if (rc == 0) {
            ESP_LOGD(TAG, "Direct notification sent");
            return 0;
        }

        ESP_LOGD(TAG, "Direct notification rc=%d, falling back to chr_updated", rc);
    }

    // Refresh characteristic value so clients that perform READ can fetch latest packet,
    // and let NimBLE notify subscribed clients (CCCD managed by stack).
    ble_gatts_chr_updated(imu_data_val_handle);
    ESP_LOGD(TAG, "IMU characteristic updated");
    return 0;
}