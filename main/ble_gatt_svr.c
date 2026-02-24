#include "ble_gatt_svr.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include <string.h>

static const ble_uuid128_t imu_svc_uuid = BLE_UUID128_INIT(IMU_SVC_UUID_128);
static const ble_uuid128_t accel_chr_uuid = BLE_UUID128_INIT(ACCEL_CHR_UUID_128);
static const ble_uuid128_t gyro_chr_uuid = BLE_UUID128_INIT(GYRO_CHR_UUID_128);

static uint16_t accel_val_handle;
static uint16_t gyro_val_handle;

static int gatt_svr_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
    // Handle read/write operations
    switch (ctxt->op) {
        case BLE_GATT_ACCESS_OP_READ_CHR:
            // For now, return dummy data
            return BLE_ATT_ERR_UNLIKELY;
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
                .uuid = &accel_chr_uuid.u,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &accel_val_handle,
            },
            {
                .uuid = &gyro_chr_uuid.u,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &gyro_val_handle,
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

int gatt_svr_send_accel_notification(float x, float y, float z) {
    uint8_t data[12];
    memcpy(data, &x, 4);
    memcpy(data + 4, &y, 4);
    memcpy(data + 8, &z, 4);
    return ble_gatts_notify(0, accel_val_handle, data, sizeof(data));
}

int gatt_svr_send_gyro_notification(float x, float y, float z) {
    uint8_t data[12];
    memcpy(data, &x, 4);
    memcpy(data + 4, &y, 4);
    memcpy(data + 8, &z, 4);
    return ble_gatts_notify(0, gyro_val_handle, data, sizeof(data));
}