#pragma once
// Included after the sensor handles and transport error macros.
static esp_err_t verify_standby(int eye)
{
    const checks_t_cam checks = mode.standby_checks[eye];
    for (size_t i = 0; i < checks.n; ++i) {
        const check_t_cam check = checks.items[i];
        const uint8_t addr[] = {check.reg >> 8, check.reg & 255};
        uint8_t actual;
        TRY(i2c_master_transmit_receive(sensor[eye], addr, sizeof(addr), &actual, 1, 100));
        if ((actual & check.mask) != check.expected) {
            ESP_LOGE(TAG, "eye=%d reg=%04x read=%02x mask=%02x expected=%02x",
                     eye, check.reg, actual, check.mask, check.expected);
            return ESP_ERR_INVALID_RESPONSE;
        }
    }
    return ESP_OK;
}
