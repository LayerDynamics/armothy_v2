#pragma once
#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>
esp_err_t bulk_install(uint16_t vid, uint16_t pid, uint32_t device_id);
uint32_t bulk_session(void);
bool bulk_send(uint32_t session, const uint8_t *head, const uint8_t *image, unsigned bytes);
