#include <stdatomic.h>
#include "driver/gpio.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bulk.h"
#include "../../protocol/vision.h"

#define DESC_LEN (TUD_CONFIG_DESC_LEN + TUD_VENDOR_DESC_LEN)
#define CFG(packet) {TUD_CONFIG_DESCRIPTOR(1,1,0,DESC_LEN,TUSB_DESC_CONFIG_ATT_SELF_POWERED,2), \
                     TUD_VENDOR_DESCRIPTOR(0,0,0x01,0x81,packet)}
static const uint8_t fs[] = CFG(64), hs[] = CFG(512);
static const tusb_desc_device_qualifier_t qualifier = {
    .bLength = sizeof(qualifier), .bDescriptorType = TUSB_DESC_DEVICE_QUALIFIER,
    .bcdUSB = 0x0200, .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE, .bNumConfigurations = 1
};
static tusb_desc_device_t device = {
    .bLength = sizeof(device), .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200, .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .bcdDevice = 0x0100, .bNumConfigurations = 1
};
static atomic_uint generation;
static uint32_t clock_device;
static _Atomic(TaskHandle_t) sender;

static void event(tinyusb_event_t *ev, void *context)
{
    if (ev->id == TINYUSB_EVENT_ATTACHED) {
        uint32_t id;
        do { id = esp_random(); } while (!id || id == atomic_load(&generation));
        atomic_store(&generation, id);
    } else if (ev->id == TINYUSB_EVENT_DETACHED) {
        atomic_store(&generation, 0);
    }
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage,
                                tusb_control_request_t const *request)
{
    static uint8_t reply[VISION_CLOCK_BYTES];
    if (request->bmRequestType != 0xc0 || request->bRequest != VISION_CLOCK_REQUEST ||
        request->wLength != sizeof(reply)) return false;
    if (stage != CONTROL_STAGE_SETUP) return true;
    const uint32_t epoch = bulk_session();
    const int64_t tick = esp_timer_get_time();
    if (!epoch || epoch != bulk_session() || tick <= 0) return false;
    const uint32_t token = request->wValue | ((uint32_t)request->wIndex << 16);
    vision_clock_reply(reply, token, clock_device, epoch, (uint64_t)tick);
    return tud_control_xfer(rhport, request, reply, sizeof(reply));
}

esp_err_t bulk_install(uint16_t vid, uint16_t pid, uint32_t device_id)
{
    if (!device_id) return ESP_ERR_INVALID_ARG;
    clock_device = device_id;
    device.idVendor = vid;
    device.idProduct = pid;
    if (!device.idVendor || !device.idProduct) return ESP_ERR_INVALID_ARG;
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    tinyusb_config_t cfg = TINYUSB_DEFAULT_CONFIG(event);
    cfg.phy.self_powered = true;
    cfg.phy.vbus_monitor_io = GPIO_NUM_7;
    cfg.descriptor.device = &device;
    cfg.descriptor.full_speed_config = fs;
    cfg.descriptor.high_speed_config = hs;
    cfg.descriptor.qualifier = &qualifier;
    return tinyusb_driver_install(&cfg);
}

uint32_t bulk_session(void)
{
    return atomic_load(&generation);
}

void tud_vendor_tx_cb(uint8_t idx, uint32_t sent_bytes)
{
    TaskHandle_t target = atomic_load(&sender);
    if (target) xTaskNotifyGive(target);
}

static bool enqueue(uint32_t session, const uint8_t *data, unsigned remaining)
{
    int64_t deadline = esp_timer_get_time() + 100000;
    while (remaining) {
        if (bulk_session() != session || !tud_ready() || tud_speed_get() != TUSB_SPEED_HIGH ||
            esp_timer_get_time() >= deadline) return false;
        uint32_t n = tud_vendor_write(data, remaining > 16384 ? 16384 : remaining);
        if (!n) {
            tud_vendor_write_flush();
            ulTaskNotifyTake(pdTRUE, 1);
            continue;
        }
        data += n;
        remaining -= n;
    }
    return true;
}

bool bulk_send(uint32_t session, const uint8_t *head, const uint8_t *image, unsigned bytes)
{
    sender = xTaskGetCurrentTaskHandle();
    if (!session || !enqueue(session, head, 56) || !enqueue(session, image, bytes)) {
        if (session && bulk_session() == session) tud_vendor_write_clear();
        return false;
    }
    tud_vendor_write_flush();
    return true;
}
