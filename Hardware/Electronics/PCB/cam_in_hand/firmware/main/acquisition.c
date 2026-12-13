// Bench-only monitor for two independent camera DMA streams. EOF is not exposure time.
#include <stdatomic.h>
#ifdef VISION_USB
#include "bulk.h"
#endif
#include <inttypes.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/isp.h"
#include "esp_cam_ctlr.h"
#include "esp_cam_ctlr_csi.h"
#include "esp_cam_ctlr_dvp.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_ldo_regulator.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static const char *TAG = "VISION-M1";
enum { LEFT, RIGHT, EYES, BUFFERS = 5 };
enum { PWR = 8, RST_L = 29, RST_R = 30 };
#include "profile.h"

static i2c_master_dev_handle_t sensor[EYES];
static esp_cam_ctlr_handle_t cam[EYES];
static esp_ldo_channel_handle_t phy;
static isp_proc_handle_t isp;
static QueueHandle_t ready;
typedef struct {
    uint8_t *data[BUFFERS];
    atomic_bool busy[BUFFERS];
    atomic_uint drops, errors;
    uint32_t session[BUFFERS];
    size_t bytes;
} channel_t;
static channel_t channel[EYES];
typedef struct {
    channel_t *ch;
    int index;
    int64_t eof_us;
    size_t size;
    exposure_t stamp;
} frame_t;

#ifdef VISION_USB
#define HISTORY 8
static trigger_t edges[HISTORY];
static uint32_t edge_id;
static portMUX_TYPE edge_lock = portMUX_INITIALIZER_UNLOCKED;
static void vsync_edge(void *arg)
{
    const int64_t us = esp_timer_get_time();
    const uint32_t epoch = bulk_session();
    portENTER_CRITICAL_ISR(&edge_lock);
    ++edge_id;
    edges[edge_id % HISTORY] = (trigger_t){us,edge_id,epoch};
    portEXIT_CRITICAL_ISR(&edge_lock);
}
#endif

static bool IRAM_ATTR next_buffer(esp_cam_ctlr_handle_t ctlr, esp_cam_ctlr_trans_t *tx, void *arg)
{
    channel_t *ch = arg;
    for (int i = 0; i < BUFFERS; ++i) {
        if (!atomic_exchange(&ch->busy[i], true)) {
#ifdef VISION_USB
            ch->session[i] = bulk_session();
#endif
            tx->buffer = ch->data[i];
            tx->buflen = tx->received_size = ch->bytes;
            return false;
        }
    }
    atomic_fetch_add(&ch->drops, 1);
    tx->buffer = NULL; // IDF's backup buffer absorbs this frame
    return false;
}

static bool IRAM_ATTR complete(esp_cam_ctlr_handle_t ctlr, esp_cam_ctlr_trans_t *tx, void *arg)
{
    channel_t *ch = arg;
    BaseType_t yield = pdFALSE;
    for (int i = 0; i < BUFFERS; ++i) {
        if (tx->buffer != ch->data[i]) continue;
        frame_t frame = {ch, i, esp_timer_get_time(), tx->received_size, {0}};
        if (!xQueueSendFromISR(ready, &frame, &yield)) {
            atomic_store(&ch->busy[i], false);
            atomic_fetch_add(&ch->drops, 1);
        }
        return yield == pdTRUE;
    }
    atomic_fetch_add(&ch->errors, 1);
    return false;
}

static bool IRAM_ATTR csi_error(esp_cam_ctlr_handle_t ctlr,
                               const esp_cam_ctlr_error_event_data_t *event, void *arg)
{
    atomic_fetch_add(&((channel_t *)arg)->errors, 1);
    return false;
}

static void wait_ms(unsigned ms)
{
    if (ms) vTaskDelay(pdMS_TO_TICKS(ms) + 1);
}

#define TRY(expr) ESP_RETURN_ON_ERROR((expr), TAG, #expr)
static esp_err_t program(int eye, script_t script)
{
    for (size_t i = 0; i < script.n; ++i) {
        write_t_cam op = script.items[i];
        const uint8_t cmd[] = {op.reg >> 8, op.reg & 255, op.value};
        TRY(i2c_master_transmit(sensor[eye], cmd, sizeof(cmd), 100));
        wait_ms(op.wait_ms);
    }
    return ESP_OK;
}

#include "standby.h"

static esp_err_t probe(void)
{
    i2c_master_bus_handle_t bus;
    const i2c_master_bus_config_t pins = {
        .i2c_port = I2C_NUM_1, .scl_io_num = 27, .sda_io_num = 28,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7
    };
    TRY(i2c_new_master_bus(&pins, &bus));
    TRY(gpio_set_level(PWR, 1));
    wait_ms(mode.rail_ms);
    for (int i = 0; i < EYES; ++i) {
        TRY(gpio_set_level(i == LEFT ? RST_L : RST_R, 1));
        wait_ms(mode.boot_ms);
        // OH3 E1 straps select wire bytes C0 (ground) and 20 (DOVDD). IDF accepts 7-bit addresses.
        const i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = i == LEFT ? 0x60 : 0x10, .scl_speed_hz = 100000
        };
        TRY(i2c_master_bus_add_device(bus, &cfg, &sensor[i]));
        const uint8_t reg[] = {0x30, 0x0a};
        uint8_t id[2];
        TRY(i2c_master_transmit_receive(sensor[i], reg, sizeof(reg), id, sizeof(id), 100));
        ESP_LOGI(TAG, "eye=%d address=%02x silicon=%02x%02x", i, cfg.device_address, id[0], id[1]);
        if (id[0] != 0x92 || id[1] != 0x81) return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

#include "../../protocol/vision.h"
#include "esp_mac.h"
#include "esp_random.h"

static esp_err_t begin_capture(void)
{
    ready = xQueueCreate(EYES * BUFFERS, sizeof(frame_t));
    if (!ready) return ESP_ERR_NO_MEM;
    for (int i = 0; i < EYES; ++i) {
        channel[i].bytes = mode.w * mode.h;
        for (int j = 0; j < BUFFERS; ++j) {
            channel[i].data[j] = heap_caps_aligned_alloc(128, channel[i].bytes,
                                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!channel[i].data[j]) return ESP_ERR_NO_MEM;
        }
    }
    const esp_ldo_channel_config_t ldo = {.chan_id = 3, .voltage_mv = 2500};
    TRY(esp_ldo_acquire_channel(&ldo, &phy));
    const esp_cam_ctlr_dvp_pin_config_t pins = {
        .data_width = CAM_CTLR_DATA_WIDTH_8, .data_io = {16,17,18,19,20,21,22,23},
        .pclk_io = 24, .de_io = 25, .vsync_io = 26, .xclk_io = GPIO_NUM_NC
    };
    const esp_cam_ctlr_dvp_config_t dvp = {
        .clk_src = CAM_CLK_SRC_DEFAULT, .h_res = mode.w, .v_res = mode.h,
        .input_data_color_type = CAM_CTLR_COLOR_RAW8, .output_data_color_type = CAM_CTLR_COLOR_RAW8,
        .external_xtal = true, .dma_burst_size = 64, .pin = &pins
    };
    TRY(esp_cam_new_dvp_ctlr(&dvp, &cam[LEFT]));
    const esp_cam_ctlr_csi_config_t csi = {
        .h_res = mode.w, .v_res = mode.h, .lane_bit_rate_mbps = mode.lane_rate,
        .input_data_color_type = CAM_CTLR_COLOR_RAW8, .output_data_color_type = CAM_CTLR_COLOR_RAW8,
        .data_lane_num = 2, .queue_items = 1
    };
    TRY(esp_cam_new_csi_ctlr(&csi, &cam[RIGHT]));
    for (int i = 0; i < EYES; ++i) {
        const esp_cam_ctlr_evt_cbs_t cbs = {
            .on_get_new_trans = next_buffer, .on_trans_finished = complete,
            .on_error = i == RIGHT ? csi_error : NULL
        };
        TRY(esp_cam_ctlr_register_event_callbacks(cam[i], &cbs, &channel[i]));
        TRY(esp_cam_ctlr_enable(cam[i]));
    }
    // RAW monochrome. IDF 6.1 explicitly rejects esp_isp_enable in bypass mode.
    const esp_isp_processor_cfg_t cfg = {
        .clk_hz = 80000000, .input_data_source = ISP_INPUT_DATA_SOURCE_CSI,
        .input_data_color_type = ISP_COLOR_RAW8, .output_data_color_type = ISP_COLOR_RAW8,
        .h_res = mode.w, .v_res = mode.h, .flags.bypass_isp = true
    };
    TRY(esp_isp_new_processor(&cfg, &isp));
    TRY(esp_cam_ctlr_start(cam[RIGHT]));
    TRY(esp_cam_ctlr_start(cam[LEFT]));
#ifdef VISION_USB
    // bulk_install already owns the GPIO ISR service. Observe OH3 even
    // during the first characterization run, before offsets are known.
    if (mode.standby_checks[LEFT].n) {
        TRY(gpio_set_intr_type(GPIO_NUM_26, GPIO_INTR_POSEDGE));
        TRY(gpio_isr_handler_add(GPIO_NUM_26, vsync_edge, NULL));
    }
#endif
    TRY(program(RIGHT, mode.scripts[2]));
    TRY(program(LEFT, mode.scripts[3]));
    return ESP_OK;
}

#ifdef VISION_USB
typedef struct { frame_t eyes[EYES]; uint32_t epoch, pair; } batch_t;
static QueueHandle_t outbound;
static atomic_uint usb_drops, usb_sent;
static uint32_t device_id;
#ifdef OH3_TIMING_TRACE
typedef struct {
    uint32_t epoch, pair;
    int64_t edge, left, right;
} timing_row_t;
static QueueHandle_t timing_rows;
static atomic_uint timing_drops;

// Keep the USB writer independent of UART throughput. Never retain frame buffers.
static void timing_logger(void *arg)
{
    timing_row_t row;
    while (xQueueReceive(timing_rows, &row, portMAX_DELAY)) {
        ESP_LOGI(TAG, "OH3TIME,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
                 ",%" PRId64 ",%" PRId64 ",%" PRId64 ",%u,END",
                 device_id, mode.timing.revision, row.epoch, row.pair, row.edge,
                 row.left, row.right, atomic_load(&timing_drops));
    }
    vTaskDelete(NULL);
}
#endif
static void release_frame(frame_t f)
{
    atomic_store(&f.ch->busy[f.index], false);
}

static void usb_writer(void *arg)
{
    batch_t batch;
    uint32_t seq = 0;
    while (xQueueReceive(outbound, &batch, portMAX_DELAY)) {
        bool ok = true;
        if (mode.standby_checks[LEFT].n && bulk_session() == batch.epoch) {
            trigger_t snapshot[HISTORY];
            portENTER_CRITICAL(&edge_lock);
            memcpy(snapshot, edges, sizeof(snapshot));
            portEXIT_CRITICAL(&edge_lock);
            uint8_t header[56], payload[TIMING_BYTES];
            timing_packet(header,payload,device_id,batch.epoch,++seq,batch.pair,
                          batch.eyes[LEFT].eof_us,batch.eyes[RIGHT].eof_us,
                          snapshot,HISTORY,mode.digest);
            ok = bulk_send(batch.epoch,header,payload,sizeof(payload));
        }
        for (int eye = 0; eye < EYES; ++eye) {
            const frame_t f = batch.eyes[eye];
            if (ok && bulk_session() == batch.epoch) {
                uint8_t header[56];
                image_header(header, eye, mode.w == 1280, device_id, batch.epoch,
                             ++seq, timing_verified, f.eof_us, f.stamp, f.ch->data[f.index], f.size);
                ok = bulk_send(batch.epoch, header, f.ch->data[f.index], f.size);
            } else {
                ok = false;
            }
            release_frame(f);
        }
        if (ok) atomic_fetch_add(&usb_sent, 1);
        else atomic_fetch_add(&usb_drops, 1);
#ifdef OH3_TIMING_TRACE
        if (ok && mode.timing.revision) {
            timing_row_t row = {batch.epoch, batch.pair,
                batch.eyes[LEFT].stamp.us - mode.timing.eye[LEFT].midpoint_offset_us,
                batch.eyes[LEFT].eof_us, batch.eyes[RIGHT].eof_us};
            if (!xQueueSend(timing_rows, &row, 0)) atomic_fetch_add(&timing_drops, 1);
        }
#endif
    }
    vTaskDelete(NULL);
}

// With no calibrated profile, send diagnostic EOF timestamps only.
static void collect(frame_t f)
{
    static batch_t next;
    uint32_t epoch = bulk_session();
    if (epoch != next.epoch) {
        for (int i = 0; i < EYES; ++i) {
            if (next.eyes[i].ch) release_frame(next.eyes[i]);
        }
        next = (batch_t){.epoch = epoch};
    }
    if (!epoch || epoch != f.ch->session[f.index]) {
        release_frame(f);
        return;
    }
    int eye = f.ch - channel;
    f.stamp = (exposure_t){.us=f.eof_us};
    if (mode.timing.revision) {
        trigger_t snapshot[HISTORY];
        portENTER_CRITICAL(&edge_lock);
        memcpy(snapshot, edges, sizeof(snapshot));
        portEXIT_CRITICAL(&edge_lock);
        if (!resolve_window(&mode.timing,device_id,epoch,eye,f.eof_us,snapshot,HISTORY,&f.stamp)
            || f.stamp.id <= next.pair) {
            release_frame(f);
            atomic_fetch_add(&usb_drops, 1);
            return;
        }
    }
    if (next.eyes[eye].ch) {
        release_frame(next.eyes[eye]);
        atomic_fetch_add(&usb_drops, 1);
    }
    next.eyes[eye] = f;
    if (!next.eyes[1-eye].ch) return;
    int64_t skew = next.eyes[LEFT].eof_us - next.eyes[RIGHT].eof_us;
    if (mode.timing.revision)
        skew = (int64_t)next.eyes[LEFT].stamp.id - next.eyes[RIGHT].stamp.id;
    if (mode.timing.revision ? skew != 0 : llabs(skew) > 500000 / mode.hz) {
        int older = skew < 0 ? LEFT : RIGHT;
        release_frame(next.eyes[older]);
        next.eyes[older].ch = NULL;
        atomic_fetch_add(&usb_drops, 1);
        return;
    }
    next.pair = f.stamp.id;
    batch_t stale;
    if (xQueueReceive(outbound, &stale, 0)) {
        for (int i = 0; i < EYES; ++i) release_frame(stale.eyes[i]);
        atomic_fetch_add(&usb_drops, 1);
    }
    if (!xQueueSend(outbound, &next, 0)) {
        for (int i = 0; i < EYES; ++i) release_frame(next.eyes[i]);
        atomic_fetch_add(&usb_drops, 1);
    }
    next.eyes[LEFT].ch = next.eyes[RIGHT].ch = NULL;
}
#endif

static esp_err_t monitor(void)
{
    uint8_t mac[6];
    TRY(esp_efuse_mac_get_default(mac));
    const uint32_t device = vision_crc(mac, sizeof(mac));
#ifdef VISION_USB
    device_id = device;
#ifdef OH3_TIMING_TRACE
    timing_rows = xQueueCreate(32, sizeof(timing_row_t));
    if (!timing_rows || xTaskCreate(timing_logger, "oh3-time", 4096, NULL, 2, NULL) != pdPASS)
        return ESP_ERR_NO_MEM;
#endif
    outbound = xQueueCreate(1, sizeof(batch_t));
    if (!outbound || xTaskCreate(usb_writer, "avis", 4096, NULL, 3, NULL) != pdPASS)
        return ESP_ERR_NO_MEM;
    vTaskPrioritySet(NULL, 4);
#endif
    const uint32_t epoch = esp_random();
    uint32_t seq[EYES] = {0}, crc[EYES] = {0};
    const int64_t armed = esp_timer_get_time();
    int64_t start = armed, last[EYES] = {0, 0};
    ESP_LOGI(TAG, "device=%08" PRIx32 " epoch=%08" PRIx32 " target=%u fps", device, epoch, mode.hz);
    while (true) {
        frame_t f;
        if (xQueueReceive(ready, &f, pdMS_TO_TICKS(200)) == pdTRUE) {
            int eye = f.ch - channel;
            if (f.size != f.ch->bytes || f.eof_us <= last[eye]) return ESP_ERR_INVALID_RESPONSE;
            last[eye] = f.eof_us;
#ifdef VISION_USB
            seq[eye]++;
            crc[eye] = vision_crc(f.ch->data[f.index], 128);
            collect(f);
#else
            uint8_t header[56];
            // No pair ID or exposure-valid flag until the trigger is independently observed.
            vision_header(header, eye + 1, 1 | (mode.w == 1280 ? 4 : 0), device, epoch,
                          ++seq[eye], 0, f.eof_us, 0, 0, f.ch->data[f.index], f.size);
            memcpy(&crc[eye], header + 44, sizeof(crc[eye]));
            atomic_store(&f.ch->busy[f.index], false);
#endif
        }
        const int64_t now = esp_timer_get_time();
        if (now - start >= 1000000) {
            ESP_LOGI(TAG, "elapsed_us=%lld", (long long)(now-start));
            for (int i = 0; i < EYES; ++i) {
                ESP_LOGI(TAG, "eye=%d total=%" PRIu32 " eof_us=%lld crc=%08" PRIx32
                         " drops=%u errors=%u", i, seq[i], (long long)last[i], crc[i],
                         atomic_load(&channel[i].drops), atomic_load(&channel[i].errors));
            }
#ifdef VISION_USB
            ESP_LOGI(TAG, "USB epoch=%08" PRIx32 " queued=%u dropped=%u UART CRC covers 128 bytes",
                     bulk_session(), atomic_load(&usb_sent), atomic_load(&usb_drops));
#endif
            start = now;
        }
        for (int i = 0; i < EYES; ++i) {
            if (now - (last[i] ? last[i] : armed) > 1000000) return ESP_ERR_TIMEOUT;
            if (atomic_load(&channel[i].errors)) return ESP_ERR_INVALID_RESPONSE;
        }
    }
}

static esp_err_t run(void)
{
    const gpio_config_t out = {
        .pin_bit_mask = (1ULL << PWR) | (1ULL << RST_L) | (1ULL << RST_R),
        .mode = GPIO_MODE_OUTPUT
    };
    TRY(gpio_config(&out));
    if (!mode.digest) {
        ESP_LOGE(TAG, "Missing camera profile. U6 and U7 disabled, V1V8 and XCLK remain live");
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "profile=%s PSRAM=%u", mode.digest, (unsigned)esp_psram_get_size());
#ifdef VISION_USB
    uint8_t mac[6];
    TRY(esp_efuse_mac_get_default(mac));
    const uint32_t id = vision_crc(mac,sizeof(mac));
    if (mode.timing.revision && mode.timing.device != id) return ESP_ERR_INVALID_ARG;
    TRY(bulk_install(BENCH_VID, BENCH_PID, id));
#endif
    TRY(probe());
    // Check the follower before enabling the source, then check both after configuration.
    if (mode.standby_checks[RIGHT].n) {
        TRY(program(RIGHT, mode.scripts[1]));
        TRY(verify_standby(RIGHT));
        TRY(program(LEFT, mode.scripts[0]));
        TRY(verify_standby(RIGHT));
        TRY(verify_standby(LEFT));
    } else {
        TRY(program(LEFT, mode.scripts[0]));
        TRY(program(RIGHT, mode.scripts[1]));
    }
    TRY(begin_capture());
    return monitor();
}

void app_main(void)
{
    gpio_set_level(PWR, 0);
    gpio_set_level(RST_L, 0);
    gpio_set_level(RST_R, 0);
    esp_err_t result = run();
    gpio_set_level(RST_L, 0);
    gpio_set_level(RST_R, 0);
    gpio_set_level(PWR, 0);
    ESP_LOGE(TAG, "Capture halted: %s. Bench reset required", esp_err_to_name(result));
}
