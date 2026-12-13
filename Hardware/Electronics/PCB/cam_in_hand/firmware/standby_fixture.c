// Offline SCCB fault injection. Never flash this fixture.
#include <assert.h>
#include "profile.h"
#include "mode.h"
typedef int esp_err_t;
enum { ESP_OK, ESP_ERR_INVALID_RESPONSE, BUS_ERROR };
#define ESP_LOGE(...) ((void)0)
#define TRY(x) do { int ret = (x); if (ret) return ret; } while (0)
static int sensor[2] = {0, 1};
static int failure, test_eye;
static size_t fault_at, reads;
static int i2c_master_transmit_receive(int eye, const uint8_t *reg, size_t n,
                                       uint8_t *out, size_t length, int timeout)
{
    static const uint16_t addresses[] = {0x100,0x3006,0x3027,0x3823,0x3808,0x3809,0x380a,0x380b};
    const uint8_t values[] = {0, eye ? 0 : 2, 0, eye ? 32 : 0,
                              mode.w >> 8, mode.w & 255, mode.h >> 8, mode.h & 255};
    static const uint8_t flips[] = {1,2,2,32,1,1,1,1};
    assert(eye == test_eye && n == 2 && length == 1 && timeout == 100);
    size_t k = reads++;
    assert(k < 8 && addresses[k] == ((reg[0] << 8) | reg[1]));
    *out = values[k];
    if (k == fault_at) {
        if (failure == BUS_ERROR) return BUS_ERROR;
        if (failure == ESP_ERR_INVALID_RESPONSE) *out ^= flips[k];
    }
    return ESP_OK;
}
#include "standby.h"
int main(void)
{
    for (test_eye = 0; test_eye < 2; ++test_eye) {
        for (failure = 0; failure <= BUS_ERROR; ++failure) {
            for (fault_at = 0; fault_at < 8; ++fault_at) {
                reads = 0;
                assert(verify_standby(test_eye) == failure);
                assert(reads == (failure ? fault_at+1 : 8));
            }
        }
    }
    return 0;
}
