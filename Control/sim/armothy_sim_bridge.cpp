/*
 * Native C++ Shared-Library Wrapper for ArmothyCore
 *
 * Compiles the EXACT armothy_core.hpp firmware used on the ESP32 into a native
 * shared library (libarmothy_fw.dylib / libarmothy_fw.so) so the physics plant
 * (MuJoCo or built-in 2-DOF rigid-body dynamics) can step the real firmware
 * logic and expose a genuine POSIX PTY serial device to Pi 5 / ROS 2 code.
 */

#include <cstdint>
#include <cstring>
#include <deque>
#include <string>

#include "../esp32/include/armothy_core.hpp"

using namespace armothy;

struct SimHal {
    bool en_grav = false;
    bool en_other = false;
    bool home_switches[NUM_AXES] = {false, false, false, false, false, false};
    int32_t step_deltas[NUM_AXES] = {0, 0, 0, 0, 0, 0};
    uint8_t gripper_coil_mask = 0;
    std::deque<std::string> tx_queue;

    void write_enables(bool gravity_en, bool other_en) {
        en_grav = gravity_en;
        en_other = other_en;
    }

    void pulse_step(uint8_t axis, bool forward) {
        if (axis < NUM_AXES) {
            step_deltas[axis] += forward ? 1 : -1;
        }
    }

    bool read_home_switch(uint8_t axis) {
        return axis < NUM_AXES ? home_switches[axis] : false;
    }

    void write_gripper_coils(uint8_t mask) {
        gripper_coil_mask = mask;
    }

    void write_serial(const char *line) {
        tx_queue.emplace_back(line);
    }

    void lock_irq() {}
    void unlock_irq() {}
};

struct ArmothySimContext {
    SimHal hal;
    ArmothyCore<SimHal> core;

    ArmothySimContext() : hal(), core(hal) {}
};

extern "C" {

ArmothySimContext *armothy_create(uint32_t now_ms, uint8_t j1_ab, uint8_t j2_ab) {
    auto *ctx = new ArmothySimContext();
    ctx->core.init(now_ms, j1_ab, j2_ab);
    return ctx;
}

void armothy_destroy(ArmothySimContext *ctx) {
    delete ctx;
}

void armothy_rx_line(ArmothySimContext *ctx, const char *line, uint32_t now_ms, uint32_t now_us) {
    if (!ctx || !line) return;
    ctx->core.handle_command(line, now_ms, now_us);
}

int32_t armothy_pop_tx_line(ArmothySimContext *ctx, char *out_buf, int32_t buf_len) {
    if (!ctx || !out_buf || buf_len <= 0 || ctx->hal.tx_queue.empty()) return 0;
    const std::string &front = ctx->hal.tx_queue.front();
    int32_t n = static_cast<int32_t>(std::min<size_t>(front.size(), static_cast<size_t>(buf_len - 1)));
    std::memcpy(out_buf, front.data(), static_cast<size_t>(n));
    out_buf[n] = '\0';
    ctx->hal.tx_queue.pop_front();
    return n;
}

void armothy_set_encoder_pins(ArmothySimContext *ctx, uint8_t axis, uint8_t a, uint8_t b, uint32_t now_us) {
    if (!ctx) return;
    ctx->core.on_encoder_pins(axis, a, b, now_us);
}

void armothy_set_home_switch(ArmothySimContext *ctx, uint8_t axis, uint8_t asserted) {
    if (!ctx || axis >= NUM_AXES) return;
    ctx->hal.home_switches[axis] = (asserted != 0);
}

void armothy_tick(ArmothySimContext *ctx, uint32_t now_ms, uint32_t now_us) {
    if (!ctx) return;
    ctx->core.tick(now_ms, now_us);
}

void armothy_consume_step_deltas(ArmothySimContext *ctx, int32_t out_deltas[6]) {
    if (!ctx || !out_deltas) return;
    for (uint8_t i = 0; i < NUM_AXES; ++i) {
        out_deltas[i] = ctx->hal.step_deltas[i];
        ctx->hal.step_deltas[i] = 0;
    }
}

void armothy_get_state(
    ArmothySimContext *ctx,
    int32_t out_steps[6],
    uint8_t *en_grav,
    uint8_t *en_other,
    uint8_t *fault_hold
) {
    if (!ctx) return;
    if (out_steps) {
        for (uint8_t i = 0; i < NUM_AXES; ++i) {
            out_steps[i] = ctx->core.current_steps(i);
        }
    }
    if (en_grav) *en_grav = ctx->core.gravity_enabled() ? 1 : 0;
    if (en_other) *en_other = ctx->core.other_enabled() ? 1 : 0;
    if (fault_hold) *fault_hold = ctx->core.fault_hold_active() ? 1 : 0;
}

void armothy_get_gripper_state(ArmothySimContext *ctx, int32_t *out_steps, uint8_t *out_coil_mask) {
    if (!ctx) return;
    if (out_steps) *out_steps = ctx->core.gripper_steps();
    if (out_coil_mask) *out_coil_mask = ctx->hal.gripper_coil_mask;
}

}  // extern "C"
