#pragma once
/*
 * Armothy Real-Time Motion & Sensing Core (Hardware-Independent C++17)
 * Firmware v4: Full 6-DOF UR Coaxial + Coordinated MOVE_ALL + 24BYJ-48 Gripper Engine
 *
 * Compiled verbatim into BOTH:
 *   1. The ESP32 PlatformIO firmware (Control/esp32/src/main.cpp)
 *   2. The native macOS/Linux physics simulator library (Control/sim/armothy_sim_bridge.cpp)
 *
 * Safety Invariants:
 *   - Gravity-loaded pitch axes (J2, J3, J4) share PIN_EN_GRAVITY (GPIO 4) and
 *     enter FAULT_HOLD on any fault (keeping EN_GRAVITY asserted LOW so the arm
 *     never drops under gravity). Only explicit ESTOP_DROP de-energizes EN_GRAVITY.
 *   - Axes with home switches (J1, J2) reject MOVE/MOVE_SYNC/MOVE_ALL until homed.
 *   - CLEAR_FAULT clears homed state on homed axes, requiring explicit re-home.
 *   - 24BYJ-48 5V unipolar gripper uses 8-step half-stepping (4096 half-steps/rev,
 *     43.46 half-steps/mm jaw opening on 12T M1.25 pinion) with 100 ms auto-coil-off
 *     thermal protection so coils never overheat at rest.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace armothy {

struct AxisConfig {
    uint8_t step_pin;
    uint8_t dir_pin;
    bool gravity_loaded;
    bool has_encoder;
    uint8_t home_pin;
    bool has_home_switch;
    float steps_per_enc_count;
};

static constexpr uint8_t NUM_AXES = 6;
// UR Coaxial 6-DOF (1/16 ustep = 3200 usteps/motor-rev, 96-slot optical = 384 x4 counts/rev):
//   J1:  6:1  -> 19,200 usteps/rev =  50.000000 usteps/count
//   J2: 16:1  -> 51,200 usteps/rev = 133.333333 usteps/count (gravity-loaded)
//   J3: 12:1  -> 38,400 usteps/rev = 100.000000 usteps/count (gravity-loaded)
//   J4:  4:1  -> 12,800 usteps/rev =  33.333333 usteps/count (gravity-loaded)
//   J5:  4:1  -> 12,800 usteps/rev =  33.333333 usteps/count
//   J6:  1:1  ->  3,200 usteps/rev =   8.333333 usteps/count
static constexpr AxisConfig AXES[NUM_AXES] = {
    {13, 14, false, true,  21, true,  50.0f},        // J1 (6:1)
    {27, 26, true,  true,  22, true,  133.333333f},  // J2 (16:1, gravity-loaded)
    {25, 33, true,  false, 0,  false, 100.0f},       // J3 (12:1, gravity-loaded; enc via expander when wired)
    {32, 19, true,  false, 0,  false, 33.333333f},   // J4 (4:1, gravity-loaded)
    {18,  5, false, false, 0,  false, 33.333333f},   // J5 (4:1)
    {17, 16, false, false, 0,  false, 8.333333f},    // J6 (1:1 direct GT2)
};

static constexpr uint8_t PIN_EN_GRAVITY = 4;   // Active LOW: J2/J3/J4 (gravity-loaded pitch axes)
static constexpr uint8_t PIN_EN_OTHER   = 23;  // Active LOW: J1/J5/J6 (non-gravity axes)

static constexpr uint8_t PIN_J1_ENC_A = 34;
static constexpr uint8_t PIN_J1_ENC_B = 35;
static constexpr uint8_t PIN_J2_ENC_A = 36;
static constexpr uint8_t PIN_J2_ENC_B = 39;

static constexpr uint32_t HOST_WATCHDOG_MS    = 1000;
static constexpr uint32_t TELEMETRY_PERIOD_MS = 50;    // 20 Hz
static constexpr uint32_t HOME_DEBOUNCE_MS    = 10;
static constexpr float    MAX_STEP_RATE_HZ    = 10000.0f;
static constexpr float    MIN_STEP_RATE_HZ    = 20.0f;

// 24BYJ-48 5V unipolar gripper constants (ULN2003 8-step half-step sequence)
static constexpr float    GRIP_HALF_STEPS_PER_MM = 43.46012f;  // 4096 / (2 * pi * 15.0 mm)
static constexpr float    GRIP_MAX_OPENING_MM    = 40.0f;
static constexpr int32_t  GRIP_MAX_STEPS         = 1738;       // round(40.0 * 43.46012)
static constexpr uint32_t GRIP_STEP_INTERVAL_US  = 2000;       // 500 Hz half-step rate
static constexpr uint32_t GRIP_COIL_IDLE_OFF_MS  = 100;        // auto de-energize coils when idle
static constexpr uint8_t  GRIP_HALF_STEP_LUT[8]  = {
    0x01, 0x03, 0x02, 0x06, 0x04, 0x0C, 0x08, 0x09
};

static constexpr int8_t QUAD_LUT[16] = {
     0, +1, -1,  2,
    -1,  0,  2, +1,
    +1,  2,  0, -1,
     2, -1, +1,  0
};

struct EncoderState {
    volatile int32_t count;
    volatile uint8_t last_ab;
    volatile bool fault;
    volatile uint32_t last_edge_us;
};

enum AxisMode : uint8_t {
    MODE_IDLE = 0,
    MODE_MOVE = 1,
    MODE_HOME_APPROACH = 2,
    MODE_HOME_BACKOFF = 3,
};

struct AxisRuntime {
    AxisMode mode;
    bool homed;
    int32_t current_steps;
    int32_t target_steps;
    int32_t min_steps;
    int32_t max_steps;
    int32_t max_following_err_steps;

    float speed_hz;
    float max_speed_hz;
    float accel_hz_s;
    uint32_t last_step_us;
    uint32_t last_ramp_us;

    int8_t home_dir;
    float home_approach_hz;
    float home_backoff_hz;
    int32_t home_steps_taken;
    int32_t max_home_approach_steps;
    int32_t max_home_backoff_steps;
    bool switch_stable;
    bool switch_candidate;
    uint32_t switch_since_ms;
};

struct GripperRuntime {
    int32_t current_steps;   // 0 = closed (0 mm), GRIP_MAX_STEPS = open (40 mm)
    int32_t target_steps;
    uint8_t phase_idx;       // 0..7 in GRIP_HALF_STEP_LUT
    bool coils_energized;
    uint32_t last_step_us;
    uint32_t last_active_ms;
};

template <typename Hal>
class ArmothyCore {
public:
    explicit ArmothyCore(Hal &hal) : hal_(hal) {}

    void init(uint32_t now_ms, uint8_t j1_ab, uint8_t j2_ab) {
        hal_.lock_irq();
        gravity_enabled_ = false;
        other_enabled_ = false;
        fault_hold_active_ = false;
        fault_reason_[0] = '\0';
        last_host_cmd_ms_ = now_ms;
        last_telem_ms_ = now_ms;

        // Default soft limits: J1 +/-180 (+/-9600), J2 +/-90 (+/-12800), J3 +/-135 (+/-14400),
        // J4 +/-110 (+/-3911), J5 +/-180 (+/-6400), J6 +/-180 (+/-1600)
        const int32_t default_limits[NUM_AXES]        = {9600,  12800, 14400, 3911,  6400,  1600};
        const int32_t default_ferr[NUM_AXES]          = {160,   427,   320,   0,     0,     0};
        const int32_t default_home_approach[NUM_AXES] = {21120, 28160, 31680, 8600,  14080, 3520};
        const int32_t default_home_backoff[NUM_AXES]  = {800,   2133,  1600,  600,   600,   200};

        for (uint8_t i = 0; i < NUM_AXES; ++i) {
            rt_[i] = AxisRuntime{};
            rt_[i].min_steps = -default_limits[i];
            rt_[i].max_steps =  default_limits[i];
            rt_[i].max_following_err_steps = default_ferr[i];
            rt_[i].max_home_approach_steps = default_home_approach[i];
            rt_[i].max_home_backoff_steps  = default_home_backoff[i];
            rt_[i].max_speed_hz = 1000.0f;
            rt_[i].accel_hz_s   = 2000.0f;
        }

        grip_ = GripperRuntime{};
        grip_.current_steps = GRIP_MAX_STEPS;  // boot assumed open (40 mm) until GRIP_ZERO
        grip_.target_steps  = GRIP_MAX_STEPS;
        grip_.last_active_ms = now_ms;

        encoders_[0] = {0, static_cast<uint8_t>(j1_ab & 0x3), false, 0};
        encoders_[1] = {0, static_cast<uint8_t>(j2_ab & 0x3), false, 0};
        hal_.write_enables(gravity_enabled_, other_enabled_);
        hal_.write_gripper_coils(0x00);
        hal_.unlock_irq();
        hal_.write_serial("{\"type\":\"boot\",\"fw\":\"armothy-esp32-v4\",\"axes\":6,\"gripper\":\"24byj48\"}");
    }

    void on_encoder_pins(uint8_t idx, uint8_t a, uint8_t b, uint32_t now_us) {
        if (idx >= 2) return;
        hal_.lock_irq();
        EncoderState &enc = encoders_[idx];
        uint8_t ab = static_cast<uint8_t>(((a ? 1 : 0) << 1) | (b ? 1 : 0));
        int8_t delta = QUAD_LUT[(enc.last_ab << 2) | ab];
        if (delta == 2) {
            enc.fault = true;
        } else if (delta != 0) {
            enc.count += delta;
            enc.last_edge_us = now_us;
        }
        enc.last_ab = ab;
        hal_.unlock_irq();
    }

    void trigger_fault(const char *reason, bool drop_torque) {
        hal_.lock_irq();
        trigger_fault_locked(reason, drop_torque);
        hal_.unlock_irq();
    }

    void handle_command(const char *line, uint32_t now_ms, uint32_t now_us) {
        hal_.lock_irq();
        last_host_cmd_ms_ = now_ms;
        hal_.unlock_irq();

        if (std::strcmp(line, "PING") == 0) {
            hal_.write_serial("{\"type\":\"pong\"}");
            return;
        }
        if (std::strcmp(line, "ESTOP_DROP") == 0) {
            trigger_fault("host_estop_drop", true);
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"ESTOP_DROP\"}");
            return;
        }
        if (std::strcmp(line, "ESTOP") == 0) {
            trigger_fault("host_estop_hold", false);
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"ESTOP\"}");
            return;
        }
        if (std::strcmp(line, "CLEAR_FAULT") == 0) {
            hal_.lock_irq();
            encoders_[0].fault = false;
            encoders_[1].fault = false;
            fault_hold_active_ = false;
            fault_reason_[0] = '\0';
            for (uint8_t i = 0; i < NUM_AXES; ++i) {
                if (AXES[i].has_home_switch) {
                    rt_[i].homed = false;
                }
                rt_[i].mode = MODE_IDLE;
                rt_[i].speed_hz = 0.0f;
            }
            hal_.unlock_irq();
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"CLEAR_FAULT\"}");
            return;
        }
        if (std::strncmp(line, "ENABLE ", 7) == 0) {
            int g = 0, o = 0;
            if (std::sscanf(line + 7, "%d %d", &g, &o) != 2) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            gravity_enabled_ = (g != 0);
            other_enabled_ = (o != 0);
            hal_.write_enables(gravity_enabled_, other_enabled_);
            hal_.unlock_irq();
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"ENABLE\"}");
            return;
        }
        if (std::strncmp(line, "LIMIT ", 6) == 0) {
            int ax = -1; long lo = 0, hi = 0;
            if (std::sscanf(line + 6, "%d %ld %ld", &ax, &lo, &hi) != 3 ||
                ax < 0 || ax >= NUM_AXES || lo >= hi) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            rt_[ax].min_steps = static_cast<int32_t>(lo);
            rt_[ax].max_steps = static_cast<int32_t>(hi);
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"LIMIT\",\"axis\":%d}", ax);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "FERR ", 5) == 0) {
            int ax = -1; long max_err = 0;
            if (std::sscanf(line + 5, "%d %ld", &ax, &max_err) != 2 ||
                ax < 0 || ax >= NUM_AXES || max_err < 0) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            rt_[ax].max_following_err_steps = static_cast<int32_t>(max_err);
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"FERR\",\"axis\":%d}", ax);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "HOME_LIMIT ", 11) == 0) {
            int ax = -1; long max_app = 0, max_back = 0;
            if (std::sscanf(line + 11, "%d %ld %ld", &ax, &max_app, &max_back) != 3 ||
                ax < 0 || ax >= NUM_AXES || max_app <= 0 || max_back <= 0) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            rt_[ax].max_home_approach_steps = static_cast<int32_t>(max_app);
            rt_[ax].max_home_backoff_steps  = static_cast<int32_t>(max_back);
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"HOME_LIMIT\",\"axis\":%d}", ax);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "HOME ", 5) == 0) {
            int ax = -1, dir = -1; float app_hz = 200.0f, back_hz = 80.0f;
            if (std::sscanf(line + 5, "%d %d %f %f", &ax, &dir, &app_hz, &back_hz) != 4 ||
                ax < 0 || ax >= NUM_AXES || !std::isfinite(app_hz) || !std::isfinite(back_hz)) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            if (!AXES[ax].has_home_switch) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"axis_has_no_home_switch\"}");
                return;
            }
            hal_.lock_irq();
            if (fault_hold_active_) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"fault_hold_active\"}");
                return;
            }
            rt_[ax].homed = false;
            rt_[ax].home_dir = (dir >= 0) ? 1 : -1;
            rt_[ax].home_approach_hz = std::min(MAX_STEP_RATE_HZ, std::max(MIN_STEP_RATE_HZ, app_hz));
            rt_[ax].home_backoff_hz  = std::min(MAX_STEP_RATE_HZ, std::max(MIN_STEP_RATE_HZ, back_hz));
            rt_[ax].home_steps_taken = 0;
            rt_[ax].switch_stable = false;
            rt_[ax].switch_candidate = false;
            rt_[ax].switch_since_ms = now_ms;
            rt_[ax].last_step_us = now_us;
            rt_[ax].mode = MODE_HOME_APPROACH;
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"HOME\",\"axis\":%d}", ax);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "ZERO ", 5) == 0) {
            int ax = -1;
            if (std::sscanf(line + 5, "%d", &ax) != 1 || ax < 0 || ax >= NUM_AXES) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            rt_[ax].current_steps = 0;
            rt_[ax].target_steps = 0;
            rt_[ax].speed_hz = 0.0f;
            rt_[ax].mode = MODE_IDLE;
            rt_[ax].homed = true;
            if (ax < 2) {
                encoders_[ax].count = 0;
                encoders_[ax].fault = false;
            }
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"ZERO\",\"axis\":%d}", ax);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "MOVE ", 5) == 0) {
            int ax = -1; long target = 0; float vmax = 1000.0f, accel = 2000.0f;
            if (std::sscanf(line + 5, "%d %ld %f %f", &ax, &target, &vmax, &accel) != 4 ||
                ax < 0 || ax >= NUM_AXES || !std::isfinite(vmax) || !std::isfinite(accel)) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            if (fault_hold_active_) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"fault_hold_active\"}");
                return;
            }
            if (AXES[ax].has_home_switch && !rt_[ax].homed) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"axis_not_homed\"}");
                return;
            }
            if (target < rt_[ax].min_steps || target > rt_[ax].max_steps) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"soft_limit_exceeded\"}");
                return;
            }
            rt_[ax].target_steps = static_cast<int32_t>(target);
            rt_[ax].max_speed_hz = std::min(MAX_STEP_RATE_HZ, std::max(MIN_STEP_RATE_HZ, vmax));
            rt_[ax].accel_hz_s   = std::max(50.0f, accel);
            rt_[ax].last_ramp_us = now_us;
            rt_[ax].mode = (rt_[ax].target_steps != rt_[ax].current_steps) ? MODE_MOVE : MODE_IDLE;
            hal_.unlock_irq();
            char buf[96];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"MOVE\",\"axis\":%d,\"target\":%ld}", ax, target);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "MOVE_SYNC ", 10) == 0) {
            long t0 = 0, t1 = 0; float v0 = 0, a0 = 0, v1 = 0, a1 = 0;
            if (std::sscanf(line + 10, "%ld %f %f %ld %f %f", &t0, &v0, &a0, &t1, &v1, &a1) != 6 ||
                !std::isfinite(v0) || !std::isfinite(a0) || !std::isfinite(v1) || !std::isfinite(a1)) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            if (fault_hold_active_) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"fault_hold_active\"}");
                return;
            }
            if ((AXES[0].has_home_switch && !rt_[0].homed) ||
                (AXES[1].has_home_switch && !rt_[1].homed)) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"axis_not_homed\"}");
                return;
            }
            if (t0 < rt_[0].min_steps || t0 > rt_[0].max_steps ||
                t1 < rt_[1].min_steps || t1 > rt_[1].max_steps) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"soft_limit_exceeded\"}");
                return;
            }
            long ts[2] = {t0, t1};
            float vs[2] = {v0, v1};
            float as[2] = {a0, a1};
            for (uint8_t i = 0; i < 2; ++i) {
                rt_[i].target_steps = static_cast<int32_t>(ts[i]);
                rt_[i].max_speed_hz = std::min(MAX_STEP_RATE_HZ, std::max(MIN_STEP_RATE_HZ, vs[i]));
                rt_[i].accel_hz_s   = std::max(50.0f, as[i]);
                rt_[i].last_ramp_us = now_us;
                rt_[i].mode = (rt_[i].target_steps != rt_[i].current_steps) ? MODE_MOVE : MODE_IDLE;
            }
            hal_.unlock_irq();
            char buf[96];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"MOVE_SYNC\",\"t0\":%ld,\"t1\":%ld}", t0, t1);
            hal_.write_serial(buf);
            return;
        }
        // Coordinated 6-DOF synchronized move: MOVE_ALL t0 t1 t2 t3 t4 t5 duration_ms
        if (std::strncmp(line, "MOVE_ALL ", 9) == 0) {
            long ts[NUM_AXES] = {0};
            float dur_ms = 0.0f;
            if (std::sscanf(line + 9, "%ld %ld %ld %ld %ld %ld %f",
                            &ts[0], &ts[1], &ts[2], &ts[3], &ts[4], &ts[5], &dur_ms) != 7 ||
                !std::isfinite(dur_ms) || dur_ms < 50.0f) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            if (fault_hold_active_) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"fault_hold_active\"}");
                return;
            }
            for (uint8_t i = 0; i < NUM_AXES; ++i) {
                if (AXES[i].has_home_switch && !rt_[i].homed) {
                    hal_.unlock_irq();
                    hal_.write_serial("{\"type\":\"err\",\"msg\":\"axis_not_homed\"}");
                    return;
                }
                if (ts[i] < rt_[i].min_steps || ts[i] > rt_[i].max_steps) {
                    hal_.unlock_irq();
                    hal_.write_serial("{\"type\":\"err\",\"msg\":\"soft_limit_exceeded\"}");
                    return;
                }
            }
            const float dur_s = dur_ms * 1e-3f;
            for (uint8_t i = 0; i < NUM_AXES; ++i) {
                int32_t dist = std::abs(static_cast<int32_t>(ts[i]) - rt_[i].current_steps);
                rt_[i].target_steps = static_cast<int32_t>(ts[i]);
                rt_[i].last_ramp_us = now_us;
                if (dist == 0) {
                    rt_[i].mode = MODE_IDLE;
                    rt_[i].speed_hz = 0.0f;
                } else {
                    // 20% accel, 60% cruise, 20% decel trapezoidal profile -> v_cruise = dist / (0.8 * T)
                    float v_req = static_cast<float>(dist) / (0.8f * dur_s);
                    float a_req = v_req / (0.2f * dur_s);
                    rt_[i].max_speed_hz = std::min(MAX_STEP_RATE_HZ, std::max(MIN_STEP_RATE_HZ, v_req));
                    rt_[i].accel_hz_s   = std::max(50.0f, a_req);
                    rt_[i].mode = MODE_MOVE;
                }
            }
            hal_.unlock_irq();
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"MOVE_ALL\"}");
            return;
        }
        // 24BYJ-48 Parallel Jaw Gripper commands: GRIP <opening_mm> | GRIP_ZERO
        if (std::strcmp(line, "GRIP_ZERO") == 0) {
            hal_.lock_irq();
            grip_.current_steps = 0;
            grip_.target_steps = 0;
            grip_.coils_energized = false;
            hal_.write_gripper_coils(0x00);
            hal_.unlock_irq();
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"GRIP_ZERO\"}");
            return;
        }
        if (std::strncmp(line, "GRIP ", 5) == 0) {
            float mm = 0.0f;
            if (std::sscanf(line + 5, "%f", &mm) != 1 || !std::isfinite(mm) ||
                mm < 0.0f || mm > GRIP_MAX_OPENING_MM) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            if (fault_hold_active_) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"fault_hold_active\"}");
                return;
            }
            int32_t target = static_cast<int32_t>(std::lround(mm * GRIP_HALF_STEPS_PER_MM));
            grip_.target_steps = std::max<int32_t>(0, std::min<int32_t>(GRIP_MAX_STEPS, target));
            grip_.last_step_us = now_us;
            grip_.last_active_ms = now_ms;
            hal_.unlock_irq();
            char buf[80];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"GRIP\",\"mm\":%.2f,\"steps\":%ld}",
                          mm, static_cast<long>(grip_.target_steps));
            hal_.write_serial(buf);
            return;
        }
        hal_.write_serial("{\"type\":\"err\",\"msg\":\"unknown_command\"}");
    }

    void step_tick(uint32_t now_us, uint32_t now_ms) {
        hal_.lock_irq();
        check_local_safety_locked();
        if (!fault_hold_active_) {
            for (uint8_t i = 0; i < NUM_AXES; ++i) {
                step_axis_with_ramp_locked(i, now_us, now_ms);
            }
            step_gripper_locked(now_us, now_ms);
        }
        hal_.unlock_irq();
    }

    void service_host(uint32_t now_ms, uint32_t /*now_us*/) {
        bool emit = false;
        hal_.lock_irq();
        if (!fault_hold_active_ && (gravity_enabled_ || other_enabled_) &&
            (now_ms - last_host_cmd_ms_ > HOST_WATCHDOG_MS)) {
            trigger_fault_locked("host_watchdog_timeout", false);
        }
        if (now_ms - last_telem_ms_ >= TELEMETRY_PERIOD_MS) {
            last_telem_ms_ = now_ms;
            emit = true;
        }
        hal_.unlock_irq();

        if (emit) {
            emit_telemetry(now_ms);
        }
    }

    void tick(uint32_t now_ms, uint32_t now_us) {
        step_tick(now_us, now_ms);
        service_host(now_ms, now_us);
    }

    int32_t current_steps(uint8_t axis) const { return axis < NUM_AXES ? rt_[axis].current_steps : 0; }
    int32_t gripper_steps() const { return grip_.current_steps; }
    bool gripper_coils_energized() const { return grip_.coils_energized; }
    bool gravity_enabled() const { return gravity_enabled_; }
    bool other_enabled() const { return other_enabled_; }
    bool fault_hold_active() const { return fault_hold_active_; }

private:
    void trigger_fault_locked(const char *reason, bool drop_torque) {
        fault_hold_active_ = true;
        std::strncpy(fault_reason_, reason, sizeof(fault_reason_) - 1);
        fault_reason_[sizeof(fault_reason_) - 1] = '\0';
        for (uint8_t i = 0; i < NUM_AXES; ++i) {
            rt_[i].mode = MODE_IDLE;
            rt_[i].target_steps = rt_[i].current_steps;
            rt_[i].speed_hz = 0.0f;
        }
        grip_.target_steps = grip_.current_steps;
        grip_.coils_energized = false;
        hal_.write_gripper_coils(0x00);
        if (drop_torque) {
            gravity_enabled_ = false;
            other_enabled_ = false;
        } else {
            gravity_enabled_ = true;
            other_enabled_ = false;
        }
        hal_.write_enables(gravity_enabled_, other_enabled_);
    }

    void step_gripper_locked(uint32_t now_us, uint32_t now_ms) {
        int32_t rem = grip_.target_steps - grip_.current_steps;
        if (rem == 0) {
            if (grip_.coils_energized && (now_ms - grip_.last_active_ms >= GRIP_COIL_IDLE_OFF_MS)) {
                grip_.coils_energized = false;
                hal_.write_gripper_coils(0x00);
            }
            return;
        }
        if (now_us - grip_.last_step_us >= GRIP_STEP_INTERVAL_US) {
            grip_.last_step_us = now_us;
            grip_.last_active_ms = now_ms;
            if (rem > 0) {
                grip_.phase_idx = static_cast<uint8_t>((grip_.phase_idx + 1) & 0x07);
                grip_.current_steps += 1;
            } else {
                grip_.phase_idx = static_cast<uint8_t>((grip_.phase_idx + 7) & 0x07);
                grip_.current_steps -= 1;
            }
            grip_.coils_energized = true;
            hal_.write_gripper_coils(GRIP_HALF_STEP_LUT[grip_.phase_idx]);
        }
    }

    bool update_switch_debounce_locked(uint8_t i, uint32_t now_ms) {
        if (!AXES[i].has_home_switch) return false;
        bool raw = hal_.read_home_switch(i);
        if (raw != rt_[i].switch_candidate) {
            rt_[i].switch_candidate = raw;
            rt_[i].switch_since_ms = now_ms;
        } else if ((now_ms - rt_[i].switch_since_ms) >= HOME_DEBOUNCE_MS) {
            rt_[i].switch_stable = raw;
        }
        return rt_[i].switch_stable;
    }

    void pulse_step_locked(uint8_t i, bool forward, uint32_t now_us) {
        hal_.pulse_step(i, forward);
        rt_[i].current_steps += forward ? 1 : -1;
        rt_[i].last_step_us = now_us;
    }

    void step_axis_with_ramp_locked(uint8_t i, uint32_t now_us, uint32_t now_ms) {
        bool enabled = AXES[i].gravity_loaded ? gravity_enabled_ : other_enabled_;
        if (!enabled || rt_[i].mode == MODE_IDLE) return;

        if (rt_[i].mode == MODE_HOME_APPROACH || rt_[i].mode == MODE_HOME_BACKOFF) {
            bool sw = update_switch_debounce_locked(i, now_ms);
            if (rt_[i].mode == MODE_HOME_APPROACH) {
                if (sw) {
                    rt_[i].mode = MODE_HOME_BACKOFF;
                    rt_[i].home_steps_taken = 0;
                    rt_[i].speed_hz = rt_[i].home_backoff_hz;
                    return;
                }
                uint32_t interval_us = static_cast<uint32_t>(
                    1000000.0f / std::max(rt_[i].home_approach_hz, MIN_STEP_RATE_HZ));
                if (now_us - rt_[i].last_step_us >= interval_us) {
                    if (rt_[i].home_steps_taken >= rt_[i].max_home_approach_steps) {
                        trigger_fault_locked(
                            i == 0 ? "j1_home_approach_timeout" : "j2_home_approach_timeout", false);
                        return;
                    }
                    pulse_step_locked(i, rt_[i].home_dir > 0, now_us);
                    rt_[i].home_steps_taken += 1;
                }
                return;
            }
            if (!sw) {
                rt_[i].mode = MODE_IDLE;
                rt_[i].homed = true;
                rt_[i].current_steps = 0;
                rt_[i].target_steps = 0;
                rt_[i].speed_hz = 0.0f;
                rt_[i].home_steps_taken = 0;
                if (AXES[i].has_encoder && i < 2) {
                    encoders_[i].count = 0;
                    encoders_[i].fault = false;
                }
                return;
            }
            uint32_t interval_us = static_cast<uint32_t>(
                1000000.0f / std::max(rt_[i].home_backoff_hz, MIN_STEP_RATE_HZ));
            if (now_us - rt_[i].last_step_us >= interval_us) {
                if (rt_[i].home_steps_taken >= rt_[i].max_home_backoff_steps) {
                    trigger_fault_locked(
                        i == 0 ? "j1_home_backoff_timeout" : "j2_home_backoff_timeout", false);
                    return;
                }
                pulse_step_locked(i, rt_[i].home_dir < 0, now_us);
                rt_[i].home_steps_taken += 1;
            }
            return;
        }

        int32_t remaining = rt_[i].target_steps - rt_[i].current_steps;
        if (remaining == 0) {
            rt_[i].speed_hz = 0.0f;
            rt_[i].mode = MODE_IDLE;
            return;
        }

        float dt_s = static_cast<float>(now_us - rt_[i].last_ramp_us) * 1e-6f;
        if (dt_s >= 0.001f) {
            rt_[i].last_ramp_us = now_us;
            float dist = static_cast<float>(std::abs(remaining));
            float brake_dist = (rt_[i].speed_hz * rt_[i].speed_hz) /
                               (2.0f * std::max(rt_[i].accel_hz_s, 1.0f));
            if (dist <= brake_dist) {
                rt_[i].speed_hz = std::max(MIN_STEP_RATE_HZ, rt_[i].speed_hz - rt_[i].accel_hz_s * dt_s);
            } else {
                rt_[i].speed_hz = std::min(rt_[i].max_speed_hz,
                                           std::max(MIN_STEP_RATE_HZ, rt_[i].speed_hz + rt_[i].accel_hz_s * dt_s));
            }
        }

        float clamped_hz = std::min(MAX_STEP_RATE_HZ, std::max(MIN_STEP_RATE_HZ, rt_[i].speed_hz));
        uint32_t interval_us = static_cast<uint32_t>(1000000.0f / clamped_hz);
        if (now_us - rt_[i].last_step_us >= interval_us) {
            pulse_step_locked(i, remaining > 0, now_us);
        }
    }

    void check_local_safety_locked() {
        if (fault_hold_active_) return;
        for (uint8_t i = 0; i < 2; ++i) {
            if (!AXES[i].has_encoder) continue;
            int32_t ec = encoders_[i].count;
            bool ef = encoders_[i].fault;

            if (ef) {
                trigger_fault_locked(i == 0 ? "j1_encoder_fault" : "j2_encoder_fault", false);
                return;
            }
            if (rt_[i].homed && rt_[i].max_following_err_steps > 0) {
                int32_t est_steps = static_cast<int32_t>(std::lround(ec * AXES[i].steps_per_enc_count));
                if (std::abs(rt_[i].current_steps - est_steps) > rt_[i].max_following_err_steps) {
                    trigger_fault_locked(i == 0 ? "j1_following_error" : "j2_following_error", false);
                    return;
                }
            }
        }
    }

    void emit_telemetry(uint32_t now_ms) {
        hal_.lock_irq();
        bool fh = fault_hold_active_;
        char reason[64];
        std::memcpy(reason, fault_reason_, sizeof(reason));
        bool eg = gravity_enabled_;
        bool eo = other_enabled_;
        bool hm0 = rt_[0].homed, hm1 = rt_[1].homed;
        uint8_t m0 = static_cast<uint8_t>(rt_[0].mode), m1 = static_cast<uint8_t>(rt_[1].mode);
        int32_t s[NUM_AXES];
        for (uint8_t i = 0; i < NUM_AXES; ++i) s[i] = rt_[i].current_steps;
        float sp0 = rt_[0].speed_hz, sp1 = rt_[1].speed_hz;
        int32_t c1 = encoders_[0].count; bool f1 = encoders_[0].fault; uint8_t ab1 = encoders_[0].last_ab;
        int32_t c2 = encoders_[1].count; bool f2 = encoders_[1].fault; uint8_t ab2 = encoders_[1].last_ab;
        int32_t gs = grip_.current_steps;
        float gmm = static_cast<float>(gs) / GRIP_HALF_STEPS_PER_MM;
        hal_.unlock_irq();

        bool h1 = hal_.read_home_switch(0);
        bool h2 = hal_.read_home_switch(1);

        char buf[448];
        std::snprintf(
            buf, sizeof(buf),
            "{\"type\":\"telem\",\"ms\":%lu,\"fault_hold\":%s,\"fault\":\"%s\","
            "\"en_grav\":%s,\"en_other\":%s,"
            "\"homed\":[%s,%s],\"mode\":[%u,%u],"
            "\"steps\":[%ld,%ld,%ld,%ld,%ld,%ld],"
            "\"speed_hz\":[%.1f,%.1f],"
            "\"enc\":[%ld,%ld],\"enc_ab\":[%u,%u],\"enc_fault\":[%s,%s],"
            "\"home\":[%s,%s],\"grip_steps\":%ld,\"grip_mm\":%.1f}",
            static_cast<unsigned long>(now_ms),
            fh ? "true" : "false",
            reason,
            eg ? "true" : "false",
            eo ? "true" : "false",
            hm0 ? "true" : "false", hm1 ? "true" : "false",
            static_cast<unsigned>(m0), static_cast<unsigned>(m1),
            static_cast<long>(s[0]), static_cast<long>(s[1]),
            static_cast<long>(s[2]), static_cast<long>(s[3]),
            static_cast<long>(s[4]), static_cast<long>(s[5]),
            sp0, sp1,
            static_cast<long>(c1), static_cast<long>(c2),
            static_cast<unsigned>(ab1), static_cast<unsigned>(ab2),
            f1 ? "true" : "false", f2 ? "true" : "false",
            h1 ? "true" : "false", h2 ? "true" : "false",
            static_cast<long>(gs), gmm
        );
        hal_.write_serial(buf);
    }

    Hal &hal_;
    EncoderState encoders_[2] = {{0, 0, false, 0}, {0, 0, false, 0}};
    AxisRuntime rt_[NUM_AXES] = {};
    GripperRuntime grip_ = {};
    bool gravity_enabled_ = false;
    bool other_enabled_ = false;
    bool fault_hold_active_ = false;
    char fault_reason_[64] = "";
    uint32_t last_host_cmd_ms_ = 0;
    uint32_t last_telem_ms_ = 0;
};

}  // namespace armothy
