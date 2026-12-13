#pragma once
/*
 * Armothy Real-Time Motion & Sensing Core (Hardware-Independent C++17)
 * Firmware v5: Full 7-DOF Redundant UR Coaxial + Coordinated MOVE_ALL + SIL Gripper Hook
 *
 * Compiled verbatim into BOTH:
 *   1. The ESP32 PlatformIO firmware (Control/esp32/src/main.cpp)
 *   2. The native macOS/Linux physics simulator library (Control/sim/armothy_sim_bridge.cpp)
 *
 * Split Control Ownership ($0 On-Hand Architecture):
 *   - ESP32 owns deterministic 10 kHz A4988 stepping for all 7 axes (J1-J7),
 *     local quadrature for J1-J2 (GPIO 34/35, 36/39), host watchdog, and FAULT_HOLD.
 *   - Raspberry Pi 5 owns J3-J7 optical encoders, all J1-J7 + Gripper home switches,
 *     external E-Stop (BCM 21), and physical 24BYJ-48 ULN2003 gripper coils
 *     (Control/firmware/pi5_gpio.py).
 *   - The 24BYJ-48 GRIP / GRIP_ZERO engine in this header is kept for host C++17
 *     MuJoCo SIL parity (Esp32Hal::write_gripper_coils is a no-op on hardware).
 *
 * Safety Invariants:
 *   - Gravity-loaded pitch axes (J2, J4, J5) share PIN_EN_GRAVITY (GPIO 4) and
 *     enter FAULT_HOLD on any fault (keeping EN_GRAVITY asserted LOW so the arm
 *     never drops under gravity). Only explicit ESTOP_DROP de-energizes EN_GRAVITY.
 *   - ALL 7 axes (J1-J7) reject MOVE/MOVE_SYNC/MOVE_ALL until homed (Pi 5-coordinated
 *     HOME_JOG/STOP/ZERO with local ESP32 travel-cap timeouts).
 *   - CLEAR_FAULT clears homed state on all 7 axes, requiring explicit re-home.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifndef IRAM_ATTR
#define IRAM_ATTR
#define DRAM_ATTR
#endif

#ifndef ARMOTHY_J1_ENCODER_SIGN
#define ARMOTHY_J1_ENCODER_SIGN 1
#endif
#ifndef ARMOTHY_J2_ENCODER_SIGN
#define ARMOTHY_J2_ENCODER_SIGN 1
#endif
static_assert(ARMOTHY_J1_ENCODER_SIGN == 1 || ARMOTHY_J1_ENCODER_SIGN == -1, "J1 sign must be +/-1");
static_assert(ARMOTHY_J2_ENCODER_SIGN == 1 || ARMOTHY_J2_ENCODER_SIGN == -1, "J2 sign must be +/-1");

#ifndef ARMOTHY_ENCODER_GLITCH_US
#ifdef ARDUINO_ARCH_ESP32
#define ARMOTHY_ENCODER_GLITCH_US 250
#else
#define ARMOTHY_ENCODER_GLITCH_US 0
#endif
#endif

#ifndef ARMOTHY_SIL_GRIPPER
#ifdef ARDUINO_ARCH_ESP32
#define ARMOTHY_SIL_GRIPPER 0
#else
#define ARMOTHY_SIL_GRIPPER 1
#endif
#endif

#ifndef ARMOTHY_SIL_J1J2_HOME
#ifdef ARDUINO_ARCH_ESP32
#define ARMOTHY_SIL_J1J2_HOME 0
#else
#define ARMOTHY_SIL_J1J2_HOME 1
#endif
#endif

namespace armothy {

struct AxisConfig {
    uint8_t step_pin;
    uint8_t dir_pin;
    bool gravity_loaded;
    bool has_encoder;
    uint8_t home_pin;
    bool has_home_switch;
    float steps_per_enc_count;
    float max_speed_hz;
    float max_accel_hz_s;
};

static constexpr uint8_t NUM_AXES = 7;
// UR Coaxial 7-DOF (1/16 ustep = 3200 usteps/motor-rev, printable optical disks: J1/J2 36-slot=144 CPR, J3-J7 24-slot=96 CPR):
//   J1:  6:1  ->  19,200 usteps/rev = 133.333333 usteps/count (36-slot, Base Yaw +Z)
//   J2: 36:1  -> 115,200 usteps/rev = 800.000000 usteps/count (36-slot, Shoulder Pitch +Y, gravity-loaded)
//   J3:  4:1  ->  12,800 usteps/rev = 133.333333 usteps/count (24-slot, Upper-Arm Roll +Z)
//   J4: 24:1  ->  76,800 usteps/rev = 800.000000 usteps/count (24-slot, Elbow Pitch +Y, gravity-loaded)
//   J5:  4:1  ->  12,800 usteps/rev = 133.333333 usteps/count (24-slot, Wrist 1 Pitch +Y, gravity-loaded)
//   J6:  4:1  ->  12,800 usteps/rev = 133.333333 usteps/count (24-slot, Wrist 2 Yaw +Z)
//   J7:  1:1  ->   3,200 usteps/rev =  33.333333 usteps/count (24-slot, Wrist 3 Tool Roll -Y)
static DRAM_ATTR const AxisConfig AXES[NUM_AXES] = {
    {13, 14, false, true,  0, (ARMOTHY_SIL_J1J2_HOME != 0), 133.333333f, 3200.0f,  6400.0f},  // J1 (6:1, 36-slot, ESP32 enc; home on Pi 5 BCM 14)
    {27, 26, true,  true,  0, (ARMOTHY_SIL_J1J2_HOME != 0), 800.000000f, 9600.0f, 19200.0f},  // J2 (36:1, 36-slot, gravity-loaded, ESP32 enc; home on Pi 5 BCM 15)
    {25, 33, false, false, 0, false, 133.333333f, 3200.0f,  6400.0f},  // J3 (4:1, 24-slot Upper-Arm Roll +Z; enc & home on Pi 5 GPIO)
    {32, 19, true,  false, 0, false, 800.000000f, 9600.0f, 19200.0f},  // J4 (24:1, 24-slot Elbow Pitch +Y, gravity-loaded; enc & home on Pi 5 GPIO)
    {18,  5, true,  false, 0, false, 133.333333f, 3200.0f,  6400.0f},  // J5 (4:1, 24-slot Wrist 1 Pitch +Y, gravity-loaded; enc & home on Pi 5 GPIO)
    {17, 16, false, false, 0, false, 133.333333f, 3200.0f,  6400.0f},  // J6 (4:1, 24-slot Wrist 2 Yaw +Z; enc & home on Pi 5 GPIO)
    {21, 22, false, false, 0, false,  33.333333f, 1600.0f,  3200.0f},  // J7 (1:1, 24-slot direct GT2 Tool Roll -Y; enc & home on Pi 5 GPIO)
};

static constexpr uint8_t PIN_EN_GRAVITY = 4;   // Active LOW: J2/J4/J5 (gravity-loaded pitch axes)
static constexpr uint8_t PIN_EN_OTHER   = 23;  // Active LOW: J1/J3/J6/J7 (non-gravity axes)

static constexpr uint8_t PIN_J1_ENC_A = 34;
static constexpr uint8_t PIN_J1_ENC_B = 35;
static constexpr uint8_t PIN_J2_ENC_A = 36;
static constexpr uint8_t PIN_J2_ENC_B = 39;

static constexpr uint32_t HOST_WATCHDOG_MS    = 1000;
static constexpr uint32_t TELEMETRY_PERIOD_MS = 50;    // 20 Hz
static constexpr uint32_t HOME_DEBOUNCE_MS    = 10;
static constexpr float    MAX_STEP_RATE_HZ    = 10000.0f;
static constexpr float    MIN_STEP_RATE_HZ    = 20.0f;

// 24BYJ-48 5V unipolar gripper constants (SIL parity hook; physical ULN2003 coils are driven by Pi 5 GPIO)
static constexpr float    GRIP_HALF_STEPS_PER_MM = 43.24529254f;  // 4075.7728 / (2 * pi * 15.0 mm)
static constexpr float    GRIP_MAX_OPENING_MM    = 40.0f;
static constexpr int32_t  GRIP_MAX_STEPS         = 1730;       // round(40.0 * 43.24529254)
static constexpr uint32_t GRIP_STEP_INTERVAL_US  = 2000;       // 500 Hz half-step rate
static constexpr uint32_t GRIP_COIL_IDLE_OFF_MS  = 100;        // auto de-energize coils when idle
static constexpr uint8_t  GRIP_HALF_STEP_LUT[8]  = {
    0x01, 0x03, 0x02, 0x06, 0x04, 0x0C, 0x08, 0x09
};

// Canonical 4x Gray-code quadrature LUT: index = (prev_ab << 2) | cur_ab, ab = (A << 1) | B.
// Matches Control/firmware/pi5_gpio.py (_QUAD_TABLE) and Control/firmware/quadrature.py:
// Forward cycle 00 -> 01 -> 11 -> 10 -> 00 yields +1 per edge; 2 denotes an illegal 2-bit jump fault.
static DRAM_ATTR const int8_t QUAD_LUT[16] = {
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
    MODE_STOPPING = 4,
    MODE_SYNC_PROFILE = 5,
};

struct AxisRuntime {
    AxisMode mode;
    bool homed;
    int32_t sync_origin;
    int32_t current_steps;
    int32_t target_steps;
    int32_t min_steps;
    int32_t max_steps;
    int32_t max_following_err_steps;

    uint32_t speed_hz;
    uint32_t max_speed_hz;
    uint32_t accel_hz_s;
    uint32_t last_step_us;
    uint32_t last_ramp_us;
    uint32_t ramp_remainder;
    uint32_t step_phase;
    int8_t motion_dir;
    AxisMode resume_mode;
    bool zero_after_stop;

    int8_t home_dir;
    uint32_t home_approach_hz;
    uint32_t home_backoff_hz;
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

static DRAM_ATTR const char FAULT_J1_ENCODER_FAULT[] = "j1_encoder_fault";
static DRAM_ATTR const char FAULT_J1_FOLLOWING_ERROR[] = "j1_following_error";
static DRAM_ATTR const char FAULT_J1_HOME_APPROACH_TIMEOUT[] = "j1_home_approach_timeout";
static DRAM_ATTR const char FAULT_J1_HOME_BACKOFF_TIMEOUT[] = "j1_home_backoff_timeout";
static DRAM_ATTR const char FAULT_J2_ENCODER_FAULT[] = "j2_encoder_fault";
static DRAM_ATTR const char FAULT_J2_FOLLOWING_ERROR[] = "j2_following_error";
static DRAM_ATTR const char FAULT_J2_HOME_APPROACH_TIMEOUT[] = "j2_home_approach_timeout";
static DRAM_ATTR const char FAULT_J2_HOME_BACKOFF_TIMEOUT[] = "j2_home_backoff_timeout";
static DRAM_ATTR const char FAULT_J3_HOME_APPROACH_TIMEOUT[] = "j3_home_approach_timeout";
static DRAM_ATTR const char FAULT_J3_HOME_BACKOFF_TIMEOUT[] = "j3_home_backoff_timeout";
static DRAM_ATTR const char FAULT_J4_HOME_APPROACH_TIMEOUT[] = "j4_home_approach_timeout";
static DRAM_ATTR const char FAULT_J4_HOME_BACKOFF_TIMEOUT[] = "j4_home_backoff_timeout";
static DRAM_ATTR const char FAULT_J5_HOME_APPROACH_TIMEOUT[] = "j5_home_approach_timeout";
static DRAM_ATTR const char FAULT_J5_HOME_BACKOFF_TIMEOUT[] = "j5_home_backoff_timeout";
static DRAM_ATTR const char FAULT_J6_HOME_APPROACH_TIMEOUT[] = "j6_home_approach_timeout";
static DRAM_ATTR const char FAULT_J6_HOME_BACKOFF_TIMEOUT[] = "j6_home_backoff_timeout";
static DRAM_ATTR const char FAULT_J7_HOME_APPROACH_TIMEOUT[] = "j7_home_approach_timeout";
static DRAM_ATTR const char FAULT_J7_HOME_BACKOFF_TIMEOUT[] = "j7_home_backoff_timeout";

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

        // Default soft limits: J1 +/-180 (+/-9600), J2 +/-90 (+/-28800 @ 36:1), J3 +/-180 (+/-6400 @ 4:1),
        // J4 +/-135 (+/-28800 @ 24:1), J5 +/-110 (+/-3911), J6 +/-180 (+/-6400), J7 +/-180 (+/-1600)
        // Local ESP32 following error applies only to J1/J2 (ESP32-wired 36-slot encoders, 2.5 deg/count);
        // widened to 6.0 deg (320 / 1920 usteps) above quantization + printed planetary backlash.
        // J3-J7 optical encoders and following-error safety are enforced on Raspberry Pi 5.
        const int32_t default_limits[NUM_AXES]        = {9600,  28800, 6400,  28800, 3911,  6400,  1600};
        const int32_t default_ferr[NUM_AXES]          = {320,   1920,  0,     0,     0,     0,     0};
        const int32_t default_home_approach[NUM_AXES] = {21120, 63360, 14080, 63360, 8600,  14080, 3520};
        const int32_t default_home_backoff[NUM_AXES]  = {800,   4800,  600,   3200,  600,   600,   200};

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
        encoder_sign_[0] = ARMOTHY_J1_ENCODER_SIGN;
        encoder_sign_[1] = ARMOTHY_J2_ENCODER_SIGN;
        encoder_glitch_us_ = ARMOTHY_ENCODER_GLITCH_US;
        hal_.write_enables(gravity_enabled_, other_enabled_);
        hal_.write_gripper_coils(0x00);
        hal_.unlock_irq();
        hal_.write_serial("{\"type\":\"boot\",\"fw\":\"armothy-esp32-v5\",\"axes\":7,\"gripper\":\"24byj48\"}");
    }

    void IRAM_ATTR on_encoder_pins(uint8_t idx, uint8_t a, uint8_t b, uint32_t now_us) {
        if (idx >= 2) return;
        hal_.lock_irq();
        EncoderState &enc = encoders_[idx];
        uint8_t ab = static_cast<uint8_t>(((a ? 1 : 0) << 1) | (b ? 1 : 0));
        if (ab == enc.last_ab) {
            hal_.unlock_irq();
            return;
        }
        if (encoder_glitch_us_ > 0 && enc.last_edge_us != 0 &&
            static_cast<uint32_t>(now_us - enc.last_edge_us) < encoder_glitch_us_) {
            hal_.unlock_irq();
            return;
        }
        int8_t delta = QUAD_LUT[(enc.last_ab << 2) | ab];
        if (delta == 2) {
            enc.fault = true;
        } else if (delta != 0) {
            enc.count += delta * encoder_sign_[idx];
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

    // CRC-16/CCITT-FALSE over the complete ASCII command, before any parsing.
    void handle_wire_line(char *frame, size_t length, uint32_t now_ms, uint32_t now_us) {
        bool valid = length > 6 && frame[0] == '@' && frame[5] == ' ';
        uint16_t crc = 0xffff;
        for (size_t i = 6; valid && i < length; ++i) {
            const auto byte = static_cast<uint8_t>(frame[i]);
            valid = byte >= 32 && byte <= 126;
            crc ^= static_cast<uint16_t>(byte) << 8;
            for (unsigned bit = 0; bit < 8; ++bit)
                crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
        }
        char expected[5];
        std::snprintf(expected, sizeof(expected), "%04X", static_cast<unsigned>(crc));
        if (!valid || std::memcmp(frame + 1, expected, 4) != 0) {
            hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_command_checksum\"}");
            return;
        }
        while (length > 6 && frame[length - 1] == ' ') --length;
        frame[length] = '\0';
        handle_command(frame + 6, now_ms, now_us);
    }

    void handle_command(const char *line, uint32_t now_ms, uint32_t now_us) {
        int consumed = 0;
        if (std::strcmp(line, "PING") == 0) {
            refresh_watchdog(now_ms);
            hal_.write_serial("{\"type\":\"pong\"}");
            return;
        }
        if (std::strcmp(line, "ESTOP_DROP") == 0) {
            trigger_fault("host_estop_drop", true);
            refresh_watchdog(now_ms);
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"ESTOP_DROP\"}");
            return;
        }
        if (std::strcmp(line, "ESTOP") == 0) {
            trigger_fault("host_estop_hold", false);
            refresh_watchdog(now_ms);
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
                rt_[i].homed = false;
                rt_[i].mode = MODE_IDLE;
                rt_[i].zero_after_stop = false;
                rt_[i].resume_mode = MODE_IDLE;
                rt_[i].speed_hz = 0.0f;
            }
            hal_.unlock_irq();
            refresh_watchdog(now_ms);
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"CLEAR_FAULT\"}");
            return;
        }
        if (std::strncmp(line, "ENABLE ", 7) == 0) {
            int g = 0, o = 0;
            if (std::sscanf(line + 7, "%d %d %n", &g, &o, &consumed) != 2 || line[7 + consumed] != '\0') {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            if (fault_hold_active_) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"fault_hold_active\"}");
                return;
            }
            gravity_enabled_ = (g != 0);
            other_enabled_ = (o != 0);
            hal_.write_enables(gravity_enabled_, other_enabled_);
            hal_.unlock_irq();
            refresh_watchdog(now_ms);
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"ENABLE\"}");
            return;
        }
        if (std::strncmp(line, "LIMIT ", 6) == 0) {
            int ax = -1; long lo = 0, hi = 0;
            if (std::sscanf(line + 6, "%d %ld %ld %n", &ax, &lo, &hi, &consumed) != 3 || line[6 + consumed] != '\0' ||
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
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "FERR ", 5) == 0) {
            int ax = -1; long max_err = 0;
            if (std::sscanf(line + 5, "%d %ld %n", &ax, &max_err, &consumed) != 2 || line[5 + consumed] != '\0' ||
                ax < 0 || ax >= NUM_AXES || max_err < 0) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            rt_[ax].max_following_err_steps = static_cast<int32_t>(max_err);
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"FERR\",\"axis\":%d}", ax);
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "ENC_SIGN ", 9) == 0) {
            int ax = -1, sgn = 0;
            if (std::sscanf(line + 9, "%d %d %n", &ax, &sgn, &consumed) != 2 || line[9 + consumed] != '\0' ||
                ax < 0 || ax >= 2 || (sgn != 1 && sgn != -1)) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            encoder_sign_[ax] = static_cast<int8_t>(sgn);
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"ENC_SIGN\",\"axis\":%d,\"sign\":%d}", ax, sgn);
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "ENC_GLITCH ", 11) == 0) {
            unsigned long glitch_us = 0;
            if (std::sscanf(line + 11, "%lu %n", &glitch_us, &consumed) != 1 || line[11 + consumed] != '\0' ||
                glitch_us > 10000UL) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            encoder_glitch_us_ = static_cast<uint32_t>(glitch_us);
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"ENC_GLITCH\",\"us\":%lu}", glitch_us);
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "HOME_LIMIT ", 11) == 0) {
            int ax = -1; long max_app = 0, max_back = 0;
            if (std::sscanf(line + 11, "%d %ld %ld %n", &ax, &max_app, &max_back, &consumed) != 3 || line[11 + consumed] != '\0' ||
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
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "HOME ", 5) == 0) {
            int ax = -1, dir = -1; float app_hz = 200.0f, back_hz = 80.0f;
            if (std::sscanf(line + 5, "%d %d %f %f %n", &ax, &dir, &app_hz, &back_hz, &consumed) != 4 || line[5 + consumed] != '\0' ||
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
            if (!(AXES[ax].gravity_loaded ? gravity_enabled_ : other_enabled_)) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"axis_disabled\"}");
                return;
            }
            rt_[ax].homed = false;
            rt_[ax].home_dir = (dir >= 0) ? 1 : -1;
            rt_[ax].home_approach_hz = std::min(MAX_STEP_RATE_HZ, std::max(MIN_STEP_RATE_HZ, app_hz));
            rt_[ax].home_backoff_hz  = std::min(MAX_STEP_RATE_HZ, std::max(MIN_STEP_RATE_HZ, back_hz));
            rt_[ax].home_steps_taken = 0;
            rt_[ax].switch_stable = hal_.read_home_switch(ax);
            rt_[ax].switch_candidate = rt_[ax].switch_stable;
            rt_[ax].switch_since_ms = now_ms;
            rt_[ax].last_ramp_us = now_us;
            rt_[ax].speed_hz = 20;
            rt_[ax].last_step_us = now_us;
            rt_[ax].mode = rt_[ax].switch_stable ? MODE_HOME_BACKOFF : MODE_HOME_APPROACH;
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"HOME\",\"axis\":%d}", ax);
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        // Host-coordinated homing jog for Pi 5-sensed axes (J3-J6):
        // Stage 0 approaches; stage 2 backs off using the original approach direction.
        // Legacy numeric stage 1 takes the signed direction of travel.
        if (std::strncmp(line, "HOME_JOG ", 9) == 0) {
            int ax = -1, dir = -1;
            float spd_hz = 200.0f;
            long max_steps = 0;
            int stage = 0;
            int n = std::sscanf(line + 9, "%d %d %f %ld %d %n", &ax, &dir, &spd_hz, &max_steps, &stage, &consumed);
            if (n == 4) {
                n = std::sscanf(line + 9, "%d %d %f %ld %n", &ax, &dir, &spd_hz, &max_steps, &consumed);
            }
            const bool legacy_backoff = stage == 1;
            const bool backoff = legacy_backoff || stage == 2;
            if (line[9 + consumed] != '\0' || (n != 4 && n != 5) || ax < 0 || ax >= NUM_AXES ||
                !std::isfinite(spd_hz) || max_steps <= 0 || (stage != 0 && !backoff)) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            if (AXES[ax].has_home_switch) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"use_onboard_home\"}");
                return;
            }
            hal_.lock_irq();
            if (fault_hold_active_) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"fault_hold_active\"}");
                return;
            }
            if (!(AXES[ax].gravity_loaded ? gravity_enabled_ : other_enabled_)) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"axis_disabled\"}");
                return;
            }
            float clamped_hz = std::min(MAX_STEP_RATE_HZ, std::max(MIN_STEP_RATE_HZ, spd_hz));
            rt_[ax].homed = false;
            rt_[ax].home_dir = ((dir >= 0) != legacy_backoff) ? 1 : -1;
            rt_[ax].last_ramp_us = now_us;
            rt_[ax].home_steps_taken = 0;
            const bool braking = rt_[ax].mode != MODE_IDLE && rt_[ax].speed_hz > 0;
            if (!braking) rt_[ax].speed_hz = 20;
            rt_[ax].last_step_us = now_us;
            if (backoff) {
                rt_[ax].home_backoff_hz = clamped_hz;
                rt_[ax].max_home_backoff_steps = static_cast<int32_t>(max_steps);
                rt_[ax].mode = MODE_HOME_BACKOFF;
            } else {
                rt_[ax].home_approach_hz = clamped_hz;
                rt_[ax].max_home_approach_steps = static_cast<int32_t>(max_steps);
                rt_[ax].mode = MODE_HOME_APPROACH;
            }
            if (braking) {
                rt_[ax].resume_mode = rt_[ax].mode;
                rt_[ax].mode = MODE_STOPPING;
            }
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"HOME_JOG\",\"axis\":%d}", ax);
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "STOP ", 5) == 0) {
            int ax = -1;
            if (std::sscanf(line + 5, "%d %n", &ax, &consumed) != 1 || line[5 + consumed] != '\0' || ax < 0 || ax >= NUM_AXES) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            rt_[ax].resume_mode = MODE_IDLE;
            rt_[ax].mode = rt_[ax].speed_hz > 0 ? MODE_STOPPING : MODE_IDLE;
            rt_[ax].target_steps = rt_[ax].current_steps;
            rt_[ax].last_ramp_us = now_us;
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"STOP\",\"axis\":%d}", ax);
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "ZERO ", 5) == 0) {
            int ax = -1;
            if (std::sscanf(line + 5, "%d %n", &ax, &consumed) != 1 || line[5 + consumed] != '\0' || ax < 0 || ax >= NUM_AXES) {
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"invalid_args\"}");
                return;
            }
            hal_.lock_irq();
            if (fault_hold_active_) {
                hal_.unlock_irq();
                hal_.write_serial("{\"type\":\"err\",\"msg\":\"fault_hold_active\"}");
                return;
            }
            if (rt_[ax].mode != MODE_IDLE && rt_[ax].speed_hz > 0) {
                rt_[ax].zero_after_stop = true;
                rt_[ax].resume_mode = MODE_IDLE;
                rt_[ax].mode = MODE_STOPPING;
            } else {
                zero_axis_locked(ax);
            }
            hal_.unlock_irq();
            char buf[64];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"ZERO\",\"axis\":%d}", ax);
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "MOVE ", 5) == 0) {
            int ax = -1; long target = 0; float vmax = 1000.0f, accel = 2000.0f;
            if (std::sscanf(line + 5, "%d %ld %f %f %n", &ax, &target, &vmax, &accel, &consumed) != 4 || line[5 + consumed] != '\0' ||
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
            if (!rt_[ax].homed) {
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
            rt_[ax].max_speed_hz = std::min(AXES[ax].max_speed_hz, std::max(MIN_STEP_RATE_HZ, vmax));
            rt_[ax].accel_hz_s   = std::min(AXES[ax].max_accel_hz_s, std::max(50.0f, accel));
            rt_[ax].last_ramp_us = now_us;
            rt_[ax].mode = (rt_[ax].target_steps != rt_[ax].current_steps) ? MODE_MOVE : MODE_IDLE;
            hal_.unlock_irq();
            char buf[96];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"MOVE\",\"axis\":%d,\"target\":%ld}", ax, target);
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        if (std::strncmp(line, "MOVE_SYNC ", 10) == 0) {
            long t0 = 0, t1 = 0; float v0 = 0, a0 = 0, v1 = 0, a1 = 0;
            if (std::sscanf(line + 10, "%ld %f %f %ld %f %f %n", &t0, &v0, &a0, &t1, &v1, &a1, &consumed) != 6 || line[10 + consumed] != '\0' ||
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
            if (!rt_[0].homed || !rt_[1].homed) {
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
                rt_[i].max_speed_hz = std::min(AXES[i].max_speed_hz, std::max(MIN_STEP_RATE_HZ, vs[i]));
                rt_[i].accel_hz_s   = std::min(AXES[i].max_accel_hz_s, std::max(50.0f, as[i]));
                rt_[i].last_ramp_us = now_us;
                rt_[i].mode = (rt_[i].target_steps != rt_[i].current_steps) ? MODE_MOVE : MODE_IDLE;
            }
            hal_.unlock_irq();
            char buf[96];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"MOVE_SYNC\",\"t0\":%ld,\"t1\":%ld}", t0, t1);
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
        // Coordinated 7-DOF synchronized move: MOVE_ALL t0 t1 t2 t3 t4 t5 t6 duration_ms
        if (std::strncmp(line, "MOVE_ALL ", 9) == 0) {
            long ts[NUM_AXES] = {0};
            float dur_ms = 0.0f;
            if (std::sscanf(line + 9, "%ld %ld %ld %ld %ld %ld %ld %f %n", &ts[0], &ts[1], &ts[2], &ts[3], &ts[4], &ts[5], &ts[6], &dur_ms, &consumed) != 8 || line[9 + consumed] != '\0' ||
                !std::isfinite(dur_ms) || dur_ms < 50.0f || dur_ms > 4294966.0f) {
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
                if (!rt_[i].homed) {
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
            // Reject atomically before updating any target if the shared duration
            // requires an axis to exceed its maintained speed or acceleration.
            for (uint8_t i = 0; i < NUM_AXES; ++i) {
                const float distance = std::abs(int64_t(ts[i]) - rt_[i].current_steps);
                const float speed = distance / (0.8f * dur_s);
                const float accel = speed / (0.2f * dur_s);
                if (speed > AXES[i].max_speed_hz || accel > AXES[i].max_accel_hz_s) {
                    hal_.unlock_irq();
                    hal_.write_serial("{\"type\":\"err\",\"msg\":\"duration_exceeds_axis_limits\"}");
                    return;
                }
            }
            // The synchronized profile starts from rest. A disabled or moving
            // participant cannot follow this duration from its current position.
            for (uint8_t i = 0; i < NUM_AXES; ++i) {
                const bool enabled = AXES[i].gravity_loaded ? gravity_enabled_ : other_enabled_;
                if (rt_[i].mode != MODE_IDLE || (!enabled && ts[i] != rt_[i].current_steps)) {
                    hal_.unlock_irq();
                    hal_.write_serial("{\"type\":\"err\",\"msg\":\"axis_unavailable\"}");
                    return;
                }
            }
            sync_start_us_ = now_us;
            sync_duration_us_ = static_cast<uint32_t>(dur_ms * 1000.0);
            for (uint8_t i = 0; i < NUM_AXES; ++i) {
                AxisRuntime &axis = rt_[i];
                axis.sync_origin = axis.current_steps;
                axis.max_speed_hz = static_cast<uint32_t>(
                    std::abs(int64_t(ts[i]) - axis.current_steps) / (0.8 * dur_s));
                axis.target_steps = static_cast<int32_t>(ts[i]);
                axis.mode = axis.target_steps == axis.current_steps ? MODE_IDLE : MODE_SYNC_PROFILE;
                axis.accel_hz_s = static_cast<uint32_t>(AXES[i].max_accel_hz_s);
                axis.last_ramp_us = now_us;
            }
            hal_.unlock_irq();
            refresh_watchdog(now_ms);
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"MOVE_ALL\"}");
            return;
        }
#if ARMOTHY_SIL_GRIPPER
        // 24BYJ-48 Parallel Jaw Gripper SIL parity commands (physical ULN2003 coils are driven by Pi 5 GPIO)
        if (std::strcmp(line, "GRIP_ZERO") == 0) {
            hal_.lock_irq();
            grip_.current_steps = 0;
            grip_.target_steps = 0;
            grip_.coils_energized = false;
            hal_.write_gripper_coils(0x00);
            hal_.unlock_irq();
            refresh_watchdog(now_ms);
            hal_.write_serial("{\"type\":\"ack\",\"cmd\":\"GRIP_ZERO\"}");
            return;
        }
        if (std::strncmp(line, "GRIP ", 5) == 0) {
            float mm = 0.0f;
            if (std::sscanf(line + 5, "%f %n", &mm, &consumed) != 1 || line[5 + consumed] != '\0' || !std::isfinite(mm) ||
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
            const int32_t target_steps = grip_.target_steps;
            hal_.unlock_irq();
            char buf[80];
            std::snprintf(buf, sizeof(buf), "{\"type\":\"ack\",\"cmd\":\"GRIP\",\"mm\":%.2f,\"steps\":%ld}",
                          mm, static_cast<long>(target_steps));
            refresh_watchdog(now_ms);
            hal_.write_serial(buf);
            return;
        }
#else
        if (std::strncmp(line, "GRIP", 4) == 0) {
            hal_.write_serial("{\"type\":\"err\",\"msg\":\"grip_owned_by_pi5\"}");
            return;
        }
#endif
        hal_.write_serial("{\"type\":\"err\",\"msg\":\"unknown_command\"}");
    }

    void IRAM_ATTR step_tick(uint32_t now_us, uint32_t now_ms) {
        hal_.lock_irq();
        check_local_safety_locked();
        if (!fault_hold_active_) {
            for (uint8_t i = 0; i < NUM_AXES; ++i) {
                step_axis_with_ramp_locked(i, now_us, now_ms);
            }
#if ARMOTHY_SIL_GRIPPER
            step_gripper_locked(now_us, now_ms);
#endif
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
    void refresh_watchdog(uint32_t now_ms) {
        hal_.lock_irq();
        last_host_cmd_ms_ = now_ms;
        hal_.unlock_irq();
    }

    void IRAM_ATTR trigger_fault_locked(const char *reason, bool drop_torque) {
        fault_hold_active_ = true;
        std::strncpy(fault_reason_, reason, sizeof(fault_reason_) - 1);
        fault_reason_[sizeof(fault_reason_) - 1] = '\0';
        for (uint8_t i = 0; i < NUM_AXES; ++i) {
            rt_[i].mode = MODE_IDLE;
                rt_[i].zero_after_stop = false;
                rt_[i].resume_mode = MODE_IDLE;
            rt_[i].target_steps = rt_[i].current_steps;
            rt_[i].speed_hz = 0;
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

    void IRAM_ATTR step_gripper_locked(uint32_t now_us, uint32_t now_ms) {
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

    bool IRAM_ATTR update_switch_debounce_locked(uint8_t i, uint32_t now_ms) {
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

    void IRAM_ATTR zero_axis_locked(uint8_t i) {
        rt_[i].current_steps = 0;
        rt_[i].target_steps = 0;
        rt_[i].speed_hz = 0;
        rt_[i].mode = MODE_IDLE;
                rt_[i].zero_after_stop = false;
                rt_[i].resume_mode = MODE_IDLE;
        rt_[i].homed = true;
        rt_[i].zero_after_stop = false;
        rt_[i].step_phase = 0;
        if (i < 2) {
            encoders_[i].count = 0;
            encoders_[i].fault = false;
        }
    }

    void IRAM_ATTR pulse_step_locked(uint8_t i, bool forward, uint32_t now_us) {
        rt_[i].motion_dir = forward ? 1 : -1;
        hal_.pulse_step(i, forward);
        rt_[i].current_steps += forward ? 1 : -1;
        rt_[i].last_step_us = now_us;
    }

    static const char * IRAM_ATTR home_timeout_reason(uint8_t i, bool is_backoff) {
        static DRAM_ATTR const char *const kApproach[NUM_AXES] = {
            FAULT_J1_HOME_APPROACH_TIMEOUT, FAULT_J2_HOME_APPROACH_TIMEOUT,
            FAULT_J3_HOME_APPROACH_TIMEOUT, FAULT_J4_HOME_APPROACH_TIMEOUT,
            FAULT_J5_HOME_APPROACH_TIMEOUT, FAULT_J6_HOME_APPROACH_TIMEOUT,
            FAULT_J7_HOME_APPROACH_TIMEOUT,
        };
        static DRAM_ATTR const char *const kBackoff[NUM_AXES] = {
            FAULT_J1_HOME_BACKOFF_TIMEOUT, FAULT_J2_HOME_BACKOFF_TIMEOUT,
            FAULT_J3_HOME_BACKOFF_TIMEOUT, FAULT_J4_HOME_BACKOFF_TIMEOUT,
            FAULT_J5_HOME_BACKOFF_TIMEOUT, FAULT_J6_HOME_BACKOFF_TIMEOUT,
            FAULT_J7_HOME_BACKOFF_TIMEOUT,
        };
        uint8_t idx = (i < NUM_AXES) ? i : 0;
        return is_backoff ? kBackoff[idx] : kApproach[idx];
    }

    void IRAM_ATTR step_axis_with_ramp_locked(uint8_t i, uint32_t now_us, uint32_t now_ms) {
        bool enabled = AXES[i].gravity_loaded ? gravity_enabled_ : other_enabled_;
        if (!enabled || rt_[i].mode == MODE_IDLE) return;

        if (rt_[i].mode == MODE_SYNC_PROFILE) {
            // Integral of the shared 20/60/20 trapezoid, in Q28. Every
            // nonzero axis emits its final step on the same motion tick.
            constexpr uint64_t one = 1ULL << 28;
            const uint32_t elapsed = std::min(now_us - sync_start_us_, sync_duration_us_);
            const uint64_t t = (uint64_t(elapsed) << 28) / sync_duration_us_;
            const uint64_t edge = std::min(t, one - t);
            uint64_t progress;
            if (5 * edge < one) {
                const uint64_t ramp = 25 * edge * edge / (8 * one);
                progress = t < one / 2 ? ramp : one - ramp;
                if (elapsed < sync_duration_us_ && progress == one) --progress;
            } else {
                progress = (10 * t - one) / 8;
            }
            AxisRuntime &axis = rt_[i];
            const int64_t delta = int64_t(axis.target_steps) - axis.sync_origin;
            const uint64_t distance = delta < 0 ? -delta : delta;
            const int64_t displacement = (distance * progress) >> 28;
            const int64_t desired = axis.sync_origin + (delta < 0 ? -displacement : displacement);
            if (axis.current_steps != desired) pulse_step_locked(i, delta > 0, now_us);
            const uint32_t peak = axis.max_speed_hz;
            axis.speed_hz = (uint64_t(peak) * std::min(one, 5 * edge)) >> 28;
            axis.last_ramp_us = now_us;
            if (axis.current_steps == axis.target_steps) {
                axis.mode = MODE_IDLE;
                axis.speed_hz = 0;
            }
            return;
        }

        if (rt_[i].mode == MODE_STOPPING) {
            AxisRuntime &axis = rt_[i];
            const uint32_t elapsed = now_us - axis.last_ramp_us;
            axis.last_ramp_us = now_us;
            const uint64_t ramp = uint64_t(axis.accel_hz_s) * elapsed + axis.ramp_remainder;
            const uint32_t change = ramp / 1000000U;
            axis.ramp_remainder = ramp % 1000000U;
            axis.speed_hz = change >= axis.speed_hz ? 0 : axis.speed_hz - change;
            if (axis.speed_hz == 0) {
                axis.mode = axis.resume_mode;
                axis.home_steps_taken = 0;
                axis.step_phase = 0;
                if (axis.zero_after_stop) zero_axis_locked(i);
                return;
            }
            axis.step_phase += axis.speed_hz * elapsed;
            if (axis.step_phase >= 1000000U) {
                axis.step_phase %= 1000000U;
                pulse_step_locked(i, axis.motion_dir > 0, now_us);
            }
            return;
        }

        if (rt_[i].mode == MODE_HOME_APPROACH || rt_[i].mode == MODE_HOME_BACKOFF) {
            AxisRuntime &axis = rt_[i];
            const uint32_t desired = axis.mode == MODE_HOME_BACKOFF ? axis.home_backoff_hz : axis.home_approach_hz;
            const uint32_t elapsed = now_us - axis.last_ramp_us;
            axis.last_ramp_us = now_us;
            const uint64_t ramp = uint64_t(axis.accel_hz_s) * elapsed + axis.ramp_remainder;
            const uint32_t change = ramp / 1000000U;
            axis.ramp_remainder = ramp % 1000000U;
            axis.speed_hz = std::min<uint32_t>(desired, axis.speed_hz + change);
            if (!AXES[i].has_home_switch) {
                // Host-coordinated homing jog (J3-J6 via Pi 5 home switches):
                // step at constant homing speed until host sends STOP/ZERO, with
                // local travel-cap timeout protection in case host stalls.
                const bool is_backoff = (rt_[i].mode == MODE_HOME_BACKOFF);
                const int32_t cap = is_backoff ? rt_[i].max_home_backoff_steps : rt_[i].max_home_approach_steps;
                uint32_t interval_us = static_cast<uint32_t>(
                    1000000U / std::max<uint32_t>(axis.speed_hz, 20U));
                if (now_us - rt_[i].last_step_us >= interval_us) {
                    if (rt_[i].home_steps_taken >= cap) {
                        trigger_fault_locked(home_timeout_reason(i, is_backoff), false);
                        return;
                    }
                    pulse_step_locked(i, (rt_[i].home_dir > 0) != is_backoff, now_us);
                    rt_[i].home_steps_taken += 1;
                }
                return;
            }
            bool sw = update_switch_debounce_locked(i, now_ms);
            if (rt_[i].mode == MODE_HOME_APPROACH) {
                if (sw) {
                    rt_[i].resume_mode = MODE_HOME_BACKOFF;
                    rt_[i].mode = MODE_STOPPING;
                    return;
                }
                uint32_t interval_us = static_cast<uint32_t>(
                    1000000U / std::max<uint32_t>(axis.speed_hz, 20U));
                if (now_us - rt_[i].last_step_us >= interval_us) {
                    if (rt_[i].home_steps_taken >= rt_[i].max_home_approach_steps) {
                        trigger_fault_locked(home_timeout_reason(i, false), false);
                        return;
                    }
                    pulse_step_locked(i, rt_[i].home_dir > 0, now_us);
                    rt_[i].home_steps_taken += 1;
                }
                return;
            }
            if (!sw) {
                rt_[i].zero_after_stop = true;
                rt_[i].resume_mode = MODE_IDLE;
                rt_[i].mode = MODE_STOPPING;
                return;
            }
            uint32_t interval_us = static_cast<uint32_t>(
                1000000U / std::max<uint32_t>(axis.speed_hz, 20U));
            if (now_us - rt_[i].last_step_us >= interval_us) {
                if (rt_[i].home_steps_taken >= rt_[i].max_home_backoff_steps) {
                    trigger_fault_locked(home_timeout_reason(i, true), false);
                    return;
                }
                pulse_step_locked(i, rt_[i].home_dir < 0, now_us);
                rt_[i].home_steps_taken += 1;
            }
            return;
        }

        int32_t remaining = rt_[i].target_steps - rt_[i].current_steps;
        if (remaining == 0) {
            rt_[i].speed_hz = 0;
            rt_[i].mode = MODE_IDLE;
                rt_[i].zero_after_stop = false;
                rt_[i].resume_mode = MODE_IDLE;
            return;
        }

        AxisRuntime &axis = rt_[i];
        const int8_t requested_dir = remaining > 0 ? 1 : -1;
        if (axis.motion_dir == 0) axis.motion_dir = requested_dir;
        const uint32_t elapsed = now_us - axis.last_ramp_us;
        axis.last_ramp_us = now_us;
        const uint64_t ramp = uint64_t(axis.accel_hz_s) * elapsed + axis.ramp_remainder;
        const uint32_t change = ramp / 1000000U;
        axis.ramp_remainder = ramp % 1000000U;
        const bool reversing = axis.motion_dir != requested_dir;
        const uint64_t brake_dist = uint64_t(axis.speed_hz) * axis.speed_hz /
                                    (2U * std::max<uint32_t>(axis.accel_hz_s, 1U));
        if (reversing || uint64_t(std::abs(remaining)) <= brake_dist) {
            axis.speed_hz = axis.speed_hz > change + 20U ? axis.speed_hz - change : 20U;
        } else {
            axis.speed_hz = std::min<uint32_t>(axis.max_speed_hz, std::max<uint32_t>(20U, axis.speed_hz + change));
        }
        if (reversing && axis.speed_hz <= 20U) {
            axis.motion_dir = requested_dir;
            axis.step_phase = 0;
        }
        // DDS preserves fractional periods at the maintained 10 kHz motion tick.
        axis.step_phase += std::min<uint32_t>(axis.speed_hz, 10000U) * elapsed;
        if (axis.step_phase >= 1000000U) {
            axis.step_phase %= 1000000U;
            pulse_step_locked(i, axis.motion_dir > 0, now_us);
        }
    }

    void IRAM_ATTR check_local_safety_locked() {
        if (fault_hold_active_) return;
        for (uint8_t i = 0; i < 2; ++i) {
            if (!AXES[i].has_encoder) continue;
            int32_t ec = encoders_[i].count;
            bool ef = encoders_[i].fault;

            if (ef) {
                trigger_fault_locked(i == 0 ? FAULT_J1_ENCODER_FAULT : FAULT_J2_ENCODER_FAULT, false);
                return;
            }
            if (rt_[i].homed && rt_[i].max_following_err_steps > 0) {
                // J1: 19200 / 144 = 400 / 3 usteps/count; J2: 115200 / 144 = 800 usteps/count
                int32_t est_steps = (i == 0)
                    ? static_cast<int32_t>((int64_t(ec) * 400) / 3)
                    : static_cast<int32_t>(int64_t(ec) * 800);
                if (std::abs(rt_[i].current_steps - est_steps) > rt_[i].max_following_err_steps) {
                    trigger_fault_locked(i == 0 ? FAULT_J1_FOLLOWING_ERROR : FAULT_J2_FOLLOWING_ERROR, false);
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
        bool hm[NUM_AXES];
        uint8_t m[NUM_AXES];
        int32_t s[NUM_AXES];
        float sp[NUM_AXES];
        for (uint8_t i = 0; i < NUM_AXES; ++i) {
            hm[i] = rt_[i].homed;
            m[i] = static_cast<uint8_t>(rt_[i].mode);
            s[i] = rt_[i].current_steps;
            sp[i] = rt_[i].speed_hz;
        }
        int32_t c1 = encoders_[0].count; bool f1 = encoders_[0].fault; uint8_t ab1 = encoders_[0].last_ab;
        int32_t c2 = encoders_[1].count; bool f2 = encoders_[1].fault; uint8_t ab2 = encoders_[1].last_ab;
#if ARMOTHY_SIL_GRIPPER
        int32_t gs = grip_.current_steps;
        float gmm = static_cast<float>(gs) / GRIP_HALF_STEPS_PER_MM;
#endif
        hal_.unlock_irq();

        bool h1 = hal_.read_home_switch(0);
        bool h2 = hal_.read_home_switch(1);

        char buf[720];
        std::snprintf(
            buf, sizeof(buf),
            "{\"type\":\"telem\",\"ms\":%lu,\"fault_hold\":%s,\"fault\":\"%s\","
            "\"en_grav\":%s,\"en_other\":%s,"
            "\"homed\":[%s,%s,%s,%s,%s,%s,%s],\"mode\":[%u,%u,%u,%u,%u,%u,%u],"
            "\"steps\":[%ld,%ld,%ld,%ld,%ld,%ld,%ld],"
            "\"speed_hz\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],"
            "\"enc\":[%ld,%ld],\"enc_ab\":[%u,%u],\"enc_fault\":[%s,%s],"
#if ARMOTHY_SIL_GRIPPER
            "\"home\":[%s,%s],\"grip_steps\":%ld,\"grip_mm\":%.1f}",
#else
            "\"home\":[%s,%s],\"grip_owned_by_pi5\":true}",
#endif
            static_cast<unsigned long>(now_ms),
            fh ? "true" : "false",
            reason,
            eg ? "true" : "false",
            eo ? "true" : "false",
            hm[0] ? "true" : "false", hm[1] ? "true" : "false",
            hm[2] ? "true" : "false", hm[3] ? "true" : "false",
            hm[4] ? "true" : "false", hm[5] ? "true" : "false",
            hm[6] ? "true" : "false",
            static_cast<unsigned>(m[0]), static_cast<unsigned>(m[1]),
            static_cast<unsigned>(m[2]), static_cast<unsigned>(m[3]),
            static_cast<unsigned>(m[4]), static_cast<unsigned>(m[5]),
            static_cast<unsigned>(m[6]),
            static_cast<long>(s[0]), static_cast<long>(s[1]),
            static_cast<long>(s[2]), static_cast<long>(s[3]),
            static_cast<long>(s[4]), static_cast<long>(s[5]),
            static_cast<long>(s[6]),
            sp[0], sp[1], sp[2], sp[3], sp[4], sp[5], sp[6],
            static_cast<long>(c1), static_cast<long>(c2),
            static_cast<unsigned>(ab1), static_cast<unsigned>(ab2),
            f1 ? "true" : "false", f2 ? "true" : "false",
            h1 ? "true" : "false", h2 ? "true" : "false"
#if ARMOTHY_SIL_GRIPPER
            , static_cast<long>(gs), gmm
#endif
        );
        hal_.write_serial(buf);
    }

    Hal &hal_;
    EncoderState encoders_[2] = {{0, 0, false, 0}, {0, 0, false, 0}};
    int8_t encoder_sign_[2] = {ARMOTHY_J1_ENCODER_SIGN, ARMOTHY_J2_ENCODER_SIGN};
    uint32_t encoder_glitch_us_ = ARMOTHY_ENCODER_GLITCH_US;
    AxisRuntime rt_[NUM_AXES] = {};
    GripperRuntime grip_ = {};
    bool gravity_enabled_ = false;
    bool other_enabled_ = false;
    bool fault_hold_active_ = false;
    char fault_reason_[64] = "";
    uint32_t sync_start_us_ = 0;
    uint32_t sync_duration_us_ = 0;
    uint32_t last_host_cmd_ms_ = 0;
    uint32_t last_telem_ms_ = 0;
};

}  // namespace armothy
