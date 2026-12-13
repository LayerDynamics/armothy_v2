/*
 * Armothy ESP32 Hardware Entry Point (38-pin DevKit, 3.3 V logic)
 *
 * Thin Arduino/ESP32 HAL binding the shared armothy::ArmothyCore<Esp32Hal>
 * engine to physical GPIOs, hardware quadrature interrupts, a dedicated 10 kHz
 * hardware timer ISR for jitter-free A4988 STEP generation, and non-blocking
 * UART0 at 460800 baud (configurable via -DARMOTHY_BAUD).
 *
 * Electrical Notes:
 *   - GPIOs 34/35/36/39 are input-only on ESP32 with NO internal pull-ups and
 *     3.3 V absolute max. Confirm H2010/LM393 outputs are 3.3 V with external
 *     pull-ups before connecting.
 *   - PIN_EN_GRAVITY (GPIO 4) and PIN_EN_OTHER (GPIO 23) are active-LOW A4988
 *     ENABLE lines; EN_GRAVITY remains LOW during FAULT_HOLD so J2 holds load.
 */

#include <Arduino.h>
#include "soc/gpio_struct.h"
#include "esp_timer.h"
#include "armothy_core.hpp"

#ifndef ARMOTHY_BAUD
#define ARMOTHY_BAUD 460800
#endif

// Four 25 us edge phases per 10 kHz motion update.
static constexpr uint32_t STEP_TIMER_HZ = 40000;
static constexpr uint32_t STEP_TIMER_PERIOD_US = 1000000 / STEP_TIMER_HZ;

using namespace armothy;

static portMUX_TYPE g_core_mux = portMUX_INITIALIZER_UNLOCKED;
static hw_timer_t *g_step_timer = nullptr;
static uint32_t pending_steps = 0;
static uint32_t high_steps = 0;
static uint32_t pending_steps_high = 0;
static uint32_t high_steps_high = 0;

struct Esp32Hal {
    void IRAM_ATTR write_enables(bool gravity_en, bool other_en) {
        const uint32_t enabled = (gravity_en ? 1U << PIN_EN_GRAVITY : 0U) |
                                 (other_en ? 1U << PIN_EN_OTHER : 0U);
        const uint32_t all = (1U << PIN_EN_GRAVITY) | (1U << PIN_EN_OTHER);
        GPIO.out_w1ts = all & ~enabled;
        GPIO.out_w1tc = enabled;
    }

    void IRAM_ATTR pulse_step(uint8_t axis, bool forward) {
        const uint8_t dir_pin = AXES[axis].dir_pin;
        const uint32_t mask = 1U << (dir_pin & 31);
        if (dir_pin < 32) {
            if (forward) GPIO.out_w1ts = mask;
            else GPIO.out_w1tc = mask;
        } else {
            if (forward) GPIO.out1_w1ts.val = mask;
            else GPIO.out1_w1tc.val = mask;
        }
        const uint8_t pin = AXES[axis].step_pin;
        if (pin < 32) pending_steps |= 1U << pin;
        else pending_steps_high |= 1U << (pin - 32);
        // The next 25 us timer phase raises STEP after DIR has settled.
    }

    bool IRAM_ATTR read_home_switch(uint8_t axis) {
        return AXES[axis].has_home_switch && ((GPIO.in >> AXES[axis].home_pin) & 1U) == 0;
    }

    // Physical 24BYJ-48 ULN2003 coils are owned by Raspberry Pi 5 GPIO (pi5_gpio.py).
    // ArmothyCore<Hal> still requires this hook for host C++17 MuJoCo simulation parity.
    void IRAM_ATTR write_gripper_coils(uint8_t mask) { (void)mask; }

    void write_serial(const char *line) {
        // Never block loop() if a disconnected USB host stops draining UART TX.
        // Drop periodic telemetry packets cleanly when TX buffer is nearly full;
        // always emit short ack/err/boot frames.
        const size_t len = std::strlen(line);
        const bool is_telem = (std::strncmp(line, "{\"type\":\"telem\"", 15) == 0);
        if (is_telem && static_cast<size_t>(Serial.availableForWrite()) < (len + 2)) {
            return;
        }
        Serial.println(line);
    }

    void IRAM_ATTR lock_irq()   { portENTER_CRITICAL_SAFE(&g_core_mux); }
    void IRAM_ATTR unlock_irq() { portEXIT_CRITICAL_SAFE(&g_core_mux); }
};

static Esp32Hal hal;
static ArmothyCore<Esp32Hal> core(hal);
static char rx_buf[192];
static size_t rx_len = 0;
static bool discard_until_newline = false;

void IRAM_ATTR isrJ1() {
    const uint32_t pins = GPIO.in1.val;
    core.on_encoder_pins(0, (pins >> 2) & 1U, (pins >> 3) & 1U, static_cast<uint32_t>(esp_timer_get_time()));
}

void IRAM_ATTR isrJ2() {
    const uint32_t pins = GPIO.in1.val;
    core.on_encoder_pins(1, (pins >> 4) & 1U, (pins >> 7) & 1U, static_cast<uint32_t>(esp_timer_get_time()));
}

void IRAM_ATTR onStepTimer() {
    portENTER_CRITICAL_ISR(&g_core_mux);
    GPIO.out_w1tc = high_steps;
    GPIO.out1_w1tc.val = high_steps_high;
    GPIO.out_w1ts = pending_steps;
    GPIO.out1_w1ts.val = pending_steps_high;
    high_steps_high = pending_steps_high;
    pending_steps_high = 0;
    high_steps = pending_steps;
    pending_steps = 0;
    portEXIT_CRITICAL_ISR(&g_core_mux);
    static uint8_t motion_phase = 0;
    if (++motion_phase == 4) {
        motion_phase = 0;
        const uint64_t now_us = esp_timer_get_time();
        core.step_tick(static_cast<uint32_t>(now_us), static_cast<uint32_t>(now_us / 1000U));
    }
}

void setup() {
    // Arduino-ESP32 3.x ignores digitalWrite until the pin is registered as GPIO.
    // Set both output latches directly before either output driver is connected.
    hal.write_enables(false, false);
    pinMode(PIN_EN_GRAVITY, OUTPUT);
    pinMode(PIN_EN_OTHER, OUTPUT);
    Serial.setTxBufferSize(1024);
    Serial.begin(ARMOTHY_BAUD);

    for (uint8_t i = 0; i < NUM_AXES; ++i) {
        pinMode(AXES[i].step_pin, OUTPUT);
        pinMode(AXES[i].dir_pin, OUTPUT);
        digitalWrite(AXES[i].step_pin, LOW);
        digitalWrite(AXES[i].dir_pin, LOW);
        if (AXES[i].has_home_switch) {
            pinMode(AXES[i].home_pin, INPUT_PULLUP);
        }
    }

    pinMode(PIN_J1_ENC_A, INPUT);
    pinMode(PIN_J1_ENC_B, INPUT);
    pinMode(PIN_J2_ENC_A, INPUT);
    pinMode(PIN_J2_ENC_B, INPUT);

    uint8_t j1_ab = (static_cast<uint8_t>(digitalRead(PIN_J1_ENC_A)) << 1) |
                     static_cast<uint8_t>(digitalRead(PIN_J1_ENC_B));
    uint8_t j2_ab = (static_cast<uint8_t>(digitalRead(PIN_J2_ENC_A)) << 1) |
                     static_cast<uint8_t>(digitalRead(PIN_J2_ENC_B));
    core.init(millis(), j1_ab, j2_ab);

    attachInterrupt(digitalPinToInterrupt(PIN_J1_ENC_A), isrJ1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_J1_ENC_B), isrJ1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_J2_ENC_A), isrJ2, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_J2_ENC_B), isrJ2, CHANGE);

    // Start the 40 kHz pulse timer after the core and GPIOs are ready.
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    g_step_timer = timerBegin(1000000);  // 1 MHz tick
    timerAttachInterrupt(g_step_timer, &onStepTimer);
    timerAlarm(g_step_timer, STEP_TIMER_PERIOD_US, true, 0);
#else
    g_step_timer = timerBegin(0, 80, true);  // 80 MHz / 80 = 1 MHz tick
    timerAttachInterrupt(g_step_timer, &onStepTimer, true);
    timerAlarmWrite(g_step_timer, STEP_TIMER_PERIOD_US, true);
    timerAlarmEnable(g_step_timer);
#endif
}

void loop() {
    while (Serial.available()) {
        char ch = static_cast<char>(Serial.read());
        if (discard_until_newline) {
            if (ch == '\n') discard_until_newline = false;
            continue;
        }
        if (ch == '\n') {
            if (rx_len)
                core.handle_wire_line(rx_buf, rx_len, millis(), micros());
            rx_len = 0;
        } else {
            if (rx_len < sizeof(rx_buf) - 1) {
                rx_buf[rx_len++] = ch;
            } else {
                // Reject oversized line cleanly instead of truncating into a bogus command.
                rx_len = 0;
                discard_until_newline = true;
                hal.write_serial("{\"type\":\"err\",\"msg\":\"line_too_long\"}");
            }
        }
    }
    core.service_host(millis(), micros());
}
