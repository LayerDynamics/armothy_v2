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
#include "armothy_core.hpp"

#ifndef ARMOTHY_BAUD
#define ARMOTHY_BAUD 460800
#endif

// 10 kHz hardware timer tick (100 us period) decouples STEP pulses from UART.
static constexpr uint32_t STEP_TIMER_HZ = 10000;
static constexpr uint32_t STEP_TIMER_PERIOD_US = 1000000 / STEP_TIMER_HZ;

using namespace armothy;

static portMUX_TYPE g_core_mux = portMUX_INITIALIZER_UNLOCKED;
static hw_timer_t *g_step_timer = nullptr;

struct Esp32Hal {
    void IRAM_ATTR write_enables(bool gravity_en, bool other_en) {
        digitalWrite(PIN_EN_GRAVITY, gravity_en ? LOW : HIGH);
        digitalWrite(PIN_EN_OTHER,   other_en   ? LOW : HIGH);
    }

    void IRAM_ATTR pulse_step(uint8_t axis, bool forward) {
        digitalWrite(AXES[axis].dir_pin, forward ? HIGH : LOW);
        digitalWrite(AXES[axis].step_pin, HIGH);
        delayMicroseconds(2);  // A4988 minimum STEP high pulse >= 1 us
        digitalWrite(AXES[axis].step_pin, LOW);
    }

    bool IRAM_ATTR read_home_switch(uint8_t axis) {
        return AXES[axis].has_home_switch && (digitalRead(AXES[axis].home_pin) == LOW);
    }

    // 24BYJ-48 ULN2003 4-coil half-step output (driven via 74HC595 / PCF8574 expander
    // or dedicated ULN2003 pins when defined via -DARMOTHY_GRIP_IN1..IN4).
    void IRAM_ATTR write_gripper_coils(uint8_t mask) {
#if defined(ARMOTHY_GRIP_IN1) && defined(ARMOTHY_GRIP_IN2) && defined(ARMOTHY_GRIP_IN3) && defined(ARMOTHY_GRIP_IN4)
        digitalWrite(ARMOTHY_GRIP_IN1, (mask & 0x01) ? HIGH : LOW);
        digitalWrite(ARMOTHY_GRIP_IN2, (mask & 0x02) ? HIGH : LOW);
        digitalWrite(ARMOTHY_GRIP_IN3, (mask & 0x04) ? HIGH : LOW);
        digitalWrite(ARMOTHY_GRIP_IN4, (mask & 0x08) ? HIGH : LOW);
#else
        (void)mask;
#endif
    }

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

void IRAM_ATTR isrJ1() {
    core.on_encoder_pins(0, digitalRead(PIN_J1_ENC_A), digitalRead(PIN_J1_ENC_B), micros());
}

void IRAM_ATTR isrJ2() {
    core.on_encoder_pins(1, digitalRead(PIN_J2_ENC_A), digitalRead(PIN_J2_ENC_B), micros());
}

void IRAM_ATTR onStepTimer() {
    core.step_tick(micros(), millis());
}

void setup() {
    Serial.setTxBufferSize(1024);
    Serial.begin(ARMOTHY_BAUD);
    pinMode(PIN_EN_GRAVITY, OUTPUT);
    pinMode(PIN_EN_OTHER, OUTPUT);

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

    // Start 10 kHz hardware timer for deterministic, UART-independent stepping.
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
        if (ch == '\n') {
            while (rx_len > 0 && (rx_buf[rx_len - 1] == ' ' || rx_buf[rx_len - 1] == '\r')) {
                --rx_len;
            }
            rx_buf[rx_len] = '\0';
            if (rx_len > 0) {
                core.handle_command(rx_buf, millis(), micros());
            }
            rx_len = 0;
        } else if (ch != '\r') {
            if (rx_len < sizeof(rx_buf) - 1) {
                rx_buf[rx_len++] = ch;
            } else {
                // Reject oversized line cleanly instead of truncating into a bogus command.
                rx_len = 0;
                hal.write_serial("{\"type\":\"err\",\"msg\":\"line_too_long\"}");
            }
        }
    }
    core.service_host(millis(), micros());
}
