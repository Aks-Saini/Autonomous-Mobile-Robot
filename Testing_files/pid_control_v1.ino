#include <Arduino.h>
#include "driver/pulse_cnt.h"

// ==========================================
// PIN CONFIGURATION (1 PWM + 1 DIR per motor)
// ==========================================
// Right Motor
#define PIN_R_PWM       18  // Speed (PWM)
#define PIN_R_DIR       19  // Direction (HIGH/LOW)
#define PIN_R_ENC_A     34  // PCNT Edge (Pulse)
#define PIN_R_ENC_B     35  // PCNT Level (Direction)

// Left Motor
#define PIN_L_PWM       22  // Speed (PWM)
#define PIN_L_DIR       23  // Direction (HIGH/LOW)
#define PIN_L_ENC_A     32  // PCNT Edge (Pulse)
#define PIN_L_ENC_B     33  // PCNT Level (Direction)

// ==========================================
// HARDWARE PERIPHERALS CONFIGURATION
// ==========================================
#define PWM_FREQ        20000 // 20 kHz
#define PWM_RESOLUTION  8     // 8-bit (0-255)

pcnt_unit_handle_t pcnt_unit_r = NULL;
pcnt_unit_handle_t pcnt_unit_l = NULL;

// ==========================================
// CONTROL LOOP TIMING & PID / FEEDFORWARD
// ==========================================
const uint32_t CONTROL_INTERVAL_MS = 20; // 50 Hz control loop
uint32_t last_control_time = 0;

// Maximum expected ticks per second at 100% duty cycle (PWM 255)
// Adjust to your motor specifications
const float MAX_TICKS_PER_SEC = 2500.0f;
const float FEEDFORWARD_GAIN  = 255.0f / MAX_TICKS_PER_SEC;

const uint8_t MAX_MISSING_TICKS_LOOPS = 15; // 300ms without pulses -> open-loop mode

struct PIDGains {
    float kp;
    float ki;
    float kd;
};

PIDGains pid_r = { 0.35f, 0.80f, 0.005f };
PIDGains pid_l = { 0.35f, 0.80f, 0.005f };

struct PIDState {
    float target_vel;
    float current_vel;
    float integral;
    float prev_error;
    uint8_t zero_count_loops;
    bool encoder_fault;
};

PIDState state_r = {0, 0, 0, 0, 0, false};
PIDState state_l = {0, 0, 0, 0, 0, false};

// Watchdog: Stop motors if serial disconnects
uint32_t last_serial_rx_time = 0;
const uint32_t SERIAL_TIMEOUT_MS = 500;

// ==========================================
// CRC-8 (Dallas/Maxim 0x31)
// ==========================================
uint8_t calculate_crc8(const uint8_t *data, size_t length) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x31;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

// ==========================================
// MODERN PULSE COUNTER SETUP
// ==========================================
pcnt_unit_handle_t setup_pcnt_channel(int edge_gpio, int level_gpio) {
    pcnt_unit_config_t unit_config = {
        .low_limit = -32768,
        .high_limit = 32767,
        .flags = { .accum_count = 0 }
    };
    pcnt_unit_handle_t unit = NULL;
    pcnt_new_unit(&unit_config, &unit);

    pcnt_glitch_filter_config_t filter_config = { .max_glitch_ns = 1000 };
    pcnt_unit_set_glitch_filter(unit, &filter_config);

    pcnt_chan_config_t chan_a_config = {
        .edge_gpio_num = edge_gpio,
        .level_gpio_num = level_gpio,
    };
    pcnt_channel_handle_t chan_a = NULL;
    pcnt_new_channel(unit, &chan_a_config, &chan_a);

    pcnt_chan_config_t chan_b_config = {
        .edge_gpio_num = level_gpio,
        .level_gpio_num = edge_gpio,
    };
    pcnt_channel_handle_t chan_b = NULL;
    pcnt_new_channel(unit, &chan_b_config, &chan_b);

    pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_unit_enable(unit);
    pcnt_unit_clear_count(unit);
    pcnt_unit_start(unit);

    return unit;
}

int get_and_clear_pcnt(pcnt_unit_handle_t unit) {
    int count = 0;
    if (unit != NULL) {
        pcnt_unit_get_count(unit, &count);
        pcnt_unit_clear_count(unit);
    }
    return count;
}

// ==========================================
// MOTOR DRIVER OUTPUT (1 PWM + 1 DIR)
// ==========================================
void set_motor_output(int pwm_pin, int dir_pin, float control_effort) {
    int effort = constrain((int)control_effort, -255, 255);

    if (effort > 0) {
        digitalWrite(dir_pin, HIGH);          // Forward direction
        ledcWrite(pwm_pin, effort);           // Speed 0-255
    } else if (effort < 0) {
        digitalWrite(dir_pin, LOW);           // Reverse direction
        ledcWrite(pwm_pin, abs(effort));      // Speed 0-255
    } else {
        digitalWrite(dir_pin, LOW);
        ledcWrite(pwm_pin, 0);                // Stop
    }
}

// ==========================================
// CONTROLLER (PID + FALLBACK)
// ==========================================
float compute_motor_effort(PIDState &state, const PIDGains &gains, int delta_ticks, float dt) {
    float feedforward_pwm = state.target_vel * FEEDFORWARD_GAIN;

    if (abs(state.target_vel) < 1.0f) {
        state.integral = 0.0f;
        state.prev_error = 0.0f;
        state.zero_count_loops = 0;
        state.encoder_fault = false;
        return 0.0f;
    }

    if (delta_ticks == 0) {
        if (state.zero_count_loops < 255) state.zero_count_loops++;
    } else {
        state.zero_count_loops = 0;
        state.encoder_fault = false;
    }

    if (state.zero_count_loops >= MAX_MISSING_TICKS_LOOPS) {
        state.encoder_fault = true;
    }

    if (state.encoder_fault) {
        state.integral = 0.0f;
        state.prev_error = 0.0f;
        return constrain(feedforward_pwm, -255.0f, 255.0f);
    }

    float error = state.target_vel - state.current_vel;
    state.integral += error * dt;
    state.integral = constrain(state.integral, -60.0f, 60.0f);

    float derivative = (error - state.prev_error) / dt;
    state.prev_error = error;

    float pid_correction = (gains.kp * error) + (gains.ki * state.integral) + (gains.kd * derivative);
    return constrain(feedforward_pwm + pid_correction, -255.0f, 255.0f);
}

// ==========================================
// SERIAL PACKET PARSING & HANDLING
// ==========================================
void process_incoming_serial() {
    static char buffer[64];
    static size_t buf_idx = 0;

    while (Serial.available()) {
        char c = Serial.read();

        if (c == '\n') {
            buffer[buf_idx] = '\0';

            char *last_comma = strrchr(buffer, ',');
            if (last_comma != NULL) {
                *last_comma = '\0';
                uint8_t received_crc = (uint8_t)strtoul(last_comma + 1, NULL, 10);
                uint8_t computed_crc = calculate_crc8((const uint8_t *)buffer, strlen(buffer));

                if (computed_crc == received_crc) {
                    float r_tgt = 0, l_tgt = 0;
                    if (sscanf(buffer, "%f,%f", &r_tgt, &l_tgt) == 2) {
                        state_r.target_vel = r_tgt;
                        state_l.target_vel = l_tgt;
                        last_serial_rx_time = millis();
                    }
                }
            }
            buf_idx = 0;
        } else if (c != '\r' && buf_idx < sizeof(buffer) - 1) {
            buffer[buf_idx++] = c;
        }
    }
}

// ==========================================
// SETUP & LOOP
// ==========================================
void setup() {
    Serial.begin(115200);

    // Direction Pins (Output)
    pinMode(PIN_R_DIR, OUTPUT);
    pinMode(PIN_L_DIR, OUTPUT);

    // PWM Pins (LEDC)
    ledcAttach(PIN_R_PWM, PWM_FREQ, PWM_RESOLUTION);
    ledcAttach(PIN_L_PWM, PWM_FREQ, PWM_RESOLUTION);

    // Initialize Pulse Counter Units
    pcnt_unit_r = setup_pcnt_channel(PIN_R_ENC_A, PIN_R_ENC_B);
    pcnt_unit_l = setup_pcnt_channel(PIN_L_ENC_A, PIN_L_ENC_B);

    last_control_time = millis();
    last_serial_rx_time = millis();
}

void loop() {
    process_incoming_serial();

    // Safety watchdog: stop if serial command times out
    if (millis() - last_serial_rx_time > SERIAL_TIMEOUT_MS) {
        state_r.target_vel = 0;
        state_l.target_vel = 0;
    }

    uint32_t current_time = millis();
    if (current_time - last_control_time >= CONTROL_INTERVAL_MS) {
        float dt = (current_time - last_control_time) / 1000.0f;
        last_control_time = current_time;

        int delta_r = get_and_clear_pcnt(pcnt_unit_r);
        int delta_l = get_and_clear_pcnt(pcnt_unit_l);

        state_r.current_vel = (float)delta_r / dt;
        state_l.current_vel = (float)delta_l / dt;

        float out_r = compute_motor_effort(state_r, pid_r, delta_r, dt);
        float out_l = compute_motor_effort(state_l, pid_l, delta_l, dt);

        // Drive with 1 PWM and 1 DIR pin each
        set_motor_output(PIN_R_PWM, PIN_R_DIR, out_r);
        set_motor_output(PIN_L_PWM, PIN_L_DIR, out_l);

        // Send Odometry packet
        char payload[32];
        snprintf(payload, sizeof(payload), "%d,%d", delta_r, delta_l);
        uint8_t tx_crc = calculate_crc8((const uint8_t *)payload, strlen(payload));

        Serial.printf("%s,%u\n", payload, tx_crc);
    }
}
