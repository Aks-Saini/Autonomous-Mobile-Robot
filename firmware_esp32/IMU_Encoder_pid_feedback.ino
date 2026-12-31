#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include "driver/pulse_cnt.h"

// ==========================================
// ROBOT KINEMATICS & CALIBRATION
// ==========================================
constexpr float WHEEL_DIAMETER_M = 0.100f;   // 100 mm
constexpr float TICKS_PER_REV    = 540.0f;   // 540 quadrature ticks per wheel rev
constexpr float TRACK_WIDTH_M    = 0.420f;   // 420 mm between wheel centers
constexpr float METERS_PER_TICK  = (PI * WHEEL_DIAMETER_M) / TICKS_PER_REV;

constexpr int   ENC_L_SIGN       = 1;
constexpr int   ENC_R_SIGN       = 1;
constexpr bool  MOTOR_L_INVERT   = false;
constexpr bool  MOTOR_R_INVERT   = false;

// ==========================================
// PIN CONFIGURATION
// ==========================================
// Cytron 20A Motor Drivers
#define PIN_R_PWM       27
#define PIN_R_DIR       14
#define PIN_L_PWM       25
#define PIN_L_DIR       26

// Quadrature Encoders
#define PIN_R_ENC_A     19
#define PIN_R_ENC_B     18
#define PIN_L_ENC_A     33
#define PIN_L_ENC_B     32

// BNO085 IMU
#define I2C_SDA         21
#define I2C_SCL         22
#define BNO08X_ADDR     0x4A
#define BNO08X_RST      16

constexpr uint32_t PWM_FREQ_HZ   = 20000;
constexpr uint8_t  PWM_RES_BITS  = 8;
constexpr uint8_t  PWM_CH_L      = 0;
constexpr uint8_t  PWM_CH_R      = 1;

// ==========================================
// SMOOTHED PI + FEEDFORWARD CONTROLLER (50 Hz)
// ==========================================
constexpr float MAX_WHEEL_VEL_MPS = 1.20f;
constexpr float MAX_ACCEL_MPS2    = 0.80f;   // Slew-rate limit (m/s^2) to eliminate step jerks
constexpr float VEL_FILTER_ALPHA  = 0.35f;   // Low-pass filter for 540-tick quantization (0..1)

constexpr float PID_KFF_STATIC    = 22.0f;   // Minimum breakaway PWM to overcome gearbox stiction
constexpr float PID_KFF           = 135.0f;  // Velocity feedforward PWM per (m/s)
constexpr float PID_KP            = 65.0f;   // Proportional gain
constexpr float PID_KI            = 45.0f;   // Integral gain
constexpr float PID_I_MAX         = 45.0f;   // Tight anti-windup clamp (PWM units) to prevent surges

struct WheelController {
    float integral     = 0.0f;
    int32_t prev_ticks = 0;
    float raw_vel      = 0.0f;
    float filt_vel     = 0.0f;
    float ramped_vel   = 0.0f;

    void reset() {
        integral = 0.0f;
        ramped_vel = 0.0f;
    }

    void update_velocity(int32_t current_ticks, float dt) {
        int32_t delta = current_ticks - prev_ticks;
        prev_ticks = current_ticks;
        raw_vel = (delta * METERS_PER_TICK) / dt;
        filt_vel = (VEL_FILTER_ALPHA * raw_vel) + ((1.0f - VEL_FILTER_ALPHA) * filt_vel);
    }

    int compute(float cmd_vel, float dt) {
        // Slew-rate limit target velocity for smooth starts and stops
        float max_step = MAX_ACCEL_MPS2 * dt;
        float diff = cmd_vel - ramped_vel;
        if (diff > max_step)       ramped_vel += max_step;
        else if (diff < -max_step) ramped_vel -= max_step;
        else                       ramped_vel = cmd_vel;

        if (fabsf(cmd_vel) < 0.005f && fabsf(ramped_vel) < 0.01f) {
            reset();
            return 0;
        }

        float error = ramped_vel - filt_vel;
        float i_limit = PID_I_MAX / PID_KI;
        integral = constrain(integral + error * dt, -i_limit, i_limit);

        float static_ff = (ramped_vel > 0.005f) ? PID_KFF_STATIC : ((ramped_vel < -0.005f) ? -PID_KFF_STATIC : 0.0f);
        float pwm_out = static_ff + (PID_KFF * ramped_vel) + (PID_KP * error) + (PID_KI * integral);

        return (int)constrain(pwm_out, -255.0f, 255.0f);
    }
};

WheelController ctrl_l, ctrl_r;

// ==========================================
// BINARY SERIAL PROTOCOL (460800 BAUD)
// ==========================================
#pragma pack(push, 1)
struct TelemetryPacket {
    uint8_t  header[2] = {0xAA, 0x55};
    uint32_t timestamp_ms;
    int32_t  enc_l;
    int32_t  enc_r;
    float    qi, qj, qk, qr;
    float    gx, gy, gz;
    float    ax, ay, az;
    uint8_t  imu_valid;
    uint8_t  crc8;
};

struct CommandPacket {
    uint8_t header[2];
    float   target_vel_l;
    float   target_vel_r;
    uint8_t flags;
    uint8_t crc8;
};
#pragma pack(pop)

uint8_t compute_crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
        }
    }
    return crc;
}

// ==========================================
// HARDWARE HANDLES & STATE
// ==========================================
pcnt_unit_handle_t pcnt_unit_r = NULL;
pcnt_unit_handle_t pcnt_unit_l = NULL;

Adafruit_BNO08x bno08x(BNO08X_RST);
sh2_SensorValue_t sensorValue;

struct IMUState {
    float qi = 0.0f, qj = 0.0f, qk = 0.0f, qr = 1.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float continuous_yaw_rad = 0.0f;
    float yaw_offset_rad = 0.0f;
    bool reanchor_yaw = false;
    uint32_t last_event_ms = 0;
} imu;

enum ImuRecoveryState {
    IMU_OK,
    IMU_RST_PRE_HIGH,
    IMU_RST_LOW,
    IMU_RST_WAIT_BOOT,
    IMU_ENABLE_SETTLE,
    IMU_ENABLE_STEP
};

ImuRecoveryState imu_state = IMU_OK;
uint32_t imu_state_timer = 0;
uint8_t enable_step_idx = 0;
bool imu_valid = false;

float target_vel_l = 0.0f;
float target_vel_r = 0.0f;
uint32_t last_cmd_ms = 0;
uint32_t last_imu_poll_ms = 0;
uint32_t last_control_ms = 0;

// ==========================================
// 4X QUADRATURE PCNT SETUP
// ==========================================
pcnt_unit_handle_t setup_pcnt_unit(int edge_gpio, int level_gpio) {
    pcnt_unit_config_t unit_config = {
        .low_limit = -32768,
        .high_limit = 32767,
        .flags = { .accum_count = 1 }
    };
    pcnt_unit_handle_t unit = NULL;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &unit));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, 32767));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, -32768));

    pcnt_glitch_filter_config_t filter_config = { .max_glitch_ns = 1000 };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &filter_config));

    pcnt_chan_config_t chan_a_config = { .edge_gpio_num = edge_gpio, .level_gpio_num = level_gpio };
    pcnt_channel_handle_t chan_a = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &chan_a_config, &chan_a));

    pcnt_chan_config_t chan_b_config = { .edge_gpio_num = level_gpio, .level_gpio_num = edge_gpio };
    pcnt_channel_handle_t chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &chan_b_config, &chan_b));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_unit_enable(unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
    ESP_ERROR_CHECK(pcnt_unit_start(unit));
    return unit;
}

// ==========================================
// BNO085 INITIALIZATION & NON-BLOCKING RECOVERY
// ==========================================
void pulse_hardware_reset() {
    pinMode(BNO08X_RST, OUTPUT);
    digitalWrite(BNO08X_RST, HIGH);
    delay(10);
    digitalWrite(BNO08X_RST, LOW);
    delay(20);
    digitalWrite(BNO08X_RST, HIGH);
    delay(150);
}

void enable_imu_reports() {
    delay(50);
    bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 20000);
    delay(20);
    bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 20000);
    delay(20);
    bno08x.enableReport(SH2_ACCELEROMETER, 20000);
    delay(20);
}

void connect_imu_until_ready() {
    int attempt = 0;
    while (true) {
        attempt++;
        pulse_hardware_reset();

        Wire.begin(I2C_SDA, I2C_SCL);
        Wire.setClock(100000);
        Wire.setTimeOut(100);

        if (bno08x.begin_I2C(BNO08X_ADDR, &Wire)) {
            break;
        }
        delay(300);
        if (attempt >= 10) {
            ESP.restart();
        }
    }
    bno08x.wasReset();
    enable_imu_reports();
    imu.last_event_ms = millis();
    imu_state = IMU_OK;
}

void start_nonblocking_imu_reset(uint32_t now) {
    imu_valid = false;
    imu.reanchor_yaw = true;
    digitalWrite(BNO08X_RST, HIGH);
    imu_state = IMU_RST_PRE_HIGH;
    imu_state_timer = now;
}

void service_imu_recovery(uint32_t now) {
    switch (imu_state) {
        case IMU_OK:
            break;
        case IMU_RST_PRE_HIGH:
            if (now - imu_state_timer >= 10) {
                digitalWrite(BNO08X_RST, LOW);
                imu_state = IMU_RST_LOW;
                imu_state_timer = now;
            }
            break;
        case IMU_RST_LOW:
            if (now - imu_state_timer >= 20) {
                digitalWrite(BNO08X_RST, HIGH);
                imu_state = IMU_RST_WAIT_BOOT;
                imu_state_timer = now;
            }
            break;
        case IMU_RST_WAIT_BOOT:
            if (now - imu_state_timer >= 150) {
                bno08x.wasReset();
                imu_state = IMU_ENABLE_SETTLE;
                imu_state_timer = now;
            }
            break;
        case IMU_ENABLE_SETTLE:
            if (now - imu_state_timer >= 50) {
                enable_step_idx = 0;
                imu_state = IMU_ENABLE_STEP;
                imu_state_timer = now;
            }
            break;
        case IMU_ENABLE_STEP:
            if (now - imu_state_timer >= 20) {
                imu_state_timer = now;
                if (enable_step_idx == 0) {
                    bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 20000);
                } else if (enable_step_idx == 1) {
                    bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 20000);
                } else if (enable_step_idx == 2) {
                    bno08x.enableReport(SH2_ACCELEROMETER, 20000);
                } else {
                    imu.last_event_ms = now;
                    imu_state = IMU_OK;
                }
                enable_step_idx++;
            }
            break;
    }
}

void poll_imu(uint32_t now) {
    if (imu_state != IMU_OK) {
        service_imu_recovery(now);
        return;
    }

    if (now - last_imu_poll_ms >= 5) {
        last_imu_poll_ms = now;

        if (bno08x.wasReset()) {
            imu_valid = false;
            imu.reanchor_yaw = true;
            imu_state = IMU_ENABLE_SETTLE;
            imu_state_timer = now;
            return;
        }

        while (bno08x.getSensorEvent(&sensorValue)) {
            imu.last_event_ms = now;
            imu_valid = true;

            switch (sensorValue.sensorId) {
                case SH2_GAME_ROTATION_VECTOR: {
                    float raw_i = sensorValue.un.gameRotationVector.i;
                    float raw_j = sensorValue.un.gameRotationVector.j;
                    float raw_k = sensorValue.un.gameRotationVector.k;
                    float raw_r = sensorValue.un.gameRotationVector.real;

                    float siny_cosp = 2.0f * (raw_r * raw_k + raw_i * raw_j);
                    float cosy_cosp = 1.0f - 2.0f * (raw_j * raw_j + raw_k * raw_k);
                    float raw_yaw = atan2f(siny_cosp, cosy_cosp);

                    if (imu.reanchor_yaw) {
                        imu.yaw_offset_rad = imu.continuous_yaw_rad - raw_yaw;
                        imu.reanchor_yaw = false;
                    }
                    imu.continuous_yaw_rad = atan2f(sinf(raw_yaw + imu.yaw_offset_rad),
                                                    cosf(raw_yaw + imu.yaw_offset_rad));

                    float half_off = imu.yaw_offset_rad * 0.5f;
                    float oz_k = sinf(half_off);
                    float oz_r = cosf(half_off);
                    imu.qr = oz_r * raw_r - oz_k * raw_k;
                    imu.qi = oz_r * raw_i - oz_k * raw_j;
                    imu.qj = oz_r * raw_j + oz_k * raw_i;
                    imu.qk = oz_r * raw_k + oz_k * raw_r;
                    break;
                }
                case SH2_GYROSCOPE_CALIBRATED:
                    imu.gx = sensorValue.un.gyroscope.x;
                    imu.gy = sensorValue.un.gyroscope.y;
                    imu.gz = sensorValue.un.gyroscope.z;
                    break;
                case SH2_ACCELEROMETER:
                    imu.ax = sensorValue.un.accelerometer.x;
                    imu.ay = sensorValue.un.accelerometer.y;
                    imu.az = sensorValue.un.accelerometer.z;
                    break;
            }
        }

        if (now - imu.last_event_ms > 1000) {
            start_nonblocking_imu_reset(now);
        }
    }
}

// ==========================================
// MOTOR PWM HELPERS
// ==========================================
void setup_motors() {
    pinMode(PIN_L_DIR, OUTPUT);
    pinMode(PIN_R_DIR, OUTPUT);
    digitalWrite(PIN_L_DIR, LOW);
    digitalWrite(PIN_R_DIR, LOW);

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttach(PIN_L_PWM, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttach(PIN_R_PWM, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcWrite(PIN_L_PWM, 0);
    ledcWrite(PIN_R_PWM, 0);
#else
    ledcSetup(PWM_CH_L, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(PWM_CH_R, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(PIN_L_PWM, PWM_CH_L);
    ledcAttachPin(PIN_R_PWM, PWM_CH_R);
    ledcWrite(PWM_CH_L, 0);
    ledcWrite(PWM_CH_R, 0);
#endif
}

void drive_motor(uint8_t pwm_pin, uint8_t pwm_ch, uint8_t dir_pin, int pwm_val, bool invert) {
    bool forward = (pwm_val >= 0);
    if (invert) forward = !forward;
    digitalWrite(dir_pin, forward ? HIGH : LOW);

    uint8_t duty = (uint8_t)min(abs(pwm_val), 255);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(pwm_pin, duty);
#else
    ledcWrite(pwm_ch, duty);
#endif
}

// ==========================================
// SERIAL RX / TX
// ==========================================
void read_commands_from_rpi(uint32_t now) {
    static uint8_t rx_buf[sizeof(CommandPacket)];
    static size_t rx_idx = 0;
    static uint8_t prev_flags = 0;

    while (Serial.available()) {
        uint8_t byte_in = Serial.read();

        if (rx_idx == 0 && byte_in != 0xAA) continue;
        if (rx_idx == 1 && byte_in != 0x55) { rx_idx = 0; continue; }

        rx_buf[rx_idx++] = byte_in;

        if (rx_idx == sizeof(CommandPacket)) {
            rx_idx = 0;
            uint8_t expected_crc = compute_crc8(rx_buf, sizeof(CommandPacket) - 1);
            if (expected_crc == rx_buf[sizeof(CommandPacket) - 1]) {
                CommandPacket* cmd = (CommandPacket*)rx_buf;
                last_cmd_ms = now;

                if (cmd->flags & 0x01) {
                    target_vel_l = 0.0f;
                    target_vel_r = 0.0f;
                    ctrl_l.reset();
                    ctrl_r.reset();
                } else {
                    target_vel_l = constrain(cmd->target_vel_l, -MAX_WHEEL_VEL_MPS, MAX_WHEEL_VEL_MPS);
                    target_vel_r = constrain(cmd->target_vel_r, -MAX_WHEEL_VEL_MPS, MAX_WHEEL_VEL_MPS);
                }

                if ((cmd->flags & 0x02) && !(prev_flags & 0x02)) {
                    pcnt_unit_clear_count(pcnt_unit_l);
                    pcnt_unit_clear_count(pcnt_unit_r);
                    ctrl_l.prev_ticks = 0;
                    ctrl_r.prev_ticks = 0;
                    imu.continuous_yaw_rad = 0.0f;
                    imu.reanchor_yaw = true;
                }
                prev_flags = cmd->flags;
            }
        }
    }

    if (now - last_cmd_ms > 250) {
        target_vel_l = 0.0f;
        target_vel_r = 0.0f;
    }
}

void send_telemetry_to_rpi(uint32_t now, int32_t count_l, int32_t count_r) {
    TelemetryPacket pkt;
    pkt.timestamp_ms = now;
    pkt.enc_l = count_l;
    pkt.enc_r = count_r;
    pkt.qi = imu.qi; pkt.qj = imu.qj; pkt.qk = imu.qk; pkt.qr = imu.qr;
    pkt.gx = imu.gx; pkt.gy = imu.gy; pkt.gz = imu.gz;
    pkt.ax = imu.ax; pkt.ay = imu.ay; pkt.az = imu.az;
    pkt.imu_valid = imu_valid ? 1 : 0;
    pkt.crc8 = compute_crc8((uint8_t*)&pkt, sizeof(TelemetryPacket) - 1);

    Serial.write((uint8_t*)&pkt, sizeof(TelemetryPacket));
}

// ==========================================
// MAIN SETUP & 50 HZ CONTROL LOOP
// ==========================================
void setup() {
    Serial.begin(460800);
    delay(1000);

    pcnt_unit_r = setup_pcnt_unit(PIN_R_ENC_A, PIN_R_ENC_B);
    pcnt_unit_l = setup_pcnt_unit(PIN_L_ENC_A, PIN_L_ENC_B);

    connect_imu_until_ready();
    setup_motors();

    uint32_t now = millis();
    last_cmd_ms = now;
    last_control_ms = now;
}

void loop() {
    uint32_t now = millis();

    read_commands_from_rpi(now);
    poll_imu(now);

    if (now - last_control_ms >= 20) {
        float dt = (now - last_control_ms) * 0.001f;
        last_control_ms = now;

        int raw_l = 0, raw_r = 0;
        pcnt_unit_get_count(pcnt_unit_l, &raw_l);
        pcnt_unit_get_count(pcnt_unit_r, &raw_r);

        int32_t count_l = (int32_t)raw_l * ENC_L_SIGN;
        int32_t count_r = (int32_t)raw_r * ENC_R_SIGN;

        ctrl_l.update_velocity(count_l, dt);
        ctrl_r.update_velocity(count_r, dt);

        int pwm_l = ctrl_l.compute(target_vel_l, dt);
        int pwm_r = ctrl_r.compute(target_vel_r, dt);

        drive_motor(PIN_L_PWM, PWM_CH_L, PIN_L_DIR, pwm_l, MOTOR_L_INVERT);
        drive_motor(PIN_R_PWM, PWM_CH_R, PIN_R_DIR, pwm_r, MOTOR_R_INVERT);

        send_telemetry_to_rpi(now, count_l, count_r);
    }
}
