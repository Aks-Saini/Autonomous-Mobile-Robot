#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include "driver/pulse_cnt.h"

// ==========================================
// PIN CONFIGURATION
// ==========================================
// Right Encoder (Input-only pins: ensure external pull-ups if open-collector)
#define PIN_R_ENC_A     35
#define PIN_R_ENC_B     34

// Left Encoder
#define PIN_L_ENC_A     33
#define PIN_L_ENC_B     32

// BNO08x I2C & Reset
#define I2C_SDA         19
#define I2C_SCL         18
#define BNO08X_ADDR     0x4A
#define BNO08X_RST      16

pcnt_unit_handle_t pcnt_unit_r = NULL;
pcnt_unit_handle_t pcnt_unit_l = NULL;

Adafruit_BNO08x bno08x(BNO08X_RST);
sh2_SensorValue_t sensorValue;

struct IMUState {
    float qi = 0.0f, qj = 0.0f, qk = 0.0f, qr = 1.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float continuous_yaw_deg = 0.0f;
    float yaw_offset_deg = 0.0f;
    bool reanchor_yaw = false;
    uint32_t event_count = 0;
    uint32_t last_event_ms = 0;
    bool initialized = false;
} imu;

uint32_t last_imu_poll_ms = 0;
uint32_t last_print_time = 0;

float wrap_deg_180(float angle) {
    while (angle > 180.0f)  angle -= 360.0f;
    while (angle <= -180.0f) angle += 360.0f;
    return angle;
}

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
// BNO085 HARDWARE RESET & CONNECTION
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
    // Game Rotation Vector (Gyro + Accel only): immune to motor magnetic interference
    bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 20000); // 50 Hz
    delay(20);
    bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 20000); // 50 Hz
    delay(20);
    bno08x.enableReport(SH2_ACCELEROMETER, 20000);        // 50 Hz
    delay(20);
}

void connect_imu_until_ready() {
    int attempt = 0;

    while (true) {
        attempt++;
        Serial.printf("[INFO] Connecting to BNO085 (Attempt %d)...\n", attempt);

        pulse_hardware_reset();

        Wire.begin(I2C_SDA, I2C_SCL);
        Wire.setClock(100000);
        Wire.setTimeOut(100);

        if (bno08x.begin_I2C(BNO08X_ADDR, &Wire)) {
            Serial.printf("[PASS] BNO085 connected on attempt %d (SDA:%d, SCL:%d, Addr:0x%02X)\n",
                          attempt, I2C_SDA, I2C_SCL, BNO08X_ADDR);
            break;
        }

        Serial.println("[WARN] Handshake failed, retrying in 300 ms...");
        delay(300);

        if (attempt >= 10) {
            Serial.println("[WARN] 10 attempts failed. Rebooting ESP32...");
            delay(200);
            ESP.restart();
        }
    }

    // Clear initial boot reset flag before enabling reports so loop() doesn't re-trigger immediately
    bno08x.wasReset();
    enable_imu_reports();
    imu.initialized = true;
    imu.last_event_ms = millis();
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n==========================================");
    Serial.println("   AMR IMU + DUAL ENCODER TEST CONSOLE    ");
    Serial.println("==========================================");

    // 1. Initialize Encoders
    pcnt_unit_r = setup_pcnt_unit(PIN_R_ENC_A, PIN_R_ENC_B);
    pcnt_unit_l = setup_pcnt_unit(PIN_L_ENC_A, PIN_L_ENC_B);
    Serial.printf("[OK] Encoders initialized -> Right: (%d,%d) | Left: (%d,%d)\n",
                  PIN_R_ENC_A, PIN_R_ENC_B, PIN_L_ENC_A, PIN_L_ENC_B);

    // 2. Initialize BNO085 IMU
    connect_imu_until_ready();

    Serial.println("Send 'r' in Serial Monitor to reset encoder counts & Yaw to 0.\n");
    last_print_time = millis();
}

void loop() {
    uint32_t now = millis();

    // Reset encoders & zero yaw on 'r' command
    if (Serial.available()) {
        char cmd = Serial.read();
        if (cmd == 'r' || cmd == 'R') {
            pcnt_unit_clear_count(pcnt_unit_r);
            pcnt_unit_clear_count(pcnt_unit_l);
            imu.continuous_yaw_deg = 0.0f;
            imu.reanchor_yaw = true;
            Serial.println("\n>>> ENCODERS & YAW RESET TO 0 <<<\n");
        }
    }

    // Poll IMU every 5 ms (200 Hz) to prevent I2C bus saturation & clock-stretch desync
    if (imu.initialized && (now - last_imu_poll_ms >= 5)) {
        last_imu_poll_ms = now;

        if (bno08x.wasReset()) {
            Serial.println("[WARN] Sensor reset detected! Re-enabling reports...");
            imu.reanchor_yaw = true;
            enable_imu_reports();
            imu.last_event_ms = millis();
        }

        while (bno08x.getSensorEvent(&sensorValue)) {
            imu.event_count++;
            imu.last_event_ms = millis();

            switch (sensorValue.sensorId) {
                case SH2_GAME_ROTATION_VECTOR: {
                    imu.qi = sensorValue.un.gameRotationVector.i;
                    imu.qj = sensorValue.un.gameRotationVector.j;
                    imu.qk = sensorValue.un.gameRotationVector.k;
                    imu.qr = sensorValue.un.gameRotationVector.real;

                    float siny_cosp = 2.0f * (imu.qr * imu.qk + imu.qi * imu.qj);
                    float cosy_cosp = 1.0f - 2.0f * (imu.qj * imu.qj + imu.qk * imu.qk);
                    float raw_yaw_deg = atan2(siny_cosp, cosy_cosp) * 180.0f / PI;

                    // Absorb any post-reset heading offset so Yaw never jumps
                    if (imu.reanchor_yaw) {
                        imu.yaw_offset_deg = imu.continuous_yaw_deg - raw_yaw_deg;
                        imu.reanchor_yaw = false;
                    }
                    imu.continuous_yaw_deg = wrap_deg_180(raw_yaw_deg + imu.yaw_offset_deg);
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

        // Recover if IMU stream stalls for > 1000 ms without resetting encoder counts
        if (millis() - imu.last_event_ms > 1000) {
            Serial.println("[WARN] IMU stream stalled! Resetting I2C & BNO085...");
            imu.reanchor_yaw = true;
            pulse_hardware_reset();
            Wire.begin(I2C_SDA, I2C_SCL);
            Wire.setClock(100000);
            Wire.setTimeOut(100);
            bno08x.wasReset();
            enable_imu_reports();
            imu.last_event_ms = millis();
        }
    }

    // Print human-readable dashboard every 250 ms (4 Hz)
    if (now - last_print_time >= 250) {
        last_print_time = now;

        int count_l = 0;
        int count_r = 0;
        pcnt_unit_get_count(pcnt_unit_l, &count_l);
        pcnt_unit_get_count(pcnt_unit_r, &count_r);

        Serial.printf("ENC [L: %6d | R: %6d]  ||  IMU (Ev:%5lu) -> Yaw: %6.1f deg | GyroZ: %5.2f rad/s | AccelZ: %5.2f m/s2\n",
                      count_l, count_r, imu.event_count, imu.continuous_yaw_deg, imu.gz, imu.az);
    }
}
