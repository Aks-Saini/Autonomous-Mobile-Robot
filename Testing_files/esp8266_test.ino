#include <Arduino.h>

// ==========================================
// ROBOT KINEMATICS & CALIBRATION (Matches ESP32)
// ==========================================
constexpr float WHEEL_DIAMETER_M = 0.100f;   // 100 mm
constexpr float TICKS_PER_REV    = 540.0f;   // 540 quadrature ticks per wheel rev
constexpr float TRACK_WIDTH_M    = 0.380f;   // 380 mm between wheel centers
constexpr float METERS_PER_TICK  = (PI * WHEEL_DIAMETER_M) / TICKS_PER_REV;
constexpr float TICKS_PER_METER  = TICKS_PER_REV / (PI * WHEEL_DIAMETER_M);

constexpr float MAX_WHEEL_VEL_MPS = 1.20f;
constexpr float MOTOR_TAU_S       = 0.030f;  // 30 ms first-order motor lag for realistic response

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
// SIMULATED ROBOT STATE
// ==========================================
struct SimulatedRobot {
    // Wheel velocities & high-precision tick accumulators
    float  vel_l      = 0.0f;
    float  vel_r      = 0.0f;
    double sim_ticks_l = 0.0;
    double sim_ticks_r = 0.0;

    // Perfect IMU state
    float yaw_rad = 0.0f;
    float qi = 0.0f, qj = 0.0f, qk = 0.0f, qr = 1.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    float ax = 0.0f, ay = 0.0f, az = 9.80665f;

    void reset_odometry() {
        sim_ticks_l = 0.0;
        sim_ticks_r = 0.0;
        yaw_rad     = 0.0f;
        qi = 0.0f;
        qj = 0.0f;
        qk = 0.0f;
        qr = 1.0f;
    }

    void step(float cmd_l, float cmd_r, float dt) {
        // First-order velocity tracking
        float alpha = dt / (MOTOR_TAU_S + dt);
        vel_l += alpha * (cmd_l - vel_l);
        vel_r += alpha * (cmd_r - vel_r);

        if (fabsf(cmd_l) < 0.001f && fabsf(vel_l) < 0.001f) vel_l = 0.0f;
        if (fabsf(cmd_r) < 0.001f && fabsf(vel_r) < 0.001f) vel_r = 0.0f;

        // Integrate encoder ticks (540 ticks/rev)
        sim_ticks_l += (double)(vel_l * dt) * (double)TICKS_PER_METER;
        sim_ticks_r += (double)(vel_r * dt) * (double)TICKS_PER_METER;

        // Differential-drive angular velocity (rad/s)
        gz = (vel_r - vel_l) / TRACK_WIDTH_M;
        gx = 0.0f;
        gy = 0.0f;

        // Integrate yaw and wrap to [-pi, pi]
        yaw_rad += gz * dt;
        yaw_rad = atan2f(sinf(yaw_rad), cosf(yaw_rad));

        // Pure Z-axis rotation quaternion
        float half_yaw = yaw_rad * 0.5f;
        qr = cosf(half_yaw);
        qi = 0.0f;
        qj = 0.0f;
        qk = sinf(half_yaw);

        // Ideal level accelerometer (includes +1g on Z like BNO085 SH2_ACCELEROMETER)
        ax = 0.0f;
        ay = 0.0f;
        az = 9.80665f;
    }
} sim;

float target_vel_l = 0.0f;
float target_vel_r = 0.0f;
uint32_t last_cmd_ms = 0;
uint32_t last_control_ms = 0;
bool led_state = false;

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

                // Toggle NodeMCU onboard LED (active LOW) on valid RX
                led_state = !led_state;
                digitalWrite(LED_BUILTIN, led_state ? LOW : HIGH);

                if (cmd->flags & 0x01) {
                    target_vel_l = 0.0f;
                    target_vel_r = 0.0f;
                } else {
                    target_vel_l = constrain(cmd->target_vel_l, -MAX_WHEEL_VEL_MPS, MAX_WHEEL_VEL_MPS);
                    target_vel_r = constrain(cmd->target_vel_r, -MAX_WHEEL_VEL_MPS, MAX_WHEEL_VEL_MPS);
                }

                if ((cmd->flags & 0x02) && !(prev_flags & 0x02)) {
                    sim.reset_odometry();
                }
                prev_flags = cmd->flags;
            }
        }
    }

    // 250 ms command timeout watchdog
    if (now - last_cmd_ms > 250) {
        target_vel_l = 0.0f;
        target_vel_r = 0.0f;
        digitalWrite(LED_BUILTIN, HIGH); // LED off when no active commands
    }
}

void send_telemetry_to_rpi(uint32_t now) {
    TelemetryPacket pkt;
    pkt.timestamp_ms = now;
    pkt.enc_l = (int32_t)llround(sim.sim_ticks_l);
    pkt.enc_r = (int32_t)llround(sim.sim_ticks_r);
    pkt.qi = sim.qi;
    pkt.qj = sim.qj;
    pkt.qk = sim.qk;
    pkt.qr = sim.qr;
    pkt.gx = sim.gx;
    pkt.gy = sim.gy;
    pkt.gz = sim.gz;
    pkt.ax = sim.ax;
    pkt.ay = sim.ay;
    pkt.az = sim.az;
    pkt.imu_valid = 1;
    pkt.crc8 = compute_crc8((uint8_t*)&pkt, sizeof(TelemetryPacket) - 1);

    Serial.write((uint8_t*)&pkt, sizeof(TelemetryPacket));
}

// ==========================================
// MAIN SETUP & 50 HZ SIMULATION LOOP
// ==========================================
void setup() {
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH); // Active-LOW LED off initially

    Serial.begin(460800);
    delay(500);

    uint32_t now = millis();
    last_cmd_ms = now;
    last_control_ms = now;
}

void loop() {
    uint32_t now = millis();

    read_commands_from_rpi(now);

    if (now - last_control_ms >= 20) { // 50 Hz loop
        float dt = (now - last_control_ms) * 0.001f;
        last_control_ms = now;

        sim.step(target_vel_l, target_vel_r, dt);
        send_telemetry_to_rpi(now);
    }
}
