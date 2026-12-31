#include <Arduino.h>

// ==========================================
// PIN CONFIGURATION (1 PWM + 1 DIR per motor)
// ==========================================
// Right Motor
#define PIN_R_PWM       27  // Speed (PWM)
#define PIN_R_DIR       14  // Direction (HIGH/LOW)

// Left Motor
#define PIN_L_PWM       25  // Speed (PWM)
#define PIN_L_DIR       26  // Direction (HIGH/LOW)

// ==========================================
// PWM CONFIGURATION (LEDC for ESP32 Core v3)
// ==========================================
#define PWM_FREQ        20000 // 20 kHz ultrasonic (eliminates coil whine)
#define PWM_RESOLUTION  8     // 8-bit resolution (0 - 255)

// Watchdog: Stop motors if serial drops or freezes
uint32_t last_cmd_time = 0;
const uint32_t WATCHDOG_TIMEOUT_MS = 500;

void set_motor(int pwm_pin, int dir_pin, float speed) {
    int pwm_val = constrain((int)abs(speed), 0, 255);

    if (speed > 0.0f) {
        digitalWrite(dir_pin, HIGH);
        ledcWrite(pwm_pin, pwm_val);
    } else if (speed < 0.0f) {
        digitalWrite(dir_pin, LOW);
        ledcWrite(pwm_pin, pwm_val);
    } else {
        digitalWrite(dir_pin, LOW);
        ledcWrite(pwm_pin, 0);
    }
}

void setup() {
    Serial.begin(115200);

    // Direction pins
    pinMode(PIN_R_DIR, OUTPUT);
    pinMode(PIN_L_DIR, OUTPUT);
    digitalWrite(PIN_R_DIR, LOW);
    digitalWrite(PIN_L_DIR, LOW);

    // Modern ESP32 Core v3 LEDC setup
    ledcAttach(PIN_R_PWM, PWM_FREQ, PWM_RESOLUTION);
    ledcAttach(PIN_L_PWM, PWM_FREQ, PWM_RESOLUTION);
    ledcWrite(PIN_R_PWM, 0);
    ledcWrite(PIN_L_PWM, 0);

    last_cmd_time = millis();
}

void loop() {
    // 1. Parse incoming serial line: <l_speed>,<r_speed>\n
    static char buffer[32];
    static size_t buf_idx = 0;

    while (Serial.available()) {
        char c = Serial.read();

        if (c == '\n') {
            buffer[buf_idx] = '\0';

            float l_speed = 0.0f;
            float r_speed = 0.0f;

            // Extract values separated by comma
            if (sscanf(buffer, "%f,%f", &l_speed, &r_speed) == 2) {
                set_motor(PIN_L_PWM, PIN_L_DIR, l_speed);
                set_motor(PIN_R_PWM, PIN_R_DIR, r_speed);
                last_cmd_time = millis();
            }

            buf_idx = 0; // Reset buffer
        } else if (c != '\r' && buf_idx < sizeof(buffer) - 1) {
            buffer[buf_idx++] = c;
        }
    }

    // 2. Safety Watchdog: Shut down motors if Raspberry Pi stops sending packets
    if (millis() - last_cmd_time > WATCHDOG_TIMEOUT_MS) {
        set_motor(PIN_L_PWM, PIN_L_DIR, 0);
        set_motor(PIN_R_PWM, PIN_R_DIR, 0);
    }
}
