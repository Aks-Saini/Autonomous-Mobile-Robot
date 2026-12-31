#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>

#define I2C_SDA      21
#define I2C_SCL      22
#define BNO08X_ADDR  0x4A
#define BNO08X_RST   16

Adafruit_BNO08x bno08x(BNO08X_RST);
sh2_SensorValue_t sensorValue;

float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;
float mx = 0, my = 0, mz = 0;
uint32_t event_count = 0;
uint32_t last_event_ms = 0;
uint32_t last_print = 0;

void pulseHardwareReset() {
    pinMode(BNO08X_RST, OUTPUT);
    digitalWrite(BNO08X_RST, HIGH);
    delay(10);
    digitalWrite(BNO08X_RST, LOW);
    delay(20);
    digitalWrite(BNO08X_RST, HIGH);
    delay(150); // Wait for BNO085 internal MCU to finish booting
}

void enableReports() {
    delay(100);
    bno08x.enableReport(SH2_ACCELEROMETER, 20000);
    bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 20000);
    bno08x.enableReport(SH2_MAGNETIC_FIELD_CALIBRATED, 20000);
}

void connectIMUUntilReady() {
    int attempt = 0;

    while (true) {
        attempt++;
        Serial.printf("[INFO] Connecting to BNO085 (Attempt %d)...\n", attempt);

        pulseHardwareReset();

        Wire.begin(I2C_SDA, I2C_SCL);
        Wire.setClock(100000);
        Wire.setTimeOut(100);

        if (bno08x.begin_I2C(BNO08X_ADDR, &Wire)) {
            Serial.printf("[PASS] BNO085 connected on attempt %d!\n", attempt);
            break;
        }

        Serial.println("[WARN] Handshake failed, retrying in 300 ms...");
        delay(300);

        // If 10 attempts fail, reboot ESP32 for a completely clean SH-2 state
        if (attempt >= 10) {
            Serial.println("[WARN] 10 attempts failed. Rebooting ESP32...");
            delay(200);
            ESP.restart();
        }
    }

    enableReports();
    last_event_ms = millis();
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n=== BNO085 RETRY-LOOP STREAM TEST ===");
    connectIMUUntilReady();
}

void loop() {
    if (bno08x.wasReset()) {
        Serial.println("[WARN] Sensor reset detected! Re-enabling reports...");
        enableReports();
        last_event_ms = millis();
    }

    while (bno08x.getSensorEvent(&sensorValue)) {
        event_count++;
        last_event_ms = millis();
        switch (sensorValue.sensorId) {
            case SH2_ACCELEROMETER:
                ax = sensorValue.un.accelerometer.x;
                ay = sensorValue.un.accelerometer.y;
                az = sensorValue.un.accelerometer.z;
                break;
            case SH2_GYROSCOPE_CALIBRATED:
                gx = sensorValue.un.gyroscope.x;
                gy = sensorValue.un.gyroscope.y;
                gz = sensorValue.un.gyroscope.z;
                break;
            case SH2_MAGNETIC_FIELD_CALIBRATED:
                mx = sensorValue.un.magneticField.x;
                my = sensorValue.un.magneticField.y;
                mz = sensorValue.un.magneticField.z;
                break;
        }
    }

    // Recover if stream pauses for > 1000 ms without calling begin_I2C() again
    if (millis() - last_event_ms > 1000) {
        Serial.println("[WARN] Stream stalled! Pulsing hardware RST...");
        bno08x.hardwareReset();
        delay(200);
        enableReports();
        last_event_ms = millis();
    }

    if (millis() - last_print >= 250) {
        last_print = millis();
        Serial.printf("Events:%5lu | ACC [X:%6.2f Y:%6.2f Z:%6.2f] | GYRO [X:%6.2f Y:%6.2f Z:%6.2f] | MAG [X:%6.1f Y:%6.1f Z:%6.1f]\n",
                      event_count, ax, ay, az, gx, gy, gz, mx, my, mz);
    }
}
