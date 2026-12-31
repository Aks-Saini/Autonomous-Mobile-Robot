#include <Arduino.h>

#define PIN_SCK   18  // IMU: scl
#define PIN_MISO  19  // IMU: sda
#define PIN_MOSI  23  // IMU: di
#define PIN_CS     5  // IMU: cs
#define PIN_INT   17  // IMU: int
#define PIN_RST   16  // IMU: rst

uint8_t softSpiTransferMode3(uint8_t txByte) {
    uint8_t rxByte = 0;
    for (int bit = 7; bit >= 0; bit--) {
        digitalWrite(PIN_SCK, LOW);
        digitalWrite(PIN_MOSI, (txByte >> bit) & 0x01);
        delayMicroseconds(10);

        digitalWrite(PIN_SCK, HIGH);
        delayMicroseconds(10);
        if (digitalRead(PIN_MISO)) {
            rxByte |= (1 << bit);
        }
    }
    return rxByte;
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== BNO085 NATIVE PIN & BIT-BANG TEST ===");

    pinMode(PIN_CS, OUTPUT);
    digitalWrite(PIN_CS, HIGH);
    pinMode(PIN_INT, INPUT_PULLUP);

    // Hardware reset BNO085
    pinMode(PIN_RST, OUTPUT);
    digitalWrite(PIN_RST, HIGH);
    delay(10);
    digitalWrite(PIN_RST, LOW);
    delay(20);
    digitalWrite(PIN_RST, HIGH);

    uint32_t t0 = millis();
    while (digitalRead(PIN_INT) == HIGH && (millis() - t0 < 500)) {
        delay(1);
    }
    Serial.printf("[CHECK] INT (GPIO 17):         %s\n",
                  digitalRead(PIN_INT) == LOW ? "PASS (LOW - packet ready)" : "FAIL (stayed HIGH)");

    // 1. Check if GPIO 18 (scl) sees the IMU's onboard 10k pull-up
    pinMode(PIN_SCK, INPUT_PULLDOWN);
    delay(2);
    Serial.printf("[CHECK] scl (GPIO 18) pull-up: %s\n",
                  digitalRead(PIN_SCK) == HIGH ? "PASS (connected)" : "OPEN / BROKEN WIRE");

    // 2. Check GPIO 19 (sda) state with CS HIGH
    pinMode(PIN_MISO, INPUT);
    delay(2);
    Serial.printf("[CHECK] sda (GPIO 19) CS=HIGH: %s\n",
                  digitalRead(PIN_MISO) == HIGH ? "HIGH (pull-up present)" : "LOW (shorted or swapped with di)");

    // Prepare SPI Mode 3 idle state (SCK HIGH before CS drops LOW)
    pinMode(PIN_SCK, OUTPUT);
    digitalWrite(PIN_SCK, HIGH);
    pinMode(PIN_MOSI, OUTPUT);
    digitalWrite(PIN_MOSI, LOW);

    // 3. Pull CS LOW and check if BNO085 drives sda (GPIO 19)
    digitalWrite(PIN_CS, LOW);
    delayMicroseconds(20);
    Serial.printf("[CHECK] sda (GPIO 19) CS=LOW:  %s\n",
                  digitalRead(PIN_MISO) == LOW ? "LOW (BNO085 driving Bit 7!)" : "HIGH (CS not reaching IMU)");

    // 4. Clock 16 bytes sending 0xAA (detects if sda and di are swapped)
    uint8_t rx[16];
    for (int i = 0; i < 16; i++) {
        rx[i] = softSpiTransferMode3(0xAA);
    }
    digitalWrite(PIN_CS, HIGH);

    delay(5);
    Serial.printf("[CHECK] INT after clock:       %s\n",
                  digitalRead(PIN_INT) == HIGH ? "HIGH (CLEARED!)" : "LOW (still waiting)");

    Serial.print("Bit-bang RX (16 bytes): ");
    for (int i = 0; i < 16; i++) {
        Serial.printf("%02X ", rx[i]);
    }
    Serial.println();
}

void loop() {
    delay(1000);
}
