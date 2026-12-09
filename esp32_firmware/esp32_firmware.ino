#include <Arduino.h>

#include "config.h"
#include "encoder.h"
#include "motor.h"

uint32_t last_control_time = 0;
uint32_t last_log_time = 0;

void setup() {
    Serial.begin(115200);

    delay(500);

    Serial.println();
    Serial.println("=== ESP32 ROBOT CONTROLLER ===");

    motorBegin();
    encoderBegin();

    Serial.println("[OK] Motor initialized");
    Serial.println("[OK] Encoder initialized");

    Serial.printf(
        "[INFO] Ticks per wheel revolution: %.0f\n",
        TICKS_PER_REV
    );

    motorStop();

    last_control_time = millis();
    last_log_time = millis();

    Serial.println("[READY] Putar roda secara manual untuk test encoder.");
}

void loop() {
    uint32_t now = millis();

    if (now - last_control_time >= CONTROL_INTERVAL_MS) {
        float dt = (now - last_control_time) / 1000.0f;

        last_control_time = now;

        WheelSpeed speed = encoderUpdate(dt);

        if (now - last_log_time >= 200) {
            last_log_time = now;

            Serial.printf(
                "Ticks [L/R]: %ld / %ld | "
                "RPM [L/R]: %.2f / %.2f | "
                "Rad/s [L/R]: %.3f / %.3f\n",

                (long)encoderGetLeftTicks(),
                (long)encoderGetRightTicks(),

                speed.left_rpm,
                speed.right_rpm,

                speed.left_rad_s,
                speed.right_rad_s
            );
        }
    }
}
