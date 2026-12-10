#include <Arduino.h>

#include "motor.h"
#include "encoder.h"
#include "firmware_runtime.h"

void setup() {
    Serial.begin(115200);

    motorBegin();
    encoderBegin();

    firmwareRuntimeBegin();

    Serial.println("ESP32 robot controller ready.");
}

void loop() {
    firmwareRuntimeUpdate();
}
