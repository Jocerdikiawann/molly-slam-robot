
#include "encoder.h"
#include "config.h"

#include <driver/gpio.h>

// Tick encoder
static volatile int32_t ticks_left = 0;
static volatile int32_t ticks_right = 0;

// Debounce timestamp
static volatile uint32_t last_micros_l = 0;
static volatile uint32_t last_micros_r = 0;

// untuk akses data ISR
static portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;

// Previous tick snapshot
static int32_t previous_ticks_l = 0;
static int32_t previous_ticks_r = 0;

// ISR kiri
void IRAM_ATTR isrEncoderLeft() {
  uint32_t now = micros();

  portENTER_CRITICAL_ISR(&encoder_mux);

  if (now - last_micros_l > 150) {
    if (gpio_get_level((gpio_num_t)PIN_ENC_L_B)) {
      ticks_left++;
    } else {
      ticks_left--;
    }

    last_micros_l = now;
  }

  portEXIT_CRITICAL_ISR(&encoder_mux);
}

// ISR kanan
void IRAM_ATTR isrEncoderRight() {
  uint32_t now = micros();

  portENTER_CRITICAL_ISR(&encoder_mux);

  if (now - last_micros_r > 150) {
    if (gpio_get_level((gpio_num_t)PIN_ENC_R_B)) {
      ticks_right++;
    } else {
      ticks_right--;
    }

    last_micros_r = now;
  }

  portEXIT_CRITICAL_ISR(&encoder_mux);
}

void encoderBegin() {
  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);

  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncoderLeft, RISING);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncoderRight, RISING);
}

WheelSpeed encoderUpdate(float dt) {
  WheelSpeed result{};

  if (dt <= 0.0f) {
    return result;
  }

  int32_t current_l;
  int32_t current_r;

  // take snapshot tick dengan aman
  portENTER_CRITICAL(&encoder_mux);

  current_l = ticks_left;
  current_r = ticks_right;

  portEXIT_CRITICAL(&encoder_mux);

  int32_t delta_l = current_l - previous_ticks_l;
  int32_t delta_r = current_r - previous_ticks_r;

  previous_ticks_l = current_l;
  previous_ticks_r = current_r;

  // Tick to RPM
  result.left_rpm = (delta_l / TICKS_PER_REV) * (60.0f / dt);

  result.right_rpm = (delta_r / TICKS_PER_REV) * (60.0f / dt);

  // RPM to rad/s
  constexpr float RPM_TO_RAD_S = 2.0f * PI / 60.0f;

  result.left_rad_s = result.left_rpm * RPM_TO_RAD_S;

  result.right_rad_s = result.right_rpm * RPM_TO_RAD_S;

  return result;
}

int32_t encoderGetLeftTicks() {
  portENTER_CRITICAL(&encoder_mux);
  int32_t result = ticks_left;
  portEXIT_CRITICAL(&encoder_mux);

  return result;
}

int32_t encoderGetRightTicks() {
  portENTER_CRITICAL(&encoder_mux);
  int32_t result = ticks_right;
  portEXIT_CRITICAL(&encoder_mux);

  return result;
}
