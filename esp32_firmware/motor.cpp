#include "motor.h"
#include "config.h"

static void setMotor(int pwm, int pin1, int pin2, int pwm_pin,
                     bool invert_direction) {
  pwm = constrain(pwm, -255, 255);

  if (invert_direction) {
    pwm = -pwm;
  }

  if (pwm > 0) {
    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);
  } else if (pwm < 0) {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);
  } else {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
  }

  analogWrite(pwm_pin, abs(pwm));
}

void motorBegin() {
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMA, OUTPUT);

  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT);

  pinMode(PIN_STBY, OUTPUT);

  digitalWrite(PIN_STBY, HIGH);

  motorStop();
}

void motorSetLeft(int pwm) {
  setMotor(pwm, PIN_BIN1, PIN_BIN2, PIN_PWMB, false);
}

void motorSetRight(int pwm) {
  setMotor(pwm, PIN_AIN1, PIN_AIN2, PIN_PWMA, true);
}

void motorStop() {
  motorSetLeft(0);
  motorSetRight(0);
}
