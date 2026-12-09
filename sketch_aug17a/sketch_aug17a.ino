#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <ArduinoJson.h>
#include <driver/gpio.h> 

// ==========================================
// 1. PINOUT CONFIGURATION (SAFE GPIOs)
// ==========================================
#define I2C_SDA      21 //ini harusnya di pin default esp32 khusus i2c
#define I2C_SCL      22 //ini harusnya di pin default esp32 khusus i2c
#define ITG3205_ADDR 0x68

const gpio_num_t PIN_ENC_L_B = GPIO_NUM_17;
const gpio_num_t PIN_ENC_R_B = GPIO_NUM_16;


const int PIN_AIN1 = 18;
const int PIN_AIN2 = 19;
const int PIN_PWMA = 4;    

const int PIN_BIN1 = 25;
const int PIN_BIN2 = 33;
const int PIN_PWMB = 32;
const int PIN_STBY = 26;

const int PIN_ENC_R_A = 23;
const int PIN_ENC_L_A = 27;

// ==========================================
// 2. SPESIFIKASI FISIK & PID
// ==========================================
const float WHEEL_DIAMETER  = 0.06;  // Meter (60 mm)
const float WHEEL_BASE      = 0.20;  // Meter (Jarak antar roda)
const float GEAR_RATIO      = 75.0;  // 1:75
const float CPR_ENCODER     = 13.0;  // Pulse per Revolution based on yfrobot datasheet
const float TICKS_PER_REV   = CPR_ENCODER * GEAR_RATIO; // 825 Ticks/Putaran

// Parameter PID Motor
float Kp = 2.0, Ki = 0.5, Kd = 0.05;

// ==========================================
// 3. VARIABEL GLOBAL
// ==========================================
volatile long ticks_left = 0;
volatile long ticks_right = 0;

Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);
float gyro_z_offset = 0.0;

unsigned long last_control_time = 0;

float target_rpm_l = 0.0;
float target_rpm_r = 0.0;
float err_sum_l = 0, last_err_l = 0;
float err_sum_r = 0, last_err_r = 0;


// ==========================================
// 4. INTERRUPT SERVICE ROUTINES (ISR)
// ==========================================
volatile unsigned long last_micros_l = 0;
volatile unsigned long last_micros_r = 0;

void IRAM_ATTR isrEncoderLeft() {
  unsigned long now = micros();
  // Filter software debounce (150 microsecond)
  if (now - last_micros_l > 150) {
    // Gunakan gpio_get_level() sebagai pengganti digitalRead()
    if (gpio_get_level(PIN_ENC_L_B) > 0) ticks_left++;
    else ticks_left--;
    last_micros_l = now;
  }
}

void IRAM_ATTR isrEncoderRight() {
  unsigned long now = micros();
  if (now - last_micros_r > 150) {
    if (gpio_get_level(PIN_ENC_R_B) > 0) ticks_right++;
    else ticks_right--;
    last_micros_r = now;
  }
}

// ==========================================
// 5. DRIVER MOTOR & PID
// ==========================================
void setMotorLeft(int pwm_speed) {
  pwm_speed = constrain(pwm_speed, -255, 255);
  if (pwm_speed > 0) {
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, pwm_speed);
  } else if (pwm_speed < 0) {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, HIGH);
    analogWrite(PIN_PWMB, abs(pwm_speed));
  } else {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, 0);
  }
}

void setMotorRight(int pwm_speed) {
  pwm_speed = constrain(pwm_speed, -255, 255);
  if (pwm_speed > 0) {
    // DIBALIK: Semula AIN1=HIGH, AIN2=LOW
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
    analogWrite(PIN_PWMA, pwm_speed);
  } else if (pwm_speed < 0) {
    // DIBALIK: Semula AIN1=LOW, AIN2=HIGH
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, abs(pwm_speed));
  } else {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, 0);
  }
}

int computePIDLeft(float target, float current) {
  if (target == 0) { err_sum_l = 0; last_err_l = 0; return 0; }
  
  float error = target - current;
  err_sum_l += error * 0.02;
  err_sum_l = constrain(err_sum_l, -150, 150);
  
  float d_err = (error - last_err_l) / 0.02;
  last_err_l = error;

  // Naikkan Kp sedikit agar lebih responsif (misal 3.5 - 4.5)
  float kp_fix = 4.0;
  float ki_fix = 0.5;
  float kd_fix = 0.1;

  int output = (int)(kp_fix * error + ki_fix * err_sum_l + kd_fix * d_err);

  // DEAD BAND OFFSET: Berikan PWM minimal (misal 60) saat output > 0
  int MIN_PWM = 60; // Sesuaikan angka ini sampai motor mulai responsif
  if (output > 0) output += MIN_PWM;
  else if (output < 0) output -= MIN_PWM;

  return constrain(output, -255, 255);
}

int computePIDRight(float target, float current) {
  if (target == 0) { 
    err_sum_r = 0; 
    last_err_r = 0;
    return 0; 
  }
  
  float error = target - current;
  err_sum_r += error * 0.02;
  err_sum_r = constrain(err_sum_r, -150, 150);
  
  float d_err = (error - last_err_r) / 0.02;
  last_err_r = error;

  float kp_fix = 4.0;
  float ki_fix = 0.5;
  float kd_fix = 0.1;

  int output = (int)(kp_fix * error + ki_fix * err_sum_r + kd_fix * d_err);

  if (output > 0) output += 40;
  else if (output < 0) output -= 40;

  return constrain(output, -255, 255);
}

// ==========================================
// 6. HELPER SENSOR GY-85
// ==========================================
void initITG3205() {
  Wire.beginTransmission(ITG3205_ADDR);
  Wire.write(0x16); Wire.write(0x18);
  Wire.endTransmission();
  Wire.beginTransmission(ITG3205_ADDR);
  Wire.write(0x3E); Wire.write(0x01);
  Wire.endTransmission();
}

float readGyroZ() {
  Wire.beginTransmission(ITG3205_ADDR);
  Wire.write(0x21);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)ITG3205_ADDR, (size_t)2, true);

  if (Wire.available() >= 2) {
    int16_t raw_z = (Wire.read() << 8) | Wire.read();
    float deg_per_sec = (float)raw_z / 14.375;
    return (deg_per_sec * (PI / 180.0)) - gyro_z_offset; // Fixed operator '-'
  }
  return 0.0;
}

// ==========================================
// 7. SETUP & INITIALIZATION
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== START DEBUG SYSTEM ===");

  Wire.setPins(I2C_SDA, I2C_SCL);
  Wire.begin();

  if (!accel.begin()) {
    Serial.println("[ERROR] ADXL345 tidak terdeteksi! Cek koneksi kabel I2C.");
  } else {
    Serial.println("[OK] ADXL345 Berhasil Ditemukan.");
    accel.setRange(ADXL345_RANGE_4_G);
  }

  initITG3205();

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, HIGH);

  pinMode(PIN_ENC_L_A, INPUT_PULLUP); pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP); pinMode(PIN_ENC_R_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncoderLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncoderRight, RISING);

  Serial.println("=== SETUP SELESAI, MEMULAI LOOP TEST ===");
}

// ==========================================
// 8. HELPER MONITOR & DEBUG LOG
// ==========================================
void stopRobot() {
  target_rpm_l = 0.0;
  target_rpm_r = 0.0;
  setMotorLeft(0);
  setMotorRight(0);
}

// Menjalankan PID control selama durasi tertentu & mencetak log sensor
void runDebugRoutine(float rpm_left, float rpm_right, int duration_ms) {
  target_rpm_l = rpm_left;
  target_rpm_r = rpm_right;

  unsigned long start_time = millis();
  while (millis() - start_time < (unsigned long)duration_ms) { // Fixed operator '-'
    unsigned long now = millis();
    
    if (now - last_control_time >= 20) {
      float dt = (now - last_control_time) / 1000.0;
      last_control_time = now;

      noInterrupts();
      long cur_ticks_l = ticks_left;
      long cur_ticks_r = ticks_right;
      interrupts();

      static long prev_ticks_l = 0, prev_ticks_r = 0;
      long d_ticks_l = cur_ticks_l - prev_ticks_l;
      long d_ticks_r = cur_ticks_r - prev_ticks_r;
      prev_ticks_l = cur_ticks_l;
      prev_ticks_r = cur_ticks_r;

      // Fixed operator '*'
      float current_rpm_l = ((float)d_ticks_l / TICKS_PER_REV) * (60.0 / dt);
      float current_rpm_r = ((float)d_ticks_r / TICKS_PER_REV) * (60.0 / dt);

      int pwm_l = computePIDLeft(target_rpm_l, current_rpm_l);
      int pwm_r = computePIDRight(target_rpm_r, current_rpm_r);

      setMotorLeft(pwm_l);
      setMotorRight(pwm_r);

      float gz = readGyroZ();

      Serial.print("Target RPM: "); Serial.print(target_rpm_l);
      Serial.print("\t| Active RPM [L/R]: ");
      Serial.print(current_rpm_l, 1); Serial.print(" / ");
      Serial.print(current_rpm_r, 1);
      Serial.print("\t| PWM [L/R]: ");
      Serial.print(pwm_l); Serial.print(" / ");
      Serial.print(pwm_r);
      Serial.print("\t| GyroZ: ");
      Serial.println(gz, 2);
    }
  }
}

// ==========================================
// 9. DEBUG LOOP (PENGUJIAN SIKLUS GERAKAN)
// ==========================================
void loop() {
  // // Target RPM yang diuji (misal 50 RPM)
  float TEST_RPM = 180.0;

  // 1. Maju Bersama (5 Detik)
  Serial.println("\n[Aksi] MAJU BERSAMA");
  runDebugRoutine(TEST_RPM, TEST_RPM, 5000);

  // 2. Berhenti (3 Detik)
  Serial.println("\n[Aksi] BERHENTI");
  stopRobot();
  delay(3000);

  // 3. Belok Kanan / Pivot Kanan (5 Detik)
  Serial.println("\n[Aksi] BELOK KANAN (Pivot)");
  runDebugRoutine(TEST_RPM, -TEST_RPM, 1000);

  // 4. Berhenti (3 Detik)
  Serial.println("\n[Aksi] BERHENTI");
  stopRobot();
  delay(3000);

  // 5. Belok Kiri / Pivot Kiri (5 Detik)
  Serial.println("\n[Aksi] BELOK KIRI (Pivot)");
  runDebugRoutine(-TEST_RPM, TEST_RPM, 1000);

  // 6. Berhenti (3 Detik)
  Serial.println("\n[Aksi] BERHENTI");
  stopRobot();
  delay(3000);

  // 7. Mundur Bersama (5 Detik)
  Serial.println("\n[Aksi] MUNDUR BERSAMA");
  runDebugRoutine(-TEST_RPM, -TEST_RPM, 1000);

  // 8. Berhenti (5 Detik sebelum mengulang siklus)
  Serial.println("\n[Aksi] BERHENTI (Selesai 1 Siklus Debug)");
  stopRobot();
  delay(5000);
}

// void loop() {
//   noInterrupts();
//   long left = ticks_left;
//   long right = ticks_right;
//   interrupts();

//   Serial.print("Encoder kiri: ");
//   Serial.print(left);
//   Serial.print(" | Encoder kanan: ");
//   Serial.println(right);

//   delay(500);
// }