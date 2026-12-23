#include <Wire.h>
#include <math.h>

// =====================================================
// PIN DEFINITIONS
// =====================================================

#define ENA 5
#define IN1 3
#define IN2 4

#define IN3 7
#define IN4 8
#define ENB 6

// =====================================================
// MPU6050
// =====================================================

const int MPU_ADDR = 0x68;

int16_t AccX, AccY, AccZ;
int16_t GyroX, GyroY, GyroZ;

// =====================================================
// ANGLE / FILTER VARIABLES
// =====================================================

float currentAngle = 0.0;
float gyroRate = 0.0;

float accAngle = 0.0;
float filteredAccAngle = 0.0;

unsigned long prevTime = 0;

// =====================================================
// FILTER SETTINGS
// =====================================================

// Accelerometer low-pass filter
// Smaller value = smoother but slower
// Larger value = faster but noisier
float accAlpha = 0.08;

// Complementary filter
float gyroWeight = 0.98;
float accWeight = 0.02;

// =====================================================
// PID
// =====================================================

float Kp = 10.0;
float Ki = 430.0;
float Kd = 5.0;

float targetAngle = 0.0;

float error = 0.0;
float prevError = 0.0;
float integral = 0.0;

float pidOutput = 0.0;

// =====================================================
// DERIVATIVE FILTER
// =====================================================

float derivative = 0.0;
float filteredDerivative = 0.0;

// Derivative low-pass filter
float derivativeAlpha = 0.15;


// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  // MPU6050
  Wire.begin();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  delay(100);

  // Initialize timing
  prevTime = micros();

  // Initialize angle
  readMPU6050();

  accAngle = atan2(AccY, AccZ) * 180.0 / PI;

  filteredAccAngle = accAngle;
  currentAngle = accAngle;
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  // ===================================================
  // 1. CALCULATE DT
  // ===================================================

  unsigned long currentTime = micros();

  float dt = (currentTime - prevTime) / 1000000.0;

  prevTime = currentTime;

  // Protect against abnormal dt
  if (dt <= 0 || dt > 0.05) {
    dt = 0.005;
  }


  // ===================================================
  // 2. READ MPU6050
  // ===================================================

  readMPU6050();


  // ===================================================
  // 3. ACCELEROMETER ANGLE
  // ===================================================

  accAngle = atan2(AccY, AccZ) * 180.0 / PI;


  // ===================================================
  // 4. LOW-PASS FILTER ACCELEROMETER
  // ===================================================

  filteredAccAngle =
      (accAlpha * accAngle) +
      ((1.0 - accAlpha) * filteredAccAngle);


  // ===================================================
  // 5. GYROSCOPE
  // ===================================================

  gyroRate = GyroX / 131.0;


  // ===================================================
  // 6. COMPLEMENTARY FILTER
  // ===================================================

  currentAngle =
      gyroWeight * (currentAngle + gyroRate * dt) +
      accWeight * filteredAccAngle;


  // ===================================================
  // 7. PID ERROR
  // ===================================================

  error = currentAngle - targetAngle;


  // ===================================================
  // 8. INTEGRAL
  // ===================================================

  if (abs(error) < 30) {

    integral += error * dt;

    // Integral limit
    integral = constrain(integral, -20, 20);

  } else {

    integral = 0;
  }


  // ===================================================
  // 9. DERIVATIVE
  // ===================================================

  derivative = (error - prevError) / dt;

  prevError = error;


  // ===================================================
  // 10. FILTER DERIVATIVE
  // ===================================================

  filteredDerivative =
      derivativeAlpha * derivative +
      (1.0 - derivativeAlpha) * filteredDerivative;


  // ===================================================
  // 11. PID
  // ===================================================

  pidOutput =
      (Kp * error) +
      (Ki * integral) +
      (Kd * filteredDerivative);


  // ===================================================
  // 12. SAFETY
  // ===================================================

  if (abs(currentAngle) > 40) {

    stopMotors();

    integral = 0;
    filteredDerivative = 0;

  } else {

    driveMotors(pidOutput);
  }


  // ===================================================
  // DEBUG
  // ===================================================

  Serial.print("Angle: ");
  Serial.print(currentAngle);

  Serial.print(" | Acc: ");
  Serial.print(filteredAccAngle);

  Serial.print(" | Gyro: ");
  Serial.print(gyroRate);

  Serial.print(" | PID: ");
  Serial.println(pidOutput);


  delay(5);
}


// =====================================================
// MPU6050 READ
// =====================================================

void readMPU6050() {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x3B);

  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, 14, true);

  AccX = Wire.read() << 8 | Wire.read();
  AccY = Wire.read() << 8 | Wire.read();
  AccZ = Wire.read() << 8 | Wire.read();

  // Temperature
  Wire.read();
  Wire.read();

  GyroX = Wire.read() << 8 | Wire.read();
  GyroY = Wire.read() << 8 | Wire.read();
  GyroZ = Wire.read() << 8 | Wire.read();
}


// =====================================================
// MOTOR CONTROL
// =====================================================

void driveMotors(float output) {

  int pwm = constrain((int)abs(output), 0, 255);


  // Motor dead zone
  if (pwm < 40 && pwm > 0) {
    pwm = 40;
  }


  // Forward
  if (output > 0) {

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);

  }

  // Backward
  else {

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }


  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}


// =====================================================
// STOP MOTORS
// =====================================================

void stopMotors() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}