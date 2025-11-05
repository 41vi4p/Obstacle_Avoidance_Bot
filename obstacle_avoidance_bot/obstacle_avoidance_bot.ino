// Obstacle avoidance sketch for ESP32
// - 1 ultrasonic sensor (HC-SR04)
// - 2 IR modules (front and back)
// - Motor driver with simple direction pins (no PWM / speed control)
//
// Pin assumptions and wiring:
// - HC-SR04 TRIG -> TRIG_PIN
// - HC-SR04 ECHO -> ECHO_PIN
// - Front IR digital output -> FRONT_IR_PIN
// - Back IR digital output -> BACK_IR_PIN
// - Left motor driver IN1/IN2 -> LM_IN1_PIN, LM_IN2_PIN
// - Right motor driver IN1/IN2 -> RM_IN1_PIN, RM_IN2_PIN
//
// NOTE: Many IR obstacle sensors are active LOW when they see an obstacle.
// If your sensors behave oppositely, change FRONT_IR_ACTIVE_LOW / BACK_IR_ACTIVE_LOW.

#include <Arduino.h>

// Detect ESP32 platform for LEDC support
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
#define USE_ESP32_LEDC 1
#else
#define USE_ESP32_LEDC 0
#endif



// --- Pin configuration (change to match your wiring) ---
// Ultrasonic
const int TRIG_PIN = 25; // GPIO for TRIG
const int ECHO_PIN = 26; // GPIO for ECHO

// IR sensors
const int FRONT_IR_PIN = 15; // front-facing IR sensor digital pin
const int BACK_IR_PIN  = 5; // rear-facing IR sensor digital pin
const bool FRONT_IR_ACTIVE_LOW = true; // true if IR outputs LOW when obstacle detected
const bool BACK_IR_ACTIVE_LOW  = true;

// Motor driver pins (no PWM)
// Left motor
const int LM_IN1_PIN = 13;
const int LM_IN2_PIN = 12;
// Right motor
const int RM_IN1_PIN = 14;
const int RM_IN2_PIN = 27;

// Motor EN (enable) pins - PWM for speed control (user provided: EN pins on GPIO 18 and 19)
const int LEFT_EN_PIN = 18;  // EN pin for left motor (PWM)
const int RIGHT_EN_PIN = 19; // EN pin for right motor (PWM)

// PWM (ledc) configuration for ESP32
const int LEFT_PWM_CHANNEL = 0;
const int RIGHT_PWM_CHANNEL = 1;
const int PWM_FREQ = 2000; // Hz
const int PWM_RESOLUTION = 8; // bits (0-255)

// Default speed (0-255)
uint8_t MOTOR_SPEED = 200;

// PWM abstraction helpers
void setupPWM() {
#if USE_ESP32_LEDC
  // ESP32 Arduino 3.x uses ledcAttach(pin, freq, resolution) which returns a channel
  // We'll just call ledcAttach for each pin and ignore the return value since we use the pin directly
  ledcAttach(LEFT_EN_PIN, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(RIGHT_EN_PIN, PWM_FREQ, PWM_RESOLUTION);
#else
  // On non-ESP32 platforms we'll use analogWrite on the EN pins
  pinMode(LEFT_EN_PIN, OUTPUT);
  pinMode(RIGHT_EN_PIN, OUTPUT);
#endif
}

void setMotorPWM(int channel, int pin, uint8_t value) {
#if USE_ESP32_LEDC
  // ESP32 Arduino 3.x ledcWrite uses the pin directly (not channel)
  ledcWrite(pin, value);
#else
  analogWrite(pin, value);
#endif
}

// Behavior tuning
const unsigned long ULTRASONIC_TIMEOUT_US = 30000; // 30 ms timeout for pulseIn
const int DISTANCE_THRESHOLD_CM = 20; // if object closer than this, consider it an obstacle
const unsigned long BACKUP_TIME_MS = 400; // how long to back up when avoiding
const unsigned long TURN_TIME_MS = 450;   // how long to turn when avoiding

// Helpers
void stopMotors() {
  digitalWrite(LM_IN1_PIN, LOW);
  digitalWrite(LM_IN2_PIN, LOW);
  digitalWrite(RM_IN1_PIN, LOW);
  digitalWrite(RM_IN2_PIN, LOW);
  // disable PWM to stop
  setMotorPWM(LEFT_PWM_CHANNEL, LEFT_EN_PIN, 0);
  setMotorPWM(RIGHT_PWM_CHANNEL, RIGHT_EN_PIN, 0);
}

void forwardMotors() {
  // Left forward, Right forward
  digitalWrite(LM_IN1_PIN, HIGH);
  digitalWrite(LM_IN2_PIN, LOW);
  digitalWrite(RM_IN1_PIN, HIGH);
  digitalWrite(RM_IN2_PIN, LOW);
  // set PWM speed on EN pins
  setMotorPWM(LEFT_PWM_CHANNEL, LEFT_EN_PIN, MOTOR_SPEED);
  setMotorPWM(RIGHT_PWM_CHANNEL, RIGHT_EN_PIN, MOTOR_SPEED);
}

void backwardMotors() {
  // Left backward, Right backward
  digitalWrite(LM_IN1_PIN, LOW);
  digitalWrite(LM_IN2_PIN, HIGH);
  digitalWrite(RM_IN1_PIN, LOW);
  digitalWrite(RM_IN2_PIN, HIGH);
  // set PWM speed on EN pins
  setMotorPWM(LEFT_PWM_CHANNEL, LEFT_EN_PIN, MOTOR_SPEED);
  setMotorPWM(RIGHT_PWM_CHANNEL, RIGHT_EN_PIN, MOTOR_SPEED);
}

void turnLeftMotors() {
  // Left backward, Right forward -> spin left
  digitalWrite(LM_IN1_PIN, LOW);
  digitalWrite(LM_IN2_PIN, HIGH);
  digitalWrite(RM_IN1_PIN, HIGH);
  digitalWrite(RM_IN2_PIN, LOW);
  // spin with PWM
  setMotorPWM(LEFT_PWM_CHANNEL, LEFT_EN_PIN, MOTOR_SPEED);
  setMotorPWM(RIGHT_PWM_CHANNEL, RIGHT_EN_PIN, MOTOR_SPEED);
}

void turnRightMotors() {
  // Left forward, Right backward -> spin right
  digitalWrite(LM_IN1_PIN, HIGH);
  digitalWrite(LM_IN2_PIN, LOW);
  digitalWrite(RM_IN1_PIN, LOW);
  digitalWrite(RM_IN2_PIN, HIGH);
  // spin with PWM
  setMotorPWM(LEFT_PWM_CHANNEL, LEFT_EN_PIN, MOTOR_SPEED);
  setMotorPWM(RIGHT_PWM_CHANNEL, RIGHT_EN_PIN, MOTOR_SPEED);
}

// Read IR sensor and return true when obstacle detected
bool irDetected(int pin, bool activeLow) {
  int val = digitalRead(pin);
  return activeLow ? (val == LOW) : (val == HIGH);
}

// Measure distance in cm using HC-SR04
long readUltrasonicCM() {
  // Ensure trigger low
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  // Send a 10us pulse to trigger
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Read echo pulse width
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT_US);
  if (duration == 0) {
    // timeout: no echo
    return -1;
  }
  long distanceCm = duration / 58; // approximate conversion for HC-SR04
  return distanceCm;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) { }
  Serial.println("ESP32 Obstacle Avoidance bot starting...");

  // Pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(FRONT_IR_PIN, INPUT_PULLUP);
  pinMode(BACK_IR_PIN, INPUT_PULLUP);

  pinMode(LM_IN1_PIN, OUTPUT);
  pinMode(LM_IN2_PIN, OUTPUT);
  pinMode(RM_IN1_PIN, OUTPUT);
  pinMode(RM_IN2_PIN, OUTPUT);

  // EN pins / PWM setup
  setupPWM();

  // ensure motors are stopped
  setMotorPWM(LEFT_PWM_CHANNEL, LEFT_EN_PIN, 0);
  setMotorPWM(RIGHT_PWM_CHANNEL, RIGHT_EN_PIN, 0);

  stopMotors();
  delay(100);
}

// Try to back up safely: check back IR first. If blocked, return false.
bool safeBackup(unsigned long ms) {
  if (irDetected(BACK_IR_PIN, BACK_IR_ACTIVE_LOW)) {
    Serial.println("Cannot back up: back IR detects obstacle");
    stopMotors();
    delay(50);
    return false;
  }
  Serial.println("Backing up");
  backwardMotors();
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    // If back IR becomes active while backing, stop
    if (irDetected(BACK_IR_PIN, BACK_IR_ACTIVE_LOW)) {
      Serial.println("Back IR triggered while backing; stopping");
      stopMotors();
      return false;
    }
    delay(20);
  }
  stopMotors();
  return true;
}

void loop() {
  // allow changing speed from Serial (send a number 0-255)
  if (Serial.available()) {
    int newSpeed = Serial.parseInt();
    if (newSpeed >= 0 && newSpeed <= 255) {
      MOTOR_SPEED = (uint8_t)newSpeed;
      Serial.print("MOTOR_SPEED set to "); Serial.println(MOTOR_SPEED);
    }
  }
  // Read sensors
  bool frontIr = irDetected(FRONT_IR_PIN, FRONT_IR_ACTIVE_LOW);
  bool backIr  = irDetected(BACK_IR_PIN, BACK_IR_ACTIVE_LOW);
  long dist = readUltrasonicCM();

  // Debug
  Serial.print("FRONT_IR="); Serial.print(frontIr);
  Serial.print("  BACK_IR="); Serial.print(backIr);
  Serial.print("  SONAR="); Serial.println(dist);

  bool sonarObstacle = (dist > 0 && dist <= DISTANCE_THRESHOLD_CM);

  // If obstacle in front (IR or sonar), avoid
  if (frontIr || sonarObstacle) {
    Serial.println("Front obstacle detected!");
    stopMotors();
    delay(80);

    // Try to back up a bit if safe
    bool backed = safeBackup(BACKUP_TIME_MS);

    if (!backed) {
      // Can't back up - try turning sharply without backing
      Serial.println("Attempting turn because backup unsafe");
      turnRightMotors();
      delay(TURN_TIME_MS);
      stopMotors();
      delay(80);
    } else {
      // After backing, pick a turn direction based on sonar or default
      // If right side clear (simple approach), turn right; else turn left
      Serial.println("Turning after backup");
      turnRightMotors();
      delay(TURN_TIME_MS);
      stopMotors();
      delay(80);
    }
  } else if (backIr) {
    // If an obstacle at the back and we are near it, move forward briefly
    Serial.println("Rear obstacle detected - moving forward briefly");
    forwardMotors();
    delay(BACKUP_TIME_MS);
    stopMotors();
    delay(80);
  } else {
    // Path clear: go forward
    forwardMotors();
  }

  // Small loop delay to avoid saturating serial and sensors
  delay(80);
}

