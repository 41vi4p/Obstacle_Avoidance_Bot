// Obstacle avoidance sketch for ESP32 with WiFi control
// - 1 ultrasonic sensor (HC-SR04)
// - 2 IR modules (front and back)
// - Motor driver with PWM speed control
// - WiFi Access Point for web-based manual control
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
#include <WiFi.h>
#include <WebServer.h>

// Detect ESP32 platform for LEDC support
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
#define USE_ESP32_LEDC 1
#else
#define USE_ESP32_LEDC 0
#endif

// WiFi AP Configuration
const char* AP_SSID = "ObstacleBot";
const char* AP_PASSWORD = "robot123";  // Min 8 characters

// Web server on port 80
WebServer server(80);

// Mode: AUTO (obstacle avoidance) or MANUAL (web control)
enum BotMode { AUTO, MANUAL };
BotMode currentMode = AUTO;

// Default speed (0-255)
uint8_t MOTOR_SPEED = 200;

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

// ======================== WEB SERVER HANDLERS ========================

const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
  <title>Obstacle Bot Control</title>
  <style>
    * { margin: 0; padding: 0; box-sizing: border-box; }
    body {
      font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, Arial, sans-serif;
      background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);
      min-height: 100vh;
      padding: 10px;
      color: #fff;
      touch-action: manipulation;
    }
    .container {
      max-width: 500px;
      margin: 0 auto;
      padding: 20px;
    }
    h1 {
      text-align: center;
      margin-bottom: 25px;
      font-size: 1.8rem;
      text-shadow: 2px 2px 4px rgba(0,0,0,0.3);
    }
    .card {
      background: rgba(255,255,255,0.95);
      border-radius: 15px;
      padding: 20px;
      margin-bottom: 20px;
      box-shadow: 0 8px 32px rgba(0,0,0,0.2);
      color: #333;
    }
    .mode-switch {
      display: flex;
      gap: 10px;
      margin-bottom: 15px;
    }
    .mode-btn {
      flex: 1;
      padding: 15px;
      font-size: 1rem;
      font-weight: bold;
      border: none;
      border-radius: 10px;
      cursor: pointer;
      transition: all 0.3s;
      text-transform: uppercase;
    }
    .mode-btn.active {
      background: #667eea;
      color: white;
      box-shadow: 0 4px 15px rgba(102,126,234,0.4);
    }
    .mode-btn:not(.active) {
      background: #e0e0e0;
      color: #666;
    }
    .status {
      padding: 12px;
      background: #f0f0f0;
      border-radius: 8px;
      text-align: center;
      font-weight: bold;
      margin-top: 10px;
      color: #667eea;
    }
    .controls {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 10px;
      margin: 20px 0;
    }
    .control-btn {
      padding: 0;
      border: none;
      border-radius: 12px;
      font-size: 1.5rem;
      cursor: pointer;
      transition: all 0.2s;
      background: #667eea;
      color: white;
      box-shadow: 0 4px 15px rgba(102,126,234,0.3);
      min-height: 70px;
      display: flex;
      align-items: center;
      justify-content: center;
      user-select: none;
      -webkit-tap-highlight-color: transparent;
    }
    .control-btn:active {
      transform: scale(0.95);
      box-shadow: 0 2px 8px rgba(102,126,234,0.4);
    }
    .control-btn:disabled {
      background: #ccc;
      cursor: not-allowed;
      box-shadow: none;
    }
    .control-btn.stop {
      background: #e74c3c;
      grid-column: 2;
    }
    .empty { visibility: hidden; }
    .speed-control {
      margin-top: 20px;
    }
    .speed-label {
      display: flex;
      justify-content: space-between;
      margin-bottom: 10px;
      font-weight: bold;
      color: #667eea;
    }
    input[type="range"] {
      width: 100%;
      height: 8px;
      border-radius: 5px;
      background: #ddd;
      outline: none;
      -webkit-appearance: none;
    }
    input[type="range"]::-webkit-slider-thumb {
      -webkit-appearance: none;
      appearance: none;
      width: 24px;
      height: 24px;
      border-radius: 50%;
      background: #667eea;
      cursor: pointer;
      box-shadow: 0 2px 8px rgba(102,126,234,0.4);
    }
    input[type="range"]::-moz-range-thumb {
      width: 24px;
      height: 24px;
      border-radius: 50%;
      background: #667eea;
      cursor: pointer;
      border: none;
      box-shadow: 0 2px 8px rgba(102,126,234,0.4);
    }
    .sensor-data {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 10px;
      font-size: 0.9rem;
    }
    .sensor-item {
      padding: 10px;
      background: #f8f9fa;
      border-radius: 8px;
      text-align: center;
    }
    .sensor-value {
      font-size: 1.2rem;
      font-weight: bold;
      color: #667eea;
      margin-top: 5px;
    }
    @media (max-width: 400px) {
      .container { padding: 10px; }
      h1 { font-size: 1.5rem; }
      .control-btn { min-height: 60px; font-size: 1.2rem; }
    }
  </style>
</head>
<body>
  <div class="container">
    <h1>🤖 Obstacle Bot</h1>
    
    <div class="card">
      <div class="mode-switch">
        <button class="mode-btn active" id="autoBtn" onclick="setMode('auto')">Auto Mode</button>
        <button class="mode-btn" id="manualBtn" onclick="setMode('manual')">Manual Mode</button>
      </div>
      <div class="status" id="status">Auto Mode - Obstacle Avoidance Active</div>
    </div>

    <div class="card" id="manualControls" style="display:none;">
      <h3 style="margin-bottom:15px;color:#667eea;">Manual Controls</h3>
      <div class="controls">
        <div class="empty"></div>
        <button class="control-btn" onmousedown="sendCommand('forward')" onmouseup="sendCommand('stop')" ontouchstart="sendCommand('forward')" ontouchend="sendCommand('stop')">▲</button>
        <div class="empty"></div>
        
        <button class="control-btn" onmousedown="sendCommand('left')" onmouseup="sendCommand('stop')" ontouchstart="sendCommand('left')" ontouchend="sendCommand('stop')">◄</button>
        <button class="control-btn stop" onclick="sendCommand('stop')">■</button>
        <button class="control-btn" onmousedown="sendCommand('right')" onmouseup="sendCommand('stop')" ontouchstart="sendCommand('right')" ontouchend="sendCommand('stop')">►</button>
        
        <div class="empty"></div>
        <button class="control-btn" onmousedown="sendCommand('backward')" onmouseup="sendCommand('stop')" ontouchstart="sendCommand('backward')" ontouchend="sendCommand('stop')">▼</button>
        <div class="empty"></div>
      </div>
    </div>

    <div class="card">
      <div class="speed-control">
        <div class="speed-label">
          <span>Speed Control</span>
          <span id="speedValue">200</span>
        </div>
        <input type="range" min="0" max="255" value="200" id="speedSlider" oninput="updateSpeed(this.value)">
      </div>
    </div>

    <div class="card">
      <h3 style="margin-bottom:15px;color:#667eea;">Sensor Data</h3>
      <div class="sensor-data">
        <div class="sensor-item">
          <div>Distance</div>
          <div class="sensor-value" id="distance">-- cm</div>
        </div>
        <div class="sensor-item">
          <div>Front IR</div>
          <div class="sensor-value" id="frontIR">--</div>
        </div>
        <div class="sensor-item">
          <div>Back IR</div>
          <div class="sensor-value" id="backIR">--</div>
        </div>
        <div class="sensor-item">
          <div>Current Speed</div>
          <div class="sensor-value" id="currentSpeed">200</div>
        </div>
      </div>
    </div>
  </div>

  <script>
    function setMode(mode) {
      fetch('/mode?value=' + mode)
        .then(r => r.text())
        .then(data => {
          if(mode === 'auto') {
            document.getElementById('autoBtn').classList.add('active');
            document.getElementById('manualBtn').classList.remove('active');
            document.getElementById('manualControls').style.display = 'none';
            document.getElementById('status').textContent = 'Auto Mode - Obstacle Avoidance Active';
          } else {
            document.getElementById('manualBtn').classList.add('active');
            document.getElementById('autoBtn').classList.remove('active');
            document.getElementById('manualControls').style.display = 'block';
            document.getElementById('status').textContent = 'Manual Mode - Web Control Active';
          }
        });
    }

    function sendCommand(cmd) {
      fetch('/control?cmd=' + cmd);
    }

    function updateSpeed(value) {
      document.getElementById('speedValue').textContent = value;
      document.getElementById('currentSpeed').textContent = value;
      fetch('/speed?value=' + value);
    }

    // Update sensor data periodically
    setInterval(() => {
      fetch('/sensors')
        .then(r => r.json())
        .then(data => {
          document.getElementById('distance').textContent = data.distance + ' cm';
          document.getElementById('frontIR').textContent = data.frontIR ? 'Detected' : 'Clear';
          document.getElementById('backIR').textContent = data.backIR ? 'Detected' : 'Clear';
        })
        .catch(e => console.log('Sensor update failed'));
    }, 500);

    // Prevent accidental page refresh on pull-down
    document.body.addEventListener('touchmove', function(e) {
      if(e.target.tagName !== 'INPUT') e.preventDefault();
    }, { passive: false });
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send(200, "text/html", HTML_PAGE);
}

void handleMode() {
  if (server.hasArg("value")) {
    String mode = server.arg("value");
    if (mode == "auto") {
      currentMode = AUTO;
      stopMotors();
      Serial.println("Mode: AUTO");
    } else if (mode == "manual") {
      currentMode = MANUAL;
      stopMotors();
      Serial.println("Mode: MANUAL");
    }
    server.send(200, "text/plain", "OK");
  } else {
    server.send(400, "text/plain", "Missing value");
  }
}

void handleControl() {
  if (currentMode != MANUAL) {
    server.send(403, "text/plain", "Not in manual mode");
    return;
  }
  
  if (server.hasArg("cmd")) {
    String cmd = server.arg("cmd");
    if (cmd == "forward") {
      forwardMotors();
    } else if (cmd == "backward") {
      backwardMotors();
    } else if (cmd == "left") {
      turnLeftMotors();
    } else if (cmd == "right") {
      turnRightMotors();
    } else if (cmd == "stop") {
      stopMotors();
    }
    server.send(200, "text/plain", "OK");
  } else {
    server.send(400, "text/plain", "Missing cmd");
  }
}

void handleSpeed() {
  if (server.hasArg("value")) {
    int speed = server.arg("value").toInt();
    if (speed >= 0 && speed <= 255) {
      MOTOR_SPEED = (uint8_t)speed;
      Serial.print("Speed set to: "); Serial.println(MOTOR_SPEED);
      server.send(200, "text/plain", "OK");
    } else {
      server.send(400, "text/plain", "Invalid speed");
    }
  } else {
    server.send(400, "text/plain", "Missing value");
  }
}

void handleSensors() {
  long dist = readUltrasonicCM();
  bool frontIr = irDetected(FRONT_IR_PIN, FRONT_IR_ACTIVE_LOW);
  bool backIr = irDetected(BACK_IR_PIN, BACK_IR_ACTIVE_LOW);
  
  String json = "{";
  json += "\"distance\":" + String(dist) + ",";
  json += "\"frontIR\":" + String(frontIr ? "true" : "false") + ",";
  json += "\"backIR\":" + String(backIr ? "true" : "false");
  json += "}";
  
  server.send(200, "application/json", json);
}

void setupWebServer() {
  // Setup Access Point
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  
  IPAddress IP = WiFi.softAPIP();
  Serial.print("AP IP address: ");
  Serial.println(IP);
  
  // Setup web server routes
  server.on("/", handleRoot);
  server.on("/mode", handleMode);
  server.on("/control", handleControl);
  server.on("/speed", handleSpeed);
  server.on("/sensors", handleSensors);
  
  server.begin();
  Serial.println("Web server started");
}

// ======================== SETUP ========================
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
  
  // Setup WiFi AP and Web Server
  setupWebServer();
  Serial.println("\n================================");
  Serial.println("Connect to WiFi AP:");
  Serial.print("SSID: ");
  Serial.println(AP_SSID);
  Serial.print("Password: ");
  Serial.println(AP_PASSWORD);
  Serial.print("Open browser: http://");
  Serial.println(WiFi.softAPIP());
  Serial.println("================================\n");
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
  // Handle web server clients
  server.handleClient();
  
  // Only run AUTO mode logic if in AUTO mode
  if (currentMode == AUTO) {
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
  } else {
    // MANUAL mode - just handle web requests, motors controlled by web
    delay(10);
  }
}

