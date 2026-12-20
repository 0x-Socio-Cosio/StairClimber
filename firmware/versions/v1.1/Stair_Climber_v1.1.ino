
/*
  ESP32 STAIR CLIMBER
  Version: 1.1
  Controller: ESP32 DevKit V1
  Motor Driver: TB6612FNG
  Distance Sensor: HC-SR04

  Features:
  - Autonomous forward movement
  - Automatic stop based on distance
  - Automatic reactivation after 3 seconds
  - Continuous object detection
  - WiFi Access Point
  - Remote TCP Serial Monitor
  - OTA firmware updates

  ESP32 Arduino Core 3.x
*/

#include <WiFi.h>
#include <WiFiServer.h>
#include <WiFiClient.h>
#include <ArduinoOTA.h>

// ==================================================
// 1. PIN CONFIGURATION
// ==================================================

// Motor A
#define AIN1 26
#define AIN2 27
#define PWMA 25

// Motor B
#define BIN1 14
#define BIN2 13
#define PWMB 33

// Standby
#define STBY 32

// HC-SR04
#define TRIG_PIN 18
#define ECHO_PIN 19

// ==================================================
// 2. MOTOR CONFIGURATION
// ==================================================

#define PWM_FREQUENCY 1000
#define PWM_RESOLUTION 8

// Motor speed: 0 - 255
#define MOTOR_SPEED 90

const bool INVERT_MOTOR_A = false;
const bool INVERT_MOTOR_B = false;

// ==================================================
// 3. AUTONOMOUS CONFIGURATION
// ==================================================

// Distance threshold
const float STOP_DISTANCE = 40.0;

// Consecutive readings required to stop
const int REQUIRED_READINGS = 5;

// Sensor measurement interval
const unsigned long SENSOR_INTERVAL = 120;

// HC-SR04 timeout
const unsigned long SENSOR_TIMEOUT = 25000;

// Automatic reactivation time
const unsigned long REACTIVATION_TIME = 3000;

// ==================================================
// 4. WIFI CONFIGURATION
// ==================================================

const char* AP_SSID = "ESP32_Serial-Monitor";
const char* AP_PASSWORD = "ESP32robot26";

const char* OTA_HOSTNAME = "ESP32-Stair-Climber";

const uint16_t TCP_PORT = 23;

WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;

// ==================================================
// 5. SYSTEM VARIABLES
// ==================================================

enum RobotState {
  RUNNING,
  STOPPED,
  REACTIVATION
};

RobotState robotState = STOPPED;

unsigned long previousSensorTime = 0;
unsigned long previousLogTime = 0;

unsigned long reactivationStartTime = 0;

int consecutiveReadings = 0;

float currentDistance = -1.0;

// ==================================================
// 6. REMOTE SERIAL MONITOR
// ==================================================

void logMessage(String message) {

  Serial.println(message);

  if (tcpClient && tcpClient.connected()) {
    tcpClient.println(message);
  }
}

// ==================================================
// 7. MOTOR CONTROL
// ==================================================

void driveMotor(
  int pin1,
  int pin2,
  int pwmPin,
  int speed,
  bool invert
) {

  bool forward = true;

  if (invert) {
    forward = !forward;
  }

  digitalWrite(pin1, forward ? HIGH : LOW);
  digitalWrite(pin2, forward ? LOW : HIGH);

  ledcWrite(pwmPin, speed);
}

// --------------------------------------------------

void moveForward() {

  if (robotState == RUNNING) return;

  digitalWrite(STBY, HIGH);

  driveMotor(
    AIN1, AIN2, PWMA,
    MOTOR_SPEED, INVERT_MOTOR_A
  );

  driveMotor(
    BIN1, BIN2, PWMB,
    MOTOR_SPEED, INVERT_MOTOR_B
  );

  robotState = RUNNING;

  consecutiveReadings = 0;

  logMessage("[MOTOR] ON - Forward movement");
}

// --------------------------------------------------

void stopMotors() {

  if (robotState == STOPPED) return;

  // TB6612FNG short-brake mode:
  // IN1 = HIGH, IN2 = HIGH, PWM = HIGH

  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);

  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);

  ledcWrite(PWMA, 255);
  ledcWrite(PWMB, 255);

  robotState = STOPPED;

  consecutiveReadings = 0;

  reactivationStartTime = 0;

  logMessage("[MOTOR] OFF - Brake activated");
}

// ==================================================
// 8. HC-SR04 DISTANCE MEASUREMENT
// ==================================================

float readDistance() {

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(
    ECHO_PIN,
    HIGH,
    SENSOR_TIMEOUT
  );

  // No echo received
  if (duration == 0) {
    return -1.0;
  }

  float distance = duration * 0.0343 / 2.0;

  return distance;
}

// ==================================================
// 9. AUTONOMOUS CONTROL
// ==================================================

void autonomousControl() {

  unsigned long currentTime = millis();

  // Sensor measurement interval
  if (currentTime - previousSensorTime < SENSOR_INTERVAL) {
    return;
  }

  previousSensorTime = currentTime;

  // Read distance
  currentDistance = readDistance();

  // ==================================================
  // INVALID SENSOR READING
  // ==================================================

  if (currentDistance < 0) {

    consecutiveReadings = 0;

    // Invalid reading interrupts reactivation
    if (robotState == REACTIVATION) {

      robotState = STOPPED;

      reactivationStartTime = 0;

      logMessage(
        "[SYSTEM] Reactivation canceled - Invalid reading"
      );
    }

    if (currentTime - previousLogTime >= 250) {

      logMessage("[SENSOR] No echo - Invalid reading");

      previousLogTime = currentTime;
    }

    return;
  }

  // ==================================================
  // DISTANCE LOGGING
  // ==================================================

  if (currentTime - previousLogTime >= 250) {

    String message = "[SENSOR] Distance: ";
    message += String(currentDistance, 1);
    message += " cm";

    logMessage(message);

    previousLogTime = currentTime;
  }

  // ==================================================
  // STATE 1: RUNNING
  // ==================================================

  if (robotState == RUNNING) {

    if (currentDistance >= STOP_DISTANCE) {

      consecutiveReadings++;

      String message = "[SYSTEM] Threshold exceeded: ";
      message += String(consecutiveReadings);
      message += "/";
      message += String(REQUIRED_READINGS);

      logMessage(message);

      if (consecutiveReadings >= REQUIRED_READINGS) {

        logMessage("[SYSTEM] Stair section completed!");

        stopMotors();

        logMessage("[SYSTEM] Waiting for object detection...");
      }

    } else {

      consecutiveReadings = 0;
    }

    return;
  }

  // ==================================================
  // STATE 2: STOPPED
  // ==================================================

  if (robotState == STOPPED) {

    // Object detected within the threshold
    if (currentDistance < STOP_DISTANCE) {

      robotState = REACTIVATION;

      reactivationStartTime = currentTime;

      logMessage(
        "[SYSTEM] Object detected - Reactivation timer started"
      );
    }

    return;
  }

  // ==================================================
  // STATE 3: REACTIVATION
  // ==================================================

  if (robotState == REACTIVATION) {

    // Object disappeared or exceeded threshold
    if (currentDistance >= STOP_DISTANCE) {

      robotState = STOPPED;

      reactivationStartTime = 0;

      logMessage(
        "[SYSTEM] Object lost - Reactivation timer reset"
      );

      return;
    }

    // Check continuous detection time
    unsigned long elapsedTime =
      currentTime - reactivationStartTime;

    if (elapsedTime >= REACTIVATION_TIME) {

      logMessage(
        "[SYSTEM] Object detected for 3 seconds"
      );

      logMessage(
        "[SYSTEM] Automatic reactivation authorized"
      );

      moveForward();

      logMessage(
        "[SYSTEM] Autonomous operation resumed"
      );
    }
  }
}

// ==================================================
// 10. WIFI ACCESS POINT
// ==================================================

void setupWiFi() {

  logMessage("[WIFI] Starting Access Point...");

  WiFi.mode(WIFI_AP);

  bool result = WiFi.softAP(
    AP_SSID,
    AP_PASSWORD
  );

  if (result) {

    logMessage("[WIFI] Access Point started");

    logMessage(
      "SSID: " + String(AP_SSID)
    );

    logMessage(
      "IP: " + WiFi.softAPIP().toString()
    );

  } else {

    logMessage("[WIFI] ERROR: Access Point failed");
  }

  tcpServer.begin();

  tcpServer.setNoDelay(true);

  logMessage("[TCP] Server listening on port 23");
}

// ==================================================
// 11. TCP SERIAL SERVER
// ==================================================

void handleTCP() {

  if (!tcpClient || !tcpClient.connected()) {

    if (tcpClient) {
      tcpClient.stop();
    }

    WiFiClient newClient = tcpServer.available();

    if (newClient) {

      tcpClient = newClient;

      tcpClient.println();
      tcpClient.println("================================");
      tcpClient.println(" ESP32 STAIR CLIMBER V1.1");
      tcpClient.println(" Remote Serial Monitor");
      tcpClient.println("================================");

      tcpClient.println("[TCP] Client connected");
      tcpClient.println("[SYSTEM] Monitoring active");
    }
  }
}

// ==================================================
// 12. OTA CONFIGURATION
// ==================================================

void setupOTA() {

  ArduinoOTA.setHostname(OTA_HOSTNAME);

  ArduinoOTA.onStart([]() {

    logMessage("[OTA] Firmware update started");

  });

  ArduinoOTA.onEnd([]() {

    logMessage("[OTA] Update completed");

  });

  ArduinoOTA.onProgress([](unsigned int progress,
                           unsigned int total) {

    static unsigned int lastPercent = 0;

    unsigned int percent = (progress * 100) / total;

    if (percent >= lastPercent + 10) {

      logMessage(
        "[OTA] Progress: " + String(percent) + "%"
      );

      lastPercent = percent;
    }

  });

  ArduinoOTA.onError([](ota_error_t error) {

    logMessage(
      "[OTA] ERROR: " + String((int)error)
    );

  });

  ArduinoOTA.begin();

  logMessage("[OTA] Service initialized");
  logMessage("[OTA] Hostname: " + String(OTA_HOSTNAME));
}

// ==================================================
// 13. SETUP
// ==================================================

void setup() {

  Serial.begin(115200);

  delay(500);

  Serial.println();
  Serial.println("================================");
  Serial.println(" ESP32 STAIR CLIMBER - V1.1");
  Serial.println("================================");

  // Motor pins
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);

  // PWM initialization (ESP32 Core 3.x)
  bool pwmA = ledcAttach(
    PWMA,
    PWM_FREQUENCY,
    PWM_RESOLUTION
  );

  bool pwmB = ledcAttach(
    PWMB,
    PWM_FREQUENCY,
    PWM_RESOLUTION
  );

  // Keep motors disabled during initialization
  digitalWrite(STBY, LOW);

  ledcWrite(PWMA, 0);
  ledcWrite(PWMB, 0);

  if (!pwmA || !pwmB) {

    logMessage("[ERROR] PWM initialization failed");

    while (true) {
      delay(1000);
    }
  }

  // Sensor pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  logMessage("[SYSTEM] Hardware initialized");

  // Wireless configuration
  setupWiFi();

  // OTA initialization
  setupOTA();

  // Start autonomous operation
  delay(500);

  logMessage("[SYSTEM] Starting autonomous operation");

  moveForward();

  logMessage("[SYSTEM] Monitoring distance...");
}

// ==================================================
// 14. MAIN LOOP
// ==================================================

void loop() {

  // Handle wireless connections
  handleTCP();

  // Handle OTA updates
  ArduinoOTA.handle();

  // Autonomous movement and distance monitoring
  autonomousControl();
}
