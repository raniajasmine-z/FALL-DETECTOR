#include <Adafruit_Sensor.h>

#include <Adafruit_BusIO_Register.h>
#include <Adafruit_GenericDevice.h>
#include <Adafruit_I2CDevice.h>
#include <Adafruit_I2CRegister.h>
#include <Adafruit_SPIDevice.h>

#include <Wire.h>
#include <math.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>
//#include <LiquidCrystal_I2C.h>

// ==========================================
// COMPONENT OBJECTS
// ==========================================

Adafruit_MPU6050 mpu;

//LiquidCrystal_I2C lcd(0x27, 16, 2);
hd44780_I2Cexp lcd;   // address is auto-detected (0x27, 0x3F, etc.)

// ==========================================
// ESP32 PIN CONFIGURATION
// ==========================================

#define PIR_PIN 27
#define BUZZER_PIN 26
#define LED_PIN 33
#define BUTTON_PIN 25

// ==========================================
// DETECTION SETTINGS
// ==========================================

// Acceleration threshold (m/s^2)
const float FALL_THRESHOLD = 25.0;

// Require 3 consecutive high readings
const int FALL_CONFIRMATION_COUNT = 3;

// Inactivity period: 60 seconds
const unsigned long INACTIVITY_LIMIT = 60000;

// Button debounce
const unsigned long DEBOUNCE_DELAY = 50;

// Recovery period: 5 seconds
const unsigned long RECOVERY_TIME = 5000;

// ==========================================
// SYSTEM VARIABLES
// ==========================================

bool fallDetected = false;
bool inactivityDetected = false;
bool alarmActive = false;

bool fallArmed = true;
bool checkingRecovery = false;

bool lastButtonReading = HIGH;
bool stableButtonState = HIGH;

bool stopMessage = false;

int fallCount = 0;
int displayMode = -1;

int pirState = LOW;

float totalAcceleration = 9.81;

unsigned long lastDebounceTime = 0;
unsigned long lastMovementTime = 0;
unsigned long recoveryStartTime = 0;
unsigned long stopMessageTime = 0;

// ==========================================
// LCD DISPLAY FUNCTION
// ==========================================

void showLCD(const char* line1, const char* line2) {

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(line1);

  lcd.setCursor(0, 1);
  lcd.print(line2);
}

// ==========================================
// START ALARM
// ==========================================

void startAlarm(const char* reason) {

  if (alarmActive) {
    return;
  }

  alarmActive = true;
  stopMessage = false;

  // Turn on red LED
  digitalWrite(LED_PIN, HIGH);

  // Turn on buzzer
  tone(BUZZER_PIN, 2000);

  // Display emergency
  showLCD("EMERGENCY!", reason);

  displayMode = 2;

  Serial.println("======================");
  Serial.println("EMERGENCY DETECTED!");
  Serial.println(reason);
  Serial.println("======================");
}

// ==========================================
// STOP ALARM
// ==========================================

void stopAlarm() {

  if (!alarmActive) {
    return;
  }

  alarmActive = false;

  // Turn off LED and buzzer
  digitalWrite(LED_PIN, LOW);
  noTone(BUZZER_PIN);
  digitalWrite(BUZZER_PIN, LOW);

  // Acknowledge fall
  fallDetected = false;

  // Keep fall detection disarmed
  // until recovery condition is met
  checkingRecovery = false;
  fallCount = 0;

  stopMessage = true;
  stopMessageTime = millis();

  showLCD("Alarm Stopped", "Monitoring...");

  displayMode = 3;

  Serial.println("Alarm stopped by user.");
}

// ==========================================
// CHECK STOP BUTTON
// ==========================================

void checkButton() {

  bool reading = digitalRead(BUTTON_PIN);

  if (reading != lastButtonReading) {

    lastDebounceTime = millis();

  }

  if (millis() - lastDebounceTime > DEBOUNCE_DELAY) {

    if (reading != stableButtonState) {

      stableButtonState = reading;

      // Button pressed
      if (stableButtonState == LOW && alarmActive) {

        stopAlarm();

      }
    }
  }

  lastButtonReading = reading;
}

// ==========================================
// READ SENSORS
// ==========================================

void readSensors() {

  // Read PIR sensor
  pirState = digitalRead(PIR_PIN);

  // Read MPU6050
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;

  mpu.getEvent(&accel, &gyro, &temp);

  // Calculate total acceleration magnitude
  totalAcceleration = sqrt(
    accel.acceleration.x * accel.acceleration.x +
    accel.acceleration.y * accel.acceleration.y +
    accel.acceleration.z * accel.acceleration.z
  );

  Serial.print("Acceleration: ");
  Serial.print(totalAcceleration);

  Serial.print(" m/s^2 | PIR: ");
  Serial.println(pirState);
}

// ==========================================
// FALL DETECTION
// ==========================================

void detectFall() {

  if (!fallArmed || fallDetected) {
    fallCount = 0;
    return;
  }

  if (totalAcceleration > FALL_THRESHOLD) {

    fallCount++;

    Serial.print("Fall confirmation: ");
    Serial.println(fallCount);

    // Confirm after 3 consecutive readings
    if (fallCount >= FALL_CONFIRMATION_COUNT) {

      fallDetected = true;
      fallArmed = false;

      checkingRecovery = false;

      startAlarm("FALL DETECTED");

    }

  } else {

    fallCount = 0;

  }
}

// ==========================================
// INACTIVITY DETECTION
// ==========================================

void detectInactivity() {

  // PIR detects movement
  if (pirState == HIGH) {

    lastMovementTime = millis();

    if (inactivityDetected) {

      inactivityDetected = false;

      Serial.println("Movement resumed.");

    }
  }

  // Calculate inactivity duration
  unsigned long elapsed =
    millis() - lastMovementTime;

  unsigned long inactivitySeconds =
    elapsed / 1000;

  Serial.print("Inactivity: ");
  Serial.print(inactivitySeconds);
  Serial.println(" seconds");

  // Check inactivity threshold
  if (elapsed >= INACTIVITY_LIMIT &&
      !inactivityDetected &&
      !fallDetected &&
      !alarmActive) {

    inactivityDetected = true;

    startAlarm("NO MOVEMENT");

    Serial.println("Inactivity detected!");

  }
}

// ==========================================
// FALL RECOVERY
// ==========================================

void checkRecovery() {

  if (!fallArmed &&
      !fallDetected &&
      totalAcceleration < FALL_THRESHOLD) {

    if (!checkingRecovery) {

      recoveryStartTime = millis();

      checkingRecovery = true;

    }

    // Wait for stable readings
    if (millis() - recoveryStartTime >= RECOVERY_TIME) {

      fallArmed = true;

      checkingRecovery = false;

      fallCount = 0;

      Serial.println("Fall detector rearmed.");

    }

  } else {

    checkingRecovery = false;

  }
}

// ==========================================
// UPDATE LCD
// ==========================================

void updateDisplay() {

  // Do not overwrite emergency display
  if (alarmActive) {
    return;
  }

  // Show alarm stopped message temporarily
  if (stopMessage) {

    if (millis() - stopMessageTime < 1500) {
      return;
    }

    stopMessage = false;

    displayMode = -1;
  }

  int newMode;

  if (inactivityDetected) {

    newMode = 4;

  } else if (pirState == HIGH) {

    newMode = 1;

  } else {

    newMode = 0;

  }

  // Avoid refreshing unchanged display
  if (newMode == displayMode) {
    return;
  }

  displayMode = newMode;

  switch (newMode) {

    case 0:
      showLCD("System Ready", "Monitoring...");
      break;

    case 1:
      showLCD("Movement Found", "Monitoring...");
      break;

    case 4:
      showLCD("No Movement!", "Check User");
      break;

  }
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(115200);

  // Configure ESP32 pins
  pinMode(PIR_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  // Initialize I2C
  Wire.begin(21, 22);

 // Initialize LCD (Wire.begin must come first)
int lcdStatus = lcd.begin(16, 2);
if (lcdStatus) {
  Serial.print("LCD not found, status: ");
  Serial.println(lcdStatus);
}
lcd.backlight();

  showLCD("Smart Fall", "Initializing...");

Wire.begin(21, 22);

// Wake up MPU6050
Wire.beginTransmission(0x68);
Wire.write(0x6B);
Wire.write(0x00);
Wire.endTransmission();

delay(100);

// Initialize MPU6050
if (!mpu.begin(0x68, &Wire)) {
  Serial.println("MPU6050 not found!");

  while (true) {
    delay(100);
  }
}

Serial.println("MPU6050 connected successfully!");

  // Configure MPU6050
  mpu.setAccelerometerRange(
    MPU6050_RANGE_8_G
  );

  mpu.setGyroRange(
    MPU6050_RANGE_500_DEG
  );

  mpu.setFilterBandwidth(
    MPU6050_BAND_21_HZ
  );

  delay(1000);

  // Initialize PIR
  showLCD("PIR Initializing", "Please Wait...");

  delay(3000);

  // Start inactivity timer
  lastMovementTime = millis();

  // Ready
  showLCD("System Ready", "Monitoring...");

  Serial.println("======================");
  Serial.println("SMART FALL DETECTOR");
  Serial.println("SYSTEM STARTED");
  Serial.println("======================");
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  static unsigned long lastSensorRead = 0;
  static unsigned long lastDisplayUpdate = 0;

  // Read sensors every 100ms
  if (millis() - lastSensorRead >= 100) {

    lastSensorRead = millis();

    readSensors();

    detectFall();

    detectInactivity();

    checkRecovery();

  }

  // Check STOP button
  checkButton();

  // Update LCD every 500ms
  if (millis() - lastDisplayUpdate >= 500) {

    lastDisplayUpdate = millis();

    updateDisplay();

  }

}
