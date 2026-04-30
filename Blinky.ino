#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include "MS5611.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

/* ===== OLED ===== */
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3D

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

/* ===== SENSORS ===== */
Adafruit_BNO055 bno = Adafruit_BNO055(-1, 0x28, &Wire);
MS5611 ms5611(0x77);

/* ===== PINS ===== */
const int LED1 = 5;
const int LED2 = 6;
const int ANALOG_PIN = A0;

/* ===== STATUS ===== */
bool bno_ok = false;
bool ms_ok = false;

/* ===== MANUAL MODE ===== */
bool manualMode = true;

/* ===== FLIGHT STATES ===== */
enum FlightState {
  PRELAUNCH = 0,
  BOOST,
  COAST,
  DROGUE,
  MAIN,
  LANDED,
  ERROR_STATE
};

FlightState state = PRELAUNCH;

/* ===== TRACKING ===== */
float lastAltitude = 0;

/* ===================== SETUP ===================== */
void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);

  Wire.begin();

  /* ===== OLED INIT ===== */
  if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println("OLED FAILED");
    while(1);
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  /* ===== BNO ===== */
  Serial.println("Starting BNO055...");
  if (bno.begin()) {
    bno.setExtCrystalUse(true);
    bno_ok = true;
    Serial.println("BNO055 OK");
  } else {
    Serial.println("BNO055 NOT FOUND");
  }

  /* ===== MS5611 ===== */
  Serial.println("Starting MS5611...");
  if (ms5611.begin()) {
    ms_ok = true;
    Serial.print("MS5611 OK at 0x");
    Serial.println(ms5611.getAddress(), HEX);
  } else {
    Serial.println("MS5611 NOT FOUND");
  }

  Serial.println("---- READY ----");
}

/* ===================== MANUAL INPUT ===================== */
void handleSerial() {
  if (!Serial.available()) return;

  String input = Serial.readStringUntil('\n');
  input.trim();

  if (input == "m") {
    manualMode = !manualMode;
  }

  if (manualMode) {
    if (input == "0") state = PRELAUNCH;
    else if (input == "1") state = BOOST;
    else if (input == "2") state = COAST;
    else if (input == "3") state = DROGUE;
    else if (input == "4") state = MAIN;
    else if (input == "5") state = LANDED;
    else if (input == "9") state = ERROR_STATE;
  }
}

/* ===================== LED CONTROL ===================== */
void updateLEDs() {
  unsigned long t = millis();

  switch (state) {
    case PRELAUNCH:
      digitalWrite(LED1, HIGH);
      digitalWrite(LED2, LOW);
      break;

    case BOOST:
      digitalWrite(LED1, (t / 100) % 2);
      digitalWrite(LED2, (t / 100) % 2);
      break;

    case COAST:
      digitalWrite(LED1, HIGH);
      digitalWrite(LED2, (t / 500) % 2);
      break;

    case DROGUE:
      digitalWrite(LED1, (t / 1000) % 2);
      digitalWrite(LED2, LOW);
      break;

    case MAIN:
      digitalWrite(LED1, LOW);
      digitalWrite(LED2, (t / 1000) % 2);
      break;

    case LANDED:
      digitalWrite(LED1, HIGH);
      digitalWrite(LED2, HIGH);
      break;

    case ERROR_STATE:
      digitalWrite(LED1, (t / 50) % 2);
      digitalWrite(LED2, LOW);
      break;
  }
}

/* ===================== AUTO LOGIC ===================== */
void updateFlightState(float altitude) {
  float verticalSpeed = altitude - lastAltitude;

  if (state == PRELAUNCH && verticalSpeed > 2.0) state = BOOST;
  else if (state == BOOST && verticalSpeed < 1.0) state = COAST;
  else if (state == COAST && verticalSpeed < 0) state = DROGUE;
  else if (state == DROGUE && abs(verticalSpeed) < 0.5) state = MAIN;
  else if (state == MAIN && abs(verticalSpeed) < 0.1) state = LANDED;

  lastAltitude = altitude;
}

/* ===================== OLED DISPLAY ===================== */
void updateDisplay(float altitude) {

  display.clearDisplay();

  display.setCursor(0,0);
  display.print("MODE:");
  display.println(manualMode ? "MANUAL" : "AUTO");

  display.print("STATE:");
  display.println(state);

  display.print("ALT:");
  display.println(altitude);

  display.display();
}

/* ===================== LOOP ===================== */
void loop() {

  handleSerial();

  float altitude = 0;

  /* ===== BARO ===== */
  if (ms_ok) {
    ms5611.read();
    altitude = ms5611.getAltitude();
  }

  /* ===== AUTO MODE ===== */
  if (!manualMode) {
    updateFlightState(altitude);
  }

  updateLEDs();
  updateDisplay(altitude);

  delay(50);
}