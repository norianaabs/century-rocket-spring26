#include <Wire.h>
#include <SPI.h>
#include <SD.h>

#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

#include "MS5611.h"

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

/* =========================================================
   OLED
========================================================= */

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3D

Adafruit_SSD1306 display(
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  OLED_RESET
  
);

/* =========================================================
   SD CARD
========================================================= */

// Change if using external SD module
const int chipSelect = BUILTIN_SDCARD;

File logFile;
bool sd_ok = false;

/* =========================================================
   SENSORS
========================================================= */

Adafruit_BNO055 bno =
  Adafruit_BNO055(-1, 0x28, &Wire);

MS5611 ms5611(0x77);

/* =========================================================
   PINS
========================================================= */

const int LED1 = 5;
const int LED2 = 6;
const int LIGHT_PIN = A0;

/* =========================================================
   SENSOR STATUS
========================================================= */

bool bno_ok = false;
bool ms_ok = false;

/* =========================================================
   ERROR SYSTEM
========================================================= */

enum ErrorCode {
  NO_ERROR = 0,
  BNO_FAIL,
  MS_FAIL,
  SD_FAIL,
  MAIN_FAIL
};

ErrorCode currentError = NO_ERROR;

/* =========================================================
   FLIGHT STATES
========================================================= */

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

/* =========================================================
   TIMING
========================================================= */

unsigned long lastUpdate = 0;
const unsigned long UPDATE_INTERVAL = 100; // 10 Hz

unsigned long stateStartTime = 0;

/* =========================================================
   FLIGHT VARIABLES
========================================================= */

float baselineAltitude = 0;

float lastAltitude = 0;
float filteredAltitude = 0;

float pressure = 0;
float temperature = 0;

float verticalSpeed = 0;

/* =========================================================
   CHANGE STATE
========================================================= */

void changeState(FlightState newState) {

  state = newState;
  stateStartTime = millis();

  Serial.print("STATE -> ");
  Serial.println(state);
}

/* =========================================================
   SETUP
========================================================= */

void setup() {

  Serial.begin(115200);

  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);

  Wire.begin();

  /* ===== OLED ===== */

  if (display.begin(
        SSD1306_SWITCHCAPVCC,
        SCREEN_ADDRESS)) {

    Serial.println("OLED OK");

  } else {

    Serial.println("OLED FAILED");
  }

  /* ===== BNO055 ===== */

  if (bno.begin()) {

    bno.setExtCrystalUse(true);

    bno_ok = true;

    Serial.println("BNO055 OK");

  } else {

    currentError = BNO_FAIL;
    changeState(ERROR_STATE);

    Serial.println("BNO055 FAILED");
  }

  /* ===== MS5611 ===== */

  if (ms5611.begin()) {

    ms_ok = true;

    Serial.println("MS5611 OK");

  } else {

    currentError = MS_FAIL;
    changeState(ERROR_STATE);

    Serial.println("MS5611 FAILED");
  }

  /* ===== SD CARD ===== */

  if (SD.begin(chipSelect)) {

    sd_ok = true;

    Serial.println("SD OK");

    logFile =
      SD.open("flight.csv", FILE_WRITE);

    if (logFile) {

      logFile.println(
        "time,state,altitude,pressure,temp,roll,pitch,yaw,accelz,light"
      );

      logFile.flush();

    } else {

      currentError = SD_FAIL;
    }

  } else {

    Serial.println("SD FAILED");
  }

  /* ===== BASELINE ALTITUDE ===== */

  if (ms_ok) {

    ms5611.read();

    baselineAltitude =
      ms5611.getAltitude();

    filteredAltitude = 0;
  }

  Serial.println("READY");
}

/* =========================================================
   LED CONTROL
========================================================= */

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

      switch(currentError) {

        case BNO_FAIL:

          digitalWrite(LED1, (t / 500) % 2);
          digitalWrite(LED2, LOW);

          break;

        case MS_FAIL:

          digitalWrite(LED1, (t / 250) % 2);
          digitalWrite(LED2, (t / 1000) % 2);

          break;

        case SD_FAIL:

          digitalWrite(LED1, (t / 300) % 2);
          digitalWrite(LED2,
            !((t / 300) % 2));

          break;

        case MAIN_FAIL:

          digitalWrite(LED1, (t / 50) % 2);
          digitalWrite(LED2, (t / 50) % 2);

          break;

        default:

          digitalWrite(LED1, LOW);
          digitalWrite(LED2, LOW);

          break;
      }

      break;
  }
}

/* =========================================================
   FLIGHT LOGIC
========================================================= */

void updateFlightState(
  float altitude,
  float accelZ
) {

  // Convert loop interval to seconds
  float dt =
    UPDATE_INTERVAL / 1000.0;

  // True vertical velocity estimate
  verticalSpeed =
    (altitude - lastAltitude) / dt;

  switch(state) {

    case PRELAUNCH:

      // Detect launch acceleration
      if (accelZ > 15.0) {

        changeState(BOOST);
      }

      break;

    case BOOST:

      // Stay in boost at least 1 sec
      if (millis() - stateStartTime > 1000) {

        // burnout
        if (accelZ < 3.0) {

          changeState(COAST);
        }
      }

      break;

    case COAST:

      // Wait before apogee detect
      if (millis() - stateStartTime > 2000) {

        // Now using REAL velocity units
        if (verticalSpeed < -1.0) {

          changeState(DROGUE);
        }
      }

      break;

    case DROGUE:

      // Main chute slows descent
      if (millis() - stateStartTime > 3000) {

        if (abs(verticalSpeed) < 2.0) {

          changeState(MAIN);
        }
      }

      break;

    case MAIN:

      // Detect failed main
      if (abs(verticalSpeed) > 15.0) {

        currentError = MAIN_FAIL;
        changeState(ERROR_STATE);
      }

      // Landed
      if (millis() - stateStartTime > 5000) {

        if (abs(verticalSpeed) < 0.1 &&
            altitude < 5.0) {

          changeState(LANDED);
        }
      }

      break;

    default:
      break;
  }

  lastAltitude = altitude;
}

/* =========================================================
   OLED DISPLAY
========================================================= */

void updateDisplay(
  float altitude,
  float roll,
  float pitch,
  float yaw
) {

  display.clearDisplay();

  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  /* ===== TITLE ===== */

  display.setCursor(0,0);
  display.println("ROCKET AVIONICS");

  /* ===== STATE ===== */

  display.setCursor(0,12);
  display.print("STATE: ");

  switch(state) {

    case PRELAUNCH:
      display.println("PRE");
      break;

    case BOOST:
      display.println("BOOST");
      break;

    case COAST:
      display.println("COAST");
      break;

    case DROGUE:
      display.println("DROG");
      break;

    case MAIN:
      display.println("MAIN");
      break;

    case LANDED:
      display.println("LANDED");
      break;

    case ERROR_STATE:
      display.println("ERROR");
      break;
  }

  /* ===== ALTITUDE ===== */

  display.setCursor(0,24);
  display.print("ALT: ");
  display.print(altitude, 1);
  display.println(" m");

  /* ===== PRESSURE ===== */

  display.setCursor(0,36);
  display.print("PRES: ");
  display.print(pressure, 1);
  display.println(" hPa");

  /* ===== VERTICAL SPEED ===== */

  display.setCursor(0,48);
  display.print("VSPD: ");
  display.print(verticalSpeed, 1);
  display.println(" m/s");

  /* ===== OPTIONAL RIGHT COLUMN ===== */

  display.setCursor(72,24);
  display.print("R:");
  display.print(roll,0);

  display.setCursor(72,36);
  display.print("P:");
  display.print(pitch,0);

  display.setCursor(72,48);
  display.print("Y:");
  display.print(yaw,0);

  /* ===== ERROR MESSAGE ===== */

  if (state == ERROR_STATE) {

    display.setCursor(72,12);

    switch(currentError) {

      case BNO_FAIL:
        display.print("BNO");
        break;

      case MS_FAIL:
        display.print("MS");
        break;

      case SD_FAIL:
        display.print("SD");
        break;

      case MAIN_FAIL:
        display.print("MAIN");
        break;

      default:
        display.print("UNK");
        break;
    }
  }

  display.display();
}

/* =========================================================
   SD LOGGING
========================================================= */

void logData(
  unsigned long t,
  float altitude,
  float roll,
  float pitch,
  float yaw,
  float accelZ,
  int light
) {

  if (!sd_ok || !logFile) return;

  logFile.print(t);
  logFile.print(",");

  logFile.print(state);
  logFile.print(",");

  logFile.print(altitude);
  logFile.print(",");

  // PRESSURE INCLUDED HERE
  logFile.print(pressure);
  logFile.print(",");

  logFile.print(temperature);
  logFile.print(",");

  logFile.print(roll);
  logFile.print(",");

  logFile.print(pitch);
  logFile.print(",");

  logFile.print(yaw);
  logFile.print(",");

  logFile.print(accelZ);
  logFile.print(",");

  logFile.println(light);

  logFile.flush();
}

/* =========================================================
   MAIN LOOP
========================================================= */

void loop() {

  unsigned long now = millis();

  if (now - lastUpdate >= UPDATE_INTERVAL) {

    lastUpdate = now;

    /* =========================================
       BAROMETER
    ========================================= */

    float altitude = 0;

    if (ms_ok) {

      ms5611.read();

      // PRESSURE INCLUDED HERE
      pressure =
        ms5611.getPressure();

      temperature =
        ms5611.getTemperature();

      altitude =
        ms5611.getAltitude()
        - baselineAltitude;

      // smooth altitude
      filteredAltitude =
        0.9 * filteredAltitude +
        0.1 * altitude;
    }

    /* =========================================
       IMU
    ========================================= */

    imu::Vector<3> euler =
      bno.getVector(
        Adafruit_BNO055::VECTOR_EULER
      );

    imu::Vector<3> accel =
      bno.getVector(
        Adafruit_BNO055::VECTOR_LINEARACCEL
      );

    float roll = euler.x();
    float pitch = euler.y();
    float yaw = euler.z();

    float accelZ = accel.z();

    /* =========================================
       LIGHT SENSOR
    ========================================= */

    int light =
      analogRead(LIGHT_PIN);

    /* =========================================
       FLIGHT LOGIC
    ========================================= */

    updateFlightState(
      filteredAltitude,
      accelZ
    );

    /* =========================================
       OUTPUTS
    ========================================= */

    updateLEDs();

    updateDisplay(
      filteredAltitude,
      roll,
      pitch,
      yaw
    );

    /* =========================================
       SERIAL OUTPUT
    ========================================= */

    Serial.print(now);
    Serial.print(",");

    Serial.print(state);
    Serial.print(",");

    Serial.print(filteredAltitude);
    Serial.print(",");

  
    Serial.print(pressure);
    Serial.print(",");

    Serial.print(",");
    Serial.print(verticalSpeed);

    Serial.print(accelZ);

    Serial.println();

    /* =========================================
       SD LOGGING
    ========================================= */

    logData(
      now,
      filteredAltitude,
      roll,
      pitch,
      yaw,
      accelZ,
      light
    );
  }
}