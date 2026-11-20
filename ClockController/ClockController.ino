/**
 * Clock controller based on a BKA30D-R5 / VID28-05 dual shaft stepper motor
 * Datasheet at https://cdck-file-uploads-europe1.s3.dualstack.eu-west-1.amazonaws.com/arduino/original/3X/b/0/b0aa1434329fd55ba59f10d853612d71be1a5b07.pdf
 */

// INCLUDES
// AccelStepper library for stepper motor control
// https://www.airspayce.com/mikem/arduino/AccelStepper/
#include <AccelStepper.h>
// For connecting to NTP time server
#include <ESP8266WiFi.h>
#include <coredecls.h>
#include <EEPROM.h>
// Class for BKA30D pulse sequence control
#include "BKA30D.h"

// CONSTANTS
// The total number of steps required for one complete revolution of the stepper shaft
// From datasheet, in partial step mode each step = 1/3 of a degree, so NUM_STEPS = 360 * 3
constexpr uint16_t NUM_STEPS = 1080;
// There are 12 hours on the clock, so to move one hour requires NUM_STEPS / 12
constexpr uint16_t STEPS_PER_HOUR = NUM_STEPS / 12;
// Each minute is one sixtieth of a revolution.
constexpr uint16_t STEPS_PER_MINUTE = NUM_STEPS / 60;
// Sensor pin connected to this pin will be used to calibrate position of hands
constexpr byte sensorPin = A0;
// Threshold value used to determine whether sensor is obscured by hand
constexpr uint16_t threshold = 500;
// Wi-Fi credentials to retrieve time from NTP server
constexpr const char *wifiSSID     = "vodafone1236D8";
constexpr const char *wifiPassword = "q3TGpAbgHL7KaYsp";

// GLOBALS
// Motor Control
// When viewed from front and shaft on the right hand side, BKA30D-R5 pins are as follows:
//    ______________
//   / B1 B2  A3 A4 \
//  |          (O)   |
//   \_B4 B3__A2 A1_/
//
// As A2/3 and B2/3 are always driven together, only 6 GPIO pins are needed.
BKA30DStepper minuteMotor(D1, D2, D5);
BKA30DStepper hourMotor(D4, D6, D7);
// Stepper wrappers to work around limitation that you can't pass 
// instance methods to the AccelStepper constructor  
void hourStepForward()   { hourMotor.stepForward(); }
void hourStepBackward()  { hourMotor.stepBackward(); }
void minuteStepForward() { minuteMotor.stepForward(); }
void minuteStepBackward(){ minuteMotor.stepBackward(); }
// Create AccelStepper based on wrapper functions above
AccelStepper hourStepper(hourStepForward, hourStepBackward);
AccelStepper minuteStepper(minuteStepForward, minuteStepBackward);

// D0 only supports pinMode(overridePin, INPUT_PULLDOWN_16);
// constexpr byte overridePin = D0;
constexpr byte overridePin = D3;

constexpr float HOUR_MAX_SPEED = 200;
constexpr float MINUTE_MAX_SPEED = 400;
constexpr float HOMING_SPEED = 180;
constexpr unsigned long SENSOR_SAMPLE_MS = 5;
constexpr int SENSOR_HYSTERESIS = 20;
constexpr int MIN_SHADOW_STEPS = 2;
constexpr int MIN_SENSOR_RANGE = 4 * SENSOR_HYSTERESIS;
constexpr unsigned long WIFI_RETRY_MS = 30000;
constexpr unsigned long OVERRIDE_DEBOUNCE_MS = 30;
constexpr int OVERRIDE_HOUR_SETTING_ADDRESS = 0;
constexpr byte OVERRIDE_HOUR_TRACK = 0x31;
constexpr byte OVERRIDE_HOUR_SNAP = 0x32;

bool calibrated = false;
bool timeSynchronized = false;
int sensorThreshold = threshold;
bool overrideActive = false;
bool snapOverrideHour = false;
int overrideMinuteOfDay = 10 * 60 + 10;

class ShadowSensor {
  public:
    enum State { Unknown, Clear, Blocked };

    void sample(long position) {
      const unsigned long now = millis();
      if (now - lastSample < SENSOR_SAMPLE_MS) {
        return;
      }
      lastSample = now;

      const int reading = analogRead(sensorPin);
      if (reading < minimum) {
        minimum = reading;
      }
      if (reading > maximum) {
        maximum = reading;
      }
      State detected = stable;
      if (reading <= sensorThreshold - SENSOR_HYSTERESIS) {
        detected = Blocked;
      } else if (reading >= sensorThreshold + SENSOR_HYSTERESIS) {
        detected = Clear;
      }

      if (detected != candidate) {
        candidate = detected;
        firstPosition = position;
        samples = 0;
      }
      if (candidate != stable && ++samples >= 2) {
        stable = candidate;
        edgePosition = firstPosition;
      }
    }

    State stable = Unknown;
    long edgePosition = 0;
    int minimum = 1023;
    int maximum = 0;

  private:
    State candidate = Unknown;
    long firstPosition = 0;
    unsigned long lastSample = millis() - SENSOR_SAMPLE_MS;
    byte samples = 0;
};

void stopAtCurrentPosition(AccelStepper &stepper) {
  stepper.setCurrentPosition(stepper.currentPosition());
}

bool clearSensor(bool allowThresholdAdjustment) {
  ShadowSensor sensor;
  const unsigned long started = millis();
  bool moving = false;

  while (millis() - started < 10000) {
    sensor.sample(0);
    if (sensor.stable == ShadowSensor::Clear) {
      stopAtCurrentPosition(hourStepper);
      stopAtCurrentPosition(minuteStepper);
      return true;
    }
    // If the signal stays inside the deadband, sweep to measure its range.
    if (!moving && millis() - started >= 3 * SENSOR_SAMPLE_MS) {
      hourStepper.move(NUM_STEPS);
      minuteStepper.move(-static_cast<long>(NUM_STEPS));
      moving = true;
    }

    hourStepper.run();
    minuteStepper.run();
    if (moving && hourStepper.distanceToGo() == 0 && minuteStepper.distanceToGo() == 0) {
      break;
    }
    yield();
  }

  stopAtCurrentPosition(hourStepper);
  stopAtCurrentPosition(minuteStepper);
  Serial.printf("Sensor did not clear. A0 range: %d-%d, clear level: %d\n",
                sensor.minimum, sensor.maximum, sensorThreshold + SENSOR_HYSTERESIS);
  if (allowThresholdAdjustment &&
      sensor.maximum < sensorThreshold + SENSOR_HYSTERESIS &&
      sensor.maximum - sensor.minimum >= MIN_SENSOR_RANGE) {
    sensorThreshold = sensor.minimum + (sensor.maximum - sensor.minimum) / 2;
    Serial.printf("Using measured sensor threshold on retry: %d\n", sensorThreshold);
  }
  return false;
}

bool calibrateHand(AccelStepper &stepper) {
  ShadowSensor sensor;
  ShadowSensor::State previous = ShadowSensor::Unknown;
  bool hasEntry = false;
  long entry = 0;
  stepper.move(NUM_STEPS * 3L);

  while (stepper.distanceToGo() != 0) {
    sensor.sample(stepper.currentPosition());
    if (previous == ShadowSensor::Clear && sensor.stable == ShadowSensor::Blocked) {
      entry = sensor.edgePosition;
      hasEntry = true;
    }
    if (previous == ShadowSensor::Blocked && sensor.stable == ShadowSensor::Clear && hasEntry) {
      const long width = sensor.edgePosition - entry;
      if (width >= MIN_SHADOW_STEPS && width < NUM_STEPS) {
        const long midpoint = entry + (width + 1) / 2;
        stepper.setCurrentPosition(stepper.currentPosition() - midpoint);
        return true;
      }
      hasEntry = false;
    }
    previous = sensor.stable;
    stepper.run();
    yield();
  }
  return false;
}

void finishMoves() {
  while (hourStepper.distanceToGo() != 0 || minuteStepper.distanceToGo() != 0) {
    hourStepper.run();
    minuteStepper.run();
    yield();
  }
}

bool calibrateClock(bool allowThresholdAdjustment) {
  if (!clearSensor(allowThresholdAdjustment)) {
    Serial.println(F("Calibration failed: sensor did not clear."));
    return false;
  }

  if (!calibrateHand(hourStepper)) {
    Serial.println(F("Calibration failed: hour hand shadow not detected."));
    return false;
  }
  hourStepper.moveTo(NUM_STEPS / 2);
  finishMoves();

  if (!calibrateHand(minuteStepper)) {
    Serial.println(F("Calibration failed: minute hand shadow not detected."));
    return false;
  }
  return true;
}

// Use nonnegative dial coordinates even when the motor position is negative.
long dialPosition(long position) {
  return (position % NUM_STEPS + NUM_STEPS) % NUM_STEPS;
}

void moveHandToDial(AccelStepper &stepper, long target, bool forwardOnly) {
  const long current = stepper.currentPosition();
  long delta = dialPosition(target - dialPosition(current));
  if (!forwardOnly && delta > NUM_STEPS / 2) {
    delta -= NUM_STEPS;
  }
  stepper.moveTo(current + delta);
}

void networkLoop() {
  static unsigned long lastAttempt = millis() - WIFI_RETRY_MS;
  const unsigned long now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    // Wait before retrying if an established connection drops.
    lastAttempt = now;
  } else if (now - lastAttempt >= WIFI_RETRY_MS) {
    lastAttempt = now;
    Serial.println(F("Starting Wi-Fi connection."));
    WiFi.begin(wifiSSID, wifiPassword);
  }
}

void showTime(int minuteOfDay, bool forwardOnly, bool snapHour) {
  const int hour = minuteOfDay / 60;
  const int minute = minuteOfDay % 60;
  const long hourTarget = (hour % 12) * STEPS_PER_HOUR +
                          (snapHour ? 0 : minute * STEPS_PER_HOUR / 60);
  moveHandToDial(hourStepper, hourTarget, forwardOnly);
  moveHandToDial(minuteStepper, minute * STEPS_PER_MINUTE, forwardOnly);
}

void updateClock(bool refresh) {
  if (!timeSynchronized) {
    if (refresh) {
      showTime(0, false, false);
    }
    return;
  }

  static time_t lastSecond = 0;
  static int lastMinuteOfDay = -1;
  static time_t lastMinute = 0;
  const time_t now = time(nullptr);
  if (!refresh && now == lastSecond) {
    return;
  }
  lastSecond = now;

  struct tm localTime;
  if (localtime_r(&now, &localTime) == nullptr) {
    return;
  }
  const int minuteOfDay = localTime.tm_hour * 60 + localTime.tm_min;
  const time_t epochMinute = now / 60;
  if (!refresh && minuteOfDay == lastMinuteOfDay && epochMinute == lastMinute) {
    return;
  }

  const bool consecutive = !refresh && lastMinuteOfDay >= 0 &&
                           minuteOfDay == (lastMinuteOfDay + 1) % (24 * 60) &&
                           epochMinute == lastMinute + 1;
  showTime(minuteOfDay, consecutive, false);
  lastMinuteOfDay = minuteOfDay;
  lastMinute = epochMinute;
  Serial.printf("Current time: %02d:%02d\n", localTime.tm_hour, localTime.tm_min);
}

void setOverride(bool active) {
  overrideActive = active;
  if (active) {
    showTime(overrideMinuteOfDay, false, snapOverrideHour);
    Serial.printf("Override time: %02d:%02d\n", overrideMinuteOfDay / 60, overrideMinuteOfDay % 60);
  } else {
    Serial.println(F("Resuming live time."));
    updateClock(true);
  }
}

void setOverrideHourMode(bool snap) {
  snapOverrideHour = snap;
  EEPROM.write(OVERRIDE_HOUR_SETTING_ADDRESS, snap ? OVERRIDE_HOUR_SNAP : OVERRIDE_HOUR_TRACK);
  if (!EEPROM.commit()) {
    Serial.println(F("Could not save the hour hand mode. It applies until restart."));
  }
  Serial.println(snap ? F("Override hour hand: snap.") : F("Override hour hand: track."));
  if (overrideActive) {
    showTime(overrideMinuteOfDay, false, snapOverrideHour);
  }
}

void handleClockCommand(const char *line) {
  if (strcmp(line, "LIVE") == 0) {
    setOverride(false);
    return;
  }
  if (strcmp(line, "HOUR SNAP") == 0) {
    setOverrideHourMode(true);
    return;
  }
  if (strcmp(line, "HOUR TRACK") == 0) {
    setOverrideHourMode(false);
    return;
  }

  if (strlen(line) == 10 && strncmp(line, "TIME ", 5) == 0 && line[7] == ':' &&
      isDigit(line[5]) && isDigit(line[6]) && isDigit(line[8]) && isDigit(line[9])) {
    const int hour = (line[5] - '0') * 10 + line[6] - '0';
    const int minute = (line[8] - '0') * 10 + line[9] - '0';
    if (hour < 24 && minute < 60) {
      overrideMinuteOfDay = hour * 60 + minute;
      setOverride(true);
      return;
    }
  }
  Serial.println(F("Use TIME HH:MM (24-hour format), LIVE, HOUR SNAP, or HOUR TRACK."));
}

void serviceSerial() {
  static char line[11];
  static byte length = 0;
  static bool tooLong = false;
  // Leave time to service the steppers even when the serial input is busy.
  for (byte count = 0; count < sizeof(line) && Serial.available(); ++count) {
    const char input = Serial.read();
    if (input == '\r' || input == '\n') {
      if (length || tooLong) {
        line[length] = '\0';
        handleClockCommand(tooLong ? "" : line);
      }
      length = 0;
      tooLong = false;
      return;
    }
    if (length < sizeof(line) - 1) {
      line[length++] = input;
    } else {
      tooLong = true;
    }
  }
}

void serviceOverridePin() {
  static bool previousReading = false;
  static bool stable = false;
  static unsigned long changedAt = 0;
  const bool reading = digitalRead(overridePin) == LOW;
  const unsigned long now = millis();
  if (reading != previousReading) {
    previousReading = reading;
    changedAt = now;
  }
  if (reading != stable && now - changedAt >= OVERRIDE_DEBOUNCE_MS) {
    stable = reading;
    if (stable) {
      setOverride(!overrideActive);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println(__FILE__ " " __DATE__);
  pinMode(overridePin, INPUT_PULLUP);
  EEPROM.begin(OVERRIDE_HOUR_SETTING_ADDRESS + 1);
  snapOverrideHour = EEPROM.read(OVERRIDE_HOUR_SETTING_ADDRESS) == OVERRIDE_HOUR_SNAP;

  WiFi.persistent(false);
  WiFi.mode(WIFI_OFF);
  hourStepper.setMaxSpeed(HOMING_SPEED);
  minuteStepper.setMaxSpeed(HOMING_SPEED);
  hourStepper.setAcceleration(1200);
  minuteStepper.setAcceleration(2000);

  Serial.println(F("Calibrating..."));
  calibrated = calibrateClock(true);
  if (!calibrated) {
    Serial.println(F("Retrying calibration once..."));
    calibrated = calibrateClock(false);
  }
  hourStepper.setMaxSpeed(HOUR_MAX_SPEED);
  minuteStepper.setMaxSpeed(MINUTE_MAX_SPEED);
  if (!calibrated) {
    Serial.println(F("Clock stopped after calibration failure."));
    return;
  }

  moveHandToDial(hourStepper, 0, false);
  moveHandToDial(minuteStepper, 0, false);
  finishMoves();
  Serial.println(F("Calibration complete."));

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setOutputPower(17.5);
  settimeofday_cb([](bool fromSntp) {
    if (fromSntp) {
      timeSynchronized = true;
    }
  });
  configTime("GMT0BST,M3.5.0/1,M10.5.0", "pool.ntp.org");
  // Start the first connection promptly, after both hands are parked.
  networkLoop();
}

void loop() {
  if (!calibrated) {
    delay(100);
    return;
  }

  hourStepper.run();
  minuteStepper.run();
  networkLoop();
  serviceSerial();
  serviceOverridePin();
  if (!overrideActive) {
    updateClock(false);
  }
}
