#include <FastAccelStepper.h>
#include <math.h>
#if defined(__AVR__)
#include <avr/pgmspace.h>
#else
#include <cstring>
#define PROGMEM
#define memcpy_P memcpy
#endif

// Eric You: ONE FUYU FPB45 axis, Arduino Mega 2560, DM556.
// D6 -> PUL+, D8 -> DIR+, GND -> PUL- and DIR-. ENA unchanged.
// NC switches: RIGHT -> D52, LEFT -> D53; both COM -> Arduino GND.
// No SPI library/devices on D52/D53. No automatic movement at startup.
// Existing calibration; valid only if driver remains at 1600 pulses/rev.
const byte STEP_PIN = 6;
const byte DIR_PIN = 8;
const byte RIGHT_PIN = 52;
const byte LEFT_PIN = 53;
const float PULSES_PER_MM = 1600.0f / 70.0f;
const float JOG_MM = 5.0f;
const float BACKOFF_MM = 5.0f;
const float SEEK_SPEED = 20.0f;  // mm/s
const float LATCH_SPEED = 5.0f; // faster final approach, user requested
const float JOG_SPEED = 5.0f;
const float ACCEL = 100.0f;      // mm/s^2
const float MAX_SEARCH_MM = 1100.0f; // bound for the nominal 1000 mm rail
const float MAX_LATCH_MM = 10.0f;
// Confirmed by the December 17 calibration: positive pulses move LEFT.
const bool CONFIRMED_POSITIVE_IS_RIGHT = false;
const int32_t REFERENCE_TRAVEL_STEPS = 20465; // 895.34375 mm
const byte TEST_TRAVERSALS = 10;             // five round trips
const float TEST_SPEED = 1000.0f;            // user confirmed successful 1000 mm/s test
const float TEST_ACCEL = 2000.0f;            // mm/s^2
const float END_GUARD_MM = 10.0f;            // fast motion stops this far inside
const float PROBE_EXTRA_MM = 10.0f;          // bounded slow switch approach
const float ERROR_LIMIT_MM = 2.0f;           // stop experiment if endpoint error exceeds this
const unsigned long SETTLE_MS = 20;
const int MOVE_FAILED = 0;
const int MOVE_COMPLETE = 1;
const int SWITCH_HIT = 2;

FastAccelStepperEngine engine;
FastAccelStepper *stepper = NULL;
bool armed = false;
bool faulted = false;
bool directionKnown = false;
bool positiveJogSeen = false;
bool positiveIsRight = true;
float measuredTravelMm = -1.0f;
byte completedTraversals = 0;
int32_t endpointErrors[TEST_TRAVERSALS] = {0};
bool testComplete = false;
unsigned long lastMoveDurationMs = 0;

bool isOpen(byte pin) { return digitalRead(pin) == HIGH; }
int32_t mmToSteps(float mm) { return (int32_t)lroundf(mm * PULSES_PER_MM); }

void haltPulses() {
  if (stepper != NULL) {
    // Unlike forceStop(), this clears the queued pulses immediately.
    // Snapshot is approximate; all results are commanded-step estimates.
    int32_t snapshot = stepper->getCurrentPosition();
    stepper->forceStopAndNewPosition(snapshot);
  }
}

void fail(const __FlashStringHelper *message) {
  haltPulses();
  armed = false;
  faulted = true;
  directionKnown = false;
  positiveJogSeen = false;
  measuredTravelMm = -1.0f;
  Serial.print(F("STOP / FAULT: "));
  Serial.println(message);
  Serial.println(F("Normal commands locked. Inspect, power motor OFF, recenter if needed."));
  Serial.println(F("A rearms only with both switches CLOSED. T will home again before testing."));
}

bool abortRequested() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'X' || c == 'x') {
      fail(F("User abort. Position/travel invalidated."));
      return true;
    }
    // Other commands received DURING motion are discarded, never queued.
  }
  return false;
}

bool waitInput(byte pin, int wantedState) {
  unsigned long started = millis();
  while (millis() - started < SETTLE_MS) {
    if (abortRequested()) return false;
    if (digitalRead(pin) != wantedState) {
      fail(F("Switch state unstable or did not release. Check wiring/mechanics."));
      return false;
    }
    delay(1);
  }
  return true;
}

bool bothClosed() {
  if (isOpen(LEFT_PIN) || isOpen(RIGHT_PIN)) {
    fail(F("Both inputs must be CLOSED / released before this command."));
    return false;
  }
  unsigned long start = millis();
  while (millis() - start < SETTLE_MS) {
    if (abortRequested()) return false;
    if (isOpen(LEFT_PIN) || isOpen(RIGHT_PIN)) {
      fail(F("An input opened during the preflight check."));
      return false;
    }
    delay(1);
  }
  return true;
}

void printStatus() {
  Serial.print(F("LEFT D53="));
  Serial.print(isOpen(LEFT_PIN) ? F("OPEN") : F("CLOSED"));
  Serial.print(F(" | RIGHT D52="));
  Serial.print(isOpen(RIGHT_PIN) ? F("OPEN") : F("CLOSED"));
  Serial.print(F(" | armed=")); Serial.print(armed ? F("yes") : F("no"));
  Serial.print(F(" | direction="));
  if (!directionKnown) Serial.print(F("unconfirmed"));
  else Serial.print(positiveIsRight ? F("+ is RIGHT") : F("+ is LEFT"));
  Serial.print(F(" | travel mm="));
  if (measuredTravelMm < 0) Serial.println(F("not measured"));
  else Serial.println(measuredTravelMm, 3);
}

// expectedPin: destination switch we deliberately seek, or -1 for fixed move.
// departingPin: switch we are moving AWAY from during a bounded 5 mm backoff.
// All triggers are inspected RAW, without delaying the stop for debounce.
int moveCheckedWithAccel(int32_t delta, float speed, float acceleration, int expectedPin, int departingPin) {
  if (!armed || faulted || stepper == NULL) return MOVE_FAILED;
  if (stepper->isRunning() || delta == 0) {
    fail(F("Invalid movement state.")); return MOVE_FAILED;
  }
  for (byte n = 0; n < 2; ++n) {
    byte pin = n == 0 ? LEFT_PIN : RIGHT_PIN;
    if (isOpen(pin) && pin != departingPin) {
      fail(F("Unexpected open input before movement.")); return MOVE_FAILED;
    }
  }
  if (departingPin >= 0 && (float)labs(delta) / PULSES_PER_MM > BACKOFF_MM + 0.05f) {
    fail(F("Retreat exceeds allowed backoff.")); return MOVE_FAILED;
  }
  if (speed <= 0 || speed > TEST_SPEED || acceleration <= 0 || acceleration > TEST_ACCEL) {
    fail(F("Requested speed/acceleration exceeds test limits.")); return MOVE_FAILED;
  }
  if (stepper->setSpeedInHz((uint32_t)lroundf(speed * PULSES_PER_MM)) != 0 ||
      stepper->setAcceleration((int32_t)lroundf(acceleration * PULSES_PER_MM)) != 0) {
    fail(F("Speed/acceleration rejected.")); return MOVE_FAILED;
  }
  int32_t startPos = stepper->getCurrentPosition();
  unsigned long started = millis();
  unsigned long timeoutMs = (unsigned long)(1000.0f * labs(delta) / PULSES_PER_MM / speed) + 5000UL;
  bool departureCleared = departingPin < 0;
  bool releaseTiming = false;
  unsigned long releaseStarted = 0;
  if (stepper->moveTo(startPos + delta) != MOVE_OK) {
    fail(F("Movement command rejected.")); return MOVE_FAILED;
  }
  while (true) {
    if (abortRequested()) return MOVE_FAILED;
    bool leftOpen = isOpen(LEFT_PIN);
    bool rightOpen = isOpen(RIGHT_PIN);
    if (leftOpen && rightOpen) {
      fail(F("Both switches OPEN.")); return MOVE_FAILED;
    }
    // Examine the unexpected input FIRST; wrong direction must fault.
    for (byte n = 0; n < 2; ++n) {
      byte pin = n == 0 ? LEFT_PIN : RIGHT_PIN;
      bool open = n == 0 ? leftOpen : rightOpen;
      if (pin == departingPin && !departureCleared) {
        if (open) releaseTiming = false;
        else if (!releaseTiming) { releaseTiming = true; releaseStarted = millis(); }
        else if (millis() - releaseStarted >= SETTLE_MS) departureCleared = true;
      } else if (open && pin != expectedPin) {
        fail(F("Unexpected switch/wire opened: check direction and wiring."));
        return MOVE_FAILED;
      }
    }
    if (expectedPin >= 0 && isOpen((byte)expectedPin)) {
      haltPulses();
      if (!waitInput((byte)expectedPin, HIGH)) return MOVE_FAILED;
      return SWITCH_HIT;
    }
    if (!stepper->isRunning()) break;
    if (millis() - started > timeoutMs) {
      fail(F("Movement timeout.")); return MOVE_FAILED;
    }
    delay(1);
  }
  lastMoveDurationMs = millis() - started;
  if (expectedPin >= 0) {
    fail(F("Search bound reached without expected switch.")); return MOVE_FAILED;
  }
  if (stepper->getCurrentPosition() != startPos + delta) {
    fail(F("Pulse-count mismatch.")); return MOVE_FAILED;
  }
  if (!bothClosed()) return MOVE_FAILED;
  return MOVE_COMPLETE;
}

int moveChecked(int32_t delta, float speed, int expectedPin, int departingPin) {
  return moveCheckedWithAccel(delta, speed, ACCEL, expectedPin, departingPin);
}

bool retreat(int direction, byte fromPin) {
  return moveChecked(direction * mmToSteps(BACKOFF_MM), JOG_SPEED, -1, fromPin) == MOVE_COMPLETE;
}

bool seek(int direction, byte towardPin, float distance, float speed) {
  return moveChecked(direction * mmToSteps(distance), speed, towardPin, -1) == SWITCH_HIT;
}

void calibrateTravel() {
  if (!armed || faulted || !directionKnown) {
    Serial.println(F("Use A, then +; observe direction and send R or L first."));
    return;
  }
  if (!bothClosed()) return;
  measuredTravelMm = -1.0f;
  int rightSign = positiveIsRight ? 1 : -1;
  int leftSign = -rightSign;
  Serial.println(F("1/6: Seeking LEFT D53 at 20 mm/s. X aborts."));
  if (!seek(leftSign, LEFT_PIN, MAX_SEARCH_MM, SEEK_SPEED)) return;
  Serial.println(F("2/6: Backing off LEFT 5 mm, then relatching at 5 mm/s."));
  if (!retreat(rightSign, LEFT_PIN)) return;
  if (!seek(leftSign, LEFT_PIN, MAX_LATCH_MM, LATCH_SPEED)) return;
  stepper->setCurrentPosition(0); // coordinate zero established ONLY at slow left latch
  Serial.println(F("LEFT reference established: 0 mm."));
  Serial.println(F("3/6: Backing off LEFT 5 mm."));
  if (!retreat(rightSign, LEFT_PIN)) return;
  Serial.println(F("4/6: Seeking RIGHT D52 at 20 mm/s."));
  if (!seek(rightSign, RIGHT_PIN, MAX_SEARCH_MM, SEEK_SPEED)) return;
  Serial.println(F("5/6: Backing off RIGHT 5 mm, then relatching at 5 mm/s."));
  if (!retreat(leftSign, RIGHT_PIN)) return;
  if (!seek(rightSign, RIGHT_PIN, MAX_LATCH_MM, LATCH_SPEED)) return;
  int32_t lengthSteps = rightSign * stepper->getCurrentPosition();
  float lengthMm = lengthSteps / PULSES_PER_MM;
  if (lengthMm <= 2.0f * BACKOFF_MM || lengthMm > MAX_SEARCH_MM) {
    fail(F("Implausible measured travel.")); return;
  }
  Serial.println(F("6/6: Parking 5 mm inside RIGHT trigger point."));
  if (!retreat(leftSign, RIGHT_PIN)) return;
  measuredTravelMm = lengthMm;
  Serial.println(F("=== CALIBRATION COMPLETE ==="));
  Serial.print(F("Switch-to-switch commanded pulses: ")); Serial.println(lengthSteps);
  Serial.print(F("Switch-to-switch travel estimate: ")); Serial.print(lengthMm, 3); Serial.println(F(" mm"));
  Serial.print(F("Positive pulse direction: ")); Serial.println(positiveIsRight ? F("RIGHT") : F("LEFT"));
  Serial.print(F("Current position from LEFT: "));
  Serial.print(rightSign * stepper->getCurrentPosition() / PULSES_PER_MM, 3); Serial.println(F(" mm"));
  Serial.println(F("Verify with a ruler. Result is NOT encoder feedback or high-speed usable travel."));
  Serial.println(F("No EEPROM save. Copy the result before resetting. Send ? to show it again."));
  Serial.println(F("T uses the saved 20465-pulse reference from the confirmed calibration."));
}

// BEGIN GENERATED CSV PROFILE - regenerate with checks/profile/generate_profile.py
struct __attribute__((packed)) CsvMotionRecord { uint32_t ticks; uint8_t steps; int8_t logicalSign; };
const int32_t CSV_CENTRE_STEPS = 10233;
const int32_t CSV_START_STEPS = 2243;
const uint32_t CSV_PERIOD_TICKS = 33999872UL;
const uint16_t CSV_RECORD_COUNT = 1077;
const CsvMotionRecord csvMotion[] PROGMEM = {
  {67224UL, 0, 1},
  {59456UL, 1, 1},
  {39383UL, 1, 1},
  {31689UL, 1, 1},
  {27269UL, 1, 1},
  {24305UL, 1, 1},
  {22137UL, 1, 1},
  {20464UL, 1, 1},
  {19120UL, 1, 1},
  {18011UL, 1, 1},
  {17075UL, 1, 1},
  {16271UL, 1, 1},
  {15572UL, 1, 1},
  {14955UL, 1, 1},
  {14406UL, 1, 1},
  {13914UL, 1, 1},
  {13469UL, 1, 1},
  {13063UL, 1, 1},
  {12694UL, 1, 1},
  {12353UL, 1, 1},
  {12038UL, 1, 1},
  {11746UL, 1, 1},
  {11475UL, 1, 1},
  {11221UL, 1, 1},
  {10984UL, 1, 1},
  {10761UL, 1, 1},
  {10552UL, 1, 1},
  {10353UL, 1, 1},
  {10166UL, 1, 1},
  {9988UL, 1, 1},
  {9820UL, 1, 1},
  {9659UL, 1, 1},
  {9507UL, 1, 1},
  {9361UL, 1, 1},
  {9222UL, 1, 1},
  {9089UL, 1, 1},
  {8962UL, 1, 1},
  {8839UL, 1, 1},
  {8721UL, 1, 1},
  {8609UL, 1, 1},
  {8500UL, 1, 1},
  {8396UL, 1, 1},
  {8295UL, 1, 1},
  {8197UL, 1, 1},
  {8104UL, 1, 1},
  {8013UL, 1, 1},
  {7925UL, 1, 1},
  {7840UL, 1, 1},
  {7758UL, 1, 1},
  {7678UL, 1, 1},
  {7600UL, 1, 1},
  {7526UL, 1, 1},
  {7453UL, 1, 1},
  {7382UL, 1, 1},
  {7313UL, 1, 1},
  {7214UL, 2, 1},
  {7086UL, 2, 1},
  {6967UL, 2, 1},
  {6852UL, 2, 1},
  {6743UL, 2, 1},
  {6640UL, 2, 1},
  {6540UL, 2, 1},
  {6444UL, 2, 1},
  {6354UL, 2, 1},
  {6267UL, 2, 1},
  {6184UL, 2, 1},
  {6102UL, 2, 1},
  {6026UL, 2, 1},
  {5950UL, 2, 1},
  {5880UL, 2, 1},
  {5809UL, 2, 1},
  {5743UL, 2, 1},
  {5663UL, 3, 1},
  {5570UL, 3, 1},
  {5483UL, 3, 1},
  {5399UL, 3, 1},
  {5318UL, 3, 1},
  {5242UL, 3, 1},
  {5169UL, 3, 1},
  {5098UL, 3, 1},
  {5031UL, 3, 1},
  {4966UL, 3, 1},
  {4903UL, 3, 1},
  {4843UL, 3, 1},
  {4785UL, 3, 1},
  {4729UL, 3, 1},
  {4674UL, 3, 1},
  {4623UL, 3, 1},
  {4564UL, 4, 1},
  {4499UL, 4, 1},
  {4437UL, 4, 1},
  {4378UL, 4, 1},
  {4320UL, 4, 1},
  {4266UL, 4, 1},
  {4214UL, 4, 1},
  {4162UL, 4, 1},
  {4112UL, 4, 1},
  {4066UL, 4, 1},
  {4020UL, 4, 1},
  {3975UL, 4, 1},
  {3927UL, 5, 1},
  {3876UL, 5, 1},
  {3826UL, 5, 1},
  {3778UL, 5, 1},
  {3733UL, 5, 1},
  {3688UL, 5, 1},
  {3645UL, 5, 1},
  {3604UL, 5, 1},
  {3565UL, 5, 1},
  {3525UL, 5, 1},
  {3488UL, 5, 1},
  {3452UL, 5, 1},
  {3414UL, 6, 1},
  {3372UL, 6, 1},
  {3334UL, 6, 1},
  {3295UL, 6, 1},
  {3259UL, 6, 1},
  {3224UL, 6, 1},
  {3186UL, 7, 1},
  {3148UL, 7, 1},
  {3110UL, 7, 1},
  {3075UL, 7, 1},
  {3040UL, 7, 1},
  {3006UL, 7, 1},
  {2974UL, 7, 1},
  {2943UL, 7, 1},
  {2910UL, 8, 1},
  {2876UL, 8, 1},
  {2844UL, 8, 1},
  {2812UL, 8, 1},
  {2784UL, 7, 1},
  {2757UL, 8, 1},
  {2726UL, 9, 1},
  {2696UL, 8, 1},
  {2670UL, 8, 1},
  {2642UL, 9, 1},
  {2614UL, 9, 1},
  {2586UL, 9, 1},
  {2560UL, 9, 1},
  {2534UL, 9, 1},
  {2509UL, 9, 1},
  {2483UL, 10, 1},
  {2458UL, 9, 1},
  {2435UL, 10, 1},
  {2409UL, 10, 1},
  {2386UL, 10, 1},
  {2363UL, 10, 1},
  {2339UL, 11, 1},
  {2314UL, 11, 1},
  {2293UL, 10, 1},
  {2271UL, 11, 1},
  {2249UL, 11, 1},
  {2227UL, 11, 1},
  {2207UL, 11, 1},
  {2186UL, 12, 1},
  {2164UL, 12, 1},
  {2143UL, 12, 1},
  {2124UL, 11, 1},
  {2106UL, 11, 1},
  {2088UL, 12, 1},
  {2068UL, 13, 1},
  {2049UL, 12, 1},
  {2031UL, 13, 1},
  {2012UL, 13, 1},
  {1994UL, 13, 1},
  {1976UL, 14, 1},
  {1957UL, 14, 1},
  {1940UL, 13, 1},
  {1923UL, 14, 1},
  {1906UL, 14, 1},
  {1889UL, 15, 1},
  {1872UL, 14, 1},
  {1856UL, 15, 1},
  {1839UL, 16, 1},
  {1822UL, 15, 1},
  {1807UL, 15, 1},
  {1791UL, 16, 1},
  {1776UL, 15, 1},
  {1761UL, 16, 1},
  {1746UL, 16, 1},
  {1731UL, 17, 1},
  {1716UL, 17, 1},
  {1701UL, 18, 1},
  {1686UL, 17, 1},
  {1672UL, 17, 1},
  {1658UL, 19, 1},
  {1643UL, 18, 1},
  {1629UL, 20, 1},
  {1614UL, 20, 1},
  {1600UL, 19, 1},
  {1586UL, 21, 1},
  {1572UL, 20, 1},
  {1558UL, 22, 1},
  {1544UL, 21, 1},
  {1531UL, 21, 1},
  {1518UL, 21, 1},
  {1505UL, 22, 1},
  {1492UL, 23, 1},
  {1479UL, 22, 1},
  {1467UL, 22, 1},
  {1455UL, 22, 1},
  {1443UL, 24, 1},
  {1431UL, 22, 1},
  {1420UL, 22, 1},
  {1409UL, 23, 1},
  {1398UL, 23, 1},
  {1387UL, 23, 1},
  {1376UL, 26, 1},
  {1365UL, 23, 1},
  {1355UL, 23, 1},
  {1345UL, 24, 1},
  {1335UL, 24, 1},
  {1325UL, 24, 1},
  {1315UL, 27, 1},
  {1304UL, 30, 1},
  {1293UL, 27, 1},
  {1283UL, 27, 1},
  {1273UL, 29, 1},
  {1263UL, 26, 1},
  {1254UL, 28, 1},
  {1244UL, 30, 1},
  {1234UL, 31, 1},
  {1224UL, 31, 1},
  {1214UL, 32, 1},
  {1204UL, 34, 1},
  {1194UL, 33, 1},
  {1184UL, 36, 1},
  {1174UL, 33, 1},
  {1165UL, 32, 1},
  {1156UL, 36, 1},
  {1146UL, 38, 1},
  {1137UL, 32, 1},
  {1129UL, 31, 1},
  {1121UL, 35, 1},
  {1112UL, 40, 1},
  {1103UL, 35, 1},
  {1095UL, 34, 1},
  {1087UL, 39, 1},
  {1078UL, 42, 1},
  {1069UL, 41, 1},
  {1061UL, 36, 1},
  {1053UL, 43, 1},
  {1044UL, 46, 1},
  {1035UL, 47, 1},
  {1026UL, 47, 1},
  {1018UL, 39, 1},
  {1011UL, 39, 1},
  {1004UL, 40, 1},
  {997UL, 40, 1},
  {990UL, 43, 1},
  {983UL, 41, 1},
  {976UL, 45, 1},
  {969UL, 42, 1},
  {962UL, 49, 1},
  {955UL, 41, 1},
  {949UL, 39, 1},
  {943UL, 45, 1},
  {936UL, 52, 1},
  {929UL, 45, 1},
  {923UL, 43, 1},
  {917UL, 47, 1},
  {911UL, 43, 1},
  {905UL, 51, 1},
  {898UL, 58, 1},
  {891UL, 54, 1},
  {884UL, 63, 1},
  {877UL, 53, 1},
  {873UL, 64, 1},
  {873UL, 64, 1},
  {874UL, 64, 1},
  {873UL, 64, 1},
  {873UL, 64, 1},
  {874UL, 64, 1},
  {873UL, 64, 1},
  {874UL, 64, 1},
  {873UL, 48, 1},
  {879UL, 51, 1},
  {885UL, 47, 1},
  {891UL, 49, 1},
  {897UL, 45, 1},
  {903UL, 48, 1},
  {910UL, 58, 1},
  {917UL, 42, 1},
  {923UL, 48, 1},
  {930UL, 50, 1},
  {937UL, 45, 1},
  {944UL, 51, 1},
  {952UL, 54, 1},
  {960UL, 48, 1},
  {967UL, 39, 1},
  {974UL, 50, 1},
  {982UL, 43, 1},
  {989UL, 40, 1},
  {996UL, 41, 1},
  {1003UL, 37, 1},
  {1010UL, 41, 1},
  {1018UL, 45, 1},
  {1026UL, 38, 1},
  {1034UL, 46, 1},
  {1043UL, 42, 1},
  {1051UL, 37, 1},
  {1059UL, 40, 1},
  {1067UL, 34, 1},
  {1075UL, 40, 1},
  {1084UL, 40, 1},
  {1093UL, 38, 1},
  {1102UL, 38, 1},
  {1111UL, 37, 1},
  {1120UL, 36, 1},
  {1129UL, 35, 1},
  {1138UL, 34, 1},
  {1147UL, 34, 1},
  {1156UL, 32, 1},
  {1165UL, 33, 1},
  {1174UL, 30, 1},
  {1183UL, 31, 1},
  {1192UL, 30, 1},
  {1201UL, 29, 1},
  {1210UL, 29, 1},
  {1220UL, 33, 1},
  {1230UL, 28, 1},
  {1240UL, 32, 1},
  {1251UL, 31, 1},
  {1261UL, 26, 1},
  {1271UL, 30, 1},
  {1282UL, 29, 1},
  {1293UL, 29, 1},
  {1304UL, 27, 1},
  {1315UL, 28, 1},
  {1326UL, 26, 1},
  {1337UL, 26, 1},
  {1348UL, 25, 1},
  {1359UL, 25, 1},
  {1371UL, 28, 1},
  {1384UL, 27, 1},
  {1396UL, 24, 1},
  {1408UL, 24, 1},
  {1420UL, 25, 1},
  {1433UL, 24, 1},
  {1445UL, 22, 1},
  {1457UL, 22, 1},
  {1470UL, 24, 1},
  {1483UL, 22, 1},
  {1496UL, 22, 1},
  {1509UL, 20, 1},
  {1521UL, 20, 1},
  {1534UL, 20, 1},
  {1547UL, 21, 1},
  {1561UL, 20, 1},
  {1575UL, 21, 1},
  {1589UL, 19, 1},
  {1603UL, 19, 1},
  {1617UL, 19, 1},
  {1631UL, 18, 1},
  {1646UL, 20, 1},
  {1662UL, 19, 1},
  {1677UL, 18, 1},
  {1692UL, 17, 1},
  {1707UL, 17, 1},
  {1722UL, 17, 1},
  {1738UL, 18, 1},
  {1755UL, 17, 1},
  {1771UL, 16, 1},
  {1787UL, 15, 1},
  {1802UL, 16, 1},
  {1820UL, 17, 1},
  {1838UL, 16, 1},
  {1856UL, 16, 1},
  {1874UL, 15, 1},
  {1892UL, 15, 1},
  {1909UL, 14, 1},
  {1927UL, 14, 1},
  {1946UL, 15, 1},
  {1965UL, 14, 1},
  {1984UL, 13, 1},
  {2002UL, 13, 1},
  {2021UL, 13, 1},
  {2040UL, 13, 1},
  {2060UL, 13, 1},
  {2081UL, 13, 1},
  {2101UL, 12, 1},
  {2121UL, 12, 1},
  {2142UL, 12, 1},
  {2164UL, 12, 1},
  {2184UL, 11, 1},
  {2205UL, 11, 1},
  {2226UL, 11, 1},
  {2249UL, 11, 1},
  {2270UL, 10, 1},
  {2291UL, 10, 1},
  {2312UL, 10, 1},
  {2336UL, 10, 1},
  {2358UL, 10, 1},
  {2382UL, 10, 1},
  {2406UL, 10, 1},
  {2430UL, 9, 1},
  {2455UL, 10, 1},
  {2482UL, 10, 1},
  {2508UL, 9, 1},
  {2534UL, 9, 1},
  {2560UL, 9, 1},
  {2588UL, 9, 1},
  {2614UL, 8, 1},
  {2642UL, 9, 1},
  {2670UL, 8, 1},
  {2698UL, 8, 1},
  {2726UL, 8, 1},
  {2756UL, 8, 1},
  {2783UL, 7, 1},
  {2814UL, 8, 1},
  {2843UL, 7, 1},
  {2873UL, 7, 1},
  {2902UL, 7, 1},
  {2934UL, 7, 1},
  {2965UL, 7, 1},
  {2999UL, 7, 1},
  {3033UL, 7, 1},
  {3068UL, 7, 1},
  {3105UL, 7, 1},
  {3143UL, 7, 1},
  {3180UL, 6, 1},
  {3215UL, 6, 1},
  {3250UL, 6, 1},
  {3288UL, 6, 1},
  {3327UL, 6, 1},
  {3367UL, 6, 1},
  {3405UL, 5, 1},
  {3444UL, 6, 1},
  {3485UL, 5, 1},
  {3524UL, 5, 1},
  {3563UL, 5, 1},
  {3604UL, 5, 1},
  {3646UL, 5, 1},
  {3691UL, 5, 1},
  {3736UL, 5, 1},
  {3783UL, 5, 1},
  {3833UL, 5, 1},
  {3878UL, 4, 1},
  {3926UL, 5, 1},
  {3976UL, 4, 1},
  {4022UL, 4, 1},
  {4068UL, 4, 1},
  {4117UL, 4, 1},
  {4168UL, 4, 1},
  {4221UL, 4, 1},
  {4275UL, 4, 1},
  {4332UL, 4, 1},
  {4391UL, 4, 1},
  {4453UL, 4, 1},
  {4517UL, 4, 1},
  {4576UL, 3, 1},
  {4628UL, 3, 1},
  {4682UL, 3, 1},
  {4737UL, 3, 1},
  {4796UL, 3, 1},
  {4855UL, 3, 1},
  {4918UL, 3, 1},
  {4983UL, 3, 1},
  {5050UL, 3, 1},
  {5121UL, 3, 1},
  {5194UL, 3, 1},
  {5270UL, 3, 1},
  {5351UL, 3, 1},
  {5434UL, 3, 1},
  {5523UL, 3, 1},
  {5614UL, 3, 1},
  {5712UL, 3, 1},
  {5797UL, 2, 1},
  {5867UL, 2, 1},
  {5940UL, 2, 1},
  {6018UL, 2, 1},
  {6096UL, 2, 1},
  {6178UL, 2, 1},
  {6264UL, 2, 1},
  {6354UL, 2, 1},
  {6446UL, 2, 1},
  {6546UL, 2, 1},
  {6646UL, 2, 1},
  {6755UL, 2, 1},
  {6866UL, 2, 1},
  {6986UL, 2, 1},
  {7110UL, 2, 1},
  {7208UL, 1, 1},
  {7276UL, 1, 1},
  {7345UL, 1, 1},
  {7417UL, 1, 1},
  {7491UL, 1, 1},
  {7566UL, 1, 1},
  {7646UL, 1, 1},
  {7726UL, 1, 1},
  {7809UL, 1, 1},
  {7896UL, 1, 1},
  {7986UL, 1, 1},
  {8077UL, 1, 1},
  {8173UL, 1, 1},
  {8272UL, 1, 1},
  {8375UL, 1, 1},
  {8482UL, 1, 1},
  {8592UL, 1, 1},
  {8708UL, 1, 1},
  {8828UL, 1, 1},
  {8954UL, 1, 1},
  {9084UL, 1, 1},
  {9220UL, 1, 1},
  {9364UL, 1, 1},
  {9513UL, 1, 1},
  {9671UL, 1, 1},
  {9836UL, 1, 1},
  {10010UL, 1, 1},
  {10194UL, 1, 1},
  {10388UL, 1, 1},
  {10594UL, 1, 1},
  {10813UL, 1, 1},
  {11045UL, 1, 1},
  {11293UL, 1, 1},
  {11559UL, 1, 1},
  {11845UL, 1, 1},
  {12152UL, 1, 1},
  {12486UL, 1, 1},
  {12847UL, 1, 1},
  {13244UL, 1, 1},
  {13678UL, 1, 1},
  {14158UL, 1, 1},
  {14693UL, 1, 1},
  {15293UL, 1, 1},
  {15975UL, 1, 1},
  {16755UL, 1, 1},
  {17662UL, 1, 1},
  {18736UL, 1, 1},
  {20032UL, 1, 1},
  {21643UL, 1, 1},
  {23717UL, 1, 1},
  {26535UL, 1, 1},
  {30688UL, 1, 1},
  {37754UL, 1, 1},
  {54836UL, 1, 1},
  {640UL, 1, 1},
  {7168047UL, 0, -1},
  {54836UL, 1, -1},
  {37754UL, 1, -1},
  {30688UL, 1, -1},
  {26535UL, 1, -1},
  {23717UL, 1, -1},
  {21643UL, 1, -1},
  {20032UL, 1, -1},
  {18736UL, 1, -1},
  {17662UL, 1, -1},
  {16755UL, 1, -1},
  {15974UL, 1, -1},
  {15294UL, 1, -1},
  {14693UL, 1, -1},
  {14158UL, 1, -1},
  {13678UL, 1, -1},
  {13243UL, 1, -1},
  {12848UL, 1, -1},
  {12486UL, 1, -1},
  {12152UL, 1, -1},
  {11845UL, 1, -1},
  {11559UL, 1, -1},
  {11293UL, 1, -1},
  {11045UL, 1, -1},
  {10813UL, 1, -1},
  {10594UL, 1, -1},
  {10388UL, 1, -1},
  {10194UL, 1, -1},
  {10010UL, 1, -1},
  {9836UL, 1, -1},
  {9671UL, 1, -1},
  {9513UL, 1, -1},
  {9364UL, 1, -1},
  {9220UL, 1, -1},
  {9084UL, 1, -1},
  {8953UL, 1, -1},
  {8828UL, 1, -1},
  {8708UL, 1, -1},
  {8593UL, 1, -1},
  {8482UL, 1, -1},
  {8375UL, 1, -1},
  {8272UL, 1, -1},
  {8173UL, 1, -1},
  {8077UL, 1, -1},
  {7985UL, 1, -1},
  {7896UL, 1, -1},
  {7810UL, 1, -1},
  {7726UL, 1, -1},
  {7645UL, 1, -1},
  {7567UL, 1, -1},
  {7491UL, 1, -1},
  {7417UL, 1, -1},
  {7345UL, 1, -1},
  {7276UL, 1, -1},
  {7208UL, 1, -1},
  {7110UL, 2, -1},
  {6986UL, 2, -1},
  {6866UL, 2, -1},
  {6754UL, 2, -1},
  {6648UL, 2, -1},
  {6544UL, 2, -1},
  {6448UL, 2, -1},
  {6353UL, 2, -1},
  {6264UL, 2, -1},
  {6178UL, 2, -1},
  {6096UL, 2, -1},
  {6017UL, 2, -1},
  {5941UL, 2, -1},
  {5867UL, 2, -1},
  {5796UL, 2, -1},
  {5729UL, 2, -1},
  {5662UL, 2, -1},
  {5584UL, 3, -1},
  {5492UL, 3, -1},
  {5406UL, 3, -1},
  {5324UL, 3, -1},
  {5244UL, 3, -1},
  {5170UL, 3, -1},
  {5096UL, 3, -1},
  {5028UL, 3, -1},
  {4961UL, 3, -1},
  {4897UL, 3, -1},
  {4835UL, 3, -1},
  {4776UL, 3, -1},
  {4719UL, 3, -1},
  {4663UL, 3, -1},
  {4611UL, 3, -1},
  {4558UL, 3, -1},
  {4509UL, 3, -1},
  {4453UL, 4, -1},
  {4391UL, 4, -1},
  {4332UL, 4, -1},
  {4276UL, 4, -1},
  {4220UL, 4, -1},
  {4168UL, 4, -1},
  {4117UL, 4, -1},
  {4069UL, 4, -1},
  {4021UL, 4, -1},
  {3976UL, 4, -1},
  {3926UL, 5, -1},
  {3873UL, 5, -1},
  {3823UL, 5, -1},
  {3774UL, 5, -1},
  {3727UL, 5, -1},
  {3681UL, 5, -1},
  {3638UL, 5, -1},
  {3596UL, 5, -1},
  {3555UL, 5, -1},
  {3515UL, 5, -1},
  {3478UL, 5, -1},
  {3437UL, 6, -1},
  {3394UL, 6, -1},
  {3354UL, 6, -1},
  {3313UL, 6, -1},
  {3276UL, 6, -1},
  {3238UL, 6, -1},
  {3203UL, 6, -1},
  {3168UL, 6, -1},
  {3135UL, 6, -1},
  {3100UL, 7, -1},
  {3063UL, 7, -1},
  {3028UL, 7, -1},
  {2994UL, 7, -1},
  {2961UL, 7, -1},
  {2929UL, 7, -1},
  {2898UL, 7, -1},
  {2869UL, 7, -1},
  {2837UL, 8, -1},
  {2805UL, 8, -1},
  {2775UL, 8, -1},
  {2744UL, 8, -1},
  {2715UL, 8, -1},
  {2688UL, 8, -1},
  {2658UL, 9, -1},
  {2629UL, 9, -1},
  {2600UL, 9, -1},
  {2572UL, 9, -1},
  {2546UL, 9, -1},
  {2518UL, 10, -1},
  {2490UL, 10, -1},
  {2463UL, 10, -1},
  {2436UL, 10, -1},
  {2412UL, 10, -1},
  {2386UL, 10, -1},
  {2365UL, 9, -1},
  {2341UL, 11, -1},
  {2316UL, 11, -1},
  {2292UL, 11, -1},
  {2269UL, 11, -1},
  {2246UL, 11, -1},
  {2224UL, 11, -1},
  {2204UL, 11, -1},
  {2181UL, 12, -1},
  {2160UL, 12, -1},
  {2138UL, 12, -1},
  {2119UL, 11, -1},
  {2100UL, 12, -1},
  {2079UL, 13, -1},
  {2059UL, 12, -1},
  {2041UL, 12, -1},
  {2023UL, 12, -1},
  {2005UL, 13, -1},
  {1986UL, 14, -1},
  {1966UL, 14, -1},
  {1949UL, 13, -1},
  {1930UL, 15, -1},
  {1912UL, 14, -1},
  {1894UL, 15, -1},
  {1877UL, 14, -1},
  {1860UL, 15, -1},
  {1843UL, 15, -1},
  {1826UL, 16, -1},
  {1809UL, 15, -1},
  {1793UL, 17, -1},
  {1776UL, 16, -1},
  {1760UL, 16, -1},
  {1745UL, 16, -1},
  {1729UL, 18, -1},
  {1713UL, 17, -1},
  {1698UL, 17, -1},
  {1683UL, 18, -1},
  {1668UL, 18, -1},
  {1653UL, 18, -1},
  {1639UL, 18, -1},
  {1625UL, 18, -1},
  {1611UL, 19, -1},
  {1597UL, 19, -1},
  {1583UL, 20, -1},
  {1569UL, 21, -1},
  {1555UL, 19, -1},
  {1542UL, 21, -1},
  {1529UL, 19, -1},
  {1517UL, 19, -1},
  {1505UL, 21, -1},
  {1492UL, 21, -1},
  {1480UL, 21, -1},
  {1468UL, 21, -1},
  {1456UL, 22, -1},
  {1444UL, 22, -1},
  {1432UL, 23, -1},
  {1420UL, 24, -1},
  {1408UL, 23, -1},
  {1397UL, 22, -1},
  {1386UL, 24, -1},
  {1375UL, 23, -1},
  {1364UL, 25, -1},
  {1353UL, 24, -1},
  {1342UL, 27, -1},
  {1330UL, 29, -1},
  {1318UL, 29, -1},
  {1307UL, 25, -1},
  {1297UL, 27, -1},
  {1286UL, 30, -1},
  {1275UL, 29, -1},
  {1264UL, 31, -1},
  {1253UL, 31, -1},
  {1242UL, 33, -1},
  {1231UL, 31, -1},
  {1221UL, 31, -1},
  {1211UL, 31, -1},
  {1201UL, 33, -1},
  {1191UL, 33, -1},
  {1181UL, 34, -1},
  {1171UL, 35, -1},
  {1161UL, 36, -1},
  {1151UL, 36, -1},
  {1142UL, 32, -1},
  {1133UL, 36, -1},
  {1124UL, 34, -1},
  {1115UL, 39, -1},
  {1106UL, 33, -1},
  {1098UL, 36, -1},
  {1089UL, 41, -1},
  {1080UL, 37, -1},
  {1072UL, 35, -1},
  {1064UL, 40, -1},
  {1056UL, 34, -1},
  {1049UL, 34, -1},
  {1042UL, 35, -1},
  {1035UL, 35, -1},
  {1028UL, 37, -1},
  {1020UL, 47, -1},
  {1012UL, 36, -1},
  {1005UL, 43, -1},
  {997UL, 47, -1},
  {989UL, 43, -1},
  {982UL, 39, -1},
  {975UL, 46, -1},
  {968UL, 38, -1},
  {962UL, 38, -1},
  {956UL, 39, -1},
  {949UL, 53, -1},
  {941UL, 51, -1},
  {934UL, 44, -1},
  {928UL, 40, -1},
  {922UL, 47, -1},
  {915UL, 53, -1},
  {908UL, 51, -1},
  {901UL, 55, -1},
  {894UL, 54, -1},
  {887UL, 57, -1},
  {880UL, 57, -1},
  {874UL, 64, -1},
  {873UL, 64, -1},
  {873UL, 64, -1},
  {874UL, 64, -1},
  {873UL, 64, -1},
  {873UL, 64, -1},
  {874UL, 64, -1},
  {873UL, 64, -1},
  {874UL, 64, -1},
  {877UL, 43, -1},
  {883UL, 47, -1},
  {889UL, 51, -1},
  {895UL, 46, -1},
  {901UL, 50, -1},
  {907UL, 43, -1},
  {913UL, 50, -1},
  {920UL, 55, -1},
  {927UL, 45, -1},
  {933UL, 42, -1},
  {939UL, 43, -1},
  {945UL, 39, -1},
  {951UL, 44, -1},
  {958UL, 48, -1},
  {965UL, 42, -1},
  {972UL, 48, -1},
  {980UL, 51, -1},
  {988UL, 44, -1},
  {995UL, 40, -1},
  {1002UL, 42, -1},
  {1010UL, 48, -1},
  {1018UL, 39, -1},
  {1025UL, 38, -1},
  {1032UL, 36, -1},
  {1039UL, 37, -1},
  {1047UL, 45, -1},
  {1056UL, 43, -1},
  {1064UL, 34, -1},
  {1071UL, 33, -1},
  {1079UL, 42, -1},
  {1088UL, 39, -1},
  {1097UL, 41, -1},
  {1106UL, 36, -1},
  {1115UL, 40, -1},
  {1124UL, 33, -1},
  {1132UL, 32, -1},
  {1140UL, 32, -1},
  {1149UL, 36, -1},
  {1158UL, 32, -1},
  {1167UL, 34, -1},
  {1176UL, 30, -1},
  {1185UL, 34, -1},
  {1195UL, 34, -1},
  {1205UL, 33, -1},
  {1215UL, 32, -1},
  {1225UL, 31, -1},
  {1235UL, 31, -1},
  {1245UL, 30, -1},
  {1255UL, 29, -1},
  {1265UL, 28, -1},
  {1275UL, 29, -1},
  {1286UL, 31, -1},
  {1297UL, 28, -1},
  {1308UL, 30, -1},
  {1320UL, 30, -1},
  {1331UL, 24, -1},
  {1341UL, 25, -1},
  {1352UL, 28, -1},
  {1364UL, 26, -1},
  {1375UL, 24, -1},
  {1386UL, 24, -1},
  {1397UL, 23, -1},
  {1408UL, 23, -1},
  {1420UL, 26, -1},
  {1433UL, 25, -1},
  {1445UL, 22, -1},
  {1457UL, 23, -1},
  {1469UL, 22, -1},
  {1481UL, 20, -1},
  {1493UL, 23, -1},
  {1506UL, 21, -1},
  {1519UL, 23, -1},
  {1533UL, 21, -1},
  {1546UL, 21, -1},
  {1559UL, 19, -1},
  {1572UL, 20, -1},
  {1585UL, 19, -1},
  {1599UL, 20, -1},
  {1613UL, 19, -1},
  {1627UL, 19, -1},
  {1641UL, 18, -1},
  {1655UL, 18, -1},
  {1669UL, 17, -1},
  {1683UL, 18, -1},
  {1698UL, 18, -1},
  {1714UL, 18, -1},
  {1729UL, 17, -1},
  {1745UL, 17, -1},
  {1760UL, 16, -1},
  {1776UL, 17, -1},
  {1792UL, 16, -1},
  {1808UL, 15, -1},
  {1824UL, 16, -1},
  {1840UL, 14, -1},
  {1856UL, 16, -1},
  {1874UL, 15, -1},
  {1891UL, 15, -1},
  {1909UL, 15, -1},
  {1927UL, 14, -1},
  {1945UL, 15, -1},
  {1964UL, 14, -1},
  {1982UL, 14, -1},
  {2002UL, 14, -1},
  {2021UL, 13, -1},
  {2039UL, 13, -1},
  {2059UL, 13, -1},
  {2079UL, 13, -1},
  {2099UL, 12, -1},
  {2118UL, 12, -1},
  {2138UL, 12, -1},
  {2159UL, 12, -1},
  {2180UL, 11, -1},
  {2199UL, 11, -1},
  {2220UL, 11, -1},
  {2241UL, 11, -1},
  {2263UL, 11, -1},
  {2285UL, 11, -1},
  {2307UL, 10, -1},
  {2330UL, 11, -1},
  {2355UL, 11, -1},
  {2379UL, 10, -1},
  {2402UL, 10, -1},
  {2427UL, 10, -1},
  {2452UL, 10, -1},
  {2477UL, 9, -1},
  {2500UL, 9, -1},
  {2527UL, 10, -1},
  {2554UL, 9, -1},
  {2581UL, 9, -1},
  {2607UL, 9, -1},
  {2636UL, 9, -1},
  {2663UL, 8, -1},
  {2690UL, 8, -1},
  {2717UL, 8, -1},
  {2746UL, 8, -1},
  {2774UL, 8, -1},
  {2805UL, 8, -1},
  {2836UL, 8, -1},
  {2866UL, 7, -1},
  {2895UL, 7, -1},
  {2925UL, 7, -1},
  {2956UL, 7, -1},
  {2988UL, 7, -1},
  {3020UL, 7, -1},
  {3055UL, 7, -1},
  {3090UL, 7, -1},
  {3126UL, 7, -1},
  {3164UL, 7, -1},
  {3201UL, 6, -1},
  {3235UL, 6, -1},
  {3271UL, 6, -1},
  {3308UL, 6, -1},
  {3346UL, 6, -1},
  {3386UL, 6, -1},
  {3428UL, 6, -1},
  {3466UL, 5, -1},
  {3503UL, 5, -1},
  {3541UL, 5, -1},
  {3580UL, 5, -1},
  {3620UL, 5, -1},
  {3663UL, 5, -1},
  {3705UL, 5, -1},
  {3751UL, 5, -1},
  {3797UL, 5, -1},
  {3846UL, 5, -1},
  {3896UL, 5, -1},
  {3948UL, 5, -1},
  {3998UL, 4, -1},
  {4042UL, 4, -1},
  {4089UL, 4, -1},
  {4137UL, 4, -1},
  {4187UL, 4, -1},
  {4240UL, 4, -1},
  {4292UL, 4, -1},
  {4350UL, 4, -1},
  {4407UL, 4, -1},
  {4468UL, 4, -1},
  {4523UL, 3, -1},
  {4572UL, 3, -1},
  {4622UL, 3, -1},
  {4675UL, 3, -1},
  {4729UL, 3, -1},
  {4785UL, 3, -1},
  {4843UL, 3, -1},
  {4903UL, 3, -1},
  {4965UL, 3, -1},
  {5031UL, 3, -1},
  {5098UL, 3, -1},
  {5169UL, 3, -1},
  {5242UL, 3, -1},
  {5319UL, 3, -1},
  {5399UL, 3, -1},
  {5482UL, 3, -1},
  {5571UL, 3, -1},
  {5662UL, 3, -1},
  {5744UL, 2, -1},
  {5809UL, 2, -1},
  {5880UL, 2, -1},
  {5950UL, 2, -1},
  {6026UL, 2, -1},
  {6102UL, 2, -1},
  {6184UL, 2, -1},
  {6266UL, 2, -1},
  {6354UL, 2, -1},
  {6446UL, 2, -1},
  {6539UL, 2, -1},
  {6640UL, 2, -1},
  {6742UL, 2, -1},
  {6852UL, 2, -1},
  {6967UL, 2, -1},
  {7087UL, 2, -1},
  {7181UL, 1, -1},
  {7246UL, 1, -1},
  {7313UL, 1, -1},
  {7382UL, 1, -1},
  {7453UL, 1, -1},
  {7526UL, 1, -1},
  {7600UL, 1, -1},
  {7679UL, 1, -1},
  {7757UL, 1, -1},
  {7840UL, 1, -1},
  {7925UL, 1, -1},
  {8013UL, 1, -1},
  {8104UL, 1, -1},
  {8197UL, 1, -1},
  {8295UL, 1, -1},
  {8396UL, 1, -1},
  {8500UL, 1, -1},
  {8609UL, 1, -1},
  {8721UL, 1, -1},
  {8840UL, 1, -1},
  {8961UL, 1, -1},
  {9089UL, 1, -1},
  {9222UL, 1, -1},
  {9361UL, 1, -1},
  {9507UL, 1, -1},
  {9659UL, 1, -1},
  {9820UL, 1, -1},
  {9988UL, 1, -1},
  {10166UL, 1, -1},
  {10353UL, 1, -1},
  {10552UL, 1, -1},
  {10761UL, 1, -1},
  {10984UL, 1, -1},
  {11221UL, 1, -1},
  {11475UL, 1, -1},
  {11746UL, 1, -1},
  {12039UL, 1, -1},
  {12352UL, 1, -1},
  {12694UL, 1, -1},
  {13063UL, 1, -1},
  {13469UL, 1, -1},
  {13914UL, 1, -1},
  {14406UL, 1, -1},
  {14955UL, 1, -1},
  {15572UL, 1, -1},
  {16271UL, 1, -1},
  {17075UL, 1, -1},
  {18011UL, 1, -1},
  {19120UL, 1, -1},
  {20464UL, 1, -1},
  {22137UL, 1, -1},
  {24305UL, 1, -1},
  {27269UL, 1, -1},
  {31689UL, 1, -1},
  {39382UL, 1, -1},
  {59457UL, 1, -1},
  {640UL, 1, -1},
  {66584UL, 0, 1},
};
// END GENERATED CSV PROFILE

// Coordinates presented to the user increase RIGHT, even though motor + is LEFT.
int32_t logicalPosition() {
  return (positiveIsRight ? 1 : -1) * stepper->getCurrentPosition();
}

bool moveLogical(int32_t target, float speed, float acceleration) {
  int sign = positiveIsRight ? 1 : -1;
  int32_t rawDelta = sign * target - stepper->getCurrentPosition();
  if (rawDelta == 0) return bothClosed();
  return moveCheckedWithAccel(rawDelta, speed, acceleration, -1, -1) == MOVE_COMPLETE;
}

void printTestSummary() {
  Serial.println(F("=== TEN-TRAVERSAL SUMMARY ==="));
  Serial.print(F("Completed legs: ")); Serial.print(completedTraversals);
  Serial.print(F(" / ")); Serial.println(TEST_TRAVERSALS);
  Serial.print(F("Run: ")); Serial.println(testComplete ? F("COMPLETE") : F("INCOMPLETE / NOT RUN"));
  if (completedTraversals == 0) return;
  float sum = 0, sumSq = 0, maxAbs = 0;
  float rightSum = 0, leftSum = 0;
  byte rightCount = 0, leftCount = 0;
  for (byte i = 0; i < completedTraversals; ++i) {
    float errorMm = endpointErrors[i] / PULSES_PER_MM;
    sum += errorMm;
    sumSq += errorMm * errorMm;
    if (fabsf(errorMm) > maxAbs) maxAbs = fabsf(errorMm);
    if ((i % 2) == 0) { rightSum += errorMm; ++rightCount; }
    else { leftSum += errorMm; ++leftCount; }
  }
  Serial.print(F("Mean endpoint error mm: ")); Serial.println(sum / completedTraversals, 4);
  Serial.print(F("RMS endpoint error mm: ")); Serial.println(sqrtf(sumSq / completedTraversals), 4);
  Serial.print(F("Max absolute endpoint error mm: ")); Serial.println(maxAbs, 4);
  if (rightCount) { Serial.print(F("Mean at RIGHT mm: ")); Serial.println(rightSum / rightCount, 4); }
  if (leftCount) { Serial.print(F("Mean at LEFT mm: ")); Serial.println(leftSum / leftCount, 4); }
  Serial.println(F("Errors are slow switch-trigger coordinates minus endpoint reference."));
  Serial.println(F("Origin is corrected AFTER each logged probe: per-leg repeatability, not free-running drift."));
  Serial.println(F("Switch repeatability and slow-probe error are included. No encoder feedback."));
}

bool performTravelTest() {
  if (!bothClosed()) return false;
  const int rightSign = positiveIsRight ? 1 : -1;
  const int leftSign = -rightSign;
  const int32_t guardSteps = mmToSteps(END_GUARD_MM);
  if (REFERENCE_TRAVEL_STEPS <= 2 * guardSteps) {
    fail(F("Invalid reference travel/guard settings.")); return false;
  }
  Serial.println(F("Initial LEFT homing at 20 mm/s, then 5 mm/s relatch. X aborts."));
  if (!seek(leftSign, LEFT_PIN, MAX_SEARCH_MM, SEEK_SPEED)) return false;
  if (!retreat(rightSign, LEFT_PIN)) return false;
  if (!seek(leftSign, LEFT_PIN, MAX_LATCH_MM, LATCH_SPEED)) return false;
  stepper->setCurrentPosition(0);
  if (!retreat(rightSign, LEFT_PIN)) return false;
  if (!moveLogical(guardSteps, SEEK_SPEED, ACCEL)) return false;

  const float fastDistance = (REFERENCE_TRAVEL_STEPS - 2 * guardSteps) / PULSES_PER_MM;
  const float theoreticalPeak = fminf(TEST_SPEED, sqrtf(TEST_ACCEL * fastDistance));
  const float theoreticalCruise = fmaxf(0.0f, fastDistance - theoreticalPeak * theoreticalPeak / TEST_ACCEL);
  Serial.print(F("Reference travel mm: ")); Serial.println(REFERENCE_TRAVEL_STEPS / PULSES_PER_MM, 4);
  Serial.print(F("Fast segment distance mm: ")); Serial.println(fastDistance, 4);
  Serial.print(F("Commanded max speed mm/s: ")); Serial.println(TEST_SPEED, 1);
  Serial.print(F("Commanded acceleration mm/s^2: ")); Serial.println(TEST_ACCEL, 1);
  Serial.print(F("Nominal reachable peak mm/s: ")); Serial.println(theoreticalPeak, 1);
  Serial.print(F("Nominal constant-speed distance mm: ")); Serial.println(theoreticalCruise, 4);
  Serial.print(F("Endpoint error stop threshold mm: ")); Serial.println(ERROR_LIMIT_MM, 3);
  Serial.println(F("CSV,leg,end,fast_pulse_ms,target_speed_mm_s,accel_mm_s2,trigger_x_mm,error_steps,error_mm"));

  for (byte leg = 0; leg < TEST_TRAVERSALS; ++leg) {
    const bool goingRight = (leg % 2) == 0;
    const int32_t referenceEndpoint = goingRight ? REFERENCE_TRAVEL_STEPS : 0;
    const int32_t fastTarget = goingRight ? REFERENCE_TRAVEL_STEPS - guardSteps : guardSteps;
    const byte endPin = goingRight ? RIGHT_PIN : LEFT_PIN;
    const int towardSign = goingRight ? rightSign : leftSign;
    const int awaySign = -towardSign;
    Serial.print(F("Leg ")); Serial.print(leg + 1);
    Serial.println(goingRight ? F(" -> RIGHT: fast traverse, full stop, slow probe")
                             : F(" -> LEFT: fast traverse, full stop, slow probe"));
    // No Serial prints during the high-speed segment. Both limits are fault inputs.
    if (!moveLogical(fastTarget, TEST_SPEED, TEST_ACCEL)) return false;
    const unsigned long fastMs = lastMoveDurationMs;
    if (!seek(towardSign, endPin, END_GUARD_MM + PROBE_EXTRA_MM, LATCH_SPEED)) return false;
    const int32_t triggerX = logicalPosition();
    const int32_t errorSteps = triggerX - referenceEndpoint;
    const float errorMm = errorSteps / PULSES_PER_MM;
    endpointErrors[leg] = errorSteps;
    completedTraversals = leg + 1;
    Serial.print(F("CSV,")); Serial.print(leg + 1);
    Serial.print(goingRight ? F(",RIGHT,") : F(",LEFT,")); Serial.print(fastMs);
    Serial.print(','); Serial.print(TEST_SPEED, 1);
    Serial.print(','); Serial.print(TEST_ACCEL, 1);
    Serial.print(','); Serial.print(triggerX / PULSES_PER_MM, 4);
    Serial.print(','); Serial.print(errorSteps);
    Serial.print(','); Serial.println(errorMm, 4);
    if (fabsf(errorMm) > ERROR_LIMIT_MM) {
      fail(F("Endpoint error exceeded 2 mm. Inspect before running again.")); return false;
    }
    // Record first; only THEN correct this endpoint's coordinate for the next leg.
    // Each leg is measured from the preceding physical endpoint reference.
    stepper->setCurrentPosition(rightSign * referenceEndpoint);
    if (!retreat(awaySign, endPin)) return false;
    if (leg + 1 < TEST_TRAVERSALS) {
      if (!moveLogical(fastTarget, SEEK_SPEED, ACCEL)) return false;
    }
  }
  measuredTravelMm = REFERENCE_TRAVEL_STEPS / PULSES_PER_MM;
  Serial.println(F("Ten traversals finished. Parked 5 mm inside LEFT endpoint."));
  return true;
}

void runTravelTest() {
  if (!armed || faulted || !directionKnown) {
    Serial.println(F("Not ready. Send A to arm before T.")); return;
  }
  completedTraversals = 0;
  testComplete = false;
  for (byte i = 0; i < TEST_TRAVERSALS; ++i) endpointErrors[i] = 0;
  measuredTravelMm = -1.0f;
  testComplete = performTravelTest();
  printTestSummary();
  armed = false; // another run requires deliberate A followed by T
  Serial.println(F("Disarmed. S repeats summary. A then T starts a NEW run."));
}

const float CSV_TRANSFER_SPEED = 100.0f;
const float CSV_TRANSFER_ACCEL = 1000.0f;
int32_t checkedProfileErrors[10] = {0};
byte checkedProfiles = 0;
byte uncheckedProfiles = 0;
int32_t uncheckedBatchError = 0;
bool uncheckedErrorValid = false;
bool profileRunComplete = false;
uint32_t lastProfileElapsedUs = 0;
uint16_t profileInjectedPauses = 0;

bool profileSafety() {
  if (abortRequested()) return false;
  if (isOpen(LEFT_PIN) || isOpen(RIGHT_PIN)) {
    fail(F("Limit/wire opened during CSV playback.")); return false;
  }
  return true;
}

// Replay CSV pulse times through the low-level queue. No high-level ramp at
// CSV row boundaries: acceleration/cruise/braking remain one continuous motion.
// Flash table keeps pulse events within 2 us of the rounded-step CSV trajectory.
// A 10-cycle batch is one continuous queue stream, with no intermediate probing.
bool playCsvCycles(byte repetitions) {
  if (!armed || faulted || !directionKnown || stepper->isRunning() || repetitions == 0) return false;
  if (logicalPosition() != CSV_START_STEPS || !bothClosed()) {
    if (!faulted) fail(F("CSV playback must start at the defined parking position."));
    return false;
  }
  const int32_t guard = mmToSteps(END_GUARD_MM);
  if (CSV_START_STEPS < guard || CSV_CENTRE_STEPS > REFERENCE_TRAVEL_STEPS - guard) {
    fail(F("CSV profile outside guarded travel.")); return false;
  }
  stepper->resumeCommands(); // low-level API needs explicit rearm after homing stop
  uint16_t index = 0;
  byte cycle = 0;
  uint32_t pauseRemaining = 0;
  int8_t pauseSign = 1;
  bool pending = false, started = false;
  stepper_command_s command;
  uint32_t startedUs = 0;
  const uint32_t timeoutUs = (CSV_PERIOD_TICKS / 16UL) * repetitions + 2000000UL;
  profileInjectedPauses = 0;
  while (cycle < repetitions || pending || pauseRemaining) {
    if (!profileSafety()) return false;
    if (started && !stepper->isQueueRunning()) {
      fail(F("CSV queue underrun: timing invalid. Run stopped.")); return false;
    }
    if (started && (uint32_t)(micros() - startedUs) > timeoutUs) {
      fail(F("CSV streaming timeout.")); return false;
    }
    if (!pending) {
      if (pauseRemaining) {
        uint32_t chunk = pauseRemaining > 65535UL ? 65535UL : pauseRemaining;
        if (pauseRemaining > chunk && pauseRemaining - chunk < 800UL)
          chunk -= 800UL - (pauseRemaining - chunk);
        command.ticks = (uint16_t)chunk;
        command.steps = 0;
        command.count_up = positiveIsRight ? pauseSign > 0 : pauseSign < 0;
        pauseRemaining -= chunk;
      } else {
        CsvMotionRecord record;
        memcpy_P(&record, &csvMotion[index], sizeof(record));
        ++index;
        if (index == CSV_RECORD_COUNT) { index = 0; ++cycle; }
        if (record.steps == 0) {
          pauseRemaining = record.ticks;
          pauseSign = record.logicalSign;
          continue;
        }
        command.ticks = (uint16_t)record.ticks;
        command.steps = record.steps;
        command.count_up = positiveIsRight ? record.logicalSign > 0 : record.logicalSign < 0;
      }
      pending = true;
    }
    // false prevents silent restart if a race drains the queue unexpectedly.
    AqeResultCode result = stepper->addQueueEntry(&command, false);
    if (result == AQE_OK) { pending = false; continue; }
    if (result == AQE_DIR_CHANGE_PAUSE_INJECTED) { ++profileInjectedPauses; continue; }
    if (result == AQE_QUEUE_FULL) {
      if (!started) {
        if (stepper->addQueueEntry(NULL, true) != AQE_OK) {
          fail(F("Could not start CSV queue.")); return false;
        }
        startedUs = micros(); started = true;
      }
      delayMicroseconds(5);
      continue;
    }
    fail(F("CSV queue rejected command; check FastAccelStepper 2.0.1.")); return false;
  }
  if (!started) {
    if (stepper->addQueueEntry(NULL, true) != AQE_OK) {
      fail(F("Could not start final CSV queue.")); return false;
    }
    startedUs = micros(); started = true;
  }
  while (stepper->isQueueRunning()) {
    if (!profileSafety()) return false;
    if ((uint32_t)(micros() - startedUs) > timeoutUs) {
      fail(F("CSV playback timeout.")); return false;
    }
    delayMicroseconds(20);
  }
  lastProfileElapsedUs = (uint32_t)(micros() - startedUs);
  if (!profileSafety()) return false;
  if (logicalPosition() != CSV_START_STEPS) {
    fail(F("CSV net commanded position mismatch.")); return false;
  }
  uint32_t nominalUs = (CSV_PERIOD_TICKS / 16UL) * repetitions;
  int32_t timingDifference = (int32_t)lastProfileElapsedUs - (int32_t)nominalUs;
  if (labs(timingDifference) > 5000L) {
    fail(F("CSV duration differs by over 5 ms; timing invalid.")); return false;
  }
  return true;
}

bool homeForCsv() {
  if (!bothClosed()) return false;
  int rightSign = positiveIsRight ? 1 : -1;
  Serial.println(F("Homing LEFT for CSV test, then positioning at profile start."));
  if (!seek(-rightSign, LEFT_PIN, MAX_SEARCH_MM, SEEK_SPEED)) return false;
  if (!retreat(rightSign, LEFT_PIN)) return false;
  if (!seek(-rightSign, LEFT_PIN, MAX_LATCH_MM, LATCH_SPEED)) return false;
  stepper->setCurrentPosition(0);
  if (!retreat(rightSign, LEFT_PIN)) return false;
  return moveLogical(CSV_START_STEPS, CSV_TRANSFER_SPEED, CSV_TRANSFER_ACCEL);
}

bool probeCsvError(int32_t *error) {
  const int rightSign = positiveIsRight ? 1 : -1;
  if (!moveLogical(mmToSteps(END_GUARD_MM), CSV_TRANSFER_SPEED, CSV_TRANSFER_ACCEL)) return false;
  if (!seek(-rightSign, LEFT_PIN, END_GUARD_MM + PROBE_EXTRA_MM, LATCH_SPEED)) return false;
  *error = logicalPosition(); // expected LEFT coordinate is zero; log BEFORE correction
  return true;
}

void printCsvError(byte rep, int32_t error, bool batch) {
  Serial.print(batch ? F("BATCH_ERROR,10,") : F("PROFILE_ERROR,"));
  if (!batch) { Serial.print(rep); Serial.print(','); }
  Serial.print(error); Serial.print(','); Serial.println(error / PULSES_PER_MM, 4);
}

bool finishCsvCheck(int32_t error) {
  if (fabsf(error / PULSES_PER_MM) > ERROR_LIMIT_MM) {
    fail(F("CSV endpoint error exceeded 2 mm.")); return false;
  }
  stepper->setCurrentPosition(0); // only AFTER recording the measured residual
  int rightSign = positiveIsRight ? 1 : -1;
  if (!retreat(rightSign, LEFT_PIN)) return false;
  return moveLogical(CSV_START_STEPS, CSV_TRANSFER_SPEED, CSV_TRANSFER_ACCEL);
}

void printProfileSummary() {
  Serial.println(F("=== CSV PROFILE SUMMARY ==="));
  Serial.print(F("Run: ")); Serial.println(profileRunComplete ? F("COMPLETE") : F("INCOMPLETE / NOT RUN"));
  Serial.print(F("Individually checked repetitions: ")); Serial.println(checkedProfiles);
  if (checkedProfiles) {
    float sum = 0, squares = 0, maxError = 0;
    for (byte i = 0; i < checkedProfiles; ++i) {
      float e = checkedProfileErrors[i] / PULSES_PER_MM;
      sum += e; squares += e * e; if (fabsf(e) > maxError) maxError = fabsf(e);
    }
    Serial.print(F("Individual mean/RMS/maxabs mm: ")); Serial.print(sum / checkedProfiles, 4);
    Serial.print(','); Serial.print(sqrtf(squares / checkedProfiles), 4);
    Serial.print(','); Serial.println(maxError, 4);
  }
  Serial.print(F("Uncorrected cycles confirmed as full batch: ")); Serial.println(uncheckedProfiles);
  if (uncheckedErrorValid) {
    Serial.print(F("Residual after all ten consecutive cycles mm: "));
    Serial.println(uncheckedBatchError / PULSES_PER_MM, 4);
  }
  Serial.println(F("Residual includes profile AND transfers to/from LEFT switch; no centre encoder."));
  Serial.println(F("No radiation/source output is controlled. This is a mechanical playback test."));
}

bool doCsvMode(bool individual, bool batch) {
  if (individual) {
    if (!homeForCsv()) return false;
    for (byte i = 0; i < 10; ++i) {
      Serial.print(F("Checked CSV cycle ")); Serial.println(i + 1);
      if (!playCsvCycles(1)) return false;
      Serial.print(F("PROFILE_TIMING_US,")); Serial.print(i + 1); Serial.print(','); Serial.println(lastProfileElapsedUs);
      int32_t error;
      if (!probeCsvError(&error)) return false;
      checkedProfileErrors[i] = error; checkedProfiles = i + 1;
      printCsvError(i + 1, error, false);
      if (!finishCsvCheck(error)) return false;
    }
  }
  if (batch) {
    if (!homeForCsv()) return false; // fresh initial reference, then no correction within batch
    Serial.println(F("Starting TEN consecutive CSV cycles; no intermediate error checks or re-referencing."));
    if (!playCsvCycles(10)) return false;
    uncheckedProfiles = 10;
    Serial.print(F("BATCH_TIMING_US,10,")); Serial.println(lastProfileElapsedUs);
    if (!probeCsvError(&uncheckedBatchError)) return false;
    uncheckedErrorValid = true;
    printCsvError(10, uncheckedBatchError, true);
    if (!finishCsvCheck(uncheckedBatchError)) return false;
  }
  return true;
}

void runCsvTest(char mode) {
  if (!armed || faulted || !directionKnown) {
    Serial.println(F("Send A to arm before B/P/U.")); return;
  }
  checkedProfiles = 0; uncheckedProfiles = 0; uncheckedErrorValid = false; profileRunComplete = false;
  Serial.println(F("Selected: Fitted, requested 1 s, detector shift 0 cm."));
  Serial.println(F("CSV positions relative to rail midpoint; commanded centre 447.69375 mm."));
  Serial.println(F("Start/return 98.13125 mm; CSV peak 801.488899 mm/s; dwell 0.438680 s."));
  Serial.println(F("Cycle 2.124992 s. Requested exposure label is NOT stationary dwell."));
  Serial.println(F("PROFILE_ERROR/BATCH_ERROR columns: repetition count,error_steps,error_mm"));
  profileRunComplete = doCsvMode(mode != 'U', mode != 'P');
  armed = false;
  printProfileSummary();
  Serial.println(F("Disarmed at profile start on success. V repeats CSV summary."));
}


void printMenu() {
  Serial.println(F("ONE-AXIS rail calibration, traversal and CSV motion tests: STEP D6, DIR D8, LEFT D53, RIGHT D52"));
  Serial.println(F("Start near middle with both switches released. Motor power is manual; Arduino does not control ENA."));
  Serial.println(F("A = arm (no motion), uses confirmed +LEFT; + / - = optional 5 mm jog"));
  Serial.println(F("After observing + jog: R = + moved RIGHT; L = + moved LEFT (no motion)"));
  Serial.println(F("T = home then 10 traversals at 1000 mm/s, 2000 mm/s^2; X = abort"));
  Serial.println(F("B = CSV: 10 individually checked + 10 consecutive; P = first mode only; U = batch only"));
  Serial.println(F("V = CSV summary. Selected Fitted/1s/0cm case, relative to rail midpoint."));
  Serial.println(F("C = optional slow recalibration; ? = status; H = help; S = last test summary"));
  Serial.println(F("Fast segment ends 10 mm inside each end; final probing is 5 mm/s."));
  Serial.println(F("Send ONE command at a time. No movement at startup. Software is not an emergency stop."));
}

void setup() {
  Serial.begin(115200);
  pinMode(LEFT_PIN, INPUT_PULLUP);
  pinMode(RIGHT_PIN, INPUT_PULLUP);
  engine.init();
  stepper = engine.stepperConnectToPin(STEP_PIN);
  if (stepper == NULL) {
    fail(F("FastAccelStepper initialization failed.")); return;
  }
  stepper->setDirectionPin(DIR_PIN, true, 50); // matches original sketch
  stepper->setAutoEnable(false); // ENA terminals are not controlled by Arduino
  stepper->setCurrentPosition(0); // temporary pulse origin, NOT a homed position
  printMenu();
  printStatus();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\r' || c == '\n' || c == ' ') return;
  if (c == 'X' || c == 'x') { fail(F("User abort/disarm.")); return; }
  if (c == '?' || c == 'H' || c == 'h') {
    if (c != '?') printMenu();
    printStatus(); return;
  }
  if (stepper == NULL) { Serial.println(F("Initialization failed. Reset after fixing setup.")); return; }
  if (c == 'A' || c == 'a') {
    if (stepper->isRunning()) return;
    if (!bothClosed()) return;
    faulted = false; armed = true; directionKnown = true; positiveJogSeen = false;
    positiveIsRight = CONFIRMED_POSITIVE_IS_RIGHT;
    measuredTravelMm = -1.0f;
    stepper->setCurrentPosition(0);
    Serial.println(F("Armed: + pulses move LEFT. B = both CSV modes (20 cycles); T = fast traversals."));
  } else if (c == '+' || c == '-') {
    if (!armed || faulted) { Serial.println(F("Not armed: send A first.")); return; }
    if (!bothClosed()) return;
    measuredTravelMm = -1.0f;
    int sign = c == '+' ? 1 : -1;
    if (moveChecked(sign * mmToSteps(JOG_MM), JOG_SPEED, -1, -1) == MOVE_COMPLETE) {
      if (c == '+') positiveJogSeen = true;
      Serial.println(F("Jog complete. For + jog: R if it moved RIGHT; L if LEFT."));
    }
  } else if (c == 'R' || c == 'r' || c == 'L' || c == 'l') {
    if (!armed || faulted || !positiveJogSeen) {
      Serial.println(F("Complete and observe a + jog first.")); return;
    }
    positiveIsRight = c == 'R' || c == 'r';
    directionKnown = true; measuredTravelMm = -1.0f;
    printStatus();
    Serial.println(F("Send C to calibrate both ends. X aborts."));
  } else if (c == 'B' || c == 'b') runCsvTest('B');
  else if (c == 'P' || c == 'p') runCsvTest('P');
  else if (c == 'U' || c == 'u') runCsvTest('U');
  else if (c == 'V' || c == 'v') printProfileSummary();
  else if (c == 'T' || c == 't') runTravelTest();
  else if (c == 'S' || c == 's') printTestSummary();
  else if (c == 'C' || c == 'c') calibrateTravel();
  else Serial.println(F("Unknown command. H = help."));
}
