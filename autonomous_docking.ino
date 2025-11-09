/*
 * Safe Ultrasonic Scan Robot
 * Nano 33 IoT + HC-SR04 docking routine
 */

#include <Arduino.h>
#include <math.h>
#include "motor_control.h"
#include "student_functions.h"

// ===================== CONFIGURATION ===================== //

#define TRIG_PIN 11
#define ECHO_PIN 12

// Motion powers (1..9)
const int ROTATE_POWER  = 3;
const int FORWARD_POWER = 5;

// Calibration values
const unsigned long TIME_PER_METER_MS = 1800UL;
const float TIME_PER_DEG_MS = 10.0f;

// Scanning / sampling tuning
const float STEP_DEG = 0.45f;
const int STEP_MS = max(1, (int)(STEP_DEG * TIME_PER_DEG_MS));
const int STEP_SETTLE_MS = 30;
const int NUM_DIFFS = 120;
const int DIST_SAMPLES = 4;
const int CONSISTENT_SUBSET_MIN = 20;
const float EDGE_THRESHOLD_CM = 10.0f;
const float DOCK_DISTANCE_CM = 10.0f;

const unsigned long EDGE_STEP_MS = 150UL;
const unsigned long EDGE_SETTLE_MS = 50UL;
const unsigned long DOCK_STEP_MS = 100UL;
const unsigned long DOCK_SETTLE_MS = 50UL;

// Timeouts
const unsigned long TIMEOUT_INITIAL_MOVE_MS = 20000UL;
const unsigned long TIMEOUT_ROTATE_SCAN_MS = 60000UL;
const unsigned long TIMEOUT_ROTATE_FIND_MS = 30000UL;
const unsigned long TIMEOUT_TRANSLATE_MS = 30000UL;
const unsigned long TIMEOUT_DOCK_MS = 60000UL;

// ===================== STATE & BUFFERS ===================== //

enum RobotState {
  STATE_INIT_POSITION,
  STATE_ROTATE_SCAN,
  STATE_ANALYZE,
  STATE_FORWARD_SHORT,
  STATE_ROTATE_FIND_CLOSEST,
  STATE_FIND_EDGES,
  STATE_DOCK,
  STATE_DONE,
  STATE_ERROR
};

RobotState state = STATE_INIT_POSITION;

// Buffers and runtime vars
float differences[NUM_DIFFS];
int diffCount = 0;
float distanceSamples[DIST_SAMPLES];

float oldDistance = 0.0f;
bool haveOldDistance = false;

unsigned long stateStartMillis = 0;

// Rotation scanning runtime
int scanStepIndex = 0;
const int MAX_SCAN_STEPS = NUM_DIFFS;
bool scanAwaitingSample = false;

// For rotate-find-closest
int rotateClosestSteps = 0;
float minFoundDistance = 99999.0f;
int minFoundIndex = -1;
bool findClosestAwaitingSample = false;

// For translation edges
int leftEdgeSteps = -1;
int rightEdgeSteps = -1;
float prevLeft = 9999.0f;
float prevRight = 9999.0f;

enum EdgePhase {
  EDGE_PHASE_LEFT,
  EDGE_PHASE_RIGHT,
  EDGE_PHASE_CENTERING
};

EdgePhase edgePhase = EDGE_PHASE_LEFT;
bool edgeAwaitingSample = false;
int edgeStepsTaken = 0;
int centerStepsRemaining = 0;

// Motion control
unsigned long motionEndMillis = 0;
unsigned long motionSettleMillis = 0;
bool motionActive = false;

// Control flags
bool rotationPending = false;
bool forwardShortStarted = false;

// ===================== MOTION WRAPPERS ===================== //
void motor_forward()  { go_forward(FORWARD_POWER, 0); }
void motor_turn_left()  { turn_left(ROTATE_POWER, 0); }
void motor_turn_right() { turn_right(ROTATE_POWER, 0); }
void motor_translate_left()  { translate_left(FORWARD_POWER, 0); }
void motor_translate_right() { translate_right(FORWARD_POWER, 0); }

// ===================== UTILITY HELPERS ====================== //

void startTimedMotion(void (*motorFn)(), unsigned long durationMs, unsigned long settleMs = 0) {
  motorFn();
  motionEndMillis = millis() + durationMs;
  motionSettleMillis = motionEndMillis + settleMs;
  motionActive = true;
}

void safeStop() {
  stop();
  motionActive = false;
}

void checkMotionTimeout() {
  if (motionActive && (long)(millis() - motionEndMillis) >= 0) {
    safeStop();
  }
}

bool sampleWindowReady(unsigned long now) {
  return (long)(now - motionSettleMillis) >= 0;
}

float getDistanceFiltered() {
  for (int i = 0; i < DIST_SAMPLES; i++) {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    unsigned long duration = pulseIn(ECHO_PIN, HIGH, 20000UL);
    float d = (duration == 0) ? 400.0f : (duration * 0.017f);
    if (d > 400.0f) d = 400.0f;
    distanceSamples[i] = d;
    delay(5);
  }

  float sum = 0.0f;
  for (int i = 0; i < DIST_SAMPLES; i++) sum += distanceSamples[i];
  float mean = sum / DIST_SAMPLES;

  float var = 0.0f;
  for (int i = 0; i < DIST_SAMPLES; i++) {
    float diff = distanceSamples[i] - mean;
    var += diff * diff;
  }
  var /= DIST_SAMPLES;
  float stddev = sqrt(var);

  float lower = mean - 1.5f * stddev;
  float upper = mean + 1.5f * stddev;

  float filteredSum = 0.0f;
  int count = 0;
  for (int i = 0; i < DIST_SAMPLES; i++) {
    float v = distanceSamples[i];
    if (v >= lower && v <= upper) {
      filteredSum += v;
      count++;
    }
  }

  if (count == 0) return mean;
  return filteredSum / count;
}

void resetEdgeTracking() {
  leftEdgeSteps = -1;
  rightEdgeSteps = -1;
  prevLeft = 9999.0f;
  prevRight = 9999.0f;
  edgePhase = EDGE_PHASE_LEFT;
  edgeAwaitingSample = false;
  edgeStepsTaken = 0;
  centerStepsRemaining = 0;
}

// ===================== SETUP ============================= //

void setup() {
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  motor_init();
  servo_init();

  Serial.println("=== Safe Ultrasonic Scan Robot ===");

  state = STATE_INIT_POSITION;
  stateStartMillis = millis();

  unsigned long moveMs = (unsigned long)(TIME_PER_METER_MS * 1.8f);
  if (moveMs > TIMEOUT_INITIAL_MOVE_MS) moveMs = TIMEOUT_INITIAL_MOVE_MS;
  startTimedMotion(motor_forward, moveMs);
}

// ===================== MAIN LOOP ========================= //

void loop() {
  checkMotionTimeout();
  unsigned long now = millis();

  // Timeout safeguard per state
  if (state != STATE_DONE && state != STATE_ERROR) {
    unsigned long elapsed = now - stateStartMillis;
    if ((state == STATE_INIT_POSITION && elapsed > TIMEOUT_INITIAL_MOVE_MS) ||
        (state == STATE_ROTATE_SCAN && elapsed > TIMEOUT_ROTATE_SCAN_MS) ||
        (state == STATE_ROTATE_FIND_CLOSEST && elapsed > TIMEOUT_ROTATE_FIND_MS) ||
        (state == STATE_FIND_EDGES && elapsed > TIMEOUT_TRANSLATE_MS) ||
        (state == STATE_DOCK && elapsed > TIMEOUT_DOCK_MS)) {
      Serial.println("ERROR: State timeout, entering STATE_ERROR.");
      state = STATE_ERROR;
      safeStop();
    }
  }

  switch (state) {

    // =============== initial translation sequence ===============
    case STATE_INIT_POSITION: {
      if (!motionActive) {
        unsigned long moveMs2 = (unsigned long)(TIME_PER_METER_MS * 1.8f);
        if (moveMs2 > TIMEOUT_INITIAL_MOVE_MS) moveMs2 = TIMEOUT_INITIAL_MOVE_MS;
        startTimedMotion(motor_translate_right, moveMs2);
        state = STATE_ROTATE_SCAN;
        stateStartMillis = now;
        scanStepIndex = 0;
        diffCount = 0;
        haveOldDistance = false;
        scanAwaitingSample = false;
      }
      break;
    }

    // =============== rotate while scanning for consistent region ===============
    case STATE_ROTATE_SCAN: {
      if (scanAwaitingSample && !motionActive && sampleWindowReady(now)) {
        float avg = getDistanceFiltered();
        Serial.print("Scan step "); Serial.print(scanStepIndex);
        Serial.print(" dist "); Serial.println(avg);
        if (haveOldDistance) {
          float diff = avg - oldDistance;
          if (diffCount < NUM_DIFFS) differences[diffCount++] = diff;
        } else {
          haveOldDistance = true;
        }
        oldDistance = avg;
        scanStepIndex++;
        scanAwaitingSample = false;
      }

      if (!motionActive && !scanAwaitingSample && scanStepIndex < MAX_SCAN_STEPS && diffCount < NUM_DIFFS) {
        startTimedMotion(motor_turn_left, STEP_MS, STEP_SETTLE_MS);
        scanAwaitingSample = true;
      }

      if (!motionActive && !scanAwaitingSample &&
          (diffCount >= NUM_DIFFS || scanStepIndex >= MAX_SCAN_STEPS)) {
        state = STATE_ANALYZE;
        stateStartMillis = now;
      }
      break;
    }

    // =============== analyze differences and, if stable, center ===============
    case STATE_ANALYZE: {
      if (rotationPending && !motionActive) {
        rotationPending = false;
        scanStepIndex = 0;
        diffCount = 0;
        haveOldDistance = false;
        scanAwaitingSample = false;
        state = STATE_FORWARD_SHORT;
        stateStartMillis = millis();
        break;
      }

      if (rotationPending) break; // still rotating

      if (diffCount == 0) {
        Serial.println("No diffs collected, skipping analyze.");
        state = STATE_FORWARD_SHORT;
        stateStartMillis = now;
        break;
      }

      float mean = 0.0f;
      for (int i = 0; i < diffCount; i++) mean += differences[i];
      mean /= diffCount;

      float var = 0.0f;
      for (int i = 0; i < diffCount; i++) {
        float d = differences[i] - mean;
        var += d * d;
      }
      var /= diffCount;
      float stddev = sqrt(var);

      float lower = mean - stddev;
      float upper = mean + stddev;

      int bestStart = -1, bestEnd = -1, curStart = -1;
      for (int i = 0; i < diffCount; i++) {
        bool inRange = (differences[i] >= lower && differences[i] <= upper);
        if (inRange) {
          if (curStart == -1) curStart = i;
        } else if (curStart != -1) {
          if (bestStart == -1 || (i - curStart > bestEnd - bestStart + 1)) {
            bestStart = curStart; bestEnd = i - 1;
          }
          curStart = -1;
        }
      }
      if (curStart != -1) {
        if (bestStart == -1 || (diffCount - curStart > bestEnd - bestStart + 1)) {
          bestStart = curStart; bestEnd = diffCount - 1;
        }
      }

      Serial.print("Analyze: mean="); Serial.print(mean);
      Serial.print(" std="); Serial.println(stddev);

      if (bestStart != -1 && (bestEnd - bestStart + 1) >= CONSISTENT_SUBSET_MIN) {
        int centerIdx = (bestStart + bestEnd) / 2;
        int midIndex = diffCount / 2;
        int deltaSteps = centerIdx - midIndex;
        float deltaDeg = deltaSteps * STEP_DEG;
        Serial.print("Consistent region found. deltaSteps=");
        Serial.print(deltaSteps);
        Serial.print(" deltaDeg=");
        Serial.println(deltaDeg);
        long msToRotate = (long)(abs(deltaDeg) * TIME_PER_DEG_MS);
        if (msToRotate > 0) {
          rotationPending = true;
          if (deltaDeg < 0) startTimedMotion(motor_turn_right, msToRotate, STEP_SETTLE_MS);
          else startTimedMotion(motor_turn_left, msToRotate, STEP_SETTLE_MS);
          break;
        }
      } else {
        Serial.println("No stable subset found or too small. Proceeding anyway.");
      }

      scanStepIndex = 0;
      diffCount = 0;
      haveOldDistance = false;
      scanAwaitingSample = false;
      state = STATE_FORWARD_SHORT;
      stateStartMillis = millis();
      break;
    }

    // =============== small forward translation ===============
    case STATE_FORWARD_SHORT: {
      if (!forwardShortStarted) {
        unsigned long shortMs = (unsigned long)(TIME_PER_METER_MS * 0.5f);
        if (shortMs > 50000UL) shortMs = 50000UL;
        startTimedMotion(motor_forward, shortMs);
        forwardShortStarted = true;
        stateStartMillis = millis();
        rotateClosestSteps = 0;
        minFoundDistance = 99999.0f;
        minFoundIndex = -1;
        findClosestAwaitingSample = false;
      } else if (forwardShortStarted && !motionActive) {
        forwardShortStarted = false;
        state = STATE_ROTATE_FIND_CLOSEST;
        stateStartMillis = millis();
      }
      break;
    }

    // =============== rotate and find closest reading ===============
    case STATE_ROTATE_FIND_CLOSEST: {
      const int halfSteps = MAX_SCAN_STEPS / 2;

      if (findClosestAwaitingSample && !motionActive && sampleWindowReady(now)) {
        float avg = getDistanceFiltered();
        Serial.print("FindClosest step ");
        Serial.print(rotateClosestSteps);
        Serial.print(" dist ");
        Serial.println(avg);
        if (avg < minFoundDistance) {
          minFoundDistance = avg;
          minFoundIndex = rotateClosestSteps;
        }
        rotateClosestSteps++;
        findClosestAwaitingSample = false;
      }

      if (!motionActive && !findClosestAwaitingSample && rotateClosestSteps < halfSteps) {
        startTimedMotion(motor_turn_right, STEP_MS, STEP_SETTLE_MS);
        findClosestAwaitingSample = true;
      }

      bool scanComplete = (rotateClosestSteps >= halfSteps) ||
                          (now - stateStartMillis > TIMEOUT_ROTATE_FIND_MS);
      if (scanComplete && !motionActive && !findClosestAwaitingSample) {
        if (minFoundIndex == -1) {
          Serial.println("No closest point detected, proceeding to edge search.");
        } else {
          int stepsToTarget = (halfSteps - minFoundIndex);
          long msToTarget = (long)abs(stepsToTarget) * STEP_MS;
          if (msToTarget > 0) {
            if (stepsToTarget > 0)
              startTimedMotion(motor_turn_left, msToTarget, STEP_SETTLE_MS);
            else
              startTimedMotion(motor_turn_right, msToTarget, STEP_SETTLE_MS);
            rotationPending = true;
          }
        }

        resetEdgeTracking();
        state = STATE_FIND_EDGES;
        stateStartMillis = millis();
      }
      break;
    }

    // =============== translate left/right to detect edges & center ===============
    case STATE_FIND_EDGES: {
      if (edgeAwaitingSample && !motionActive && sampleWindowReady(now)) {
        float curr = getDistanceFiltered();

        if (edgePhase == EDGE_PHASE_LEFT) {
          if (prevLeft < 9999.0f && (prevLeft - curr) > EDGE_THRESHOLD_CM) {
            leftEdgeSteps = edgeStepsTaken;
            Serial.println("Left edge detected.");
            edgePhase = EDGE_PHASE_RIGHT;
            prevRight = curr;
            edgeStepsTaken = 0;
          } else {
            prevLeft = curr;
            edgeStepsTaken++;
          }
        } else if (edgePhase == EDGE_PHASE_RIGHT) {
          if (prevRight < 9999.0f && (curr - prevRight) > EDGE_THRESHOLD_CM) {
            rightEdgeSteps = edgeStepsTaken;
            Serial.println("Right edge detected.");
            centerStepsRemaining = edgeStepsTaken / 2;
            edgePhase = EDGE_PHASE_CENTERING;
          } else {
            prevRight = curr;
            edgeStepsTaken++;
          }
        }

        edgeAwaitingSample = false;
      }

      if (!motionActive && !edgeAwaitingSample) {
        if (edgePhase == EDGE_PHASE_LEFT) {
          startTimedMotion(motor_translate_left, EDGE_STEP_MS, EDGE_SETTLE_MS);
          edgeAwaitingSample = true;
        } else if (edgePhase == EDGE_PHASE_RIGHT) {
          startTimedMotion(motor_translate_right, EDGE_STEP_MS, EDGE_SETTLE_MS);
          edgeAwaitingSample = true;
        } else if (edgePhase == EDGE_PHASE_CENTERING) {
          if (leftEdgeSteps == -1 || rightEdgeSteps == -1) {
            Serial.println("Edge detection incomplete, proceeding to docking fallback.");
            state = STATE_DOCK;
            stateStartMillis = now;
          } else if (centerStepsRemaining <= 0) {
            Serial.println("Centered between edges.");
            state = STATE_DOCK;
            stateStartMillis = now;
          } else {
            unsigned long centerDuration = (unsigned long)centerStepsRemaining * EDGE_STEP_MS;
            startTimedMotion(motor_translate_left, centerDuration, EDGE_SETTLE_MS);
            centerStepsRemaining = 0;
          }
        }
      }

      if (now - stateStartMillis > TIMEOUT_TRANSLATE_MS) {
        Serial.println("Find edges timeout, proceeding to docking anyway.");
        state = STATE_DOCK;
        stateStartMillis = now;
      }
      break;
    }

    // =============== Docking ===============
    case STATE_DOCK: {
      if (!motionActive && sampleWindowReady(now)) {
        float d = getDistanceFiltered();
        Serial.print("Docking dist: "); Serial.println(d);

        if (d <= DOCK_DISTANCE_CM) {
          safeStop();
          Serial.println("✅ Docking complete (within threshold).");
          state = STATE_DONE;
          stateStartMillis = millis();
          break;
        }

        startTimedMotion(motor_forward, DOCK_STEP_MS, DOCK_SETTLE_MS);
      }

      if (now - stateStartMillis > TIMEOUT_DOCK_MS) {
        Serial.println("Docking timeout -> STATE_ERROR.");
        state = STATE_ERROR;
      }
      break;
    }

    // =============== Done ===============
    case STATE_DONE: {
      safeStop();
      break;
    }

    // =============== Error handling ===============
    case STATE_ERROR: {
      safeStop();
      Serial.println("Robot in ERROR state. Manual intervention required.");
      break;
    }
  }

  delay(5);
}
