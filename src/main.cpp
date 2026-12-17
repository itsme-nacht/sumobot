
#include <Arduino.h>
#include <MeMegaPi.h>

// ==================================================
// 1. MOTOR SETTINGS
// ==================================================

const int16_t SEARCH_SPEED = 100;
const int16_t ATTACK_SPEED = 255;
const int16_t TURN_SPEED = 100;

// ==================================================
// 2. ULTRASONIC SENSOR PINS
// ==================================================

const int TRIG_FRONT = PIN_A11;
const int ECHO_FRONT = PIN_A10;

const int TRIG_LEFT = PIN_A13;
const int ECHO_LEFT = PIN_A12;

const int TRIG_RIGHT = PIN_A15;
const int ECHO_RIGHT = PIN_A14;

const int TRIG_REAR = PIN_A8;
const int ECHO_REAR = PIN_A9;

// ==================================================
// 3. LINE SENSOR PINS
// ==================================================

const int LINE_LEFT = 30;
const int LINE_RIGHT = 31;

// Assumes LOW means white/boundary.
// Verify this with your actual sensors.
const int LINE_ACTIVE = LOW;

// ==================================================
// 4. ROBOT SETTINGS
// ==================================================

const float ATTACK_ENTER_DISTANCE = 40.0;
const float ATTACK_EXIT_DISTANCE = 50.0;

const unsigned long ECHO_TIMEOUT_US = 6000;

// Time between ultrasonic sensor triggers
const unsigned long SENSOR_GAP_MS = 35;

// Movement timings - calibrate on actual robot
const unsigned long TURN_90_TIME = 500;
const unsigned long TURN_180_TIME = 1000;
const unsigned long ESCAPE_BACK_TIME = 300;

// Number of consecutive front sensor misses
const int MAX_FRONT_MISSES = 3;

int frontMissCount = 0;

// ==================================================
// 5. MOTORS
// ==================================================

MeMegaPiDCMotor motor1(PORT2A);
MeMegaPiDCMotor motor2(PORT2B);

// ==================================================
// 6. ROBOT STATES
// ==================================================

enum RobotState {
  SEARCH,
  ATTACK,
  TURN_LEFT,
  TURN_RIGHT,
  TURN_AROUND,
  ESCAPE_BACK,
  ESCAPE_TURN
};

RobotState current_state = SEARCH;

unsigned long stateStartTime = 0;

// ==================================================
// 7. DETECTION FLAGS
// ==================================================

bool leftHandled = false;
bool rightHandled = false;
bool rearHandled = false;

// Direction for boundary escape
bool escapeTurnRight = true;

// ==================================================
// 8. MOTOR FUNCTIONS
// ==================================================

void forward(int16_t speed) {
  motor1.run(speed);
  motor2.run(speed);
}

void backward(int16_t speed) {
  motor1.run(-speed);
  motor2.run(-speed);
}

void stopMotors() {
  motor1.run(0);
  motor2.run(0);
}

void left(int16_t speed) {
  motor1.run(-speed);
  motor2.run(speed);
}

void right(int16_t speed) {
  motor1.run(speed);
  motor2.run(-speed);
}

// ==================================================
// 9. STATE CONTROL
// ==================================================

void changeState(RobotState newState) {

  if (current_state != newState) {
    current_state = newState;
    stateStartTime = millis();
  }

}

// ==================================================
// 10. ULTRASONIC SENSOR MANAGER
// ==================================================

struct UltrasonicSensor {
  int trigPin;
  int echoPin;
  float distance;
};

UltrasonicSensor sensors[4] = {
  {TRIG_FRONT, ECHO_FRONT, 999.0},
  {TRIG_LEFT, ECHO_LEFT, 999.0},
  {TRIG_RIGHT, ECHO_RIGHT, 999.0},
  {TRIG_REAR, ECHO_REAR, 999.0}
};

enum PingPhase {
  PING_IDLE,
  TRIGGER_LOW,
  TRIGGER_HIGH,
  WAIT_ECHO_RISE,
  WAIT_ECHO_FALL
};

PingPhase pingPhase = PING_IDLE;

int currentSensor = 0;

unsigned long phaseStartUs = 0;
unsigned long pingStartUs = 0;
unsigned long echoStartUs = 0;
unsigned long nextPingMs = 0;

// Returns the index of a newly completed sensor reading.
// Returns -1 if no reading has completed.

int updateUltrasonic() {

  unsigned long nowUs = micros();

  switch (pingPhase) {

    // ----------------------------------------------
    // WAIT BEFORE STARTING THE NEXT SENSOR
    // ----------------------------------------------

    case PING_IDLE:

      if ((long)(millis() - nextPingMs) >= 0) {

        digitalWrite(sensors[currentSensor].trigPin, LOW);

        phaseStartUs = nowUs;
        pingPhase = TRIGGER_LOW;

      }

      break;

    // ----------------------------------------------
    // TRIGGER LOW FOR 2 MICROSECONDS
    // ----------------------------------------------

    case TRIGGER_LOW:

      if (nowUs - phaseStartUs >= 2) {

        digitalWrite(sensors[currentSensor].trigPin, HIGH);

        phaseStartUs = nowUs;
        pingPhase = TRIGGER_HIGH;

      }

      break;

    // ----------------------------------------------
    // TRIGGER HIGH FOR 10 MICROSECONDS
    // ----------------------------------------------

    case TRIGGER_HIGH:

      if (nowUs - phaseStartUs >= 10) {

        digitalWrite(sensors[currentSensor].trigPin, LOW);

        pingStartUs = micros();
        pingPhase = WAIT_ECHO_RISE;

      }

      break;

    // ----------------------------------------------
    // WAIT FOR ECHO TO BECOME HIGH
    // ----------------------------------------------

    case WAIT_ECHO_RISE:

      if (digitalRead(sensors[currentSensor].echoPin) == HIGH) {

        echoStartUs = micros();
        pingPhase = WAIT_ECHO_FALL;

      }

      else if (micros() - pingStartUs >= ECHO_TIMEOUT_US) {

        sensors[currentSensor].distance = 999.0;

        int completedSensor = currentSensor;

        currentSensor = (currentSensor + 1) % 4;

        nextPingMs = millis() + SENSOR_GAP_MS;
        pingPhase = PING_IDLE;

        return completedSensor;

      }

      break;

    // ----------------------------------------------
    // WAIT FOR ECHO TO BECOME LOW
    // ----------------------------------------------

    case WAIT_ECHO_FALL:

      if (digitalRead(sensors[currentSensor].echoPin) == LOW) {

        unsigned long duration = micros() - echoStartUs;

        if (duration <= ECHO_TIMEOUT_US) {
          sensors[currentSensor].distance =
              (duration * 0.0343) / 2.0;
        }
        else {
          sensors[currentSensor].distance = 999.0;
        }

        int completedSensor = currentSensor;

        currentSensor = (currentSensor + 1) % 4;

        nextPingMs = millis() + SENSOR_GAP_MS;
        pingPhase = PING_IDLE;

        return completedSensor;

      }

      else if (micros() - pingStartUs >= ECHO_TIMEOUT_US) {

        sensors[currentSensor].distance = 999.0;

        int completedSensor = currentSensor;

        currentSensor = (currentSensor + 1) % 4;

        nextPingMs = millis() + SENSOR_GAP_MS;
        pingPhase = PING_IDLE;

        return completedSensor;

      }

      break;

  }

  return -1;
}

// ==================================================
// 11. SETUP
// ==================================================

void setup() {

  // Ultrasonic pins
  for (int i = 0; i < 4; i++) {

    pinMode(sensors[i].trigPin, OUTPUT);
    pinMode(sensors[i].echoPin, INPUT);

    digitalWrite(sensors[i].trigPin, LOW);

  }

  // Line sensors
  pinMode(LINE_LEFT, INPUT);
  pinMode(LINE_RIGHT, INPUT);

  stopMotors();

  stateStartTime = millis();

}

// ==================================================
// 12. MAIN LOOP
// ==================================================

void loop() {

  // ----------------------------------------------
  // A. LINE DETECTION - HIGHEST PRIORITY
  // ----------------------------------------------

  bool leftLine =
      digitalRead(LINE_LEFT) == LINE_ACTIVE;

  bool rightLine =
      digitalRead(LINE_RIGHT) == LINE_ACTIVE;

  bool escaping =
      (current_state == ESCAPE_BACK ||
       current_state == ESCAPE_TURN);

  // Start escape if either front line sensor
  // detects the white boundary.

  if (!escaping && (leftLine || rightLine)) {

    // Boundary on left: turn right.
    // Boundary on right: turn left.
    // Both: default to right.

    if (leftLine && !rightLine) {
      escapeTurnRight = true;
    }
    else if (rightLine && !leftLine) {
      escapeTurnRight = false;
    }
    else {
      escapeTurnRight = true;
    }

    frontMissCount = 0;
    changeState(ESCAPE_BACK);

  }

  // ----------------------------------------------
  // B. UPDATE ULTRASONIC SENSORS
  // ----------------------------------------------

  int completedSensor = updateUltrasonic();

  // ----------------------------------------------
  // C. PROCESS NEW SENSOR READING
  // ----------------------------------------------

  if (completedSensor >= 0) {

    // Reset flags when targets disappear.

    if (completedSensor == 1 &&
        sensors[1].distance > ATTACK_ENTER_DISTANCE) {

      leftHandled = false;

    }

    if (completedSensor == 2 &&
        sensors[2].distance > ATTACK_ENTER_DISTANCE) {

      rightHandled = false;

    }

    if (completedSensor == 3 &&
        sensors[3].distance > ATTACK_ENTER_DISTANCE) {

      rearHandled = false;

    }

    // Don't process opponents during escape.

    if (current_state != ESCAPE_BACK &&
        current_state != ESCAPE_TURN) {

      // ------------------------------------------
      // FRONT SENSOR - ATTACK DETECTION
      // ------------------------------------------

      if (completedSensor == 0) {

        float frontDistance = sensors[0].distance;

        // ENTER ATTACK AT 40 CM OR CLOSER.

        if (frontDistance <= ATTACK_ENTER_DISTANCE) {

          frontMissCount = 0;
          changeState(ATTACK);

        }

        // EXIT ATTACK ONLY AFTER 3 CONSECUTIVE
        // FRONT SENSOR READINGS ABOVE 50 CM.

        else if (current_state == ATTACK) {

          if (frontDistance > ATTACK_EXIT_DISTANCE) {

            frontMissCount++;

            if (frontMissCount >= MAX_FRONT_MISSES) {

              frontMissCount = 0;
              changeState(SEARCH);

            }

          }

          else {

            // Between 40 and 50 cm:
            // Continue attacking and reset misses.

            frontMissCount = 0;

          }

        }

      }

      // ------------------------------------------
      // KEEP ACTIVE TIMED TURNS RUNNING
      // ------------------------------------------

      if (current_state != ATTACK &&
          current_state != TURN_LEFT &&
          current_state != TURN_RIGHT &&
          current_state != TURN_AROUND &&
          current_state == SEARCH) {

        // LEFT DETECTION

        if (completedSensor == 1 &&
            sensors[1].distance <= ATTACK_ENTER_DISTANCE &&
            !leftHandled) {

          leftHandled = true;
          changeState(TURN_LEFT);

        }

        // RIGHT DETECTION

        else if (completedSensor == 2 &&
                 sensors[2].distance <= ATTACK_ENTER_DISTANCE &&
                 !rightHandled) {

          rightHandled = true;
          changeState(TURN_RIGHT);

        }

        // REAR DETECTION

        else if (completedSensor == 3 &&
                 sensors[3].distance <= ATTACK_ENTER_DISTANCE &&
                 !rearHandled) {

          rearHandled = true;
          changeState(TURN_AROUND);

        }

      }

    }

  }

  // ----------------------------------------------
  // D. MOVEMENT CONTROL
  // ----------------------------------------------

  switch (current_state) {

    // NORMAL SEARCH

    case SEARCH:

      forward(SEARCH_SPEED);

      break;


    // ATTACK

    case ATTACK:

      forward(ATTACK_SPEED);

      break;


    // TURN 90 DEGREES LEFT

    case TURN_LEFT:

      left(TURN_SPEED);

      if (millis() - stateStartTime >= TURN_90_TIME) {
        changeState(SEARCH);
      }

      break;


    // TURN 90 DEGREES RIGHT

    case TURN_RIGHT:

      right(TURN_SPEED);

      if (millis() - stateStartTime >= TURN_90_TIME) {
        changeState(SEARCH);
      }

      break;


    // TURN 180 DEGREES

    case TURN_AROUND:

      right(TURN_SPEED);

      if (millis() - stateStartTime >= TURN_180_TIME) {
        changeState(SEARCH);
      }

      break;


    // ESCAPE: REVERSE

    case ESCAPE_BACK:

      backward(ATTACK_SPEED);

      if (millis() - stateStartTime >= ESCAPE_BACK_TIME) {
        changeState(ESCAPE_TURN);
      }

      break;


    // ESCAPE: TURN AWAY FROM BOUNDARY

    case ESCAPE_TURN:

      if (escapeTurnRight) {
        right(TURN_SPEED);
      }
      else {
        left(TURN_SPEED);
      }

      if (millis() - stateStartTime >= TURN_180_TIME) {
        changeState(SEARCH);
      }

      break;

  }

}

