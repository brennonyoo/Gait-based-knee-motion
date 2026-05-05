#include <Arduino.h>
#include <IntervalTimer.h>
#include "ICM_20948.h" // http://librarymanager/All#SparkFun_ICM_20948_IMU
#include "HX711.h"

// ==========================================
// 1. HARDWARE PINS & MOTOR CONFIGURATION
// ==========================================
constexpr uint8_t STEP_N_PIN = 5;
constexpr uint8_t DIR_N_PIN  = 6;
constexpr uint8_t EN_N_PIN   = 7;

constexpr uint8_t DATA_PIN = 2;  // HX711 DT
constexpr uint8_t CLOCK_PIN = 3; // HX711 SCK

constexpr uint8_t DM_OFF = HIGH;
constexpr uint8_t DM_ON  = LOW;

IntervalTimer stepTimer;
constexpr uint32_t STEP_PULSE_LOW_US = 5;

// Stepper/mechanical tuning values.
// Adjust these to match your driver DIP switch microstepping and knee linkage/gear ratio.
constexpr float MOTOR_FULL_STEPS_PER_REV = 200.0; // NEMA17 usually 200 full steps/rev
constexpr float MICROSTEPS = 16.0;                // change if driver is set to 1, 2, 4, 8, 16, etc.
constexpr float GEAR_RATIO = 1.0;                 // motor revs per knee joint rev; update after calibration
constexpr float ENDPOINT_BEND_DEG = 20.0;         // fallback bend amount used by older helper functions
constexpr float ENDPOINT_SPEED_SPS = 350.0;       // slow/safe bench-test speed

#define WIRE_PORT Wire
#define AD0_VAL 1
ICM_20948_I2C myICM;
HX711 pressure_sensor;

// ==========================================
// 2. SIGNAL PROCESSING & FILTERS
// ==========================================
class MovingAverageFilter {
  private:
    float* buffer;
    int windowSize;
    int index = 0;
    float currentSum = 0;

  public:
    MovingAverageFilter(int size) : windowSize(size) {
      buffer = new float[size]{0};
    }

    float process(float newValue) {
      currentSum -= buffer[index];
      buffer[index] = newValue;
      currentSum += buffer[index];
      index = (index + 1) % windowSize;
      return currentSum / windowSize;
    }
};

MovingAverageFilter weightFilter(10);
MovingAverageFilter gyroFilter(5);

float filteredAngle = 0.0;
unsigned long lastTime = 0;

// ==========================================
// 3. GAIT PHASE STATE MACHINE & THRESHOLDS
// ==========================================
enum GaitPhase {
  INITIAL_CONTACT,
  LOADING_RESPONSE,
  MID_STANCE,
  TERMINAL_STANCE,
  PRE_SWING,
  INITIAL_SWING,
  MID_SWING,
  TERMINAL_SWING
};

GaitPhase currentPhase = MID_STANCE;
GaitPhase previousPhase = MID_STANCE;

// Simplified knee control phases for early hardware testing.
// These are easier to verify than the full 8-part gait cycle:
// 1) neutral/support = hold/brake, 2) front = bent, 3) back = bent.
enum SimpleKneePhase {
  NEUTRAL_SUPPORT,
  FRONT_SWING_BEND,
  BACK_SWING_BEND
};

SimpleKneePhase currentSimplePhase = NEUTRAL_SUPPORT;
SimpleKneePhase previousSimplePhase = NEUTRAL_SUPPORT;

// Dynamic Variables
float baselineAngle = 0.0;
float userPaceFactor = 1.0;
float peakSwingSpeed = 0.0;

// Generic Bench-Testing Constants
constexpr float NOISE_FLOOR_UNITS = 15.0;
constexpr float MAX_SWING_ANGLE = 65.0;
constexpr float BASE_SWING_SPS = 600.0;

// Replace this with a real calibration/standing weight value when testing on hardware.
// This prevents compile errors from the old .2userWeight style expressions.
float userWeight = 100.0;

float currentMotorSpeed = 0.0;
float currentRequiredTorque = 0.0;

// ==========================================
// 4. LOW-LEVEL STEPPER MOTOR CONTROL
// ==========================================
volatile long stepsRemaining = 0;
volatile bool motorMoveActive = false;
bool kneeIsBent = false;
float estimatedKneeAngleDeg = 0.0;
bool systemArmed = false;
bool emergencyStopped = false;

long kneeDegreesToSteps(float kneeDegrees) {
  float motorSteps = (kneeDegrees / 360.0) * MOTOR_FULL_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO;
  return max(1L, lround(motorSteps));
}

void stopMotorMove() {
  stepTimer.end();
  motorMoveActive = false;
  stepsRemaining = 0;
  digitalWriteFast(STEP_N_PIN, DM_OFF);
}

void stepISR() {
  if (!motorMoveActive || stepsRemaining <= 0) {
    stopMotorMove();
    return;
  }

  digitalWriteFast(STEP_N_PIN, DM_ON);
  delayMicroseconds(STEP_PULSE_LOW_US);
  digitalWriteFast(STEP_N_PIN, DM_OFF);

  stepsRemaining--;
  if (stepsRemaining <= 0) {
    stopMotorMove();
  }
}

void enableDriver(bool enable) {
  digitalWriteFast(EN_N_PIN, enable ? DM_ON : DM_OFF);
}

void printHelp() {
  Serial.println();
  Serial.println("=== Terminal Commands ===");
  Serial.println("start  - arm motor and begin simulated gait loop");
  Serial.println("stop   - stop motion and disable motor until start is typed again");
  Serial.println("kill   - emergency stop; disables motor and latches stop state");
  Serial.println("reset  - clear emergency stop after kill");
  Serial.println("status - print current arm/stop/motor state");
  Serial.println("help   - show this menu");
  Serial.println();
}

void printStatus() {
  Serial.print("Status | armed=");
  Serial.print(systemArmed ? "YES" : "NO");
  Serial.print(" | emergencyStopped=");
  Serial.print(emergencyStopped ? "YES" : "NO");
  Serial.print(" | motorMoveActive=");
  Serial.print(motorMoveActive ? "YES" : "NO");
  Serial.print(" | estimatedKneeAngleDeg=");
  Serial.println(estimatedKneeAngleDeg);
}

void emergencyStopMotor() {
  stopMotorMove();
  enableDriver(false);
  systemArmed = false;
  emergencyStopped = true;
  Serial.println("EMERGENCY STOP: motor disabled. Type reset, then start to run again.");
}

void normalStopMotor() {
  stopMotorMove();
  enableDriver(false);
  systemArmed = false;
  Serial.println("STOP: motor disabled. Type start to run again.");
}

void armSystem() {
  if (emergencyStopped) {
    Serial.println("Cannot start: emergency stop is latched. Type reset first.");
    return;
  }

  systemArmed = true;
  enableDriver(true);
  estimatedKneeAngleDeg = 0.0;
  kneeIsBent = false;
  Serial.println("START: system armed. Simulated gait will run.");
}

void resetEmergencyStop() {
  stopMotorMove();
  enableDriver(false);
  systemArmed = false;
  emergencyStopped = false;
  Serial.println("RESET: emergency stop cleared. Type start to run.");
}

void handleTerminalCommand(String command) {
  command.trim();
  command.toLowerCase();

  if (command.length() == 0) return;

  if (command == "start") {
    armSystem();
  } else if (command == "stop") {
    normalStopMotor();
  } else if (command == "kill" || command == "estop") {
    emergencyStopMotor();
  } else if (command == "reset") {
    resetEmergencyStop();
  } else if (command == "status") {
    printStatus();
  } else if (command == "help") {
    printHelp();
  } else {
    Serial.print("Unknown command: ");
    Serial.println(command);
    Serial.println("Type help for command list.");
  }
}

void processSerialInput() {
  static String command = "";

  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      handleTerminalCommand(command);
      command = "";
    } else {
      command += c;
      if (command.length() > 40) {
        command = "";
        Serial.println("Command too long. Cleared input buffer.");
      }
    }
  }
}

bool safetyDelay(unsigned long durationMs) {
  unsigned long startMs = millis();
  while (millis() - startMs < durationMs) {
    processSerialInput();
    if (!systemArmed || emergencyStopped) {
      return false;
    }
    delay(5);
  }
  return true;
}

void setDirection(bool flexKnee) {
  // true = flex/bend knee, false = extend/straighten knee.
  // Flip DM_ON/DM_OFF here if your motor moves the wrong way.
  digitalWriteFast(DIR_N_PIN, flexKnee ? DM_ON : DM_OFF);
}

void moveKneeRelative(bool flexKnee, float degrees, float speedSPS) {
  if (!systemArmed || emergencyStopped) return;
  if (degrees <= 0 || speedSPS <= 0) return;

  noInterrupts();
  stopMotorMove();
  stepsRemaining = kneeDegreesToSteps(degrees);
  motorMoveActive = true;
  interrupts();

  enableDriver(true);
  setDirection(flexKnee);

  float period_us = 1e6f / speedSPS;
  stepTimer.begin(stepISR, period_us);
}

void bendKneeSlightly() {
  if (!kneeIsBent && !motorMoveActive) {
    moveKneeRelative(true, ENDPOINT_BEND_DEG, ENDPOINT_SPEED_SPS);
    kneeIsBent = true;
  }
}

void straightenKneeSlightly() {
  if (kneeIsBent && !motorMoveActive) {
    moveKneeRelative(false, ENDPOINT_BEND_DEG, ENDPOINT_SPEED_SPS);
    kneeIsBent = false;
  }
}

// ==========================================
// 5. SIMPLE 3-PHASE KNEE ACTUATION LOGIC
// ==========================================

// Target knee angles for the simplified three-phase controller.
// Positive values mean knee flexion/bending from neutral.
// These are conservative walking-test values:
// - support/stance stays straight so the knee can hold/brake safely
// - back swing gets a moderate bend
// - front swing gets the largest bend for foot clearance
constexpr float FRONT_BEND_ANGLE = 35.0;
constexpr float BACK_BEND_ANGLE  = 20.0;

const char* simplePhaseName(SimpleKneePhase phase) {
  switch (phase) {
    case NEUTRAL_SUPPORT: return "NEUTRAL_SUPPORT";
    case FRONT_SWING_BEND: return "FRONT_SWING_BEND";
    case BACK_SWING_BEND: return "BACK_SWING_BEND";
  }
  return "UNKNOWN";
}

void holdKneePosition() {
  // For most stepper drivers, keeping EN active holds/brakes the current position.
  // This is the neutral/support behavior so the knee does not collapse when loaded.
  enableDriver(true);
  if (motorMoveActive) {
    stopMotorMove();
  }
}

void moveKneeToAngle(float targetAngleDeg) {
  // Uses a simple open-loop estimate. For real use, add an encoder/potentiometer
  // or another joint-angle sensor so the controller knows the true knee angle.
  if (motorMoveActive) return;

  float deltaDeg = targetAngleDeg - estimatedKneeAngleDeg;
  if (abs(deltaDeg) < 0.5) {
    holdKneePosition();
    return;
  }

  bool flexKnee = deltaDeg > 0;
  moveKneeRelative(flexKnee, abs(deltaDeg), ENDPOINT_SPEED_SPS);
  estimatedKneeAngleDeg = targetAngleDeg;
  kneeIsBent = estimatedKneeAngleDeg > 0.5;
}

SimpleKneePhase getSimpleKneePhase(float weight, float angle, float velocity) {
  bool isWeightBearing = weight > (0.2 * userWeight);
  float relativeAngle = angle - baselineAngle;

  // Neutral/support: foot is loaded or leg is roughly under the body.
  if (isWeightBearing || abs(relativeAngle) < 8.0) {
    return NEUTRAL_SUPPORT;
  }

  // Front/back depends on which side of the calibrated standing angle the leg is on.
  // Flip these two returns if your IMU orientation reports front/back oppositely.
  if (relativeAngle > 0) {
    return FRONT_SWING_BEND;
  }

  return BACK_SWING_BEND;
}

void handleSimpleKneeMotion(SimpleKneePhase phase) {
  switch (phase) {
    case NEUTRAL_SUPPORT:
      // Return to neutral/straight, then keep the driver enabled as a brake.
      moveKneeToAngle(0.0);
      if (!motorMoveActive) holdKneePosition();
      break;

    case FRONT_SWING_BEND:
      // Leg is in front of the body: bend more for walking foot clearance.
      moveKneeToAngle(FRONT_BEND_ANGLE);
      break;

    case BACK_SWING_BEND:
      // Leg is behind the body: moderate bend during the other walking endpoint.
      moveKneeToAngle(BACK_BEND_ANGLE);
      break;
  }
}

// Old continuous speed/torque target logic kept for reference/debugging.
// The actual motor movement is now handled by handleEndpointKneeMotion().
void calculateMotorTarget(GaitPhase phase, float &targetSpeedSPS, float &targetTorque) {
  switch (phase) {
    case INITIAL_CONTACT:
    case LOADING_RESPONSE:
      targetTorque = 80.0;
      targetSpeedSPS = 0.0;
      break;

    case MID_STANCE:
      targetTorque = 100.0;
      targetSpeedSPS = 0.0;
      break;

    case TERMINAL_STANCE:
    case PRE_SWING:
      targetTorque = 90.0;
      targetSpeedSPS = 0.0;
      break;

    case INITIAL_SWING:
    case MID_SWING:
      targetTorque = 30.0;
      targetSpeedSPS = 0.0;
      break;

    case TERMINAL_SWING:
      targetTorque = 60.0;
      targetSpeedSPS = 0.0;
      break;
  }
}

// ==========================================
// 6. PHASE DETECTION LOGIC
// ==========================================
void detectPhase(float weight, float angle, float velocity) {
  bool isWeightBearing = weight > NOISE_FLOOR_UNITS;
  bool isLiftedOff = weight < (NOISE_FLOOR_UNITS * 0.4);

  switch (currentPhase) {
    case TERMINAL_SWING:
      Serial.print("In terminal swing phase");
      if (isWeightBearing) currentPhase = INITIAL_CONTACT;
      break;

    case INITIAL_CONTACT:
      Serial.print("In initial contact phase");
      if (weight > 0.2 * userWeight) currentPhase = LOADING_RESPONSE;
      break;

    case LOADING_RESPONSE:
      Serial.print("In loading response phase");
      if (weight > 0.4 * userWeight) currentPhase = MID_STANCE;
      break;

    case MID_STANCE:
      Serial.print("In mid stance phase");
      if (weight > 0.8 * userWeight) currentPhase = TERMINAL_STANCE;
      break;

    case TERMINAL_STANCE:
      Serial.print("In terminal stance phase");
      if (isLiftedOff) {
        currentPhase = PRE_SWING;
        peakSwingSpeed = 0.0;
      }
      break;

    case PRE_SWING:
      Serial.print("In pre-swing phase");
      currentPhase = INITIAL_SWING;
      break;

    case INITIAL_SWING:
      Serial.print("In initial swing phase");
      if (((baselineAngle - angle) < -15) && isLiftedOff) {
        peakSwingSpeed = abs(velocity);
      }

      userPaceFactor = constrain(peakSwingSpeed / 100.0, 0.5, 1.5);

      if (((baselineAngle - angle) > 0) && isLiftedOff) currentPhase = MID_SWING;
      break;

    case MID_SWING:
      Serial.print("In mid swing phase");
      if (((baselineAngle - angle) > 20) && isLiftedOff) currentPhase = TERMINAL_SWING;
      break;
  }
}

// ==========================================
// 7. SENSOR CALIBRATION
// ==========================================
void calibrateSensors() {
  Serial.println("--- CALIBRATING ---");
  Serial.println("DO NOT TOUCH SENSORS. KEEP PLATE EMPTY. KEEP IMU STILL.");
  delay(2000);

  float tempAngle = 0;
  int samples = 50;

  pressure_sensor.begin(DATA_PIN, CLOCK_PIN);
  pressure_sensor.set_scale(-12.48);
  pressure_sensor.tare();
  delay(500);

  for (int i = 0; i < samples; i++) {
    if (myICM.dataReady()) {
      myICM.getAGMT();
      float rawPitch = atan2(myICM.accX(), myICM.accZ()) * 57.2958;
      tempAngle += rawPitch;
      delay(20);
    }
  }

  baselineAngle = tempAngle / samples;
  filteredAngle = baselineAngle;

  Serial.println("--- CALIBRATION COMPLETE ---");
  Serial.print("Baseline Angle: "); Serial.println(baselineAngle);

  lastTime = millis();
  delay(1000);
}

// ==========================================
// 8. SYSTEM SETUP
// ==========================================
void setup_sensors() {
  pinMode(STEP_N_PIN, OUTPUT);
  pinMode(DIR_N_PIN, OUTPUT);
  pinMode(EN_N_PIN, OUTPUT);

  digitalWriteFast(STEP_N_PIN, DM_OFF);
  digitalWriteFast(DIR_N_PIN, DM_OFF);
  digitalWriteFast(EN_N_PIN, DM_OFF);

  enableDriver(false);

  WIRE_PORT.begin();
  WIRE_PORT.setClock(400000);

  bool initialized = false;
  while (!initialized) {
    myICM.begin(WIRE_PORT, AD0_VAL);
    if (myICM.status != ICM_20948_Stat_Ok) {
      delay(500);
    } else {
      initialized = true;
    }
  }

  calibrateSensors();
}

// ==========================================
// 9. MAIN LOOP HELPER
// ==========================================
String read_sensors() {
  if (myICM.dataReady() && pressure_sensor.is_ready()) {
    myICM.getAGMT();

    unsigned long currentTime = millis();
    float dt = (currentTime - lastTime) / 1000.0;
    lastTime = currentTime;

    float accPitch = atan2(myICM.accX(), myICM.accZ()) * 57.2958;
    float currentGyroY = gyroFilter.process(myICM.gyrY());
    filteredAngle = 0.96 * (filteredAngle + currentGyroY * dt) + 0.04 * accPitch;

    float rawWeight = pressure_sensor.get_units(1);
    float smoothWeight = weightFilter.process(rawWeight);

    previousPhase = currentPhase;
    detectPhase(smoothWeight, filteredAngle, currentGyroY);

    calculateMotorTarget(currentPhase, currentMotorSpeed, currentRequiredTorque);

    previousSimplePhase = currentSimplePhase;
    currentSimplePhase = getSimpleKneePhase(smoothWeight, filteredAngle, currentGyroY);

    // New motor behavior: 3 simple test phases:
    // neutral/support = hold/brake, front = bend, back = bend.
    handleSimpleKneeMotion(currentSimplePhase);

    return String(smoothWeight) + "," +
           String(simplePhaseName(currentSimplePhase)) + "," +
           String(filteredAngle) + "," +
           String(currentMotorSpeed) + "," +
           String(kneeIsBent ? 1 : 0) + "," +
           String(motorMoveActive ? 1 : 0);
  } else {
    delay(2);
    return String("");
  }
}

// ==========================================
// 10. SIMULATED WALKING TEST LOOP
// ==========================================
// Set this to true only for bench testing without using sensors.
// Keep false when you want loop() to use the live gait phase state from read_sensors().
constexpr bool USE_SIMULATED_GAIT_TEST = false;

// Timing values for the fake walking rhythm.
constexpr unsigned long NEUTRAL_STANCE_MS      = 800;
constexpr unsigned long BACK_SWING_HOLD_MS     = 600;
constexpr unsigned long PASSING_NEUTRAL_MS     = 400;
constexpr unsigned long FRONT_SWING_HOLD_MS    = 600;
constexpr unsigned long FINAL_NEUTRAL_MS       = 800;
constexpr unsigned long PHASE_TRANSITION_MS    = 400;

void waitForMotorMoveToFinish() {
  while (motorMoveActive) {
    processSerialInput();
    if (!systemArmed || emergencyStopped) return;
    delay(1);
  }
}

void moveKneeToAngleAndWait(float targetAngleDeg) {
  // Blocking test movement: only update the estimated knee angle
  // after the stepper move has fully completed.
  if (!systemArmed || emergencyStopped) return;
  if (motorMoveActive) waitForMotorMoveToFinish();

  float deltaDeg = targetAngleDeg - estimatedKneeAngleDeg;

  if (abs(deltaDeg) < 0.5) {
    holdKneePosition();
    return;
  }

  bool flexKnee = deltaDeg > 0;
  moveKneeRelative(flexKnee, abs(deltaDeg), ENDPOINT_SPEED_SPS);

  waitForMotorMoveToFinish();

  if (!systemArmed || emergencyStopped) return;

  estimatedKneeAngleDeg = targetAngleDeg;
  kneeIsBent = estimatedKneeAngleDeg > 0.5;
}

void moveSmooth(float startAngleDeg, float endAngleDeg, int durationMs) {
  const int smoothSteps = 20;
  float stepSize = (endAngleDeg - startAngleDeg) / smoothSteps;
  int stepDelay = max(1, durationMs / smoothSteps);

  for (int i = 0; i <= smoothSteps; i++) {
    processSerialInput();
    if (!systemArmed || emergencyStopped) {
      return;
    }
    float target = startAngleDeg + (stepSize * i);
    moveKneeToAngleAndWait(target);
    if (!safetyDelay(stepDelay)) return;
  }
}

void printSimPhase(SimpleKneePhase phase, float targetAngle) {
  Serial.print("Simulated Phase: ");
  Serial.print(simplePhaseName(phase));
  Serial.print(" | Target Knee Angle: ");
  Serial.println(targetAngle);
}

void simulateGaitCycle() {
  // Neutral/support: knee straight and motor enabled to hold/brake
  currentSimplePhase = NEUTRAL_SUPPORT;
  printSimPhase(currentSimplePhase, 0.0);
  moveSmooth(estimatedKneeAngleDeg, 0.0, PHASE_TRANSITION_MS);
  holdKneePosition();
  if (!safetyDelay(NEUTRAL_STANCE_MS)) return;

  // Back swing: leg behind the body, knee bends moderately
  currentSimplePhase = BACK_SWING_BEND;
  printSimPhase(currentSimplePhase, BACK_BEND_ANGLE);
  moveSmooth(estimatedKneeAngleDeg, BACK_BEND_ANGLE, PHASE_TRANSITION_MS);
  if (!safetyDelay(BACK_SWING_HOLD_MS)) return;

  // Passing neutral: leg moves under the body again
  currentSimplePhase = NEUTRAL_SUPPORT;
  printSimPhase(currentSimplePhase, 0.0);
  moveSmooth(estimatedKneeAngleDeg, 0.0, PHASE_TRANSITION_MS);
  holdKneePosition();
  if (!safetyDelay(PASSING_NEUTRAL_MS)) return;

  // Front swing: leg in front of the body, knee bends more for foot clearance
  currentSimplePhase = FRONT_SWING_BEND;
  printSimPhase(currentSimplePhase, FRONT_BEND_ANGLE);
  moveSmooth(estimatedKneeAngleDeg, FRONT_BEND_ANGLE, PHASE_TRANSITION_MS);
  if (!safetyDelay(FRONT_SWING_HOLD_MS)) return;

  // Return to neutral/support 
  currentSimplePhase = NEUTRAL_SUPPORT;
  printSimPhase(currentSimplePhase, 0.0);
  moveSmooth(estimatedKneeAngleDeg, 0.0, PHASE_TRANSITION_MS);
  holdKneePosition();
  if (!safetyDelay(FINAL_NEUTRAL_MS)) return;
}

// ==========================================
// 11. ARDUINO ENTRY POINTS
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println("Starting prosthetic knee controller...");

  if (USE_SIMULATED_GAIT_TEST) {
    // Motor-only setup for bench testing.
    // This avoids requiring the IMU/HX711 to be connected just to test motor motion.
    pinMode(STEP_N_PIN, OUTPUT);
    pinMode(DIR_N_PIN, OUTPUT);
    pinMode(EN_N_PIN, OUTPUT);

    digitalWriteFast(STEP_N_PIN, DM_OFF);
    digitalWriteFast(DIR_N_PIN, DM_OFF);
    digitalWriteFast(EN_N_PIN, DM_OFF);

    enableDriver(false);
    estimatedKneeAngleDeg = 0.0;
    kneeIsBent = false;

    Serial.println("Mode: SIMULATED GAIT TEST");
    Serial.println("Pattern: NEUTRAL -> BACK_BEND -> NEUTRAL -> FRONT_BEND -> NEUTRAL");
    Serial.println("Open Serial Monitor at 115200 baud. Type help for commands.");
    printHelp();
  } else {
    // Full sensor-driven setup.
    setup_sensors();
    Serial.println("Mode: SENSOR-DRIVEN GAIT CONTROL");
    Serial.println("weight, simplePhase, angle, motorSpeed, kneeIsBent, motorMoveActive");
    Serial.println("Open Serial Monitor at 115200 baud. Type help for commands.");
    printHelp();
  }
}

// void loop() {
//   processSerialInput();

//   if (!systemArmed || emergencyStopped) {
//     delay(10);
//     return;
//   }

//   if (USE_SIMULATED_GAIT_TEST) {
//     simulateGaitCycle();
//   } else {
//     String data = read_sensors();
//     if (data.length() > 0) {
//       Serial.println(data);
//     }
//   }
// }

void simulatedLoop() {
  static unsigned long lastSwitch = 0;
  static uint8_t state = 0;

  const unsigned long durations[] = {
    NEUTRAL_STANCE_MS,
    BACK_SWING_HOLD_MS,
    PASSING_NEUTRAL_MS,
    FRONT_SWING_HOLD_MS,
    FINAL_NEUTRAL_MS
  };

  unsigned long now = millis();

  if (lastSwitch == 0) {
    lastSwitch = now;
    state = 0;
    currentSimplePhase = NEUTRAL_SUPPORT;
    previousSimplePhase = currentSimplePhase;
    printSimPhase(currentSimplePhase, 0.0);
  }

  if (now - lastSwitch >= durations[state]) {
    previousSimplePhase = currentSimplePhase;
    state = (state + 1) % 5;
    lastSwitch = now;

    switch (state) {
      case 0:
      case 2:
      case 4:
        currentSimplePhase = NEUTRAL_SUPPORT;
        printSimPhase(currentSimplePhase, 0.0);
        break;

      case 1:
        currentSimplePhase = BACK_SWING_BEND;
        printSimPhase(currentSimplePhase, BACK_BEND_ANGLE);
        break;

      case 3:
        currentSimplePhase = FRONT_SWING_BEND;
        printSimPhase(currentSimplePhase, FRONT_BEND_ANGLE);
        break;
    }
  }

  // Important: even in simulation, motor output comes from the same
  // currentSimplePhase state used by the sensor-driven gait controller.
  handleSimpleKneeMotion(currentSimplePhase);
}


void loop() {
  processSerialInput();

  if (!systemArmed || emergencyStopped) {
    delay(10);
    return;
  }

  if (USE_SIMULATED_GAIT_TEST) {
    // Bench mode: generate fake simple phases, then use the same phase-driven motor handler.
    simulatedLoop();
    return;
  }

  // Sensor mode: read pressure + IMU, update currentSimplePhase,
  // then move/hold the knee according to that current gait phase.
  String data = read_sensors();
  if (data.length() > 0) {
    Serial.println(data);
  }
}
