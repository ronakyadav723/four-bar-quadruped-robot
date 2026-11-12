/*
  Arduino Uno + PCA9685 + optional HC-05. SERIAL MONITOR: 9600 baud.
  Commands: D = home / controlled stop; U = diagonal-pair walk;
            0 = test left rear; 1 = test left front;
            2 = test right front; 3 = test right rear.
  No crawl, sitting, waving, all-90 or separate joint motions.

  Wiring: PCA9685 SDA=A4, SCL=A5, logic VCC=5V, external servo power on V+.
          Common ground. HC-05 TXD=D10, RXD=D11 through voltage divider.
  Install Adafruit PWM Servo Driver Library and its dependencies.
  Keep LegKinematics.h and FourBarLinkage.h beside this .ino file.

  MODEL ASSUMPTIONS, NOT MEASURED CALIBRATION:
  Both axes per leg are parallel pitch axes; all knees use the +IK branch.
  Home foot: 2 mm forward, 195 mm down from hip. Links: 132 / 120 mm.
  Knee servo rotation is calculated through the four-bar linkage, NOT directly
  from the knee joint angle. Nominal coupler = 84.5 mm (reported 84-85 mm).
  Runnable defaults: assume 3 mm in-plane rocker offset toward +rocker angle,
  rocker opposite the shin, AD parallel and in the same direction as the thigh,
  and input circle-intersection branch -1. These are explicit assumptions,
  NOT measurements from the CAD screenshot. Default modeled clearance is 3 mm.
  A whole-foot-workspace check runs before outputs can be enabled.
  Signed servo gains and the planar leg model still need physical verification.
  Home COMMANDS below are preserved exactly at the original pulse mapping.
  No joint/contact/balance feedback or Bluetooth-disconnect detection.
  Support the body for initial tests. Correct IK does not guarantee trot balance.
*/
#include <Wire.h>
#include <SoftwareSerial.h>
#include <Adafruit_PWMServoDriver.h>
#include "LegKinematics.h"
#include "FourBarLinkage.h"

enum LegName { LEFT_REAR = 0, LEFT_FRONT = 1, RIGHT_FRONT = 2, RIGHT_REAR = 3 };
const uint8_t LEG_COUNT = 4;
const uint8_t HIP_CHANNEL[LEG_COUNT] = {9, 10, 11, 6};
const uint8_t KNEE_CHANNEL[LEG_COUNT] = {3, 5, 7, 8};

// YOUR HOME CALIBRATION. Order: left rear, left front, right front, right rear.
const float HOME_HIP_SERVO_DEGREES[LEG_COUNT] = {132, 130, 65, 35};
const float HOME_KNEE_SERVO_DEGREES[LEG_COUNT] = {88, 100, 97, 68};

// Software servo-degree change per positive GEOMETRIC degree.
// Signed nominal gains; these are not measured pulse-to-angle calibrations.
const float HIP_COMMAND_DEGREES_PER_JOINT_DEGREE[LEG_COUNT] = {1, 1, -1, -1};
// Gain now relates the SERVO CRANK rotation to the software command.
// These inherited signs are provisional until verified on each leg.
const float KNEE_COMMAND_DEGREES_PER_CRANK_DEGREE[LEG_COUNT] = {-1, -1, 1, 1};

const float SERVO_CRANK_RADIUS_MM = 25.0f;
const float KNEE_ROCKER_RADIUS_MM = 30.5f; // nominal midpoint of reported 30-31
const float FIXED_PIVOT_SPACING_MM = 104.5f; // nominal midpoint of 104-105
const float COUPLER_HOLE_SPACING_MM = 84.5f; // nominal midpoint of 84-85
const float ROCKER_SIDE_OFFSET_MM = 3.0f; // assume in-plane, reported 2-4 mm
const int8_t ROCKER_OFFSET_SIDE = 1;     // +1 / -1 relative to opposite-shin line
const int8_t DEFAULT_INPUT_ASSEMBLY_BRANCH = -1;
const int8_t ROCKER_ROTATION_PER_KNEE_ROTATION = 1;

// Four-bar local frame A=servo shaft, D=knee hinge, A->D is the zero direction.
// Home rocker angle is derived in setup from home knee geometry plus offset.
// Each row: AB, BC, DC, AD, homeRockerAngleDeg, inputBranch, rockerDirection.
FourBarGeometry KNEE_LINKAGE[LEG_COUNT] = {
  {SERVO_CRANK_RADIUS_MM, COUPLER_HOLE_SPACING_MM, KNEE_ROCKER_RADIUS_MM, FIXED_PIVOT_SPACING_MM, 0, DEFAULT_INPUT_ASSEMBLY_BRANCH, ROCKER_ROTATION_PER_KNEE_ROTATION},
  {SERVO_CRANK_RADIUS_MM, COUPLER_HOLE_SPACING_MM, KNEE_ROCKER_RADIUS_MM, FIXED_PIVOT_SPACING_MM, 0, DEFAULT_INPUT_ASSEMBLY_BRANCH, ROCKER_ROTATION_PER_KNEE_ROTATION},
  {SERVO_CRANK_RADIUS_MM, COUPLER_HOLE_SPACING_MM, KNEE_ROCKER_RADIUS_MM, FIXED_PIVOT_SPACING_MM, 0, DEFAULT_INPUT_ASSEMBLY_BRANCH, ROCKER_ROTATION_PER_KNEE_ROTATION},
  {SERVO_CRANK_RADIUS_MM, COUPLER_HOLE_SPACING_MM, KNEE_ROCKER_RADIUS_MM, FIXED_PIVOT_SPACING_MM, 0, DEFAULT_INPUT_ASSEMBLY_BRANCH, ROCKER_ROTATION_PER_KNEE_ROTATION}
};
const int8_t KNEE_BEND_BRANCH[LEG_COUNT] = {1, 1, 1, 1};

const uint16_t SERVO_MIN_PULSE_US = 544;
const uint16_t SERVO_MAX_PULSE_US = 2400;
// Replace with verified mechanical limits after individual leg tests.
const float MIN_HIP_SERVO_DEGREES[LEG_COUNT] = {0, 0, 0, 0};
const float MAX_HIP_SERVO_DEGREES[LEG_COUNT] = {180, 180, 180, 180};
const float MIN_KNEE_SERVO_DEGREES[LEG_COUNT] = {0, 0, 0, 0};
const float MAX_KNEE_SERVO_DEGREES[LEG_COUNT] = {180, 180, 180, 180};

const float HOME_FOOT_FORWARD_MM = 2.0f;
const float HOME_FOOT_DOWN_MM = 195.0f;
const float HALF_STEP_DISTANCE_MM = 18.0f; // rear-to-front sweep = 12 mm
const float FOOT_CLEARANCE_MM = 6.0f; // small start: short coupler limits knee travel
const uint16_t DIAGONAL_STEP_DURATION_MS = 1000;
const uint16_t FOUR_FEET_CONTACT_PAUSE_MS = 150;
const uint16_t INDIVIDUAL_TEST_DURATION_MS = 1600;
const uint16_t INITIAL_HOME_SETTLE_MS = 800;
const uint16_t STOP_LOWER_DURATION_MS = 600;
const uint16_t RETURN_HOME_DURATION_MS = 1000;
const uint16_t SERVO_UPDATE_INTERVAL_MS = 20;

Adafruit_PWMServoDriver servoDriver(0x40);
SoftwareSerial bluetoothSerial(10, 11); // Arduino RX, TXHHHHHHHHHHHHHHHHHHHHHHHHHHJJ; both links use 9600.

enum MotionState {
  IDLE, WAIT_BEFORE_WALK, DIAGONAL_STEP, FOUR_FEET_PAUSE,
  TEST_FORWARD_SWING, TEST_BACKWARD_STANCE, TEST_RETURN_SWING,
  STOP_LOWER_FEET, STOP_RETURN_HOME, MOTION_FAULT
};
MotionState motionState = IDLE;
FootPosition currentFootPosition[LEG_COUNT]; // last commanded, NOT measured
FootPosition moveStartFootPosition[LEG_COUNT];
FootPosition moveEndFootPosition[LEG_COUNT];
JointAngles homeJointAngles[LEG_COUNT];
float homeKneeServoCrankRadians[LEG_COUNT];
bool hardwareReady = false;
bool servoOutputsEnabled = false;
bool footMoveInProgress = false;
bool diagonalWalkingRequested = false;
uint8_t swingLegMask = 0;
uint8_t nextDiagonalPair = 0;
uint8_t individualTestLeg = LEFT_REAR;
uint16_t footMoveDurationMs = 1;
unsigned long footMoveStartedMs = 0;
unsigned long lastServoUpdateMs = 0;
unsigned long contactPauseStartedMs = 0;
unsigned long completedDiagonalSteps = 0;

void printLegName(uint8_t leg) {
  switch (leg) {
    case LEFT_REAR: Serial.print(F("LEFT_REAR")); break;
    case LEFT_FRONT: Serial.print(F("LEFT_FRONT")); break;
    case RIGHT_FRONT: Serial.print(F("RIGHT_FRONT")); break;
    case RIGHT_REAR: Serial.print(F("RIGHT_REAR")); break;
  }
}

bool calculateServoCommands(uint8_t leg, const FootPosition &foot,
                            float &hipCommandDegrees, float &kneeCommandDegrees) {
  JointAngles angles;
  if (!calculateInverseKinematics(foot, KNEE_BEND_BRANCH[leg], angles)) return false;
  hipCommandDegrees = HOME_HIP_SERVO_DEGREES[leg]
      + HIP_COMMAND_DEGREES_PER_JOINT_DEGREE[leg]
      * (angles.hipRadians - homeJointAngles[leg].hipRadians) * RADIANS_TO_DEGREES;
  const FourBarGeometry &linkage = KNEE_LINKAGE[leg];
  float kneeAngleChangeRadians = angles.kneeRadians - homeJointAngles[leg].kneeRadians;
  float rockerAngleRadians = linkage.homeRockerAngleDegrees / RADIANS_TO_DEGREES
      + linkage.rockerDirectionPerKneeAngle * kneeAngleChangeRadians;
  float requiredCrankRadians;
  if (!calculateFourBarInputAngle(linkage, rockerAngleRadians, requiredCrankRadians))
    return false;
  float crankChangeRadians = wrapAngleRadians(requiredCrankRadians
                                             - homeKneeServoCrankRadians[leg]);
  kneeCommandDegrees = HOME_KNEE_SERVO_DEGREES[leg]
      + KNEE_COMMAND_DEGREES_PER_CRANK_DEGREE[leg]
      * crankChangeRadians * RADIANS_TO_DEGREES;
  return isfinite(hipCommandDegrees) && isfinite(kneeCommandDegrees)
      && hipCommandDegrees >= MIN_HIP_SERVO_DEGREES[leg]
      && hipCommandDegrees <= MAX_HIP_SERVO_DEGREES[leg]
      && kneeCommandDegrees >= MIN_KNEE_SERVO_DEGREES[leg]
      && kneeCommandDegrees <= MAX_KNEE_SERVO_DEGREES[leg];
}

uint16_t commandToPulseUs(float commandDegrees, float homeCommandDegrees) {
  // Anchor to the EXACT integer pulse used by the previous sketch at home.
  long homePulseUs = map((long)homeCommandDegrees, 0, 180,
                        SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  float pulseUs = homePulseUs + (commandDegrees - homeCommandDegrees)
      * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) / 180.0f;
  long roundedPulseUs = lroundf(pulseUs);
  return (uint16_t)constrain(roundedPulseUs, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
}

bool writeFootPositions(const FootPosition feet[LEG_COUNT]) {
  float hipCommands[LEG_COUNT], kneeCommands[LEG_COUNT];
  // Validate ALL legs before writing ANY target from this frame.
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
    if (!calculateServoCommands(leg, feet[leg], hipCommands[leg], kneeCommands[leg])) {
      Serial.print(F("FAULT: invalid target for ")); printLegName(leg);
      Serial.println(F(". Holding last commands; send D."));
      footMoveInProgress = false;
      diagonalWalkingRequested = false;
      motionState = MOTION_FAULT;
      return false;
    }
  }
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
    servoDriver.writeMicroseconds(HIP_CHANNEL[leg],
        commandToPulseUs(hipCommands[leg], HOME_HIP_SERVO_DEGREES[leg]));
    servoDriver.writeMicroseconds(KNEE_CHANNEL[leg],
        commandToPulseUs(kneeCommands[leg], HOME_KNEE_SERVO_DEGREES[leg]));
    currentFootPosition[leg] = feet[leg];
  }
  return true;
}

bool enableServoOutputsAtHome() {
  if (servoOutputsEnabled) return true;
  if (!writeFootPositions(currentFootPosition)) return false;
  servoOutputsEnabled = true;
  Serial.println(F("OUTPUTS ON: calibrated HOME commanded (not position feedback)."));
  return true;
}

void copyCurrentFootPositions(FootPosition feet[LEG_COUNT]) {
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) feet[leg] = currentFootPosition[leg];
}

void beginFootMove(const FootPosition targetFeet[LEG_COUNT],
                   uint8_t legsToLiftMask, uint16_t durationMs) {
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
    moveStartFootPosition[leg] = currentFootPosition[leg];
    moveEndFootPosition[leg] = targetFeet[leg];
  }
  swingLegMask = legsToLiftMask;
  footMoveDurationMs = durationMs > 0 ? durationMs : 1;
  footMoveStartedMs = millis();
  lastServoUpdateMs = footMoveStartedMs;
  footMoveInProgress = true;
}

void updateFootMove() {
  if (!footMoveInProgress) return;
  unsigned long nowMs = millis();
  unsigned long elapsedMs = nowMs - footMoveStartedMs;
  if (elapsedMs < footMoveDurationMs
      && nowMs - lastServoUpdateMs < SERVO_UPDATE_INTERVAL_MS) return;
  lastServoUpdateMs = nowMs;
  float fraction = elapsedMs >= footMoveDurationMs
      ? 1.0f : (float)elapsedMs / footMoveDurationMs;
  float progress = smoothProgress(fraction);
  FootPosition requestedFeet[LEG_COUNT];
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
    requestedFeet[leg].forwardMm = moveStartFootPosition[leg].forwardMm
        + (moveEndFootPosition[leg].forwardMm - moveStartFootPosition[leg].forwardMm) * progress;
    requestedFeet[leg].downMm = moveStartFootPosition[leg].downMm
        + (moveEndFootPosition[leg].downMm - moveStartFootPosition[leg].downMm) * progress;
    if (swingLegMask & (1U << leg))
      requestedFeet[leg].downMm -= FOOT_CLEARANCE_MM * swingClearance(fraction);
  }
  if (!writeFootPositions(requestedFeet)) return;
  if (fraction >= 1.0f) footMoveInProgress = false;
}

void startNextDiagonalStep() {
  FootPosition targetFeet[LEG_COUNT];
  uint8_t pairAMask = (1U << LEFT_FRONT) | (1U << RIGHT_REAR);
  uint8_t activeSwingMask = nextDiagonalPair == 0
      ? pairAMask : (uint8_t)((1U << RIGHT_FRONT) | (1U << LEFT_REAR));
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
    bool legIsSwinging = activeSwingMask & (1U << leg);
    targetFeet[leg].forwardMm = HOME_FOOT_FORWARD_MM
        + (legIsSwinging ? HALF_STEP_DISTANCE_MM : -HALF_STEP_DISTANCE_MM);
    targetFeet[leg].downMm = HOME_FOOT_DOWN_MM;
  }
  Serial.println(nextDiagonalPair == 0
      ? F("STEP A: LF + RR swing; RF + LR support/push.")
      : F("STEP B: RF + LR swing; LF + RR support/push."));
  nextDiagonalPair = 1 - nextDiagonalPair;
  beginFootMove(targetFeet, activeSwingMask, DIAGONAL_STEP_DURATION_MS);
  motionState = DIAGONAL_STEP;
}

void startIndividualLegTest(uint8_t leg) {
  if (motionState != IDLE) {
    Serial.println(F("BUSY: send D and wait for HOME before testing.")); return;
  }
  if (!enableServoOutputsAtHome()) return;
  individualTestLeg = leg;
  FootPosition targetFeet[LEG_COUNT]; copyCurrentFootPositions(targetFeet);
  targetFeet[leg].forwardMm = HOME_FOOT_FORWARD_MM + HALF_STEP_DISTANCE_MM;
  targetFeet[leg].downMm = HOME_FOOT_DOWN_MM;
  Serial.print(F("TEST ")); printLegName(leg);
  Serial.println(F(": lift, forward, lower. Other legs hold HOME."));
  beginFootMove(targetFeet, 1U << leg, INDIVIDUAL_TEST_DURATION_MS);
  motionState = TEST_FORWARD_SWING;
}

void requestControlledHome() {
  if (motionState == STOP_LOWER_FEET || motionState == STOP_RETURN_HOME) return;
  diagonalWalkingRequested = false;
  footMoveInProgress = false;
  if (!enableServoOutputsAtHome()) return;
  FootPosition targetFeet[LEG_COUNT]; copyCurrentFootPositions(targetFeet);
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) targetFeet[leg].downMm = HOME_FOOT_DOWN_MM;
  Serial.println(F("STOP: lower feet at current forward positions."));
  beginFootMove(targetFeet, 0, STOP_LOWER_DURATION_MS);
  motionState = STOP_LOWER_FEET;
}

void updateMovementSequence() {
  if (footMoveInProgress) return;
  FootPosition targetFeet[LEG_COUNT];
  switch (motionState) {
    case WAIT_BEFORE_WALK:
      if (millis() - contactPauseStartedMs >= INITIAL_HOME_SETTLE_MS)
        startNextDiagonalStep();
      break;
    case DIAGONAL_STEP:
      completedDiagonalSteps++;
      Serial.print(F("CONTACT PAUSE: all feet commanded down. Step "));
      Serial.println(completedDiagonalSteps);
      contactPauseStartedMs = millis(); motionState = FOUR_FEET_PAUSE;
      break;
    case FOUR_FEET_PAUSE:
      if (diagonalWalkingRequested
          && millis() - contactPauseStartedMs >= FOUR_FEET_CONTACT_PAUSE_MS)
        startNextDiagonalStep();
      break;
    case TEST_FORWARD_SWING:
      copyCurrentFootPositions(targetFeet);
      targetFeet[individualTestLeg].forwardMm = HOME_FOOT_FORWARD_MM - HALF_STEP_DISTANCE_MM;
      Serial.println(F("TEST: stance stroke backward; foot stays at floor height."));
      beginFootMove(targetFeet, 0, INDIVIDUAL_TEST_DURATION_MS);
      motionState = TEST_BACKWARD_STANCE;
      break;
    case TEST_BACKWARD_STANCE:
      copyCurrentFootPositions(targetFeet);
      targetFeet[individualTestLeg].forwardMm = HOME_FOOT_FORWARD_MM;
      Serial.println(F("TEST: lift, return to HOME, lower."));
      beginFootMove(targetFeet, 1U << individualTestLeg, INDIVIDUAL_TEST_DURATION_MS);
      motionState = TEST_RETURN_SWING;
      break;
    case TEST_RETURN_SWING:
      Serial.println(F("TEST COMPLETE: calibrated HOME. Ready.")); motionState = IDLE;
      break;
    case STOP_LOWER_FEET:
      for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
        targetFeet[leg].forwardMm = HOME_FOOT_FORWARD_MM;
        targetFeet[leg].downMm = HOME_FOOT_DOWN_MM;
      }
      Serial.println(F("STOP: return all feet to calibrated HOME."));
      beginFootMove(targetFeet, 0, RETURN_HOME_DURATION_MS);
      motionState = STOP_RETURN_HOME;
      break;
    case STOP_RETURN_HOME:
      Serial.println(F("HOME COMPLETE: ready for U or a leg test 0..3."));
      motionState = IDLE;
      break;
    default: break;
  }
}

void processCommand(char command) {
  if (command == '\r' || command == '\n' || command == ' ') return;
  Serial.print(F("RECEIVED: ")); Serial.println(command);
  if (!hardwareReady) { Serial.println(F("NOT READY: read startup geometry/error message; outputs remain OFF.")); return; }
  if (command == 'D') { requestControlledHome(); return; }
  if (command == 'U') {
    if (diagonalWalkingRequested) return; // repeated packets do not restart gait
    if (motionState != IDLE) {
      Serial.println(F("BUSY: send D and wait for HOME before U.")); return;
    }
    if (!enableServoOutputsAtHome()) return;
    diagonalWalkingRequested = true;
    nextDiagonalPair = 0; completedDiagonalSteps = 0;
    contactPauseStartedMs = millis(); motionState = WAIT_BEFORE_WALK;
    Serial.println(F("DIAGONAL WALK: settling at HOME, then pair A."));
    return;
  }
  if (command >= '0' && command <= '3') {
    startIndividualLegTest(command - '0'); return;
  }
  Serial.println(F("Use D=home/stop, U=diagonal walk, 0..3=individual leg test."));
}

void setup() {
  Serial.begin(9600); bluetoothSerial.begin(9600);
  Serial.println(F("BOOT: FINAL diagonal IK + linkage; Serial=9600."));
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);
#endif
  if (!servoDriver.begin()) {
    Serial.println(F("ERROR: PCA9685 not found at 0x40.")); return;
  }
  // Keep used channels off during startup; initial physical angles are unknown.
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
    servoDriver.setPWM(HIP_CHANNEL[leg], 0, 4096);
    servoDriver.setPWM(KNEE_CHANNEL[leg], 0, 4096);
  }
  servoDriver.setPWMFreq(50);
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
    currentFootPosition[leg].forwardMm = HOME_FOOT_FORWARD_MM;
    currentFootPosition[leg].downMm = HOME_FOOT_DOWN_MM;
    if (!calculateInverseKinematics(currentFootPosition[leg], KNEE_BEND_BRANCH[leg],
                                    homeJointAngles[leg])) {
      Serial.println(F("ERROR: invalid home geometry.")); return;
    }
  }
  // C is modeled opposite the shin, with a signed in-plane offset.
  // Thus rocker relative to A->D is kneeAngle - PI + offsetAngle.
  if (!isfinite(ROCKER_SIDE_OFFSET_MM) || ROCKER_SIDE_OFFSET_MM < 0.0f
      || ROCKER_SIDE_OFFSET_MM >= KNEE_ROCKER_RADIUS_MM
      || (ROCKER_OFFSET_SIDE != 1 && ROCKER_OFFSET_SIDE != -1)) {
    Serial.println(F("ERROR: invalid rocker-offset configuration. Outputs OFF."));
    return;
  }
  float rockerOffsetRadians = ROCKER_OFFSET_SIDE
      * asinf(ROCKER_SIDE_OFFSET_MM / KNEE_ROCKER_RADIUS_MM);
  bool allLinkagesConfigured = true;
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
    KNEE_LINKAGE[leg].homeRockerAngleDegrees =
        (homeJointAngles[leg].kneeRadians - 3.14159265359f + rockerOffsetRadians)
        * RADIANS_TO_DEGREES;
    if (!fourBarGeometryConfigured(KNEE_LINKAGE[leg])) {
      Serial.print(F("INVALID LINKAGE CONFIG: ")); printLegName(leg);
      Serial.println(F(" home rocker angle, assembly branch and direction."));
      allLinkagesConfigured = false;
      continue;
    }
    if (!calculateFourBarInputAngle(KNEE_LINKAGE[leg],
          KNEE_LINKAGE[leg].homeRockerAngleDegrees / RADIANS_TO_DEGREES,
          homeKneeServoCrankRadians[leg])) {
      Serial.print(F("ERROR: home linkage cannot close / is near toggle: "));
      printLegName(leg); Serial.println();
      allLinkagesConfigured = false;
    }
  }
  if (!allLinkagesConfigured) {
    Serial.println(F("OUTPUTS OFF: linkage configuration failed closure checks."));
    return;
  }
  // Preflight the entire small working rectangle before enabling any outputs.
  // Includes stance, swing and the controlled-home interpolation envelope.
  for (uint8_t leg = 0; leg < LEG_COUNT; leg++) {
    for (uint8_t ix = 0; ix <= 20; ix++) {
      for (uint8_t iz = 0; iz <= 20; iz++) {
        FootPosition sample;
        sample.forwardMm = HOME_FOOT_FORWARD_MM - HALF_STEP_DISTANCE_MM
            + 2.0f * HALF_STEP_DISTANCE_MM * ix / 20.0f;
        sample.downMm = HOME_FOOT_DOWN_MM - FOOT_CLEARANCE_MM
            + FOOT_CLEARANCE_MM * iz / 20.0f;
        float hipCommand, kneeCommand;
        if (!calculateServoCommands(leg, sample, hipCommand, kneeCommand)) {
          Serial.print(F("ERROR: requested foot envelope invalid for "));
          printLegName(leg); Serial.println(F(". Outputs OFF."));
          return;
        }
      }
    }
  }
  hardwareReady = true;
  Serial.println(F("CHECK PASS: leg IK, four-bar closure and command bounds."));
  Serial.println(F("MODEL: 3mm in-plane offset; crank branch -1; not measured feedback."));
  Serial.println(F("READY: outputs OFF. Support robot; send D, then test 0,1,2,3."));
  Serial.println(F("U=diagonal walk; D=controlled stop and HOME."));
}

void loop() {
  while (Serial.available()) processCommand((char)Serial.read());
  while (bluetoothSerial.available()) processCommand((char)bluetoothSerial.read());
  if (!hardwareReady) return;
  updateFootMove();
  updateMovementSequence();
}
