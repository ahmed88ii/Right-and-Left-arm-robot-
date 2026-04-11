/**
 * right_arm_control.ino — Right arm servo controller (flag-waving trajectory).
 *
 * Author  : Ahmed Abdelkader (ID: 2004439)
 * Project : Right & Left Arm Robot — MATLAB/Simscape + Arduino
 * Date    : 2024
 * License : MIT
 *
 * Description:
 *   Controls three servo motors on the right arm to execute a smooth
 *   flag-waving gesture.  The motion cycles repeatedly through a set of
 *   Cartesian-inspired joint-angle waypoints that were derived from the
 *   MATLAB trajectory_generator.m simulation.
 *
 *   Timing is managed entirely with millis() — delay() is never used —
 *   so the controller remains responsive to serial commands and can be
 *   extended without blocking.
 *
 * Hardware:
 *   - Arduino Uno
 *   - 3 × hobby servo motors (e.g. SG90 or MG90S)
 *   - External 5 V / 1 A power supply for servos
 *   - Pin assignments: see ../config/pin_config.h
 *
 * Trajectory (flag waving — 7 waypoints, 50-step spline between each):
 *   WP  θ1 (°)  θ2 (°)  θ3 (°)   Description
 *   1     90      60      90      Neutral / rest
 *   2    100      80     110      Begin lift
 *   3    105      90     120      Top of raise
 *   4     95      75     105      Wave sweep 1 (down)
 *   5    105      90     120      Wave sweep 2 (up)
 *   6     95      75     105      Wave sweep 3 (down)
 *   7     90      60      90      Return to rest
 *
 * Serial commands (9600 baud):
 *   'S' — Stop motion and hold current position
 *   'R' — Resume motion from current waypoint
 *   'H' — Move immediately to rest/home position
 */

#include <Servo.h>
#include "../config/pin_config.h"

// ---------------------------------------------------------------------------
// Servo objects
// ---------------------------------------------------------------------------
Servo servo1;   // base yaw       (theta1)
Servo servo2;   // shoulder pitch (theta2)
Servo servo3;   // elbow flexion  (theta3)

// ---------------------------------------------------------------------------
// Waypoints [deg]: {theta1, theta2, theta3}
// ---------------------------------------------------------------------------
const int NUM_WAYPOINTS = 7;
const int waypoints[NUM_WAYPOINTS][3] = {
    {90,  60,  90},   // 0: rest
    {100, 80, 110},   // 1: lift
    {105, 90, 120},   // 2: top
    {95,  75, 105},   // 3: sweep down
    {105, 90, 120},   // 4: sweep up
    {95,  75, 105},   // 5: sweep down
    {90,  60,  90},   // 6: return to rest
};

// ---------------------------------------------------------------------------
// State machine
// ---------------------------------------------------------------------------
enum ArmState { MOVING, STOPPED };
ArmState armState = MOVING;

int  currentWP    = 0;           // current target waypoint index
int  stepCount    = 0;           // steps taken between waypoints
int  fromAngles[3];              // start angles for current segment
unsigned long lastStepTime = 0;

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(SERIAL_BAUD);
    Serial.println(F("Right Arm Controller — Flag Waving"));
    Serial.println(F("Commands: S=Stop  R=Resume  H=Home"));

    servo1.attach(RIGHT_SERVO1_PIN, SERVO_PULSE_MIN, SERVO_PULSE_MAX);
    servo2.attach(RIGHT_SERVO2_PIN, SERVO_PULSE_MIN, SERVO_PULSE_MAX);
    servo3.attach(RIGHT_SERVO3_PIN, SERVO_PULSE_MIN, SERVO_PULSE_MAX);

    // Move to rest position
    moveToHome();

    // Initialise interpolation from rest
    for (int j = 0; j < 3; j++) {
        fromAngles[j] = waypoints[0][j];
    }
    currentWP = 1;

    Serial.println(F("Ready."));
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------
void loop() {
    // Handle serial commands (non-blocking)
    handleSerial();

    if (armState == STOPPED) return;

    unsigned long now = millis();
    if (now - lastStepTime < STEP_INTERVAL_MS) return;
    lastStepTime = now;

    // Compute interpolated angles for this step
    float alpha = (float)(stepCount + 1) / SERVO_STEPS;
    alpha = smoothStep(alpha);   // cubic ease-in/ease-out

    int targetWP = currentWP % NUM_WAYPOINTS;
    int angles[3];

    for (int j = 0; j < 3; j++) {
        float interp = fromAngles[j] + alpha * (waypoints[targetWP][j] - fromAngles[j]);
        angles[j] = (int)interp;
    }

    writeAngles(angles);

    stepCount++;

    if (stepCount >= SERVO_STEPS) {
        // Arrived at waypoint — advance to next
        for (int j = 0; j < 3; j++) {
            fromAngles[j] = waypoints[targetWP][j];
        }
        currentWP = (currentWP + 1) % NUM_WAYPOINTS;
        stepCount = 0;

        Serial.print(F("WP "));
        Serial.print(targetWP);
        Serial.print(F(" -> "));
        Serial.println(currentWP % NUM_WAYPOINTS);
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/**
 * Write joint angles to servos with hardware-limit clamping.
 */
void writeAngles(int angles[3]) {
    servo1.write(CLAMP(angles[0], RIGHT_J1_MIN, RIGHT_J1_MAX));
    servo2.write(CLAMP(angles[1], RIGHT_J2_MIN, RIGHT_J2_MAX));
    servo3.write(CLAMP(angles[2], RIGHT_J3_MIN, RIGHT_J3_MAX));
}

/**
 * Smooth-step (cubic Hermite) interpolation: maps t in [0,1] to [0,1]
 * with zero first derivatives at the endpoints (ease-in / ease-out).
 *   s(t) = 3t^2 - 2t^3
 */
float smoothStep(float t) {
    t = CLAMP(t, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

/**
 * Move all servos to the home (rest) position immediately.
 */
void moveToHome() {
    servo1.write(CLAMP(waypoints[0][0], RIGHT_J1_MIN, RIGHT_J1_MAX));
    servo2.write(CLAMP(waypoints[0][1], RIGHT_J2_MIN, RIGHT_J2_MAX));
    servo3.write(CLAMP(waypoints[0][2], RIGHT_J3_MIN, RIGHT_J3_MAX));
    for (int j = 0; j < 3; j++) fromAngles[j] = waypoints[0][j];
    currentWP = 1;
    stepCount = 0;
    Serial.println(F("Home position."));
}

/**
 * Non-blocking serial command handler.
 */
void handleSerial() {
    if (!Serial.available()) return;
    char cmd = Serial.read();
    switch (cmd) {
        case 'S': case 's':
            armState = STOPPED;
            Serial.println(F("STOPPED."));
            break;
        case 'R': case 'r':
            armState = MOVING;
            Serial.println(F("RESUMED."));
            break;
        case 'H': case 'h':
            armState = MOVING;
            moveToHome();
            break;
        default:
            break;
    }
}
