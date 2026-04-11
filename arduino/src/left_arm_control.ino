/**
 * left_arm_control.ino — Left arm servo controller (traffic-guard trajectory).
 *
 * Author  : Ahmed Abdelkader (ID: 2004439)
 * Project : Right & Left Arm Robot — MATLAB/Simscape + Arduino
 * Date    : 2024
 * License : MIT
 *
 * Description:
 *   Controls three servo motors on the left arm to execute a smooth
 *   traffic-guard hand signal: the arm sweeps laterally from a rest
 *   position to a full horizontal extension (stop gesture) and back,
 *   repeating continuously.
 *
 *   Timing uses millis() exclusively — delay() is not used anywhere —
 *   keeping the controller non-blocking and responsive to serial input.
 *
 * Hardware:
 *   - Arduino Uno (separate unit from right arm)
 *   - 3 × hobby servo motors
 *   - External 5 V / 1 A power supply for servos
 *   - Pin assignments: see ../config/pin_config.h
 *
 * Trajectory (traffic guard — 7 waypoints):
 *   WP  θ1 (°)  θ2 (°)  θ3 (°)   Description
 *   1     90      70      90      Rest beside body
 *   2     85      80     100      Begin lateral raise
 *   3     80      90     105      Half extension
 *   4     75      90     110      Full extension — stop signal
 *   5     75      90     110      Hold at stop (same angles → pause)
 *   6     82      80     100      Sweep back
 *   7     90      70      90      Return to rest
 *
 * Serial commands (9600 baud):
 *   'S' — Stop motion and hold current position
 *   'R' — Resume motion from current waypoint
 *   'H' — Move immediately to rest/home position
 *   'E' — Execute one single cycle then stop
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
    {90, 70,  90},    // 0: rest
    {85, 80, 100},    // 1: begin raise
    {80, 90, 105},    // 2: half extension
    {75, 90, 110},    // 3: full stop signal
    {75, 90, 110},    // 4: hold (duplicate → pause effect)
    {82, 80, 100},    // 5: sweep back
    {90, 70,  90},    // 6: return to rest
};

// ---------------------------------------------------------------------------
// State machine
// ---------------------------------------------------------------------------
enum ArmState { MOVING, STOPPED, SINGLE_CYCLE };
ArmState armState    = MOVING;
bool     cycleActive = false;

int  currentWP    = 0;
int  stepCount    = 0;
int  fromAngles[3];
unsigned long lastStepTime = 0;

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(SERIAL_BAUD);
    Serial.println(F("Left Arm Controller — Traffic Guard"));
    Serial.println(F("Commands: S=Stop  R=Resume  H=Home  E=Execute one cycle"));

    servo1.attach(LEFT_SERVO1_PIN, SERVO_PULSE_MIN, SERVO_PULSE_MAX);
    servo2.attach(LEFT_SERVO2_PIN, SERVO_PULSE_MIN, SERVO_PULSE_MAX);
    servo3.attach(LEFT_SERVO3_PIN, SERVO_PULSE_MIN, SERVO_PULSE_MAX);

    moveToHome();
    currentWP = 1;

    Serial.println(F("Ready."));
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------
void loop() {
    handleSerial();

    if (armState == STOPPED) return;

    unsigned long now = millis();
    if (now - lastStepTime < STEP_INTERVAL_MS) return;
    lastStepTime = now;

    int targetWP = currentWP % NUM_WAYPOINTS;
    float alpha  = smoothStep((float)(stepCount + 1) / SERVO_STEPS);

    int angles[3];
    for (int j = 0; j < 3; j++) {
        angles[j] = (int)(fromAngles[j] + alpha * (waypoints[targetWP][j] - fromAngles[j]));
    }

    writeAngles(angles);
    stepCount++;

    if (stepCount >= SERVO_STEPS) {
        for (int j = 0; j < 3; j++) {
            fromAngles[j] = waypoints[targetWP][j];
        }

        // If single-cycle mode and we just finished the last WP, stop
        if (armState == SINGLE_CYCLE && targetWP == NUM_WAYPOINTS - 1) {
            armState = STOPPED;
            Serial.println(F("Single cycle complete."));
        }

        currentWP = (currentWP + 1) % NUM_WAYPOINTS;
        stepCount = 0;

        Serial.print(F("WP ")); Serial.print(targetWP);
        Serial.print(F(" -> ")); Serial.println(currentWP % NUM_WAYPOINTS);
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

void writeAngles(int angles[3]) {
    servo1.write(CLAMP(angles[0], LEFT_J1_MIN, LEFT_J1_MAX));
    servo2.write(CLAMP(angles[1], LEFT_J2_MIN, LEFT_J2_MAX));
    servo3.write(CLAMP(angles[2], LEFT_J3_MIN, LEFT_J3_MAX));
}

float smoothStep(float t) {
    t = CLAMP(t, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

void moveToHome() {
    servo1.write(CLAMP(waypoints[0][0], LEFT_J1_MIN, LEFT_J1_MAX));
    servo2.write(CLAMP(waypoints[0][1], LEFT_J2_MIN, LEFT_J2_MAX));
    servo3.write(CLAMP(waypoints[0][2], LEFT_J3_MIN, LEFT_J3_MAX));
    for (int j = 0; j < 3; j++) fromAngles[j] = waypoints[0][j];
    currentWP = 1;
    stepCount = 0;
    Serial.println(F("Home position."));
}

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
        case 'E': case 'e':
            armState = SINGLE_CYCLE;
            moveToHome();
            Serial.println(F("Executing one cycle..."));
            break;
        default:
            break;
    }
}
