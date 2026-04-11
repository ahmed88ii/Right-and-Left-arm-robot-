/**
 * pin_config.h — Servo pin assignments and physical limits for both arms.
 *
 * Author  : Ahmed Abdelkader (ID: 2004439)
 * Project : Right & Left Arm Robot — MATLAB/Simscape + Arduino
 * Date    : 2024
 * License : MIT
 *
 * Description:
 *   Central configuration header shared by left_arm_control.ino and
 *   right_arm_control.ino.  Defines which Arduino Uno pins drive each
 *   servo and the mechanical pulse-width limits derived from physical
 *   characterisation of the servos used.
 *
 *   Servo mapping (3 servos per arm, 6 total):
 *     Servo 1 — base yaw       (theta1)
 *     Servo 2 — shoulder pitch (theta2)
 *     Servo 3 — elbow flexion  (theta3)
 *
 *   Pulse-width convention: standard hobby servo 500–2500 µs.
 *   Physical angle range may be narrower than 0–180° for some joints —
 *   see JOINT_MIN / JOINT_MAX below.
 *
 * Wiring summary:
 *   Signal wire → Arduino digital pin (see defines below)
 *   Power (5 V) → external 5 V / 2 A supply (NOT the Arduino 5 V rail)
 *   GND         → common ground with Arduino
 */

#ifndef PIN_CONFIG_H
#define PIN_CONFIG_H

#include <Arduino.h>

// ---------------------------------------------------------------------------
// RIGHT ARM — servo signal pins (Arduino Uno digital outputs)
// ---------------------------------------------------------------------------
#define RIGHT_SERVO1_PIN   9    // base yaw
#define RIGHT_SERVO2_PIN   10   // shoulder pitch
#define RIGHT_SERVO3_PIN   11   // elbow flexion

// ---------------------------------------------------------------------------
// LEFT ARM — servo signal pins
// ---------------------------------------------------------------------------
#define LEFT_SERVO1_PIN    3    // base yaw
#define LEFT_SERVO2_PIN    5    // shoulder pitch
#define LEFT_SERVO3_PIN    6    // elbow flexion

// ---------------------------------------------------------------------------
// Servo pulse-width limits (microseconds)
// ---------------------------------------------------------------------------
#define SERVO_PULSE_MIN    500    // µs  →  0°
#define SERVO_PULSE_MAX    2500   // µs  →  180°

// ---------------------------------------------------------------------------
// Physical joint angle limits (degrees) — hardware stop protection
// ---------------------------------------------------------------------------
// Right arm
#define RIGHT_J1_MIN    0
#define RIGHT_J1_MAX    180
#define RIGHT_J2_MIN    30    // shoulder cannot go below 30° (frame collision)
#define RIGHT_J2_MAX    150
#define RIGHT_J3_MIN    0
#define RIGHT_J3_MAX    170

// Left arm
#define LEFT_J1_MIN     0
#define LEFT_J1_MAX     180
#define LEFT_J2_MIN     30
#define LEFT_J2_MAX     150
#define LEFT_J3_MIN     0
#define LEFT_J3_MAX     170

// ---------------------------------------------------------------------------
// Motion timing constants
// ---------------------------------------------------------------------------
#define STEP_INTERVAL_MS    20    // ms between interpolation steps (50 Hz)
#define SERVO_STEPS         50    // interpolation steps between waypoints

// ---------------------------------------------------------------------------
// Serial baud rate (for debug output)
// ---------------------------------------------------------------------------
#define SERIAL_BAUD         9600

// ---------------------------------------------------------------------------
// Helper macro: clamp a value between lo and hi
// ---------------------------------------------------------------------------
#define CLAMP(val, lo, hi)  ((val) < (lo) ? (lo) : ((val) > (hi) ? (hi) : (val)))

#endif  // PIN_CONFIG_H
