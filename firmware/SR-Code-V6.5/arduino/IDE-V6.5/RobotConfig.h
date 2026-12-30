#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include <Arduino.h>

// --------------------- DEFINICIÓN DE PINES -----------------------
// Drivers
#define S_STEP_PIN 54
#define S_DIR_PIN 55
#define S_EN_PIN 38

#define E_STEP_PIN 60
#define E_DIR_PIN 61
#define E_EN_PIN 56

#define Z_STEP_PIN 46
#define Z_DIR_PIN 48
#define Z_EN_PIN 62

// Endstops
#define S_ESTOP_PIN 3
#define E_ESTOP_PIN 14
#define Z_ESTOP_PIN 18

// Servos
#define W_SERVO_PIN 4
#define C_SERVO_PIN 5

// ------------------ CONFIGURACIÓN MECÁNICA -----------------------
const float StepPerRev = 200.0;
const float GEAR_RATIO = 35.637;
const float MICROSTEP = 2.0; 

// Calibración pasos
const float S_StepPerDeg = -1.0 * (StepPerRev * MICROSTEP * GEAR_RATIO) / 360.0;
const float E_StepPerDeg = (StepPerRev * MICROSTEP * GEAR_RATIO) / 360.0;
const float Z_StepPerMM = 100.0 * MICROSTEP;

// Límites Físicos
const float S_MIN = -90;
const float S_MAX = 90;
const float E_MIN = -180;
const float E_MAX = 180;
const float Z_MIN = 0;
const float Z_MAX = 180;
const float W_MIN = 0;
const float W_MAX = 180;

// Garra
const float C_MIN_PERCENT = 0;
const float C_MAX_PERCENT = 100;
const int C_SERVO_OPEN = 20;
const int C_SERVO_CLOSED = 120;

// Homing
const float HOMING_FAST = 1200;
const float HOMING_SLOW = 600;
const float HOMING_BACKOFF_DIST = 5.0;
const float Z_HOMING_LIFT_MM = 100.0;
const float S_HOMING_PARK_DEG = 0.0;
const int ENDSTOP_HIT_STATE = LOW;
const int ENDSTOP_IDLE_STATE = HIGH;

// Modos de Movimiento
#define MOTION_MODE_SYNC 0
#define MOTION_MODE_Z_PRIORITY 1
#define MOTION_MODE_INDEPENDENT 2

// EEPROM
const uint32_t EEPROM_SIG = 0xBEEF2024;
const int EEPROM_ADDR = 0;

#endif