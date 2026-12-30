#ifndef SCARA_CONTROLLER_H
#define SCARA_CONTROLLER_H

#include <Arduino.h>
#include <AccelStepper.h>
#include <Servo.h>
#include <EEPROM.h>
#include "RobotConfig.h"

// Estructura de datos para EEPROM
struct RobotStateData {
  uint32_t signature;
  float s, e, z, w, c;
  float vs, ve, vz;
  float as, ae, az;
};

class ScaraController {
  public:
    ScaraController();
    
    void begin();
    void update(); // Llamar en el loop
    void processCommand(String cmd);
    
    // Comandos directos (por si se necesitan fuera)
    void setMotorsEnabled(bool state);
    void performHoming();
    void runDemo();
    void runEndurance();
    void saveToEEPROM();
    
  private:
    // Hardware Objects
    AccelStepper shoulder;
    AccelStepper elbow;
    AccelStepper z_axis;
    Servo wrist;
    Servo claw;

    // Estado Interno
    bool motor_en;
    bool isHomed;
    bool manual_stop;
    int motionMode;
    
    // Posiciones Actuales
    float s_angle, e_angle, z_pos, w_angle, c_percent;
    
    // Velocidades (Variables)
    float S_MaxSpeed, S_Accel;
    float E_MaxSpeed, E_Accel;
    float Z_MaxSpeed, Z_Accel;
    float currentSpeedFactor;

    // Soft Stop
    unsigned long lastActivityTime;
    const unsigned long SOFT_STOP_TIMEOUT = 60000; // 60 segundos

    // Métodos Internos
    void loadFromEEPROM();
    void resetSpeeds();
    void setSpeedFactor(float factor);
    void synchronizeMovements();
    bool runAllToStop();
    bool homeAxis(AccelStepper &stepper, uint8_t pin, float stepsPerUnit, String axisName, long timeoutSteps);
    
    // Movimiento individual
    void setShoulder(float angle);
    void setElbow(float angle);
    void setZ(float val);
    void setWrist(float angle);
    void setClaw(float percent);
    
    void processSingleCommand(String cmd);
    void sendStatusSerial();
};

#endif