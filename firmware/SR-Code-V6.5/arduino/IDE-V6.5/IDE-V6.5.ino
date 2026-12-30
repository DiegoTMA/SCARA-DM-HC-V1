/*
 * ROBOT FIRMWARE V9.0 - MODULAR
 * * Estructura de archivos:
 * 1. RobotConfig.h      -> Pines y Constantes
 * 2. ScaraController.h  -> Definición de la Librería
 * 3. ScaraController.cpp-> Lógica del Robot
 * 4. RobotFirmware_v9.0.ino -> Main Loop (Este archivo)
 */

#include "ScaraController.h"

// Creamos la instancia del robot
ScaraController robot;

void setup() {
  Serial.begin(115200);
  Serial.println("Robot Firmware v9.0 (Modular) - Booting...");

  robot.begin();
}

static String serialBuffer = "";

void loop() {
  // 1. Mantener motores moviéndose
  robot.update();

  // 2. Leer comandos Seriales de forma NO bloqueante
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuffer.length() > 0) {
        serialBuffer.trim();
        if (serialBuffer.length() > 0) {
          robot.processCommand(serialBuffer);
        }
        serialBuffer = "";
      }
    } else {
      if (serialBuffer.length() < 128) {
        serialBuffer += c;
      }
    }
  }
}