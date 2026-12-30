#include "ScaraController.h"

ScaraController::ScaraController()
    : shoulder(AccelStepper::DRIVER, S_STEP_PIN, S_DIR_PIN),
      elbow(AccelStepper::DRIVER, E_STEP_PIN, E_DIR_PIN),
      z_axis(AccelStepper::DRIVER, Z_STEP_PIN, Z_DIR_PIN)
{
    // Valores por defecto iniciales
    motor_en = false;
    isHomed = false;
    manual_stop = false;
    s_angle = 0;
    e_angle = 0;
    z_pos = 0;
    w_angle = 90;
    c_percent = 0;
    currentSpeedFactor = 1.0;
    motionMode = MOTION_MODE_Z_PRIORITY; // Default: Z-Priority

    // Velocidades Base (Se sobreescriben con EEPROM si existe)
    S_MaxSpeed = 4000; S_Accel = 4000;
    E_MaxSpeed = 4000; E_Accel = 4000;
    Z_MaxSpeed = 4000; Z_Accel = 3000;

    // Soft Stop Init
    lastActivityTime = millis();
}

void ScaraController::begin() {
    // Configurar Pines
    pinMode(S_EN_PIN, OUTPUT); digitalWrite(S_EN_PIN, HIGH);
    pinMode(E_EN_PIN, OUTPUT); digitalWrite(E_EN_PIN, HIGH);
    pinMode(Z_EN_PIN, OUTPUT); digitalWrite(Z_EN_PIN, HIGH);

    pinMode(S_ESTOP_PIN, INPUT_PULLUP);
    pinMode(E_ESTOP_PIN, INPUT_PULLUP);
    pinMode(Z_ESTOP_PIN, INPUT_PULLUP);

    wrist.attach(W_SERVO_PIN);
    claw.attach(C_SERVO_PIN);

    // Cargar memoria
    loadFromEEPROM();

    // Aplicar estado inicial
    setWrist(w_angle);
    setClaw(c_percent);
    resetSpeeds();

    if (isHomed) {
        Serial.println("EEPROM encontrada. Listo.");
        // Restaurar contadores de pasos
        shoulder.setCurrentPosition((long)(s_angle * S_StepPerDeg));
        elbow.setCurrentPosition((long)(e_angle * E_StepPerDeg));
        z_axis.setCurrentPosition((long)(z_pos * Z_StepPerMM));
    } else {
        Serial.println("Memoria vacia. Homing Requerido (G).");
    }
}

void ScaraController::update() {
    // Si los motores se están moviendo, mantener activo el temporizador
    if (shoulder.distanceToGo() != 0 || elbow.distanceToGo() != 0 || z_axis.distanceToGo() != 0) {
        lastActivityTime = millis();
    }

    // Soft Stop Check
    if (motor_en && (millis() - lastActivityTime > SOFT_STOP_TIMEOUT)) {
        Serial.println("Soft Stop: Timeout.");
        setMotorsEnabled(false);
    }

    shoulder.run();
    elbow.run();
    z_axis.run();
}

// --- LOGICA DE COMANDOS ---

void ScaraController::processCommand(String line) {
    if (line.length() == 0) return;
    line.trim();

    // 0. PRE-PROCESAMIENTO DE CONFIGURACION (V, Q, F)
    // Extraer y ejecutar comandos de velocidad/aceleracion ANTES de cualquier movimiento.
    // Esto soluciona el problema de que VZ no afecte al movimiento Z en modo Z-Priority.
    int cfgIdx = 0;
    while (cfgIdx < line.length()) {
        // Saltar espacios
        while (cfgIdx < line.length() && line.charAt(cfgIdx) == ' ') cfgIdx++;
        if (cfgIdx >= line.length()) break;

        int start = cfgIdx;
        // Buscar fin del token
        while (cfgIdx < line.length() && line.charAt(cfgIdx) != ' ') cfgIdx++;
        int end = cfgIdx;

        String token = line.substring(start, end);
        char cmdChar = toupper(token.charAt(0));

        // Si es comando de config (V=Vel, Q=Acc, F=Factor)
        if (cmdChar == 'V' || cmdChar == 'Q' || cmdChar == 'F') {
            processSingleCommand(token); // Ejecutar inmediatamente
            line.remove(start, end - start); // Eliminar de la linea
            cfgIdx = start; // Resetear indice
        }
    }

    // Pre-procesamiento para Z-Priority (Modo 1)
    // Si sube (Z_target >= z_pos), ejecutar Z primero para librar colisiones.
    // Si baja (Z_target < z_pos), mover primero XY y luego bajar Z.
    String pendingZDownCmd = "";
    if (motionMode == MOTION_MODE_Z_PRIORITY) {
        int zIndex = -1;
        // Buscar 'Z' solo como inicio de comando (inicio de linea o tras espacio)
        // Esto evita confundir "VZ" (Velocidad Z) con "Z" (Movimiento Z)
        for (int i = 0; i < line.length(); i++) {
            if (line.charAt(i) == 'Z') {
                if (i == 0 || line.charAt(i - 1) == ' ') {
                    zIndex = i;
                    break;
                }
            }
        }

        if (zIndex != -1) {
            // Buscar el final del numero (espacio o fin de linea)
            int endIndex = line.indexOf(' ', zIndex);
            if (endIndex == -1) endIndex = line.length();

            String zCmd = line.substring(zIndex, endIndex);
            float targetZ = zCmd.substring(1).toFloat();

            if (targetZ >= z_pos) {
                // Subiendo: Z primero
                processSingleCommand(zCmd);
                runAllToStop();
            } else {
                // Bajando: posponer Z hasta después de mover XY
                pendingZDownCmd = zCmd;
            }

            // Eliminar el comando Z de la linea para procesar XY primero
            line.remove(zIndex, endIndex - zIndex);
        }
    }

    // Procesamiento estándar (token por token)
    int spaceIndex;
    String singleCmd;

    while (line.length() > 0) {
        spaceIndex = line.indexOf(' ');
        if (spaceIndex == -1) {
            singleCmd = line;
            line = "";
        } else {
            singleCmd = line.substring(0, spaceIndex);
            line = line.substring(spaceIndex + 1);
            line.trim();
        }

        if (singleCmd.length() > 0) processSingleCommand(singleCmd);
    }

    // Sincronización (Solo si es Modo 0 y no es Z-Priority/Independent)
    if (motionMode == MOTION_MODE_SYNC) {
        synchronizeMovements();
    }

    // En modo Z-Priority, esperar a terminar el movimiento XY
    if (motionMode == MOTION_MODE_Z_PRIORITY) {
        runAllToStop();
        // Si había un descenso pendiente, ejecutarlo ahora que XY está en posición
        if (pendingZDownCmd.length() > 0) {
            processSingleCommand(pendingZDownCmd);
            runAllToStop();
        }
    }
}

void ScaraController::processSingleCommand(String cmd) {
    if (cmd.length() == 0) return;

    // Reset Activity Timer on any command
    lastActivityTime = millis();

    char axis = toupper(cmd.charAt(0));

    // Auto-Enable Motors on Movement Commands if disabled AND NOT manually stopped
    if (!motor_en && !manual_stop && (axis == 'S' || axis == 'E' || axis == 'Z' || axis == 'G' || axis == 'M')) {
        Serial.println("Auto-Wake");
        setMotorsEnabled(true);
    }

    // 1. FACTOR DE VELOCIDAD (F) - Slider
    if (axis == 'F') {
        float factor = cmd.substring(1).toFloat();
        setSpeedFactor(factor);
        return;
    }

    // 1.5 MODO DE MOVIMIENTO (X)
    if (axis == 'X') {
        int mode = cmd.substring(1).toInt();
        if (mode >= 0 && mode <= 2) {
            motionMode = mode;
            Serial.print("Motion Mode: ");
            if (motionMode == 0) Serial.println("SYNC");
            else if (motionMode == 1) Serial.println("Z-PRIORITY");
            else Serial.println("INDEPENDENT");
        }
        return;
    }

    // 2. CONFIGURACIÓN (V=Velocidad, Q=Aceleración) - Textboxes
    if (axis == 'V' || axis == 'Q') {
        if (cmd.length() < 3) return;
        char subAxis = toupper(cmd.charAt(1));
        float val = cmd.substring(2).toFloat();

        // Convertir de Unidades Físicas (deg/s, mm/s) a Pasos (steps/s)
        float stepsVal = 0;
        if (subAxis == 'S') stepsVal = val * fabs(S_StepPerDeg);
        else if (subAxis == 'E') stepsVal = val * fabs(E_StepPerDeg);
        else if (subAxis == 'Z') stepsVal = val * fabs(Z_StepPerMM);
        else return; // Eje invalido

        if (axis == 'V') {
            if (subAxis == 'S') S_MaxSpeed = stepsVal;
            else if (subAxis == 'E') E_MaxSpeed = stepsVal;
            else if (subAxis == 'Z') Z_MaxSpeed = stepsVal;
        } else {
            if (subAxis == 'S') S_Accel = stepsVal;
            else if (subAxis == 'E') E_Accel = stepsVal;
            else if (subAxis == 'Z') Z_Accel = stepsVal;
        }
        resetSpeeds(); // Aplicar nueva configuración
        return;
    }

    // 3. COMANDOS DE SISTEMA
    if (axis == 'A') {
        manual_stop = false;
        setMotorsEnabled(true);
    } else if (axis == 'D') {
        manual_stop = true;
        setMotorsEnabled(false);
    } else if (axis == 'G') {
        Serial.println("Homing...");
        performHoming();
    } else if (axis == 'M') {
        Serial.println("Demo...");
        runDemo();
    } else if (axis == 'K') {
        saveToEEPROM();
    } else if (axis == 'P') {
        sendStatusSerial();
    } else if (axis == 'U') {
        Serial.println("Endurance Test...");
        runEndurance();
    }
    // 4. MOVIMIENTO
    else {
        float value = cmd.substring(1).toFloat();
        if (!isHomed) {
            Serial.println("Error: Falta Homing (G).");
            return;
        }
        switch (axis) {
            case 'S': setShoulder(value); break;
            case 'E': setElbow(value); break;
            case 'Z': setZ(value); break;
            case 'W': setWrist(value); break;
            case 'C': setClaw(value); break;
        }
    }
}

void ScaraController::sendStatusSerial() {
    Serial.print("POS -> S:"); Serial.print(s_angle);
    Serial.print(" E:"); Serial.print(e_angle);
    Serial.print(" Z:"); Serial.print(z_pos);
    Serial.print(" W:"); Serial.print(w_angle);
    Serial.print(" C:"); Serial.println(c_percent);

    // Reportar en Unidades Físicas (deg/s, mm/s)
    Serial.print("VEL -> S:"); Serial.print(S_MaxSpeed / fabs(S_StepPerDeg));
    Serial.print(" E:"); Serial.print(E_MaxSpeed / fabs(E_StepPerDeg));
    Serial.print(" Z:"); Serial.println(Z_MaxSpeed / fabs(Z_StepPerMM));
    Serial.print(" F:"); Serial.println(currentSpeedFactor);

    Serial.print("ACC -> S:"); Serial.print(S_Accel / fabs(S_StepPerDeg));
    Serial.print(" E:"); Serial.print(E_Accel / fabs(E_StepPerDeg));
    Serial.print(" Z:"); Serial.println(Z_Accel / fabs(Z_StepPerMM));
}

// --- ACCIONES PRINCIPALES ---

void ScaraController::setMotorsEnabled(bool state) {
    motor_en = state;
    int pinState = state ? LOW : HIGH;
    digitalWrite(S_EN_PIN, pinState);
    digitalWrite(E_EN_PIN, pinState);
    digitalWrite(Z_EN_PIN, pinState);

    if (!state) {
        shoulder.stop();
        elbow.stop();
        z_axis.stop();

        // Guardar la posición real donde se detuvo
        s_angle = shoulder.currentPosition() / S_StepPerDeg;
        e_angle = elbow.currentPosition() / E_StepPerDeg;
        z_pos = z_axis.currentPosition() / Z_StepPerMM;

        // Resync para evitar saltos al reactivar
        shoulder.setCurrentPosition(shoulder.currentPosition());
        elbow.setCurrentPosition(elbow.currentPosition());
        z_axis.setCurrentPosition(z_axis.currentPosition());
        Serial.println("Motores DESACTIVADOS (Posicion Guardada).");
    } else {
        Serial.println("Motores ACTIVADOS.");
    }
}

void ScaraController::saveToEEPROM() {
    RobotStateData cfg;
    cfg.signature = EEPROM_SIG;
    cfg.s = s_angle; cfg.e = e_angle; cfg.z = z_pos; cfg.w = w_angle; cfg.c = c_percent;
    cfg.vs = S_MaxSpeed; cfg.ve = E_MaxSpeed; cfg.vz = Z_MaxSpeed;
    cfg.as = S_Accel; cfg.ae = E_Accel; cfg.az = Z_Accel;

    EEPROM.put(EEPROM_ADDR, cfg);
    Serial.println("Configuracion guardada (OK).");
}

void ScaraController::loadFromEEPROM() {
    RobotStateData cfg;
    EEPROM.get(EEPROM_ADDR, cfg);
    if (cfg.signature == EEPROM_SIG) {
        s_angle = cfg.s; e_angle = cfg.e; z_pos = cfg.z; w_angle = cfg.w; c_percent = cfg.c;
        S_MaxSpeed = cfg.vs; E_MaxSpeed = cfg.ve; Z_MaxSpeed = cfg.vz;
        S_Accel = cfg.as; E_Accel = cfg.ae; Z_Accel = cfg.az;
        isHomed = true;
    } else {
        isHomed = false;
    }
}

// --- MOVIMIENTOS INTERNOS ---

void ScaraController::setShoulder(float angle) {
    if (!motor_en) return;
    s_angle = constrain(angle, S_MIN, S_MAX);
    shoulder.moveTo((long)(s_angle * S_StepPerDeg));
}
void ScaraController::setElbow(float angle) {
    if (!motor_en) return;
    e_angle = constrain(angle, E_MIN, E_MAX);
    elbow.moveTo((long)(e_angle * E_StepPerDeg));
}
void ScaraController::setZ(float val) {
    if (!motor_en) return;
    z_pos = constrain(val, Z_MIN, Z_MAX);
    z_axis.moveTo((long)(z_pos * Z_StepPerMM));
}
void ScaraController::setWrist(float angle) {
    w_angle = constrain(angle, W_MIN, W_MAX);
    wrist.write((int)w_angle);
}
void ScaraController::setClaw(float percent) {
    c_percent = constrain(percent, C_MIN_PERCENT, C_MAX_PERCENT);
    int sa = map((long)c_percent, 0, 100, C_SERVO_OPEN, C_SERVO_CLOSED);
    claw.write(sa);
}

// --- UTILIDADES ---

void ScaraController::resetSpeeds() {
    shoulder.setMaxSpeed(S_MaxSpeed * currentSpeedFactor); shoulder.setAcceleration(S_Accel);
    elbow.setMaxSpeed(E_MaxSpeed * currentSpeedFactor);    elbow.setAcceleration(E_Accel);
    z_axis.setMaxSpeed(Z_MaxSpeed * currentSpeedFactor);   z_axis.setAcceleration(Z_Accel);
}

void ScaraController::setSpeedFactor(float factor) {
    if (factor <= 0) return;
    currentSpeedFactor = factor;
    shoulder.setMaxSpeed(S_MaxSpeed * factor);
    elbow.setMaxSpeed(E_MaxSpeed * factor);
    z_axis.setMaxSpeed(Z_MaxSpeed * factor);
}

static float estimateAxisTime(long dist, float vMax, float accel) {
    if (dist <= 0 || vMax <= 0) return 0;
    if (accel <= 0) return (float)dist / vMax;
    float fullRampDist = (vMax * vMax) / accel;
    if ((float)dist < fullRampDist) {
        return 2.0f * sqrt((float)dist / accel);
    } else {
        return ((float)dist / vMax) + (vMax / accel);
    }
}

void ScaraController::synchronizeMovements() {
    // 0. Resetear velocidades a nominales (con factor actual) antes de calcular
    setSpeedFactor(currentSpeedFactor);

    // 1. Calcular distancias a recorrer
    long distS = abs(shoulder.distanceToGo());
    long distE = abs(elbow.distanceToGo());
    long distZ = abs(z_axis.distanceToGo());

    if (distS == 0 && distE == 0 && distZ == 0) return;

    // 2. Calcular tiempo necesario para cada eje considerando aceleración
    float timeS = estimateAxisTime(distS, shoulder.maxSpeed(), S_Accel);
    float timeE = estimateAxisTime(distE, elbow.maxSpeed(), E_Accel);
    float timeZ = estimateAxisTime(distZ, z_axis.maxSpeed(), Z_Accel);

    // 3. Encontrar el tiempo máximo (el eje más lento define el ritmo)
    float maxTime = max(timeS, max(timeE, timeZ));

    if (maxTime <= 0) return;

    // 4. Ajustar velocidades para que todos sincronicen su llegada
    if (distS > 0) shoulder.setMaxSpeed(min(shoulder.maxSpeed(), (float)distS / maxTime));
    if (distE > 0) elbow.setMaxSpeed(min(elbow.maxSpeed(), (float)distE / maxTime));
    if (distZ > 0) z_axis.setMaxSpeed(min(z_axis.maxSpeed(), (float)distZ / maxTime));

    Serial.print("Sync: T="); Serial.print(maxTime);
    Serial.print("s. VS:"); Serial.print(shoulder.maxSpeed());
    Serial.print(" VE:"); Serial.print(elbow.maxSpeed());
    Serial.print(" VZ:"); Serial.println(z_axis.maxSpeed());
}

bool ScaraController::runAllToStop() {
    while (shoulder.distanceToGo() != 0 || elbow.distanceToGo() != 0 || z_axis.distanceToGo() != 0) {
        shoulder.run();
        elbow.run();
        z_axis.run();
        while (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (toupper(c) == 'D') {
                processSingleCommand("D");
                resetSpeeds(); // Restaurar velocidades originales al detener
                return false;
            }
        }
    }
    resetSpeeds(); // Restaurar velocidades originales al terminar
    return true;
}

// --- HOMING & DEMO ---

bool ScaraController::homeAxis(AccelStepper &stepper, uint8_t pin, float stepsPerUnit, String axisName, long timeoutSteps) {
    Serial.print("Homing "); Serial.println(axisName);
    stepper.setMaxSpeed(HOMING_FAST);
    stepper.setAcceleration(S_Accel);

    long target = (timeoutSteps == 0) ? -9999999 : -timeoutSteps;
    stepper.moveTo(target);

    while (digitalRead(pin) == ENDSTOP_IDLE_STATE) {
        stepper.run();
        while (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (toupper(c) == 'D') {
                processSingleCommand("D"); // Update State
                return false;
            }
        }
    }

    stepper.stop();
    stepper.setCurrentPosition(0);
    long backoff = (long)(HOMING_BACKOFF_DIST * fabs(stepsPerUnit));
    stepper.moveTo(backoff);
    
    while (stepper.distanceToGo() != 0) {
        stepper.run();
        while (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (toupper(c) == 'D') {
                processSingleCommand("D"); // Update State
                return false;
            }
        }
    }

    stepper.setMaxSpeed(HOMING_SLOW);
    stepper.moveTo(-9999999);
    
    while (digitalRead(pin) == ENDSTOP_IDLE_STATE) {
        stepper.run();
        while (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (toupper(c) == 'D') {
                processSingleCommand("D"); // Update State
                return false;
            }
        }
    }

    stepper.stop();
    stepper.setCurrentPosition(0);
    return true;
}

void ScaraController::performHoming() {
    setMotorsEnabled(true);
    isHomed = false;
    setClaw(0);
    resetSpeeds();

    // 1. Z
    if (!homeAxis(z_axis, Z_ESTOP_PIN, Z_StepPerMM, "Z", 0)) return;
    z_axis.setMaxSpeed(Z_MaxSpeed);
    z_axis.moveTo((long)(Z_HOMING_LIFT_MM * Z_StepPerMM));
    runAllToStop();
    z_pos = Z_HOMING_LIFT_MM;

    // 2. S
    if (!homeAxis(shoulder, S_ESTOP_PIN, S_StepPerDeg, "S", 0)) {
        Serial.println("Reintentando S...");
        elbow.setMaxSpeed(E_MaxSpeed);
        elbow.move((long)(-45 * E_StepPerDeg));
        runAllToStop();
        if (!homeAxis(shoulder, S_ESTOP_PIN, S_StepPerDeg, "S", 0)) return;
    }
    shoulder.setCurrentPosition((long)(S_MAX * S_StepPerDeg));
    s_angle = S_MAX;
    shoulder.setMaxSpeed(S_MaxSpeed);
    setShoulder(S_HOMING_PARK_DEG);
    runAllToStop();

    // 3. E
    if (!homeAxis(elbow, E_ESTOP_PIN, E_StepPerDeg, "E", 0)) return;
    elbow.setCurrentPosition((long)(E_MIN * E_StepPerDeg));
    e_angle = E_MIN;
    elbow.setMaxSpeed(E_MaxSpeed);
    setElbow(0);
    runAllToStop();

    isHomed = true;
    Serial.println("Homing OK.");
    saveToEEPROM();
}

void ScaraController::runDemo() {
    if (!isHomed) { Serial.println("Error: Falta Homing."); return; }

    Serial.println("--- INICIO DEMO ---");
    resetSpeeds();

    // --- FASE 1 ---
    Serial.println("Cubo 1: Aproximando...");
    setSpeedFactor(1.0);
    setShoulder(45); setElbow(25); setZ(100); setWrist(30); setClaw(0);
    if (!runAllToStop()) { resetSpeeds(); return; } delay(200);
    sendStatusSerial();

    Serial.println("Cubo 1: Bajando...");
    setZ(70); if (!runAllToStop()) { resetSpeeds(); return; } delay(200);

    Serial.println("Cubo 1: Agarrando...");
    setClaw(65); delay(500);

    Serial.println("Cubo 1: Subiendo...");
    setZ(100); if (!runAllToStop()) { resetSpeeds(); return; } delay(200);
    sendStatusSerial();

    Serial.println("Cubo 1: Transportando...");
    setShoulder(35); setElbow(-70); setWrist(35); if (!runAllToStop()) { resetSpeeds(); return; }

    Serial.println("Cubo 1: Bajando...");
    setZ(35); if (!runAllToStop()) { resetSpeeds(); return; }
    sendStatusSerial();

    Serial.println("Cubo 1: Soltando...");
    setClaw(0); delay(500);
    setZ(100); if (!runAllToStop()) { resetSpeeds(); return; } delay(200);
    sendStatusSerial();

    // --- FASE 2 ---
    Serial.println("Cubo 2: Buscando...");
    setShoulder(45); setElbow(25); setWrist(30); setClaw(0);
    if (!runAllToStop()) { resetSpeeds(); return; } delay(500);
    sendStatusSerial();

    Serial.println("Cubo 2: Bajando...");
    setZ(30); if (!runAllToStop()) { resetSpeeds(); return; } delay(200);
    sendStatusSerial();

    Serial.println("Cubo 2: Agarrando...");
    setClaw(65); delay(500);
    sendStatusSerial();

    Serial.println("Cubo 2: Subiendo...");
    setZ(80); if (!runAllToStop()) { resetSpeeds(); return; } delay(500);
    sendStatusSerial();

    Serial.println("Cubo 2: Transportando...");
    setShoulder(35); setElbow(-70); setWrist(35); if (!runAllToStop()) { resetSpeeds(); return; }
    sendStatusSerial();

    Serial.println("Cubo 2: Bajando...");
    setZ(68); if (!runAllToStop()) { resetSpeeds(); return; }
    sendStatusSerial();

    Serial.println("Cubo 2: Soltando...");
    setClaw(0); delay(500);
    sendStatusSerial();

    Serial.println("--- FIN DEMO ---");
    resetSpeeds();
    setZ(100); setShoulder(0); setElbow(0); runAllToStop();
}

void ScaraController::runEndurance() {
    if (!isHomed) { Serial.println("Error: Falta Homing."); return; }

    Serial.println("--- INICIO ENDURANCE (5 CUBOS) ---");
    Serial.println("Enviar 'D' para detener.");
    resetSpeeds();

    float sources[6][4] = { {53, 45, 39, 180}, {-70, 160, 32, 100}, {34, 3, 45, 51}, {-6, -106, 35, 119}, {0, 0, 40, 0}, {-  51, -63, 38, 24} };
    float targets[6][4] = { {15, -93, 38, 177}, {32, -102 , 39, 163}, {46, -104, 38, 155}, {58, -104, 35, 145}, {68, -100, 30, 129}, {74, -91, 36, 115} };

    int cycle = 1;

    while (true) {
        Serial.print("--- CICLO "); Serial.print(cycle); Serial.println(" ---");

        // FASE A: SOURCE -> TARGET
        for (int i = 0; i < 6; i++) {
            Serial.print("Moviendo Cubo "); Serial.print(i+1); Serial.println(" (S->T)");

            // 1. Ir a Source (Arriba)
            setZ(100); setShoulder(sources[i][0]); setElbow(sources[i][1]); setWrist(sources[i][3]); setClaw(0);
            if (!runAllToStop()) return;

            // 2. Bajar y Agarrar
            setZ(sources[i][2]); if (!runAllToStop()) return;
            setClaw(65); delay(300);

            // 3. Subir
            setZ(100); if (!runAllToStop()) return;

            // 4. Ir a Target (Arriba)
            setShoulder(targets[i][0]); setElbow(targets[i][1]); setWrist(targets[i][3]);
            if (!runAllToStop()) return;

            // 5. Bajar y Soltar
            setZ(targets[i][2]); if (!runAllToStop()) return;
            setClaw(0); delay(300);

            // 6. Subir
            setZ(100); if (!runAllToStop()) return;
        }

        // FASE B: TARGET -> SOURCE
        for (int i = 0; i < 6; i++) {
            Serial.print("Retornando Cubo "); Serial.print(i+1); Serial.println(" (T->S)");

            // 1. Ir a Target (Arriba)
            setZ(100); setShoulder(targets[i][0]); setElbow(targets[i][1]); setWrist(targets[i][3]); setClaw(0);
            if (!runAllToStop()) return;

            // 2. Bajar y Agarrar
            setZ(targets[i][2]); if (!runAllToStop()) return;
            setClaw(65); delay(300);

            // 3. Subir
            setZ(100); if (!runAllToStop()) return;

            // 4. Ir a Source (Arriba)
            setShoulder(sources[i][0]); setElbow(sources[i][1]); setWrist(sources[i][3]);
            if (!runAllToStop()) return;

            // 5. Bajar y Soltar
            setZ(sources[i][2]); if (!runAllToStop()) return;
            setClaw(0); delay(300);

            // 6. Subir
            setZ(100); if (!runAllToStop()) return;
        }

        cycle++;
    }
}
