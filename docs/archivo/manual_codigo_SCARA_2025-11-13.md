# **Manual de Control de Brazo Robot (RAMPS/Arduino)**

Este manual describe el funcionamiento, la configuración y los comandos seriales del firmware diseñado para controlar un brazo robótico de 2 grados de libertad (más Z, muñeca y garra) utilizando una placa RAMPS 1.5 y AccelStepper.

## **I. Descripción General del Sistema**

Este código implementa un sistema de control de posición que permite mover el brazo tanto por ángulos de junta (modo *Joint Space* \- comandos S, E, Z, W, C) como por coordenadas cartesianas (modo *Task Space* \- comandos X, Y, K).

### **Componentes Controlados**

| Eje | Nombre | Componente | Pines RAMPS | Función |
| :---- | :---- | :---- | :---- | :---- |
| **S** | Shoulder (Hombro) | Motor Paso a Paso | D54, D55, D38 | Rotación de la base. |
| **E** | Elbow (Codo) | Motor Paso a Paso | D60, D61, D56 | Movimiento del codo. |
| **Z** | Eje Z | Motor Paso a Paso | D46, D48, D62 | Movimiento vertical de la base. |
| **W** | Wrist (Muñeca) | Servo | D4 | Rotación de la muñeca. |
| **C** | Claw (Garra) | Servo | D5 | Apertura/cierre de la pinza. |

## **II. Configuración y Parámetros Críticos**

Asegúrese de que las constantes de configuración coincidan con la configuración de sus motores y la geometría física del brazo.

### **A. Constantes de Cinemática Inversa (IK)**

Estos parámetros son cruciales para el cálculo de coordenadas cartesianas. Se basan en la geometría del brazo de 2 articulaciones (Hombro y Codo).

| Constante | Valor | Descripción |
| :---- | :---- | :---- |
| L1 | 180.0 mm | Longitud del primer brazo (Hombro a Codo). |
| L2\_ARM | 180.0 mm | Longitud del segundo brazo (Codo a Muñeca). |
| GRIPPER\_OFFSET | 15.0 mm | Offset de la garra (Muñeca a Punta). |
| **L2** | 195.0 mm | Longitud efectiva para IK (L2\_ARM \+ GRIPPER\_OFFSET). |
| MAX\_REACH | 375.0 mm | Alcance máximo (L1 \+ L2). |
| MIN\_REACH | 15.0 mm | Alcance mínimo (abs(L1 \- L2)). |

### **B. Lógica de Ángulos Físicos**

| Eje | Rango Físico | Ángulo Cero (0 deg) | Ángulo Máximo (180 deg) |
| :---- | :---- | :---- | :---- |
| **E (Codo)** | 0 a 180 | Posición *Plegada* (Homing) | Posición *Extendida* |
| **W (Muñeca)** | 0 a 180 | Posición *Plega/Recogida* | Posición *Extendida* |

### **C. Lógica de Homing Reforzado**

La rutina performHoming incluye una lógica de reintento con interbloqueo para el **Eje S** si el Codo (E) está bloqueando el endstop:

| Constante | Valor | Propósito |
| :---- | :---- | :---- |
| S\_MAX\_HOMING\_STEPS | 20000 | Máximo de pasos para encontrar el endstop S antes de declarar un bloqueo. |
| E\_SAFE\_CLEARANCE\_DEG | 90.0 | Ángulo al que se mueve el Codo (E) durante un reintento para despejar la trayectoria del Hombro (S). |
| MAX\_S\_HOMING\_RETRIES | 2 | Número máximo de veces que se intentará el *homing* de S. |

## **III. Comandos Seriales (G-Code & Custom)**

Todos los comandos se envían a través del Monitor Serial (115200 baudios). Los comandos son de una sola letra seguida del valor numérico deseado (ej: S90 o G). Se pueden encadenar múltiples comandos en una línea (ej: S90 E45 Z100).

| Comando | Tipo | Parámetro | Descripción |
| :---- | :---- | :---- | :---- |
| **G** | Rutina | Ninguno | Inicia el **Homing Físico (G28)**. Mueve todos los ejes a su posición cero mecánica. Es el primer paso obligatorio. |
| **H** | Reset | Ninguno | Realiza un **Soft Home**. Resetea las posiciones de los contadores internos (steppers) a 0\. Asume que el brazo está en 0 sin moverlo. |
| **A** | Control | Ninguno | **Activa** los drivers (ENABLE=LOW). Necesario antes de cualquier movimiento. |
| **D** | Control | Ninguno | **Desactiva** los drivers (ENABLE=HIGH). Funciona como un Paro de Emergencia (runAllToStop es sensible a este comando). |
| **S** | Eje | Ángulo (0-175) | Mueve el Hombro (Shoulder) al ángulo deseado. |
| **E** | Eje | Ángulo (0-180) | Mueve el Codo (Elbow) al ángulo deseado. **Incluye Interlock de Seguridad**: primero mueve el Hombro a 90° si está fuera del rango 75°-105°. |
| **Z** | Eje | Posición (0-180 mm) | Mueve el Eje Z a la posición vertical deseada. |
| **W** | Servo | Ángulo (0-180) | Mueve la Muñeca (Wrist) al ángulo deseado. |
| **C** | Servo | Ángulo (0-120) | Mueve la Garra (Claw) al ángulo deseado (0=Cerrado, 120=Abierto). |
| **X** | IK | Distancia (mm) | Establece la coordenada X de la punta final para el siguiente comando K. |
| **Y** | IK | Distancia (mm) | Establece la coordenada Y de la punta final para el siguiente comando K. |
| **K** | IK | Ninguno | **Ejecuta** el movimiento cinemático (IK) a las últimas coordenadas (X, Y) establecidas. |
| **M** | Demo | Ninguno | Ejecuta la secuencia de demostración preprogramada. |

## **IV. Rutinas Críticas**

### **A. Cinemática Inversa (moveToTargetIK)**

Esta función utiliza los parámetros L1 y L2 para calcular los ángulos s\_target\_deg (Hombro) y e\_target\_deg (Codo) necesarios para alcanzar un punto (X, Y) específico en el plano horizontal (el plano XY del brazo).

1. **Validación de Alcance:** Comprueba que el punto (X, Y) esté dentro del MIN\_REACH (15.0 mm) y MAX\_REACH (375.0 mm).  
2. **Cálculo Ley de Cosenos:** Se calcula el ángulo interior del codo (\$\\theta\_2\$) utilizando la Ley de Cosenos.  
3. **Cálculo Ángulo del Hombro:** Se calcula el ángulo del hombro (\$\\theta\_1\$) mediante la combinación de atan2.  
4. Ajuste de Lógica de Codo: El ángulo IK del codo (0=Extend, 180=Fold) se invierte para que el ángulo físico (e\_target\_deg) se ajuste a la convención del motor (0=Plegado, 180=Extendido):  
   \$\$E\_{fisico} \= 180° \- \\theta\_{2}^{IK}\$\$

### **B. Rutina de Homing Físico (performHoming)**

El *homing* se ejecuta en una secuencia controlada para evitar colisiones:

1. **Activación de Motores:** Se activan todos los drivers (A).  
2. **Homing Z:** El Eje Z se homing y luego se levanta a **Z\_HOMING\_LIFT\_MM (100.0 mm)** para despejar el espacio de trabajo.  
3. **Homing S (Reforzado):** Se intenta el *homing* del Hombro.  
   * **Lógica de Reintento:** Si no encuentra el endstop S después de **S\_MAX\_HOMING\_STEPS**, se asume un bloqueo:  
     * El brazo S retrocede un poco.  
     * El Eje E se mueve a **90 grados** (E\_SAFE\_CLEARANCE\_DEG) para despejar el bloqueo potencial.  
     * Se reintenta el *homing* de S (hasta MAX\_S\_HOMING\_RETRIES veces).  
4. **Park S:** Una vez homed, S se mueve a la posición de *parking* de **90 grados** (S\_HOMING\_PARK\_DEG).  
5. **Homing E:** El Codo se homing, estableciendo **0 grados como la posición *Plegada***.  
6. **Actualización IK:** Los objetivos IK (target\_x, target\_y) se actualizan a la posición de *homing* y *parking* (S=90, E=0), resultando en: \$X=0\$, \$Y \= \-15.0\$ (o **\-MIN\_REACH**).