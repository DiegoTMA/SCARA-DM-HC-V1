# Manual Técnico, de Ensamblaje, Electrónica y Operación — SCARA DM-HC V1

**Versión del manual:** 1.0 (Consolidación abierta SCARA V1)  
**Alcance:** Exclusivamente **SCARA DM-HC V1** (arquitectura **PRRR** con eje Z en la base, Arduino Mega 2560 + RAMPS 1.5, firmware `SR-Code-V6.5`, interfaz Web Three.js y pila MuJoCo / SAC / MJX / ROS 2).

---

## Tabla de Contenidos

1. [Arquitectura Mecánica y Cinemática (PRRR)](#1-arquitectura-mecánica-y-cinemática-prrr)
2. [Requisitos de Impresión 3D y Preparación de Piezas](#2-requisitos-de-impresión-3d-y-preparación-de-piezas)
3. [Ensamblaje Mecánico Paso a Paso](#3-ensamblaje-mecánico-paso-a-paso)
4. [Instalación Eléctrica, Pineado RAMPS 1.5 y Seguridad](#4-instalación-eléctrica-pineado-ramps-15-y-seguridad)
5. [Instalación y Operación del Firmware `SR-Code-V6.5`](#5-instalación-y-operación-del-firmware-sr-code-v65)
6. [Operación con la Interfaz Web 3D (`Scara Web V6.5.html`)](#6-operación-con-la-interfaz-web-3d-scara-web-v65html)
7. [Simulación MuJoCo, Políticas SAC / MJX A100 y Demo Interactiva 3D](#7-simulación-mujoco-políticas-sac--mjx-a100-y-demo-interactiva-3d)
8. [Despliegue en Vivo con ROS 2 Humble y Puente Serial `COM5`](#8-despliegue-en-vivo-con-ros-2-humble-y-puente-serial-com5)
9. [Mantenimiento Preventivo y Solución de Fallas](#9-mantenimiento-preventivo-y-solución-de-fallas)

---

## 1. Arquitectura Mecánica y Cinemática (PRRR)

A diferencia de los robots SCARA industriales clásicos tipo RRPR (donde el eje Z cuelga al final del segundo eslabón), el **SCARA DM-HC V1** utiliza una topología **PRRR (eje Z prismático en la base)**:

```text
Base fija + Columna 2040 (Motor Z + Husillo T8)
   └──► Eje Z (Prismático, 0..177 mm físicos) ──► Carro Z móvil (Shoulder + 10 ruedas V-slot + Planetario Hombro)
           └──► Articulación S / joint_1 (Hombro, ±90°) ──► Primer Brazo (L1 = 180 mm + Motor E + Planetario Codo)
                   └──► Articulación E / joint_2 (Codo, ±180°) ──► Segundo Brazo (L2 = 180 mm + Soporte Muñeca)
                           └──► Articulación W (Muñeca servo RC, 0..180°) ──► Pinza paralela C (0..100 %, offset ~15 mm)
```

### 1.1 Parámetros Cinemáticos Denavit-Hartenberg (PRRR)

| Eslabón / Eje | Tipo | Parámetro geométrico | Valor nominal | Rango software (`RobotConfig.h`) |
|---|---|---|---:|---|
| **Z (`joint_z`)** | Prismático (en base) | Carrera vertical $d_z$ | `0 .. 177 mm` físicos (`180 mm` FW) | `0` a `180 mm` |
| **S (`joint_1`)** | Revoluto (hombro) | Longitud brazo 1 ($L_1$) | **`180,0 mm`** | `-90°` a `+90°` |
| **E (`joint_2`)** | Revoluto (codo) | Longitud brazo 2 ($L_2$) | **`180,0 mm`** (`195,0 mm` c/offset) | `-180°` a `+180°` |
| **W (muñeca)** | Revoluto (servo RC) | Offset punta TCP ($L_3$) | **`~12,5–15,0 mm`** | `0°` a `180°` (comando servo) |
| **C (pinza)** | Paralela cremallera | Mapeo servo RC | `20°` (abierta) .. `120°` (cerrada) | `0 %` a `100 %` |

### 1.2 Cinemática Directa (FK) e Inversa (IK) en el Plano XY

Con $L_1 = 0{,}180\text{ m}$ y $L_{2,\text{ef}} = L_2 + L_3 = 0{,}195\text{ m}$ (verificado sobre `1.000` poses en `analysis/calc_01_v1_completo.py` con error numérico $< 10^{-15}\text{ m}$):

$$x = L_1 \cos(\theta_1) + L_{2,\text{ef}} \cos(\theta_1 + \theta_2)$$
$$y = L_1 \sin(\theta_1) + L_{2,\text{ef}} \sin(\theta_1 + \theta_2)$$
$$z = d_z, \qquad \phi = \theta_1 + \theta_2 + \theta_4$$

Para la cinemática inversa (doble rama *elbow-up / elbow-down*):

$$D = \frac{x^2 + y^2 - L_1^2 - L_{2,\text{ef}}^2}{2 L_1 L_{2,\text{ef}}}, \qquad \theta_2 = \operatorname{atan2}\left(\pm\sqrt{1 - D^2},\; D\right)$$
$$\theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}\left(L_{2,\text{ef}} \sin\theta_2,\; L_1 + L_{2,\text{ef}} \cos\theta_2\right)$$

### 1.3 Zona de Exclusión del Pilar Central (Colisiones)

La columna vertical ocupa una caja rectangular en el plano XY (`Web-V6.5/js/main.js` y escudo `is_safe_pose` en ROS 2):
- **Ancho del pilar:** `130 mm` (`X ∈ [-65, +65] mm`).
- **Profundidad del pilar:** `120 mm` (`Y ∈ [-175, -55] mm`, offset `P_OFFSET_Y = -55 mm`).
- **Envolvente de brazo:** ancho `ARM_WIDTH = 95 mm`, radio de seguridad de muñeca `35 mm`.

---

## 2. Requisitos de Impresión 3D y Preparación de Piezas

Todas las piezas estructurales fueron diseñadas para imprimirse en una impresora FDM de volumen mínimo **`240 × 240 × 360 mm`** (consultar archivos CAD en [`../cad/`](../cad/) y listado completo en [`BOM_Y_TORNILLERIA_V1.md`](BOM_Y_TORNILLERIA_V1.md)):

| Grupo de piezas | Piezas CAD (`Scara_DM-HC_V1.step`) | Material usado en V1 físico | Notas de manufactura |
|---|---|---|---|
| **Hombro y brazos móviles** | `Shoulder:1 3D`, `Brazo:1 3D`, `Brazo2 3D`, `Cover Arm1:1 3D`, `CoverArm2:1 3D` | **PLA-CF** (PLA con fibra de carbono) | Priorizar rigidez torsional y paredes perimetrales robustas; verificar holguras para insertos de latón. |
| **Base, tapas columna y pinza** | `Base-new:1 3D`, `Bottom Lid:1 3D`, `Top lid:1 3D`, `Extremo Efector:1 3D`, `grbk` | **PLA básico** | La base alberga la fuente `12 V`, interruptor AC y electrónica Arduino/RAMPS. |
| **Reductores planetarios (`×2`)** | `Ring 45t`, `Sun Gear` (11T), `4× Planet 17t`, `Carrier`, `Part16` (x2 juegos) | **PLA / PLA-CF** | Imprimir con altura de capa fina (`0,12–0,16 mm`) y compensación de expansión horizontal para evitar trabamiento entre dientes. |
| **Rodamiento `6817` impreso (`×2`)** | `bearing_6817` (`85 × 110 × 13 mm`) | **PLA** *(impreso 3D en V1 físico)* | Puede sustituirse por rodamiento metálico comercial `6817-2RS` si se dispone de presupuesto y stock (mejora rigidez y reduce holgura). |
| **Acople flexible Z** | `Flexible_coupling_for_3d_print` | **PLA / PETG** | Alternativa recomendada para replicación: acople metálico flexible `5 mm → 8 mm`. |

### Preparación previa al armado
1. **Insertos roscados de latón:** Instalar todas las tuercas moleteadas termofijables (del kit de 330 piezas) con cautín a ~200–220 °C, manteniéndolas estrictamente perpendiculares a la cara de apoyo y dejando enfriar sin esfuerzo.
2. **Limpieza de engranajes planetarios:** Eliminar cualquier rebaba (*elephant foot* o costuras Z) en los dientes de `Ring 45t`, `Sun Gear` y los `4` planetas `17t` por etapa; girar manualmente en seco hasta lograr rotación suave sin puntos duros y aplicar grasa ligera compatible con polímeros.

---

## 3. Ensamblaje Mecánico Paso a Paso

### Fase 1 — Base, Columna Vertical y Eje Z
1. **Base estructural (`Base-new:1 3D` + `Bottom Lid:1 3D`):** Instalar el zócalo AC con fusible e interruptor (`AC-08 / AC-14-F18`), fijar la fuente `12 V / 300 W` y preparar el alojamiento de Arduino Mega 2560 + RAMPS 1.5.
2. **Montaje de columna `20×40`:** Insertar y atornillar los **2 perfiles de aluminio `20×40 mm`** verticalmente en la base, verificando escuadra (`90°`) respecto a la placa base.
3. **Motor Z y husillo `T8`:** Fijar el motor paso a paso NEMA 17 del eje Z en la base, acoplarlo de forma **directa (1:1)** al husillo `T8 × 500 mm` mediante el acople flexible (`Flexible_coupling_for_3d_print`), e instalar el soporte/rodamiento superior (`6002` / `Top lid:1 3D`) y la barra guía de acero de `12 mm` (`Steel rod 12mm_MIR`).
4. **Endstop inferior de Z:** Montar el final de carrera `MakerBot_Endstop` en la zona inferior de la columna para que se accione al bajar el carro (`Z = 0 mm`).

### Fase 2 — Carro Móvil Z (`Shoulder:1 3D`) y Planetario del Hombro
1. **Tuerca de bronce T8:** Fijar `Nut Lead Screw T8-Pitch2` en el alojamiento del carro Z.
2. **Ruedas V-slot (`10× V Wheel`):** Montar las ruedas sobre el carro `Shoulder:1 3D` y deslizar el conjunto por los canales de los perfiles `20×40` enroscando el husillo `T8`. Ajustar la precarga de las ruedas para eliminar juego lateral sin atascar el desplazamiento vertical.
3. **Motor del Hombro (`S`) y etapa GT2 + Planetario:**
   - Instalar el motor NEMA 17 de hombro con polea dentada `GT2 16T` (eje `5 mm`).
   - Ensamblar el primer reductor planetario (`Ring 45t`, `Sun Gear 11T`, `4× Planet 17t`, `Carrier`, `Part16`) con los rodamientos `6809-2RS` / `6817` (impreso) / `6302-2RS` y golillas de ajuste `0,1 mm`.
   - Instalar la correa cerrada `GT2` (relación de correa `7:1` → relación combinada `7 × 56/11 = 35,636:1 ≈ 35,637:1`) y las poleas lisas tensoras (`idler` eje `5 mm`).
   - Instalar el endstop del hombro (`S`) en el extremo derecho visto desde arriba (asignado a `S = +90°` en firmware).

### Fase 3 — Primer Brazo (`Brazo:1 3D`), Planetario del Codo y Segundo Brazo (`Brazo2 3D`)
1. **Primer brazo (`L1 = 180 mm`):** Acoplar `Brazo:1 3D` a la salida del planetario del hombro.
2. **Motor del Codo (`E`) y segunda etapa GT2 + Planetario:** Instalar el segundo NEMA 17 dentro del primer brazo junto con su polea `GT2 16T`, correa `GT2` (tensado simplificado) y el segundo conjunto planetario idéntico (`35,637:1`).
3. **Endstop del codo (`E`):** Fijar el interruptor en la posición de plegado bajo el primer brazo (girando horario desde postura extendida; asignado a `E = -180°` en firmware).
4. **Segundo brazo (`L2 = 180 mm`) y tapas:** Acoplar `Brazo2 3D` a la salida del planetario del codo. Pasar el arnés de cables de los servos (`W`, `C`) y endstops por los canales internos antes de cerrar `Cover Arm1:1 3D` y `CoverArm2:1 3D`.

### Fase 4 — Muñeca (`W`) y Pinza Paralela (`C`)
1. **Encapsulado de muñeca (`Extremo Efector:1 3D`):** Instalar el primer servomotor RC (`38 g`, tipo `MG996R`/`MG995`) encargado de rotar el efector `0–180°`.
2. **Mecanismo de pinza (`grbk`):** Ensamblar el segundo servomotor RC (`38 g`) con el tren de engranajes/cremallera de apertura paralela y montar los dedos. Verificar que el recorrido mecánico libre corresponda al rango de comando `20°` (abierta, `C0`) a `120°` (cerrada, `C100`) sin forzar tope mecánico del servo.

### Verificación física de masas al finalizar el ensamblaje
Si replica el V1, puede validar su construcción contrastando con los **pesajes físicos de referencia en balanza** (`[VALIDADO FÍSICAMENTE]`):
- **Grupo A** (Pinza + soporte + 2 servos): **`180 g`**
- **Grupo B** (Segundo brazo + A, sin planetario codo): **`508 g`** *(brazo 2 solo = `328 g`)*
- **Grupo C** (Primer brazo + planetario codo + B, sin carro Z ni planetario hombro): **`1.392 g`** *(brazo 1 + codo = `884 g`)*
- **Grupo D** (Carro Z completo con ruedas + planetario hombro + C, sin base/motor Z/husillo): **`2.374 g`**

---

## 4. Instalación Eléctrica, Pineado RAMPS 1.5 y Seguridad

### 4.1 Tabla de Conexiones (`RobotConfig.h`)

| Subsistema | Eje / Función | Pines Arduino Mega / RAMPS 1.5 | Lógica / Notas |
|---|---|---|---|
| **Driver Hombro (`S`)** | Slot X en RAMPS (A4988) | `STEP = D54`, `DIR = D55`, `EN = D38` | `EN = LOW` activa motor; `S_StepPerDeg = -39,5967` |
| **Driver Codo (`E`)** | Slot Y en RAMPS (A4988) | `STEP = D60`, `DIR = D61`, `EN = D56` | `E_StepPerDeg = +39,5967` |
| **Driver Eje Z (`Z`)** | Slot Z en RAMPS (A4988) | `STEP = D46`, `DIR = D48`, `EN = D62` | `Z_StepPerMM = 200,0` *(ver nota de microstepping abajo)* |
| **Endstop Hombro (`S`)** | X-MIN / X-MAX | `D3` (`INPUT_PULLUP`) | Activo en **`LOW`** (asigna `S = +90°`) |
| **Endstop Codo (`E`)** | Y-MIN / Y-MAX | `D14` (`INPUT_PULLUP`) | Activo en **`LOW`** (asigna `E = -180°`) |
| **Endstop Eje Z (`Z`)** | Z-MIN | `D18` (`INPUT_PULLUP`) | Activo en **`LOW`** (asigna `Z = 0 mm` abajo) |
| **Servo Muñeca (`W`)** | Rail Servos RAMPS | `D4` (PWM `Servo.h`) | Rango `0°..180°`, neutro inicial `90°` |
| **Servo Pinza (`C`)** | Rail Servos RAMPS | `D5` (PWM `Servo.h`) | `0 % → 20°` (abierta), `100 % → 120°` (cerrada) |
| **Alimentación principal** | Bornes `12 V` RAMPS | `12 V DC / 300 W` | Fusible AC en entrada `AC-08`; verificar polaridad antes de energizar |

### 4.2 Ajuste de Drivers A4988 y Microstepping

> [!WARNING]
> **Reglas eléctricas críticas antes de energizar:**
> 1. **Nunca desconecte un motor paso a paso con la fuente de 12 V encendida** (daña instantáneamente el driver A4988 por pico inductivo).
> 2. **Verifique `Vref` en cada A4988** con multímetro antes de operar bajo carga. Con resistencias *sense* marcadas **`R100`** (`0,10 Ω`), la fórmula estándar de Pololu/Allegro A4988 es $I_{\max} = V_{\text{ref}} / (8 \times R_S) = V_{\text{ref}} / 0{,}8$. Para motores `17HS15-1504S-X1` (`1,5 A/fase`), no exceder `Vref ≈ 0,80–0,96 V` (`1,0–1,2 A`) con disipadores y ventilación activa.
> 3. **Jumpers de microstepping (`MS1/MS2/MS3`):** En A4988, `MS1=HIGH, MS2=LOW, MS3=LOW` configura medio paso (`1/2`, `MICROSTEP = 2`). Confirme el avance real de Z con regla tras el primer homing (ver discrepancia documentada en [`LIMITES_Y_VALIDACION_EPISTEMICA_V1.md`](LIMITES_Y_VALIDACION_EPISTEMICA_V1.md)).
> 4. **Alimentación de servos (`D4/D5`):** Asegúrese de alimentar el bus de `5 V` de servos en RAMPS mediante un regulador externo `5 V / ≥ 3 A` (jumper `VCC–5V` o BEC dedicado) para evitar reinicios del Arduino Mega cuando ambos servos hacen fuerza simultánea.

---

## 5. Instalación y Operación del Firmware `SR-Code-V6.5`

El código fuente validado está en [`../firmware/SR-Code-V6.5/arduino/IDE-V6.5/`](../firmware/SR-Code-V6.5/arduino/IDE-V6.5/):
- `IDE-V6.5.ino` — Bucle principal no bloqueante y lectura Serial (`115.200 baud`).
- `RobotConfig.h` — Pines, constantes mecánicas, límites y firma EEPROM (`0xBEEF2024`).
- `ScaraController.h` / `ScaraController.cpp` — Control de ejes (`AccelStepper`), homing con reintento, modos de movimiento, EEPROM, Soft Stop (`60 s`), `runDemo()` y `runEndurance()`.

### 5.1 Compilación y Carga
1. Instalar **Arduino IDE** (v1.8 o v2.x) y la librería **`AccelStepper`** desde el Library Manager.
2. Abrir `IDE-V6.5.ino` (los 4 archivos deben residir dentro de la misma carpeta `IDE-V6.5/`).
3. Seleccionar Placa: **`Arduino Mega or Mega 2560`**, Procesador: **`ATmega2560`**, Puerto: el `COM` asignado (ej. `COM5`).
4. Cargar el sketch y abrir el Monitor Serial a **`115200 baudios`** con terminación de línea **`Newline (\n)`**.

### 5.2 Referencia Completa de Comandos Serial (`SR-Code-V6.5`)

Se pueden encadenar múltiples comandos separados por espacio en una sola línea (ejemplo: `X2 F0.50 S30 E-45 Z120 W90 C0`):

| Comando | Parámetro | Función |
|---|---|---|
| **`G`** | — | **Homing físico obligatorio** (orden: `Z → S → E`). Asigna `Z=0` abajo (y sube a `100 mm`), `S=+90°` en endstop (aparca en `0°`), `E=-180°` en endstop (aparca en `0°`), abre pinza `C=0` y guarda en EEPROM. *(Bloqueante ~5–10 s; acepta `'D'` como E-Stop inmediato.)* |
| **`A`** | — | **Activa motores** (`ENABLE = LOW`) y limpia el estado `manual_stop`. |
| **`D`** | — | **Parada de Emergencia / Desactivar motores** (`ENABLE = HIGH`), detiene rampas y guarda posición actual. Activa `manual_stop = true` (no re-activa automáticamente hasta recibir `A`). |
| **`S<val>`** | `-90 .. +90` (°) | Mueve el hombro al ángulo objetivo. |
| **`E<val>`** | `-180 .. +180` (°) | Mueve el codo al ángulo objetivo. |
| **`Z<val>`** | `0 .. 180` (mm) | Mueve el carro vertical Z (`0..177 mm` físicos recomendados). |
| **`W<val>`** | `0 .. 180` (°) | Posiciona el servo de muñeca (inmediato). |
| **`C<val>`** | `0 .. 100` (%) | Posiciona la pinza (`0 %` = `20°` abierta, `100 %` = `120°` cerrada; agarre típico de cubos `C65`). |
| **`X0`** | — | Modo **`SYNC`**: calcula el tiempo de rampa de cada eje y escala velocidades para llegada simultánea. |
| **`X1`** | — | Modo **`Z-PRIORITY`** *(por defecto al arrancar)*: al subir mueve Z primero y luego XY; al bajar mueve XY primero y luego Z. **Bloqueante** (`runAllToStop()`). |
| **`X2`** | — | Modo **`INDEPENDENT`**: no bloqueante, ejecuta los 3 ejes en paralelo de inmediato. **Obligatorio para control continuo desde ROS 2 / SAC.** |
| **`F<val>`** | `0.01 .. 1.00` | Factor global multiplicador de velocidad máxima (`F0.25` = 25 %, `F1.00` = 100 %). |
| **`VS` / `VE` / `VZ`** | `°/s` o `mm/s` | Configura velocidad máxima en unidades físicas (ej. `VS80`, `VZ15`). |
| **`QS` / `QE` / `QZ`** | `°/s²` o `mm/s²` | Configura aceleración en unidades físicas (ej. `QS80`, `QZ12`). |
| **`P`** | — | Imprime telemetría actual: `POS -> S:.. E:.. Z:.. W:.. C:..`, `VEL -> ...`, `F:..`, `ACC -> ...`. |
| **`K`** | — | Guarda posición, velocidades y aceleraciones actuales en EEPROM (`0xBEEF2024`). |
| **`M`** | — | Ejecuta rutina `runDemo()` (pick & place interno de 2 cubos). |
| **`U`** | — | Ejecuta rutina `runEndurance()` (ciclo continuo de 6 cubos ida y vuelta; detener con `'D'`). |

> **Soft Stop automático:** Tras **60 segundos** sin movimiento ni comandos, el firmware apaga automáticamente los drivers (`ENABLE = HIGH`) para evitar sobrecalentamiento de los motores NEMA 17 y los A4988. Al recibir un nuevo comando de movimiento (`S/E/Z/G/M`), realiza *Auto-Wake* salvo que se haya enviado `D` manualmente.

---

## 6. Operación con la Interfaz Web 3D (`Scara Web V6.5.html`)

Ubicada en [`../firmware/SR-Code-V6.5/web_threejs/`](../firmware/SR-Code-V6.5/web_threejs/), permite operar el robot sin instalar ningún software adicional mediante **Web Serial API** (requiere Google Chrome o Microsoft Edge):

1. Abrir `Scara Web V6.5.html` directamente en Chrome/Edge (con conexión a internet para cargar Three.js r128 desde CDN, o servir localmente).
2. Presionar **`CONNECT USB`** y seleccionar el puerto del Arduino Mega (`115.200 baud`). *(El botón **`DEBUG OFF/ON`** permite simular toda la interfaz sin robot físico conectado.)*
3. **Panel izquierdo:**
   - **PLANNER (Ghost — IK 2D):** Arrastre el TCP o el codo en el plano XY y use el slider vertical `Z` para planificar la postura fantasma con verificación en tiempo real de alcance (`360 mm`) y colisión contra el pilar central (`130 × 120 mm`).
   - **LIVE 3D VIEW (Three.js):** Gemelo 3D interactivo (clic izquierdo rota, clic derecho desplaza, rueda hace zoom) sincronizado por *polling* `P` cada `150 ms`.
4. **Panel derecho:**
   - Botones **`HOME` (`G`)**, **`ON` (`A`)**, **`STOP` (`D`)**, **`GO TO`**, **`SYNC`** y **`SAVE` (`K`)**.
   - Edición en vivo de `X/Y/Z`, `S/E/W`, `VEL/ACC`, selector de modo (`Sync / Z-Priority / Independent`), sliders de **Speed (`F`)**, **Claw (`C`)** y **Wrist (`W`)**.
   - **Secuenciador (`Sequence`):** Grabar puntos (`REC` / `+`), añadir retardos `D(s)` y comentarios, reproducir (`▶`), y **exportar / importar secuencias en formato `.json`**.

---

## 7. Simulación MuJoCo, Políticas SAC / MJX A100 y Demo Interactiva 3D

El repositorio incluye las **5 generaciones completas de simulación y Deep RL** del SCARA V1:

### 7.1 Demo Interactiva 3D con Políticas A100 (Recomendada para probar en 1 minuto)
```powershell
cd simulation/05_sac_mjx_gpu_a100/demos
uv run --with mujoco --with gymnasium --with numpy python demo_interactiva_punto_seleccionable.py
```
- **Interfaz Tk + visor 3D MuJoCo en paralelo:** haga clic en cualquier punto del espacio de trabajo XY, ajuste la altura `Z`, inyecte carga útil de **`0,0` a `1,2 kg`** en vivo en la muñeca y compare al instante:
  1. `A100 RMA Stack-4` (`99,80 %` éxito DR extremo `@ 3 mm`, `1,81 mm` error medio)
  2. `A100 Nominal Ultra` (`100,0 %` éxito `@ 3 mm`, `1,24 mm` error medio)
  3. `A100 DR Adaptativo` (`97,85 %` éxito DR `@ 3 mm`, `3,28 mm` error medio)
  4. `Solo PD` (controlador clásico sin SAC por IK directa)
- Active **«Trazar Círculo»** para observar seguimiento continuo en tiempo real.

### 7.2 Banco Dinámico MuJoCo PD vs Feedforward (`simulation/02_mujoco_cad_dynamics/`)
```powershell
cd simulation/02_mujoco_cad_dynamics
uv run --with mujoco --with numpy python comparar_controladores.py --sin-visor
```
Reproduce la trayectoria quíntica de `20 s` (`-85,7 %` error pico TCP y `-86,1 %` error RMS con compensación de velocidad).

### 7.3 Evaluación y Reentrenamiento SAC CPU (`simulation/03_sac_cpu_limites_v65/`)
```powershell
cd simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65
python verificar_entorno.py
python verificar_recompensa.py
python evaluar_sac.py ../modelo_entrenado_4M_base/mejor.zip --episodios 10
```

### 7.4 Reentrenamiento en GPU (Google Colab A100 / L4)
- **SAC V2 (SB3 + colisiones reales):** abrir `simulation/04_sac_v2_collisions_dr/SCARA_V1_SAC_V2_Colab.ipynb` en Colab.
- **SAC MJX 100 % GPU (JAX, 40–47k pasos/s en A100):** abrir `simulation/05_sac_mjx_gpu_a100/SCARA_V1_MJX_GPU_Colab.ipynb` y ejecutar cualquiera de los 3 entrenadores (`entrenar_mjx_sac_puro.py`, `entrenar_mjx_sac_dr_ultra.py`, `entrenar_mjx_sac_rma_stack4.py`).

---

## 8. Despliegue en Vivo con ROS 2 Humble y Puente Serial `COM5`

Consulte la guía completa y detallada (incluyendo fix de reloj WSL2, tópicos, `invert_e=True` y secuencia de arranque seguro) en **[`ARQUITECTURA_ROS2_Y_HARDWARE.md`](ARQUITECTURA_ROS2_Y_HARDWARE.md)**.

### Resumen de secuencia de encendido seguro en hardware físico
1. Cerrar Arduino IDE, Monitor Serial y `Scara Web V6.5.html` (liberar `COM5`).
2. Despejar un radio libre de **40 cm** alrededor del robot y verificar que la base esté firme.
3. Energizar fuente `12 V` y conectar USB al PC Windows.
4. Iniciar puente Windows:
   ```powershell
   python simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65/puente_serial_windows.py --puerto COM5
   ```
5. En Ubuntu WSL2 (`ROS 2 Humble`), lanzar RViz y `sac_hardware_bridge` (`enable_hardware:=true`, iniciar con `speed_factor:=0.25`).
6. Ejecutar **Homing obligatorio (`G`)** vía `/scara_command` y esperar a que el brazo estacione físicamente en `S = 0°, E = 0°, Z = 100 mm`.
7. Enviar metas solo después de verificar el homing. Para parada de emergencia instantánea: publicar `true` en `/scara_estop` o presionar `Ctrl+C` (envía `'D'` automáticamente).

---

## 9. Mantenimiento Preventivo y Solución de Fallas

### Checklist de mantenimiento periódico (V1 físico)
- **Antes de cada sesión:** Revisar tensión de correas GT2 en hombro y codo, holgura de las 10 ruedas V-slot en la columna `2040`, firmeza de los 3 finales de carrera y limpieza del husillo `T8`.
- **Cada ~10 horas de uso:** Inspeccionar desgaste en dientes de los reductores planetarios 3D y en las pistas del rodamiento `6817` impreso; verificar temperatura de motores NEMA 17 y disipadores A4988; comprobar apriete de tornillería sobre insertos de latón.

### Tabla rápida de solución de fallas

| Síntoma | Causa más probable | Solución verificada |
|---|---|---|
| Arduino responde `Error: Falta Homing (G).` | EEPROM vacía o primer arranque | Enviar `G` antes de cualquier comando `S/E/Z`. |
| El brazo real gira el codo (`E`) en sentido inverso a MuJoCo/RViz | `joint_2` en `scara_sac.xml` tiene eje `0 0 1` (antihorario) vs firmware horario | Mantener `invert_e:=true` en `sac_hardware_bridge.py`. **NO invertir cables ni `E_StepPerDeg`** (rompería el homing). |
| Movimiento a saltos o bloqueado durante control continuo por Serial | Firmware en modo `X1` (`Z-PRIORITY`, bloqueante) | Enviar `X2` (`INDEPENDENT`) al iniciar el control continuo. |
| Motores se apagan tras 1 minuto en reposo | *Soft Stop* automático (`60 s`) de `SR-Code-V6.5` | Comportamiento normal de protección térmica; enviar cualquier comando de movimiento (o `A` si se usó `D`). |
| Congelamientos de ~5 s en RViz2 / `TF_OLD_DATA` bajo WSL2 | Pelea de reloj entre Windows y `systemd-timesyncd` | Enmascarar `systemd-timesyncd` en WSL2 y usar timers `ClockType.STEADY_TIME` (ver [`ARQUITECTURA_ROS2_Y_HARDWARE.md`](ARQUITECTURA_ROS2_Y_HARDWARE.md)). |
| Pequeño vaivén lateral al llegar a la meta con `mejor.zip` (4M CPU) | *Reward hacking* de `in_goal` en la versión CPU 4M | Mantener `arrival_latch:=true` en el puente ROS 2, o migrar a las políticas **SAC V2 / MJX A100** (cero *reward hacking*). |
| El desplazamiento real de Z es el doble o la mitad del comandado | Desajuste entre jumper físico A4988 (`MS1..MS3`) y `Z_StepPerMM = 200` | Medir carrera real con regla en un comando pequeño (ej. `Z100` → `Z120`) antes de editar `RobotConfig.h`. |
