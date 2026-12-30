# Historial Completo de Iteraciones y Mejoras — SCARA DM-HC V1

Este documento registra en orden cronológico **todas las iteraciones, pivotes de ingeniería, experimentos (exitosos y fallidos) y mejoras verificadas** realizadas exclusivamente sobre el **SCARA DM-HC V1** entre agosto de 2025 y diciembre de 2026.

---

## Resumen Cuantitativo de Evolución del Control en SCARA V1

| Iteración | Fecha | Arquitectura de Control | Pasos de Entrenam. | Colisiones Reales | Éxito Eval. | Error Final Medio | Error `p95` / Mediana | Estado |
|---|---|---|---:|:---:|---:|---:|---:|---|
| **HW + FW `SR-Code-V6.5`** | Dic 2025 – Ago 2026 | Lazo abierto `AccelStepper` + Web 3D IK | N/A | Chequeo 2D Web | Operativo | No medido en banco | — | `[VALIDADO FÍSICAMENTE]` |
| **RL-0 (Legacy Cinemático)** | Oct 2026 | SAC 6 obs (sin física, $\Delta q = \pm 0{,}04$) | `100.000` | No | Sin eval. separada | `11,5–51,4 mm` *(4 pts)* | — | `[HISTÓRICO]` |
| **SIM-1 (MuJoCo CAD + FF)** | 1 nov 2026 | PD (`500 Hz`) vs **PD + Feedforward Vel.** | N/A (tray. 20 s) | No | `4/4` endpoints | `16,67 → 2,32 mm` RMS | Máx `55,66 → 7,97 mm` (`-85,7 %`) | `[SIMULADO]` |
| **RL-2a (SAC CPU lento)** | 13 nov 2026 | SAC `[128,128]`, vel. lentas, `buf=100k` | `500.000` | No | `0,0 %` | `24,51 mm` mejor / `52,16 mm` final | — | `[SIMULADO / EXP.]` |
| **RL-2b (SAC CPU 5.33M)** | 17 nov 2026 | SAC `[128,128]`, vel. lentas, `buf=100k` | `5.330.000` | No | `0,0 %` | `29,59 mm` (@1M) → `113,04 mm` | Olvido catastrófico | `[HALLAZGO NEGATIVO]` |
| **RL-2c (SAC CPU 4.03M)** | 19 nov 2026 | **PD (500 Hz) + SAC (25 Hz)**, límites V6.5, `buf=1M` | **`4.034.447`** | Escudo ROS 2 | **`70,0 %`** (10 eps) | **`3,83 mm`** (`mejor.zip` @3,60M) | **`4,16 mm`** mediana (100 metas) | `[SIMULADO]` + `[VIVO EN HW]` |
| **RL-3a (SAC V2 512+DR)** | 24 dic 2026 | SAC `[512,512,256]`, penal. `-0,02/step` + DR | `250.000+` | **Sí (XML)** | `0,0 %` (`7` col.) | `160,31 mm` | Suicidio / colisión | `[HALLAZGO NEGATIVO]` |
| **RL-3b (SAC V2.1 Exp)** | 24 dic 2026 | SAC `[256,256]`, exp. dual positiva + bono `+100` | `1.500.000` | **Sí (XML)** | **`76,7 %`** (`0` col.) | `16,81 mm` *(0 hacking)* | `0` *reward hacking* | `[SIMULADO]` |
| **RL-4a (MJX GPU 20M)** | 24 dic 2026 | MuJoCo MJX + JAX (A100, `41.549 pasos/s`) | `20.000.768` | **Sí (MJX)** | **`94,53 %`** `@ 5 mm` | `7,46 mm` (@11M) | `1` col. / `256` eps | `[SIMULADO]` |
| **RL-4b (MJX 200M Ultra)** | 24 dic 2026 | **MJX + JAX A100** (`46.935 pasos/s`, tol `3 mm`) | **`200.003.584`** | **Sí (MJX)** | **`100,0 %`** `@ 3 mm` | **`1,24 mm`** (`512` eps) | **`p95 = 2,45 mm`**, **`0` col.** | `[SIMULADO]` |
| **RL-4c (MJX 200M DR)** | 24 dic 2026 | **MJX + JAX A100 + DR 4.096 plantas** (`0–1,2 kg`) | **`200.003.584`** | **Sí (MJX)** | **`97,85 %`** DR `@ 3 mm` | **`3,28 mm`** DR | **`p95 = 2,59 mm`**, **`0` col. DR** | `[SIMULADO]` |
| **RL-4d (MJX 200M RMA)** | 25 dic 2026 | **MJX + JAX A100 + RMA Stack-4 (`K=4`, 88 dims)** | **`200.003.584`** | **Sí (MJX)** | **`99,80 %`** DR `@ 3 mm` | **`1,81 mm`** DR (`512` eps) | **`p95 = 2,60 mm`**, **`0` col.** | `[SIMULADO]` |

---

## 1. Iteraciones Mecánicas y de Hardware (Ago 2025 – Nov 2026)

### 1.1 Diseño Conceptual → Modelo Imprimible V1.2 (Ago–Oct 2025)
- **Modelo inicial básico:** Primer bosquejo 3D en Autodesk Inventor sin canales internos de cables ni reductores integrados.
- **Rediseño V1.2 orientado a manufactura FDM (`240 × 240 × 360 mm`):**
  - Integración de alojamientos para insertos roscados de latón, canales internos de cableado y tapas embellecedoras (`Cover Arm1`, `CoverArm2`).
  - Diseño e integración de **dos etapas idénticas de reducción `35,637:1`** (correa GT2 `7:1` + planetario impreso 3D `56/11 = 5,091:1`) para hombro y codo, simplificando repuestos y programación.
  - Sustitución del rodamiento comercial `6817` (`85×110×13 mm`) por una versión **impresa en 3D** ante falta de stock local.
  - Adopción de columna vertical con 2 perfiles `20×40 mm`, 10 ruedas V-slot y husillo `T8` de acople directo en la base (eje Z prismático en base).

### 1.2 Pivote Electrónico (RPi 4 + Adafruit HAT → Arduino Mega 2560 + RAMPS 1.5)
- El diseño original de septiembre 2025 proponía controlar los motores desde una **Raspberry Pi 4 Model B** mediante **2× Adafruit DC & Stepper HAT por bus I2C**.
- **Mejora implementada:** Migración completa a **Arduino Mega 2560 + RAMPS 1.5 + 3× drivers A4988 + 3× MakerBot Endstops + fuente `12 V / 300 W`**, logrando generación determinística de pulsos en tiempo real (`AccelStepper`), menor costo y mayor robustez frente a latencia de bus I2C.

### 1.3 Pesaje Físico y Calibración Inercial SI (Oct–Nov 2026)
- Desarmado y pesaje físico anidado en balanza (`A = 180 g`, `B = 508 g`, `C = 1.392 g`, `D = 2.374 g`, NEMA 17 = `287 g`, servo RC = `38 g` frente a los `55 g` de catálogo obsoletos).
- Construcción del ensamblaje de análisis `Conjunto_movil_Z_analisis.iam` en Inventor 2027 con densidades equivalentes trazables (`3,518 g/cm³` NEMA 17, `1,237 g/cm³` servo, `1,0 g/cm³` rodamiento `6817` impreso, `7,85 g/cm³` rodamiento `6302` acero, `8,8 g/cm³` tuerca bronce) y auditoría algebraica SI en `analysis/auditar_propiedades_inventor_ajustadas.py` (tensores definidos positivos y cumplimiento de desigualdades triangulares).

---

## 2. Iteraciones de Firmware e Interfaz Web (`SR-Code-V6.5`)

### 2.1 De Sketch Monolítico (`Scara_DM-HC_V1.ino`) a Arquitectura Modular (`SR-Code-V6.5`)
- Separación limpia en 4 archivos (`IDE-V6.5.ino`, `RobotConfig.h`, `ScaraController.h`, `ScaraController.cpp`).
- **Mejoras clave incorporadas en `SR-Code-V6.5`:**
  1. **Lectura Serial no bloqueante** con buffer de línea (`115.200 baud`) y pre-procesamiento inmediato de comandos de configuración (`V`, `Q`, `F`) antes de ejecutar movimientos en la misma línea.
  2. **Tres modos de movimiento (`X0/X1/X2`):** `SYNC` (cálculo analítico de tiempos de rampa trapezoidal `estimateAxisTime()` para llegada simultánea), `Z-PRIORITY` (evita arrastrar piezas subiendo Z antes de mover XY y bajando Z después) e **`INDEPENDENT` (`X2`)** (no bloqueante, clave para streaming en tiempo real desde ROS 2).
  3. **Homing reforzado (`G`):** Secuencia `Z → S → E` con retroceso (`HOMING_BACKOFF_DIST = 5 mm`), segunda aproximación lenta (`600 pasos/s`), reintento automático de hombro desplazando el codo `-45°` si está bloqueado, e interrupción inmediata por `'D'`.
  4. **Persistencia en EEPROM (`0xBEEF2024`):** Guarda posición, velocidades y aceleraciones (`K`), restaurando contadores al encender.
  5. **Soft Stop térmico (`60 s`):** Desactiva drivers automáticamente tras 60 s de inactividad y los reactiva en *Auto-Wake* salvo parada manual `'D'`.
  6. **Rutinas embarcadas:** `runDemo()` (2 cubos) y `runEndurance()` (ciclo continuo de 6 cubos).

### 2.2 Centro de Control Web 3D (`Scara Web V6.5.html`)
- Interfaz autónoma HTML/CSS/JS con **Web Serial API** + **Three.js r128**:
  - Planificador 2D interactivo (*Ghost IK*) con verificación en tiempo real de alcance y colisión contra el pilar central (`130 × 120 mm`).
  - Gemelo 3D sincronizado con telemetría `P` cada `150 ms` y modo `DEBUG` offline.
  - Grabador/reproductor de secuencias con retardos, comentarios y exportación/importación `.json`.

---

## 3. Iteraciones de Simulación Física, Deep RL (SAC / MJX) y ROS 2

### 3.1 Iteración 0 — Prototipo Cinemático SAC 100k + ROS 2 Inicial (Oct 2026)
- Primer entorno puramente cinemático (`q += action`, `6` observaciones, sin masas ni física) y paquetes ROS 2 iniciales (`scara_description`, `scara_rl`).
- **Auditoría crítica (`V1_revision_y_plan_scara_2026-10-23.md`):** Detectó mezcla de unidades en la acción (`0,04 rad` vs `4 cm` en Z), discrepancias entre longitudes del URDF (`0,20/0,15 m`) y la FK (`0,18/0,19 m`), signo invertido de Z en Xacro y ausencia de evaluación separada.

### 3.2 Iteración 1 — Modelo MuJoCo 3.16 desde STEP + Feedforward de Velocidad (1 nov 2026)
- Extracción geométrica directa desde `Scara_DM-HC_V1.step` con OpenCASCADE (`OCP`): 35 componentes principales en 36 mallas STL, identificación analítica de ejes cilíndricos y verificación FK/IK sobre **`1.009` poses** (`error máx. 8,83×10⁻¹⁶ m`).
- **Mejora en control clásico:** Al inyectar prealimentación de velocidad $u = q_{\text{des}} + (k_v / k_p)\,\dot{q}_{\text{des}}$ sobre la misma trayectoria quíntica de `20 s`, el error máximo del TCP bajó de **`55,66 mm` a `7,97 mm` (`-85,7 %`)** y el error RMS de **`16,67 mm` a `2,32 mm` (`-86,1 %`)**.

### 3.3 Iteración 2 — Entrenamiento SAC en MuJoCo con Masas Reales y Límites V6.5 (10–19 nov 2026)
- Integración de los **`2,374 kg` reales** y los límites exactos de `SR-Code-V6.5` (`100 °/s`, `100 °/s²` en S/E; `20 mm/s`, `15 mm/s²` en Z), control en cascada **SAC (`25 Hz`) → PD + feedforward + gravedad (`500 Hz`)**, `22` observaciones y recompensa 80/20.
- **Benchmark CPU vs GPU para MLP `[128, 128]`:** CPU 1 hilo (`129,9 pasos/s` en i7-10700; **`141,4 pasos/s`** en Ryzen 5 5600G) superó **1,74×** a GPU CUDA (`74,6 pasos/s`) por menor overhead de kernels en un único entorno CPU.
- **Resolución de olvido catastrófico:** En la corrida 2 (`5,33M` pasos con `buffer_size = 100k`), el buffer se sobrescribió 53 veces degradando el error de `29,59 mm` a `113,04 mm`. Al ampliar a **`buffer_size = 1.000.000`** en la corrida 3 (`4.034.447` pasos, `7 h 55 min`), se obtuvo **`0` olvido catastrófico**, **`0` violaciones** en `1.610` evaluaciones, **`70 %` éxito** (`3,83 mm` error medio en `mejor.zip` @ 3,60M) y **`4,16 mm` mediana** en 100 metas inéditas.
- **Descubrimiento y mitigación del *Reward Hacking*:** Al pagar `+1,0/paso` dentro de `5 mm` sin bono terminal (`success_bonus = 0`), la red aprendió a oscilar levemente en el borde del objetivo para cosechar `+156..+221` puntos hasta el paso 500. Se mitigó inmediatamente en despliegue con **`arrival_latch = True`** (`≤ 5 mm`, `≤ 25 mm/s` por 2 pasos).

### 3.4 Iteración 3 — Despliegue en Vivo en Hardware Real vía ROS 2 Humble + RViz2 + `COM5` (20 nov – 18 dic 2026)
- **Puente Windows TCP↔Serial (`puente_serial_windows.py`):** Conecta WSL2 con el Arduino en `COM5` sin `usbipd`, enviando parada de emergencia `'D'` automática al cerrar.
- **Inversión simétrica del codo (`invert_e = True`):** Corrigió por software la diferencia de convención entre `joint_2` (`0 0 1`) y el robot físico sin tocar cableado ni romper el homing.
- **Escudo anticolisión del pilar (`is_safe_pose`)** + parada de emergencia `/scara_estop`.
- **Optimización RViz2 y solución definitiva de congelamientos WSL2:**
  - Decimación de las 36 mallas STL exclusivas de RViz (`503.513 → 73.186` triángulos, **`6,9×` más livianas**): CPU de `rviz2` bajó de `67,7 %` a **`33,3 %`**, RAM de `453 MB` a **`291 MB`**.
  - Diagnóstico y corrección de congelamientos de `4,8 s` cada `5 s` en WSL2 causados por el conflicto entre el reloj de Windows y `systemd-timesyncd` (`±15,56 s`): enmascarado permanente de `systemd-timesyncd`, migración de timers a **`ClockType.STEADY_TIME`**, `robot_state_publisher` a `60 Hz` (`ignore_timestamp: True`) y FastDDS en UDPv4 puro → `/joint_states`, `/tf` y `/demo_scene` estabilizados en **`25,0 Hz` exactos (`0` saltos)**.
- **Pruebas en vivo (3, 17 y 18 dic 2026):** Ejecución continua de trayectorias y demo de torre de 3 cubos (`20/20` *waypoints* `< 4,89 mm`) comandando el **SCARA DM-HC V1 físico en `COM5`** hasta `F1.00` (100 % velocidad).

### 3.5 Iteración 4 — SAC V2 Colab: Cero *Reward Hacking* y Colisiones Reales (24 dic 2026)
- Generación de `scara_sac_v2.xml` con **colisiones físicas activas** (cápsulas en `brazo_2`, `muneca`, pilar central y suelo) y muestreo garantizado libre de colisiones (`sample_collision_free_q`).
- **Lección aprendida (`run_v2_512_512_256`):** La primera formulación V2 con penalización por tiempo `-0,02/step` y DR activo desde el inicio indujo comportamiento suicida (buscar colisión rápida para cortar pérdidas negativas), resultando en **`0,0 %` éxito y `7` colisiones**.
- **Corrección (`SAC V2.1`, `run_v2_1_exp_256`):** Recompensa densa **estrictamente positiva** de doble escala exponencial $0{,}7\,e^{-5d} + 0{,}3\,e^{-40d} - 0{,}1\,\text{suavidad}$ + bono terminal **`+100`** (mayor que $1/(1-\gamma)$) y eliminación de `held/required_hold` de la observación → **`76,7 %` éxito (`30` eps), `0` colisiones, `0` violaciones y `0` *reward hacking***.

### 3.6 Iteración 5 — MuJoCo MJX + JAX 100 % GPU en A100-80GB (200M pasos, DR y RMA Stack-4, 24–25 dic 2026)
- Compilación de `scara_v1_mjx.xml` (sin mallas STL visuales, verificado bit-a-bit contra `scara_sac_v2.xml` en 500 poses con error FK $< 10^{-12}\text{ m}$ y gravedad $< 10^{-12}\text{ N}$).
- Ejecución de **1.024–4.096 entornos en paralelo 100 % en VRAM** (`~40.600–46.900 pasos/s`, **>300×** más rápido que CPU):
  1. **Run `20M` (prueba inicial):** `94,53 %` éxito `@ 5 mm`, `7,46 mm` media (`481 s`).
  2. **Run `200M Nominal Ultra` (`4.261 s`):** **`100,0 %` éxito `@ 3 mm` (`512/512` eps)**, **`1,24 mm`** error medio, **`p95 = 2,45 mm`**, **`0` colisiones**, **`0` *reward hacking***.
  3. **Run `200M DR Adaptativo` (`4.891 s`):** `4.096` variantes físicas simultáneas en VRAM (masas `±20 %`, carga útil **`0–1,2 kg`**, longitudes `L1/L2 ±8 %`, TCP `±5 mm`, amortiguación `±40 %`, ganancias PD `±15 %`, vel. `±25 %`, acel. `±35 %`, ruido obs `0,004`) → **`97,85 %` éxito DR `@ 3 mm`**, `3,28 mm` media, `0` colisiones DR.
  4. **Run `200M RMA Stack-4` (`4.916 s`, 10 checkpoints cada 20M):** *Rapid Motor Adaptation* con pila temporal **`K = 4` pasos (`88` dims)** para identificación implícita de la planta en vivo + repulsión suave de topes (`|q1| > 85°`, `|q2| > 165°`) y horizonte $\gamma = 0{,}99$ / bono `+150` → **`99,80 %` éxito DR extremo `@ 3 mm` (`511/512` eps)**, **`1,81 mm`** error medio, **`p95 = 2,60 mm`**, **`0` colisiones nominal y DR**.
- **Exportación ligera e inferencia 100 % NumPy (`inferencia_sac_v1_mjx.py`):** Los actores entrenados (`.npz`, `1,6–1,7 MB`) ejecutan inferencia determinista sin JAX ni PyTorch, listos para integrarse en Windows o ROS 2 Humble, y se incluyen con una **Demo Interactiva 3D** y 5 animaciones GIF comparativas.
