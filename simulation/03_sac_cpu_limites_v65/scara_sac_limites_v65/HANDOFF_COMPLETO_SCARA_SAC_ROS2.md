# Documento Técnico Integral de Traspaso (Handoff) — Proyecto Robot SCARA con Control SAC + MuJoCo + ROS 2 Humble

**Fecha de corte:** 26 de noviembre de 2026  
**Propósito:** Contexto completo y autosuficiente para que **otra IA** o un **colaborador humano** pueda estudiar a fondo el proyecto, reproducir los entrenamientos y simulaciones, operar el robot físico de forma segura y continuar el desarrollo sin perder ningún detalle técnico, decisión ni hallazgo previo.

---

## 1. Resumen Ejecutivo y Arquitectura General

El proyecto implementa control inteligente mediante **Soft Actor-Critic (SAC)** entrenado en simulación física real (**MuJoCo 3.16.0 + Stable-Baselines3 2.9.0**) para un **brazo robótico SCARA de 3 grados de libertad principales** (hombro `joint_1`/`S`, codo `joint_2`/`E`, carro vertical `joint_z`/`Z`, más muñeca `W` y pinza `C` accionadas por servos RC), e integra la política entrenada con **ROS 2 Humble** (en Ubuntu WSL2) y el prototipo físico real gobernado por **Arduino Mega + RAMPS 1.5** con el firmware **`SR-Code-V6.5`**.

### Estado actual (hito alcanzado)
* **Política base funcional entrenada:** `largo_20261119_222129_755182/mejor.zip` (paso `3,600,000` de `4,034,447`, entrenada en CPU Ryzen 5 5600G en 7 h 55 min).
* **Desempeño validado:**
  * Evaluación periódica (10 metas): **`70.0%` de éxito**, **`3.83 mm`** de distancia final promedio (`2.11 mm` cercanía mínima media), **0 violaciones articulares** en 1,610 episodios.
  * Evaluación independiente en **100 metas inéditas** (`semilla 300000`): mediana final **`4.16 mm`** (mediana mínima **`1.30 mm`**), **`70/100`** llegaron a <= 5 mm, **`58/100`** terminaron a <= 5 mm, `28%` éxito oficial + `36%` por *reward hacking* (`64%` efectivamente resueltos).
  * Ciclo continuo **Pick & Place (8 waypoints)** en MuJoCo: 6 de 8 puntos terminaron entre **`2.29 mm` y `4.24 mm`**.
* **Integración ROS 2 <-> Robot Real operativa:** Puente TCP<->Serial en Windows (`puente_serial_windows.py`) + nodos ROS 2 Humble (`sac_hardware_bridge`, `pick_place_ros2`, `random_targets_ros2`) compilados, probados extremo a extremo, con escudo anticolisión del pilar (`is_safe_pose`), parada de emergencia (`D`), factor de velocidad reducida (`F0.25`) y corrección de signo del codo (`invert_e:=true`).

```
[Clientes ROS 2: pick_place_ros2 / random_targets_ros2 / CLI]
   │  /scara_target_joints (S_deg, E_deg, Z_mm) | /scara_gripper (W, C) | /scara_command | /scara_estop
   ▼
[Nodo ROS 2: sac_hardware_bridge (Ubuntu WSL2, 25 Hz)]
   • Gemelo digital MuJoCo (22 obs -> SAC mejor.zip -> PD interno 500 Hz)
   • Filtro de seguridad: límites S/E/Z + escudo anticolisión pilar is_safe_pose + invert_e=True + E-Stop 'D'
   ├──▶ RViz (/joint_states, /target_marker) + Visor MuJoCo 3D opcional
   └──▶ TCP :9999 (10 Hz, modo X2 INDEPENDENT, F0.25)
           ▼
[Windows 11: puente_serial_windows.py (pyserial, auto E-Stop 'D' al desconectar)]
           ▼  USB Serial 115200 baudios
[Arduino Mega + RAMPS 1.5 — Firmware SR-Code-V6.5]
   • 3x NEMA 17 + A4988 (lazo abierto AccelStepper) + 2x Servos RC (W, C)
```

---

## 2. Especificaciones del Hardware Real y Firmware (`SR-Code-V6.5`)

Toda esta información proviene directamente de `SR-Code-V6.5/IDE-V6.5/RobotConfig.h`, `ScaraController.cpp`, `Web-V6.5/js/main.js` y los informes de mediciones físicas (`hardware_v1_pendiente.json`, `reducciones_v1_desde_firmware.json`, `mediciones_masas_v1.json`).

### 2.1 Electrónica y pineado (`RobotConfig.h`)
* **Placa:** Arduino Mega 2560 + shield **RAMPS 1.5**, fuente declarada `12 V / 300 W`.
* **Comunicación:** Serial USB a **`115200 baudios`**, protocolo por líneas de texto separadas por `\n`.
* **Drivers paso a paso:** Familia **A4988** (resistencias sense marcadas `R100`). **Control en lazo abierto (`AccelStepper::DRIVER`, sin encoders ni sensor de torque).**
* **Pines:**
  * **Hombro (`S`, eje X en RAMPS):** `STEP=54`, `DIR=55`, `EN=38`, Endstop `PIN=3` (`INPUT_PULLUP`, activo en `LOW`).
  * **Codo (`E`, eje Y en RAMPS):** `STEP=60`, `DIR=61`, `EN=56`, Endstop `PIN=14`.
  * **Carro Z (`Z`, eje Z en RAMPS):** `STEP=46`, `DIR=48`, `EN=62`, Endstop `PIN=18`.
  * **Servos RC (`Servo.h`):** Muñeca `W` en `PIN=4` (`0°..180°`, defecto `90°`); Garra `C` en `PIN=5` (`0%..100%` mapeado a `20°` abierto .. `120°` cerrado; en demos agarra cubos al `65%`).

### 2.2 Motores, transmisiones y calibración de pasos
* **Motores paso a paso:** Familia **NEMA 17** (`StepperOnline`), etiqueta leída en uno de los motores: **`17HS15-1504S-X1`** (catálogo: holding torque `0.45 N·m`, `1.5 A/fase`, `1.8°/paso`, `2.3 Ω`, `4.4 mH`, inercia rotor `5.4e-6 kg·m²`). Peso medido de un motor: **`287 g`**.
* **Constantes de firmware (`RobotConfig.h`):**
  * `StepPerRev = 200.0`, `MICROSTEP = 2.0`, `GEAR_RATIO = 35.637` (transmisión correa + caja planetaria impresa en PLA-CF para hombro y codo).
  * `S_StepPerDeg = -39.5967 pasos/°` (signo invertido respecto a `E`).
  * `E_StepPerDeg = +39.5967 pasos/°`.
  * `Z_StepPerMM = 100.0 * MICROSTEP = 200.0 pasos/mm` (acople directo motor–husillo con avance declarado `1 mm/vuelta`).
  * **Inconsistencia documentada pendiente de verificar en físico (sin desmontar RAMPS):** Un motor de `200 pasos/vuelta` con husillo directo de `1 mm/vuelta` requiere `200 pasos/mm` en paso completo, o `400 pasos/mm` en medio paso (`MICROSTEP = 2`). El firmware declara ambos (`MICROSTEP=2` y `Z_StepPerMM=200`). No alterar jumpers ni firmware sin medir avance físico real de Z.

### 2.3 Masas medidas reales (balanza) e inercias estimadas
* **Masa móvil vertical total (eje Z): `2.374 kg`** (excluye base fija, columna, motor Z y husillo):
  * Grupo A — Pinza + soporte (con 2 servos de `38 g` c/u): **`180 g`** (`0.180 kg`).
  * Grupo B - A — Segundo brazo (`brazo_2`): **`328 g`** (conjunto brazo 2 + pinza = **`508 g`**).
  * Grupo C - B — Primer brazo + planetaria del codo (`brazo_1`): **`884 g`** (conjunto sin carro = **`1392 g`**).
  * Grupo D - C — Carro móvil con ruedas + planetaria del hombro (`carro_z`): **`982 g`** (conjunto móvil Z total = **`2374 g`**).
* Centros de masa y tensores de inercia (`fullinertia` en `scara_sac.xml`) fueron ajustados desde informes de Autodesk Inventor escalados a los pesajes reales (ver `procedencia_masas.json`), pero siguen siendo estimaciones CAD no validadas dinámicamente en banco.

### 2.4 Geometría, límites, velocidades reales y zona de colisión del pilar
| Parámetro | Hombro (`S` / `joint_1`) | Codo (`E` / `joint_2`) | Carro Z (`Z` / `joint_z`) |
|---|---|---|---|
| **Rango firmware (`SR-Code-V6.5`)** | `-90°` a `+90°` | `-180°` a `+180°` | `0` a `180 mm` (`0..177 mm` en XML) |
| **Vel. máx. firmware (`ScaraController.cpp`)** | `4000 pasos/s` = **`101.0 °/s`** | `4000 pasos/s` = **`101.0 °/s`** | `4000 pasos/s` = **`20.0 mm/s`** |
| **Aceleración firmware (`ScaraController.cpp`)** | `4000 pasos/s²` = **`101.0 °/s²`** | `4000 pasos/s²` = **`101.0 °/s²`** | `3000 pasos/s²` = **`15.0 mm/s²`** |
| **Postura tras Homing (`G`)** | **`0.0°`** (homing en `+90°`, park en `0°`) | **`0.0°`** (homing en `-180°`, va a `0°`) | **`100.0 mm`** (homing en `0`, sube `100 mm`) |

* **Geometría 2D (`Web-V6.5/js/main.js`):** `L1 = 180 mm`, `L2 = 180 mm`, `L3 = 15 mm`, `MAX_REACH = 360 mm`, ancho de brazo `ARM_WIDTH = 95 mm`, radio de muñeca `35 mm`.
* **Caja de colisión del pilar central:** rectángulo de `130 mm` de ancho (`X in [-65, +65]`) x `120 mm` de largo (`Y in [-175, -55]`, `P_OFFSET_Y = -55 mm`).
* **Protocolo Serial de `SR-Code-V6.5`:**
  * `G`: Homing obligatorio al iniciar si EEPROM vacía (`Error: Falta Homing (G).`).
  * `A` / `D`: Activar / Desactivar motores (parada de emergencia inmediata). *Soft Stop* automático tras `60 s` de inactividad.
  * `X0` (`SYNC`), `X1` (`Z-PRIORITY`, por defecto y bloqueante), **`X2` (`INDEPENDENT`, no bloqueante — obligatorio para control continuo desde ROS 2)**.
  * `F<factor>`: Factor de velocidad global (ej. `F0.25` = 25% de velocidad).
  * `VS<deg/s> VE<deg/s> VZ<mm/s>` y `QS/QE/QZ`: Velocidades y aceleraciones en unidades físicas.
  * `S<deg> E<deg> Z<mm> W<deg> C<%>`: Consignas de movimiento.
  * `P`: Imprime `POS -> S:... E:... Z:... W:... C:...`, `VEL -> ...`, `ACC -> ...`.
  * `K`: Guardar estado en EEPROM (`0xBEEF2024`). `M` / `U`: Demo / Endurance test (6 cubos validados en físico).

---

## 3. Simulación Física MuJoCo, Control en Cascada y Función de Recompensa

### 3.1 Arquitectura de control en cascada (NO es un PID clásico)
1. **Lazo externo (`25 Hz`, `dt = 0.04 s`):** Red neuronal **SAC** (`MlpPolicy`, 2 capas ocultas `[128, 128]`). Produce tasas normalizadas en `[-1, 1]^3`, limitadas en velocidad y aceleración según `SR-Code-V6.5`, e integradas en consignas articulares `self.command`.
2. **Lazo interno en simulación (`500 Hz`, `20` subpasos de `0.002 s`):** Controlador **PD sin término integral `I`**, con **prealimentación de velocidad (*velocity feedforward*)** y compensación fija de gravedad en Z (`scara_sac.xml` + `scara_env.py` línea 124):
   `tau = kp * (q_ref - q) + kv * (dq_ref - dq) + tau_grav`
   * `joint_1` (`axis="0 0 -1"`): `kp = 8.0`, `kv = 1.6`, `forcerange = [-1.5, 1.5] N·m`, `damping = 0.05`, `armature = 0.005`.
   * `joint_2` (`axis="0 0 1"`): `kp = 4.0`, `kv = 0.6`, `forcerange = [-0.8, 0.8] N·m`, `damping = 0.03`, `armature = 0.002`.
   * `joint_z` (`axis="0 0 1"`): `kp = 800`, `kv = 90`, `bias = +23.28894 N` (`2.374 * 9.81`), `forcerange = [-80, 80] N`, `damping = 5`, `armature = 0.1` (`zeta ≈ 1.03`, críticamente amortiguado).
   * **Restricciones del XML:** `<flag contact="disable" />` (contactos desactivados), base fija, pinza fija.
3. **Lazo interno en el robot real:** `AccelStepper` (lazo abierto por pulsos con perfiles trapezoidales; sin PD ni PID).

**INVERSIÓN DE SIGNO CRÍTICA DETECTADA Y CORREGIDA (`joint_2` / Codo):**
* En `SR-Code-V6.5` (robot físico), tanto `S` como `E` giran en **sentido horario** al aumentar su ángulo (`-degToRad(s)` y `-degToRad(e)` en `main.js`).
* En `scara_sac.xml`, `joint_1` tiene `axis="0 0 -1"` (horario, coincide), pero **`joint_2` tiene `axis="0 0 1"` (antihorario, INVERTIDO respecto al robot real)**.
* **Solución aplicada:** invertir únicamente en el puente ROS 2 (`invert_e = True` por defecto en `sac_hardware_bridge.py`, aplicado simétricamente tanto en entrada `/scara_target_joints` como en salida Serial `E...`). **NUNCA invertir cables del motor ni cambiar el signo en `RobotConfig.h`**, porque rompería el Homing (`G`).

### 3.2 Espacio de observaciones (22 valores exactos) y acciones (3 valores)
Orden exacto en `ScaraReachEnv._obs()` (`float32`, shape `(22,)`):
1. `[0:3]` `(q - mid) / span` — posiciones articulares normalizadas a `[-1, 1]`.
2. `[3:6]` `qd / rate` — velocidades articulares normalizadas respecto a `action_rate`.
3. `[6:9]` `(command - mid) / span` — consigna PD actual normalizada.
4. `[9:12]` `tcp / 0.4` — posición cartesiana actual del sitio `tcp_propuesto` (m / 0.4).
5. `[12:15]` `goal / 0.4` — posición cartesiana de la meta XYZ (m / 0.4).
6. `[15:18]` `(goal - tcp) / 0.1` — vector de error cartesiano amplificado x10.
7. `[18:21]` `previous_action` — última acción en `[-1, 1]^3`.
8. `[21]` `held / required_hold` — progreso normalizado del contador de permanencia (`required_hold = 5` pasos = `0.20 s`).

**Acciones (`Box(-1, 1, shape=(3,))`):** integradas con límites reales de `SR-Code-V6.5` en `scara_sac_limites_v65/scara_env.py`:
* `action_rate = (100.0, 100.0, 0.020)` (`deg/s`, `deg/s`, `m/s`).
* `action_accel = (100.0, 100.0, 0.015)` (`deg/s²`, `deg/s²`, `m/s²`), aplicada sobre `self.command_velocity` independiente de `self.previous_action` (garantiza que `verificar_recompensa.py` pase exacto a `1e-10`).

### 3.3 Función de recompensa activa (fórmula del profesor, 11 nov 2026)
```python
suavidad = np.mean((action - self.previous_action) ** 2)
reward = -(0.8 * distance + 0.2 * suavidad)
if in_goal:
    reward += 1.0
if violation:
    reward -= 25.0
```
* **`in_goal`:** `distance <= 0.005 m` (`5 mm`) **y** `tcp_speed <= 0.020 m/s` (`20 mm/s`).
* **`success`:** `held >= 5` pasos consecutivos (`0.20 s`) sin `violation` -> termina el episodio (`terminated = True`).
* **`violation`:** cualquier articulación fuera de `jnt_range ± 1e-4` -> `-25.0` y `terminated = True`.
* **`success_bonus = 0.0`**, **`time_penalty = 0.0`**, **`action_magnitude_penalty = 0.0`**.
* **Criterio de guardado de `mejor.zip` en `entrenar_largo.py`:** `rank = (success_rate, -mean_final_distance_mm)`.

---

## 4. Historial de Entrenamientos, Benchmarks y Hallazgos Científicos

### 4.1 Por qué entrenar en CPU (1 hilo) vence a GPU en este problema
Benchmark medido en PC externo (Intel Core i7-10700 + NVIDIA GTX 1660 SUPER, 10,000 pasos):
* **GPU CUDA (`--device cuda`):** `134.12 s` (`74.56 pasos/s` efectivos).
* **CPU 1 hilo (`--device cpu --hilos 1`):** `76.98 s` (`129.90 pasos/s` efectivos — **1.74x más rápido**).
* **CPU Ryzen 5 5600G (`--device cpu --hilos 1`):** **`138.7 - 141.4 pasos/s` efectivos**.

**Explicación:** Red pequeña `[128, 128]`, `batch_size = 128`, 1 entorno MuJoCo en serie: el overhead de transferencias CUDA y sincronización OpenMP multihilo supera al cálculo en 1 solo núcleo CPU a Turbo.

### 4.2 Evolución comparativa de las 3 corridas largas

| Corrida | Hardware y duración | Configuración clave | Mejor eval (10 eps) | Final eval | Hallazgo principal |
|---|---|---|---|---|---|
| `largo_20261113_164637_659239` | i7-10700 CPU, `500k` pasos (`66.3 min`, `125.7 pasos/s`) | Velocidades lentas `[20, 30, 0.03]`, sin rampa, `buffer=100k` | `0.0%` éxito, **`24.51 mm`** (@425k) | `0.0%`, `52.16 mm` | Validó pipeline CPU; `ent_coef` cayó a `0.0031`; rebote por `seed 100004` (`262.7 mm`). |
| `largo_20261117_174036_794687` | Ryzen 5600G CPU, `5.33M` pasos (`10 h 41 min`, `138.7 pasos/s`) | Velocidades lentas `[20, 30, 0.03]`, sin rampa, `buffer=100k` | `0.0%` éxito, **`29.59 mm`** (@1.0M); `closest 11.19 mm` (@400k) | `0.0%`, `113.04 mm` | **Olvido catastrófico** después de ~1.5M: el buffer de `100k` (~200 eps) se sobrescribió 53 veces; `actor_loss` subió de `5.5` a `10.38` y `critic_loss` dio picos verticales > `0.1`. |
| **`largo_20261119_222129_755182` (BASE ACTUAL)** | Ryzen 5600G CPU, `4.03M` pasos (`7 h 55 min`, `141.4 pasos/s`) | **Límites `SR-Code-V6.5` (`[100, 100, 0.02]` + accel `[100, 100, 0.015]`) + `buffer=1,000,000`** | **`70.0%` éxito (`7/10`), `3.83 mm`** (@3.60M); min dist **`2.82 mm`** (@3.85M) | `20.0%`, **`3.88 mm`** (`ret +112.03`) | **0 olvido catastrófico**, **0 violaciones** en 1,610 episodios; **7.7x más preciso**; reveló *Reward Hacking* en `in_goal`. |

### 4.3 Evaluación independiente del modelo actual (`mejor.zip` @ 3.60M)
1. **100 metas completamente inéditas (`evaluacion_300000_100.json`, semilla `300000..300099`):**
   * Mediana distancia final: **`4.16 mm`** | Mediana cercanía mínima: **`1.30 mm`**.
   * Media distancia final: `17.76 mm` (elevada por pocos casos extremos; peor caso `265.95 mm`).
   * **`70 / 100`** llegaron a <= 5 mm; **`58 / 100`** terminaron a <= 5 mm; **`71 / 100`** terminaron a <= 10 mm.
   * Violaciones articulares: `1 / 100`.
   * Éxito oficial: **`28 / 100`** + **`36 / 100`** que llegaron a <= 5 mm y farmearon `return > +20` (**`64%` efectivamente resueltos**).
2. **Ciclo continuo Pick & Place en MuJoCo (8 waypoints, 6 s/punto):**
   * `1. Home`: `3.29 mm` | `2. Pre-Pick`: `2.29 mm` (min `0.36 mm`) | `3. Pick (bajar Z)`: `6.50 mm` | `4. Post-Pick (subir Z)`: `8.26 mm` | `5. Pre-Place`: `2.55 mm` (min `0.33 mm`) | `6. Place`: `2.82 mm` (min `2.48 mm`) | `7. Post-Place`: `2.76 mm` (min `2.43 mm`) | `8. Home`: `4.24 mm`.

### 4.4 Descubrimiento clave: *Reward Hacking* en `in_goal` (y su efecto físico visible)
* **Mecanismo matemático:** Como `in_goal` paga **`+1.0` por paso** y completar 5 pasos consecutivos **termina el episodio con `success_bonus = 0.0`**, una política que cumple limpiamente cobra máximo `+5.0` (retorno total cercano a `0` o negativo por el viaje). En cambio, una política precisa que entra a <= 5 mm durante 3–4 pasos (`+3/+4`), luego da un **pequeño meneo lateral** para superar brevemente `20 mm/s` o `5.0 mm` (reiniciando `held = 0` sin terminar el episodio) y repite el ciclo hasta el paso 500, acumula **`+156` a `+221` puntos** (verificado en `evaluacion_final.json`: `seed 100009` llegó a `0.46 mm` con retorno `+221.52`; `seed 100008` llegó a `0.05 mm` con retorno `+167.35`).
* **Manifestación física ya observada:** Al llegar al objetivo en el robot real / visor, el brazo llega al punto con precisión milimétrica pero **de repente se mueve un poco de lado a lado en vez de quedar 100% quieto**.
* **Soluciones:**
  1. **Inmediata sin re-entrenar:** agregar un **enclavamiento / zona muerta de llegada (*arrival latch*)** en `sac_hardware_bridge.py` que congele la consigna al entrar a <= 5 mm y velocidad baja hasta recibir una meta nueva.
  2. **De raíz para un entrenamiento v2:** reemplazar el bono repetible `+1.0` en `in_goal` por un bono único terminal al completar `success` (ej. `+20` o `+50`), o mantener `in_goal = +0.05` y `success_bonus = +20.0`.

---

## 5. Integración ROS 2 Humble + Windows + Hardware Real

### 5.1 Entorno de ejecución en la laptop
* **SO Host:** Windows 11 con `Python 3.12` y **`pyserial` ya instalado**.
* **WSL2:** Ubuntu con **ROS 2 Humble** (`/opt/ros/humble`, Python `3.10.12`) y entorno virtual de simulación en **`/home/hanso/scara_mujoco/.venv`** (también Python `3.10.12`, con `mujoco 3.16.0`, `stable-baselines3 2.9.0`, `gymnasium 1.3.0`).
* **Workspace ROS 2:** `/home/hanso/ros2_ws/src/scara_rl` (compilado con `colcon build --packages-select scara_rl --symlink-install`).
* **Puente USB sin `usbipd`:** `puente_serial_windows.py` corre en Windows PowerShell, abre `COMx` con `pyserial`, escucha en TCP `0.0.0.0:9999` y reenvía líneas entre WSL2 y el Arduino. En WSL2, `sac_hardware_bridge` autodetecta la IP del host Windows leyendo el gateway por defecto en `/proc/net/route`. Si se cae la conexión o se presiona `Ctrl+C`, ambos lados envían **`D\n`** (desactivar motores).

### 5.2 Nodos ROS 2 y tabla de tópicos/parámetros

| Nodo (`ros2 run scara_rl ...`) | Rol | Parámetros clave |
|---|---|---|
| `sac_hardware_bridge` | Controlador principal SAC + gemelo MuJoCo `25 Hz` + RViz + escudo pilar + enclavamiento de llegada + puente Serial `10 Hz` | `model_path`, `enable_hardware` (`false`), `serial_url` (`tcp://auto:9999` o `/dev/ttyACM0`), `baudrate` (`115200`), `speed_factor` (`0.25`), `serial_hz` (`10.0`), `render_mujoco` (`false`), `invert_s` (`false`), **`invert_e` (`true`)**, `invert_z` (`false`), `auto_home` (`false`), **`arrival_latch` (`true`)**, `arrival_tol_mm` (`5.0`), `arrival_speed_mm_s` (`25.0`), `arrival_hold_steps` (`2`) |
| `pick_place_ros2` | Publica secuencia Pick & Place de 8 puntos + muñeca `W` + garra `C` (`0%` / `65%`) | `seconds_per_step` (`6.0`) |
| `random_targets_ros2` | Publica puntos aleatorios seguros filtrados contra el pilar (destino y trayectoria directa) | `seconds_per_target` (`8.0`), `max_targets` (`0`), `seed` (`-1`), `s_min/max` (`-75/75`), `e_min/max` (`-120/120`), `z_min/max` (`35/150`), `min_jump_deg` (`20.0`) |
| `sac_controller` | Controlador cinemático antiguo (oct 2026, 6 obs, solo RViz) — conservado intacto por compatibilidad | — |

**Tópicos de `sac_hardware_bridge`:**
* **Suscribe:**
  * `/scara_target_joints` (`geometry_msgs/Point`): meta en coordenadas reales `SR-Code-V6.5` `(S_deg, E_deg, Z_mm)`. Valida `is_safe_pose`, aplica inversión de signos hacia MuJoCo y calcula XYZ alcanzable vía FK.
  * `/scara_target` (`geometry_msgs/Point`): meta cartesiana directa `(X, Y, Z)` en metros en el marco de MuJoCo.
  * `/scara_gripper` (`geometry_msgs/Point`): `x = W_deg (0..180)`, `y = C_percent (0..100)` -> envía `W.. C..` al Arduino.
  * `/scara_command` (`std_msgs/String`): comando directo al firmware (`"G"`, `"P"`, `"F0.5"`, `"A"`, `"D"`). Con `"G"` reinicia el gemelo a `(0°, 0°, 100 mm)`.
  * `/scara_estop` (`std_msgs/Bool`): `true` detiene la política y envía `D` de inmediato; `false` reactiva con `A`.
* **Publica:** `/joint_states` (`sensor_msgs/JointState`), `/target_marker` (`visualization_msgs/Marker`), `/scara_status` (`std_msgs/String` JSON a `2 Hz`).

### 5.3 Comandos exactos de operación segura (robot real)

1. **Terminal 1 (Windows PowerShell — Puente Serial):**
   ```powershell
   python "C:\Users\hanso\.gemini\antigravity\scratch\scara_sac_limites_v65\puente_serial_windows.py"
   # Opciones: --puerto COM3 | --simular (sin cable USB)
   ```
2. **Terminal 2 (Ubuntu WSL — Controlador SAC al 25% de velocidad):**
   ```bash
   source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
   ros2 run scara_rl sac_hardware_bridge --ros-args -p enable_hardware:=true -p speed_factor:=0.25 -p render_mujoco:=true
   ```
3. **Terminal 3 (Ubuntu WSL — Homing y pruebas):**
   ```bash
   source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
   # 1) Homing obligatorio
   ros2 topic pub --once /scara_command std_msgs/msg/String "{data: 'G'}"
   # 2) Prueba 1 eje a la vez
   ros2 topic pub --once /scara_target_joints geometry_msgs/msg/Point "{x: 15.0, y: 0.0, z: 100.0}"
   # 3) Pick & Place o puntos aleatorios seguros
   ros2 run scara_rl pick_place_ros2 --ros-args -p seconds_per_step:=8.0
   ros2 run scara_rl random_targets_ros2 --ros-args -p max_targets:=10 -p seconds_per_target:=8.0
   # Parada de emergencia en cualquier momento:
   ros2 topic pub --once /scara_estop std_msgs/msg/Bool "{data: true}"
   ```

---

## 6. Inventario de Archivos Clave y Hashes SHA256 (Fuente de Verdad)

**Paquete activo de simulación, entrenamiento y scripts puente:** `C:\Users\hanso\.gemini\antigravity\scratch\scara_sac_limites_v65\`  
**ZIP liviano listo para transferir a otro PC de entrenamiento:** `C:\Users\hanso\Downloads\SCARA_SAC_LIMITES_V65_2026-11-19.zip` (`7.58 MB`, 60 archivos).  
**Mejor entrenamiento actual:** `C:\Users\hanso\Desktop\archivos scara entrenamiento\largo_20261119_222129_755182\mejor.zip` (junto con `configuracion.json`, `evaluaciones.jsonl`, `evaluacion_300000_100.json`, `resumen.json` y `checkpoints/`).  
**Firmware histórico de referencia:** `C:\Users\hanso\Desktop\archivos scara entrenamiento\SR-Code-V6.5\SR-Code-V6.5\SR-Code-V6.5\`.  
**Paquete completo histórico + guía 5DOF:** `C:\Users\hanso\Downloads\ENTREGA_SCARA_Y_GUIA_BRAZO_5DOF_2026-11-13.zip`.

| Archivo (en `scara_sac_limites_v65`) | Tamaño | SHA256 (primeros 16 hex) | Notas |
|---|---:|---|---|
| `scara_env.py` | `11677 B` | `cb8936260d0509ae` | Límites `SR-Code-V6.5` + recompensa profesor 11-nov |
| `scara_sac.xml` | `16844 B` | `95abdbbdb7505968` | 2.374 kg, PD + gravedad Z, `contact="disable"`, 36 STL en `meshes/` |
| `entrenar_largo.py` | `11494 B` | `964229c1d563537f` | SAC `buffer_size=1000000`, `--guardar-cada 200000` por defecto |
| `evaluar_sac.py` | `3341 B` | `6a519a47247aa052` | Valida SHA256 de `scara_env.py` y `scara_sac.xml` antes de cargar |
| `verificar_entorno.py` | `5031 B` | `9b8a4a6fced3ab43` | 9 tests físicos + oráculo + comprobador SB3 |
| `verificar_recompensa.py` | `1624 B` | `90abeb56758b3cbd` | Valida escala metros (`-0.04` a 5 cm), suavidad (`-0.05`) y bono `+1.0` |
| `probar_pick_place_mujoco.py` | `3542 B` | `7d2263b315997d13` | Ciclo Pick & Place continuo en visor 3D MuJoCo |
| `puente_serial_windows.py` | `6614 B` | `f3aeea033c11fe8e` | Puente Windows TCP `:9999` <-> Serial Arduino + `--simular` |
| `ros2_nodes/sac_hardware_bridge.py` | `21494 B` | `510280a2b7528a39` | Instalado en `/home/hanso/ros2_ws/src/scara_rl/scara_rl/` (con `invert_e=True` y `arrival_latch=True`) |
| `ros2_nodes/pick_place_ros2.py` | `2190 B` | `bbac527baf10ad39` | Instalado también en `/home/hanso/ros2_ws/src/scara_rl/scara_rl/` |
| `ros2_nodes/random_targets_ros2.py` | `6417 B` | `3879b726261c41ec` | Instalado también en `/home/hanso/ros2_ws/src/scara_rl/scara_rl/` |

---

## 7. Hoja de Ruta y Siguientes Pasos Recomendados

1. **[YA IMPLEMENTADO en `sac_hardware_bridge.py`] *Arrival Deadband / Latch* (`arrival_latch:=true`):**
   * Al llegar a `distance_mm <= 5.0` y `tcp_speed <= 25.0 mm/s` por `2` pasos (`0.08 s`), el puente envía la consigna final asentada, pausa `self.active_target = False` (`arrived = True` en `/scara_status`) y congela la posición hasta recibir una meta nueva — eliminando el meneo lateral sin re-entrenar. (Desactivable con `-p arrival_latch:=false` si se quiere observar el comportamiento crudo).
2. **[Corto plazo — Hardware] Validación física de precisión y calibración:**
   * Con `speed_factor:=0.25` y `invert_e:=true`, verificar que `S`, `E` y `Z` coincidan visualmente con MuJoCo.
   * Medir error físico real del TCP (con regla/plantilla en mesa) en 5–10 puntos y comprobar si el avance real de Z corresponde a `200` o `400 pasos/mm`.
   * Subir gradualmente `speed_factor` (`0.25 -> 0.5 -> 0.8 -> 1.0`) verificando que los NEMA 17 no pierdan pasos ni vibre la base (anclar base si se sube velocidad o carga).
3. **[Mediano plazo — Entrenamiento SAC v2 sin *Reward Hacking*]:**
   * Modificar la recompensa en una nueva versión de `scara_env.py`: eliminar el `+1.0` repetible por paso en `in_goal` (o bajarlo a `0.0`) y dar un **bono terminal único en `success`** (p. ej. `+20.0` o `+50.0`), manteniendo `buffer_size = 1,000,000`.
   * Opcionalmente, añadir una penalización por colisión con el pilar (`if not is_safe_pose(...): reward -= 25.0; terminated = True`) o activar contactos con una geometría simplificada del pilar en `scara_sac.xml`, para que la propia política aprenda a rodear el pilar sin depender solo del filtro externo.
   * Comando recomendado para re-entrenar en PC potente (CPU 1 hilo):
     ```powershell
     & ".\.venv\Scripts\python.exe" ".\entrenar_largo.py" --pasos-totales 5000000 --device cpu --hilos 1 --guardar-cada 200000 --evaluar-cada 25000 --episodios-eval 10 --tensorboard
     ```
4. **[Mediano/Largo plazo — Cierre de lazo y 5DOF]:**
   * Evaluar incorporación de encoders/sensores si se busca lazo cerrado real en hardware (hoy es lazo abierto guiado por gemelo digital MuJoCo).
   * Para extender esta metodología a un brazo antropomorfo de 5DOF, consultar `GUIA_BRAZO_5DOF.md` y `PLANTILLA_MEDICIONES_5DOF.md` dentro de `ENTREGA_SCARA_Y_GUIA_BRAZO_5DOF_2026-11-13.zip`.

---

## 8. Reglas y Trampas Conocidas (Lista de "NO HACER" para la Otra IA)

* **NO mezcles modelos con `scara_env.py` de otra fecha:** `evaluar_sac.py` exige coincidencia exacta de SHA256. El `mejor.zip` de `largo_20261119_222129_755182` corresponde exclusivamente a `scara_env.py` con hash `cb8936260d0509ae...` (`scara_sac_limites_v65`).
* **NO uses `SCARA_LINUX_CUDA_DESDE_CERO_2026-11-10.zip` sin parchear:** contiene una fórmula de recompensa antigua anterior al parche del 11 de noviembre.
* **NO inviertas cables del motor del codo ni `E_StepPerDeg` en Arduino:** el signo invertido es de `scara_sac.xml` (`joint_2`), no del robot real. Usa `invert_e:=true` en `sac_hardware_bridge`.
* **NO uses `iniciar_20m_cuda.py` en PCs sin GPU NVIDIA (como el Ryzen 5600G), ni subas `--hilos` por encima de `1`:** con red `[128, 128]` y `batch_size = 128`, `--device cpu --hilos 1` es el más rápido.
* **NO vuelvas a bajar `buffer_size` a `100,000`** en corridas mayores a 1 millón de pasos (causa olvido catastrófico comprobado). Y con `buffer_size = 1,000,000`, usa `--guardar-cada 200000` o `500000` (cada `replay.pkl` pesa ~200 MB).
* **NO entrenes dentro de carpetas sincronizadas por OneDrive** (`OneDrive\Desktop`): los bloqueos de sincronización rompen escrituras atómicas de checkpoints y llenan la cuota de la nube.
* **NO envíes modo `X1` (`Z-PRIORITY`) durante control continuo SAC por Serial:** `X1` bloquea `loop()` con `runAllToStop()` en el Arduino. Usa siempre `X2` (`INDEPENDENT`).
* **NO solicites desmontar la RAMPS 1.5** para mirar jumpers bajo los A4988 (restricción explícita para no arriesgar el montaje del prototipo).
* **NO copies carpetas `.venv` entre distintos PCs ni entre Windows y Linux:** créalas limpias en cada máquina (`py -3.12 -m venv .venv` en Windows; en la laptop ya existe `/home/hanso/scara_mujoco/.venv` en WSL2 con Python 3.10.12 compatible con ROS 2 Humble).
