# Evolución e Iteraciones del Proyecto — SCARA DM-HC V1

[← Volver al README](../README.md) · [Límites y Lecciones Aprendidas](LIMITES_Y_VALIDACION_EPISTEMICA_V1.md) · [Guía ROS 2 y Hardware](ARQUITECTURA_ROS2_Y_HARDWARE.md)

Este documento cuenta en orden cronológico cómo nació y evolucionó el **SCARA DM-HC V1** entre agosto de 2025 y diciembre de 2026: desde sus primeras piezas impresas en 3D hasta el entrenamiento de Inteligencia Artificial en GPU y su despliegue en vivo sobre el robot real.

---

## La Historia en 5 Etapas Simples

1. **Construcción física y cambio a Arduino (ago–dic 2025):** Diseñamos el brazo imprimible en 3D con reductores planetarios propios y cambiamos la electrónica original (Raspberry Pi + HATs) por **Arduino Mega + RAMPS 1.5**, logrando un robot económico y estable.
2. **Firmware modular y control desde el navegador (dic 2025 – ago 2026):** Creamos `SR-Code-V6.5` y una página web 3D (`Three.js`) para mover el robot por USB sin instalar software pesado.
3. **Gemelo físico real en MuJoCo (oct–nov 2026):** Pesamos cada pieza real (`2.374 g` móviles), exportamos el CAD 3D al simulador físico **MuJoCo** y redujimos el error de seguimiento en **`-86 %`** con control clásico (*Feedforward*).
4. **Primera IA funcionando en el robot físico con ROS 2 (nov–dic 2026):** Entrenamos un modelo de Aprendizaje por Refuerzo (`4,03 millones` de pasos en CPU), resolvimos problemas de memoria y reloj en Linux/WSL2, y logramos controlar el **brazo físico real en vivo** vía `COM5`.
5. **Entrenamiento masivo en GPU adaptable a pesos desconocidos (dic 2026):** Pasamos la simulación completa a GPU (**MuJoCo MJX**, `200 millones` de pasos en ~80 minutos), eliminando colisiones y trampas de recompensa hasta lograr **`99,8–100 %` de éxito simulado** incluso cargando objetos de hasta `1,2 kg` sin sensores extra.

---

## 1. Resumen Cuantitativo de Evolución del Control

| Iteración (Fecha) | Qué cambió | Pasos | Éxito / Col. | Error Medio | Entorno |
|---|---|---:|---|---:|---|
| **Firmware `SR-Code-V6.5`** *(dic 25–ago 26)* | Lazo abierto `AccelStepper` + Web 3D | — | Operativo | Sin medir | Hardware físico |
| **RL-0 Legacy** *(oct 26)* | Primer intento cinemático (sin física) | `100k` | Base inicial | `11–51 mm` | Simulación |
| **SIM-1 MuJoCo + FF** *(1 nov 26)* | Física CAD + compensación velocidad | Tray. 20 s | `4/4` metas | **`2,32 mm`** RMS | Simulación MuJoCo |
| **RL-2b CPU `5,33M`** *(17 nov 26)* | Memoria chica (`buf=100k`) → olvido | `5,33M` | `0 %` *(fallo)* | `113,0 mm` | Simulación MuJoCo |
| **RL-2c CPU `4,03M`** *(19 nov–18 dic 26)* | `buf=1M` + límites V6.5 + puente `COM5` | `4,03M` | **`70 %`** *(vivo HW)* | **`3,83 mm`** | Sim + Hardware real |
| **RL-3a Entorno v2 `512`** *(24 dic 26)* | Colisiones + castigo por paso → choque | `250k+` | `0 %` / `7` col. | `160,3 mm` | Simulación MuJoCo |
| **RL-3b Entorno v2.1** *(24 dic 26)* | Recompensa siempre positiva + bono fin | `1,50M` | **`76,7 %`** / `0` col. | `16,81 mm` | Simulación MuJoCo |
| **RL-4a MJX GPU `20M`** *(24 dic 26)* | Simulación 100 % en GPU (`41k pasos/s`) | `20M` | `94,5 %` / `1` col. | `7,46 mm` | Simulación MJX |
| **RL-4b MJX `200M` Ultra** *(24 dic 26)* | Tolerancia estricta `3 mm` nominal | `200M` | **`100,0 %`** / `0` col. | **`1,24 mm`** | Simulación MJX |
| **RL-4c MJX `200M` DR** *(24 dic 26)* | `4.096` robots distintos (`0–1,2 kg`) | `200M` | **`97,85 %`** / `0` col. | `3,28 mm` | Simulación MJX |
| **RL-4d MJX `200M` RMA** *(25 dic 26)* | Memoria de 4 instantes (`RMA Stack-4`) | `200M` | **`99,80 %`** / `0` col. | **`1,81 mm`** | Simulación MJX |

---

## 2. Evolución Mecánica y de Hardware (Ago 2025 – Nov 2026)

### 2.1 Diseño Imprimible V1.0 → V1.2 y Pruebas de Taller (Ago–Dic 2025)
- **Qué problema había:** El primer bosquejo 3D no tenía canales internos para cables, dependía de un rodamiento `6817` (`Ø110 mm`) difícil de conseguir, las primeras **correas GT2 impresas en 3D (PETG/TPU)** patinaban al no tener alma de fibra de vidrio (`oct–nov 2025`), el soporte del endstop del antebrazo rozaba con el anillo metálico (`28 oct 2025`) y las primeras ruedas superiores del carro Z no apoyaban bien (`9 nov 2025`).
- **Qué hicimos:** Rediseñamos todas las piezas para impresora de `240 × 240 × 360 mm` (`V1.0 → V1.1 → V1.2`) con insertos de latón, tapas cerradas, dos etapas idénticas `35,637:1` con **correas comerciales GT2 con fibra de vidrio (`400 mm` y `340 mm`)**, rodamiento `6817` impreso en PLA, refuerzo interior de rigidez (estandarizando PLA sobre PETG en chasis), canal de cables alejado del husillo Z y soporte completo de ruedas V-Slot.
- **Qué mejoró:** Robot completamente fabricable en casa con transmisión sin salto de dientes, cableado limpio y repuestos intercambiables entre hombro y codo.

### 2.2 Pivote Electrónico: de Raspberry Pi a Arduino Mega + RAMPS 1.5
- **Qué problema había:** La arquitectura inicial (Raspberry Pi 4 + 2 placas Adafruit por bus I2C) era cara (`$117.848 CLP` solo esa parte) y lenta para generar pulsos precisos de motores paso a paso.
- **Qué hicimos:** Migramos a **Arduino Mega 2560 + RAMPS 1.5 + 3 drivers A4988 + fuente `12 V / 300 W`**.
- **Qué mejoró:** Movimientos determinísticos con aceleración suave (`AccelStepper`) y reducción inmediata de costo.

### 2.3 Pesaje Físico y Calibración de Masas (Oct–Nov 2026)
- **Qué problema había:** Los pesos teóricos de catálogo diferían de la realidad (por ejemplo, los servos reales pesan `38 g` y no `55 g`).
- **Qué hicimos:** Desarmamos y pesamos en balanza los subconjuntos del brazo (`180 g` pinza, `328 g` brazo 2, `884 g` brazo 1 + codo, `982 g` carro Z + hombro = **`2.374 g` móviles**) y ajustamos el modelo CAD para empatar exactamente esas masas (inercias derivadas en Inventor).
- **Qué mejoró:** Simulaciones físicas mucho más fieles al robot real.

---

## 3. Evolución del Firmware y la Interfaz Web (`SR-Code-V6.5`)

- **Evolución del firmware (`SCARA_V0.1 → V1.0..V1.9 → V2.2 → SR-Code-V6.1 → SR-Code-V6.5`):** Pasamos de prototipos monolíticos en pasos crudos (nov 2025) a velocidades en unidades reales (`°/s` y `mm/s`) y una arquitectura modular limpia en 4 archivos (`IDE-V6.5.ino`, `RobotConfig.h`, `ScaraController.h` y `ScaraController.cpp`).
- **6 mejoras prácticas clave:**
  1. **Lectura Serial sin bloqueos** (`115.200 baud`).
  2. **Tres modos de movimiento:** `X0` (llegada sincronizada), `X1` (sube Z antes de mover para no arrastrar piezas) y **`X2`** (paralelo no bloqueante, imprescindible para ROS 2).
  3. **Homing inteligente (`G`):** Doble toque lento y reintento automático si el codo estorba al hombro.
  4. **Memoria EEPROM:** Recuerda posición y velocidades al reiniciar (`K`).
  5. **Ahorro térmico (*Soft Stop*):** Apaga los motores automáticamente tras `60 s` quietos.
  6. **Interfaz Web 3D (`Three.js`):** Control directo desde Chrome/Edge sin instalar programas, con detector de colisión contra la columna y grabador de secuencias `.json`.

---

## 4. Evolución del Control Inteligente (MuJoCo, Deep RL y ROS 2)

### 4.1 De Cinemática Simple a Física Real con Feedforward (Oct – 1 Nov 2026)
- **Problema:** La primera prueba de IA (`RL-0`, oct 2026) no tenía masas ni física real y tenía discrepancias de medidas (auditadas en [`archivo/V1_revision_y_plan_scara_2026-10-23.md`](archivo/V1_revision_y_plan_scara_2026-10-23.md)).
- **Qué hicimos:** Convertimos `Scara_DM-HC_V1.step` directo a **MuJoCo 3.16** y probamos añadir compensación de velocidad (*Feedforward*) al controlador PD clásico.
- **Resultado en simulación:** El error máximo en trayectoria de `20 s` bajó de **`55,66` a `7,97 mm` (`-85,7 %`)** y el error promedio RMS de **`16,67` a `2,32 mm` (`-86,1 %`)**.

### 4.2 Primera IA en MuJoCo (`4,03M` CPU) y Despliegue en Vivo con ROS 2 (Nov – 18 Dic 2026)
- **Problema:** La primera corrida larga (`5,33M`) sufrió olvido por memoria chica (`100k`), luego apareció *reward hacking* cerca de la meta, y al conectar ROS 2 bajo Windows/WSL2 el visor 3D se congelaba cada 5 segundos.
- **Qué hicimos:** Subimos la memoria a `1M` pasos (`mejor.zip` @ `3,60M`), creamos el puente Windows `COM5` con parada `'D'` automática, agregamos `invert_e=True`, bloqueo de llegada (`arrival_latch`), simplificamos las mallas 3D de RViz `6,9×` y arreglamos el conflicto de reloj de WSL2.
- **Resultado:** **`70 %`** de éxito (`3,83 mm` error medio en sim), RViz2 fluido a **`25 Hz` exactos (`0` saltos)** y **pruebas exitosas moviendo el brazo físico real en vivo** (3, 17 y 18 dic 2026, `20/20` puntos `< 4,89 mm`).

<p align="center">
  <img src="../media/diagramas/benchmark_v1_sac_4M_ros2.png" alt="Benchmark SAC 4.03M y optimización RViz2" width="58%" />
  <img src="../media/diagramas/a100_20M_curva_mjx_gpu.png" alt="Curva inicial de convergencia MJX GPU 20M" width="40%" />
</p>

### 4.3 Cero Colisiones y Salto Masivo a GPU A100 (`200M` pasos, 24–25 Dic 2026)

> *Todas las métricas de esta subsección corresponden a resultados en simulación (verificados en MuJoCo MJX y MuJoCo CPU 3D; validación metrológica en hardware real pendiente).*

- **Entorno con colisiones reales (24 dic):** Tras aprender que castigar por tiempo inducía choques rápidos (`0 %`), cambiamos a recompensas siempre positivas con premio terminal alto → **`76,7 %` éxito, `0` colisiones y `0` trampas**.
- **MuJoCo MJX en GPU A100 (`>40.000 pasos/s`, >300× más rápido que CPU):**
  - **Nominal Ultra (`200M`):** **`100,0 %`** de éxito a `≤ 3 mm` (**`1,24 mm`** error medio, `0` colisiones).
  - **DR Adaptativo (`200M`):** entrenado en `4.096` robots virtuales distintos a la vez (cargas `0–1,2 kg`, fricción y medidas variables) → **`97,85 %`** de éxito (`3,28 mm` media, `0` colisiones).
  - **RMA Stack-4 (`200M`):** añade memoria corta de los últimos `4` instantes para deducir peso y fricción en vivo sin sensores extra → **`99,80 %`** de éxito (`511/512` episodios a `≤ 3 mm`, **`1,81 mm`** error medio, `0` colisiones).
- **Exportación ligera:** Los 3 modelos pesan solo `1,6–1,7 MB` (`.npz`) y corren en cualquier PC usando **solo NumPy** (sin PyTorch ni JAX).

<p align="center">
  <img src="../media/gifs/a100_05_11_fantasmas_0M_a_200M.gif" alt="Evolución visual de 11 checkpoints desde 0M hasta 200M pasos en GPU A100" width="68%" />
</p>
*Evolución del aprendizaje de la política `RMA Stack-4` desde el paso `0` (brazo aleatorio) hasta `200 millones` de pasos en GPU A100 dentro del simulador MuJoCo.*

---

## 5. Apéndice Técnico: Fórmulas, Hiperparámetros y Detalles de Ingeniería

<details>
<summary><strong>5.1 Fórmulas de control Feedforward y función de recompensa (cero reward hacking)</strong></summary>

- **Prealimentación de velocidad (SIM-1):** $u = q_{\text{des}} + (k_v / k_p)\,\dot{q}_{\text{des}}$ a `500 Hz`.
- **Recompensa estrictamente positiva (Entorno v2.1 y MJX A100):**
  $$r_t = 0{,}7\,e^{-5 d_t} + 0{,}3\,e^{-40 d_t} - 0{,}1\,\|\Delta a_t\|^2 + R_{\text{term}}$$
  donde $d_t$ es la distancia al objetivo y el bono terminal $R_{\text{term}} \in \{+100, +150\}$ supera estrictamente el máximo valor acumulable $1/(1-\gamma)$, eliminando matemáticamente el incentivo de oscilar cerca de la meta. Además se eliminó el contador `held/required_hold` de la observación.

</details>

<details>
<summary><strong>5.2 Rangos de Domain Randomization (4.096 plantas) y configuración RMA Stack-4</strong></summary>

- **Perturbaciones simultáneas en VRAM (`DR Adaptativo` y `RMA Stack-4`):**
  - Masas de eslabones: `±20 %` · Carga útil en muñeca: **`0,0 – 1,2 kg`**
  - Longitudes `L1 / L2`: `±8 %` · Offset TCP: `±5 mm`
  - Amortiguación articular: `±40 %` · Ganancias PD: `±15 %`
  - Límites de velocidad: `±25 %` · Aceleración: `±35 %` · Ruido en observaciones: `σ = 0,004`
- **Arquitectura `RMA Stack-4`:** Pila temporal `K = 4` pasos (`88` dimensiones de entrada), repulsión suave cerca de topes (`|q1| > 85°`, `|q2| > 165°`), factor de descuento `γ = 0,99`, bono terminal `+150`, `10` checkpoints guardados cada `20M` pasos (`4.916 s` totales en A100-80GB).
- **Verificación MJX vs. MuJoCo CPU:** `500` poses aleatorias con error FK `< 10⁻¹² m` y gravedad `< 10⁻¹² N`.

</details>

<details>
<summary><strong>5.3 Métricas de optimización ROS 2 Humble / RViz2 bajo WSL2</strong></summary>

- **Decimación de mallas exclusivas de RViz2:** `503.513 → 73.186` triángulos (`6,9×` menos carga): CPU de `rviz2` bajó de `67,7 %` a `33,3 %` y RAM de `453 MB` a `291 MB`.
- **Resolución de saltos de reloj (`±15,56 s`):** Enmascarado de `systemd-timesyncd`, migración de timers a `ClockType.STEADY_TIME`, `robot_state_publisher` a `60 Hz` (`ignore_timestamp: True`) y FastDDS en `UDPv4` puro → `/joint_states`, `/tf` y `/demo_scene` fijos en `25,0 Hz`. *(Ver guía paso a paso en [`ARQUITECTURA_ROS2_Y_HARDWARE.md`](ARQUITECTURA_ROS2_Y_HARDWARE.md).)*

</details>
