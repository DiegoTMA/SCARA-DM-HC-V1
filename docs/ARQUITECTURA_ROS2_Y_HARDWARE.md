# Arquitectura Operativa — Control SAC + MuJoCo + ROS 2 Humble + Hardware Real (`SCARA DM-HC V1`)

Guía técnica autocontenida y portable para desplegar el controlador **SAC + MuJoCo 3.16** del **SCARA DM-HC V1** en **ROS 2 Humble (Ubuntu / WSL2)**, visualizar el gemelo 3D CAD en **RViz2** y comandar el hardware real (**Arduino Mega 2560 + RAMPS 1.5**, firmware **`SR-Code-V6.5`**) a través del puente TCP↔USB Serial en Windows.

---

## 1. Diagrama de Arquitectura en Vivo

![Arquitectura desplegada en vivo V1 + SAC + ROS 2 + COM5](../media/diagramas/arquitectura_v1_sac_ros2_com5.png)

### Flujo de control en cascada
1. **Lazo externo (`25 Hz`, `dt = 0,04 s`):** Política neuronal **SAC** (`mejor.zip` @ 3,60M pasos en CPU 1 hilo, o actores `.npz` de MJX A100 vía `PoliticaSacMjxNumpy`). Genera acciones normalizadas en `[-1, 1]³`, limitadas por las velocidades y aceleraciones exactas de `SR-Code-V6.5` (`[100 °/s, 100 °/s, 0,020 m/s]` y `[100 °/s², 100 °/s², 0,015 m/s²]`).
2. **Lazo interno en gemelo MuJoCo (`500 Hz`, `20` subpasos de `0,002 s`):** Controlador **PD + velocity feedforward + compensación gravitatoria Z (`23,289 N`)**:
   - `joint_1` (`axis="0 0 -1"`): `kp = 8,0`, `kv = 1,6`, `forcerange = [-1,5, 1,5] N·m`, `damping = 0,05`, `armature = 0,005`.
   - `joint_2` (`axis="0 0 1"`): `kp = 4,0`, `kv = 0,6`, `forcerange = [-0,8, 0,8] N·m`, `damping = 0,03`, `armature = 0,002`.
   - `joint_z` (`axis="0 0 1"`): `kp = 800`, `kv = 90`, `bias = +23,28894 N`, `forcerange = [-80, 80] N`, `damping = 5`, `armature = 0,1`.
3. **Puente al robot físico (`10 Hz` vía TCP `:9999` → USB Serial `115.200 baud`):** Envía consignas ASCII (`S.. E.. Z..`, `W.. C..`, modo **`X2`** no bloqueante) al firmware `SR-Code-V6.5` (`AccelStepper` en lazo abierto).

> [!CAUTION]
> **Inversión de signo crítica en Codo (`joint_2` / `E`):**  
> En `SR-Code-V6.5`, tanto `S` como `E` giran en sentido horario al aumentar su ángulo. En `scara_sac.xml`, `joint_1` es horario (`0 0 -1`), pero **`joint_2` es antihorario (`0 0 1`)**.  
> Mantenga siempre **`invert_e = True`** (valor por defecto en `sac_hardware_bridge.py`). **Nunca invierta cables del motor ni cambie `E_StepPerDeg` en `RobotConfig.h`**, ya que rompería la rutina de Homing (`G`).

---

## 2. Contrato de Tópicos y Nodos ROS 2 (`simulation/03_sac_cpu_limites_v65/`)

Los nodos ROS 2 se encuentran en [`../simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65/ros2_nodes/`](../simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65/ros2_nodes/) junto con el puente de Windows [`puente_serial_windows.py`](../simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65/puente_serial_windows.py):

### 2.1 Nodos principales
- **`sac_hardware_bridge.py`:** Nodo maestro (`25 Hz`, `ClockType.STEADY_TIME`, `torch.set_num_threads(1)`). Ejecuta política SAC + gemelo MuJoCo, aplica `invert_e=True`, escudo anticolisión del pilar (`is_safe_pose`), enclavamiento de llegada (`arrival_latch = True`: `≤ 5,0 mm` y `≤ 25,0 mm/s` durante 2 pasos) y envío serial TCP `10 Hz`.
- **`pick_place_ros2.py`:** Secuencia cíclica Pick & Place de 8 puntos vía `/scara_target_joints` y `/scara_gripper`.
- **`random_targets_ros2.py`:** Generador de metas aleatorias seguras filtradas contra el pilar (verificando destino y 30 puntos interpolados del segmento).

### 2.2 Tópicos de `sac_hardware_bridge`

| Dirección | Tópico | Tipo de Mensaje | Descripción |
|---|---|---|---|
| **Suscribe** | `/scara_target` | `geometry_msgs/Point` | Meta cartesiana `(X, Y, Z)` en metros (`base_link`; `Z` recortada a `[0,054, 0,231] m`). |
| **Suscribe** | `/clicked_point` | `geometry_msgs/PointStamped` | Clics directos desde `Publish Point` en RViz2 (usa `clicked_point_z = 0,145 m` si `Z < 0,055`). |
| **Suscribe** | `/scara_target_joints` | `geometry_msgs/Point` | Meta articular `(S_deg, E_deg, Z_mm)` en convención física `SR-Code-V6.5`; valida pilar y aplica `invert_e`. |
| **Suscribe** | `/scara_gripper` | `geometry_msgs/Point` | `x = W_deg (0..180)`, `y = C_pct (0..100)` → envía `W.. C..` al Arduino. |
| **Suscribe** | `/scara_command` | `std_msgs/String` | Comando directo al Arduino (`"G"`, `"P"`, `"F0.25"`, `"F1.00"`, `"A"`, `"D"`). `"G"` sincroniza también MuJoCo a `S=0°, E=0°, Z=100 mm`. |
| **Suscribe** | `/scara_estop` | `std_msgs/Bool` | `true` detiene la política y envía `'D'` de inmediato; `false` reactiva con `'A'`. |
| **Publica** | `/joint_states` | `sensor_msgs/JointState` (`25 Hz`) | `["joint_1", "joint_2", "joint_z"]` para `robot_state_publisher` y RViz2. |
| **Publica** | `/scara_tcp_pose` | `geometry_msgs/Point` (`25 Hz`) | Posición real del TCP en `base_link` (metros). |
| **Publica** | `/target_marker` / `/tcp_trail` | `visualization_msgs/Marker` (`25 Hz`) | Esfera verde/roja (seguro/bloqueado) y estela cian 3D de 180 puntos. |
| **Publica** | `/scara_status` | `std_msgs/String` (`10 Hz`) | Telemetría JSON (`arrived`, `estop`, `hw_connected`, `pillar_safe`, `distance_mm`, `cmd_deg_mm`). |

---

## 3. Diagnósticos Críticos Resueltos en WSL2 + ROS 2 Humble

Si despliega en **Ubuntu sobre WSL2**, aplique estas cuatro correcciones verificadas empíricamente (evitan congelamientos de `5 s` y caídas a `12,5 FPS`):

1. **Pelea de reloj Hyper-V vs `systemd-timesyncd` (congelamientos de `4,8 s` cada `5 s` y `TF_OLD_DATA`):**
   ```bash
   sudo systemctl disable --now systemd-timesyncd
   sudo systemctl mask systemd-timesyncd
   ```
   Además, todos los timers Python deben crearse con reloj monótono `Clock(clock_type=ClockType.STEADY_TIME)`.
2. **Descarte de mensajes en `robot_state_publisher` (`12,5 Hz` en lugar de `25 Hz`):**
   Configurar `publish_frequency: 60.0` e `ignore_timestamp: True` en el archivo `.launch.py`.
3. **Errores `RTPS_TRANSPORT_SHM Error` en FastDDS bajo WSL2:**
   Crear un perfil XML UDPv4 puro (`fastdds_udp_only.xml` con `<useBuiltinTransports>false</useBuiltinTransports>`) y exportar:
   ```bash
   export ROS_LOCALHOST_ONLY=1
   export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_udp_only.xml"
   ```
4. **Optimización de mallas STL para RViz2:**
   Las 36 mallas originales de MuJoCo suman `503.513` triángulos (`24 MB`). Para `rviz2`, decime únicamente una copia separada dentro del paquete `scara_description/meshes/` (~`73k` triángulos, `3,6 MB`) — **nunca reemplace** las mallas originales de MuJoCo.

| Métrica WSL2 + RViz2 | Antes de los ajustes | Después (Verificado) |
|---|---|---|
| Saltos de `CLOCK_REALTIME` | `±15.565 ms` cada 5 s | **`0` saltos** |
| Frecuencia real `/joint_states` y `/tf` | Pausas `4,8 s` / `12,5 Hz` | **`25,0 Hz` estables (`avg_dt = 40,0 ms`)** |
| Carga de `rviz2` | `67,7 %` CPU · `453 MB` RAM | **`33,3 %` CPU · `291 MB` RAM** |

---

## 4. Procedimiento de Operación en Hardware Real (`COM5`)

*(Requisitos previos: cerrar Arduino IDE / Monitor Serial / Web-V6.5, encender fuente `12 V` y despejar `40 cm` de radio.)*

1. **Terminal 1 (Windows PowerShell — Puente Serial):**
   ```powershell
   cd simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65
   python puente_serial_windows.py --puerto COM5
   # Para probar sin cable USB conectado: agregar --simular
   ```
2. **Terminal 2 (Ubuntu WSL2 — Controlador SAC conectado al hardware):**
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/ros2_ws/install/setup.bash
   ros2 run scara_rl sac_hardware_bridge --ros-args -p enable_hardware:=true -p speed_factor:=0.25
   ```
3. **Terminal 3 (Ubuntu WSL2 — Homing obligatorio y operación):**
   ```bash
   # 1. HOMING OBLIGATORIO (esperar estacionamiento físico en S=0, E=0, Z=100 mm)
   ros2 topic pub --once /scara_command std_msgs/msg/String "{data: 'G'}"

   # 2. Opcional: subir velocidad en vivo tras verificar primer movimiento
   ros2 topic pub --once /scara_command std_msgs/msg/String "{data: 'F0.50'}"
   # ros2 topic pub --once /scara_command std_msgs/msg/String "{data: 'F1.00'}"

   # 3. Enviar secuencia Pick & Place o metas aleatorias seguras
   ros2 run scara_rl pick_place_ros2

   # PARADA DE EMERGENCIA INMEDIATA (envía 'D' y apaga motores):
   ros2 topic pub --once /scara_estop std_msgs/msg/Bool "{data: true}"
   ```

---

## 5. Reglas Críticas («NO HACER»)

1. **NO mezcle `mejor.zip` (4M CPU) con un `scara_env.py` o `scara_sac.xml` modificado:** `evaluar_sac.py` exige coincidencia exacta de SHA-256 (`cb8936260d0509ae...` y `95abdbbdb7505968...`).
2. **NO invierta cables del codo ni cambie `E_StepPerDeg` en `RobotConfig.h`:** use siempre `invert_e=True` en el puente.
3. **NO envíe modo `X1` (`Z-PRIORITY`) durante control continuo SAC por Serial:** bloquea el `loop()` del Arduino; utilice siempre `X2` (`INDEPENDENT`).
4. **NO lance demos automáticas con `enable_hardware:=true` antes de ejecutar y completar Homing (`G`).**
5. **NO baje `buffer_size` por debajo de `1.000.000`** en entrenamientos CPU largos (`> 1M` pasos) ni copie carpetas `.venv` entre Windows y WSL2.
6. **NO sobrescriba `meshes/` de MuJoCo con mallas decimadas de RViz2.**
