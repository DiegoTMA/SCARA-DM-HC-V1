# Manual de Ensamblaje, Electrónica y Operación — SCARA DM-HC V1

[← Volver al README](../README.md) · [Lista de Materiales y Tornillería](BOM_Y_TORNILLERIA_V1.md) · [Análisis Mecánico y Torque](ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md) · [Guía ROS 2 y Hardware](ARQUITECTURA_ROS2_Y_HARDWARE.md)

**Versión del manual:** 1.1  
**Qué cubre:** Impresión 3D, armado paso a paso, conexiones eléctricas, instalación del firmware `SR-Code-V6.5`, control desde el navegador web, simulación MuJoCo / IA y operación real vía ROS 2.

---

## Tabla de Contenidos

1. [Cómo Funciona el Robot (Arquitectura Visual)](#1-cómo-funciona-el-robot-arquitectura-visual)
2. [Impresión 3D y Preparación de Piezas](#2-impresión-3d-y-preparación-de-piezas)
3. [Ensamblaje Mecánico Paso a Paso](#3-ensamblaje-mecánico-paso-a-paso)
4. [Instalación Eléctrica, Pineado RAMPS 1.5 y Seguridad](#4-instalación-eléctrica-pineado-ramps-15-y-seguridad)
5. [Instalación y Uso del Firmware `SR-Code-V6.5`](#5-instalación-y-uso-del-firmware-sr-code-v65)
6. [Control desde el Navegador Web 3D (`Scara Web V6.5.html`)](#6-control-desde-el-navegador-web-3d-scara-web-v65html)
7. [Simulación MuJoCo, Políticas de IA y Demo Interactiva 3D](#7-simulación-mujoco-políticas-de-ia-y-demo-interactiva-3d)
8. [Despliegue en Vivo con ROS 2 Humble y Puente `COM5`](#8-despliegue-en-vivo-con-ros-2-humble-y-puente-com5)
9. [Mantenimiento Preventivo y Solución de Fallas](#9-mantenimiento-preventivo-y-solución-de-fallas)
10. [Apéndice Matemático: Cinemática Directa e Inversa (D-H / FK / IK)](#10-apéndice-matemático-cinemática-directa-e-inversa-d-h--fk--ik)

---

## 1. Cómo Funciona el Robot (Arquitectura Visual)

### 1.1 Cadena de Movimiento (`PRRR`) y Vista Explotada General

A diferencia de los robots SCARA industriales donde el eje vertical cuelga en la punta del brazo, en el **SCARA DM-HC V1** todo el brazo sube y baja por la columna trasera (**eje Z en la base**) y luego gira horizontalmente en 3 articulaciones (**Hombro, Codo y Muñeca**), terminando en una pinza paralela:

```text
Base fija + Columna de aluminio 20×40 (Motor Z + Tornillo T8)
   └──► Eje Z (sube y baja: 0 a 177 mm físicos) ──► Carro móvil Z (Shoulder + 10 ruedas + Reductor Hombro)
           └──► Hombro S (gira -90° a +90°) ──► Brazo 1 (180 mm + Motor Codo + Reductor Codo)
                   └──► Codo E (gira -180° a +180°) ──► Brazo 2 (180 mm + Soporte Muñeca)
                           └──► Muñeca W (gira 0° a 180°) ──► Pinza paralela C (abre/cierra 0–100 %)
```

![Vista explotada general del SCARA DM-HC V1](../media/vistas_explotadas/01_v1_explosion_general_completa.png)

### 1.2 Alcance, Límites de Movimiento y Zona del Pilar

- **Alcance horizontal:** `360 mm` entre ejes (`180 + 180 mm`) y hasta **`375 mm`** en la punta de la pinza.
- **Altura vertical (`Z`):** **`177 mm`** físicos útiles (`0` abajo hasta `177 mm` arriba; el firmware admite hasta `180 mm`).
- **Rangos de giro:** Hombro `S` (`-90°` a `+90°`), Codo `E` (`-180°` a `+180°`; en IA se limita a `±170°` por seguridad), Muñeca `W` (`0°` a `180°`) y Pinza `C` (`0 %` abierta a `100 %` cerrada).
- **Zona prohibida (columna central):** La columna ocupa un rectángulo de `130 × 120 mm` detrás del eje del hombro. Tanto la interfaz Web 3D como los controladores modernos bloquean cualquier movimiento hacia esa zona. *(Ver coordenadas exactas y ecuaciones de cinemática en la [Sección 10](#10-apéndice-matemático-cinemática-directa-e-inversa-d-h--fk--ik).)*

---

## 2. Impresión 3D y Preparación de Piezas

### 2.1 Requisitos de Impresora y Materiales

Todas las piezas estructurales caben en una impresora 3D doméstica de al menos **`240 × 240 × 360 mm`** (archivos CAD en [`../cad/`](../cad/) y lista completa de compras en [`BOM_Y_TORNILLERIA_V1.md`](BOM_Y_TORNILLERIA_V1.md)):

| Grupo de Piezas | Piezas en el Modelo 3D | Material Usado en V1 | Consejo Práctico de Impresión |
|---|---|---|---|
| **Hombro y brazos móviles** | `Shoulder`, `Brazo` (1), `Brazo1_CPY` (2) y sus tapas | **PLA-CF** (PLA con fibra de carbono) | Usar `4–5` perímetros y `≥ 30 %` relleno para evitar flexión. |
| **Base, tapas de columna y pinza** | `Base-new`, `Bottom Lid`, `Top lid`, `Extremo Efector`, `grbk` (pinza) | **PLA estándar** | La base aloja la fuente `12 V`, el enchufe AC y el Arduino/RAMPS. |
| **Reductores planetarios (`×2`)** | `Ring 45t`, `Sun Gear`, `4× Planet 17t`, `Carrier`, `Part16` | **PLA / PLA-CF** | Altura de capa fina (`0,12–0,16 mm`) para dientes limpios sin trabas. |
| **Rodamiento `6817` (`×2`)** | `bearing_6817` (`85 × 110 × 13 mm`) | **PLA** *(impreso 3D en V1)* | Opcional: sustituir por rodamiento metálico `6817-2RS` para mayor rigidez. |
| **Acople motor–tornillo Z** | `Flexible_coupling_for_3d_print` | **PLA / PETG** | Recomendable reemplazar por acople metálico flexible `5 mm → 8 mm`. |

### 2.2 Preparación Previa al Armado
1. **Insertos roscados de latón:** Coloca las tuercas de latón termofijables (kit de 330 u.) presionando recto con un cautín a `~200–220 °C`. Deja enfriar antes de atornillar.
2. **Limpieza de engranajes:** Lija o recorta cualquier rebaba de la primera capa (*pata de elefante*) en los dientes del planetario. Gíralos a mano hasta que rueden sin saltos y aplica una capa ligera de **grasa de silicona o PTFE** (recupera casi un `8 %` de eficiencia mecánica).

---

## 3. Ensamblaje Mecánico Paso a Paso

> Para elegir cada tornillo durante el armado, ten a mano [`BOM_Y_TORNILLERIA_V1.md`](BOM_Y_TORNILLERIA_V1.md) (incluye equivalencias prácticas `M3/M4` para ferretería común).

### 3.1 Fase 1 — Base, Columna Vertical y Eje Z

![Detalle explotado de columna eje Z (izquierda) y efector final con pinza (derecha)](../media/vistas_explotadas/03_v1_explosion_eje_z_y_efector_pinza.png)
*Izquierda: referencia visual para la Fase 1 (Columna y Carro Z). Derecha: referencia visual para la Fase 4 (Brazo 2, Muñeca y Pinza).*

1. **Base (`Bottom Lid` + `Base-new`):** Instala el enchufe AC con fusible, atornilla la fuente `12 V / 300 W` en la parte trasera y deja montados el Arduino Mega 2560 + RAMPS 1.5.
2. **Columna de aluminio:** Fija verticalmente los **2 perfiles `20×40 mm`** (`500 mm`) verificando que queden a `90°` exactos respecto a la base.
3. **Motor Z y tornillo `T8`:** Atornilla el motor NEMA 17 del eje Z abajo, únelo `1:1` al tornillo `T8` con el acople flexible, coloca la barra guía de acero `Ø12 mm` y cierra la parte superior con `Top lid`.
4. **Final de carrera Z:** Fija el interruptor de tope inferior para que se active al bajar el carro (`Z = 0 mm`).

### 3.2 Fase 2 — Carro Z (`Shoulder`) y Transmisión del Hombro

![Detalle explotado de transmisión 35,637:1 (poleas GT2 y reductor planetario 3D)](../media/vistas_explotadas/02_v1_explosion_reductor_planetario_y_poleas.png)

1. **Tuerca de bronce y ruedas V-Slot:** Atornilla la tuerca `T8-Pitch2` en el carro `Shoulder`, instala las **10 ruedas V-Slot** y desliza el carro sobre los dos perfiles `20×40` enroscando el husillo `T8`. Ajusta la presión de las ruedas para que no haya holgura lateral pero el carro suba suave.
2. **Reductor planetario del hombro:** Arma la pila siguiendo la vista explotada superior: rodamiento `6302`, polea conducida `Part16` (`112T`), solar `11T`, los `4` satélites `17T` engrasados, corona fija `Ring 45t`, rodamiento `6817` (3D), rodamiento metálico `6809` y salida `Carrier`. Usa arandelas finas (`0,1 mm`) si notas juego vertical.
3. **Motor y correa del hombro:** Fija el NEMA 17 del hombro con su piñón `GT2 16T`, coloca la **correa cerrada GT2 `400 mm`** y ténsala con las 2 poleas lisas (*idlers*). *(Ver distancias exactas y torque en [`ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md`](ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md).)*
4. **Final de carrera del hombro (`S`):** Instálalo en el tope derecho visto desde arriba (`S = +90°`).

### 3.3 Fase 3 — Brazo 1, Transmisión del Codo y Brazo 2

1. **Brazo 1 (`180 mm`):** Atornilla `Brazo` sobre el `Carrier` del hombro.
2. **Motor y correa del codo:** Instala el NEMA 17 del codo dentro del Brazo 1 con su piñón `GT2 16T`, monta la **correa cerrada GT2 `340 mm`** (corre por arriba bajo la tapa) y ensambla el segundo reductor planetario en posición invertida (usa rodamiento `6002` y satélites de `11 mm` de ancho).
3. **Final de carrera del codo (`E`):** Móntalo en la posición de plegado bajo el Brazo 1 (`E = -180°`).
4. **Brazo 2 (`180 mm`) y tapas:** Acopla `Brazo1_CPY` a la salida inferior del codo. Pasa los cables de los servos y finales de carrera por los canales internos antes de cerrar `Cover Arm1` y `CoverArm2`.

### 3.4 Fase 4 — Muñeca (`W`) y Pinza Paralela (`C`)

*(Usa el panel derecho de la figura en la [Sección 3.1](#31-fase-1--base-columna-vertical-y-eje-z) como guía.)*
1. **Muñeca (`Extremo Efector`):** Monta el primer servo RC (`38 g`) para girar la pinza de `0°` a `180°`.
2. **Pinza paralela (`grbk`):** Arma el mecanismo de engranajes con el segundo servo RC (`38 g`). Verifica a mano que abra y cierre libremente entre `20°` (`C0`, abierta) y `120°` (`C100`, cerrada) sin forzar el motor.

### 3.5 Verificación de Pesos al Terminar (`[VALIDADO FÍSICAMENTE]`)

Si quieres comprobar que tu armado coincide con el prototipo físico original, pesa los subconjuntos en una balanza de cocina:
- **Pinza + soporte + 2 servos:** `180 g`
- **Brazo 2 solo:** `328 g` *(acumulado con pinza = `508 g`)*
- **Brazo 1 + planetario del codo + motor codo:** `884 g` *(acumulado = `1.392 g`)*
- **Carro Z + 10 ruedas + planetario hombro + motor hombro:** `982 g` *(total móvil sobre eje Z = **`2.374 g`**)*

---

## 4. Instalación Eléctrica, Pineado RAMPS 1.5 y Seguridad

### 4.1 Tabla de Conexiones (`RobotConfig.h`)

| Qué conectas | Lugar en RAMPS 1.5 | Pines Arduino Mega | Notas importantes |
|---|---|---|---|
| **Motor Hombro (`S`)** | Driver slot `X` (A4988) | `STEP D54`, `DIR D55`, `EN D38` | `EN = LOW` enciende el motor |
| **Motor Codo (`E`)** | Driver slot `Y` (A4988) | `STEP D60`, `DIR D61`, `EN D56` | Misma reducción `35,637:1` |
| **Motor Eje Z (`Z`)** | Driver slot `Z` (A4988) | `STEP D46`, `DIR D48`, `EN D62` | Acople directo `1:1` al tornillo `T8` |
| **Endstops (`S`, `E`, `Z`)** | Conectores X / Y / Z | `S = D3`, `E = D14`, `Z = D18` | Activos al presionar (`LOW`, con resistencia interna) |
| **Servos Muñeca y Pinza** | Pines `SERVOS` | Muñeca `W = D4`, Pinza `C = D5` | Alimentar línea de `5 V` con regulador externo `≥ 3 A` |
| **Alimentación principal** | Bornes `12 V` RAMPS | Fuente `12 V DC / 300 W` | Revisar polaridad `+ / -` antes de enchufar |

### 4.2 Ajuste Seguro de Drivers A4988 y Microstepping

Los pequeños módulos **A4988** tienen un tornillito giratorio para limitar la corriente que llega a cada motor y evitar que se quemen. El voltaje medido en ese tornillo con un multímetro se llama **`Vref`**.

> [!WARNING]
> **4 reglas de seguridad eléctrica obligatorias:**
> 1. **Nunca desconectes un motor con la fuente de 12 V encendida:** el golpe de corriente quema el A4988 al instante.
> 2. **Ajusta `Vref` antes de operar:** con resistencias `R100` (`0,10 Ω`), ajusta **`Vref` entre `0,80 V` y `0,96 V`** (entrega `1,0–1,2 A`, seguro para motores de `1,5 A` sin recalentar el driver; fórmula $I_{\max} = V_{\text{ref}} / 0{,}8$). Instala siempre disipadores metálicos.
> 3. **Jumpers bajo cada driver:** coloca el jumper en **`MS1`** (`1/2` paso = `MICROSTEP = 2`). Mide con regla el avance real de Z la primera vez (`Z100 → Z120`).
> 4. **Energía aparte para los 2 servos:** usa un regulador `5 V / ≥ 3 A` (BEC) para el riel de servos de la RAMPS; si los conectas directo al regulador del Arduino, la placa se reiniciará cuando la pinza haga fuerza.

---

## 5. Instalación y Uso del Firmware `SR-Code-V6.5`

El código está en [`../firmware/SR-Code-V6.5/arduino/IDE-V6.5/`](../firmware/SR-Code-V6.5/arduino/IDE-V6.5/) (`IDE-V6.5.ino`, `RobotConfig.h`, `ScaraController.h` y `ScaraController.cpp`).

### 5.1 Compilar y Cargar en el Arduino Mega
1. Instala **Arduino IDE** y agrega la librería **`AccelStepper`** desde el Administrador de Bibliotecas.
2. Abre `IDE-V6.5.ino` (mantén los 4 archivos en la misma carpeta).
3. Selecciona placa **`Arduino Mega or Mega 2560`**, elige el puerto USB (`COM`) y presiona **Subir**.
4. Abre el Monitor Serial a **`115200 baudios`** con terminación **`Newline (\n)`**.

> **Tu primera prueba segura en 3 comandos:**
> 1. Escribe **`G`** y pulsa Enter → el robot busca sus 3 interruptores de tope (*Homing*) y estaciona al centro (`S=0°, E=0°, Z=100 mm`).
> 2. Escribe **`F0.30 S30 E-30 Z120`** → se mueve despacio al 30 % de velocidad.
> 3. Escribe **`D`** en cualquier momento → parada de emergencia inmediata (apaga los motores).

### 5.2 Referencia Rápida de Comandos Serial

Puedes enviar varios comandos en una sola línea separados por espacio (ej.: `X2 F0.50 S30 E-45 Z120 W90 C0`).

| Grupo | Comando | Qué hace |
|---|---|---|
| **Seguridad y Homing** | `G` | **Homing obligatorio (`Z → S → E`):** busca los topes y centra el brazo. Interrumpible con `D`. |
| | `A` / `D` | `A` enciende los motores · `D` **Parada de Emergencia** (apaga motores y detiene todo). |
| | `P` / `K` | `P` muestra posición, velocidad y aceleración actuales · `K` guarda los datos en memoria EEPROM. |
| **Movimiento** | `S<°>` / `E<°>` / `Z<mm>` | Mueve Hombro (`-90..+90°`), Codo (`-180..+180°`) y Altura Z (`0..180 mm`; usar `0..177`). |
| | `W<°>` / `C<%>` | Gira Muñeca (`0..180°`) y abre/cierra Pinza (`0` abierta a `100` cerrada; cubos típicos `C65`). |
| **Modos de Trayectoria** | `X0` (`SYNC`) | Ajusta velocidades para que los 3 ejes lleguen exactamente al mismo tiempo. |
| | `X1` (`Z-PRIORITY`) | *(Por defecto)* Sube Z antes de mover XY y baja al final para no arrastrar piezas. Bloqueante. |
| | `X2` (`INDEPENDENT`) | Mueve los 3 ejes a la vez sin bloquear el puerto Serial. **Obligatorio para ROS 2 / IA.** |
| **Velocidad y Rutinas** | `F<0.01..1.00>` | Escala la velocidad global (`F0.25` = 25 %, `F1.00` = 100 %). |
| | `VS`/`VE`/`VZ` · `QS`/`QE`/`QZ` | Cambia velocidad máxima (`°/s` o `mm/s`) y aceleración (`°/s²` o `mm/s²`) por eje. |
| | `M` / `U` | `M` ejecuta demo automática de 2 cubos · `U` ejecuta prueba continua de 6 cubos (detener con `D`). |

> **Ahorro térmico automático (*Soft Stop*):** Si pasan **60 segundos** sin moverse, el firmware apaga los motores solo para evitar recalentamiento y los vuelve a encender al recibir el siguiente comando (salvo que hayas presionado `D`).

---

## 6. Control desde el Navegador Web 3D (`Scara Web V6.5.html`)

### 6.1 Conexión por USB o Modo Simulación (`DEBUG`)
1. Abre `Scara Web V6.5.html` dentro de [`firmware/SR-Code-V6.5/web_threejs/`](../firmware/SR-Code-V6.5/web_threejs/) en **Google Chrome o Microsoft Edge** (soporta conexión USB directa desde el navegador).
2. Haz clic en **`CONNECT USB`** (`115.200 baud`). Si no tienes el robot conectado, pulsa **`DEBUG`** para probar toda la interfaz en modo virtual.

### 6.2 Planificador 2D, Visor 3D y Secuencias
- **Panel izquierdo:** Arrastra la punta del brazo en el plano 2D (*Planificador*) para previsualizar el movimiento con alerta automática si choca con la columna o sale de alcance. Debajo tienes el **Visor 3D en vivo** sincronizado cada `150 ms`.
- **Panel derecho:** Botones rápidos **`HOME` (`G`)**, **`ON` (`A`)**, **`STOP` (`D`)**, sliders de velocidad (`F`), pinza (`C`) y muñeca (`W`), más un **grabador de secuencias** con pausas y exportación/importación en `.json`.

---

## 7. Simulación MuJoCo, Políticas de IA y Demo Interactiva 3D

### 7.1 Demo Interactiva 3D en 1 Minuto (Solo NumPy)

No requiere PyTorch, JAX ni tarjeta gráfica (necesitas Python o [`uv`](https://docs.astral.sh/uv/)):
```powershell
cd simulation/05_sac_mjx_gpu_a100/demos
uv run --with mujoco --with gymnasium --with numpy python demo_interactiva_punto_seleccionable.py
```
Haz clic en cualquier punto del plano, sube/baja `Z`, agrega peso virtual de **`0` a `1,2 kg`** en vivo y compara al instante:
1. **`A100 RMA Stack-4` `[SIMULADO]`:** `99,8 %` de éxito (`1,81 mm` error medio) adaptándose a cargas y fricciones desconocidas.
2. **`A100 Nominal Ultra` `[SIMULADO]`:** `100,0 %` de éxito (`1,24 mm` error medio) en planta nominal.
3. **`A100 DR Adaptativo` `[SIMULADO]`:** `97,85 %` de éxito (`3,28 mm` error medio) bajo perturbaciones.
4. **`Solo PD` `[SIMULADO]`:** controlador clásico por cinemática inversa sin IA.

### 7.2 Banco Clásico PD vs. Feedforward (`simulation/02_mujoco_cad_dynamics/`)
```powershell
cd simulation/02_mujoco_cad_dynamics
uv run --with mujoco --with numpy python comparar_controladores.py --sin-visor
```
Reproduce la trayectoria suave de `20 s` donde la compensación de velocidad baja el error RMS en **`-86,1 %`** (`[SIMULADO]`).

### 7.3 Evaluación SAC CPU (`4,03M`) y Notebooks GPU (Google Colab)
- **Evaluar modelo CPU `mejor.zip`:**
  ```powershell
  cd simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65
  python evaluar_sac.py ../modelo_entrenado_4M_base/mejor.zip --episodios 10
  ```
- **Reentrenar en Google Colab:** Usa `simulation/04_sac_v2_collisions_dr/SCARA_V1_SAC_V2_Colab.ipynb` (entorno con colisiones v2) o `simulation/05_sac_mjx_gpu_a100/SCARA_V1_MJX_GPU_Colab.ipynb` (entrenamiento masivo GPU MJX).

---

## 8. Despliegue en Vivo con ROS 2 Humble y Puente `COM5`

### 8.1 Checklist de Encendido Seguro en Hardware Real

*(Para arquitectura de tópicos, fix de reloj WSL2 y reglas críticas consulta [`ARQUITECTURA_ROS2_Y_HARDWARE.md`](ARQUITECTURA_ROS2_Y_HARDWARE.md).)*

1. Cierra Arduino IDE, Monitor Serial y la página Web 3D para dejar libre el puerto `COM5`.
2. Despeja al menos **`40 cm`** alrededor del robot y asegúrate de que la base esté firme sobre la mesa.
3. Enciende la fuente de `12 V` y conecta el cable USB al PC Windows.
4. Arranca el puente serial en Windows:
   ```powershell
   python simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65/puente_serial_windows.py --puerto COM5
   ```
5. En Ubuntu WSL2 (`ROS 2 Humble`), lanza RViz2 y el nodo `sac_hardware_bridge` (`enable_hardware:=true`, comienza siempre con `speed_factor:=0.25`).
6. Ejecuta **`G` (Homing obligatorio)** por `/scara_command` y verifica visualmente que el brazo estacione en `S=0°, E=0°, Z=100 mm`.
7. Envía metas solo tras confirmar el homing. Ante cualquier imprevisto, publica `true` en `/scara_estop` o presiona `Ctrl+C` (envía `'D'` automáticamente).

---

## 9. Mantenimiento Preventivo y Solución de Fallas

### 9.1 Checklist Periódico
- **Antes de cada sesión:** Revisa tensión de correas GT2, firmeza de las 10 ruedas V-Slot, tornillos de la base y que los 3 finales de carrera hagan clic limpio.
- **Cada ~10 horas de uso:** Inspecciona desgaste en los engranajes 3D y re-lubrica ligeramente con grasa PTFE/silicona; verifica que los disipadores A4988 no quemen al tacto.

### 9.2 Guía Rápida de Solución de Fallas

| Problema que ves | Causa más probable | Cómo solucionarlo |
|---|---|---|
| Arduino responde `Error: Falta Homing (G).` | Primer encendido o memoria vacía | Envía `G` antes de cualquier comando `S/E/Z`. |
| El codo real gira al revés que el modelo 3D en pantalla | Convención de giro distinta entre simulador y firmware | Deja **`invert_e:=true`** en `sac_hardware_bridge.py`. **No inviertas cables** (rompería el homing). |
| El robot se mueve a tirones desde ROS 2 / Serial | Firmware en modo `X1` (bloqueante) | Envía **`X2`** al iniciar el control continuo. |
| Los motores pierden fuerza tras 1 minuto quietos | Protección térmica automática (*Soft Stop* 60 s) | Es normal; envía cualquier movimiento (o `A` si usaste `D`). |
| RViz2 se congela ~5 segundos cada pocos instantes en WSL2 | Conflicto de reloj entre Windows y Linux | Desactiva `systemd-timesyncd` y usa timers `STEADY_TIME` (ver [`ARQUITECTURA_ROS2_Y_HARDWARE.md`](ARQUITECTURA_ROS2_Y_HARDWARE.md)). |
| Pequeño vaivén al llegar a la meta con `mejor.zip` (4M CPU) | La política 4M antigua buscaba sumar puntos cerca del borde | Deja **`arrival_latch:=true`** en el puente ROS 2, o migra a los modelos A100 (cero oscilación). |
| El eje Z sube el doble o la mitad de lo pedido | Microstepping físico distinto a `Z_StepPerMM = 200` | Mide con regla `Z100 → Z120` antes de tocar `RobotConfig.h`. |

---

## 10. Apéndice Matemático: Cinemática Directa e Inversa (D-H / FK / IK)

> *Sección de referencia matemática para validación académica o desarrollo de controladores propios.*

<details>
<summary><strong>10.1 Tabla de parámetros cinemáticos (PRRR)</strong></summary>

| Eje | Tipo | Parámetro geométrico | Valor nominal | Rango software (`RobotConfig.h`) |
|---|---|---|---:|---|
| **Z (`joint_z`)** | Prismático (en base) | Carrera vertical $d_z$ | `0 .. 177 mm` físicos | `0` a `180 mm` |
| **S (`joint_1`)** | Revoluto (hombro) | Longitud brazo 1 ($L_1$) | **`180,0 mm`** | `-90°` a `+90°` |
| **E (`joint_2`)** | Revoluto (codo) | Longitud brazo 2 ($L_2$) | **`180,0 mm`** (`195,0 mm` c/offset) | `-180°` a `+180°` |
| **W (muñeca)** | Revoluto (servo RC) | Offset punta TCP ($L_3$) | `~12,5–15,0 mm` | `0°` a `180°` |
| **C (pinza)** | Paralela cremallera | Mapeo servo RC | `20°` (abierta) .. `120°` (cerrada) | `0 %` a `100 %` |

</details>

<details>
<summary><strong>10.2 Ecuaciones de Cinemática Directa (FK) e Inversa (IK) en el plano XY</strong></summary>

Con $L_1 = 0{,}180\text{ m}$ y $L_{2,\text{ef}} = L_2 + L_3 = 0{,}195\text{ m}$ (verificado en `1.000` poses por `analysis/calc_01_v1_completo.py` con error numérico $< 10^{-15}\text{ m}$):

$$x = L_1 \cos(\theta_1) + L_{2,\text{ef}} \cos(\theta_1 + \theta_2)$$
$$y = L_1 \sin(\theta_1) + L_{2,\text{ef}} \sin(\theta_1 + \theta_2)$$
$$z = d_z, \qquad \phi = \theta_1 + \theta_2 + \theta_4$$

Cinemática inversa (ramas *elbow-up / elbow-down*):

$$D = \frac{x^2 + y^2 - L_1^2 - L_{2,\text{ef}}^2}{2 L_1 L_{2,\text{ef}}}, \qquad \theta_2 = \operatorname{atan2}\!\left(\pm\sqrt{1 - D^2},\; D\right)$$
$$\theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}\!\left(L_{2,\text{ef}} \sin\theta_2,\; L_1 + L_{2,\text{ef}} \cos\theta_2\right)$$

</details>

<details>
<summary><strong>10.3 Coordenadas formales de exclusión del pilar central</strong></summary>

Definidas en `Web-V6.5/js/main.js` y en el escudo `is_safe_pose` de ROS 2:
- **Caja del pilar:** `X ∈ [-65, +65] mm` (`130 mm` ancho), `Y ∈ [-175, -55] mm` (`120 mm` profundidad).
- **Envolvente de seguridad del brazo:** ancho `95 mm`, radio de despeje de muñeca `35 mm`.

</details>
