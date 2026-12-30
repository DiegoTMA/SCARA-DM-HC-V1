# SCARA DM-HC V1 — Manipulador Robótico Open-Source (CAD, Firmware, Web 3D, MuJoCo, Deep RL SAC/MJX & ROS 2)

[![Hardware](https://img.shields.io/badge/Hardware-Arduino%20Mega%202560%20%2B%20RAMPS%201.5-00979D)]()
[![Firmware](https://img.shields.io/badge/Firmware-SR--Code--V6.5-blue)]()
[![Simulation](https://img.shields.io/badge/Simulaci%C3%B3n-MuJoCo%203.16%20%2B%20MJX%20(JAX)-orange)]()
[![RL](https://img.shields.io/badge/Deep%20RL-SAC%20%7C%20DR%20%7C%20RMA%20Stack--4%20(200M)-brightgreen)]()
[![ROS2](https://img.shields.io/badge/ROS%202-Humble%20%2B%20RViz2-22314E)]()
[![License](https://img.shields.io/badge/License-MIT%20%2F%20CC%20BY--SA%204.0-lightgrey)](LICENSE)

> **Aviso explícito de alcance y propiedad intelectual:** Este repositorio documenta y publica **exclusivamente el proyecto SCARA DM-HC V1** (arquitectura **PRRR** con eje Z en la base, electrónica abierta Arduino Mega + RAMPS 1.5, reductores planetarios impresos en 3D + correas GT2, firmware `SR-Code-V6.5`, interfaz Web Three.js y toda la evolución de control inteligente en MuJoCo, Deep RL SAC/MJX GPU y ROS 2 Humble). La generación posterior **SCARA DM-HC V2 / Mk2** queda **estrictamente excluida** de este repositorio al permanecer bajo los derechos institucionales de la Universidad de INACAP.

---

<p align="center">
  <img src="media/fotos_v1/01_v1_ensamble_completo.jpg" alt="SCARA DM-HC V1 ensamblado completo" width="38%" />
  <img src="media/fotos_v1/02_v1_ros2_rviz_envivo_dic18.jpg" alt="SCARA DM-HC V1 operando en vivo junto a ROS 2 Humble y RViz2" width="58%" />
</p>

<p align="center">
  <img src="media/gifs/v1_sac_ros2_hardware_envivo.gif" alt="Demo en vivo en hardware físico SCARA DM-HC V1 + SAC + ROS 2" width="48%" />
  <img src="media/gifs/a100_05_11_fantasmas_0M_a_200M.gif" alt="Evolución de 11 checkpoints (0M a 200M pasos) SAC RMA Stack-4 en GPU A100" width="48%" />
</p>

<p align="center">
  <img src="media/gifs/a100_02_trayectoria_circular_rma.gif" alt="Seguimiento de trayectoria circular en MuJoCo 3D con política A100 RMA Stack-4" width="48%" />
  <img src="media/gifs/a100_03_comparativa_pd_vs_pdsac.gif" alt="Comparativa en vivo Solo PD vs PD + SAC (A100)" width="48%" />
</p>

---

## 1. Resumen del Proyecto

**SCARA DM-HC V1** es un brazo robótico SCARA de escritorio de **4 grados de libertad (PRRR: Z prismático en la base + Hombro `S` + Codo `E` + Muñeca `W`) más pinza paralela (`C`)**, fabricado principalmente en **impresión 3D (PLA-CF y PLA)** sobre columna de perfiles de aluminio `20×40 mm` y husillo trapezoidal `T8`.

A lo largo de **16 meses de iteraciones** (agosto 2025 – diciembre 2026), el prototipo evolucionó desde un controlador modular en Arduino con gemelo web Three.js (`SR-Code-V6.5`) hasta un sistema completo de **control por Aprendizaje por Refuerzo Profundo (Soft Actor-Critic — SAC)** entrenado en **MuJoCo 3.16** y **MuJoCo MJX + JAX (200 millones de pasos en GPU NVIDIA A100-80GB)**, logrando **100,0 % de éxito a ≤ 3 mm (`1,24 mm` error medio)** en planta nominal, **99,80 % de éxito bajo Domain Randomization extremo con Rapid Motor Adaptation (`RMA Stack-4`)**, y **despliegue en vivo sobre el robot físico real** mediante **ROS 2 Humble + RViz2 + puente TCP↔Serial `COM5`**.

---

## 2. Especificaciones Técnicas Verificadas (`SCARA DM-HC V1`)

> Siguiendo estricto rigor epistémico, cada cifra distingue explícitamente si fue **`[VALIDADO FÍSICAMENTE]`**, **`[SIMULADO]`**, **`[SOLO CAD / CALCULADO]`** o si permanece **`[PENDIENTE]`**.

| Parámetro | Valor | Estado Epistémico |
|---|---|---|
| **Topología cinemática** | **PRRR + pinza** (eje `Z` en la base levanta carro + brazos + efector) | `[VALIDADO FÍSICAMENTE]` |
| **Longitudes entre ejes (`L1 / L2`)** | `L1 = 180,0 mm` (hombro→codo), `L2_arm = 180,0 mm` (codo→muñeca), offset TCP nominal `~12,5–15,0 mm` (`L2_ef = 195 mm`, alcance máx. `360–375 mm`) | `[VALIDADO FÍSICAMENTE]` / `[SOLO CAD]` |
| **Carrera eje vertical `Z`** | **`177 mm`** físicos reportados (`0..180 mm` en firmware `RobotConfig.h`) | `[VALIDADO FÍSICAMENTE]` |
| **Rangos articulares declarados (firmware)** | Hombro `S`: `[-90°, +90°]` · Codo `E`: `[-180°, +180°]` (`±170°` seguro RL) · Muñeca `W`: `[0°, 180°]` · Pinza `C`: `0–100 %` (`20°–120°` servo) | `[VALIDADO FÍSICAMENTE]` *(límites de software, no tope metrológico)* |
| **Masa móvil total sobre eje Z** | **`2.374 g` (`2,374 kg`)** medidos en balanza (Pinza `180 g` + Brazo 2 `328 g` + Brazo 1 + planetario codo `884 g` + Carro Z + planetario hombro `982 g`; excluye base fija, motor Z y husillo) | `[VALIDADO FÍSICAMENTE]` |
| **Carga útil observada (sin anclar)** | `~500 g` cerca del límite de vuelco de base sin anclar (`0,80 kg` objetivo nominal; `0–1,20 kg` probado en DR/RMA simulado) | `[VALIDADO FÍSICAMENTE]` *(observación estática; vuelco no modelado)* |
| **Reducción Hombro (`S`) y Codo (`E`)** | **`35,637 : 1`** efectiva en firmware = correa GT2 **`7,0 : 1`** × planetario 3D **`56/11 = 5,0909 : 1`** (`Ring 45T`, `4× Planet 17T`, `Sun 11T`) | `[SOLO CAD / CALCULADO]` *(relación efectiva no medida metrológicamente)* |
| **Transmisión eje `Z`** | Husillo `T8` acople directo `1:1` (avance declarado `1 mm/vuelta`; ver discrepancia `200` vs `400 pasos/mm` en [Límites](docs/LIMITES_Y_VALIDACION_EPISTEMICA_V1.md)) | `[PENDIENTE VERIFICACIÓN]` |
| **Actuadores** | `3×` NEMA 17 StepperOnline (etiqueta observada `17HS15-1504S-X1`: `0,45 N·m`, `1,5 A/fase`, `1,8°/paso`, `287 g` medidos) + `2×` servos RC (`38 g` medidos c/u) | `[VALIDADO FÍSICAMENTE]` |
| **Electrónica y Bus** | Arduino Mega 2560 + shield **RAMPS 1.5** + `3×` drivers **A4988** (`R100`, lazo abierto) + `3×` endstops mecánicos + fuente `12 V / 300 W` + USB `115.200 baud` | `[VALIDADO FÍSICAMENTE]` |
| **Velocidades / Aceleraciones por defecto (`SR-Code-V6.5`)** | `S/E`: `4.000 pasos/s` (`101,0 °/s`) y `4.000 pasos/s²` (`101,0 °/s²`) · `Z`: `4.000 pasos/s` (`20,0 mm/s`) y `3.000 pasos/s²` (`15,0 mm/s²`) | `[VALIDADO FÍSICAMENTE]` *(configuración firmware; sin curva par-velocidad medida)* |
| **Tornillería modelada en CAD STEP** | **`171` tornillos `DIN 7985 (H)`** en **`20` medidas** (`M2×5` a `M5×8`) + insertos termofijables de latón (`kit 330 u.`) + golillas `0,1 mm` | `[SOLO CAD / CALCULADO]` |
| **Mejor desempeño RL (`MJX GPU A100`)** | **Nominal Ultra (200M):** `100,0 %` éxito `@ 3 mm`, **`1,24 mm`** media (`p95 = 2,45 mm`), `0` colisiones.<br>**RMA Stack-4 (200M, DR hasta `1,2 kg`):** **`99,80 %`** éxito `@ 3 mm`, **`1,81 mm`** media, `0` colisiones. | `[SIMULADO]` *(MuJoCo MJX + CPU 3D verificado; precisión física en banco pendiente)* |
| **Operación en vivo (`V1 + SAC 4M + ROS 2`)** | Validada en vivo sobre robot físico vía `COM5` (3, 17 y 18 dic 2026) con `arrival_latch`, `invert_e=True`, escudo anticolisión pilar y `STEADY_TIME` (`25 Hz` estables, `0` congelamientos) | `[VALIDADO FÍSICAMENTE]` *(lazo abierto hardware guiado por gemelo MuJoCo)* |

---

## 3. Evolución Completa por Iteraciones (Oct 2025 – Dic 2026)

| Iteración | Fecha | Carpeta en el Repo | Avance Principal | Resultado Cuantitativo Verificado |
|---|---|---|---|---|
| **HW-0 / HW-1** | Ago–Dic 2025 | [`cad/`](cad/), [`bom/`](bom/) | Diseño en Inventor V1.2 (240×240×360 mm), pivote de RPi4+HAT a **Arduino Mega + RAMPS 1.5**, rodamiento `6817` impreso 3D, fabricación PLA-CF/PLA y pruebas pick-and-place. | Robot físico funcional, masa móvil pesada **`2.374 g`**, alcance `360–375 mm`, carrera `Z = 177 mm`. |
| **FW-6.5** | Dic 2025 – Ago 2026 | [`firmware/SR-Code-V6.5/`](firmware/SR-Code-V6.5/) | Firmware modular C++ (`AccelStepper`), EEPROM (`0xBEEF2024`), 3 modos (`SYNC`, `Z-PRIORITY`, `INDEPENDENT`), Soft Stop 60 s, Endurance test + **Web 3D Three.js** (Web Serial API + detector de colisiones). | Operación interactiva desde navegador sin software propietario; base del puente ROS 2 (`X2`). |
| **RL-0 (Legacy)** | Oct 2026 | [`simulation/01_kinematic_rl_legacy/`](simulation/01_kinematic_rl_legacy/) | Primer prototipo cinemático SAC (`6` obs, `100k` pasos, sin física) + paquetes ROS 2 iniciales (`scara_description`, `scara_rl`). | Base histórica que motivó la migración a física real MuJoCo y auditoría de desajustes URDF/FK. |
| **SIM-1 (MuJoCo CAD)** | 1 nov 2026 | [`simulation/02_mujoco_cad_dynamics/`](simulation/02_mujoco_cad_dynamics/) | Conversión STEP→STL (`OCP`), identificación analítica de ejes, 1.009 poses FK/IK (`8,83×10⁻¹⁶ m`), auditoría SI de masas/inercias Inventor y comparación **PD vs Feedforward de velocidad**. | Error TCP máximo cayó **`55,66 → 7,97 mm`** (`-85,7 %`) y RMS **`16,67 → 2,32 mm`** (**`-86,1 %`**). |
| **RL-2 & ROS 2 (CPU 4M)** | 10 nov – 18 dic 2026 | [`simulation/03_sac_cpu_limites_v65/`](simulation/03_sac_cpu_limites_v65/) | Masas reales `2,374 kg` + límites `SR-Code-V6.5` + `buffer=1M` (resolviendo olvido catastrófico de `5,33M`). Entrenamiento **`4.034.447` pasos** (`mejor.zip` @ 3,60M), puente Windows `COM5`, mitigación de *reward hacking* (`arrival_latch`), `invert_e=True`, fix reloj WSL2 y decimación RViz `6,9×`. | **`70 %`** éxito (`3,83 mm` media, `4,16 mm` mediana en 100 metas inéditas, `0/1.610` violaciones), **`20/20`** *waypoints* `< 4,89 mm` y **operación en vivo en robot físico**. |
| **RL-3 (SAC V2 Colab)** | 24 dic 2026 | [`simulation/04_sac_v2_collisions_dr/`](simulation/04_sac_v2_collisions_dr/) | Eliminación de raíz del *reward hacking* (recompensa exponencial dual positiva + bono terminal `+100`) y activación de **colisiones reales contra pilar central y suelo** (`scara_sac_v2.xml`). | `run_v2_1_exp_256`: **`76,7 %`** éxito (`30` eps), **`0`** colisiones, **`0`** *reward hacking* (`reached_5mm_no_success = 0`). *(Incluye hallazgo negativo documentado de `run_v2_512` = `0 %`).* |
| **RL-4 (MJX GPU A100 200M)** | 24–25 dic 2026 | [`simulation/05_sac_mjx_gpu_a100/`](simulation/05_sac_mjx_gpu_a100/) | Port 100 % GPU en **MuJoCo MJX + JAX** (`~46.900 pasos/s` en A100-80GB): campañas `20M`, `200M Nominal Ultra`, `200M DR Adaptativo` (4.096 plantas físicas) y **`200M RMA Stack-4`** (historial `K=4`, 88 dims, carga `0–1,2 kg`, `L1/L2 ±8 %`, fricción `±40 %`), inferencia **100 % NumPy** y **Demo Interactiva 3D**. | **Ultra:** **`100,0 %`** `@ 3 mm`, **`1,24 mm`** media (`0` col.).<br>**DR:** **`97,85 %`** DR (`3,28 mm`).<br>**RMA Stack-4:** **`99,80 %`** DR `@ 3 mm`, **`1,81 mm`** media (`0` col.). |

---

## 4. Arquitectura Desplegada y Gráficas de Validación

![Arquitectura desplegada en vivo: SAC + MuJoCo + ROS 2 Humble + Hardware Real V1](media/diagramas/arquitectura_v1_sac_ros2_com5.png)

<p align="center">
  <img src="media/diagramas/v1_workspace_manipulabilidad.png" alt="Espacio de trabajo y manipulabilidad SCARA V1" width="47%" />
  <img src="media/diagramas/v1_validacion_mujoco_y_masas.png" alt="Feedforward MuJoCo y pesaje físico real 2374 g" width="51%" />
</p>

<p align="center">
  <img src="media/diagramas/benchmark_v1_sac_4M_ros2.png" alt="Benchmark SAC 4.03M pasos y optimización ROS 2 RViz2" width="60%" />
  <img src="media/diagramas/a100_20M_curva_mjx_gpu.png" alt="Curva de convergencia inicial MJX GPU A100 20M" width="38%" />
</p>

---

## 5. Documentación Completa y Manuales

| Documento | Contenido |
|---|---|
| **[`docs/MANUAL_COMPLETO_SCARA_V1.md`](docs/MANUAL_COMPLETO_SCARA_V1.md)** | **Manual integral paso a paso**: arquitectura PRRR, cinemática D-H, ensamblaje mecánico completo, cableado RAMPS 1.5 / A4988 / endstops / servos, referencia completa de comandos `SR-Code-V6.5`, uso de la interfaz Web Three.js, ejecución de MuJoCo / SAC / MJX / Demo 3D, despliegue ROS 2 + COM5, seguridad y solución de fallas. |
| **[`docs/BOM_Y_TORNILLERIA_V1.md`](docs/BOM_Y_TORNILLERIA_V1.md)** | **BOM completo y auditoría de tornillería**: lista consolidada del V1 físico construido, comparativa con BOM original (`$228.179 CLP`), inventario exacto de los **`171` tornillos `DIN 7985 (H)` (`20` medidas)** y `64` componentes extraídos del STEP, insertos de latón, rodamientos (`6809`, `6302`, `6002`, `6817` 3D) y verificación de relación planetaria `35,637:1`. |
| **[`docs/ITERACIONES_Y_MEJORAS_V1.md`](docs/ITERACIONES_Y_MEJORAS_V1.md)** | **Registro cronológico detallado de todas las iteraciones y mejoras**: hardware, electrónica, firmware, simulación física, entrenamiento SAC CPU/Colab/MJX GPU A100 y arquitectura ROS 2. |
| **[`docs/LIMITES_Y_VALIDACION_EPISTEMICA_V1.md`](docs/LIMITES_Y_VALIDACION_EPISTEMICA_V1.md)** | **Auditoría honesta de límites, discrepancias y hallazgos negativos**: matriz epistémica, límites mecánicos/eléctricos/dinámicos, discrepancia `Z = 200 vs 400 pasos/mm`, vuelco sin anclar, *reward hacking*, olvido catastrófico y brechas abiertas antes de lazo cerrado físico. |
| **[`docs/ARQUITECTURA_ROS2_Y_HARDWARE.md`](docs/ARQUITECTURA_ROS2_Y_HARDWARE.md)** | **Guía técnica de operación ROS 2 Humble + RViz2 + Windows COM5**: contratos de tópicos, `invert_e=True`, `arrival_latch`, diagnóstico de reloj WSL2 (`systemd-timesyncd` + `STEADY_TIME`), decimación STL y reglas críticas *"NO HACER"*. |

---

## 6. Estructura del Repositorio

```text
SCARA-DM-HC-V1/
├── README.md                                  # Portada técnica e índice maestro (este archivo)
├── LICENSE                                    # MIT (software) + CC BY-SA 4.0 (hardware/docs V1)
├── .gitignore                                 # Filtros limpios de entornos, cachés y temporales
│
├── docs/                                      # Manual maestro, BOM/tornillería, iteraciones, límites y archivo primario
│   ├── MANUAL_COMPLETO_SCARA_V1.md
│   ├── BOM_Y_TORNILLERIA_V1.md
│   ├── ITERACIONES_Y_MEJORAS_V1.md
│   ├── LIMITES_Y_VALIDACION_EPISTEMICA_V1.md
│   ├── ARQUITECTURA_ROS2_Y_HARDWARE.md
│   └── archivo/                               # Reportes técnicos originales fechados (2025–2026)
│
├── bom/                                       # Listas de materiales estructuradas (CSV + Excel histórico V1)
│   ├── BOM_SCARA_V1_Construido.csv
│   ├── BOM_SCARA_V1_Tornilleria_STEP.csv      # 235 instancias exactas (171 tornillos DIN 7985 + 64 piezas)
│   ├── BOM_SCARA_V1_Original_Planificado.csv
│   └── Lista_de_materiales_Scara_Original_V1.xlsx
│
├── cad/                                       # Modelo CAD maestro V1 (STEP, DWG, F3D e Inventor 2027)
│   ├── README.md
│   ├── step/Scara_DM-HC_V1.step               # Ensamblaje neutro STEP completo (68,21 MB)
│   ├── drawings/                              # Planos 2D .dwg, .dwfx y generador GT2 .f3d
│   └── inventor_v1/                           # Ensamblajes y piezas nativas Inventor 2027 saneadas
│
├── firmware/
│   └── SR-Code-V6.5/
│       ├── arduino/IDE-V6.5/                  # Firmware modular Arduino Mega 2560 + RAMPS 1.5
│       └── web_threejs/                       # Interfaz Web 3D Three.js + Web Serial API
│
├── simulation/
│   ├── 01_kinematic_rl_legacy/                # Iteración 0: SAC cinemático 100k + ROS 2 inicial (oct 2026)
│   ├── 02_mujoco_cad_dynamics/                # Iteración 1: MuJoCo 3.16 desde STEP + PD vs Feedforward
│   ├── 03_sac_cpu_limites_v65/                # Iteración 2-3: SAC 4,03M CPU (mejor.zip), puente COM5 y nodos ROS 2
│   ├── 04_sac_v2_collisions_dr/               # Iteración 4: SAC V2 cero reward-hacking + colisiones + Colab
│   └── 05_sac_mjx_gpu_a100/                   # Iteración 5: MJX GPU A100 200M (Ultra/DR/RMA), NumPy y Demo 3D
│
├── analysis/                                  # Cinemática D-H, auditoría inercial SI, extracción STEP y JSONs físicos
│   ├── calc_01_v1_completo.py
│   ├── auditar_propiedades_inventor_ajustadas.py
│   ├── desarrollo_CAD/
│   └── datos_fisicos/
│
└── media/                                     # 100 % evidencia visual exclusiva de SCARA V1
    ├── fotos_v1/                              # 8 fotografías del armado, electrónica, pruebas y desarmado V1
    ├── hardware_detalle/                      # A4988, NEMA 17 17HS15-1504S-X1, endstop, RAMPS 1.5
    ├── gifs/                                  # 8 GIFs (hardware en vivo + feedforward + 5 animaciones A100)
    └── diagramas/                             # 8 diagramas y gráficas técnicas V1
```

---

## 7. Inicio Rápido (Quickstart)

### 7.1 Demo Interactiva 3D con Políticas A100 (`PD` vs `PD + SAC RMA Stack-4`)
No requiere PyTorch ni JAX (usa inferencia pura en **NumPy**):
```powershell
cd simulation/05_sac_mjx_gpu_a100/demos
uv run --with mujoco --with gymnasium --with numpy python demo_interactiva_punto_seleccionable.py
```
*(En Windows también puede hacer doble clic en `lanzar_demo_scara_v1.bat`. Permite hacer clic en cualquier coordenada `(X, Y)`, variar `Z`, inyectar carga útil de `0,0` a `1,2 kg` en vivo, alternar entre los 3 modelos A100 y el controlador Solo PD, y trazar círculos continuos.)*

### 7.2 Firmware Arduino + Interfaz Web 3D (`SR-Code-V6.5`)
1. Abrir `firmware/SR-Code-V6.5/arduino/IDE-V6.5/IDE-V6.5.ino` en **Arduino IDE**, instalar la librería **`AccelStepper`**, seleccionar **Arduino Mega 2560** y compilar/cargar.
2. Abrir `firmware/SR-Code-V6.5/web_threejs/Scara Web V6.5.html` en Chrome/Edge (con soporte Web Serial API), hacer clic en **`CONNECT USB`** (`115.200 baud`) y ejecutar **`HOME` (`G`)** antes de mover el robot.

### 7.3 Evaluación de SAC CPU (`4,03M`) y Despliegue en Vivo vía `COM5` + ROS 2 Humble
```powershell
# Evaluar checkpoint oficial mejor.zip (3,60M pasos) en MuJoCo 3.16
cd simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65
python evaluar_sac.py ../modelo_entrenado_4M_base/mejor.zip --episodios 10

# Iniciar puente TCP <-> USB Serial hacia el robot físico real (envía E-Stop 'D' al cerrar)
python puente_serial_windows.py --puerto COM5 --baud 115200
```
Consulte la guía paso a paso completa (incluyendo configuración WSL2 + ROS 2 Humble + Homing obligatorio `G`) en [`docs/ARQUITECTURA_ROS2_Y_HARDWARE.md`](docs/ARQUITECTURA_ROS2_Y_HARDWARE.md).

### 7.4 Verificación Cinemática, Workspace y Auditoría Inercial SI
```powershell
uv run --with numpy --with matplotlib python analysis/calc_01_v1_completo.py
```

---

## 8. Galería de Evolución Física del Prototipo V1

| Armado inicial (oct 2025) | Carro eje Z, ruedas V-slot y husillo (nov 2025) | Electrónica RAMPS 1.5 / pruebas (dic 2025) | Desarmado e inspección interna (ago 2026) |
|:---:|:---:|:---:|:---:|
| ![Armado inicial](media/fotos_v1/03_2025-10-08_armado_inicial.jpg) | ![Carro Z](media/fotos_v1/04_2025-11-11_carro_eje_z_husillo_cableado.jpg) | ![Electrónica posterior](media/fotos_v1/06_2025-12-02_electronica_posterior.jpg) | ![Desarmado inspección](media/fotos_v1/08_2026-08-12_desarmado_inspeccion_interna.jpg) |

---

## 9. Autores y Créditos

- **Diego Tomás Maldonado Araneda** ([@DiegoTMA](https://github.com/DiegoTMA)) — Diseño mecánico CAD (Autodesk Inventor), manufactura 3D, arquitectura electromecánica, ensamblaje físico, calibración másica/inercial y optimización de entrenamiento MJX GPU.
- **Hans Owen Cárdenas Rojas** — Firmware modular `SR-Code-V6.5`, interfaz Web Three.js, simulación MuJoCo 3.16, entrenamiento SAC CPU (`4,03M`), puente serial Windows `COM5` e integración ROS 2 Humble / RViz2.
- *Referencias externas acreditadas:* Mecanismo base de pinza paralela adaptado de Ö. Yildiz (GrabCAD); librería `AccelStepper` (Mike McCauley); motores físicos MuJoCo / MuJoCo MJX (Google DeepMind) y Stable-Baselines3.
