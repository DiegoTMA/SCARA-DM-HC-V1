# SCARA DM-HC V1 — Brazo Robótico Open-Source

![Hardware](https://img.shields.io/badge/Hardware-Arduino%20Mega%202560%20%2B%20RAMPS%201.5-00979D)
![Firmware](https://img.shields.io/badge/Firmware-SR--Code--V6.5-blue)
![Simulación](https://img.shields.io/badge/Simulaci%C3%B3n-MuJoCo%203.16%20%2B%20MJX-orange)
![Deep RL](https://img.shields.io/badge/IA-SAC%20%7C%20DR%20%7C%20RMA%20Stack--4%20(200M)-brightgreen)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%2B%20RViz2-22314E)
[![License](https://img.shields.io/badge/License-MIT%20%2F%20CC%20BY--SA%204.0-lightgrey)](LICENSE)

**Brazo robótico SCARA de escritorio open-source (versión V1)** impreso en 3D con electrónica abierta (**Arduino Mega + RAMPS 1.5**), control interactivo desde el navegador web (`Three.js`), gemelo físico en **MuJoCo**, control por **Inteligencia Artificial (Deep RL)** y operación en vivo con **ROS 2 Humble**.

---

<p align="center">
  <img src="media/fotos_v1/02_v1_ros2_rviz_envivo_dic18.jpg" alt="SCARA DM-HC V1 operando en vivo junto a ROS 2 Humble y RViz2" width="52%" />
  <img src="media/gifs/v1_sac_ros2_hardware_envivo.gif" alt="Demo en vivo en hardware físico SCARA DM-HC V1 con IA y ROS 2" width="44%" />
</p>
<p align="center">
  <em>Izquierda: prototipo físico SCARA DM-HC V1 conectado por USB junto a su gemelo 3D en RViz2. Derecha: operación real en vivo guiada por nuestra primera política de IA (4M pasos) vía ROS 2.</em>
</p>

---

## 1. ¿Qué es SCARA DM-HC V1?

**SCARA DM-HC V1** es un **brazo robótico de escritorio fabricado en impresión 3D** diseñado para tomar, trasladar y apilar objetos livianos sobre una mesa. A diferencia de otros brazos, todo el conjunto sube y baja por una columna vertical trasera (**eje Z en la base**) y luego gira en horizontal mediante un hombro, un codo, una muñeca giratoria y una pinza paralela (arquitectura **PRRR**).

**¿Qué demuestra este proyecto?** Que un robot económico hecho en casa (plástico PLA/PLA-CF, perfiles de aluminio `20×40` y electrónica clásica de impresora 3D) puede evolucionar desde un control directo en el navegador hasta técnicas avanzadas de **Inteligencia Artificial**:

- **En el robot físico real (`✅ [VALIDADO FÍSICAMENTE]`):** opera en vivo desde Chrome/Edge sin instalar programas (`SR-Code-V6.5` + Web 3D) y también controlado por nuestra primera política de IA (`4 millones` de pasos en CPU) mediante **ROS 2 Humble + USB `COM5`** en lazo abierto.
- **En simulador físico (`💻 [SIMULADO]`):** nuestras políticas más avanzadas entrenadas en GPU (**MuJoCo MJX, `200 millones` de pasos**) alcanzan **`1,24–1,81 mm`** de error medio, evitan chocar con la columna y se adaptan automáticamente a cargas desconocidas de hasta **`1,2 kg`** sin sensores extra (**`RMA Stack-4`**).

### De un vistazo
- **Alcance y altura:** `360–375 mm` de radio horizontal · `177 mm` de elevación vertical (`Z`).
- **Peso real medido:** **`2,374 kg`** de masa móvil sobre el tornillo Z (`✅ [VALIDADO FÍSICAMENTE]`).
- **Transmisión en hombro y codo:** reducción **`35,637 : 1`** (correa GT2 `7:1` + planetario impreso 3D `5,09:1`, eficiencia estimada **`70–78 %`**, `📐 [SOLO CAD / CALCULADO]`).
- **Fuerza sobrada:** hasta **`12,5 N·m`** de retención y **`2,04 N·m`** a máxima velocidad (`>3×` la demanda real con `800 g`).

---

## 2. Cómo está Construido (Vistas Explotadas 3D)

Las tres vistas explotadas siguientes se generaron directamente desde el ensamblaje CAD 3D real ([`cad/step/Scara_DM-HC_V1.step`](cad/step/Scara_DM-HC_V1.step)) para mostrar cada subconjunto, rodamiento, correa y engranaje con total claridad:

![Vista explotada general del ensamble completo SCARA DM-HC V1](media/vistas_explotadas/01_v1_explosion_general_completa.png)

<p align="center">
  <img src="media/vistas_explotadas/02_v1_explosion_reductor_planetario_y_poleas.png" alt="Vista explotada de la transmisión hombro/codo 35,637:1 (poleas GT2 y planetario 3D)" width="49%" />
  <img src="media/vistas_explotadas/03_v1_explosion_eje_z_y_efector_pinza.png" alt="Vista explotada de columna eje Z y efector final con pinza paralela" width="49%" />
</p>
<p align="center">
  <em>Izquierda: detalle paso a paso de la transmisión 35,637:1 (correa GT2 400/340 mm + planetario 3D). Derecha: columna vertical Z sobre perfiles 2040/husillo T8 y ensamble de muñeca + pinza paralela.</em>
</p>

> ¿Quieres armarlo paso a paso o entender cuánto torque ejerce cada etapa? Revisa el **[Manual Completo](docs/MANUAL_COMPLETO_SCARA_V1.md)** y el **[Análisis Mecánico de Torque, Eficiencia y Poleas](docs/ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md)**.

---

## 3. Control Inteligente en Acción (MuJoCo + Deep RL)

Para probar el control sin arriesgar el hardware físico, entrenamos redes neuronales que aprenden por prueba y error (**SAC**) en el simulador físico **MuJoCo**. Mientras un controlador clásico (`Solo PD`) pierde precisión cuando cambia el peso o la fricción, nuestra política **`RMA Stack-4`** usa una memoria corta de los últimos `4` instantes para "sentir" cómo responde el brazo y corregir el error al vuelo (`💻 [SIMULADO]`):

<p align="center">
  <img src="media/gifs/a100_03_comparativa_pd_vs_pdsac.gif" alt="Comparativa en vivo Solo PD clásico vs PD + IA SAC (A100)" width="48%" />
  <img src="media/gifs/a100_02_trayectoria_circular_rma.gif" alt="Seguimiento de trayectoria circular en MuJoCo 3D con política RMA Stack-4" width="48%" />
</p>
<p align="center">
  <em>Izquierda: controlador clásico (PD) frente a PD + IA (SAC) llegando al mismo objetivo. Derecha: seguimiento continuo de una trayectoria circular en 3D (`[SIMULADO]`).</em>
</p>

---

## 4. Inicio Rápido (Pruébalo en 1 Minuto)

### 4.1 Demo Interactiva 3D en tu PC (Sin tarjeta gráfica ni PyTorch)
Requisitos: Python o [`uv`](https://docs.astral.sh/uv/). Corre en **NumPy puro** con las 3 políticas A100 ya incluidas:
```powershell
cd simulation/05_sac_mjx_gpu_a100/demos
uv run --with mujoco --with gymnasium --with numpy python demo_interactiva_punto_seleccionable.py
```
*(En Windows también puedes hacer doble clic en `lanzar_demo_scara_v1.bat`. Haz clic en cualquier punto del plano, agrega hasta `1,2 kg` de peso virtual en vivo y compara la IA frente al controlador clásico.)*

### 4.2 Controlar el Robot Real por USB desde el Navegador (`SR-Code-V6.5`)
1. Abre `firmware/SR-Code-V6.5/arduino/IDE-V6.5/IDE-V6.5.ino` en **Arduino IDE**, instala la librería **`AccelStepper`** y cárgalo en un **Arduino Mega 2560**.
2. Abre `firmware/SR-Code-V6.5/web_threejs/Scara Web V6.5.html` en **Chrome o Edge**, haz clic en **`CONNECT USB`** (`115.200 baud`) y presiona **`HOME` (`G`)** antes de moverlo *(o pulsa **`DEBUG`** para probarlo sin robot conectado)*.

### 4.3 Operación en Vivo con ROS 2 Humble + Puente `COM5`
```powershell
# Puente Windows TCP <-> USB Serial (envía parada de emergencia 'D' al cerrar)
python simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65/puente_serial_windows.py --puerto COM5 --baud 115200
```
Sigue el paso a paso completo (WSL2, RViz2 y Homing obligatorio) en [`docs/ARQUITECTURA_ROS2_Y_HARDWARE.md`](docs/ARQUITECTURA_ROS2_Y_HARDWARE.md).

---

## 5. Mapa de Documentación (Guía según lo que Busques)

| Quiero... | Documento | Qué encontrarás |
|---|---|---|
| **Armar, cablear y operar el robot** | [`docs/MANUAL_COMPLETO_SCARA_V1.md`](docs/MANUAL_COMPLETO_SCARA_V1.md) | Impresión 3D, armado paso a paso con vistas explotadas, conexiones RAMPS 1.5, comandos `SR-Code-V6.5`, Web 3D y fallas comunes. |
| **Comprar piezas y tornillería** | [`docs/BOM_Y_TORNILLERIA_V1.md`](docs/BOM_Y_TORNILLERIA_V1.md) | Lista de materiales real, guía práctica de compra de tornillos (`M3/M4` + insertos de latón), desglose CAD de `171` tornillos y costos. |
| **Entender torque, poleas, eficiencia y vuelco** | [`docs/ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md`](docs/ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md) | Respuestas claras sin fórmulas arriba + **Anexo de Ingeniería** con cálculos B-Rep exactos (`400/340 mm`, `70–78 %`, eje Z y vuelco). |
| **Conectar ROS 2 Humble al brazo real** | [`docs/ARQUITECTURA_ROS2_Y_HARDWARE.md`](docs/ARQUITECTURA_ROS2_Y_HARDWARE.md) | Tópicos, `invert_e=True`, bloqueo de llegada, solución de congelamientos WSL2 y reglas de seguridad. |
| **Ver la evolución de 16 meses y benchmarks** | [`docs/ITERACIONES_Y_MEJORAS_V1.md`](docs/ITERACIONES_Y_MEJORAS_V1.md) | Historia en 5 etapas, tabla de avances desde Arduino hasta 200M pasos en GPU A100, gráficas y parámetros técnicos. |
| **Revisar límites reales y honestidad técnica** | [`docs/LIMITES_Y_VALIDACION_EPISTEMICA_V1.md`](docs/LIMITES_Y_VALIDACION_EPISTEMICA_V1.md) | Qué está medido en el robot físico, qué es simulado, brechas pendientes y 5 experimentos fallidos con su solución. |

---

## 6. Sección de Ingeniería, Especificaciones y Respaldo Técnico

Para mantener total transparencia entre pruebas reales y simulaciones, todo el repositorio usa cuatro etiquetas:
- `✅ [VALIDADO FÍSICAMENTE]` — Probado o medido directamente en el robot real.
- `💻 [SIMULADO]` — Probado en simulador físico (MuJoCo), pendiente de medición metrológica en el brazo real.
- `📐 [SOLO CAD / CALCULADO]` — Extraído del plano 3D o calculado por ingeniería, sin ensayo físico en banco aún.
- `⏳ [PENDIENTE]` — Medición física directa pendiente de confirmar.

<details>
<summary><strong>📊 Ficha Técnica Verificada (SCARA DM-HC V1)</strong></summary>

| Parámetro | Valor | Estado |
|---|---|---|
| **Arquitectura y ejes** | PRRR + pinza (`Z` vertical en base + Hombro `S` + Codo `E` + Muñeca `W` + Pinza `C`) | `✅ [VALIDADO FÍSICAMENTE]` |
| **Alcance y carrera Z** | `L1 = 180 mm`, `L2 = 180 mm` (`360–375 mm` máx.) · Carrera `Z = 177 mm` físicos | `✅ [VALIDADO FÍSICAMENTE]` |
| **Masa móvil sobre eje Z** | **`2,374 kg`** pesados en balanza *(excluye base fija, motor Z y tornillo)* | `✅ [VALIDADO FÍSICAMENTE]` |
| **Carga útil (sin anclar)** | `~500 g` cerca del vuelco sin atornillar (`0,8 kg` objetivo anclado; `0–1,2 kg` en sim) | `✅ [VALIDADO FÍSICAMENTE]` |
| **Transmisión Hombro / Codo** | **`35,637 : 1`** = correa GT2 `7:1` (`16T→112T`, `400/340 mm`) × planetario 3D `5,09:1` · $\eta \approx 70\text{–}78\,\%$ | `📐 [SOLO CAD / CALCULADO]` |
| **Transmisión Eje Z** | Tornillo `T8` directo `1:1` (evidencia convergente `2 mm/vuelta` autobloqueante; confirmar con regla) | `⏳ [PENDIENTE]` |
| **Actuadores y electrónica** | `3×` NEMA 17 (`17HS15-1504S-X1`, `287 g`) + `2×` servos (`38 g`) · Arduino Mega + RAMPS 1.5 + `3×` A4988 + `12 V 300 W` | `✅ [VALIDADO FÍSICAMENTE]` |
| **Control en vivo (Hardware)** | Web 3D `SR-Code-V6.5` y ROS 2 Humble + SAC CPU `4M` vía `COM5` (`25 Hz`, lazo abierto) | `✅ [VALIDADO FÍSICAMENTE]` |
| **Políticas avanzadas (GPU)** | MJX A100 `200M`: **`100 %`** (`1,24 mm`) nominal · **`99,8 %`** (`1,81 mm`) `RMA Stack-4` con cargas `0–1,2 kg`, `0` colisiones | `💻 [SIMULADO]` |

</details>

<details>
<summary><strong>📈 Gráficas de Torque, Eficiencia, Poleas, Vuelco y Arquitectura ROS 2</strong></summary>

![Curva torque-velocidad y eficiencia combinada GT2 + Planetario 3D](media/diagramas/v1_torque_velocidad_eficiencia.png)

![Geometría exacta de poleas GT2 y estabilidad al vuelco sin anclar](media/diagramas/v1_geometria_poleas_y_vuelco.png)

![Arquitectura desplegada en vivo: SAC + MuJoCo + ROS 2 Humble + Hardware Real V1](media/diagramas/arquitectura_v1_sac_ros2_com5.png)

<p align="center">
  <img src="media/diagramas/v1_workspace_manipulabilidad.png" alt="Espacio de trabajo y manipulabilidad SCARA V1" width="47%" />
  <img src="media/diagramas/v1_validacion_mujoco_y_masas.png" alt="Validación Feedforward MuJoCo y pesaje físico real 2374 g" width="51%" />
</p>

Scripts reproducibles de auditoría matemática:
```powershell
uv run --with numpy --with matplotlib python analysis/calc_01_v1_completo.py
uv run --with numpy --with matplotlib python analysis/calc_02_v1_torque_eficiencia_poleas.py
```

</details>

<details>
<summary><strong>🧭 Resumen de Evolución por Etapas (Ago 2025 – Dic 2026)</strong></summary>

| Etapa | Fecha | Hito Principal | Resultado Clave |
|---|---|---|---|
| **HW-1 & FW-6.5** | Ago 2025 – Ago 2026 | Impresión 3D PLA-CF, Arduino Mega + RAMPS 1.5, firmware `SR-Code-V6.5` y Web 3D Three.js | Robot operativo (`2,374 kg` móviles) controlable por navegador |
| **SIM-1 MuJoCo** | Nov 2026 | Exportación directa STEP → MuJoCo 3.16 + control clásico Feedforward | Error RMS de trayectoria bajó **`-86,1 %`** (`16,67 → 2,32 mm`, `[SIMULADO]`) |
| **RL-2 & ROS 2** | Nov – Dic 2026 | IA SAC CPU `4,03M` pasos (`mejor.zip`) + puente Windows `COM5` + RViz2 a `25 Hz` | **`70 %`** éxito sim (`3,83 mm`) y **operación en vivo en el brazo real** |
| **RL-3 & RL-4 GPU** | Dic 2026 | Colisiones reales + MuJoCo MJX GPU A100 (`200M` pasos, Ultra / DR / `RMA Stack-4`) + Demo NumPy | **`100 %`** (`1,24 mm`) nominal · **`99,8 %`** (`1,81 mm`) DR `0–1,2 kg`, `0` col. (`[SIMULADO]`) |

*(Ver tabla completa, gráficas de entrenamiento y hallazgos negativos en [`docs/ITERACIONES_Y_MEJORAS_V1.md`](docs/ITERACIONES_Y_MEJORAS_V1.md).)*

</details>

<details>
<summary><strong>📖 Glosario Rápido para Principiantes (Términos en Español Simple)</strong></summary>

| Término / Sigla | Qué significa en palabras simples |
|---|---|
| **SCARA / PRRR** | Brazo robótico rápido de movimientos planos. "PRRR" indica sus 4 ejes: 1 desplazamiento vertical (**P**) + 3 giros (**R**: hombro, codo y muñeca). |
| **TCP** | La punta exacta de la pinza donde el robot toma los objetos. |
| **FK / IK** | **Cinemática Directa (FK):** calcula dónde queda la pinza según los ángulos del motor. **Inversa (IK):** calcula qué ángulos mover para ir a un punto `(X, Y, Z)`. |
| **STEP / STL** | Formatos de planos 3D. **STEP** guarda medidas exactas de ingeniería; **STL** convierte la pieza en triángulos para imprimir en 3D. |
| **NEMA 17 / A4988 / RAMPS 1.5** | Motores paso a paso estándar (**NEMA 17**), pequeños módulos de potencia (**A4988**) y la placa de impresora 3D (**RAMPS 1.5**) sobre el Arduino Mega. |
| **Lazo abierto / Homing / Endstop** | El robot cuenta los pasos enviados sin sensores continuos (*lazo abierto*); al encender toca 3 interruptores de tope (*endstops*) para fijar su cero (*Homing*). |
| **DIN 7985 / `M3×10`** | Tornillo común de cabeza redonda en cruz (Phillips); `M3×10` indica `3 mm` de grosor por `10 mm` de largo. |
| **Torque / Eficiencia / Backlash** | **Torque:** fuerza de giro (`N·m`). **Eficiencia:** % de fuerza que no se pierde en roce. **Backlash:** pequeño juego libre entre dientes de engranajes. |
| **MuJoCo / MJX** | Simulador físico realista en computador (**MuJoCo**) y su versión para GPU (**MJX**) capaz de entrenar miles de robots a la vez. |
| **SAC / DR / RMA Stack-4** | **SAC:** IA que aprende por prueba y error. **DR:** variar pesos y fricciones al azar durante el entrenamiento. **RMA Stack-4:** memoria de los últimos 4 instantes para adaptarse a cargas sin sensores extra. |
| **ROS 2 / RViz2** | Plataforma estándar para comunicar programas de robótica (**ROS 2**) y su visor 3D en tiempo real (**RViz2**). |

</details>

<details>
<summary><strong>📁 Estructura Completa del Repositorio</strong></summary>

```text
SCARA-DM-HC-V1/
├── README.md                                  # Portada visual, inicio rápido e índice (este archivo)
├── LICENSE                                    # MIT (software) + CC BY-SA 4.0 (hardware y documentación)
│
├── docs/                                      # Documentación organizada por perfil
│   ├── MANUAL_COMPLETO_SCARA_V1.md            # Manual paso a paso + apéndice cinemático
│   ├── BOM_Y_TORNILLERIA_V1.md                # Lista de materiales y guía práctica de tornillería
│   ├── ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md  # Vistas explotadas + cálculos mecánicos completos
│   ├── ARQUITECTURA_ROS2_Y_HARDWARE.md        # Guía ROS 2 Humble + RViz2 + puente COM5
│   ├── ITERACIONES_Y_MEJORAS_V1.md            # Evolución 2025–2026 y benchmarks de IA
│   ├── LIMITES_Y_VALIDACION_EPISTEMICA_V1.md  # Matriz de honestidad técnica y lecciones aprendidas
│   └── archivo/                               # Reportes técnicos históricos fechados
│
├── bom/                                       # Listas de materiales CSV y Excel original
├── cad/                                       # Modelo maestro STEP (68,2 MB), planos DWG/F3D e Inventor 2027
├── firmware/SR-Code-V6.5/                     # Firmware Arduino Mega + Interfaz Web 3D Three.js
├── simulation/
│   ├── 01_kinematic_rl_legacy/                # Iteración 0: prototipo cinemático inicial
│   ├── 02_mujoco_cad_dynamics/                # Iteración 1: MuJoCo 3.16 CAD + PD vs Feedforward
│   ├── 03_sac_cpu_limites_v65/                # Iteración 2-3: SAC CPU 4M (mejor.zip), puente COM5 y ROS 2
│   ├── 04_sac_v2_collisions_dr/               # Iteración 4: SAC con colisiones reales (entorno v2)
│   └── 05_sac_mjx_gpu_a100/                   # Iteración 5: MJX GPU A100 200M (Ultra/DR/RMA) y Demo 3D NumPy
├── analysis/                                  # Scripts reproducibles (calc_01 cinemática, calc_02 torque/poleas)
└── media/
    ├── vistas_explotadas/                     # 3 pósteres didácticos 3D renderizados desde el STEP real
    ├── fotos_v1/                              # 12 fotografías de armado, detalle mecánico, electrónica y operación V1
    ├── hardware_detalle/                      # A4988, NEMA 17, endstop y RAMPS 1.5
    ├── gifs/                                  # 8 GIFs (brazo real en vivo + simulaciones A100)
    └── diagramas/                             # 10 diagramas y gráficas de ingeniería
```

</details>

---

## 7. Galería Física del Prototipo V1

<p align="center">
  <img src="media/fotos_v1/09_2025-09-02_prototipo_columna_2040_inicial.jpg" alt="Prototipo inicial columna 2040 y husillo T8 (sep 2025)" width="23%" />
  <img src="media/fotos_v1/10_2025-09-19_pinza_paralela_grbk_detalle.jpg" alt="Detalle real de la pinza paralela impresa en 3D (sep 2025)" width="23%" />
  <img src="media/fotos_v1/11_2025-09-19_carro_z_tuerca_bronce_ruedas_v.jpg" alt="Detalle carro Z, tuerca de bronce T8 y ruedas V-slot (sep 2025)" width="23%" />
  <img src="media/fotos_v1/01_v1_ensamble_completo.jpg" alt="SCARA DM-HC V1 ensamblado completo (nov 2025)" width="23%" />
</p>
<p align="center">
  <img src="media/fotos_v1/04_2025-11-11_carro_eje_z_husillo_cableado.jpg" alt="Columna Z, husillo y arnés de cables (nov 2025)" width="23%" />
  <img src="media/fotos_v1/06_2025-12-02_electronica_posterior.jpg" alt="Electrónica posterior Arduino Mega + RAMPS 1.5 (dic 2025)" width="23%" />
  <img src="media/fotos_v1/07_2025-12-02_pruebas_pick_and_place.jpg" alt="Pruebas pick and place con cubos impresos (dic 2025)" width="23%" />
  <img src="media/fotos_v1/08_2026-08-12_desarmado_inspeccion_interna.jpg" alt="Desarmado e inspección interna para pesaje físico (ago 2026)" width="23%" />
</p>
<p align="center">
  <em>Evolución física documentada (sep 2025 – ago 2026): columna 2040 inicial, pinza paralela grbk, carro Z con tuerca de bronce, armado completo, cableado, RAMPS 1.5, pruebas con cubos e inspección interna. Ver las 12 fotos completas en <a href="media/fotos_v1/"><code>media/fotos_v1/</code></a>.</em>
</p>

---

## 8. Autores y Créditos

- **Diego Tomás Maldonado Araneda** ([@DiegoTMA](https://github.com/DiegoTMA)) — Diseño mecánico CAD (Autodesk Inventor), manufactura 3D, arquitectura electromecánica, ensamblaje físico, calibración másica/inercial y optimización de entrenamiento MJX GPU.
- **Hans Owen Cárdenas Rojas** — Firmware modular `SR-Code-V6.5`, interfaz Web Three.js, simulación MuJoCo 3.16, entrenamiento SAC CPU (`4,03M`), puente serial Windows `COM5` e integración ROS 2 Humble / RViz2.
- *Referencias externas acreditadas:* Mecanismo base de pinza paralela adaptado de Ö. Yildiz (GrabCAD); librería `AccelStepper` (Mike McCauley); motores físicos MuJoCo / MuJoCo MJX (Google DeepMind) y Stable-Baselines3.
