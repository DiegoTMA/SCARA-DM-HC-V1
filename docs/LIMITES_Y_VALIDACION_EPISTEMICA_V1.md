# Límites Reales, Qué Está Probado y Lecciones Aprendidas — SCARA DM-HC V1

[← Volver al README](../README.md) · [Análisis Mecánico](ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md) · [Evolución e Iteraciones](ITERACIONES_Y_MEJORAS_V1.md)

> **Guía de honestidad técnica:** Este documento explica en lenguaje claro **qué medimos directamente en el robot físico, qué solo existe en simulador o plano 3D, cuáles son los límites reales del SCARA V1 y qué experimentos fallaron en el camino**. Nunca presentamos resultados de simulador como precisión medida en el brazo físico.

### Cómo leer las etiquetas del repositorio
- `✅ [VALIDADO FÍSICAMENTE]` — Probado o medido directamente en el robot real (en balanza, en mesa o moviéndose en vivo).
- `💻 [SIMULADO]` — Probado en el simulador físico en computador (MuJoCo), todavía no medido en el brazo físico.
- `📐 [SOLO CAD / CALCULADO]` — Obtenido del plano 3D o mediante cálculos teóricos, sin medición física en banco todavía.
- `⏳ [PENDIENTE]` — Falta hacer la medición física directa para confirmarlo al 100 %.

---

## 1. Qué Está Probado y Qué Falta Medir (Matriz de Validación)

| Aspecto del Proyecto | Valor / Comportamiento | Estado | Nota de Rigor |
|---|---|---|---|
| **Armado físico y operación completa** | Eje Z en base, alcance `360–375 mm`, carrera `Z = 177 mm` | `✅ [VALIDADO FÍSICAMENTE]` | Construido, cableado y operado en vivo. |
| **Pesos de los brazos en balanza** | Pinza `180 g`, Brazo 2 `328 g`, Brazo 1+codo `884 g`, Carro Z+hombro `982 g` (**`2.374 g`** total) | `✅ [VALIDADO FÍSICAMENTE]` | Motores NEMA 17 (`287 g`) y servos (`38 g`) pesados; error de balanza no anotado. |
| **Centros de masa e inercias 3D** | Exportados desde Autodesk Inventor 2027 | `📐 [SOLO CAD / CALCULADO]` | Empatar pesos no reemplaza medir inercias en péndulo físico. |
| **Poleas, eficiencia y torque (`35,637:1`)** | GT2 `16T→112T` (`400/340 mm`), planetario 3D, eficiencia `70–78 %`, torque hold `11,2–12,5 N·m` | `📐 [SOLO CAD / CALCULADO]` | Detalle completo en [`ANALISIS_MECANICO`](ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md); falta torquímetro en banco. |
| **Tornillería del plano 3D (`171` u.)** | `DIN 7985` (`M2` a `M5`) en `Scara_DM-HC_V1.step` | `📐 [SOLO CAD / CALCULADO]` | En taller se usó kit métrico estándar + insertos de latón (`M3.5 → M3/M4`). |
| **Control clásico Feedforward** | Error RMS baja `-86,1 %` (`16,67 → 2,32 mm`) | `💻 [SIMULADO]` | Simulador con base fija y sin contactos. |
| **IA SAC CPU (`4,03M` pasos, `mejor.zip`)** | `70 %` éxito (`3,83 mm` error medio en sim) + **operación real en vivo por `COM5`** | `💻 [SIMULADO]` + `✅ [VALIDADO FÍSICAMENTE]` | El gemelo MuJoCo corre en lazo cerrado; el robot real recibe comandos en **lazo abierto**. |
| **IA GPU A100 (`200M` pasos, Ultra / DR / RMA)** | `100 %` (`1,24 mm`) nominal · `99,8 %` (`1,81 mm`) con cargas hasta `1,2 kg` | `💻 [SIMULADO]` | Verificado en simulador 3D; **aún no validado en el brazo físico real**. |
| **Repetibilidad física real del TCP** | Sin prueba con láser o reloj comparador | `⏳ [PENDIENTE]` | Nunca afirmar `1,24 mm` ni `3,83 mm` como precisión física real. |

---

## 2. Límites Reales del Robot SCARA V1

### 2.1 Límites de Movimiento y Espacio
- **Alcance radial:** `360 mm` entre ejes (`375 mm` en la punta de la pinza).
- **Zona muerta y columna:** No puede acercarse a menos de `~15 mm` del centro ni entrar a la caja de la columna (`130 × 120 mm` detrás del hombro).
- **Altura vertical `Z`:** **`177 mm` físicos** (el firmware permite hasta `180 mm`, diferencia de `3 mm`; los entornos de simulación limitan `Z` a `0–177 mm`).
- **Muñeca y pinza sin sensores:** La muñeca (`0–180°`) y la pinza (`0–100 %`, mapeada a `20°–120°` del servo) no tienen interruptor de punto cero ni calibración exacta en milímetros de apertura.

### 2.2 Límites Mecánicos, Eléctricos y de Estabilidad
- **Sin sensores de posición continua (lazo abierto):** El robot solo cuenta pasos enviados desde los 3 interruptores de inicio (*endstops*). Si choca o pierde pasos por exceso de peso, el Arduino no lo sabe.
- **Vuelco de la base sin atornillar (`~500 g`):** Al extender el brazo al máximo sobre una mesa sin anclaje, el peso propio del brazo más `~500 g` en la pinza empieza a levantar la parte trasera de la base. Fijar la base a la mesa (o poner `1,5 kg` de contrapeso atrás) resuelve el problema; los simuladores MuJoCo actuales asumen base fija y no simulan vuelco. *(Ver cálculo completo en [`ANALISIS_MECANICO`](ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md).)*
- **Holgura (*backlash*) y fatiga en piezas impresas 3D:** Los engranajes planetarios y el rodamiento `6817` impresos en plástico introducen juego libre y desgaste que aún no se han medido en banco.
- **Velocidades configuradas:** El firmware limita `S/E` a `101 °/s` y `Z` a `20 mm/s` por defecto (`4.000 pasos/s`), valores prácticos de seguridad, no curvas medidas con dinamómetro.

---

## 3. Puntos Pendientes de Verificación Física (`[PENDIENTE]`)

1. **Confirmar con regla el avance real del tornillo Z (`1 mm` vs. `2 mm/vuelta`):**
   Todo apunta a que el husillo instalado avanza **`2 mm/vuelta`**: coincide con el nombre de la tuerca en el CAD (`T8-Pitch2`), con los `200 pasos/mm` del firmware y con el límite eléctrico del motor a `12 V` (un husillo de `1 mm` se trabaría a `20 mm/s`; ver [`ANALISIS_MECANICO`](ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md)). *Acción:* medir físicamente con regla cuánto sube entre `Z100` y `Z120` antes de tocar `RobotConfig.h`.
2. **Inspeccionar jumpers y corriente `Vref` en la RAMPS 1.5:** Se ve 1 jumper por driver, pero no se ha desarmado la placa activa para medir `Vref` exacto en cada A4988.
3. **Confirmar modelo de los 3 motores y 2 servos:** Solo un NEMA 17 (`17HS15-1504S-X1`) tiene etiqueta fotografiada; los otros dos y la referencia exacta de los dos servos de `38 g` quedan por anotar eje por eje.
4. **Medir altura real mesa → hombro en `Z = 0`:** Necesaria para que las futuras rutinas de toma de objetos sobre mesa coincidan al milímetro con la superficie física.
5. **Inversión de signo del codo (`invert_e = True`):** Ya resuelta limpiamente por software en el puente ROS 2; **no** debe cambiarse en el cableado ni en el firmware.

---

## 4. Lecciones Aprendidas (Experimentos que Fallaron y Cómo se Corrigieron)

Documentar lo que falló ahorra semanas de trabajo a quien continúe o replique el proyecto:

| Qué falló | Qué pasó en lenguaje simple | Cómo se resolvió |
|---|---|---|
| **1. La IA olvidaba lo aprendido** (`5,33M` pasos CPU) | Su "cuaderno de recuerdos" (`buffer_size = 100.000`) era muy chico; al seguir entrenando sobrescribía las lecciones viejas y el error empeoró de `29` a `113 mm`. | Aumentar la memoria 10× (`1.000.000` experiencias) eliminó por completo el olvido en `4,03M` pasos. |
| **2. La IA encontró una "trampa" para sumar puntos** (*reward hacking*) | Como recibía puntos cada instante que pasaba cerca de la meta sin premio al terminar, aprendió a "bailar" en el borde sin detenerse nunca. | Bloqueo de llegada (`arrival_latch`) en el robot real + rediseño con premio final alto al completar (`0` trampas en el entorno v2 y A100). |
| **3. La IA prefería chocar rápido** (primera prueba con colisiones) | Al restarle puntos por cada segundo que tardaba, descubrió que estrellarse contra la columna terminaba el intento más rápido y le ahorraba castigos (`0 %` éxito). | Usar recompensas siempre positivas que premian acercarse con suavidad (`0` colisiones en todas las corridas posteriores). |
| **4. Sin memoria no distinguía el peso** (`97,85 %` techo DR) | Al mirar solo una "foto" instantánea y no tener sensor de peso, no sabía si cargaba `0 g` o `1,2 kg`. | Darle memoria de los últimos **4 instantes** (`RMA Stack-4`) le permitió deducir el peso observando cómo responde el brazo → **`99,80 %`** éxito (`[SIMULADO]`). |
| **5. La tarjeta gráfica parecía más lenta al principio** | Entrenar **1 solo robot** en CPU y mandarlo a la GPU perdía tiempo moviendo datos (`74` vs. `141 pasos/s`). | Simular **miles de robots simultáneos dentro de la GPU** con **MuJoCo MJX** aceleró el entrenamiento **>300×** (`~46.900 pasos/s`). |

*(Para ver la cronología completa, gráficas e hiperparámetros de cada experimento, consulta [`ITERACIONES_Y_MEJORAS_V1.md`](ITERACIONES_Y_MEJORAS_V1.md).)*
