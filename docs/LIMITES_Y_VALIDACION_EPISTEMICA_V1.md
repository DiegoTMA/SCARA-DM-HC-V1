# Límites Reales, Discrepancias Documentadas y Auditoría Epistémica — SCARA DM-HC V1

Este documento declara con total transparencia técnica **qué está validado físicamente, qué está solo simulado o calculado en CAD, cuáles son los límites reales del SCARA DM-HC V1 y qué hallazgos negativos o brechas abiertas existen**. No se ocultan fallos ni se presentan métricas de simulación como precisión física medida en banco.

---

## 1. Matriz Epistémica de Validación

| Aspecto Técnico | Valor / Comportamiento | Clasificación Epistémica | Comentario de Rigor |
|---|---|---|---|
| **Topología PRRR y armado físico completo** | Eje Z en base, `L1=180`, `L2=180+15`, carrera `Z=177 mm` | `[VALIDADO FÍSICAMENTE]` | Robot construido, cableado y operado en banco y exhibición. |
| **Masas móviles medidas en balanza** | `A=180 g`, `B=508 g`, `C=1.392 g`, `D=2.374 g`; NEMA17 `287 g`; servo `38 g` | `[VALIDADO FÍSICAMENTE]` | Incertidumbre de balanza no especificada; grupos `B-A`, `C-B`, `D-C` son derivados por resta. |
| **Centros de masa y tensores de inercia SI** | `propiedades_grupos_v1_estimadas_SI.json` (Inventor 2027) | `[SOLO CAD / CALCULADO]` | Coincidencia de masa con balanza **no valida experimentalmente** COM ni inercias reales. |
| **Relación `35,637 : 1` (hombro/codo)** | Correa `7:1` × planetario `56/11 = 5,091:1` | `[SOLO CAD / CALCULADO]` | No existe medición metrológica física de relación efectiva, eficiencia ni *backlash*. |
| **Tornillería `171` uds. `DIN 7985 (H)`** | 20 medidas (`M2×5` a `M5×8`) extraídas del STEP | `[SOLO CAD / CALCULADO]` | El montaje físico usó surtido métrico estándar + insertos de latón (posible sustitución de `M3.5` → `M3`/`M4`). |
| **Desempeño Feedforward (`-86,1 %` RMS)** | `16,67 → 2,32 mm` RMS en trayectoria 20 s | `[SIMULADO]` | Modelo provisional MuJoCo con base fija y contactos desactivados. |
| **Desempeño SAC CPU `4,03M` (`mejor.zip`)** | `70 %` éxito, `3,83 mm` media, `4,16 mm` mediana (100 metas) | `[SIMULADO]` + `[VIVO EN HW]` | Validado en lazo cerrado dentro del gemelo MuJoCo; el robot físico recibe consignas en **lazo abierto**. |
| **Desempeño MJX GPU A100 `200M` (Ultra / DR / RMA)** | `100 %` (`1,24 mm`) Ultra; `99,80 %` (`1,81 mm`) RMA DR hasta `1,2 kg` | `[SIMULADO]` | Validado en MuJoCo MJX + CPU 3D; **aún no validado metrológicamente en el brazo físico real**. |
| **Repetibilidad física del TCP en banco** | Sin campaña de medición láser / reloj comparador | `[PENDIENTE]` | Nunca afirmar `1,24 mm` ni `3,83 mm` como repetibilidad física medida del robot real. |

---

## 2. Límites Físicos, Cinemáticos y de Control del SCARA V1

### 2.1 Límites Geométricos y de Espacio de Trabajo
- **Alcance máximo radial:** `360 mm` nominales (`L1 + L2 = 180 + 180 mm`) / `375 mm` con offset nominal de punta (`+15 mm`; `192,26 mm` codo→TCP en proyección CAD del TCP rosa).
- **Zona muerta / singularidad interna:** `R_min ≈ 15 mm` (y obstrucción física por el pilar central `130 × 120 mm`, `X ∈ [-65, +65]`, `Y ∈ [-175, -55] mm`).
- **Recorrido vertical `Z`:** **`177 mm` físicos** vs **`0..180 mm`** declarados en `RobotConfig.h` (diferencia de `3 mm`; los entornos MuJoCo/SAC restringen `Z` a `[0, 177] mm` y muestrean en `[10, 170] mm`).
- **Rangos articulares:**
  - Hombro `S`: `[-90°, +90°]` (endstop en `+90°`, park en `0°`).
  - Codo `E`: `[-180°, +180°]` en firmware (endstop en `-180°`, park en `0°`). En SAC V2 / MJX se restringe a `[-170°, +170°]` para evitar singularidad y auto-colisión.
  - Muñeca `W`: `0..180°` de comando PWM de servo (**sin homing**, sin relación angular metrológica 1:1 verificada).
  - Pinza `C`: `0..100 %` mapeado a `20°..120°` de servo (**no calibrado en milímetros de apertura**).

### 2.2 Límites Dinámicos, Actuadores y Estabilidad Mecánica
- **Lazo abierto sin encoders:** El hardware real cuenta únicamente con los 3 finales de carrera (`Z`, `S`, `E`) y conteo de pasos en `AccelStepper`. Si un motor pierde pasos por colisión, sobrecarga o aceleración excesiva, el firmware **no lo detecta**. La memoria EEPROM guarda la última consigna, no una posición absoluta medida.
- **Límites de velocidad/aceleración en `SR-Code-V6.5`:** Por defecto `4.000 pasos/s` (`101,0 °/s` en S/E y `20,0 mm/s` en Z) y aceleraciones `4.000 / 4.000 / 3.000 pasos/s²` (`101,0 °/s²` S/E y `15,0 mm/s²` Z). Son valores de configuración de firmware, **no** curvas dinámicas par–velocidad medidas bajo `12 V`.
- **Carga útil y límite de vuelco (robot sin anclar):**
  - El prototipo físico opera **apoyado sobre mesa sin anclaje mecánico**. El equipo observó **`~500 g`** cerca del límite de estabilidad/vuelco en extensión.
  - Todos los modelos MuJoCo actuales fijan la base al mundo (`base_link` estático); **no predicen vuelco ni deslizamiento**. Para modelar vuelco se requiere pesar la base + columna fija, medir su huella de apoyo y activar contacto base–mesa.
- **Rigidez y juego mecánico (*backlash*) en piezas 3D:**
  - Los reductores planetarios impresos en 3D y el rodamiento `6817` impreso en PLA introducen elasticidad, fricción variable y holgura angular no identificadas experimentalmente.
  - Los brazos en PLA-CF reducen peso, pero no cuentan con ensayo de fatiga ni fluencia (*creep*) bajo carga sostenida.

---

## 3. Discrepancias Técnicas Abiertas (Pendientes de Verificación Física)

1. **Discrepancia condicional del eje Z (`200` vs `400 pasos/mm`):**
   - `RobotConfig.h` declara simultáneamente `StepPerRev = 200`, `MICROSTEP = 2.0` y `Z_StepPerMM = 100.0 * MICROSTEP = 200.0`.
   - Con acople directo `1:1` y avance declarado de `1 mm/vuelta`: en paso completo corresponden `200 pasos/mm`, pero en medio paso (`1/2`) corresponderían **`400 pasos/mm`** (o bien el husillo tiene avance real de `2 mm/vuelta`).
   - **Acción:** Medir con regla un comando real (ej. `Z100 → Z120`) antes de modificar cualquier constante del firmware.
2. **Jumpers de microstepping y corriente `Vref` en RAMPS 1.5:**
   - Se informó un jumper por driver en la RAMPS 1.5 (y resistencias *sense* `R100` en los A4988), pero la posición exacta `MS1/MS2/MS3` y los voltajes `Vref` no fueron inspeccionados por decisión del equipo de no desmontar el montaje activo.
3. **Identificación completa de motores y servos:**
   - Solo una etiqueta de NEMA 17 (`17HS15-1504S-X1`) fue fotografiada; los otros dos NEMA 17 y el modelo exacto de los dos servos de `38 g` (`MG995` vs `MG996R`) siguen sin confirmación individual por eje.
4. **Referencias físicas faltantes:**
   - Altura real desde la mesa hasta el centro del eje del hombro con el carro en `Z = 0` (para calibrar `TABLE_TOP_Z` en manipulación de objetos físicos reales).
   - Calibración física del TCP de la pinza en función de la apertura y referencia angular cero de la muñeca `W`.
5. **Inversión de signo del codo (`joint_2`):**
   - Ya resuelta de forma estable en software mediante `invert_e = True` en `sac_hardware_bridge.py`. **No** debe modificarse en el cableado ni en `RobotConfig.h`.

---

## 4. Hallazgos Negativos Documentados (Lecciones Aprendidas)

Mantener evidencia de los experimentos que fallaron evita repetir los mismos errores al extender el proyecto:

1. **Olvido catastrófico por `buffer_size` insuficiente (`5,33M` pasos, nov 2026):**
   - Con `buffer_size = 100.000`, tras `~1,5M` pasos la política olvidó experiencias tempranas y su error escaló de `29,59 mm` a `113,04 mm`. **Solución verificada:** `buffer_size = 1.000.000` (eliminó completamente el olvido en `4,03M` pasos).
2. ***Reward Hacking* en `in_goal` (`4,03M` pasos, nov 2026):**
   - Pagar `+1,0/paso` dentro de `5 mm` con `success_bonus = 0` permitió que el agente cosechara `+156..+221` puntos oscilando a `4/5` pasos de terminar en `36/100` episodios inéditos.
   - **Soluciones verificadas:** `arrival_latch = True` en despliegue ROS 2 (mitigación inmediata) y rediseño de recompensa en **SAC V2.1 / MJX A100** (recompensa positiva dual + bono terminal `+100`/`+150` + eliminación de `held/required_hold` de la observación → `0` episodios de *reward hacking*).
3. **Política suicida por penalización negativa por paso + DR temprano (`run_v2_512_512_256`, dic 2026):**
   - Con `-0,02/step` y DR activo desde el paso 0, la red descubrió que chocar contra el pilar terminaba el episodio más rápido que acumular penalizaciones negativas (`0,0 %` éxito, `7` colisiones). **Solución verificada:** recompensa densa estrictamente positiva (`0,7·exp(-5d) + 0,3·exp(-40d)`) en `SAC V2.1` y todas las corridas MJX A100.
4. **Techo del `97,85 %` bajo DR extremo con observación Markoviana de 1 paso (`run_a100_200M_DR_adaptativo`):**
   - Sin historial de estados, una política sin sensores de masa/fricción no puede distinguir en 1 instante si lleva `0 kg` o `1,2 kg` en la muñeca. **Solución verificada:** *Frame Stacking* `K = 4` (`RMA Stack-4`, 88 dims) + repulsión suave de topes articulares → subió a **`99,80 %` éxito `@ 3 mm` y `1,81 mm` error medio** bajo las mismas perturbaciones extremas.
5. **GPU CUDA más lenta que CPU 1 hilo en SB3 clásico (`1` entorno, MLP `[128,128]`):**
   - En Stable-Baselines3 con un solo entorno MuJoCo en CPU, CUDA rindió `74,6 pasos/s` frente a `129,9–141,4 pasos/s` en CPU 1 hilo. La aceleración real de GPU (`>40.000 pasos/s`) solo se logra vectorizando física + política íntegramente en VRAM mediante **MuJoCo MJX + JAX**.
