# Análisis Mecánico y de Transmisión — SCARA DM-HC V1

[← Volver al README](../README.md) · [Manual de Armado y Uso](MANUAL_COMPLETO_SCARA_V1.md) · [Lista de Materiales y Tornillería](BOM_Y_TORNILLERIA_V1.md) · [Límites y Honestidad Técnica](LIMITES_Y_VALIDACION_EPISTEMICA_V1.md)

> **Cómo leer este documento:** Las **Secciones 1 a 3** explican en español claro (sin ecuaciones) cuánto mide cada polea y correa, cuánta fuerza real tiene el brazo, cuánta energía se pierde en los engranajes 3D y por qué la base sin atornillar vuelca cerca de `500 g`. Al final, la **Sección 4 (Sección de Ingeniería y Cálculos Matemáticos)** agrupa todas las fórmulas, tablas de ingeniería y scripts reproducibles que respaldan cada cifra.

> [!NOTE]
> **Transparencia técnica:** Las medidas salen directamente del plano 3D oficial (`cad/step/Scara_DM-HC_V1.step`, **`[SOLO CAD / CALCULADO]`**) y las masas de los brazos provienen del pesaje real en balanza (`2,374 kg`, **`[VALIDADO FÍSICAMENTE]`**). Los valores de torque, eficiencia y vuelco son cálculos analíticos (`[SOLO CAD / CALCULADO]`) y **aún no han sido medidos con torquímetro en banco físico (`[PENDIENTE]`)**.

---

## Tabla de Contenidos

1. [Resumen Rápido: 4 Respuestas Clave sin Fórmulas](#1-resumen-rápido-4-respuestas-clave-sin-fórmulas)
2. [Transmisión de Hombro y Codo: Poleas GT2, Planetario 3D y Fuerza Real](#2-transmisión-de-hombro-y-codo-poleas-gt2-planetario-3d-y-fuerza-real)
3. [Eje Vertical Z (Husillo T8) y Estabilidad al Vuelco](#3-eje-vertical-z-husillo-t8-y-estabilidad-al-vuelco)
4. [Sección de Ingeniería y Cálculos Matemáticos (Anexo Técnico)](#4-sección-de-ingeniería-y-cálculos-matemáticos-anexo-técnico)

---

## 1. Resumen Rápido: 4 Respuestas Clave sin Fórmulas

| Pregunta Clave | Hallazgo Principal | Qué significa en la práctica |
|---|---|---|
| **1. ¿Qué tamaño tienen las poleas y qué tan largas son las correas?** | Piñón motor metálico **GT2 de `16` dientes** (`Ø10,2 mm`) → polea impresa de **`112` dientes** (`Ø71,3 mm`). | **Hombro:** centros a `119,6 mm` → correa cerrada **GT2 `400 mm`**. **Codo:** centros a `95,5 mm` → correa cerrada **GT2 `340 mm`**. Ambas tienen >6 dientes enganchados (no patinan). |
| **2. ¿Cuánta eficiencia tienen los planetarios 3D junto a las poleas?** | **`77,7 %`** lubricado con grasa PTFE/silicona · **`70,1 %`** funcionando en seco `[SOLO CAD / CALCULADO]`. | Se pierde entre **22 % y 30 %** de la fuerza en roce (principalmente porque los 4 satélites giran sobre ejes lisos sin rodamientos). Lubricar bien recupera casi un 8 % de fuerza. |
| **3. ¿Alcanza el torque de los motores NEMA 17?** | **Sí, sobra con holgura.** Par de retención: **`11,2–12,5 N·m`**. En movimiento rápido (`F1.00`): **`2,04 N·m`** frente a `0,61 N·m` requeridos (`3,3×` margen). | **El cuello de botella NO son los motores**, sino (1) el vuelco de la base sin anclar, (2) el juego/desgaste de los dientes de plástico PLA y (3) el calor de los drivers A4988. |
| **4. ¿Por qué vuelca cerca de `500 g` y qué pasa con el eje Z?** | Base de **`327 × 177 mm`** cuyo borde delantero está a solo `56 mm` del eje Z. En el eje Z, todo indica un husillo de **`2 mm/vuelta`**. | Fijar la base a la mesa (o añadir `1,5 kg` de contrapeso atrás) duplica la estabilidad. El husillo `T8` es **autobloqueante**: el brazo de `2,374 kg` no se cae si cortas la luz. |

![Vista explotada general del SCARA DM-HC V1](../media/vistas_explotadas/01_v1_explosion_general_completa.png)

---

## 2. Transmisión de Hombro y Codo: Poleas GT2, Planetario 3D y Fuerza Real

### 2.1 Cómo multiplica la fuerza el sistema `35,637 : 1`

Tanto el hombro (`S`) como el codo (`E`) usan exactamente el mismo diseño de transmisión en **dos etapas**, multiplicando la fuerza del motor paso a paso NEMA 17 casi **36 veces** a cambio de reducir su velocidad:

1. **Primera etapa — Correa dentada GT2 (`7 : 1`):** El motor mueve un piñón de aluminio de **16 dientes** conectado mediante una correa GT2 de `6 mm` de ancho a una gran polea impresa en 3D de **112 dientes** (`Ø71,3 mm`).
   - En el **hombro**, la correa corre por **debajo** del carro Z (centros a `119,6 mm`, correa comercial cerrada de **`400 mm`** con 2 poleas lisas tensoras).
   - En el **codo**, el conjunto va **invertido**: la correa corre por **arriba** dentro del Brazo 1 (centros a `95,5 mm`, correa cerrada de **`340 mm`** con tensor simple).
2. **Segunda etapa — Reductor planetario impreso en 3D (`5,09 : 1`):** El eje de la polea de 112 dientes gira un engranaje central (**solar de `11` dientes**), que empuja **4 engranajes satélites de `17` dientes** dentro de una **corona fija de `45` dientes** (`Ø90 mm`). Para bajar peso en la punta, los satélites del codo son `2 mm` más delgados (`11 mm` frente a `13 mm` en el hombro).

![Detalle explotado de la transmisión hombro y codo 35,637:1](../media/vistas_explotadas/02_v1_explosion_reductor_planetario_y_poleas.png)

| Etapa de Transmisión | Componentes Principales | Reducción | Dato Clave para Armar / Mantener |
|---|---|---:|---|
| **Correa GT2 (Hombro)** | Piñón `16T` → Polea 3D `112T` + rodamiento `6302` | `7,00 : 1` | Correa cerrada **GT2 `400 mm`** (centros `119,6 mm`, `6,7` dientes en engrane) |
| **Correa GT2 (Codo)** | Piñón `16T` → Polea 3D `112T` + rodamiento `6002` | `7,00 : 1` | Correa cerrada **GT2 `340 mm`** (centros `95,5 mm`, `6,3` dientes en engrane) |
| **Planetario 3D (×2)** | Solar `11T` + `4×` Satélites `17T` + Corona `45T` + `6817` 3D + `6809` NSK | `5,09 : 1` | Sin rodamientos internos en satélites → **lubricar siempre con grasa PTFE/silicona** |
| **Total Combinado** | **Correa GT2 × Planetario 3D** | **`35,637 : 1`** | Coincide al 99,998 % con `GEAR_RATIO = 35.637` del firmware `SR-Code-V6.5` |

### 2.2 Eficiencia y Torque Disponible frente a la Demanda Real

En la práctica, al usar un motor **NEMA 17 (`0,45 N·m`)** alimentado con una fuente de **`12 V`** y drivers **A4988**:
- **Eficiencia real estimada `[SOLO CAD / CALCULADO]`:** Aprovecha cerca del **`77,7 %`** de la potencia si los engranajes están bien lubricados, y cae al **`70,1 %`** si trabajan en seco (un reductor equivalente en acero con rodamientos de agujas rondaría el `90 %`).
- **Por qué baja la fuerza al ir rápido:** Con solo `12 V`, cuando el motor gira a máxima velocidad (`600 RPM` en modo `F1.00`), la electricidad no alcanza a cargar al máximo las bobinas en cada paso. Por eso el torque útil en el brazo baja de **`7,89 N·m`** (lento, `F0.25`) a **`2,04 N·m`** (rápido, `F1.00`).
- **Veredicto:** Incluso en el peor escenario (máxima velocidad `F1.00`, brazo estirado y cargando **`800 g`**), el hombro solo necesita **`0,61 N·m`** y el motor sigue entregando **`2,04 N·m`** (más del triple de margen). **El límite del robot NO es falta de fuerza en los motores**, sino la estabilidad de la base sin atornillar, la holgura (*backlash*) del plástico 3D y la temperatura de los drivers A4988.

![Curva torque-velocidad y sensibilidad de eficiencia combinada GT2 + Planetario 3D](../media/diagramas/v1_torque_velocidad_eficiencia.png)

---

## 3. Eje Vertical Z (Husillo T8) y Estabilidad al Vuelco

### 3.1 El eje vertical Z y el hallazgo del husillo `2 mm/vuelta`

El motor del eje `Z` levanta toda la parte móvil del brazo (**`2,374 kg` pesados en balanza**) más la carga útil mediante un tornillo trapezoidal **`T8`** conectado directo `1:1` con un acople flexible y guiado por **10 ruedas V-Slot** sobre dos perfiles de aluminio `20×40 mm` de `500 mm`.

![Detalle explotado de columna eje Z y efector final con pinza paralela](../media/vistas_explotadas/03_v1_explosion_eje_z_y_efector_pinza.png)

> [!IMPORTANT]
> **Hallazgo clave sobre el paso del tornillo Z (`[SOLO CAD / CALCULADO]` — confirmar con regla):**
> Existía una duda histórica entre `200` y `400 pasos/mm` en el firmware (`RobotConfig.h`). Al cruzar el modelo 3D con la física del motor a `12 V`, aparecen **tres pistas convergentes** de que el husillo instalado avanza **`2 mm/vuelta`** (y no `1 mm/vuelta`):
> 1. En el archivo CAD la tuerca de bronce se llama literalmente **`Nut Lead Screw T8-Pitch2`**, y ya en el primer firmware histórico de nov 2025 se programó `STEPS_PER_MM_Z = 100.0 * MICROSTEPPING` (`200 pasos/rev ÷ 2 mm/rev = 100 pasos/mm` en paso completo).
> 2. Con `2 mm/vuelta` en medio paso (`400 microsteps/vuelta`), resultan exactamente los **`200 pasos/mm`** actuales de `RobotConfig.h`.
> 3. A `20 mm/s`, un tornillo de `1 mm/vuelta` obligaría al motor a girar a `1.200 RPM` (donde perdería pasos a `12 V`, factor de seguridad `0,70`), mientras que con `2 mm/vuelta` gira a `600 RPM` con **`2,4×` de margen**, `36,4 %` de eficiencia y **sigue siendo 100 % autobloqueante** (no se cae al apagar el robot).
> *Acción pendiente (`[PENDIENTE]`): medir con regla cuánto sube físicamente el carro entre `Z100` y `Z120`.*

### 3.2 Por qué la base sin atornillar vuelca cerca de `500 g` (y cómo resolverlo)

La base inferior (`Bottom Lid`) mide **`327 × 177 mm`**, pero la columna está muy cerca del frente: el borde delantero de apoyo queda a solo **`56 mm`** del eje vertical del tornillo Z.
- Con el brazo extendido al máximo (`375 mm`), el propio peso de los brazos (`2,374 kg`) ya hace palanca hacia adelante (`2,39 N·m`).
- Al agregar **`500 g`** en la pinza, el empuje hacia adelante sube a **`4,35 N·m`**, igualando justo el contrapeso de la base, la columna y la fuente trasera (`~2,7 kg` estimados).
- **Solución práctica inmediata:** Atornillar o prensar la base a la mesa (o colocar **`+1,5 kg`** de lastre en la parte trasera) duplica el margen de estabilidad y permite probar cargas de hasta `800 g` sin riesgo de vuelco.

![Geometría de poleas GT2 a escala y curva de vuelco estático sin anclar](../media/diagramas/v1_geometria_poleas_y_vuelco.png)
*Izquierda: escala exacta de las dos etapas de correa GT2 (Hombro `400 mm` vs. Codo `340 mm`). Derecha: momento volcador al extender el brazo frente al límite físico observado de `~500 g` sin anclar.*

---

## 4. Sección de Ingeniería y Cálculos Matemáticos (Anexo Técnico)

> *Esta sección reúne las medidas B-Rep exactas, ecuaciones analíticas y tablas completas para revisión de ingeniería. Puedes desplegar cada bloque según lo que necesites auditar.*

<details>
<summary><strong>4.1 Geometría B-Rep exacta de poleas GT2 (16T → 112T) y correas cerradas</strong></summary>

Extraído de caras cilíndricas exactas de `cad/step/Scara_DM-HC_V1.step` vía OpenCASCADE (`OCP`), paso GT2 $p = 2{,}0\text{ mm}$, ancho $6\text{ mm}$:

| Parámetro de Polea | Piñón Motor (`GT2 16T`) | Polea Conducida (`Part16` / `Part16_CPY`) | Verificación CAD |
|---|---:|---:|---|
| Dientes ($Z$) | `16 T` | **`112 T`** | $112 / 16 = \mathbf{7{,}000 : 1}$ |
| Diámetro de paso ($D_p = Zp/\pi$) | `10,186 mm` | **`71,301 mm`** | Fondo ranura `70,794 mm` $+ 0{,}508\text{ mm}$ (PLD) = `71,302 mm` |
| Diámetro exterior brida / altura | `Ø13,8 × 15,0 mm` | `Ø74,33 × 39,0 mm` | Eje motor `Ø5 mm` / rodamientos `6302` (`S`) y `6002` (`E`) |

| Etapa GT2 | Centros $C$ (STEP) | $L_{\text{abierta}}$ → Correa Comercial | Holgura tensor (*idlers*) | Abrazo `16T` (dientes en engrane) |
|---|---:|---|---:|---:|
| **Hombro (`S`)** | `119,60 mm` | `375,01 mm` → **GT2 `400 mm` (`200T`)** | `+24,99 mm` | `150,4°` (**`6,68 T`** ≥ 6) |
| **Codo (`E`)** | `95,46 mm` | `328,71 mm` → **GT2 `340 mm` (`170T`)** | `+11,29 mm` | `142,7°` (**`6,34 T`** ≥ 6) |

Fórmula empleada para longitud de correa abierta:
$$L_{\text{abierta}} = 2C + \frac{\pi}{2}(D_{p2} + D_{p1}) + \frac{(D_{p2} - D_{p1})^2}{4C}$$

</details>

<details>
<summary><strong>4.2 Geometría del planetario 3D y modelo analítico de eficiencia (Merritt / Dudley)</strong></summary>

- **Parámetros CAD (`m = 1,5 mm`, radio orbital `21,0 mm`):** Corona fija $Z_R = 45$ (`Ø90 × 31 mm`), 4 satélites $Z_P = 17$ (ancho `13 mm` en hombro / `11 mm` en codo, sobre pasadores lisos sin rodamientos internos), solar $Z_S = Z_R - 2 Z_P = 11$ (`Ø19,7 mm`). Condición simétrica de 4 satélites: $(45 + 11)/4 = 14 \in \mathbb{Z}$.
- **Relación exacta:** $i_{\text{plan}} = 1 + \frac{45}{11} = 5{,}0909:1 \;\Rightarrow\; i_{\text{total}} = 7{,}0 \times \frac{56}{11} = \mathbf{35{,}6364:1}$ (`35.637` en firmware).
- **Ecuaciones de pérdida por etapa (corona fija, potencia de engrane relativa $P_{\text{rel}} = Z_R/(Z_R+Z_S) = 80{,}36\,\%$):**
  $$\delta_{sp} = \pi\mu\left(\frac{1}{Z_S} + \frac{1}{Z_P}\right), \qquad \delta_{pr} = \pi\mu\left(\frac{1}{Z_P} - \frac{1}{Z_R}\right), \qquad \delta_{\text{pin}} = 2\mu\frac{r_{\text{pin}}}{r_p} \approx 0{,}314\,\mu$$
  $$\eta_{\text{mesh}} = (1-\delta_{sp})(1-\delta_{pr})(1-\delta_{\text{pin}}), \qquad \eta_{\text{plan}} = \frac{1 + \frac{Z_R}{Z_S}\eta_{\text{mesh}}}{1 + \frac{Z_R}{Z_S}}\cdot\bigl(1 - (0{,}03 + 0{,}10\mu)\bigr)$$

| Escenario Operativo (`[SOLO CAD / CALCULADO]`) | $\mu$ | $\eta_{\text{GT2}}$ | $\eta_{\text{plan}}$ | **$\eta_{\text{total}}$** |
|---|---:|---:|---:|---:|
| Referencia acero mecanizado + rod. agujas | `0,06` | `94,0 %` | `96,2 %` | `90,4 %` |
| PLA-CF / PLA recién lubricado óptimo | `0,10` | `94,0 %` | `89,2 %` | `83,9 %` |
| **PLA-CF lubricado nominal (PTFE / silicona)** | **`0,14`** | **`90,0 %`** | **`86,3 %`** | **`77,7 %`** |
| **PLA seco / rugosidad FDM** | **`0,26`** | **`90,0 %`** | **`77,9 %`** | **`70,1 %`** *(correa 88 %: `68,5 %`)* |

</details>

<details>
<summary><strong>4.3 Curva torque–velocidad NEMA 17 (12 V / A4988) y demanda dinámica Euler–Lagrange</strong></summary>

Motor observado **`17HS15-1504S-X1`**: $T_{\text{hold}} = 0{,}45\text{ N}\cdot\text{m}$, $I_{\text{nom}} = 1{,}5\text{ A}$, $R = 2{,}3\,\Omega$, $L = 4{,}4\text{ mH}$, $V_{\text{bus}} = 12\text{ V}$ (caída MOSFET `~1,2 V`, impedancia de fase $Z = \sqrt{R^2 + (\omega_e L)^2}$).

| Régimen (`SR-Code-V6.5`) | Velocidad (Motor / Eje) | Salida Ideal ($\eta=100\%$) | **Salida `1,5 A` Lubricado** | **Salida `1,1 A` A4988** |
|---|---:|---:|---:|---:|
| Estático (*Holding*) | `0 RPM` / `0 °/s` | `16,04 N·m` | **`12,45 N·m`** *(seco `11,24`)* | `9,13 N·m` |
| `F0.25` (`1.000 pasos/s`) | `150 RPM` / `25,3 °/s` | `10,16 N·m` | **`7,89 N·m`** | `5,78 N·m` |
| `F0.50` (`2.000 pasos/s`) | `300 RPM` / `50,5 °/s` | `8,06 N·m` | **`6,26 N·m`** | `4,65 N·m` |
| `F1.00` (`4.000 pasos/s`) | `600 RPM` / `101,0 °/s` | `2,63 N·m` | **`2,04 N·m`** | **`2,04 N·m`** |

**Demanda dinámica Euler–Lagrange** (`101 °/s`, `101 °/s²`, brazo totalmente extendido, con masas reales `m1 = 0,884`, `m2 = 0,328`, `m_g = 0,180 kg`, inercias SI de Inventor y fricción articular conservadora `0,25 / 0,18 N·m`):

| Carga Útil | Inercia máx. $J_1$ / $J_2$ | Demanda Est. $\tau_{J1}$ / $\tau_{J2}$ | FS @ `F0.50` (`4,65 N·m`) | FS @ `F1.00` (`2,04 N·m`) |
|---:|---:|---:|---:|---:|
| `0,0 kg` | `0,0587` / `0,0091 kg·m²` | `0,37` / `0,21 N·m` | **`12,6×`** | **`5,5×`** |
| `0,5 kg` | `0,1290` / `0,0281 kg·m²` | `0,52` / `0,27 N·m` | **`9,0×`** | **`3,9×`** |
| `0,8 kg` | `0,1712` / `0,0395 kg·m²` | `0,61` / `0,31 N·m` | **`7,6×`** | **`3,3×`** |

</details>

<details>
<summary><strong>4.4 Mecánica del husillo trapezoidal T8 (eficiencia, autobloqueo y torque Z)</strong></summary>

Masa móvil elevada $m_Z = 2{,}374\text{ kg}$ + carga `0,8 kg` + aceleración `15 mm/s²` + fricción de 10 ruedas V-slot (`~4 N`) $\Rightarrow F_{\text{tot}} = 35{,}18\text{ N}$. Rosca trapezoidal `30°`, $d_m = 7\text{ mm}$, $\mu = 0{,}15 \Rightarrow \rho' = \arctan(\mu / \cos 15°) = 8{,}83°$.

$$\lambda = \arctan\!\left(\frac{\text{avance}}{\pi d_m}\right), \qquad \eta_Z = \frac{\tan\lambda}{\tan(\lambda + \rho')}, \qquad T_{\text{subir}} = \frac{F_{\text{tot}}\cdot \text{avance}}{2\pi\,\eta_Z}$$

| Escenario T8 (`35,2 N`) | Hélice $\lambda$ / $\eta_Z$ (Autobloq.) | RPM @ `20 mm/s` | Torque Req. vs. Disp. (`12 V`) | Factor Seguridad |
|---|---:|---:|---:|---:|
| Avance `1 mm/vuelta` | `2,6°` / `22,5 %` (Sí) | `1.200 RPM` | `0,0249` vs. `0,017 N·m` | **`0,70×` (Stall)** |
| **Avance `2 mm/vuelta`** | **`5,2°` / `36,4 %` (Sí)** | **`600 RPM`** | **`0,0308` vs. `0,074 N·m`** | **`2,40×` (Holgado)** |

</details>

<details>
<summary><strong>4.5 Ecuaciones de equilibrio al vuelco estático (huella Bottom Lid)</strong></summary>

- Huella CAD `Bottom Lid`: `327,1 × 176,8 mm` (`X ∈ [-58,0, +269,1] mm`, borde frontal de pivoteo en `X_tip = -58,0 mm`).
- Centro de masa móvil extendido (`2,374 kg`): `X_D = -160,5 mm` → brazo de palanca `102,5 mm` delante del borde frontal:
  $$M_{\text{brazo}} = 2{,}374 \times 9{,}81 \times 0{,}1025 = \mathbf{2{,}39\text{ N}\cdot\text{m}}$$
- Carga de `500 g` en TCP extendido (`X = -458 mm` → palanca `400 mm`):
  $$M_{500\text{ g}} = 0{,}500 \times 9{,}81 \times 0{,}400 = \mathbf{1{,}96\text{ N}\cdot\text{m}} \quad \Longrightarrow \quad M_{\text{total}} = \mathbf{4{,}35\text{ N}\cdot\text{m}}$$
- Masa fija implícita de base + columna + perfiles `2040` + PSU trasera (`X ≈ +105 mm`, palanca estabilizadora `~163 mm`):
  $$m_{\text{base,eq}} \approx \frac{4{,}35}{9{,}81 \times 0{,}163} \approx \mathbf{2{,}72\text{ kg}}$$

</details>

<details>
<summary><strong>4.6 Reproducibilidad y archivos fuente</strong></summary>

Ejecuta el script auditable para regenerar el JSON de métricas y las dos gráficas de ingeniería:
```powershell
uv run --with numpy --with matplotlib python analysis/calc_02_v1_torque_eficiencia_poleas.py
```
- **Script:** [`analysis/calc_02_v1_torque_eficiencia_poleas.py`](../analysis/calc_02_v1_torque_eficiencia_poleas.py)
- **Resultados JSON:** [`analysis/res_02_v1_torque_eficiencia_poleas.json`](../analysis/res_02_v1_torque_eficiencia_poleas.json)
- **Gráficas generadas:** [`media/diagramas/v1_torque_velocidad_eficiencia.png`](../media/diagramas/v1_torque_velocidad_eficiencia.png) y [`media/diagramas/v1_geometria_poleas_y_vuelco.png`](../media/diagramas/v1_geometria_poleas_y_vuelco.png)

</details>
