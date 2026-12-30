# Auditoría de BOM, Materiales y Tornillería — SCARA DM-HC V1

Este documento consolida la **Lista de Materiales (BOM) real del SCARA DM-HC V1 construido**, su contraste histórico frente a la **lista de compra original planificada (`$228.179 CLP`)**, el **desglose exacto de las 235 instancias extraídas directamente desde `Scara_DM-HC_V1.step`** (incluyendo los **171 tornillos `DIN 7985 (H)` en 20 medidas**) y la **verificación mecánica de la relación de reducción `35,637:1`**.

> Los archivos estructurados descargables están disponibles en [`../bom/`](../bom/):
> - [`bom/BOM_SCARA_V1_Construido.csv`](../bom/BOM_SCARA_V1_Construido.csv)
> - [`bom/BOM_SCARA_V1_Tornilleria_STEP.csv`](../bom/BOM_SCARA_V1_Tornilleria_STEP.csv)
> - [`bom/BOM_SCARA_V1_Original_Planificado.csv`](../bom/BOM_SCARA_V1_Original_Planificado.csv)
> - [`bom/Lista_de_materiales_Scara_Original_V1.xlsx`](../bom/Lista_de_materiales_Scara_Original_V1.xlsx)

---

## 1. BOM Consolidado del SCARA DM-HC V1 Físico Construido

### 1.1 Electrónica, Control y Actuadores (`[VALIDADO FÍSICAMENTE]`)

| Componente | Especificación / Modelo | Cant. | Masa medida / ref. | Notas de verificación |
|---|---|---:|---|---|
| **Placa de control** | Arduino Mega 2560 | 1 | — | Comunicación USB Serial `115.200 baud`, firmware `SR-Code-V6.5` |
| **Shield de potencia** | RAMPS 1.5 | 1 | — | 1 jumper visible por driver (`MS1/MS2/MS3` sin verificación física directa) |
| **Drivers paso a paso** | A4988 (resistencias *sense* `R100`) | 3 | — | Lazo abierto en ejes X (`S`), Y (`E`) y Z (`Z`); `Vref` pendiente de medir |
| **Fuente de poder** | Fuente conmutada `12 V DC / 300 W` | 1 | — | Reportada por el equipo; placa de características sin foto dedicada |
| **Conector AC con fusible** | IEC C14 c/ switch (`AC-08` / `AC-14-F18`) | 1 | — | Integrado en base CAD y prototipo |
| **Motores paso a paso** | StepperOnline NEMA 17 (`17HS15-1504S-X1` observado) | 3 | **`287 g`** c/u *(medido 1 u.)* | Ficha `17HS15-1504S-X1`: `1,8°/paso`, `1,5 A/fase`, `0,45 N·m` retención, $J_r = 5{,}4\times 10^{-6}\text{ kg}\cdot\text{m}^2$. *(No todos los ejes tienen etiqueta legible confirmada.)* |
| **Servomotores RC** | Tipo `MG996R` / `MG995` (muñeca `W` + pinza `C`) | 2 | **`38 g`** c/u *(medido 1 u.)* | Los `55 g` de ficha técnica original quedaron **obsoletos** tras pesaje real de `38 g`. |
| **Finales de carrera** | Interruptor mecánico con palanca (`MakerBot_Endstop`) | 3 | — | `INPUT_PULLUP` activo `LOW` en pines `D3` (`S`), `D14` (`E`), `D18` (`Z`) |

### 1.2 Estructura Mecánica, Transmisión y Rodamientos

| Componente | Especificación | Cant. | Masa / Densidad CAD | Estado |
|---|---|---:|---|---|
| **Perfiles estructurales** | Aluminio `20×40 mm` T-slot / V-slot (`500–750 mm`) | 2 | — | `[VALIDADO FÍSICAMENTE]` |
| **Ruedas V-slot** | Ruedas comerciales POM/nylon con rodamientos | 10 | `~17,46 g` eq. *(absorbe 131 g herrajes)* | `[VALIDADO FÍSICAMENTE]` *(10 en STEP)* |
| **Husillo vertical Z** | Husillo trapezoidal `T8 × 500 mm` | 1 | Fijo en columna | `[VALIDADO FÍSICAMENTE]` *(avance declarado `1 mm/vuelta`)* |
| **Tuerca de husillo Z** | Tuerca de bronce `T8` (`Nut Lead Screw T8-Pitch2`) | 1 | `13,57 g` est. (`8,8 g/cm³`) | `[VALIDADO FÍSICAMENTE]` |
| **Barra guía acero** | Barra cilíndrica acero `Ø12 mm` (`Steel rod 12mm_MIR`) | 1 | — | `[SOLO CAD]` / físico en columna |
| **Acople motor–husillo Z** | Acople directo `1:1` (`Flexible_coupling_for_3d_print`) | 1 | — | `[VALIDADO FÍSICAMENTE]` |
| **Correas dentadas GT2** | GT2 cerradas ancho `6 mm`: `400 mm` (`×2`) y `340 mm` (`×2`) | 4 | — | `[VALIDADO FÍSICAMENTE]` / BOM original |
| **Poleas dentadas GT2** | Polea aluminio `GT2 16T` eje `5 mm` | 2 | `3,32 g` est. (`2,7 g/cm³`) | `[VALIDADO FÍSICAMENTE]` |
| **Poleas lisas (idlers)** | Polea sin dientes eje `5 mm`, ancho `6 mm` | 4 | — | BOM original |
| **Rodamiento `6809-2RS`** | NSK `6809-2RS` (`45 × 58 × 7 mm`) | 2 | — | `[VALIDADO FÍSICAMENTE]` |
| **Rodamiento `6302-2RS`** | Koyo `6302-2RSC3` (`15 × 42 × 13 mm`, acero) | 1 *(2 en BOM)* | `82,82 g` est. (`7,85 g/cm³`) | `[VALIDADO FÍSICAMENTE]` |
| **Rodamiento `6002`** | Rodamiento rígido `6002` (`15 × 32 × 9 mm`) | 1 | — | `[SOLO CAD]` *(en STEP)* |
| **Rodamiento `6817` (3D)** | `85 × 110 × 13 mm` **impreso en 3D (PLA)** | 2 | `36,93 g` est. (`1,0 g/cm³`) | `[VALIDADO FÍSICAMENTE]` *(sustituyó al comercial)* |
| **Insertos roscados** | Kit `330` tuercas moleteadas termofijables de latón | 1 kit | — | `[VALIDADO FÍSICAMENTE]` |
| **Golillas de ajuste** | Kit golillas metálicas `0,1 mm` (*shims*) | 1 kit | — | BOM original |

### 1.3 Piezas Impresas en 3D (11 estructurales + 16 de reductores planetarios)

| Subconjunto | Piezas en `Scara_DM-HC_V1.step` | Material físico | Masa medida por grupo (`[VALIDADO FÍSICAMENTE]`) |
|---|---|---|---|
| **Base y columna fija** | `Base-new:1 3D` (1), `Bottom Lid:1 3D` (1), `Top lid:1 3D` (1) | PLA básico | No incluida en los `2.374 g` móviles |
| **Carro móvil Z + planetario hombro** | `Shoulder:1 3D` (1) + etapa planetaria hombro (`Ring 45t`, `Sun Gear`, `4× Planet 17t`, `Carrier`, `Part16`) | PLA-CF (hombro) / PLA | **`982 g`** *(derivado `D − C`; incl. ruedas, motor hombro y herrajes)* |
| **Primer brazo + planetario codo** | `Brazo:1 3D` (1), `Cover Arm1:1 3D` (1) + etapa planetaria codo (8 piezas) | PLA-CF | **`884 g`** *(derivado `C − B`; incl. motor codo, rodamientos y herrajes)* |
| **Segundo brazo (antebrazo)** | `Brazo2 3D` / `Brazo1_CPY` (1), `CoverArm2:1 3D` (1) | PLA-CF | **`328 g`** *(derivado `B − A`)* |
| **Efector final y pinza** | `Extremo Efector:1 3D` (1), `grbk` (1) | PLA básico | **`180 g`** *(Grupo A; incl. 2 servos de `38 g` + `104 g` estructura/mecanismo)* |

### 1.4 Verificación Matemática de la Relación de Transmisión `35,637 : 1`

Directamente desde las piezas del ensamblaje STEP (`Ring 45t` y `4× Planet 17t` por cada etapa planetaria):
- Corona fija: $Z_R = 45$ dientes.
- 4 satélites (planetas): $Z_P = 17$ dientes cada uno.
- Engranaje solar implícito por condición de coaxialidad:
  $$Z_S = Z_R - 2 Z_P = 45 - 2(17) = 11 \text{ dientes}$$
- Relación de reducción de la etapa planetaria (entrada por solar, salida por portasatélites `Carrier`, corona fija):
  $$i_{\text{planetario}} = 1 + \frac{Z_R}{Z_S} = 1 + \frac{45}{11} = \frac{56}{11} \approx 5{,}0909 : 1$$
- Multiplicado por la etapa previa de correa dentada GT2 (`7,0 : 1` documentada en la ingeniería básica V1):
  $$i_{\text{total}} = 7{,}0 \times \frac{56}{11} = \frac{392}{11} = 35{,}63636\ldots \approx \mathbf{35{,}637 : 1}$$
Esto coincide exactamente hasta la cuarta cifra significativa con la constante `const float GEAR_RATIO = 35.637;` declarada en `RobotConfig.h`. *(Nota epistémica: verificación analítica CAD–firmware; falta medición metrológica directa de juego/eficiencia en banco físico.)*

---

## 2. Inventario Exhaustivo de Tornillería Extraído del CAD STEP (`171` Tornillos)

Al analizar todos los registros `NEXT_ASSEMBLY_USAGE_OCCURRENCE` del archivo maestro [`cad/step/Scara_DM-HC_V1.step`](../cad/step/Scara_DM-HC_V1.step) (`235` instancias totales), se contabilizaron exactamente **`171` tornillos máquina de cabeza alomada Phillips norma `DIN 7985 (H)`** distribuidos en **`20` medidas distintas**:

| Norma y Medida (`Scara_DM-HC_V1.step`) | Diámetro | Longitud (mm) | Cantidad CAD | Subtotal por diámetro |
|---|---|---:|---:|---:|
| `DIN 7985 (H) M2x5-H` | **M2** | 5 | 2 | **2** |
| `DIN 7985 (H) M2.5x5-H` | **M2.5** | 5 | 6 | |
| `DIN 7985 (H) M2.5x6-H` | **M2.5** | 6 | 5 | |
| `DIN 7985 (H) M2.5x8-H` | **M2.5** | 8 | 8 | |
| `DIN 7985 (H) M2.5x10-H` | **M2.5** | 10 | 2 | |
| `DIN 7985 (H) M2.5x20-H` | **M2.5** | 20 | 8 | |
| `DIN 7985 (H) M2.5x22-H` | **M2.5** | 22 | 4 | |
| `DIN 7985 (H) M2.5x28-H` | **M2.5** | 28 | 6 | **39** |
| `DIN 7985 (H) M3x8-H` | **M3** | 8 | 4 | |
| `DIN 7985 (H) M3x10-H` | **M3** | 10 | 4 | **8** |
| `DIN 7985 (H) M3.5x6-H` | **M3.5** | 6 | 8 | |
| `DIN 7985 (H) M3.5x8-H` | **M3.5** | 8 | 7 | |
| `DIN 7985 (H) M3.5x10-H` | **M3.5** | 10 | 32 | |
| `DIN 7985 (H) M3.5x12-H` | **M3.5** | 12 | 6 | |
| `DIN 7985 (H) M3.5x14-H` | **M3.5** | 14 | 12 | |
| `DIN 7985 (H) M3.5x35-H` | **M3.5** | 35 | 39 | **104** |
| `DIN 7985 (H) M4x18-H` | **M4** | 18 | 6 | |
| `DIN 7985 (H) M4x25-H` | **M4** | 25 | 6 | |
| `DIN 7985 (H) M4x28-H` | **M4** | 28 | 2 | **14** |
| `DIN 7985 (H) M5x8-H` | **M5** | 8 | 4 | **4** |
| **TOTAL TORNILLERÍA CAD STEP** | **M2 – M5** | **5 – 35 mm** | **171** | **171** |

> [!NOTE]
> **Aclaración epistémica importante (CAD Content Center vs. montaje físico):**
> 1. La tabla anterior refleja el conteo exacto automatizado desde `Scara_DM-HC_V1.step` (`[SOLO CAD / CALCULADO]`).
> 2. En el montaje físico en taller se utilizó un **kit surtido métrico estándar (`M2/M2.5/M3/M4/M5`)** junto con el **kit de `330` insertos roscados termofijables de latón** y **golillas `0,1 mm`**. Las `104` instancias modeladas como `M3.5` en Autodesk Inventor Content Center corresponden a fijaciones de carcasas, reductores planetarios y tapas que, al replicar el robot con ferretería comercial estándar en Chile/Latinoamérica, suelen estandarizarse a **`M3`** (o **`M4`** según diámetro de inserto) ajustando el diámetro del alojamiento si fuese necesario.
> 3. Además, los motores NEMA 17 utilizan 4 tornillos **`M3`** en su brida estándar (`31 × 31 mm`) y el montaje sobre perfiles `20×40` emplea tuercas **T-Slot serie 20 (`M3`/`M4`/`M5`)**.

---

## 3. Comparativa: BOM Original Planificado vs. V1 Físico Construido

La lista histórica [`Lista_de_materiales_Scara_Original_V1.xlsx`](../bom/Lista_de_materiales_Scara_Original_V1.xlsx) sumaba **`$228.179 CLP`** (sin incluir NEMA 17, servos, fuente ni filamento ya disponibles en taller). Durante la construcción física del V1 se realizaron **dos cambios de ingeniería clave** para reducir costo, simplificar el control en tiempo real y superar falta de stock:

| Elemento | BOM Original Planificado (`$228.179 CLP`) | V1 Físico Real Construido | Motivo técnico del cambio |
|---|---|---|---|
| **Controlador y drivers** | Raspberry Pi 4 Model B (`$74.990`) + 2× Adafruit DC & Stepper HAT (`$42.858`) = **`$117.848 CLP`** | **Arduino Mega 2560 + RAMPS 1.5 + 3× A4988** | Eliminó cuello de botella I2C de los HATs Adafruit, permitió rampas determinísticas en C++ con `AccelStepper` y redujo drásticamente el costo de electrónica. |
| **Rodamiento `6817` (`85×110×13 mm`)** | 2× rodamiento comercial AliExpress (`$32.068 CLP`) | **2× rodamiento `6817` impreso en 3D (PLA)** | Falta de disponibilidad local inmediata y reducción de masa en los brazos (de `99,7 g` aluminio CAD / mayor en acero a `~36,9 g` impreso). |
| **Ahorro / costo FAB histórico** | `$228.179 CLP` (cotización base original) | **`~$203.301 CLP`** *(referencia FAB ago 2025)* | Plataforma educativa abierta de bajo costo completamente replicable en impresora FDM doméstica. |
