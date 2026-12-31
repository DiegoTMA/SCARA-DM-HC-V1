# Lista de Materiales (BOM) y Tornillería — SCARA DM-HC V1

[← Volver al README](../README.md) · [Manual de Ensamblaje](MANUAL_COMPLETO_SCARA_V1.md) · [Análisis Mecánico y Poleas](ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md)

Este documento reúne la **Lista de Materiales (`BOM`, *Bill of Materials*) real del SCARA DM-HC V1 construido**, el detalle práctico de compra de tornillos e insertos, y la comparativa histórica frente al presupuesto original (`$228.179 CLP`).

> **Archivos descargables (`CSV` / `Excel`):**
> - [`bom/BOM_SCARA_V1_Construido.csv`](../bom/BOM_SCARA_V1_Construido.csv) — Lista consolidada del robot real.
> - [`bom/BOM_SCARA_V1_Tornilleria_STEP.csv`](../bom/BOM_SCARA_V1_Tornilleria_STEP.csv) — Conteo exacto desde el modelo 3D (`171` tornillos + `64` piezas).
> - [`bom/BOM_SCARA_V1_Original_Planificado.csv`](../bom/BOM_SCARA_V1_Original_Planificado.csv) y [`bom/Lista_de_materiales_Scara_Original_V1.xlsx`](../bom/Lista_de_materiales_Scara_Original_V1.xlsx) — Cotización inicial de referencia.

---

## 1. Materiales del SCARA DM-HC V1 Construido

### 1.1 Electrónica, Control y Motores (`[VALIDADO FÍSICAMENTE]`)

| Componente | Modelo / Especificación | Cant. | Notas prácticas |
|---|---|---:|---|
| **Controlador** | Arduino Mega 2560 | 1 | Conexión USB `115.200 baud`, corre firmware `SR-Code-V6.5` |
| **Placa de potencia** | Shield **RAMPS 1.5** | 1 | Conecta drivers, finales de carrera y servos sin soldar |
| **Drivers de motor** | **A4988** (resistencias `R100`) | 3 | Para ejes Hombro (`X`), Codo (`Y`) y Altura (`Z`); usar disipadores |
| **Fuente de poder** | Conmutada **`12 V DC / 300 W`** | 1 | Instalada dentro de la base trasera |
| **Enchufe AC** | Zócalo IEC C14 con fusible e interruptor (`AC-08`) | 1 | Corte general de energía en la base |
| **Motores paso a paso** | NEMA 17 (`17HS15-1504S-X1` observado) | 3 | **`287 g`** medidos c/u · `1,8°/paso`, `1,5 A/fase`, `0,45 N·m` |
| **Servomotores RC** | Tipo `MG996R` / `MG995` (muñeca y pinza) | 2 | **`38 g`** medidos c/u *(más livianos que los `55 g` de ficha genérica)* |
| **Finales de carrera** | Interruptor mecánico con palanca (*endstop*) | 3 | Uno por eje (`Z`, `S`, `E`) para el punto cero (*Homing*) |

### 1.2 Estructura Mecánica, Correas y Rodamientos

*(Nota: la sigla `-2RS` en rodamientos significa sellado con goma por ambos lados para retener grasa y bloquear polvo.)*

| Componente | Especificación | Cant. | Estado |
|---|---|---:|---|
| **Perfiles de columna** | Aluminio `20×40 mm` V-Slot (`500 mm`) | 2 | `[VALIDADO FÍSICAMENTE]` |
| **Ruedas de guía Z** | Ruedas comerciales V-Slot (`Ø24 mm`) con rodamiento | 10 | `[VALIDADO FÍSICAMENTE]` |
| **Tornillo vertical Z** | Husillo trapezoidal `T8 × 500 mm` + tuerca de bronce `T8-Pitch2` | 1 juego | `[VALIDADO FÍSICAMENTE]` |
| **Barra guía auxiliar** | Varilla cilíndrica de acero `Ø12 mm` | 1 | `[SOLO CAD]` / físico en columna |
| **Acople motor Z** | Acople directo `1:1` (`5 mm → 8 mm`; impreso en V1, recomendado metálico) | 1 | `[VALIDADO FÍSICAMENTE]` |
| **Correas dentadas GT2** | Ancho `6 mm` cerradas: **`400 mm`** (hombro) y **`340 mm`** (codo) *(+ repuestos)* | 2 *(4 BOM)* | `[VALIDADO FÍSICAMENTE]` |
| **Poleas dentadas GT2** | Piñón de aluminio `16` dientes, eje `5 mm` | 2 | `[VALIDADO FÍSICAMENTE]` |
| **Poleas tensoras (*idlers*)** | Polea lisa sin dientes, eje `5 mm`, ancho `6 mm` | 4 | `[VALIDADO FÍSICAMENTE]` |
| **Rodamiento `6809-2RS`** | NSK `45 × 58 × 7 mm` (salida de ambos reductores) | 2 | `[VALIDADO FÍSICAMENTE]` |
| **Rodamiento `6302-2RS`** | Koyo `15 × 42 × 13 mm` (eje polea hombro) | 1 *(2 BOM)* | `[VALIDADO FÍSICAMENTE]` |
| **Rodamiento `6002`** | `15 × 32 × 9 mm` (eje polea codo en CAD) | 1 | `[SOLO CAD]` |
| **Rodamiento `6817` (3D)** | `85 × 110 × 13 mm` **impreso en 3D (PLA)** | 2 | `[VALIDADO FÍSICAMENTE]` |
| **Insertos roscados** | Kit de `330` tuercas termofijables de latón | 1 kit | `[VALIDADO FÍSICAMENTE]` |
| **Arandelas de ajuste** | Kit de golillas metálicas ultrafinas `0,1 mm` (*shims*) | 1 kit | `[VALIDADO FÍSICAMENTE]` |

### 1.3 Piezas Impresas en 3D y Pesos Reales de Referencia

| Subconjunto | Piezas 3D Principales | Material | Masa Física Medida (`[VALIDADO FÍSICAMENTE]`) |
|---|---|---|---|
| **Base y columna fija** | `Base-new`, `Bottom Lid`, `Top lid` | PLA estándar | Fija en mesa *(no va sobre el tornillo Z)* |
| **Carro Z + reductor hombro** | `Shoulder` + 8 piezas planetario hombro | PLA-CF / PLA | **`982 g`** *(con ruedas y motor hombro)* |
| **Brazo 1 + reductor codo** | `Brazo`, `Cover Arm1` + 8 piezas planetario codo | PLA-CF | **`884 g`** *(con motor codo y rodamientos)* |
| **Brazo 2 (antebrazo)** | `Brazo1_CPY`, `CoverArm2` | PLA-CF | **`328 g`** |
| **Muñeca y pinza paralela** | `Extremo Efector`, `grbk` (pinza) | PLA estándar | **`180 g`** *(incluye los 2 servos de `38 g`)* |
| **Total móvil sobre eje Z** | **Todo lo que sube y baja el tornillo T8** | — | **`2.374 g` (`2,374 kg`)** |

### 1.4 Resumen de Transmisión (`35,637 : 1`)
- Hombro y codo usan la misma combinación de **correa GT2 (`16T → 112T`, relación `7:1`)** más un **reductor planetario 3D (`45T / 4×17T / 11T`, relación `5,09:1`)**, dando una relación total exacta de **`35,637 : 1`** (`[SOLO CAD / CALCULADO]`).
- Para ver las distancias entre centros (`119,6` y `95,5 mm`), eficiencia (`70–78 %`), torque real y las vistas explotadas de cada pieza, consulta [`ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md`](ANALISIS_MECANICO_TORQUE_EFICIENCIA_POLEAS_V1.md).

---

## 2. Tornillería: Qué Comprar vs. Conteo Exacto del Plano 3D

> [!TIP]
> **Consejo práctico antes de comprar tornillos:**
> En el modelo CAD (`Scara_DM-HC_V1.step`) se contabilizan **`171` tornillos cabeza redonda Phillips (`DIN 7985`)**, de los cuales `104` aparecen como medida `M3.5` (un estándar poco común en ferreterías de Chile/Latinoamérica).
> **En el montaje físico del taller se usó un kit surtido métrico estándar (`M2 / M2.5 / M3 / M4 / M5`) junto con insertos de latón y tuercas T-Slot para los perfiles `20×40`.** Si vas a replicar el robot, compra tornillería **`M3` y `M4`** estándar en lugar de buscar `M3.5` y ajusta el diámetro del inserto cuando sea necesario.

*(Nota de nomenclatura: `M3×10` significa tornillo métrico de `3 mm` de grosor por `10 mm` de largo.)*

<details>
<summary><strong>Ver desglose exacto de los 171 tornillos DIN 7985 extraídos del archivo CAD STEP (20 medidas)</strong></summary>

| Medida en `Scara_DM-HC_V1.step` (`[SOLO CAD]`) | Diámetro | Largo (mm) | Cant. CAD | Subtotal |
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
| **TOTAL MODELADO EN CAD** | **M2 – M5** | **5 – 35 mm** | **171** | **171** |

</details>

---

## 3. Cambios Respecto al Presupuesto Original (`$228.179 CLP`)

La cotización inicial ([`Lista_de_materiales_Scara_Original_V1.xlsx`](../bom/Lista_de_materiales_Scara_Original_V1.xlsx)) sumaba **`$228.179 CLP`** (sin contar motores, servos, fuente ni filamento ya presentes en taller). Al construir el V1 físico se aplicaron **dos mejoras clave** que bajaron el costo a **`~$203.301 CLP`** (estimación de materiales construidos, ago 2025):

| Elemento | Diseño Original Planificado | V1 Físico Real Construido | Por qué se cambió |
|---|---|---|---|
| **Electrónica de control** | Raspberry Pi 4 (`$74.990`) + 2× placas Adafruit HAT (`$42.858`) | **Arduino Mega 2560 + RAMPS 1.5 + 3× A4988** | Movimientos mucho más fluidos y precisos en tiempo real, sin cuello de botella de comunicación y a una fracción del costo. |
| **Rodamiento `6817` (`Ø110 mm`)** | 2× rodamientos metálicos importados (`$32.068`) | **2× rodamientos `6817` impresos en 3D (PLA)** | Evitó esperas de stock y redujo peso en las articulaciones móviles. |
