# CAD Mecánico — SCARA DM-HC V1

Esta carpeta reúne todos los archivos CAD verificados exclusivamente para la generación **SCARA DM-HC V1** (arquitectura **PRRR** con eje Z en la base, eslabones $L_1 = 180\text{ mm}$ y $L_2 = 180\text{ mm} + 15\text{ mm}$ de offset de pinza, reductores planetarios impresos 3D + transmisión por correa GT2 `35,637:1`).

## Estructura

| Ruta | Contenido | Uso recomendado |
|---|---|---|
| [`step/Scara_DM-HC_V1.step`](step/Scara_DM-HC_V1.step) | Ensamblaje neutro STEP completo (`68,21 MB`, `235` instancias totales: `171` tornillos `DIN 7985 (H)` + `64` piezas mecánicas/estructurales/electrónicas). | **Archivo universal recomendado**: abrir en Autodesk Inventor, SolidWorks, Fusion 360, Onshape o FreeCAD. |
| [`inventor_v1/`](inventor_v1/) | Archivos nativos de **Autodesk Inventor Professional 2027** (`.iam`, `.ipt`, sub-ensamblajes `.stp`/`.STEP`). Incluye `Scara DM-HC.iam` (ensamblaje maestro) y `Conjunto_movil_Z_analisis.iam` (copia `_CPY` calibrada a los `2.374 g` reales pesados en balanza). | Edición paramétrica en Inventor 2027 y verificación de propiedades másicas/inerciales. |
| [`drawings/Scara_Drawings_V1.dwg`](drawings/Scara_Drawings_V1.dwg) | Planos 2D nativos de la generación V1. | Referencia dimensional en AutoCAD / Inventor / DWG TrueView. |
| [`drawings/CoverArm2.dwfx`](drawings/CoverArm2.dwfx) | Vista DWFx de la tapa del segundo brazo. | Visualización rápida. |
| [`drawings/GT2_Belt_Generator.f3d`](drawings/GT2_Belt_Generator.f3d) | Archivo paramétrico de Fusion 360 para generación de correas/poleas GT2. | Personalización de correas GT2. |
| [`INVENTARIO_CAD_GUARDADO.json`](INVENTARIO_CAD_GUARDADO.json) | Manifiesto SHA-256 original del snapshot Inventor del `01-11-2026`. | Auditoría de integridad. |

## Notas importantes para abrir `inventor_v1/`

1. **Versión de Inventor:** Los ensamblajes `.iam` y piezas `_CPY.ipt` fueron guardados en **Autodesk Inventor 2027** (licencia educativa). Intentar abrirlos en versiones anteriores de Inventor puede mostrar `Error 93` (archivo más nuevo); en ese caso utilice [`step/Scara_DM-HC_V1.step`](step/Scara_DM-HC_V1.step).
2. **Saneamiento aplicado:** Respecto a respaldos históricos en disco, esta carpeta fue saneada eliminando archivos ajenos o no utilizados en el V1 físico (respaldos `OldVersions/`, modelos COTS descartados de la etapa conceptual Raspberry Pi 4 / Adafruit HAT y archivos ajenos al proyecto).
3. **Correspondencia de nombres en `Conjunto_movil_Z_analisis.iam`:**
   - `Brazo1_CPY_CPY:1` corresponde al **cuerpo del segundo brazo** (antebrazo), y `CoverArm2_CPY:1` a su tapa.
   - `Brazo_CPY:1` y `Cover Arm1_CPY:1` corresponden al **primer brazo** (hombro → codo).
   - `PLanetary Gearbox_CPY1:1` (externo al brazo) corresponde al **planetario del hombro**; el segundo planetario (dentro del primer brazo) corresponde al **codo**.
   - `bearing_6817_CPY.ipt` fue ajustado con densidad equivalente `1,0 g/cm³` (`36,93 g`) porque el prototipo físico utiliza un rodamiento `6817` **impreso en 3D**.
4. **Referencias externas:** Tornillería de Content Center de Inventor y algunos componentes comerciales pueden solicitar resolución local si se abre `.iam` en otro PC sin las bibliotecas estándar de Inventor instaladas. Para inspección completa sin dependencias externas, abra siempre `step/Scara_DM-HC_V1.step`.

## Mallas STL para MuJoCo

Las **36 mallas STL** de los cuerpos móviles/fijos extraídas desde `Scara_DM-HC_V1.step` mediante OpenCASCADE (`OCP`) se encuentran directamente en [`../simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65/meshes/`](../simulation/03_sac_cpu_limites_v65/scara_sac_limites_v65/meshes/) (mallas completas sin decimar) y son utilizadas por los entornos MuJoCo y demos 3D.
