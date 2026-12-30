# Entrega técnica — SCARA v1 / MuJoCo / ROS 2 / SAC

**Estado al 23 de octubre de 2026.** Entrega académica prevista para mediados de diciembre de 2026; día exacto pendiente de confirmar.

El punto de entrada actual es una simulación provisional del **SCARA v1 ya construido**, con control de posición de hombro, codo y elevación Z. La muñeca se puede visualizar geométricamente, pero su actuación y referencia física siguen pendientes; la apertura de la pinza está fija. **Todavía no hay entrenamiento SAC en MuJoCo ni puente entre este simulador y ROS 2/hardware.**

La entrega conserva el prototipo anterior de SAC cinemático/RViz y los ejemplos del profesor como antecedentes separados. El v2 está en desarrollo físico: **no tiene un modelo validado en esta entrega y no se deben reutilizar automáticamente parámetros o políticas del v1**.

## 1. Estructura

| Carpeta/archivo | Contenido |
|---|---|
| `simulacion/` | Scripts actuales, XML/MJCF, todas sus mallas, referencias nominales, controladores y registros existentes |
| `documentacion/` | Auditoría, estado, identificación de hardware, ceros, medidas pendientes y procedencia |
| `cad/` | STEP original del v1 |
| `firmware/SR-Code-V6.5/` | Copia de fuentes Arduino y aplicación web confirmados como última versión usada en el v1 |
| `historico/ros2_ws/src/` | Fuentes ROS 2 anteriores; SAC cinemático y visualización RViz |
| `historico/scara_train/` | Entrenador cinemático NumPy y política anterior |
| `historico/modelos_previos/` | Primer modelo geométrico, CAD estático y CAD por grupos, con sus recursos |
| `referencias/profesor/` | Cuatro ejemplos Bunker, para estudio; faltan recursos propios de ese proyecto |
| `originales/` | Archivos de entrenamiento y fuentes ROS entregados originalmente, sin alterar |
| `herramientas/verificar_entrega.py` | Verificación SHA-256 y pruebas opcionales sin visor |
| `MANIFEST.json` | Inventario, tamaños y hashes de los archivos de esta entrega |
| `VALIDACION_ENTREGA.json` | Resultado de la verificación de esta preparación y sus limitaciones |

Los archivos de evaluación incluidos son evidencia de ejecuciones anteriores: algunos campos conservan rutas de la laptop original. Esas rutas no son dependencias de los scripts actuales. Los documentos de revisión antiguos son cronológicos; este README resume el estado vigente. Los scripts históricos de extracción CAD sí pueden contener rutas originales que deben adaptarse antes de regenerar modelos.

## 2. Requisitos

Configuración de referencia: **Ubuntu 22.04, Python 3.10 y MuJoCo 3.16.0**, usados en WSL 2 con visor gráfico. La laptop original tiene Ryzen 5 7520U, Radeon 610M integrada y 16 GB RAM. Las demostraciones usan CPU; no requieren GPU NVIDIA ni entrenamiento intensivo.

- Para instalar dependencias: acceso a los repositorios de Ubuntu y al índice Python que proporcione las versiones fijadas.
- Para abrir el visor: escritorio Linux o WSLg funcional. Para pruebas sin visor no se requiere pantalla.
- Dependencias directas actuales: `mujoco==3.16.0`, `numpy==2.2.6` en `requirements.txt`. El resolvedor instala las dependencias transitivas. Ese archivo no es un bloqueo completo de todas las dependencias ni incluye ruedas para instalación offline.
- ROS 2, Gymnasium, SB3, PyTorch, herramientas Arduino y OCCT **no son necesarios para ejecutar las demostraciones actuales**.

## 3. Instalación desde cero en Ubuntu

Descomprimir el ZIP y abrir una terminal dentro de su carpeta superior `scara_entrega_2026-10-23/`. Se recomienda una carpeta Linux, por ejemplo bajo `~/proyectos/`, cuando se usa WSL.

```bash
sudo apt update
sudo apt install python3-venv python3-pip libgl1 libglfw3

python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python -c "import mujoco, numpy; print('MuJoCo', mujoco.__version__, 'NumPy', numpy.__version__)"
```

El entorno es independiente del de ROS y no necesita copiar una `.venv` de otra máquina. La biblioteca de MuJoCo se distribuye con su paquete Python; no hace falta instalar `mujoco-py`. [Documentación oficial de MuJoCo](https://mujoco.readthedocs.io/en/stable/python.html#installation).

Si el índice no encuentra las versiones fijadas, revisar el índice/red y las versiones disponibles antes de cambiar requisitos; no asumir que otro MuJoCo ofrece resultados iguales sin repetir las comprobaciones. En la sesión de empaquetado no se pudo reinstalar esa versión desde el índice disponible; ver `VALIDACION_ENTREGA.json` para distinguir comprobaciones nuevas de resultados previos.

## 4. Verificar y ejecutar

Desde la carpeta superior, antes de generar nuevos resultados:

```bash
source .venv/bin/activate
python herramientas/verificar_entrega.py
python herramientas/verificar_entrega.py --pruebas
```

El primer comando de verificación solo usa la biblioteca estándar y comprueba hashes. Con `--pruebas`, crea una copia temporal de `simulacion/`, ejecuta comprobaciones sin visor y conserva allí los resultados: no sobrescribe la evidencia original del ZIP. El comando imprime la ubicación temporal. Las pruebas pueden tardar según la CPU.

Para ver la comparación más reciente del controlador:

```bash
cd simulacion
python comparar_controladores.py
```

Primero evalúa controlador base y compensado sin ventana y luego abre una secuencia de 20 segundos con el compensado. **6** pausa/reanuda. Al finalizar, el visor queda en pausa hasta cerrar. Los deslizadores se actualizan automáticamente en esta secuencia.

Para comparar sin visor:

```bash
python comparar_controladores.py --sin-visor
```

El **punto cian** es el TCP previsto a partir de las consignas y la geometría; el **rosa** es el TCP del modelo dinámico. La diferencia mide seguimiento dentro de este banco supuesto, no precisión del robot real.

### Pruebas manuales

Ejecutar un solo visor a la vez, desde `simulacion/`:

| Comando | Qué hace | Teclas |
|---|---|---|
| `python simular_hombro.py` | Solo hombro libre; codo extendido | 7: +30°, 8: −30°, 9: 0°, 6: pausa |
| `python simular_codo.py` | Hombro controlado y codo libre | 7: codo +30°, 8: −30°, 9: 0°, 6: pausa |
| `python simular_z.py` | Tres ejes controlados; prueba de elevación | 7: subir objetivo 30 mm, 8: bajar 30 mm, 9: Z=50 mm virtuales, 6: pausa |
| `python ver_ceros.py` | Vista geométrica estática S=E=0 | Sin dinámica |
| `python ver_articulaciones.py` | Identificación geométrica de cuatro articulaciones | 1: Z, 2: hombro, 3: codo, 4: muñeca; espacio pausa |

En los bancos dinámicos, Control muestra hombro/codo en **radianes** y Z en **metros**: 0.52 rad ≈ 30°, 0.100 m = 100 mm. Los intervalos de demostración son S ±45°, E ±60° y Z 0–177 mm; los joints nominales de S/E conservan ±90°/±180°. Los números 0–5 del visor también controlan visibilidad de grupos; en las pruebas dinámicas se usan 6–9 para evitar ese conflicto.

Los comandos `simular_*.py --solo-verificar`, `ver_articulaciones.py --solo-verificar`, `ver_ceros.py --solo-verificar` y `evaluar_geometria.py` funcionan sin ventana. Los registros de cada script se sobrescriben al repetirlo directamente. Para conservar los originales, trabajar sobre una copia de `simulacion/`.

## 5. Estado y evidencia

- Importación del STEP, agrupación principal de piezas y cadena Z → hombro → codo → muñeca preparadas. Z levanta carro, ambos brazos y pinza. El usuario confirmó visualmente estos movimientos.
- En el modelo articulado se incluyen 35 componentes principales en 36 mallas. Hay 195 componentes pendientes de asignar, omitidos de la vista móvil. Persisten caras no trianguladas documentadas. El CAD original se conserva para completar la conversión.
- Hombro/codo cero nominal: ambos brazos extendidos hacia la referencia norte del usuario. En la escena se eligió una orientación nominal hacia fuera de la columna; no es una calibración metrológica.
- TCP rosa aprobado como referencia nominal entre las puntas. No es un punto de contacto calibrado para todos los objetos y aperturas.
- Z tiene 177 mm de recorrido indicado por el usuario. **La altura CAD se asignó a Z=0 virtual**, pendiente de medir mesa–centro del hombro con el carro abajo. El firmware declara 180 mm; esa diferencia está registrada y no se modificó el firmware.
- Masas, COM, inercias, amortiguamientos, fuerzas y ganancias de los bancos dinámicos son **supuestos de demostración**. Los contactos están desactivados y la base está fija al mundo. El robot real está sin anclar: el modelo no representa vuelco ni deslizamiento.
- Comprobación geométrica: 1,009 poses y diferencias entre dos cálculos del orden de 10⁻¹⁵ m. Esto comprueba coherencia numérica, no precisión física.
- Trayectoria dinámica de 20 s: diferencia TCP máxima/RMS **55.66/16.67 mm** con el controlador base y **7.97/2.32 mm** al añadir velocidad deseada. Reducciones de 85.7 %/86.1 %, con el mismo modelo, trayectoria, ganancias y límites. Las capturas de Ubuntu reproducen esas cifras redondeadas y confirman criterios finales en ambos modos. No es validación de otras cargas, trayectorias o del robot físico.
- La compensación usa `entrada = posición_deseada + (kv/kp) × velocidad_deseada`. No cambia el objetivo geométrico ni escribe posiciones durante el movimiento. Control muestra la entrada compensada; la referencia cian no se desplaza para reducir artificialmente el error. Ver `simulacion/LEEME_CONTROLADOR.md`.

La evidencia guardada incluye CSV/JSON, hashes y transcripciones de confirmaciones del usuario. Los archivos cuyos nombres mencionan Ubuntu/capturas son transcripciones documentadas; no implican recuperación de los archivos originales desde WSL ni cotejo de hashes entre plataformas.

## 6. Hardware conocido y datos pendientes

Datos del **v1**, no del v2:

- Motores StepperOnline NEMA 17; algunos tienen etiqueta **17HS15-1504S-X1** y otros modelo exacto pendiente. La ficha identificada declara 0.45 N·m de mantenimiento y 1.5 A/fase. No asignar esos valores a motores sin identificar ni usar mantenimiento como par disponible en movimiento.
- Drivers fotografiados rotulados A4988, reportados del mismo tipo en los ejes; corriente real, microstepping y fabricante del portador pendientes.
- Fuente reportada 12 V, 300 W. Correa seguida de planetario, con relaciones por confirmar. Husillo recordado como 1 mm/vuelta, **tentativo**.
- V6.5 declara `GEAR_RATIO=35.637`, `MICROSTEP=2` y Z=200 pulsos/mm. Bajo accionamiento directo y 200 pasos completos/vuelta, 1 mm/vuelta con medio paso daría 400 pulsos/mm: confirmar las hipótesis antes de corregir cualquier valor.
- El constructor de V6.5 fija velocidades/aceleraciones, pero EEPROM y comandos V/Q/F pueden reemplazarlas. Los archivos no garantizan la configuración que está ejecutando el robot.
- Partes de brazos en PLA-CF y resto mayormente PLA básico, según el usuario. Faltan relleno/paredes, masas medidas, COM e inercias justificadas. No usar todo el volumen macizo del CAD como masa de una impresión.
- Unos 500 g sin anclar es una observación aproximada cerca del límite de estabilidad, no una carga útil nominal validada ni una capacidad extrapolable al robot anclado.

Ver `documentacion/hardware_v1_pendiente.json`, `velocidades_v1_fuente.json` y `mediciones_v1_universidad.md` para fuentes, incertidumbre y pesaje sin duplicar conjuntos.

## 7. Qué falta y orden recomendado

1. Identificar motor/driver por eje, corriente y microstepping, reducciones, avance Z, masas por conjuntos y condición de apoyo real. Obtener COM/inercias del CAD con materiales y masas justificados.
2. Medir cero físico Z; calibrar sentido/orientación/límites de muñeca y mecanismo de apertura. Confirmar rangos, unidades y transmisión de cada eje.
3. Reemplazar supuestos dinámicos de forma versionada, revisar geometrías de colisión y apoyo de base y validar contra mediciones físicas. La simulación actual no autoriza movimientos reales.
4. Evaluar el controlador compensado con otras trayectorias, velocidades y condiciones. Separar error durante movimiento, error final, velocidades, saturación y colisiones.
5. Diseñar el entorno Gymnasium: observaciones, acciones, límites físicos, periodo de control, objetivos, recompensa, terminaciones y evaluación con semillas y objetivos separados de entrenamiento. Definir controlador de referencia antes de SAC.
6. Integrar MuJoCo con ROS 2: reloj simulado, `/joint_states`, TF, comandos, nombres/unidades, resets y registro. El adaptador no está implementado en los scripts actuales.
7. Entrenar/evaluar SAC solo sobre una versión identificada del entorno; guardar configuración, normalización, semillas, hashes y métricas. No hay un entrenamiento físico de 20 millones de pasos entregado. Un equipo futuro más potente puede entrenar; la laptop se mantiene como estación de simulación, ROS e inferencia.
8. Crear un modelo/configuración del v2 por separado cuando existan sus datos; reevaluar o reentrenar, sin presumir compatibilidad con la política del v1.

## 8. ROS 2 y antecedentes

En la laptop original existe ROS 2 Humble sobre Ubuntu 22.04/WSL 2. No se incluye su instalación, `build/`, `install/` ni un entorno virtual. [Instalación oficial de Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).

Los paquetes antiguos se incluyen solo como referencia. Su SAC carga `~/ros2_ws/src/scara_rl/scara_rl/sac_scara_model_100k.zip`, su URDF difiere del CAD y sus límites no coinciden con los de la simulación actual. No lanzar el entrenamiento/inferencia antiguos como si fueran la integración nueva. Para inspeccionar o construir esos fuentes, hacerlo en un workspace separado, con Humble y dependencias revisadas (`rclpy`, mensajes ROS, `xacro`, `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2`, `colcon`). No se ha verificado aquí una reinstalación/compilación ROS limpia.

Los checkpoints de SAC cinemático requieren su entorno histórico (registros mencionan Gymnasium 1.3.0, SB3 2.9.0 y PyTorch 2.14.1); no se instalan en el entorno mínimo ni se cargan para las pruebas actuales. Los ejemplos del profesor usan otro robot y faltan recursos/módulos. El PDF de traspaso y comentarios de archivos son antecedentes, no instrucciones para ejecutar hardware o entrenamiento automáticamente.

## 9. Firmware, conversión CAD y distribución

Se incluyen los cuatro fuentes Arduino y la web V6.5. La carpeta confirmada por el usuario se llama SR-Code-V6.5, aunque el sketch imprime un texto de versión v9.0. Conservar esa procedencia; no se ha compilado ni cargado al microcontrolador en esta preparación. Una apertura de puerto serie o aplicación web puede reiniciar/conectar hardware: no forma parte de la instalación del simulador.

El STEP y mallas están incluidos para ejecutar sin conversión CAD. Las fuentes de conversión y modelos anteriores se conservan, pero parte del proceso usa rutas de la laptop y recursos de trabajo: **la regeneración completa desde STEP no está empaquetada como una orden portátil validada**. Requiere adaptar rutas, OCCT/OCP (se usó `cadquery-ocp-novtk==7.9.3.0` con Python 3.12) y repetir los controles geométricos. Los generadores dinámicos dependen de sus referencias anteriores y pueden sobrescribir supuestos; no son el punto de entrada para ejecutar.

No se incluyen runtimes, `.venv`, cachés de instalación ni vídeos de pantalla completos. Sí se conservan las tres fotos de hardware si estaban disponibles. Las licencias/autorizaciones de código original, CAD y ejemplos del profesor no se sustituyen ni se amplían mediante este ZIP; mantener las atribuciones al compartir o publicar.
