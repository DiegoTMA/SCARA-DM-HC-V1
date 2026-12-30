# Revisión del SCARA y migración a MuJoCo + ROS 2

Fecha: 20 de octubre de 2026. Entrega de referencia: 15 de diciembre de 2026, pendiente de confirmar el día exacto.

Se revisaron los cinco archivos entregados en `C:\Users\hanso\Desktop\archivos scara entrenamiento`, incluyendo el contenido del ZIP. Los originales se conservaron. Hay una copia extraída para análisis en `work/revision_scara` dentro de este chat.

La revisión es estática: código, XML, dependencias y metadatos JSON del modelo. Los cuatro scripts Python pasan el análisis sintáctico. No se ejecutó una política ni una simulación física. El Python consultado tiene NumPy, pero no tiene MuJoCo, Gymnasium, PyTorch ni Stable-Baselines3 importables. Esto no descarta otros entornos instalados en la laptop. No se instalaron herramientas.

Actualización tras leer el PDF de traspaso y las dos capturas del chat anterior: los archivos del profesor son referencias de aprendizaje. No se propone copiar su robot, sus parámetros, su recompensa ni su entrenador completo. Tampoco es requisito reparar o ejecutar todo su proyecto Bunker para avanzar con el SCARA. Sus dependencias ausentes se documentan como limitaciones del ejemplo entregado, no como tareas obligatorias de la migración.

Las recomendaciones incluidas en el PDF son antecedentes, no instrucciones autorizadas para instalar, reentrenar o conectar el robot. El objetivo actual es construir y evaluar el control SAC con los datos del v1 mientras se completa el v2, usando MuJoCo e integración ROS 2 en esta laptop.

## Qué contiene la entrega

| Material | Contenido comprobado | Alcance |
|---|---|---|
| `scara_train.zip` | `scara_kinematics.py`, `train_test_100k.py`, `sac_scara_model_100k.zip` y caché Python | Prototipo cinemático y política guardada |
| `archivos profesor` | Entorno Bunker v23, entrenador SAC v23, `scene_base_old.xml`, `bunker3_old.xml` | Robot móvil de seis ruedas; referencia de implementación |
| Registros | No se entregaron CSV de evaluación, TensorBoard ni rosbag | No es posible comprobar curvas, tasas de éxito o causas de fallos |
| ROS y modelos SCARA | No aparecen paquetes ROS, URDF, MJCF del SCARA ni descripción dinámica v2 en esta carpeta | La integración y el modelo físico siguen pendientes de revisión |

El nombre de una clase o un comentario no prueba que sus medidas sean correctas físicamente. Los valores siguientes se tratan como parámetros declarados del prototipo v1, de acuerdo con el contexto proporcionado por el estudiante.

## Prototipo SCARA: hallazgos

En `scara_kinematics.py`, líneas 6–18, se usa un mecanismo de dos articulaciones rotacionales y una traslación Z: longitudes de 0,18 y 0,19 m, con `z = qz`. No hay modelo de muñeca, masas, inercias, gravedad, fricción, motores o contactos.

En `train_test_100k.py`:

| Parámetro v1 | Valor declarado | Referencia |
|---|---|---|
| Límites q1 | −1,5708 a +1,5708 rad | 19–20 |
| Límites q2 | −3,1241 a +3,1241 rad | 19–20 |
| Carrera Z | 0 a 0,177 m | 19–20 |
| Observación | `[q1, q2, qz, ex, ey, ez]`, dimensión 6 | 31–33, 124 |
| Acción | Incrementos articulares, dimensión 3; ±0,04 por componente | 22–29, 81–85 |
| Éxito | Error cartesiano menor que 0,003 m en un paso | 117–120 |
| Horizonte | 150 pasos | 38, 122 |
| Pesos del costo | Distancia 0,40; precisión 0,35; acción 0,15; paso 0,10 | 47–50 |

**No hay dinámica física ni tiempo físico definido.** El estado se actualiza sumando la acción y recortando a límites. No se pueden deducir velocidades en rad/s, tiempo de asentamiento en segundos o estabilidad dinámica de esta formulación.

**El mismo número mezcla unidades.** En q1 y q2, 0,04 significa radianes; en Z significa 4 cm por paso, aproximadamente el 22,6 % de su carrera. Es una escala potencialmente importante para el comportamiento, pero sin trazas no puede declararse causa de un fallo observado.

**El costo de acción no mide energía ni garantiza suavidad.** La suma de acciones al cuadrado penaliza incrementos grandes. No calcula torque, potencia, variación entre acciones, aceleración o jerk. Llamarlo esfuerzo de motores o consumo energético requeriría otro modelo y mediciones.

**El umbral de 3 mm es una regla de terminación, no una precisión demostrada.** No exige permanecer en tolerancia ni llegar con velocidad baja. El costo exponencial usa `precision_sigma = 0.02` m; su valor a 3 mm es aproximadamente 0,139, y a 20 mm es 0,632. Este cálculo describe la función, no el desempeño.

**La reproducibilidad está incompleta.** `reset(seed=...)` llama a la base, pero genera estados y metas mediante `np.random.uniform` global, líneas 56–66. Debe usar `self.np_random` para que la semilla del entorno controle esas muestras. El constructor SAC no fija semilla y el archivo guardado registra `seed: null`.

**No existe evaluación separada en este script.** `main()` entrena y guarda. No hay `EvalCallback`, conjunto de prueba, selección por validación o exportación explícita de métricas. El ZIP del modelo contiene estadísticas internas serializadas de entrenamiento, pero no constituye un registro independiente de evaluación.

Los metadatos JSON del modelo declaran 100.000 pasos, 675 episodios, 99.900 actualizaciones, observación de dimensión 6 y acción de dimensión 3. Registran SB3 2.9.0 y PyTorch con CPU. Son datos del archivo guardado; no verifican convergencia ni prueban que se generó exactamente con los fuentes actuales, porque falta un hash del código asociado al entrenamiento.

No se encontró el código que publicaba a RViz. Por tanto, aún no se puede revisar correspondencia de articulaciones, unidades, signos, escalas, frecuencia o sincronización de esa visualización.

## Ejemplos del profesor: qué aprovechar y qué corregir

El ejemplo implementa control residual: SAC modifica comandos lineal y angular sobre un controlador convencional, y estos se convierten en referencias de velocidad de seis ruedas. Está en `_pid_wheel_command()`, líneas 1262–1303 del entorno. Es un patrón útil para comparar controlador base y controlador base + SAC; sus ganancias, recompensa y parámetros físicos no se transfieren al SCARA.

Son aprovechables la separación entorno/entrenador, el registro de términos de recompensa, las métricas por episodio, los checkpoints y la intención de guardar normalización junto a cada política. Deben revisarse estas discrepancias antes de reutilizar el código:

| Hallazgo comprobado | Evidencia | Implicación |
|---|---|---|
| Faltan dependencias entregadas | Import relativo `path_planners_rev1` en entorno:136; XML referencia `assets/base_sola3.stl` y `texture/ceramic.png` | El ejemplo no es autónomo con estos archivos |
| Ruta específica de otra máquina | `SCENE_XML`, entorno:146 | Debe parametrizarse y resolverse dentro del proyecto local |
| Observación real 18 frente a comprobación de 15 | Entorno:550 y `_get_obs_normalized`; entrenador:284–289 | La comprobación avisa, pero no rechaza una incompatibilidad |
| Tiempo de control distinto del usado en métricas | XML:5 fija 0,001 s; entorno:583 fija `frame_skip=5`; entrenador:217–219 usa 1 × 0,001 s | Paso real previsto: 0,005 s; callback: 0,001 s |
| La discrepancia temporal llega a resultados | Entrenador:877, 914–918, 949, 958 | Tiempos y energía integrada quedarían en una quinta parte; derivadas también se distorsionan si se ejecuta esta combinación |
| Terminación difiere de comentarios heredados | `step()` fija `terminated=False` y trunca al horizonte, entorno:1786–1789; encabezado del entrenador describe terminar al goal | Hay que definir y probar el protocolo real antes de comparar campañas |
| Selección del mejor usa retorno de entrenamiento | Entrenador:588–598 y 1109–1123 | No reemplaza selección en entorno de validación independiente |
| Reanudación no garantiza estadísticas del checkpoint | Entrenador:1180–1200 carga normalización rolling y replay global | Pueden pertenecer a otros pasos; falta emparejar y validar manifiesto |
| Potencia normalizada se vuelve a recortar | `_energy_metrics()` limita a 2; `_compute_reward_utem_wp()` limita a 1, entorno:1572 aprox. | La penalización deja de distinguir valores superiores a 1 en ese término |

La acción residual sí entra al control; no corresponde concluir lo contrario por el nombre `wlwr_pid`. Los comentarios extensos mezclan versiones v7/v15/v23: sirven como antecedentes, pero la evidencia de comportamiento debe salir del código ejecutado y sus registros.

Tampoco se debe heredar el criterio de que el coeficiente de entropía tenga que decrecer siempre. Con ajuste automático puede aumentar o disminuir según el objetivo de entropía y la distribución de acciones. Su dirección aislada no prueba que la exploración esté rota. Se deben examinar también entropía, saturación, pérdidas y evaluación.

## Contraste con el documento de traspaso

Se leyó el PDF de seis páginas `Documento de Traspaso Tecnico - Proyecto Robot SCARA SAC RL.pdf`, ubicado en Downloads, y se inspeccionaron visualmente las páginas 4 y 5, donde aparecen resultados y recomendaciones. Las capturas explican que el SCARA v1 físico tenía control básico por fotogramas, que se está desarrollando SAC con sus parámetros y que el v2 espera componentes. Esto no significa que el v1 físico ya ejecute la política SAC del prototipo.

| Afirmación o descripción del PDF | Contraste con los archivos disponibles |
|---|---|
| Observación con articulaciones, posición del efector, meta y error | Esa enumeración suma 12 componentes; el código y los metadatos de la política entregada usan 6: articulaciones y error. Hay una discrepancia de descripción/versiones que debe resolverse antes de cargar la política en ROS |
| Recompensa básica `-dist - c_act * ||acciones||²` y propuesta de añadir shaping | El script entregado ya usa cuatro costos ponderados, incluido un término exponencial de precisión. El PDF no describe exactamente esa recompensa |
| ROS 2 “Humble / Jazzy”, WSL2 y paquetes `scara_description` y `scara_rl` | Son pistas para localizar el montaje anterior; no identifican una distribución confirmada en esta laptop. Los paquetes y el controlador no fueron entregados |
| Firmware SR-Code-V6.5 y puente serial propuesto | Faltan los fuentes del firmware y el protocolo real. No se da por verificado G-Code, puerto, baudrate o compatibilidad con v2 |
| “Estabilidad absoluta” y ausencia de oscilaciones | Cuatro pares meta/posición no permiten comprobar estabilidad ni suavidad. Se necesitan series temporales, condiciones de prueba y criterios definidos |
| Estancamiento causado por pocos pasos y equilibrio con penalización | Hipótesis sin ablaciones o trazas; no una causa confirmada. Entrenar 500k–1M pasos no garantiza precisión milimétrica |
| Meta de radio 0,32 m descrita como frontera singular `L1+L2` | Las longitudes declaradas suman 0,37 m. Para r=0,32 m, la FK planar ideal permite un codo de aproximadamente 1,05 rad, sin la singularidad de extensión completa. Eso no establece por sí solo la causa del error observado |

Recalculando únicamente las coordenadas redondeadas que aparecen en la página 4, los errores son aproximadamente 11,5; 16,9; 24,0 y 51,4 mm. No son una nueva evaluación de la política; todos superan el criterio de 3 mm del script. El redondeo y una posible diferencia entre versiones impiden exigir coincidencia exacta con los errores impresos.

La propuesta `5 * exp(-20 * dist²)`, si `dist` está en metros, vale aproximadamente 4,9991 a 3 mm y 4,9602 a 20 mm. No se adoptará como receta de precisión industrial sin estudiar su escala y comportamiento episódico. Igualmente, publicar metas cada cuatro segundos es una secuencia temporizada; no demuestra que el robot haya terminado cada movimiento o haya agarrado un objeto.

La arquitectura nueva distinguirá comandos de movimiento de estados observados: el puente al hardware deberá recibir una interfaz de comandos explícita. No se asumirá que `/joint_states` es una orden al motor. El diseño de ese puente queda para después de revisar firmware, actuadores y realimentación disponibles.

## Separación v1/v2

Propuesta de estructura futura, todavía sin implementar:

```text
scara/
  reference/profesor/       # copia identificada por hash
  legacy/v1_numpy/          # prototipo conservado
  robots/v1/               # parámetros, URDF, MJCF y procedencia v1
  robots/v2/               # parámetros y modelos propios; faltantes explícitos
  envs/                    # interfaz Gymnasium y núcleo MuJoCo
  ros2_ws/src/             # adaptadores ROS 2
  experiments/             # configuraciones, semillas, conjuntos de evaluación
  runs/<version>/<run_id>/ # políticas, registros y manifiestos
  study/                   # apuntes y documentación local
```

Cada parámetro físico llevará unidad, procedencia y estado: medido, CAD, estimado o pendiente. No se completará v2 copiando silenciosamente v1. Faltan confirmar grados de libertad, geometría, masas, centros de masa, inercias, transmisiones, actuadores, límites de torque/fuerza y velocidad, carga útil, fricción y referencias de coordenadas.

Cada política deberá vincularse a versión del robot, hash del modelo, orden/unidades de observación y acción, escalas, tiempo de control y normalización. Coincidir en dimensiones no basta. El modelo v1 será una referencia histórica; cualquier transferencia a v2 será un experimento separado, comparado con entrenamiento desde cero.

## Migración con hitos y criterios de avance

| Fechas de 2026 | Etapa propuesta | Evidencia para avanzar |
|---|---|---|
| 20–25 octubre | Auditoría y reproducción cinemática v1 | Inventario con hashes; entorno local identificado; evaluación del modelo existente con estados/metas guardados; documentar ausencias |
| 26 octubre–1 noviembre | Modelo MuJoCo v1 y controlador convencional | Ejes, signos, unidades y FK coinciden en una malla de configuraciones; masas/inercias plausibles; límites y contactos verificados; respuestas a escalón registradas |
| 2–8 noviembre | Entorno Gymnasium y medición de costo | `check_env`, reset reproducible, acciones acotadas, observaciones finitas, terminación/truncación correctas; benchmark local medido |
| 9–22 noviembre | SAC sobre v1 físico y comparación | Varias semillas, evaluación separada, controlador base y SAC bajo los mismos límites; checkpoints recuperables; métricas físicas |
| 23–29 noviembre | Integración ROS 2 | Mismo estado/acción produce resultados equivalentes con y sin adaptador; reloj, tópicos, mensajes atrasados y límites verificados |
| 30 noviembre–6 diciembre | Modelo y evaluación v2 según componentes disponibles | Parámetros v2 trazables; pruebas de modelo propias; nueva política o adaptación evaluada explícitamente |
| 7–13 diciembre | Congelar resultados y preparar entrega | Tabla comparativa, curvas, manifiestos, instrucciones locales y demostración reproducible |
| 14–15 diciembre | Margen de entrega | Correcciones de presentación y recuperación de demostración |

Si v2 no tiene información suficiente al 29 de noviembre, conservar como entrega verificable v1 físico + SAC + ROS 2 y presentar v2 como modelo parcial con faltantes identificados. La agenda es una propuesta de alcance; no presupone convergencia del aprendizaje.

La primera tarea física será alcanzar posiciones, antes de añadir agarre, obstáculos o trayectorias complejas. Conviene empezar con referencias articulares acotadas hacia un controlador de posición/velocidad, según los actuadores reales. Comparar SAC directo o residual solo después de tener un controlador convencional probado. No reutilizar `q += action` como si representara dinámica.

En MuJoCo, separar `dt_fisica` de `dt_control = n_substeps × dt_fisica` y usar ese mismo tiempo en acciones, costos y registros. La documentación describe que `mj_step` avanza según el timestep del modelo. [Referencia oficial](https://mujoco.readthedocs.io/en/stable/programming/simulation.html).

## Evaluación reproducible

Propuesta inicial: tres semillas de entrenamiento, ampliables a cinco si el benchmark lo permite; validación periódica con 20 escenarios fijos; prueba final con 100 escenarios distintos de validación y entrenamiento. Guardar explícitamente configuraciones iniciales y metas, no solo semillas. Son tamaños de campaña propuestos, no una garantía de suficiencia estadística.

Comparar controlador convencional, política cinemática original en su entorno y SAC físico. Una comparación de retorno entre entornos con recompensas o tiempos distintos no será una comparación física válida. Usar los mismos escenarios para las alternativas físicamente compatibles. Separar prueba nominal de perturbaciones de masa/carga/fricción y documentar sus rangos.

Registrar por episodio:

- Error final y RMSE cartesiano, percentil 95 y máximo de error, tasa de llegada y tasa de permanencia en tolerancia.
- Tiempo de llegada y de asentamiento en segundos simulados; horizonte también en segundos.
- Violaciones de límites, contactos indebidos, saturación, velocidad y aceleración por eje.
- Torque/fuerza y trabajo mecánico absoluto: integral de `sum(abs(tau_i * qdot_i))`, usando fuerzas y velocidades generalizadas compatibles. Para Z se usa fuerza por velocidad lineal. No presentarlo como consumo eléctrico sin modelo de motores.
- Variación de acciones y de referencias en unidades por segundo; retorno y términos de costo como diagnósticos.

Mantener el criterio histórico de llegada instantánea a 3 mm para reproducir el prototipo. Añadir una métrica física separada: permanencia dentro de tolerancia durante un intervalo y velocidad baja, cuyos valores se acordarán antes del entrenamiento. En evaluación nominal usar política determinista; estudiar la variante estocástica por separado.

Guardar por corrida: configuración completa, hashes, versión de código y librerías, semillas, dispositivo, política, normalización correspondiente y CSV por episodio. Para reanudar entrenamiento guardar además replay, optimizadores y estados RNG; distinguir recuperación aproximada de continuación idéntica. Presentar resultados por semilla y dispersión, no solo una media agrupada. Este enfoque sigue la recomendación de evaluar aparte y repetir corridas de [Stable-Baselines3](https://stable-baselines3.readthedocs.io/en/master/guide/rl_tips.html).

Antes de atribuir un fallo a ruido, singularidad, saturación o recompensa, registrar esas variables y cambiar un factor por experimento. Una animación en RViz demuestra publicación/visualización, pero no reemplaza esas mediciones.

## ROS 2 y presupuesto de la laptop

Propuesta: entrenar directamente contra la API Python de MuJoCo, sin intercambio de cada paso por DDS. Reutilizar después el mismo núcleo en un nodo simulador y la misma transformación de observaciones/acciones en inferencia ROS 2. Un solo componente avanzará la física. RViz recibirá estados articulares y TF mediante la descripción del robot.

Contrato inicial: publicar `/joint_states` y `/clock`; usar tiempo simulado en los nodos pertinentes; recibir comandos con nombres, unidades y marcas temporales explícitas; publicar métricas y registrar rosbag en pruebas de integración. Definir QoS compatible, rechazo de comandos antiguos y comportamiento ante pérdida de comandos. La referencia segura debe diseñarse con el actuador: torque cero no implica sostener el eje vertical.

Verificar los paquetes ROS existentes antes de elegir distribución. Si no existe una restricción previa, Ubuntu 24.04 con ROS 2 Jazzy es una opción de base, con paquetes oficiales para esa versión de Ubuntu. En Windows, evaluar WSL2 en esta misma laptop y probar primero RViz/MuJoCo, almacenamiento y memoria; la compatibilidad del montaje concreto debe comprobarse. [Fuente oficial de instalación](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/Ubuntu-Install-Debs.rst). No se ha instalado WSL ni seleccionado definitivamente esa plataforma.

Para Ryzen 5 7520U, Radeon 610M integrada y 16 GB: comenzar con CPU, observaciones vectoriales, sin render durante entrenamiento, un entorno y una red MLP pequeña. Probar 1–2 hilos y luego más solo si mejora el rendimiento. No asumir aceleración CUDA en esa GPU ni copiar los FPS de la máquina del profesor. La política entregada registra una ejecución previa con CPU, pero no su velocidad.

Medir durante 10–15 minutos, tras calentamiento: pasos de entorno/s, actualizaciones/s, rendimiento total de entrenamiento, RAM máxima y costo de evaluación/guardado. Estimar `horas ≈ pasos / rendimiento_total / 3600`, añadiendo evaluación y checkpoints. Ensayar inicialmente 50k–100k pasos y revisar antes de ampliar. Los 20 millones de pasos y el buffer de dos millones del profesor no son un presupuesto justificado para este SCARA.

Conservar fuentes, entornos, apuntes, documentación descargada y resultados en esta laptop. Los enlaces citados son referencias consultadas; no se descargó una biblioteca documental completa. El otro PC queda fuera del flujo.

## Siguiente trabajo concreto

### Punto de cierre solicitado por el usuario

El usuario confirmó que SR-Code-V6.5, ubicado en Descargas, es la última versión usada en el v1, y que Scara_DM-HC_V1.ino es una copia antigua. Se guardaron procedencia, hashes y expresiones de RobotConfig.h en `firmware_v1_fuente_confirmada.json`. V6.5 es la fuente de firmware para continuar; sus límites declarados no se consideran mediciones físicas independientes ni se aplicaron todavía al modelo CAD.

El usuario confirmó que al pulsar 4 gira el conjunto correcto de pinza. Se preparó además un TCP provisional rosa entre los extremos de dos sólidos de dedos, usando secciones a 2 mm por encima de su extremo inferior. Queda aproximadamente a 12,5 mm del eje de muñeca y a 192,26 mm del eje de codo en proyección horizontal en esa postura. Su posición es una convención propuesta que el usuario aún no ha aprobado; la apertura queda fija. Se verificaron sus transformaciones geométricas al subir Z y girar muñeca, y se inspeccionó una imagen frontal.

La modificación del TCP está en los outputs de Windows y no se ha confirmado su copia a Ubuntu. No se cambió el firmware, no se enviaron comandos al robot y no se inició entrenamiento. El usuario pidió dejar el trabajo aquí hasta continuar más tarde. El estado y pendientes están resumidos en `PUNTO_PARA_RETOMAR.txt`.

### Actualización: ejes extraídos y primera articulación del CAD

Se extrajeron superficies cilíndricas analíticas con OCCT de 16 componentes. Los ejes de hombro, codo y muñeca se corroboran en varias piezas coaxiales. El husillo, su tuerca y el motor inferior respaldan la línea del eje Z. Las evidencias, componentes y coordenadas están en `scara_v1_cad_articulado/ejes_y_componentes.json` y el CSV asociado.

Hallazgo: las distancias perpendiculares entre los ejes hombro–codo y codo–muñeca del STEP son ambas 180 mm. El entorno anterior usa L1=180 mm y L2=190 mm. Aún no se ha definido un TCP de agarre que permita reconciliar la segunda medida; no se modifica silenciosamente el código histórico ni se atribuyen errores previos a esta diferencia sin registros y pruebas.

Se construyó un MJCF con cuatro articulaciones geométricas y 35 componentes principales en 36 mallas. La caja del servo de muñeca y su soporte se proponen pertenecientes al brazo 2, mientras la pinza y el servo inferior giran con la muñeca. La asignación rígida sigue pendiente de revisión del montaje. Se omiten los 195 componentes no resueltos en vez de dejarlos inmóviles mientras se mueve el brazo. Las vistas estáticas completas y sus inventarios se conservan.

La escena pasa compilación en MuJoCo 3.16.0. Se comprobó la conservación de las posiciones y orientaciones de las 36 geometrías al partir de la postura CAD, y sus transformaciones al mover Z, hombro, codo y muñeca por separado. Se renderizaron e inspeccionaron las posturas de referencia, codo y muñeca. La animación impone qpos y llama mj_forward; no integra dinámica, no tiene actuadores y usa inercias de relleno. Los ceros, signos, límites mecánicos y TCP reales están pendientes. La apertura de pinza se mantiene fija.

Próximo paso: revisar visualmente la pertenencia de componentes y movimientos con el usuario; definir marco de herramienta y referencias mecánicas antes de calibrar límites, motores, masas e inercias y diseñar el control físico.

### Actualización: giro de muñeca y apertura confirmados

El usuario confirmó que la pinza v1 gira sobre sí misma y además abre/cierra. El mecanismo físico, por tanto, tiene el posicionamiento Z/q1/q2 más una rotación de muñeca y un mecanismo de agarre. El prototipo de tres acciones no describe todas esas funciones. El grupo verde de la vista CAD es una agrupación visual preliminar y deberá separarse en soporte, muñeca y dedos según corresponda.

No se asumen aún eje de giro, cero, rango angular, velocidad, torque ni acoplamiento de dedos. Para las primeras pruebas de posicionamiento se propone fijar explícitamente muñeca y apertura, conservando su masa en el modelo dinámico futuro. Incorporar control de orientación o agarre requerirá contratos de acción/observación y evaluación propios, y no se atribuirá a la política histórica de tres acciones.

### Actualización: vista CAD cargada en Ubuntu y propuesta de grupos

La captura del usuario confirma que `scara_v1_cad_estatico` carga en su Ubuntu/WSL. Se preparó además `scara_v1_cad_grupos`, una escena estática con 230 instancias exportables como 231 mallas, conservando los 862.075 triángulos de la vista anterior. Dos subetiquetas COMPOUND no exportables se registran aparte; persisten las nueve caras no trianguladas conocidas.

Se propusieron seis grupos de revisión: base/columna fija gris, carro Z morado, brazo 1 naranja, brazo 2 azul, conjunto de pinza verde y componentes pendientes rojos. Son hipótesis basadas en nombres y ubicación CAD. Tornillería, rodamientos y transmisiones internas permanecen pendientes; una pieza comercial compuesta puede contener partes con distintos movimientos y no debe fusionarse por proximidad. Los motores se clasificaron solo como propuestas de pertenencia según su posición, sin afirmar modelos eléctricos o prestaciones.

La escena pasa carga y conteo de triángulos con MuJoCo 3.16.0 en Windows y se inspeccionó una imagen renderizada con todos los grupos visibles. No contiene articulaciones, actuadores ni física calibrada. Se solicitó al usuario confirmar si la pinza además de abrir/cerrar tiene giro propio; la respuesta sigue pendiente antes de decidir cómo representar ese conjunto en la cadena mecánica.

### Actualización: primera conversión CAD comprobada en MuJoCo

Tras la comprobación del usuario del Z en base, se instaló un lector STEP `cadquery-ocp-novtk==7.9.3.0` en `work/cad_runtime`, con permiso de red para esta sesión. También se instaló MuJoCo 3.16.0 en `work/mujoco_runtime` para comprobar los artefactos en Windows. No se alteraron los entornos de Ubuntu o ROS 2.

Se leyó el STEP v1 con OCCT/XCAF, conservando un inventario de 232 instancias con geometría no vacía y sus ubicaciones. La transferencia resuelve contextos de unidades a milímetros; el XML de vista aplica escala 0,001 a metros y una rotación de presentación que pone vertical el eje Y del CAD. No se usaron las dimensiones globales como si fueran longitudes entre ejes.

Se produjo `scara_v1_cad_estatico`, una vista rígida del CAD con 862.075 triángulos repartidos en ocho STL, debido al límite de 200.000 caras por STL del lector de esta versión de MuJoCo. Los bloques son particiones visuales, no grupos mecánicos. La escena no tiene articulaciones ni actuadores, y los contactos de sus geometrías están desactivados.

La carga con MuJoCo 3.16.0 pasó y se generó una imagen para inspección visual. El conversor omitió nueve de 38.297 caras BRep, con un área total aproximada de 240,96 mm²; la conversión se entrega como vista preliminar, no como reproducción exacta completa ni modelo dinámico validado. Los originales no se modificaron.

Siguiente trabajo CAD: separar instancias por pertenencia a base fija, carro Z, brazos y pinza; verificar ejes de giro, altura de referencia y geometrías pendientes antes de construir la versión articulada. Los colores y materiales originales no se conservan en esta vista inicial.

### Actualización: fotos y topología del v1 confirmadas

El usuario confirmó que `Scara DM-HC.stp` es el v1 construido. Las fotos y su explicación confirman que el eje Z está en la base: el carro eleva ambos brazos y la pinza. Por tanto la cadena física es base fija -> carro Z -> giro q1 -> giro q2 -> herramienta. La vista geométrica anterior con un deslizador Z distal no representaba esa topología y se corrigió en `scara_v1_geometria`.

La misma FK de posición puede cumplirse para ambas disposiciones simplificadas, de modo que la comparación numérica previa no verificaba por sí sola la estructura mecánica. Mover todo el conjunto con Z modifica qué masas soporta y desplaza el eje vertical. Esto debe reflejarse en la dinámica antes de entrenar.

La vista corregida sigue siendo geométrica, con formas y alturas ilustrativas y parámetros inerciales de relleno. Todavía no incorpora las mallas STEP ni se ha calibrado físicamente. Conserva el orden externo [q1,q2,qz] con asignación por nombre de articulación. La nueva comprobación incluye que al variar únicamente Z se desplacen juntos carro, brazos y herramienta. Se revisaron sintaxis Python y estructura XML en Windows; la compilación MuJoCo y ejecución de esa comprobación quedan para Ubuntu, donde está instalado el motor.

### Actualización: fuentes ROS 2 recuperadas en esta laptop

El usuario confirmó mediante terminal Ubuntu que existe `/opt/ros/humble` y el workspace `/home/hanso/ros2_ws`. Entregó una copia de `src` en `scara_ros2_fuentes.tar.gz`. Se extrajo en `work/ros2_revision` para revisión; no se modificó el workspace de Ubuntu ni se arrancaron nodos. Los fuentes Python de la copia pasan análisis sintáctico.

Se encontraron `scara_description` (Xacro, configuración RViz y launch) y `scara_rl` (controlador SAC, entorno antiguo, entrenamiento, secuencia de metas y dos políticas). El controlador carga explícitamente `sac_scara_model_100k.zip`; su contenido es idéntico al modelo de 100k del primer ZIP. El script `train_sac.py` de este workspace, en cambio, entrena 50k y guarda `sac_scara_model.zip`: no reproduce el entrenamiento del archivo que carga el controlador.

Hay tres desajustes comprobados en los fuentes:

- Longitudes: la FK usada por SAC declara 0,18/0,19 m; el Xacro de RViz declara 0,20/0,15 m. El launch procesa ese Xacro sin suministrar cambios a estas propiedades.
- Límites: el modelo de 100k proviene del entorno con q1 ±1,5708 rad, q2 ±3,1241 rad y Z hasta 0,177 m. El controlador y Xacro limitan ambas rotaciones a ±2,6 rad y Z a 0,10 m. El controlador se detiene a 6 mm; el entrenamiento de 100k termina a 3 mm.
- Coordenada Z: la FK calcula `z=qz`. La cadena Xacro sitúa el origen de `end_effector` en `z=0,10+0,03+0,03-qz`, es decir `0,16-qz` respecto a `base_link`. El marcador de meta también se publica en `base_link`. Debe definirse el punto de herramienta y una transformación común antes de comparar la posición visualizada con la calculada.

El nodo SAC corre con un temporizador solicitado de 30 Hz, suma incrementos al estado y publica `/joint_states`. No recibe medidas articulares: esta copia implementa una visualización cinemática, no un lazo físico con motores. La secuencia pick/place publica metas por tiempo y no confirma llegada o agarre. El launch `sac_display.launch.py` arranca robot_state_publisher y RViz; no arranca por sí mismo el controlador SAC. `display.launch.py` usa en cambio el publicador de estados con controles manuales.

Siguiente paso actualizado: conservar esta referencia, confirmar la convención Z y el punto de herramienta del v1, y preparar una copia coherente de descripción/controlador con una sola configuración de parámetros. No comenzar otro entrenamiento ni cambiar parámetros de v2 para ocultar estos desajustes. Estos hallazgos ofrecen explicaciones posibles de diferencias entre RViz y la FK, pero no demuestran las causas de errores de campañas anteriores sin sus registros.

Localizar el entorno donde se entrenó el ZIP y los paquetes ROS/URDF usados con RViz; confirmar qué parámetros dinámicos del v1 y qué componentes/datos del SCARA v2 están disponibles. Con ello se podrá ejecutar la reproducción y construir un modelo físico propio sin inventar datos. Los recursos faltantes del Bunker solo se solicitarán si hace falta ejecutar una parte específica del ejemplo para estudiar un concepto.

La auditoría se puede regenerar con `auditar_scara.py`; `evidencia_revision_scara.json` conserva hashes, sintaxis, dependencias faltantes y metadatos del modelo. La herramienta usa la biblioteca estándar y no carga los objetos serializados de la política.


### Ceros y limites v1: revision de V6.5

TCP rosa aprobado como referencia nominal entre las puntas. Se registraron limites de comando, asignaciones de interruptores y postura final de homing en `scara_v1_cad_articulado/ceros_y_limites_v1.md` y `.json`. Fuentes cotejadas con los cuatro SHA-256 registrados. S=0, E=0 y Z=100 mm es la postura final del homing; W no se referencia en esa rutina. Faltan offsets y signos respecto a la postura STEP, por lo que los limites no se aplicaron al XML. Pendiente confirmar con el usuario la postura conocida S=E=0 y la ubicacion fisica de Z=0.
