# Ceros y límites del SCARA v1

Referencia: SR-Code-V6.5, confirmado por el usuario como el último programa utilizado en el v1. Los cuatro archivos fuente conservan sus hashes registrados en `firmware_v1_fuente_confirmada.json`.

## Lo que declara el programa

| Eje | Intervalo de comando | Coordenada asignada al interruptor de referencia | Posición al completar homing |
|---|---|---|---|
| Hombro S | −90 a +90° | +90° | 0° |
| Codo E | −180 a +180° | −180° | 0° |
| Elevación Z | 0 a 180 mm | 0 mm | 100 mm |
| Giro de pinza W | 0 a 180° de comando del servo | No tiene homing en esta rutina | Conserva el comando anterior |
| Apertura C | 0 a 100 % | No tiene homing en esta rutina | 0 %: abierta |

`RobotConfig.h` define estos intervalos. Los setters de `ScaraController.cpp` (líneas 353–375) recortan las consignas a ellos. Son declaraciones del software; no mediciones del recorrido físico ni comprobaciones de colisiones. Para C, 0 % corresponde a comando de servo 20° y 100 % a 120°; el porcentaje no representa una separación en milímetros.

`performHoming` (líneas 511–549) referencia primero Z, después hombro y finalmente codo. El punto donde se activa un interruptor y la postura donde termina la rutina son distintos. La muñeca no se referencia: el valor inicial del constructor es 90°, pero puede haber sido reemplazado por EEPROM o por un comando anterior.

La conversión declarada es aproximadamente −39.5967 pasos/° para hombro, +39.5967 pasos/° para codo y 200 pasos/mm para Z. El signo de los pasos del motor no basta para elegir el sentido positivo de la articulación en el visor. La restauración desde EEPROM recupera valores y contadores; no mide de nuevo la posición física.

## Correspondencia pendiente con el CAD

En el XML actual, cero significa **la postura importada del STEP**. Todavía no significa cero del firmware. Para cada articulación se necesita conocer qué comando representa esa postura y qué sentido físico coincide con el sentido positivo del visor.

Para S y E, una vez establecidas esas referencias:

`q_CAD [rad] = signo × (comando [°] − comando_en_postura_CAD [°]) × π/180`

Para Z:

`q_CAD [m] = signo × (comando [mm] − comando_en_postura_CAD [mm]) / 1000`

Los dos extremos de cada intervalo se transforman con la misma fórmula y después se ordenan de menor a mayor. Para W también falta comprobar cómo el ángulo enviado al servo corresponde al giro mecánico; no se presupone una relación calibrada de 1:1.

Por ello, `ceros_y_limites_v1.json` conserva referencias desconocidas como `null` y el XML mantiene sus articulaciones sin límites. La animación pequeña del visor sigue siendo una comprobación geométrica, sin conexión al robot.

## Datos para continuar

1. Confirmar, según lo que el usuario ya conoce, si S=0° y E=0° dejan ambos brazos alineados y extendidos, y si Z=0 está abajo o arriba. No hace falta ejecutar homing para responder.
2. Relacionar esa postura con la orientación de la base y los sentidos positivos de hombro y codo. Para Z también se necesita el desplazamiento entre la postura del STEP y el cero físico; conocer solamente el extremo inferior no fija ese desplazamiento.
3. Identificar la orientación real de la pinza para un comando W conocido.
4. Con estas referencias, preparar una copia del modelo con ceros y límites de comando, y comprobar poses en simulación. La validación mecánica del recorrido se registra por separado.

El usuario aprobó el TCP rosa entre las puntas como referencia nominal. Esa aprobación no determina los ceros articulares. Masas, inercias y accionamientos siguen pendientes de calibración; este paso no habilita todavía entrenamiento dinámico. Todos los parámetros corresponden exclusivamente al v1.


## Descripción del usuario de los interruptores

- Z: interruptor abajo, cerca de la base, confirmado expresamente. El sentido nominal positivo es ascendente; falta medir dónde está el carro de la postura STEP respecto a ese cero.
- Hombro: visto desde arriba y tomando como referencia un brazo hacia el norte, el interruptor está en el extremo derecho. El firmware asigna +90° a esa referencia. Esto todavía no establece la orientación exacta de la base en el CAD.
- Codo: llega a su interruptor plegando el segundo brazo bajo el hombro/primer brazo. El firmware asigna −180° a esa referencia. El usuario confirmó que, visto desde arriba, llega al interruptor girando en sentido horario desde la postura extendida. Esto permite proponer el sentido antihorario como positivo del codo; la referencia extendida E=0 aún debe corroborarse. Las dos posiciones −180° y +180° pueden verse iguales pero corresponden a extremos distintos del recorrido articular.

La descripción de casi 360° se conserva como información cualitativa del usuario, sin convertirla en una medición de recorrido libre de colisiones. El usuario explicó las posiciones de interruptor; no confirmó todavía una observación de la postura S=E=0. No se ejecutó homing ni se enviaron movimientos.

Siguiente dato pendiente: orientación del primer brazo cuando el programa termina homing y lo estaciona en S=0, respecto a la referencia norte/derecha descrita por el usuario. No confundir esa postura con el interruptor S=+90.


## Actualización: postura extendida confirmada y vista nominal preparada

El usuario confirmó que al finalizar el homing los dos brazos quedan extendidos hacia su referencia norte, como en la fotografía. Queda resuelta la duda anterior sobre S=E=0.

Se preparó `scara_v1_referencia_giros.xml` separado del modelo original, con límites de comando S/E transformados a offsets CAD. Se elige provisionalmente como norte la dirección horizontal desde el eje del husillo Z hacia el eje del hombro, prolongada hacia fuera de la columna. La orientación exacta respecto a la base no se midió; es una convención nominal para revisión visual.

Con esa convención, la postura STEP corresponde aproximadamente a S=−3.32072° y E=−2.65551°. El sentido positivo S es horario visto desde arriba, y el de E antihorario. La vista `ver_ceros.py` transforma grados de comando en desplazamientos respecto al STEP; no altera el firmware.

Ejecución desde la carpeta del modelo: `python ver_ceros.py`. Muestra S=E=0 estáticos. Z y muñeca conservan la postura CAD, por lo que no representa el homing completo. También acepta `--hombro` y `--codo` en grados, dentro de los intervalos declarados. No calcula colisiones ni ejecuta dinámica.

Se comprobaron en MuJoCo la alineación de ambos brazos en cero, los sentidos positivos y cinco poses incluyendo los extremos S/E. Resultado en `resultado_ceros_nominales.json`. Falta validar visualmente la referencia nominal, medir el offset Z y relacionar comandos W con orientación de pinza.


## Recorrido Z indicado por el usuario: 177 mm

El usuario indicó un recorrido Z de 17.7 cm (177 mm). Se conserva separado del intervalo 0–180 mm declarado en V6.5: hay una diferencia de 3 mm. Se toma provisionalmente 0–177 mm para el diseño nominal de Z; no se cambió el firmware ni se aplicó ese intervalo al joint CAD porque aún falta ubicar la postura importada respecto al interruptor inferior. El método y la incertidumbre de la medida no se conocen, por lo que no se considera validación física independiente.

La medida pendiente de altura significa: con el carro situado en el interruptor inferior (Z=0), distancia vertical desde la cara inferior de la placa de montaje del robot hasta el centro de la articulación del hombro. Es una referencia geométrica para colocar el brazo a la altura correcta, distinta del recorrido total. Puede obtenerse más adelante con el robot o con un plano que identifique esa postura. No se presupone que el STEP esté en el extremo inferior.

El robot está en la universidad y el usuario no dispone de él ahora. La muñeca permanece fija en la postura CAD; no se identifica esa postura con un comando de servo conocido. Su cero, sentido positivo y recorrido mecánico quedan pendientes hasta disponer de referencias. Esto permite continuar revisando el modelo sin inventar esa calibración.
