# Primer actuador simulado del hombro

Desde Ubuntu, dentro de esta carpeta y con el entorno activado:

```bash
python simular_hombro.py
```

Primero ejecuta una comprobación automática sin visor y guarda su resultado. Si pasa, abre el SCARA quieto, con hombro y codo extendidos. Ahora sí se avanza la física mediante `mj_step`: la consigna del motor genera par y el brazo tarda en alcanzar su objetivo.

## Prueba manual

Haz clic dentro del visor para darle el foco. Tecla **7**: objetivo +30°; **8**: −30°; **9**: regresar a cero. **6** pausa/reanuda el avance de la física. Cierra la ventana para terminar.

En el panel derecho, despliega **Control**. Debe aparecer **hombro_objetivo_rad**. Su valor es un objetivo angular en **radianes**: 0.52 rad equivale aproximadamente a +30°, −0.52 a −30°, y 0 a cero. El intervalo del deslizador se restringe a ±45° (aproximadamente ±0.7854 rad) para esta demostración. El joint conserva el intervalo nominal de comandos ±90° revisado antes. Esto no verifica ausencia de colisiones.

La terminal muestra tiempo simulado, objetivo y ángulo alcanzado. Al variar la consigna solo debe girar el hombro: el codo conserva la extensión nominal, Z permanece a la altura CAD, y la muñeca y la apertura conservan su postura CAD. No se asigna a Z ni a la muñeca un comando físico conocido.

Para repetir solo la evaluación, sin ventana:

```bash
python simular_hombro.py --solo-verificar
```

## Alcance de esta prueba

El XML **scara_v1_hombro_dinamico.xml** está separado de los modelos geométricos anteriores. Solo tiene un grado de libertad y un actuador. Se hornearon las rotaciones nominales de cero en los cuerpos del hombro y codo; el joint del hombro usa sentido positivo horario visto desde arriba y q=0 para el cero nominal del robot. No se reutiliza el offset articular del STEP como si fuera una coordenada del firmware.

Es un **servo ideal de posición con amortiguamiento y par limitado**, útil para comprobar el mecanismo de control de MuJoCo. No reproduce todavía el motor paso a paso, su driver, el reductor, la holgura, la elasticidad ni la pérdida de pasos del robot real. La sección `position` aplica control proporcional y amortiguamiento; se eligió `implicitfast` para integrar esa respuesta. Referencia: [actuadores de posición en la documentación oficial](https://mujoco.readthedocs.io/en/latest/XMLreference.html#actuator-position).

Todos los parámetros dinámicos de esta prueba son **supuestos de demostración**:

| Parámetro | Valor provisional |
|---|---|
| Masas asociadas a brazo 1, brazo 2 y muñeca/pinza | 0.5, 0.4 y 0.2 kg |
| Inercias isotrópicas en sus centros de masa | 0.002, 0.001 y 0.0005 kg·m² por eje |
| Centros de masa | Mitad de vectores geométricos indicados en el JSON |
| Ganancia proporcional | 4 N·m/rad |
| Amortiguamiento del servo | 0.8 N·m·s/rad |
| Amortiguamiento del joint | 0.05 N·m·s/rad |
| Inercia adicional del joint | 0.005 kg·m² |
| Par del actuador limitado | ±1.5 N·m |
| Paso de física | 0.002 s |

Los valores se detallan en **parametros_hombro_provisionales.json**; no proceden de un pesaje, identificación experimental ni de una ficha del motor. Reemplazan explícitamente los antiguos valores de relleno para este banco. La gravedad está activada, pero al girar solo alrededor de un eje vertical y tener Z fijo no se está comprobando la capacidad de elevar o sostener la carga. Los contactos están desactivados y no hay conexión al robot ni entrenamiento SAC.

## Evaluación y evidencia

La evaluación recorre objetivos 0°, +30°, −30° y 0°, con tres segundos simulados por segmento. Comprueba convergencia a menos de 0.2° y velocidad final menor de 0.2°/s, par dentro de ±1.5 N·m, estados finitos, rango articular y ausencia de advertencias del motor físico. Comprueba también que el montaje inicial coincide con la referencia geométrica previa y que los cambios de objetivo no se resuelven con un salto instantáneo de posición.

**evaluacion_hombro/respuesta.csv** guarda objetivo, posición, velocidad y par durante 6,000 pasos; **resultado.json** registra métricas, versión y hashes del programa, modelo y parámetros. Cada ejecución sobrescribe esos dos archivos. El ensayo pasa con MuJoCo 3.16.0 en Windows; queda por ejecutar en Ubuntu. También se probaron por separado ambos extremos del deslizador ±45°.

Estas pruebas verifican el banco provisional en esas condiciones; no demuestran estabilidad o precisión del robot real. El modelo geométrico original, el firmware V6.5 y el modelo v2 permanecen separados.

Para regenerar el banco desde sus fuentes: `python conversion_sources/preparar_hombro_dinamico.py`. Después hay que repetir la evaluación, especialmente si se cambian las referencias o los parámetros.


## Corrección de visibilidad al pulsar números

El usuario confirmó en Ubuntu el movimiento del hombro entre ±30° y el deslizador de Control. Detectó que al pulsar números desaparecían piezas: los atajos 0–5 de la interfaz nativa alternan grupos geométricos además de ejecutar nuestro callback. Se corrigió el bucle para mantener visibles todos los grupos de piezas después de sincronizar el visor. Los comandos 0, 1 y 2 se conservan. La misma corrección se aplicó al visor geométrico anterior.

Se verificó el manejo con un visor simulado que oculta grupos al recibir cada tecla: los tres comandos conservan sus objetivos y restauran la visibilidad. La confirmación visual final queda pendiente de ejecutar la actualización en Ubuntu. No se modificaron parámetros dinámicos ni el XML.


## Actualización tras revisar el video del usuario

La grabación de 17.8 s muestra cambios de consigna y regreso al centro, pero aún aparece una ocultación breve del brazo naranja alrededor de 11.3 s. No se ha identificado mediante hash qué revisión exacta ejecutó el usuario. Restaurar visibilidad cada iteración no evita que la interfaz llegue a dibujar un grupo oculto antes de esa restauración.

Los atajos vigentes ahora son **7: +30°, 8: −30°, 9: cero, 6: pausa/reanudar**. Sustituyen a 0/1/2/P para evitar atajos nativos; 0–5 se usan para visibilidad y P también tiene una función de visualización nativa. Véase la [tabla oficial de atajos](https://github.com/google-deepmind/mujoco/blob/main/doc/programming/samples.rst). El deslizador sigue igual. Se verificaron los cuatro controles con un visor simulado; falta la comprobación visual en Ubuntu de esta revisión. No se cambiaron los parámetros físicos.
