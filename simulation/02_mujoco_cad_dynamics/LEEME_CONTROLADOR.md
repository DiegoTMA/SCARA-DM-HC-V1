# Comparación del seguimiento antes de SAC

Ejecutar con el entorno activado:

```bash
python comparar_controladores.py
```

Primero ejecuta dos evaluaciones sin ventana: controlador base y controlador con referencia de velocidad. Imprime las métricas y abre la secuencia de 20 s con el controlador mejorado. **6** pausa/reanuda; al terminar queda en pausa hasta cerrar. El punto cian sigue siendo la misma posición geométrica prevista y el rosa el TCP del modelo.

Para comparar sin ventana: `python comparar_controladores.py --sin-visor`. Para abrir directamente la secuencia compensada: `python probar_trayectoria.py --controlador velocidad`. El comando anterior `python probar_trayectoria.py` conserva por defecto el controlador base.

## Diagnóstico del banco provisional

En el ensayo base de 10,000 pasos no se observaron muestras saturadas: picos de hombro/codo/Z de aproximadamente 0.0568 N·m, 0.0297 N·m y 22.705 N, frente a límites de 1.5 N·m, 0.8 N·m y 80 N. Esto no respalda atribuir el desfase de esta trayectoria a falta de fuerza o par de los actuadores configurados.

Los errores máximos articulares fueron 5.37° de hombro, 6.19° de codo y 5.80 mm de Z. Durante los movimientos, el error y la velocidad deseada presentan correlaciones superiores a 0.99. La correlación por sí sola no demuestra una causa; la forma del controlador y la comparación que modifica únicamente la referencia de velocidad permiten comprobar su contribución.

El servo base aplica `kp × (u − q) − kv × velocidad_actual`, más la compensación de peso ya existente para Z. Al enviar solamente `u = posición_deseada`, el amortiguamiento se opone también al movimiento que queremos realizar. El servo de posición de MuJoCo configura esos términos mediante sus parámetros de ganancia y sesgo. [Documentación oficial](https://mujoco.readthedocs.io/en/3.2.6/XMLreference.html#actuator-position).

## Cambio probado

Se calcula analíticamente la velocidad de la misma interpolación quíntica y se envía:

`u = posición_deseada + (kv/kp) × velocidad_deseada`

Mientras la entrada no se recorte, esto equivale a:

`fuerza_o_par = kp × error_posición + kv × error_velocidad + compensación_peso_Z`

Los cocientes kv/kp existentes son 0.2 s para hombro, 0.15 s para codo y 0.1125 s para Z. No son parámetros ajustados mediante búsqueda: se obtienen de las ganancias del modelo. Se conservan masa, inercia, amortiguamiento pasivo, gravedad, fuerzas máximas, intervalos articulares/de comando, paso físico y duración. La trayectoria y el cálculo del punto cian permanecen idénticos; no se mide contra una referencia desplazada para favorecer la comparación. No se escriben posiciones durante la ejecución ni se aplican fuerzas externas adicionales.

En Control ahora se ven **entradas compensadas del servo**, que pueden adelantarse a las posiciones geométricas previstas. No son el nuevo cero ni una ampliación de límites. El programa recorta estas entradas a los mismos intervalos anteriores y registra cuántas muestras requirieron recorte. En esta trayectoria no hubo recorte ni saturación en ninguno de los dos modos. En esperas, la velocidad deseada es cero y la entrada vuelve a la posición de referencia.

## Resultados locales, MuJoCo 3.16.0

| Métrica de TCP durante toda la secuencia | Base | Con velocidad deseada |
|---|---:|---:|
| Diferencia máxima | 55.66 mm | 7.97 mm |
| RMS | 16.67 mm | 2.32 mm |

Reducciones de aproximadamente 85.7 % y 86.1 %, respectivamente. Ambos ensayos cumplieron las tolerancias al final de cada tramo. Se mantiene un error transitorio; esta comparación no demuestra precisión física ni que el controlador esté validado para otros recorridos o cargas.

La compensación no utiliza un modelo completo de aceleraciones o fuerzas acopladas. Antes de atribuir el error restante a un componente concreto, se deben analizar nuevos ensayos. Las masas y las referencias físicas siguen siendo provisionales y los contactos están desactivados. No se ha entrenado SAC ni se ha conectado el robot.

## Evidencia y comprobaciones

**comparacion_controladores/** contiene `base/` y `velocidad/`, cada uno con CSV y JSON. `comparacion.json` guarda las dos evaluaciones, el análisis de errores, versiones, hashes y reducciones. `seguimiento.png` muestra las curvas locales de comparación. `reproduccion_visual/` guarda una ejecución visual aparte, para que cerrar el visor antes de tiempo no sustituya los datos numéricos de comparación.

Se comprobaron: firmas iguales de masas/inercias/ganancias/límites antes y después de ambos ensayos; referencias y tiempos idénticos muestra por muestra; derivadas analíticas frente a diferencias finitas; entradas sin compensación durante esperas; ausencia de recorte y de saturación. La comparación completa pasa en Windows. Falta repetirla en Ubuntu y registrar sus resultados. Los CSV/JSON de cada carpeta se sobrescriben al repetir; la gráfica incluida corresponde al ensayo local descrito, no se regenera automáticamente en Ubuntu.
