# Primera secuencia coordinada de tres ejes

Ejecutar desde esta carpeta con el entorno activado:

```bash
python probar_trayectoria.py
```

El robot virtual ejecuta una secuencia automática de 20 segundos y después queda en pausa hasta cerrar la ventana. **6** pausa/reanuda durante la secuencia. Los deslizadores de Control se actualizan automáticamente: para pruebas manuales, cerrar esta ventana y volver a `simular_z.py`.

El **punto cian** representa la posición prevista del TCP según las consignas y la geometría CAD. El **punto rosa** es el TCP del modelo dinámico. Cuando el controlador tarda en seguir la consigna, los puntos se separan. El cian es solo una marca visual, sin masa, articulación ni contactos; no es un objeto que el robot deba agarrar.

## Secuencia

| Postura | Hombro | Codo | Z virtual |
|---|---:|---:|---:|
| Inicio | 0° | 0° | 50 mm |
| 1 | 0° | 0° | 100 mm |
| 2 | +20° | −30° | 100 mm |
| 3 | −20° | +30° | 130 mm |
| 4 | 0° | 0° | 50 mm |

Cada tramo tiene tres segundos de movimiento con interpolación quíntica de las consignas articulares y dos segundos de espera. La consigna comienza y termina cada tramo con velocidad y aceleración nulas. Esto no obliga al TCP a recorrer líneas rectas en el espacio ni constituye un planificador que evite obstáculos. No se escriben posiciones articulares durante la trayectoria: solo se inicializa la postura una vez y después se aplican consignas a los actuadores y se avanza `mj_step`.

Se conserva la dinámica provisional, el cero Z virtual y los límites anteriores. Muñeca y apertura siguen fijas. No hay SAC, conexión al robot ni comprobación de colisiones.

## Registros y resultados

Para repetir sin abrir visor:

```bash
python probar_trayectoria.py --sin-visor
```

**evaluacion_trayectoria/respuesta.csv** guarda los 10,000 pasos: consignas, articulaciones alcanzadas, TCP previsto y alcanzado, diferencia cartesiana y fuerzas/pares. **resultado.json** guarda las métricas, versiones y hashes de fuentes. Se sobrescriben en cada ejecución. Si se cierra el visor antes de completar, se guardan los datos disponibles con estado `interrupted`.

La posición prevista se obtiene mediante una suma independiente de vectores CAD rotados, con las mismas referencias nominales S/E y el desplazamiento Z virtual. Después de cada paso se actualiza la cinemática para medir el TCP correspondiente a las posiciones ya integradas.

**endpoint_checks_passed** significa que se completó la secuencia y se cumplieron las tolerancias al final de cada espera: 0.2° en giros, 0.2 mm en Z, 1 mm en TCP y velocidades finales menores de 0.2°/s y 0.2 mm/s. No significa que el seguimiento durante todo el movimiento sea preciso. No se ha fijado una tolerancia de seguimiento para el recorrido.

En Windows con MuJoCo 3.16.0 se cumplieron las tolerancias finales, pero durante la secuencia la diferencia máxima entre TCP previsto y simulado fue **55.66 mm** y la RMS **16.67 mm**. Ese desfase queda registrado para estudiar el controlador provisional; no se atribuye a una causa concreta sin analizar los registros. No debe confundirse con la diminuta diferencia numérica de la comprobación geométrica anterior: allí se comparaban dos cálculos para la misma postura; aquí se comparan la consigna cambiante y la respuesta dinámica.

Se repitió el ensayo con iguales entradas y los CSV/JSON resultaron idénticos. Se inspeccionó un render de la marca y el montaje; falta la ejecución del usuario en Ubuntu. Las cifras no son precisión medida, estabilidad demostrada ni capacidad de seguimiento del robot real.

Los modelos manuales anteriores permanecen separados. La siguiente etapa es examinar el seguimiento de este controlador como referencia y definir el contrato del entorno Gymnasium para SAC: observaciones, acciones, tiempo de control, objetivos y criterios de evaluación. Los parámetros mecánicos que faltan siguen pendientes de identificar.
