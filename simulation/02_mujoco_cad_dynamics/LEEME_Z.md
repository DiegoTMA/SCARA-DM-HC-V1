# Banco provisional Z, hombro y codo

Desde esta carpeta con el entorno MuJoCo activado:

```bash
python simular_z.py
```

Primero ejecuta la comprobación sin ventana. Si pasa, abre el visor con Z a **50 mm del cero virtual** y hombro/codo en cero. Para comprobar sin visor: `python simular_z.py --solo-verificar`.

## Controles

- **7:** aumentar el objetivo Z en 30 mm, hasta el límite superior.
- **8:** disminuirlo en 30 mm, hasta el inferior.
- **9:** objetivo Z de 50 mm.
- **6:** pausa/reanudar.

En **Control** aparecen hombro, codo y **z_objetivo_m**. Los dos primeros siguen en radianes; Z está en **metros**: 0.100 significa 100 mm. El intervalo Z es 0 a 0.177 m. Hombro y codo conservan sus anteriores límites de demostración ±45° y ±60°. Las teclas ahora controlan Z; los giros se pueden cambiar con sus respectivos deslizadores.

Mirar el modelo de lado para distinguir la elevación. Deben subir o bajar juntos el carro, ambos brazos, la muñeca y la pinza; la columna y la base permanecen fijas. La muñeca y la apertura siguen fijas respecto a su montaje.

## Qué significa el cero virtual

Se ha elegido **la altura del CAD como Z=0 provisional** para poder probar un recorrido ascendente de 177 mm. Esto es una convención del banco, no la identificación del interruptor físico ni una medición de la postura STEP. La altura de todo ese intervalo respecto a la mesa sigue pendiente de la medida del usuario en la universidad. El visor arranca 50 mm por encima de esa referencia provisional.

Los 177 mm proceden del recorrido indicado por el usuario. El firmware V6.5 conserva su declaración de 180 mm; no se cambió el firmware ni se conectó el robot. Los números del control Z no deben enviarse al hardware como coordenadas ya calibradas.

## Actuación y supuestos

**scara_v1_z_dinamico.xml** es un modelo separado con tres grados de libertad y tres actuadores. Conserva los supuestos del hombro y codo y añade una masa de carro de demostración de 1.2 kg, COM en el origen de su cuerpo e inercias isotrópicas de 0.005 kg·m². Con las masas previas de 0.5, 0.4 y 0.2 kg, la masa móvil supuesta es 2.3 kg. No es un pesaje ni una estimación del CAD con materiales identificados.

El actuador Z aplica una fuerza lineal ideal en el carro:

`F = limitar[800 × (objetivo − posición) − 90 × velocidad + 22.563, −80, +80] N`

Posición en metros y velocidad en m/s. Los 22.563 N son compensación explícita del peso de la masa supuesta de 2.3 kg con gravedad 9.81 m/s². Se implementa con ganancia fija y sesgo afín en un actuador `general`; la fuerza total, incluida la compensación, está limitada. Referencia: [actuador general de MuJoCo](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-general).

El joint añade amortiguamiento de 5 N·s/m e inercia equivalente de 0.1 kg. Se mantiene `implicitfast` con paso 0.002 s y gravedad activa. Todos estos valores están documentados en **parametros_z_provisionales.json** y son provisionales. No representan el husillo, su paso/eficiencia, el motor, su driver, una relación de transmisión, freno, fricción identificada ni potencia disponible. Que este actuador ideal sostenga el brazo no demuestra que el motor real pueda hacerlo.

Los contactos permanecen desactivados: no se ha validado que las piezas no se atraviesen durante el recorrido.

## Evaluación

Se cotejan las geometrías en tres poses con la referencia previa. Se verifica que la fuerza estática Z compensa el peso supuesto a una altura interior; al desactivar temporalmente los actuadores, se comprueba caída durante 0.02 s. Después se restaura la actuación y el estado inicial.

Se ensayan siete consignas durante tres segundos cada una: Z=50, 120, 20, 177 y 0 mm con S=E=0; luego Z=80 mm con S=20° y E=30°; y regreso a Z=50 mm con S=E=0. Se exigen errores finales menores de 0.2° en giros y 0.2 mm en Z, velocidades finales menores de 0.2°/s y 0.2 mm/s, estados finitos, intervalos articulares y fuerzas/pares limitados. Se comprueba ausencia de advertencias de MuJoCo.

**evaluacion_z/respuesta.csv** guarda los 10,500 pasos y **resultado.json** registra métricas, versión y hashes. Se sobrescriben al repetir la prueba. Pasó en Windows con MuJoCo 3.16.0; la comprobación estática dio 22.563 N y al desactivar actuación la caída fue aproximadamente 2.03 mm en 0.02 s. Son resultados de este banco supuesto, no medidas del robot. También se comprobaron las teclas, el recorte del objetivo a 0–177 mm y pausa/reanudación mediante un visor simulado; se inspeccionó una imagen renderizada a Z=150 mm. Falta la ejecución y revisión visual del usuario en Ubuntu.

El generador es `conversion_sources/preparar_z_dinamico.py`. Los modelos anteriores permanecen separados. Este paso no entrena SAC ni implementa conexión ROS al hardware.
