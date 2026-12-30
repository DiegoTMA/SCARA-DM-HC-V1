# Comprobación geométrica reproducible del v1

Desde la carpeta `scara_v1_cad_articulado`, con el entorno MuJoCo activado:

```bash
python evaluar_geometria.py
```

No abre una ventana. Produce `poses_tcp.csv` y `resultado.json` en esta carpeta. Para conservar otro ensayo puede indicarse `--salida otra_carpeta`. La semilla predeterminada es 20261020 y puede elegirse con `--semilla`.

La evaluación incluye nueve combinaciones de extremos/cero de hombro y codo y mil pares aleatorios uniformes dentro de los intervalos de comando. Compara el TCP calculado por MuJoCo con una suma independiente de vectores CAD rotados alrededor del eje vertical. Comprueba también que los comandos transformados quedan dentro de los intervalos del XML. La tolerancia numérica es 1e-9 m.

Z y muñeca permanecen en la postura importada del CAD. No se asigna a esas posiciones un comando físico conocido. Los ceros S/E y la orientación de la base son las referencias nominales documentadas en `ceros_y_limites_v1.json`.

El JSON registra versiones, semilla, métricas y SHA-256 del programa, XML, referencias y mallas para identificar los datos de cada ejecución. Los archivos de resultados se sobrescriben al usar la misma carpeta. En Windows se repitió la ejecución con igual semilla y los resultados CSV y JSON fueron idénticos. Entre plataformas puede variar el último decimal; la tolerancia permite comparar la coherencia numérica.

**Qué demuestra:** el ensamblaje y las conversiones producen posiciones del TCP coherentes con los ejes y puntos CAD utilizados como referencia. Ambos cálculos comparten esa geometría de entrada; no constituye una medición independiente del montaje físico.

**Qué falta:** colisiones y espacio libre, dinámica, motores y transmisiones, referencia física Z y calibración de muñeca. Algunas poses muestreadas pueden atravesar piezas porque los contactos están desactivados. No interpretar estas poses como objetivos autorizados para el robot real, ni la diferencia numérica como precisión física, estabilidad o desempeño de SAC. No se ejecuta entrenamiento ni se conecta hardware.

Después de reproducir esta evaluación en Ubuntu, la siguiente etapa es preparar un modelo dinámico separado con accionamientos y supuestos documentados, empezando por un eje. Los valores inerciales de relleno del visor actual no son parámetros medidos del robot.
