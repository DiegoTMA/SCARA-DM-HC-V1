# Banco provisional de hombro y codo

Ejecutar desde esta carpeta, con el entorno MuJoCo activado:

```bash
python simular_codo.py
```

Primero se comprueban siete consignas sin ventana. Si pasan, se abre el visor en la postura extendida S=E=0. Para ejecutar solo la comprobación: `python simular_codo.py --solo-verificar`.

## Controles

- **7:** objetivo del codo +30°.
- **8:** objetivo del codo −30°.
- **9:** objetivo del codo 0°, extendido.
- **6:** pausa/reanudar.

El clic dentro del visor le da el foco para recibir teclas. Los números 0–5 quedan fuera de nuestros controles porque tienen funciones nativas de visibilidad. El usuario ya confirmó que el cambio a 6–9 resolvió las desapariciones en el banco del hombro.

En **Control** aparecen dos deslizadores: **hombro_objetivo_rad** y **codo_objetivo_rad**. Ambos están en radianes, no grados: 0.52 rad equivale aproximadamente a 30°. Dejar el objetivo del hombro en cero para la primera prueba del codo. Este visor mantiene el deslizador del hombro en ±45° y el del codo en ±60°; los límites articulares nominales son ±90° y ±180°, respectivamente.

El brazo azul y la pinza giran respecto al brazo naranja. El hombro está controlado, no bloqueado rígidamente: puede desviarse durante la aceleración del codo y después corregir su posición. Con estos parámetros provisionales se midió una desviación transitoria de unos 2.17° al ordenar E de 0 a +30° y de 4.30° al pasar de +30° a −30°, manteniendo el objetivo S=0. No es evidencia de holgura ni de errores del robot físico.

## Modelo y supuestos

Se añadió un segundo joint y un segundo servo ideal de posición en **scara_v1_codo_dinamico.xml**, preservando el banco anterior del hombro. Las coordenadas S/E son las referencias nominales del firmware: S positivo horario y E positivo antihorario, vistos desde arriba. La postura cero está incorporada en las orientaciones de los cuerpos, separada de los offsets del STEP.

Z, muñeca y apertura siguen fijos en CAD. Se conserva la gravedad y el integrador `implicitfast`, con paso 0.002 s y contactos desactivados. No hay conexión al robot, SAC, ni validación de colisiones.

El codo usa **kp=2 N·m/rad**, **kv=0.3 N·m·s/rad**, amortiguamiento de joint **0.03 N·m·s/rad**, inercia adicional **0.002 kg·m²** y par máximo **±0.8 N·m**. Son valores elegidos para este banco, no identificados en el robot. Se conservan los parámetros provisionales del hombro y las masas e inercias de demostración anteriores. Todo se registra en **parametros_codo_provisionales.json**.

## Comprobaciones realizadas

Se ensayan pares de objetivos (S,E) en grados: (0,0), (0,30), (0,−30), (0,60), (0,−60), (20,30) y (0,0), con tres segundos por segmento: 10,500 pasos, 21 segundos simulados. Se exige error final menor de 0.2° en cada eje y velocidad final menor de 0.2°/s; se comprueban estados finitos, intervalos articulares, pares limitados y ausencia de advertencias de MuJoCo.

También se cotejó el montaje inicial con la geometría anterior y, por separado, las posiciones y orientaciones de las piezas en tres posturas distintas. Se comprobó con un visor simulado que 7/8/9 solo modifican la consigna del codo, y que 6 pausa y reanuda. Se inspeccionó una imagen renderizada con E=30°. Las pruebas pasan en Windows con MuJoCo 3.16.0; falta repetirlas y observar el visor en Ubuntu.

**evaluacion_codo/respuesta.csv** guarda objetivos, ángulos, velocidades y pares de ambos ejes. **resultado.json** registra métricas, versión y hashes; se sobrescriben en cada ejecución. Los errores finales de este banco no representan precisión del robot real. Los picos de desviación de S registrados en segmentos donde también cambia su objetivo incluyen el desplazamiento inicial hacia la nueva consigna; no deben interpretarse como perturbación causada únicamente por el codo.

Para regenerar el XML: `python conversion_sources/preparar_codo_dinamico.py`; después repetir la evaluación.
