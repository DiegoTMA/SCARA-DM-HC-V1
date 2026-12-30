# Datos del SCARA v1: identificación y pesaje

La familia de todos los motores paso a paso es NEMA 17 de StepperOnline, según el usuario. Algunas etiquetas indican 17HS15-1504S-X1; otros motores no tienen un código confirmado. Falta relacionar cada etiqueta con hombro, codo o Z. No se asignan automáticamente sus especificaciones a todos los motores.

La ficha del 17HS15-1504S-X1 declara 0.45 N·m de par de mantenimiento, 1.5 A/fase, 1.8° por paso y 54 g·cm² de inercia de rotor (5.4×10⁻⁶ kg·m²). No son par dinámico de salida, corriente realmente ajustada en el driver ni valores confirmados para motores sin identificar. [Ficha del fabricante](https://omc-stepperonline.com/download/17HS15-1504S-X1.pdf).

El módulo de la segunda foto está rotulado A4988; se observan dos resistencias R100. El fabricante del portador, el marcado del chip, corriente ajustada y estados MS1/MS2/MS3 siguen pendientes. La tercera foto muestra un interruptor mecánico de final de carrera. La fuente se registra como 12 V, 300 W según el usuario; no fija por sí sola la corriente por fase del motor.

## Pesos por conjuntos que se mueven juntos

Usar gramos o kilogramos y anotar qué se incluyó. Para el modelo articulado se necesitan conjuntos sin superponer:

| Conjunto | Incluir | Excluir |
|---|---|---|
| Carro móvil Z | Piezas que suben con Z pero no giran con el hombro; motores, reductores y soportes sujetos a ese carro | Columna/base fijas y conjuntos de brazos indicados abajo |
| Primer brazo | Piezas que giran con el primer brazo entre hombro y codo, con sus componentes sujetos | Segundo brazo y conjunto de muñeca/pinza |
| Segundo brazo | Piezas que giran con el segundo brazo, componentes y soportes sujetos a él | Conjunto que gira independientemente con la muñeca/pinza |
| Muñeca/pinza móvil | Piezas que giran con la muñeca, servo de apertura si va en ella, dedos y herrajes | Objeto transportado; componentes del servo de giro que quedan fijos al segundo brazo |
| Base/columna fija | Base, columna y componentes montados en la parte fija | Todo el conjunto móvil y cualquier fuente externa que no esté montada sobre el robot |

Asignar cada motor/reductor según dónde está sujeto y qué conjunto transporta físicamente su masa, no solo por el eje que acciona. Incluir herrajes, rodamientos y componentes comerciales que pertenecen al conjunto. Los cables se pueden registrar aparte si su reparto es incierto.

No hace falta conseguir todos los pesos desmontando el robot ahora. Sirven pesos existentes de piezas/conjuntos o estimaciones del laminador claramente etiquetadas. Si se facilita un peso acumulado, indicar exactamente qué incluye. Por ejemplo, para conjuntos anidados compatibles:

- G = muñeca/pinza.
- EG = segundo brazo + G.
- SEG = primer brazo + EG.
- ZSEG = carro + SEG.

Entonces las masas separadas son G, EG−G, SEG−EG y ZSEG−SEG. Estas diferencias solo son válidas si se pesaron conjuntos realmente anidados con los mismos accesorios y sin omisiones. No volver a sumar esos pesos acumulados como si fueran piezas distintas.

PLA-CF y PLA básico no bastan para fijar masas o inercias de impresiones: registrar relleno, paredes, material/marca y datos del laminador si se dispone de ellos. Los volúmenes macizos CAD no representan necesariamente las piezas impresas. Masas medidas más geometría/materiales justificados permitirán estimar COM e inercias, marcando la incertidumbre.

## Carga y apoyo de la base

El usuario indica aproximadamente 500 g con el robot sin anclar, cerca del límite de estabilidad. Se conserva como observación de esa condición y postura, no como carga nominal validada ni como límite seguro para movimientos dinámicos. No se conoce la carga admisible anclado y no se extrapola automáticamente a ella.

Los modelos actuales tienen la base fija al mundo y contactos desactivados; no simulan vuelco ni deslizamiento del apoyo real. Para estudiar ese problema se necesitan masa del robot sin objeto, distribución de masa, dimensiones de la huella de apoyo, superficie y condiciones de montaje. La masa de base/columna importa aquí aunque no participe en la inercia móvil de los brazos.

## Husillo y configuración de pasos

El avance de 1 mm/vuelta es un recuerdo tentativo. V6.5 declara 200 pasos completos/vuelta, MICROSTEP=2 y 200 pasos/mm para Z. Si hubiera accionamiento directo, 1 mm/vuelta y medio paso real, corresponderían 400 pulsos/mm; el valor del código sería compatible con 2 mm/vuelta bajo esas mismas hipótesis. Esto identifica una comprobación pendiente, no demuestra qué dato es incorrecto. Confirmar avance, microstepping real y transmisión Z antes de modificar parámetros. No confundir separación entre filetes con avance por vuelta en un husillo de varias entradas.

## Velocidades de V6.5

Se revisaron `RobotConfig.h` y `ScaraController.cpp`. El constructor declara 4000 pasos/s para S, E y Z; aceleraciones 4000, 4000 y 3000 pasos/s², respectivamente. Con las conversiones del código serían aproximadamente 101.02°/s y 101.02°/s² para S/E, y 20 mm/s y 15 mm/s² para Z. Esas conversiones dependen de reducciones y microstepping que faltan confirmar.

La EEPROM puede reemplazar esos valores; también los comandos V/Q y el factor F alteran la configuración. Por eso se necesita el estado actual VEL/ACC/F de la interfaz que ya utilicen. En el código revisado, P llama a `sendStatusSerial` para informar estado; no se ha enviado ningún comando al robot ni se solicita abrir/reiniciar una conexión para obtenerlo. Las velocidades configuradas no son curvas de par–velocidad ni prueba de que el robot alcance esos valores bajo carga.

Los datos se guardan estructurados en `hardware_v1_pendiente.json` y `velocidades_v1_fuente.json`. No se modificó ningún XML, firmware o parámetro dinámico de demostración con esta información todavía incompleta.
