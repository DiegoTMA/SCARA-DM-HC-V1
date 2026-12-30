# Retomar SCARA: ajuste manual de propiedades en Inventor

Fecha de cierre: 2026-10-27. El usuario termina por hoy y continuara manana.

## Preferencia del usuario
El usuario maneja Inventor para aprender y quiere instrucciones paso a paso. NO controlar su PC ni usar automatizacion de UI. Puede leerse/escribirse documentacion del proyecto segun autorizacion existente.

## Archivos y estado de guardado
Ensamblaje de analisis: Conjunto_movil_Z_analisis.iam, en Escritorio/archivos scara entrenamiento/Scara DM-HC V1.2/Scara DM-HC V1.2. Copias de componentes _CPY. Reabierto satisfactoriamente en Inventor Professional 2027 tras error de version al abrir antes.
El usuario debe guardar los cambios actuales; no se verifico el guardado final de esta sesion ni se reabrio el modelo ajustado. Si aparecen errores LocalDocs, no afirmar que todo quedo guardado. Los informes estan registrados en outputs.

## Mediciones y criterios
Pesajes acumulados fisicos: A pinza completa y soporte 180 g; B segundo brazo con pinza sin planetario 508 g; C brazo completo sin carro con planetario codo, excluye planetario hombro 1392 g; D todo lo que sube y baja con carro, planetario hombro, excluye base, columna, motor Z y husillo 2374 g.
Grupos derivados: A=180; B-A=328; C-B=884; D-C=982 g. No son cuatro pesajes independientes de grupos separados.
Usuario peso un NEMA17 que considera identico: 287 g. Cable incluido pendiente. El material compartido afecto dos motores moviles; usuario identifica uno en primer brazo y otro en carro. No afecta motor Z fijo fuera de ensamblaje.
Usuario peso UN servo: 38 g. El segundo se supone identico segun usuario. Este dato REEMPLAZA 55 g nominales inicialmente usados. Modelo fisico MG995/MG996R no confirmado.
Usuario autoriza usar estimaciones para restantes piezas; no pedir de nuevo pesaje de montura.

## Materiales aplicados y confirmados por informes
- Stepper Motor Nema 17__CPY.ipt: Motor_NEMA17_equivalente, densidad 3.517744 g/cm3, objetivo 287 g. Dos ocurrencias cambiaron juntas.
- MG995_CPY.ipt: Servo_38g_equivalente, 1.237407 g/cm3, objetivo 38 g cada uno. Cambio 55->38 en dos servos confirmado por masa de pinza.
- Extremo Efector_CPY y grbk_CPY: montura/mecanismo con densidad equivalente 0.768503 g/cm3; reparto de 104 g por volumen (montura 60.492 g, mecanismo 43.508 g), dos servos 76 g. Materiales Montura_pinza_estimada y Mecanismo_pinza_estimado.
- Segundo brazo: cuerpo identificado en captura como Brazo1_CPY_CPY:1 (fisicamente segundo brazo; no confiar en nombre Brazo1) y CoverArm2_CPY:1. Densidad 0.612684 g/cm3, material Segundo_brazo_estimado. Hubo ajuste solo tapa al principio y luego se corrigio cuerpo. Total B confirmado 1.120 lbmass ~508 g.
- Primer brazo: Brazo_CPY:1 y Cover Arm1_CPY:1. Material Primer_brazo_estimado, densidad 0.869116 g/cm3. Total C confirmado 3.069 lbmass ~1392 g.
Los materiales equivalentes son ajustes uniformes de geometria, NO masas individuales medidas ni validacion fisica de COM/inercia. Los valores mecanicos Generic (Young etc.) no se han calibrado y no deben presentarse como propiedades reales.

## Informes finales por grupos
- outputs/inventor_pinza_180g_ajustada.json: A, 0.397 lbmass; COM CAD pulgadas [-17.803,6.750,-1.443], tensores completos registrados.
- outputs/inventor_codo_508g_ajustado.json: B, 1.120 lbmass; COM pulgadas [-14.360,8.080,-1.483].
- outputs/inventor_brazo_sin_carro_1392g_ajustado.json: C, 3.069 lbmass; COM pulgadas [-10.384,9.566,-1.603].
- outputs/inventor_conjunto_Z_antes_ajuste_carro.json: D actual 2.217 kg, COM mm [-175.175,246.894,-43.879]. Falta ~157 g para D=2.374 kg. Grupo carro D-C actual~825 g, objetivo982 g.
- Todos los tensores usan convencion negative integral. Informes por ocurrencia usan coordenadas del ensamblaje; informe abierto de pieza puede usar coordenadas locales. No restar inercias respecto a COM sin marcos comunes/traslados, no usar tensores acumulados por articulacion.
- outputs/centros_masa_v1_estimados.json es HISTORICO previo a ajustes de materiales. NO mezclarlo con informes nuevos.

## Revision del carro pendiente
Datos leidos, SIN cambiar materiales:
- Shoulder_CPY: Generic 1 g/cm3, volumen189922.130 mm3, ~189.922 g. outputs/inventor_carro_Shoulder_antes_estimacion.json.
- Planetario del hombro PLanetary Gearbox_CPY1:1 fuera del brazo: densidad1, volumen191587.878 mm3, ~191.588 g. outputs/inventor_planetario_hombro_antes_estimacion.json.
- V Wheel_CPY:1: Generic1, volumen4357.333 mm3, ~4.357 g por rueda; no usar masa0.010 lbmass redondeada para calcular densidad. outputs/inventor_rueda_V_antes_estimacion.json. Verificar numero de ocurrencias antes de sumar (capturas muestran10).

ULTIMA INSTRUCCION AL USUARIO, AUN SIN RESPUESTA:
Obtener iProperties > Physical > Clipboard de los dos rodamientos del arbol principal, FUERA de brazo completo sin carro:
1. bearing_6817_CPY:1
2. 6302 bearing_CPY:1
Pueden pegar ambos informes en un mensaje. No cambiar materiales aun: algun rodamiento puede compartir archivo con uno del brazo y modificar C que ya esta ajustado. Con esos datos terminar una estimacion defendible del carro sin atribuir automaticamente los157 g solo al plastico.

## No realizado
No se ha modificado el XML de MuJoCo con estos ajustes, ni se ha simulado nuevo banco ni entrenado SAC. MuJoCo anterior conserva masas provisionales. Antes de exportar hay que verificar marcos, separar cuerpos articulados/servos/partes de reductores y validar tensores. Copia de entrega ZIP previa a estos ajustes tampoco los incluye.
