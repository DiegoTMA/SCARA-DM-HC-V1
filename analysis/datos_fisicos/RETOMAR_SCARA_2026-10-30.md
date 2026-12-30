# Continuacion SCARA: masas estimadas en Inventor cerradas

Fecha: 2026-10-30.

Usuario controla Inventor manualmente para aprender: NO controlar PC/UI. Guiar paso a paso. No volver a pedir pesajes de montura: autorizo estimaciones.

## Estado actual
Usuario aplico material RuedaV_y_herrajes_estimados (densidad 4.006426 g/cm3) a V Wheel_CPY.ipt. Se distribuyeron131g de masa pendiente entre10 ruedas y sus herrajes representados como masa equivalente. NO son pesos reales individuales ni densidad del nylon. Esta distribucion es una hipotesis de ubicacion del peso no modelado.
Informe final D Conjunto_movil_Z_analisis:2.374kg, COM CAD[-160.538,247.153,-44.363]mm, tensor completo en outputs/inventor_conjunto_Z_2374g_ajustado.json.
C brazo completo sin carro:3.073lbmass~1393.889g, frente a1392g medidos; diferencia~1.9g aceptada en estimacion. Informe outputs/inventor_brazo_sin_carro_tras_tuerca_polea.json. B1.120lbmass~508g; A0.397lbmass~180g.
No se verifico guardado final de archivos nativos de la sesion. Pedir al usuario guardar piezas y ensamblaje conCtrl+S. Errores antiguosLocalDocs no reaparecieron en esta secuencia; si ocurren no afirmar guardado correcto.

## Correcciones recientes respecto a nota2026-10-27
6817 es una PIEZA IMPRESA3D confirmado por usuario, no rodamiento comercial. AntesAluminum6061rho2.7; ahora Rodamiento6817_impreso_estimado rho1g/cm3,36.930g estimados. Archivo compartido con brazo, cambio afecto C y D.
6302 es rodamiento METALICO; ahora Rodamiento6302_acero_estimado rho7.85g/cm3,82.817g estimados, no masa pesada.
Tuerca husillo es BRONCE segunusuario, ahora Tuerca_bronce_estimado rho8.8g/cm3,13.566g estimados.
PoleaGT2 es probablementeALUMINIO, ahora Polea_aluminio_estimado rho2.7g/cm3,3.317g estimados. Dos ocurrencias compartidas (carro y brazo).
RuedasV compradas de recubrimiento plastico posiblemente nylon con rodamientos metalicos, no impresas. Masa individual no medida; material equivalente absorbe masa pendiente de herrajes/otros detalles.
Primer brazo/tapa reajustados a rho1.045696g/cm3 tras cambio del6817. Luego la polea aumento C~2g; no insistir en recalibrar por esta diferencia pequena.
Motor287g pesado uno identico, dos ocurrencias; servo38g pesado uno, segundo supuestoidentico. Los55g nominales quedaron obsoletos.

## Auditoria y conversion realizadas
Script work/auditar_propiedades_inventor_ajustadas.py (Python+numpy).
Resultado outputs/propiedades_grupos_v1_estimadas_SI.json.
Se separaron grupos de pesaje A,B-A,C-B,D-C mediante primeros momentos y tensores trasladados a origen comun. Se reconstruyeron tensores al origen desdeCOM y masas reportadas para mantener consistencia ante redondeo. Luego se escalaron uniformemente a masas de grupos derivados de pesajes:0.180,0.328,0.884,0.982kg. Total2.374kg.
Comprobaciones pasadas: tensores definidos positivos para los cuatro grupos e inecuaciones triangulares de momentos principales. No representan validacion fisica de las distribuciones estimadas.
COM CAD mm estimados de grupos separados:
A pinza+soporte[-452.196,171.450,-36.652]
B-A segundo brazo[-316.724,223.782,-38.226]
C-B primer brazo+planetario codo[-199.323,266.221,-42.824]
D-C carro+planetario hombro[-19.635,251.648,-49.224]
Conversion CAD->mundo usada=(X,-Z,Y) y mm->m.
Hipotesis: informes con misma pose y marco de ensamblaje (Copy mantuvo posiciones). Transformaciones nativas no inspeccionadas independientemente. No confundir marcos locales de piezas abiertas con ocurrencias.

## Siguiente etapa
NO se ha cambiado el XML ni corrido MuJoCo con estos parametros. Los grupos de pesaje todavia deben mapearse a cuerpos rigidos: pinza incluye soporte y cuerpo de servo de muneca que pueden pertenecer al segundo brazo, salidas y carcasas de planetarios pueden cruzar ejes. No usar automaticamente los4grupos como4cuerpos sin revisar montaje.
Verificar marcos y pose respecto al MJCF existente; convertir a posiciones locales y tensores locales; crear variante independiente conservando banco anterior, validar carga, geometria, integracion y controles en MuJoCo antes de sustituir. Motor/driver/transmisiones/friccion siguen parcialmente identificados y provisionales. SAC sininiciar.
EntregaZIP previa no incluye ajustesactuales.
