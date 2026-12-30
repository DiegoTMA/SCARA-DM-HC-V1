# Datos pendientes para el SCARA v1 tras ajuste de masas

Actualizado2026-10-30. Pesajes acumulados y materiales equivalentes documentados. No convertir coincidencia de masa total en afirmacion de precision de centros de masa/inercias.

## Trabajo con CAD y montaje
- Confirmar que soporte y cuerpo del servo de muneca que quedan fijos al segundo brazo se asignen a ese cuerpo; separar lo que gira y lo que abre/cierra.
- Separar carcasas fijas y partes de salida de planetarios al mapear cuerpos articulados.
- Verificar marcos y pose de informes frente al MJCF, transformar COM y tensores a coordenadas locales.
- Preparar colisiones y contactos; banco anterior los tiene desactivados.

## Datos fisicos prioritarios
1. Avance real Z en mm/vuelta; no confundir paso de rosca con avance. El recuerdo1mm/vuelta no esta confirmado; codigo200pulsos/mm debe contrastarse con200pasos/vuelta y microstepping real. No modificar firmware solo por esta discrepancia condicional.
2. Configuracion real de corriente y microstepping por driver A4988. El codigo declara microstep2, los pines y ajuste de corriente no verificados. Fuente12V300W ya informada.
3. Identificar modelo exacto de motor por eje y modelo real de los dos servos. Una etiqueta17HS15-1504S-X1 observada no confirma los demas.
4. Confirmar reduccion efectiva S/E. V6.5 declara35.637 en ambos, pendientes etapas y verificacion fisica. No pedir de nuevo el numero que ya esta en el codigo.
5. Altura del eje del hombro respecto a mesa con Z abajo, referencia fisica0 de muneca, recorrido angular real de muneca y apertura de dedos. Recorrido Z177mm ya informado; no volver a pedirlo.
6. Objeto/carga para la tarea y geometria de agarre. Observacion500g sinanclar no es carga dinamica validada.
7. Si se estudia robot sin anclar: masa y COM de base/columna, huella de apoyo y condicion de superficie. El modelo basefija no predice vuelco.

## Validacion posterior
- Curvas de par frente a velocidad con tension/corriente reales; par de mantenimiento no es par disponible durante movimiento.
- Estado de velocidades/aceleraciones en uso, ya que EEPROM y comandos pueden cambiar los valores por defecto de V6.5.
- Registros de movimientos para contrastar seguimiento, holgura, friccion y desaceleracion.
- Pruebas de transferencia a hardware y limites de mando antes de usar politicas entrenadas.

No es necesario tener todos los datos para una primera simulacion estimada. Si se busca transferencia fiable al robot, los datos y validaciones pendientes son relevantes. No se han ejecutado comandos al robot, modificado firmware ni iniciado SAC.
