# Punto para retomar Inventor

El usuario necesita terminar la sesion y salir de la universidad. Ultima captura: Inventor vuelve al modelo, estado Ready, ensamblaje activo Conjunto_movil_Z_analisis, otra pestana scara analisis masa. No hay dialogo abierto. Esto no confirma guardado completo.

Se registraron los informes del ensamblaje completo, pinza, servo MG995:2, codo con pinza, brazo sin carro y conjunto movil Z en archivos inventor_propiedades_*.json de outputs. Masas medidas anidadas: 180, 508, 1392 y 2374 g. CAD aproximado: 197, 732, 1457 y 2077 g respectivamente. XML de MuJoCo sin actualizar con estos datos.

La agrupacion Demote del conjunto Z fallo por asociaciones entre piezas y restricciones con geometria no disponible. El usuario pulso Cancel; el arbol regreso a piezas separadas y brazo completo sin carro analisis.

Se creo un ensamblaje independiente usando Assemble > Copy, Copy Relationships desactivado, Ground New Components activado, Create New Assembly activado. Nombre Conjunto_movil_Z_analisis.iam; componentes _CPY junto a los originales en carpeta extraida del ZIP de Inventor, en Escritorio/archivos scara entrenamiento/Scara DM-HC V1.2/Scara DM-HC V1.2 (verificar rutas exactas).

Al guardar, dialogo con multiples archivos Initial save y aviso Files outside of active project workspace. Tras OK aparecieron varios errores The database ... could not be opened referidos a documentos internos LocalDocs de archivos copiados, incluidos grbk_CPY.ipt (grbk_3DPrint...) y CoverArm2_CPY.ipt. El usuario cerro avisos con OK y regreso al modelo. No afirmar que los archivos se guardaron correctamente sin revisar y reabrir copias.

Para salir con poco tiempo, recomendar suspension de la laptop con Inventor abierto y sin apagar/reiniciar ni forzar cierre. Si el usuario decide cerrar descartando, advertir que puede perder agrupaciones no guardadas, aunque informes registrados y ZIP fuente se conservan. Proxima sesion: comprobar archivos realmente escritos y diagnosticar guardado de copias/documentos internos; no volver a iniciar bucles de guardado ni borrar referencias/restricciones originales.
