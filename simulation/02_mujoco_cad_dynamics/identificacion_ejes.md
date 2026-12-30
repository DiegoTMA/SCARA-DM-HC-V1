# Ejes y componentes del SCARA v1

El STEP `Scara DM-HC.stp` corresponde al v1 construido, según confirmó el usuario. Se analizaron sus superficies cilíndricas en la geometría BRep, sin medir píxeles de las fotos. Las coordenadas nativas están expresadas en milímetros; la escena convierte `(x, y, z)` del CAD en `(x, -z, y)/1000` metros.

| Movimiento | Componentes que respaldan su eje | Resultado |
|---|---|---|
| Traslación Z | Husillo T8, tuerca y eje del motor inferior | Línea vertical coincidente en el CAD; la corredera debe mover ambos brazos |
| Hombro | Rodamiento 6817 próximo a columna, `Shoulder`, `Brazo` y reductor `Ring 45t` | Superficies coaxiales que definen el primer giro |
| Codo | Segundo rodamiento 6817, `Brazo`, `Brazo1_CPY` y reductor distal | Superficies coaxiales que definen el segundo giro |
| Muñeca | Servo MG995 superior, alojamiento de `Brazo1_CPY`, `Extremo Efector` y `grbk` | Eje vertical común de giro del conjunto distal |
| Apertura | Segundo MG995 con eje transversal y varios pivotes de `grbk` | Mecanismo confirmado por el usuario; todavía no se modela el acoplamiento de dedos y engranajes |

La ubicación de una línea de giro sí se puede recuperar del CAD; el punto elegido a lo largo de esa línea no identifica por sí solo el cero mecánico ni una referencia axial única. Los signos de los comandos del hardware y los límites físicos continúan pendientes.

La separación perpendicular entre hombro y codo es 180 mm. Entre codo y muñeca también es 180 mm. El prototipo anterior usaba 180 y 190 mm en su FK. Antes de reconciliarlos debe definirse el TCP: el eje de muñeca no necesariamente coincide con el punto de agarre. La diferencia no se atribuye automáticamente a errores de campañas anteriores.

Se preparó una jerarquía MJCF con cuatro articulaciones y 35 componentes principales. Para el giro de muñeca se propone dejar su soporte y el cuerpo del servo superior en el segundo brazo, y mover el conjunto de pinza y el servo inferior. Esta pertenencia es una hipótesis de montaje pendiente de revisión; la coincidencia de ejes por sí sola no valida todas las uniones rígidas.

Los componentes no resueltos se conservan en los inventarios y en las vistas estáticas anteriores, pero se omiten de esta animación. No se asignan rodamientos completos o engranajes a un cuerpo por cercanía. Las formas comerciales pueden contener piezas que realmente giran unas respecto de otras.

El modelo abre con movimientos pequeños de revisión, sin integrar dinámica. Usa inercias de relleno y no contiene actuadores, colisiones habilitadas ni parámetros de control físico. No debe cargarse en él directamente la política histórica. MuJoCo representa la cadena mediante cuerpos anidados y joints, como describe su [guía oficial de modelado](https://mujoco.readthedocs.io/en/stable/modeling.html#kinematic-tree).

Las verificaciones comparan la postura inicial con las transformaciones de la vista estática previa y comprueban por separado Z, hombro, codo y muñeca. El resultado se registra en `resultado_articulaciones.json`; no demuestra estabilidad dinámica o precisión física.
