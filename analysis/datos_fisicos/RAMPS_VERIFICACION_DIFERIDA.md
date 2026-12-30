# RAMPS: verificacion diferida sin desmontaje

El usuario no quiere sacar la RAMPS1.5 del montaje ni arriesgar el proyecto. Respetar: no pedir retirar placa, mover jumpers ni forzar movimientos de prueba. Un jumper por driver informado; posicionMS1/MS2/MS3 sin confirmar. Codigo V6.5 declara MICROSTEP2 y Z_StepPerMM100*MICROSTEP=200; no se encontraron lecturas/control MS1/MS2/MS3 en IDE revisado. AcopleZ directo y avance1mm/vuelta confirmados por usuario. Si motorZ200pasos/vuelta y medio paso real:400pulsos/mm; con paso completo:200. La diferencia condicional no justifica cambiar firmware.

Puede continuarse CAD/MuJoCo usando articulaciones en metros/radianes; la conversion a pulsos queda como comprobacion de integracion hardware. Un modelo ideal no identifica microstepping real, corriente driver, perdida de pasos, friccion o backlash.
