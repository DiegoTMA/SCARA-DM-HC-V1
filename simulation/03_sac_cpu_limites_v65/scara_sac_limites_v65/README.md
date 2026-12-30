# Inicio del ejemplo SCARA

Esta carpeta tiene el modelo SCARA ejecutable con la recompensa del profesor aplicada el 11 de noviembre. Consulta GUIA_BRAZO_5DOF.md en la raíz de la entrega para instalar dependencias, verificar el entorno y adaptar el proceso a tu brazo.

Entradas principales

- verificar_recompensa.py comprueba la escala en metros, la suavidad y el bono de llegada.
- verificar_entorno.py comprueba Gymnasium, MuJoCo y SB3.
- iniciar_20m_cuda.py --prueba ejecuta 10.000 pasos desde cero en CUDA.
- iniciar_20m_cuda.py ejecuta 20 millones desde cero en CUDA.
- ver_tensorboard.py muestra los eventos de entrenamiento en localhost:6007.
- evaluar_sac.py evalúa políticas guardadas de la misma versión del entorno.

Las notas históricas sobre recompensas anteriores están en las carpetas de versiones y datos. La fórmula activa está en scara_env.py y se registra en configuracion.json.
