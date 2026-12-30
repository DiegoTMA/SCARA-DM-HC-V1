"""Banco dinamico provisional del hombro v1; sin conexion al robot ni SAC."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import time

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent


def check(model, data):
    if (model.nq,model.nv,model.nu) != (1,1,1):
        raise RuntimeError('Se espera un solo eje libre y un solo actuador.')
    mujoco.mj_resetData(model,data)
    mujoco.mj_forward(model,data)
    # El nuevo cero conserva la geometria de la postura extendida ya revisada.
    source = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_referencia_giros.xml'))
    ref = mujoco.MjData(source)
    config = json.loads((HERE/'ceros_y_limites_v1.json').read_text(encoding='utf-8'))
    for axis in ['S','E']:
        item = config['axes'][axis]
        mapping = item['cad_mapping']
        j = mujoco.mj_name2id(source,mujoco.mjtObj.mjOBJ_JOINT,item['joint'])
        ref.qpos[source.jnt_qposadr[j]] = mapping['scene_sign'] * math.radians(-mapping['command_at_cad_pose'])
    mujoco.mj_forward(source,ref)
    max_mount_error = 0.
    for i in range(model.ngeom):
        name = mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,i)
        j = mujoco.mj_name2id(source,mujoco.mjtObj.mjOBJ_GEOM,name)
        if j < 0:
            raise RuntimeError(f'Falta geometria de referencia: {name}')
        max_mount_error = max(max_mount_error,float(np.linalg.norm(data.geom_xpos[i]-ref.geom_xpos[j])),
                              float(np.max(np.abs(data.geom_xmat[i]-ref.geom_xmat[j]))))
    if max_mount_error > 1e-10:
        raise RuntimeError('El banco modifico el montaje inicial.')
    rows, segments = [], []
    peak_torque, peak_velocity = 0., 0.
    for target_deg in [0,30,-30,0]:
        target = math.radians(target_deg)
        data.ctrl[0] = target
        old_q = float(data.qpos[0])
        first_q = None
        for _ in range(round(3/model.opt.timestep)):
            mujoco.mj_step(model,data)
            if first_q is None:
                first_q = float(data.qpos[0])
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                raise RuntimeError('Estado no finito.')
            if not -math.pi/2-1e-6 <= data.qpos[0] <= math.pi/2+1e-6:
                raise RuntimeError('Se excedio el intervalo del hombro.')
            torque = float(data.actuator_force[0])
            peak_torque = max(peak_torque,abs(torque))
            peak_velocity = max(peak_velocity,abs(float(data.qvel[0])))
            rows.append([float(data.time),target_deg,math.degrees(float(data.qpos[0])),
                         math.degrees(float(data.qvel[0])),torque])
        error_deg = abs(math.degrees(float(data.qpos[0])-target))
        if error_deg > .2 or abs(math.degrees(float(data.qvel[0]))) > .2:
            raise RuntimeError(f'No converge en el banco: objetivo {target_deg}, error {error_deg:.4f} grados.')
        if abs(target-old_q) > .1 and abs(first_q-target) < .01:
            raise RuntimeError('Se detecto un salto instantaneo en lugar de una respuesta dinamica.')
        segments.append(dict(target_deg=target_deg,final_error_deg=error_deg))
    if peak_torque > 1.5+1e-9:
        raise RuntimeError('Par fuera del limite configurado.')
    if any(w.number for w in data.warning):
        raise RuntimeError('MuJoCo genero advertencias durante el ensayo.')
    dest = HERE/'evaluacion_hombro'
    dest.mkdir(exist_ok=True)
    with (dest/'respuesta.csv').open('w',encoding='utf-8',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s','target_deg','shoulder_deg','velocity_deg_s','actuator_torque_Nm'])
        writer.writerows(rows)
    result = dict(status='provisional_bench_checks_passed',mujoco=mujoco.__version__,
                  simulated_time_s=float(data.time),steps=len(rows),segments=segments,
                  max_mount_pose_error=max_mount_error,peak_torque_Nm=peak_torque,
                  peak_velocity_deg_s=math.degrees(peak_velocity),
                  physical_parameters_validated=False,collision_validation=False,
                  hardware_connected=False,
                  input_sha256={n:hashlib.sha256((HERE/n).read_bytes()).hexdigest() for n in
                                ['scara_v1_hombro_dinamico.xml','parametros_hombro_provisionales.json','simular_hombro.py']})
    (dest/'resultado.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print('Banco provisional OK: 0 -> +30 -> -30 -> 0 grados; avance con mj_step.',flush=True)
    print(f'Par maximo simulado: {peak_torque:.3f} Nm. Parametros de demostracion, no mediciones del robot.',flush=True)
    mujoco.mj_resetData(model,data)
    mujoco.mj_forward(model,data)


def view(model,data):
    from mujoco import viewer
    events = []
    paused = False
    print('Control: hombro_objetivo_rad (radianes). 0.52 rad equivale aproximadamente a 30 grados.',flush=True)
    print('Teclas: 7=+30 grados; 8=-30 grados; 9=objetivo cero; 6=pausar/reanudar.',flush=True)
    print('Solo hombro libre; codo extendido, Z y muneca fijos. Sin colisiones.',flush=True)
    print('El deslizador indica el objetivo: el brazo tarda en alcanzarlo. Cierra el visor para salir.',flush=True)
    with viewer.launch_passive(model,data,key_callback=events.append) as window:
        with window.lock():
            window.opt.geomgroup[:] = 1
            window.opt.sitegroup[:] = 1
            window.cam.lookat[:] = model.stat.center
            window.cam.distance = 1.35 * model.stat.extent
            window.cam.azimuth = 110
            window.cam.elevation = -20
        steps_per_frame = 8
        frame_duration = steps_per_frame * model.opt.timestep
        last_log = -1.
        while window.is_running():
            started = time.monotonic()
            window.sync()  # Recibe los cambios del deslizador Control.
            with window.lock():
                # Mantener todas las piezas visibles. Los controles usan 6..9
                # para evitar los atajos nativos de visibilidad (0..5).
                window.opt.geomgroup[:] = 1
                while events:
                    key = events.pop(0)
                    if key in [ord('7'),ord('8'),ord('9')]:
                        data.ctrl[0] = math.radians({ord('7'):30,ord('8'):-30,ord('9'):0}[key])
                    elif key == ord('6'):
                        paused = not paused
                        print('Pausa' if paused else 'Simulacion reanudada',flush=True)
                if not paused:
                    mujoco.mj_step(model,data,nstep=steps_per_frame)
                if data.time-last_log >= 1:
                    print(f't={data.time:.1f} s | objetivo={math.degrees(float(data.ctrl[0])):.1f} grados | hombro={math.degrees(float(data.qpos[0])):.1f} grados',flush=True)
                    last_log = float(data.time)
            time.sleep(max(0,frame_duration-(time.monotonic()-started)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--solo-verificar',action='store_true')
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_hombro_dinamico.xml'))
    data = mujoco.MjData(model)
    check(model,data)
    if not args.solo_verificar:
        view(model,data)


if __name__ == '__main__':
    main()
