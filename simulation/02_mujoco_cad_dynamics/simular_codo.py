"""Banco provisional de hombro y codo: dos servos ideales, sin hardware ni SAC."""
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


def indices(model):
    joints = [mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n)
              for n in ['joint_1','joint_2']]
    actuators = [mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_ACTUATOR,n)
                 for n in ['hombro_objetivo_rad','codo_objetivo_rad']]
    if (model.nq,model.nv,model.nu) != (2,2,2) or min(joints+actuators)<0:
        raise RuntimeError('Se esperan exactamente dos ejes y dos actuadores.')
    return [model.jnt_qposadr[j] for j in joints], [model.jnt_dofadr[j] for j in joints], actuators


def check(model,data):
    qids,vids,aids = indices(model)
    mujoco.mj_resetData(model,data)
    mujoco.mj_forward(model,data)
    source = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_referencia_giros.xml'))
    ref = mujoco.MjData(source)
    config = json.loads((HERE/'ceros_y_limites_v1.json').read_text(encoding='utf-8'))
    for axis in ['S','E']:
        item = config['axes'][axis]
        mapping = item['cad_mapping']
        j = mujoco.mj_name2id(source,mujoco.mjtObj.mjOBJ_JOINT,item['joint'])
        ref.qpos[source.jnt_qposadr[j]] = mapping['scene_sign']*math.radians(-mapping['command_at_cad_pose'])
    mujoco.mj_forward(source,ref)
    mount_error = 0.
    for i in range(model.ngeom):
        name = mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,i)
        j = mujoco.mj_name2id(source,mujoco.mjtObj.mjOBJ_GEOM,name)
        if j<0:
            raise RuntimeError(f'Falta referencia de {name}.')
        mount_error = max(mount_error,float(np.linalg.norm(data.geom_xpos[i]-ref.geom_xpos[j])),
                          float(np.max(np.abs(data.geom_xmat[i]-ref.geom_xmat[j]))))
    if mount_error>1e-10:
        raise RuntimeError('La postura inicial no coincide con la referencia geometrica.')
    rows,segments = [],[]
    peak_torque = np.zeros(2)
    # Codo con hombro a cero, extremos del control y una consigna conjunta.
    for s,e in [(0,0),(0,30),(0,-30),(0,60),(0,-60),(20,30),(0,0)]:
        targets = np.radians([s,e])
        data.ctrl[aids] = targets
        max_hold_deviation = 0.
        for _ in range(round(3/model.opt.timestep)):
            mujoco.mj_step(model,data)
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                raise RuntimeError('Estado no finito.')
            actual = np.degrees(data.qpos[qids])
            if abs(actual[0])>90.0001 or abs(actual[1])>180.0001:
                raise RuntimeError('Se excedieron los intervalos articulares.')
            force = data.actuator_force[aids].copy()
            peak_torque = np.maximum(peak_torque,np.abs(force))
            max_hold_deviation = max(max_hold_deviation,abs(float(actual[0])-s))
            rows.append([float(data.time),s,e,*actual.tolist(),
                         *np.degrees(data.qvel[vids]).tolist(),*force.tolist()])
        errors = np.abs(np.degrees(data.qpos[qids])-np.array([s,e]))
        speeds = np.abs(np.degrees(data.qvel[vids]))
        if np.max(errors)>.2 or np.max(speeds)>.2:
            raise RuntimeError(f'No converge a S={s}, E={e}; errores {errors} grados.')
        segments.append(dict(target_S_deg=s,target_E_deg=e,
                             final_errors_deg=errors.tolist(),
                             peak_S_deviation_from_target_deg=max_hold_deviation))
    if np.any(peak_torque>np.array([1.5,.8])+1e-9):
        raise RuntimeError('Se excedio el limite de par de un actuador.')
    if any(w.number for w in data.warning):
        raise RuntimeError('MuJoCo genero advertencias durante la prueba.')
    dest = HERE/'evaluacion_codo'
    dest.mkdir(exist_ok=True)
    with (dest/'respuesta.csv').open('w',encoding='utf-8',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s','target_S_deg','target_E_deg','S_deg','E_deg',
                         'S_velocity_deg_s','E_velocity_deg_s','S_torque_Nm','E_torque_Nm'])
        writer.writerows(rows)
    result = dict(status='provisional_two_axis_checks_passed',mujoco=mujoco.__version__,
                  simulated_time_s=float(data.time),steps=len(rows),segments=segments,
                  max_mount_pose_error=mount_error,peak_torques_Nm=peak_torque.tolist(),
                  physical_parameters_validated=False,collision_validation=False,hardware_connected=False,
                  input_sha256={n:hashlib.sha256((HERE/n).read_bytes()).hexdigest() for n in
                                ['scara_v1_codo_dinamico.xml','parametros_codo_provisionales.json','simular_codo.py']})
    (dest/'resultado.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print('Banco provisional OK: hombro y codo; 7 consignas, incluidos extremos del control de codo.',flush=True)
    print('Masas, inercias, pares y ganancias son supuestos de demostracion.',flush=True)
    mujoco.mj_resetData(model,data)
    mujoco.mj_forward(model,data)


def view(model,data):
    from mujoco import viewer
    qids,_,aids = indices(model)
    events = []
    paused = False
    print('Teclas del CODO: 7=+30 grados; 8=-30 grados; 9=cero; 6=pausa/reanudar.',flush=True)
    print('Control: hombro_objetivo_rad y codo_objetivo_rad. 0.52 rad equivale a unos 30 grados.',flush=True)
    print('Deja el objetivo del hombro a cero para probar primero solo el codo.',flush=True)
    print('Z, muneca y apertura fijos en CAD. Sin contactos ni conexion al robot.',flush=True)
    with viewer.launch_passive(model,data,key_callback=events.append) as window:
        with window.lock():
            window.opt.geomgroup[:] = 1
            window.opt.sitegroup[:] = 1
            window.cam.lookat[:] = model.stat.center
            window.cam.distance = 1.35*model.stat.extent
            window.cam.azimuth = 110
            window.cam.elevation = -20
        frame_duration = 8*model.opt.timestep
        last_log = -1.
        while window.is_running():
            started = time.monotonic()
            window.sync()
            with window.lock():
                window.opt.geomgroup[:] = 1
                while events:
                    key = events.pop(0)
                    if key in [ord('7'),ord('8'),ord('9')]:
                        data.ctrl[aids[1]] = math.radians({ord('7'):30,ord('8'):-30,ord('9'):0}[key])
                    elif key==ord('6'):
                        paused = not paused
                        print('Pausa' if paused else 'Simulacion reanudada',flush=True)
                if not paused:
                    mujoco.mj_step(model,data,nstep=8)
                if data.time-last_log>=1:
                    target = np.degrees(data.ctrl[aids])
                    actual = np.degrees(data.qpos[qids])
                    print(f't={data.time:.1f} s | objetivos S/E={target[0]:.1f}/{target[1]:.1f} | posiciones S/E={actual[0]:.1f}/{actual[1]:.1f} grados',flush=True)
                    last_log = float(data.time)
            time.sleep(max(0,frame_duration-(time.monotonic()-started)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--solo-verificar',action='store_true')
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_codo_dinamico.xml'))
    data = mujoco.MjData(model)
    check(model,data)
    if not args.solo_verificar:
        view(model,data)


if __name__ == '__main__':
    main()
