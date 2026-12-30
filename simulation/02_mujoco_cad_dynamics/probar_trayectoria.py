"""Secuencia coordinada reproducible con dinamica provisional, sin SAC ni hardware."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import platform
import time

import mujoco
import numpy as np

from evaluar_geometria import command_offset, rotate_z
from simular_z import indices, reset

HERE = Path(__file__).resolve().parent


def prepare(model,data):
    plan = json.loads((HERE/'trayectoria_prueba_v1.json').read_text(encoding='utf-8'))
    config = json.loads((HERE/'ceros_y_limites_v1.json').read_text(encoding='utf-8'))
    axes = json.loads((HERE/'ejes_y_componentes.json').read_text(encoding='utf-8'))['axes']
    tcp = json.loads((HERE/'tcp_propuesto.json').read_text(encoding='utf-8'))
    waypoints = np.array(plan['waypoints_S_deg_E_deg_Z_mm'],dtype=float)
    if waypoints.ndim!=2 or waypoints.shape[1]!=3 or len(waypoints)<2 or not np.isfinite(waypoints).all():
        raise ValueError('Lista de posiciones invalida.')
    waypoints[:,:2] = np.radians(waypoints[:,:2])
    waypoints[:,2] /= 1000
    qids,vids,aids = indices(model)
    limits = model.actuator_ctrlrange[aids]
    if np.any(waypoints<limits[:,0]) or np.any(waypoints>limits[:,1]):
        raise ValueError('Una posicion excede el intervalo de demostracion de los controles.')
    move,hold = float(plan['move_duration_s']),float(plan['hold_duration_s'])
    if not math.isfinite(move+hold) or move<=0 or hold<0:
        raise ValueError('Duraciones invalidas.')
    count = round((move+hold)/model.opt.timestep)
    if abs(count*model.opt.timestep-(move+hold))>1e-10:
        raise ValueError('Duracion no divisible por el paso de simulacion.')
    shoulder = np.array(axes['joint_1']['point_world_m'])
    elbow = np.array(axes['joint_2']['point_world_m'])
    point = np.array(tcp['point_world_m_at_cad_pose'])

    def reference(command):
        qs = command_offset(config,'S',math.degrees(float(command[0])))
        qe = command_offset(config,'E',math.degrees(float(command[1])))
        return (shoulder + rotate_z(elbow-shoulder,qs) + rotate_z(point-elbow,qs+qe)
                + np.array([0,0,command[2]]))

    site = mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_SITE,'tcp_propuesto')
    body = mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'objetivo_trayectoria')
    if site<0 or body<0 or model.body_mocapid[body]<0:
        raise RuntimeError('Falta el TCP o su marcador de objetivo.')
    reset(model,data)
    data.qpos[qids] = waypoints[0]  # Solo inicializacion; la secuencia se ejecuta con fuerzas.
    data.ctrl[aids] = waypoints[0]
    data.mocap_pos[model.body_mocapid[body]] = reference(waypoints[0])
    mujoco.mj_forward(model,data)
    return plan,waypoints,count,reference,site,model.body_mocapid[body],qids,vids,aids


def run(model,data,window=None,events=None,controller='base',output_dir=None):
    if controller not in ['base','velocidad']:
        raise ValueError('Controlador desconocido.')
    plan,points,count,reference,site,mocap,qids,vids,aids = prepare(model,data)
    kp = model.actuator_gainprm[aids,0]
    kv = -model.actuator_biasprm[aids,2]
    if np.any(kp<=0) or not np.allclose(kp,-model.actuator_biasprm[aids,1]):
        raise RuntimeError('La compensacion requiere los servos lineales de este banco.')
    ratios = kv/kp
    clipped_samples = np.zeros(3,dtype=int)
    saturated_samples = np.zeros(3,dtype=int)
    peak_errors = np.zeros(3)
    peak_outputs = np.zeros(3)
    total = count*(len(points)-1)
    rows,endpoints = [],[]
    paused = False
    step = 0
    while step<total:
        started = time.monotonic()
        if window is not None:
            if not window.is_running():
                break
            window.sync()
            with window.lock():
                window.opt.geomgroup[:] = 1
                while events:
                    if events.pop(0)==ord('6'):
                        paused = not paused
                        print('Pausa' if paused else 'Secuencia reanudada',flush=True)
        if paused:
            time.sleep(.016)
            continue
        batch = min(8,total-step)
        for _ in range(batch):
            segment,local = divmod(step,count)
            t = (local+1)*model.opt.timestep
            u = min(1,t/plan['move_duration_s'])
            blend = 10*u**3 - 15*u**4 + 6*u**5
            command = points[segment] + blend*(points[segment+1]-points[segment])
            desired_velocity = ((points[segment+1]-points[segment])
                                * (30*u**2-60*u**3+30*u**4)/plan['move_duration_s'])
            target = reference(command)
            raw_input = command + (ratios*desired_velocity if controller=='velocidad' else 0)
            ctrl_input = np.clip(raw_input,model.actuator_ctrlrange[aids,0],model.actuator_ctrlrange[aids,1])
            clipped_samples += np.abs(raw_input-ctrl_input)>1e-12
            data.ctrl[aids] = ctrl_input
            data.mocap_pos[mocap] = target  # Marcador visual sin masa ni contacto.
            mujoco.mj_step(model,data)
            mujoco.mj_forward(model,data)  # TCP actualizado despues de integrar qpos.
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                raise RuntimeError('Estado no finito.')
            actual = data.site_xpos[site].copy()
            errors = (data.qpos[qids]-command)*np.array([180/math.pi,180/math.pi,1000])
            speeds = data.qvel[vids]*np.array([180/math.pi,180/math.pi,1000])
            force = data.actuator_force[aids]
            saturated_samples += np.abs(force)>=np.array([1.5,.8,80])-1e-7
            peak_errors = np.maximum(peak_errors,np.abs(errors))
            peak_outputs = np.maximum(peak_outputs,np.abs(force))
            if np.any(np.abs(force)>np.array([1.5,.8,80])+1e-8):
                raise RuntimeError('Se excedio un limite de par o fuerza.')
            tcp_error = float(np.linalg.norm(actual-target))*1000
            rows.append([float(data.time),segment+1,*np.degrees(command[:2]).tolist(),command[2]*1000,
                         *np.degrees(data.qpos[qids[:2]]).tolist(),data.qpos[qids[2]]*1000,
                         *target.tolist(),*actual.tolist(),tcp_error,*force.tolist(),
                         *np.degrees(desired_velocity[:2]).tolist(),desired_velocity[2]*1000,
                         *ctrl_input.tolist(),*speeds.tolist()])
            step += 1
            if local==count-1:
                passed = (np.all(np.abs(errors)<=plan['endpoint_joint_tolerance_deg_deg_mm'])
                          and tcp_error<=plan['endpoint_TCP_tolerance_mm']
                          and np.max(np.abs(speeds))<=.2)
                endpoints.append(dict(segment=segment+1,passed=bool(passed),
                                      errors_deg_deg_mm=errors.tolist(),TCP_error_mm=tcp_error))
                print(f'Tramo {segment+1}/4: error final TCP={tcp_error:.4f} mm (modelo provisional).',flush=True)
        if window is not None:
            time.sleep(max(0,batch*model.opt.timestep-(time.monotonic()-started)))
    if any(w.number for w in data.warning):
        raise RuntimeError('MuJoCo genero advertencias.')
    complete = step==total
    status = 'endpoint_checks_passed' if complete and all(p['passed'] for p in endpoints) else ('failed' if complete else 'interrupted')
    dest = Path(output_dir) if output_dir is not None else HERE/('evaluacion_trayectoria' if controller=='base' else 'evaluacion_trayectoria_velocidad')
    dest.mkdir(parents=True,exist_ok=True)
    with (dest/'respuesta.csv').open('w',encoding='utf-8',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s','segment','target_S_deg','target_E_deg','target_Z_mm','S_deg','E_deg','Z_mm',
                         'target_TCP_x_m','target_TCP_y_m','target_TCP_z_m','actual_TCP_x_m','actual_TCP_y_m',
                         'actual_TCP_z_m','TCP_error_mm','S_torque_Nm','E_torque_Nm','Z_force_N',
                         'desired_S_velocity_deg_s','desired_E_velocity_deg_s','desired_Z_velocity_mm_s',
                         'servo_S_input_rad','servo_E_input_rad','servo_Z_input_m',
                         'S_velocity_deg_s','E_velocity_deg_s','Z_velocity_mm_s'])
        writer.writerows(rows)
    tracking = np.array([row[14] for row in rows])
    files = ['probar_trayectoria.py','simular_z.py','evaluar_geometria.py','scara_v1_trayectoria.xml',
             'trayectoria_prueba_v1.json','parametros_z_provisionales.json','ceros_y_limites_v1.json',
             'ejes_y_componentes.json','tcp_propuesto.json']
    result = dict(status=status,complete=complete,steps=step,simulated_time_s=float(data.time),
                  controller=controller,velocity_feedforward_ratios_s=ratios.tolist(),
                  servo_input_clipped_samples=clipped_samples.tolist(),output_limit_samples=saturated_samples.tolist(),
                  joint_peak_errors_deg_deg_mm=peak_errors.tolist(),peak_actuator_outputs_Nm_Nm_N=peak_outputs.tolist(),
                  TCP_tracking_max_mm=float(tracking.max()) if len(tracking) else None,
                  TCP_tracking_rms_mm=float(np.sqrt(np.mean(tracking**2))) if len(tracking) else None,
                  endpoints=endpoints,versions=dict(mujoco=mujoco.__version__,numpy=np.__version__,python=platform.python_version()),
                  physical_accuracy_measured=False,collisions_checked=False,Z_physical_zero_calibrated=False,
                  pass_criteria='Endpoint errors and speeds only; no path tracking tolerance has been specified',
                  policy='Deterministic joint-space quintic trajectory, no learned policy',
                  input_sha256={n:hashlib.sha256((HERE/n).read_bytes()).hexdigest() for n in files})
    (dest/'resultado.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print(f'Secuencia: {status}. Registros en {dest}',flush=True)
    if len(tracking):
        print(f'Diferencia TCP durante la secuencia: maxima {tracking.max():.2f} mm; RMS {np.sqrt(np.mean(tracking**2)):.2f} mm.',flush=True)
        print('Estas diferencias pertenecen al banco provisional; no son precision medida del robot real.',flush=True)
    if status=='failed':
        raise RuntimeError('La secuencia no cumplio las tolerancias finales del banco.')
    return result


def view_trial(controller='base',output_dir=None):
    model = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_trayectoria.xml'))
    data = mujoco.MjData(model)
    from mujoco import viewer
    events = []
    prepare(model,data)
    print('Secuencia automatica de 20 segundos. 6=pausa/reanudar. Control se actualiza automaticamente.',flush=True)
    print('Punto cian: posicion prevista; punto rosa: TCP del modelo. Z virtual y dinamica provisional.',flush=True)
    print(f'Controlador: {controller}. En modo velocidad, Control muestra consignas compensadas.',flush=True)
    with viewer.launch_passive(model,data,key_callback=events.append) as window:
        with window.lock():
            window.opt.geomgroup[:] = 1
            window.opt.sitegroup[:] = 1
            window.cam.lookat[:] = model.stat.center
            window.cam.distance = 1.35*model.stat.extent
            window.cam.azimuth = 110
            window.cam.elevation = -20
        run(model,data,window,events,controller,output_dir)
        print('Secuencia terminada; queda en pausa. Cierra la ventana para salir.',flush=True)
        while window.is_running():
            window.sync()
            time.sleep(.016)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sin-visor',action='store_true')
    parser.add_argument('--controlador',choices=['base','velocidad'],default='base')
    args = parser.parse_args()
    if args.sin_visor:
        model = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_trayectoria.xml'))
        data = mujoco.MjData(model)
        run(model,data,controller=args.controlador)
    else:
        view_trial(args.controlador)


if __name__ == '__main__':
    main()
