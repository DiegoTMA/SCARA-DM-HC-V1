"""Banco provisional Z/hombro/codo: cero Z virtual, sin hardware ni SAC."""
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
              for n in ['joint_1','joint_2','joint_z']]
    aids = [mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_ACTUATOR,n)
            for n in ['hombro_objetivo_rad','codo_objetivo_rad','z_objetivo_m']]
    if (model.nq,model.nv,model.nu)!=(3,3,3) or min(joints+aids)<0:
        raise RuntimeError('Se esperan tres ejes y tres actuadores.')
    return [model.jnt_qposadr[j] for j in joints], [model.jnt_dofadr[j] for j in joints], aids


def reset(model,data):
    qids,_,aids = indices(model)
    mujoco.mj_resetData(model,data)
    data.qpos[qids[2]] = .05
    data.ctrl[aids[2]] = .05
    mujoco.mj_forward(model,data)


def check(model,data):
    qids,vids,aids = indices(model)
    config = json.loads((HERE/'parametros_z_provisionales.json').read_text(encoding='utf-8'))
    travel = config['Z']['travel_m']
    reset(model,data)
    # Comparacion geometrica en poses distintas; no usar el simulador como su propia referencia.
    source = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_referencia_giros.xml'))
    ref = mujoco.MjData(source)
    refs = json.loads((HERE/'ceros_y_limites_v1.json').read_text(encoding='utf-8'))
    mount_error = 0.
    for s,e,z in [(0,0,.05),(20,30,.12),(-20,-30,travel)]:
        data.qpos[qids] = [math.radians(s),math.radians(e),z]
        for key,value in [('S',s),('E',e)]:
            item = refs['axes'][key]
            mapping = item['cad_mapping']
            j = mujoco.mj_name2id(source,mujoco.mjtObj.mjOBJ_JOINT,item['joint'])
            ref.qpos[source.jnt_qposadr[j]] = mapping['scene_sign']*math.radians(value-mapping['command_at_cad_pose'])
        j = mujoco.mj_name2id(source,mujoco.mjtObj.mjOBJ_JOINT,'joint_z')
        ref.qpos[source.jnt_qposadr[j]] = z  # Z en ambos modelos es desplazamiento desde la altura CAD.
        mujoco.mj_forward(model,data)
        mujoco.mj_forward(source,ref)
        for i in range(model.ngeom):
            name = mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,i)
            j = mujoco.mj_name2id(source,mujoco.mjtObj.mjOBJ_GEOM,name)
            if j<0:
                raise RuntimeError(f'Falta referencia de {name}.')
            mount_error = max(mount_error,float(np.linalg.norm(data.geom_xpos[i]-ref.geom_xpos[j])),
                              float(np.max(np.abs(data.geom_xmat[i]-ref.geom_xmat[j]))))
    if mount_error>1e-10:
        raise RuntimeError('El montaje no coincide con la referencia geometrica.')
    reset(model,data)
    force_support = float(data.actuator_force[aids[2]])
    gravity_load = float(data.qfrc_bias[vids[2]])
    if abs(force_support-gravity_load)>1e-8 or gravity_load<=0:
        raise RuntimeError('La compensacion del peso no coincide con la carga supuesta.')
    # A altura interior, desactivar los actuadores debe permitir la caida.
    flags = model.opt.disableflags
    try:
        model.opt.disableflags = flags | int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)
        mujoco.mj_step(model,data,nstep=10)
        fall_m = .05-float(data.qpos[qids[2]])
        if fall_m<=0 or data.qvel[vids[2]]>=0:
            raise RuntimeError('No se observa caida al desactivar los actuadores.')
    finally:
        model.opt.disableflags = flags
    reset(model,data)
    rows,segments = [],[]
    peak_force = np.zeros(3)
    for z,s,e in [(.05,0,0),(.12,0,0),(.02,0,0),(travel,0,0),(0,0,0),(.08,20,30),(.05,0,0)]:
        data.ctrl[aids] = [math.radians(s),math.radians(e),z]
        min_z,max_z = float('inf'),float('-inf')
        for _ in range(round(3/model.opt.timestep)):
            mujoco.mj_step(model,data)
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                raise RuntimeError('Estado no finito.')
            values = data.qpos[qids].copy()
            speeds = data.qvel[vids].copy()
            min_z,max_z = min(min_z,float(values[2])),max(max_z,float(values[2]))
            if abs(values[0])>math.pi/2+1e-6 or abs(values[1])>math.pi+1e-6:
                raise RuntimeError('Se excedieron los intervalos angulares.')
            if not -1e-5<=values[2]<=travel+1e-5:
                raise RuntimeError('Se excedio el recorrido Z provisional.')
            forces = data.actuator_force[aids].copy()
            peak_force = np.maximum(peak_force,np.abs(forces))
            rows.append([float(data.time),s,e,z*1000,*np.degrees(values[:2]).tolist(),values[2]*1000,
                         *np.degrees(speeds[:2]).tolist(),speeds[2]*1000,*forces.tolist()])
        errors = [abs(math.degrees(data.qpos[qids[0]])-s),
                  abs(math.degrees(data.qpos[qids[1]])-e),abs(data.qpos[qids[2]]-z)*1000]
        speeds = [abs(math.degrees(data.qvel[vids[0]])),abs(math.degrees(data.qvel[vids[1]])),
                  abs(data.qvel[vids[2]])*1000]
        if max(errors)>.2 or max(speeds)>.2:
            raise RuntimeError(f'No converge a S={s}, E={e}, Z={z}; errores {errors} (deg/deg/mm).')
        segments.append(dict(target_S_deg=s,target_E_deg=e,target_Z_mm=z*1000,
                             final_errors_deg_deg_mm=errors,final_speeds_deg_s_deg_s_mm_s=speeds,
                             observed_Z_min_max_mm=[min_z*1000,max_z*1000]))
    if np.any(peak_force>np.array([1.5,.8,80])+1e-8):
        raise RuntimeError('Se excedio un limite de par o fuerza.')
    if any(w.number for w in data.warning):
        raise RuntimeError('MuJoCo genero advertencias durante la prueba.')
    dest = HERE/'evaluacion_z'
    dest.mkdir(exist_ok=True)
    with (dest/'respuesta.csv').open('w',encoding='utf-8',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s','target_S_deg','target_E_deg','target_Z_mm','S_deg','E_deg','Z_mm',
                         'S_velocity_deg_s','E_velocity_deg_s','Z_velocity_mm_s',
                         'S_torque_Nm','E_torque_Nm','Z_force_N'])
        writer.writerows(rows)
    result = dict(status='provisional_three_axis_checks_passed',mujoco=mujoco.__version__,
                  simulated_time_s=float(data.time),steps=len(rows),segments=segments,
                  max_mount_pose_error=mount_error,peak_actuator_outputs_Nm_Nm_N=peak_force.tolist(),
                  static_Z_support_force_N=force_support,static_Z_gravity_load_N=gravity_load,
                  drop_when_actuation_disabled_m=fall_m,drop_test_duration_s=.02,
                  Z_zero_physically_calibrated=False,physical_parameters_validated=False,
                  collision_validation=False,hardware_connected=False,
                  input_sha256={n:hashlib.sha256((HERE/n).read_bytes()).hexdigest() for n in
                                ['scara_v1_z_dinamico.xml','parametros_z_provisionales.json','simular_z.py']})
    (dest/'resultado.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print('Banco Z provisional OK: subida, bajada, extremos y prueba conjunta de tres ejes.',flush=True)
    print(f'Peso supuesto sostenido: {force_support:.3f} N; caida sin actuacion comprobada.',flush=True)
    print('Cero Z VIRTUAL: altura CAD = 0 provisional. No es el cero fisico del robot.',flush=True)
    reset(model,data)


def view(model,data):
    from mujoco import viewer
    qids,_,aids = indices(model)
    events = []
    paused = False
    print('Teclas Z: 7=subir 30 mm; 8=bajar 30 mm; 9=objetivo 50 mm; 6=pausa/reanudar.',flush=True)
    print('Control z_objetivo_m en METROS: 0.100 = 100 mm. Intervalo 0 a 0.177 m.',flush=True)
    print('Hombro y codo conservan sus sliders y limites anteriores; muneca y apertura fijas.',flush=True)
    print('Referencia inferior provisional, sin contactos ni conexion al robot.',flush=True)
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
                    if key in [ord('7'),ord('8')]:
                        change = .03 if key==ord('7') else -.03
                        data.ctrl[aids[2]] = np.clip(data.ctrl[aids[2]]+change,*model.actuator_ctrlrange[aids[2]])
                    elif key==ord('9'):
                        data.ctrl[aids[2]] = .05
                    elif key==ord('6'):
                        paused = not paused
                        print('Pausa' if paused else 'Simulacion reanudada',flush=True)
                if not paused:
                    mujoco.mj_step(model,data,nstep=8)
                if data.time-last_log>=1:
                    print(f't={data.time:.1f} s | Z objetivo={data.ctrl[aids[2]]*1000:.1f} mm | Z={data.qpos[qids[2]]*1000:.1f} mm (cero virtual)',flush=True)
                    last_log = float(data.time)
            time.sleep(max(0,frame_duration-(time.monotonic()-started)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--solo-verificar',action='store_true')
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_z_dinamico.xml'))
    data = mujoco.MjData(model)
    check(model,data)
    if not args.solo_verificar:
        view(model,data)


if __name__ == '__main__':
    main()
