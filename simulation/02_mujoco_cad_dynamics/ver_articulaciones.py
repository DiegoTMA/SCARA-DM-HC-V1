"""Comprobacion geometrica de cuatro articulaciones CAD. No ejecuta dinamica ni SAC."""
import argparse
import json
import math
from pathlib import Path
import time

import mujoco
import numpy as np

HERE=Path(__file__).resolve().parent
JOINTS=['joint_z','joint_1','joint_2','joint_muneca']
LABELS=['Z en base','Hombro','Codo','Muneca']


def pose(model,data,q):
    for name,value in zip(JOINTS,q):
        i=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,name)
        if i<0:raise RuntimeError(f'Falta {name}')
        data.qpos[model.jnt_qposadr[i]]=value
    data.qvel[:]=0
    mujoco.mj_forward(model,data)


def verify(model,data,report):
    if model.nq!=4 or model.nv!=4 or model.nu!=0:
        raise RuntimeError('Se esperaban cuatro articulaciones geometricas y ningun actuador.')
    reference=json.loads((HERE/'referencia_pose_cad.json').read_text(encoding='utf-8'))
    max_pos=0.0;max_rot=0.0
    cases=[('postura_CAD',[0,0,0,0],None),('Z',[.02,0,0,0],1),
           ('hombro',[0,.2,0,0],2),('codo',[0,0,.2,0],3),('muneca',[0,0,0,.3],4)]
    for label,q,moving_group in cases:
        pose(model,data,q)
        if moving_group and moving_group>1:
            angle=q[moving_group-1]
            r=np.array([[math.cos(angle),-math.sin(angle),0],
                        [math.sin(angle),math.cos(angle),0],[0,0,1]])
            center=np.array(report['axes'][JOINTS[moving_group-1]]['point_world_m'])
        for item in reference['geometries']:
            idx=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,item['name'])
            if idx<0:raise RuntimeError(f"Falta la geometria {item['name']}")
            p=np.array(item['world_position_m']);orientation=np.array(item['world_orientation']).reshape(3,3)
            if moving_group is not None and item['group']>=moving_group:
                if moving_group==1:p=p+np.array([0,0,.02])
                else:p=center+r@(p-center);orientation=r@orientation
            pos_error=float(np.linalg.norm(data.geom_xpos[idx]-p))
            rot_error=float(np.linalg.norm(data.geom_xmat[idx].reshape(3,3)-orientation))
            max_pos=max(max_pos,pos_error);max_rot=max(max_rot,rot_error)
            if pos_error>1e-8 or rot_error>1e-8:
                raise RuntimeError(f"Desajuste en {label}, {item['name']}: posicion={pos_error}, orientacion={rot_error}")
    pose(model,data,[0,0,0,0])
    tcp_check=None
    if 'proposed_tcp' in report:
        tcp_id=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_SITE,'tcp_propuesto')
        if tcp_id<0:raise RuntimeError('Falta el punto de herramienta propuesto.')
        expected_tcp=np.array(report['proposed_tcp']['point_world_m_at_cad_pose'])
        if np.linalg.norm(data.site_xpos[tcp_id]-expected_tcp)>1e-8:
            raise RuntimeError('El TCP no coincide con su posicion propuesta en el CAD.')
        center=np.array(report['axes']['joint_muneca']['point_world_m'])
        radius=float(report['proposed_tcp']['wrist_axis_planar_offset_m'])
        max_tcp_error=0.0
        for angle in [-.5,0,.5]:
            pose(model,data,[0,0,0,angle])
            r=np.array([[math.cos(angle),-math.sin(angle),0],[math.sin(angle),math.cos(angle),0],[0,0,1]])
            expected=center+r@(expected_tcp-center)
            error=float(np.linalg.norm(data.site_xpos[tcp_id]-expected))
            max_tcp_error=max(max_tcp_error,error)
            actual_radius=np.linalg.norm((data.site_xpos[tcp_id]-center)[:2])
            if error>1e-8 or abs(actual_radius-radius)>1e-8:
                raise RuntimeError('El TCP no sigue correctamente el giro de muneca.')
        pose(model,data,[.02,0,0,0])
        if np.linalg.norm(data.site_xpos[tcp_id]-(expected_tcp+[0,0,.02]))>1e-8:
            raise RuntimeError('El TCP no acompana al desplazamiento Z.')
        pose(model,data,[0,0,0,0])
        tcp_check={'status':'geometric_checks_passed','hardware_calibrated':False,
                   'wrist_axis_planar_offset_m':radius,'max_tcp_error_m':max_tcp_error,
                   'opening_fixed_to_cad_pose':True}
    result={'mujoco':mujoco.__version__,'robot_version':'v1','status':'geometric_checks_passed',
            'cases':[c[0] for c in cases],'geometries_checked':len(reference['geometries']),
            'max_position_error_m':max_pos,'max_orientation_matrix_error':max_rot,
            'joint_count':model.njnt,'actuator_count':model.nu,
            'simulation_steps':0,'hardware_zero_validated':False,'physical_dynamics_validated':False,
            'joint_limits_validated':False,'opening_simulated':False}
    result['proposed_tcp_check']=tcp_check
    (HERE/'resultado_articulaciones.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print('Articulaciones geometricas OK: postura CAD, Z, hombro, codo y muneca.',flush=True)
    print('Apertura de pinza: permanece fija en la postura del CAD.',flush=True)
    print('Las posiciones son DESPLAZAMIENTOS respecto al CAD, no ceros del robot ni entradas de SAC.',flush=True)
    if tcp_check:
        print(f"TCP ROSA propuesto: centro entre extremos de dedos; offset de muneca {radius*1000:.1f} mm.",flush=True)
        print('El punto de agarre todavia requiere confirmacion y calibracion.',flush=True)


def view(model,data,start_mode):
    from mujoco import viewer as mj_viewer
    state={'mode':start_mode,'paused':False,'axes':True,'reset':False}
    events=[]

    def on_key(key):events.append(key)

    print('Teclas: 1=Z, 2=hombro, 3=codo, 4=muneca; ESPACIO pausa; A muestra/oculta ejes.',flush=True)
    print('Vista de montaje: movimientos ilustrativos, sin limites mecanicos calibrados ni colisiones.',flush=True)
    phase=0.0;previous=time.monotonic()
    with mj_viewer.launch_passive(model,data,key_callback=on_key) as viewer:
        with viewer.lock():
            viewer.opt.geomgroup[:]=1;viewer.opt.sitegroup[:]=1
            viewer.cam.lookat[:]=model.stat.center
            viewer.cam.distance=1.35*model.stat.extent
            viewer.cam.azimuth=110;viewer.cam.elevation=-20
        while viewer.is_running():
            now=time.monotonic();elapsed=now-previous;previous=now
            while events:
                key=events.pop(0)
                if ord('1')<=key<=ord('4'):
                    state['mode']=key-ord('1');phase=0
                    print('Mostrando:',LABELS[state['mode']],flush=True)
                elif key==32:state['paused']=not state['paused']
                elif key in [ord('A'),ord('a')]:state['axes']=not state['axes']
            if not state['paused']:phase+=elapsed
            q=np.zeros(4)
            # Small illustration amplitudes; not approved mechanical limits.
            if state['mode']==0:q[0]=.02*(1-math.cos(.8*phase))
            else:q[state['mode']]=[0,.25,.35,.5][state['mode']]*math.sin(.8*phase)
            with viewer.lock():
                # 1..4 tambien alternan grupos en la interfaz nativa del visor.
                viewer.opt.geomgroup[:]=1
                viewer.opt.sitegroup[:]=int(state['axes'])
                pose(model,data,q)
            viewer.sync();time.sleep(1/60)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--solo-verificar',action='store_true')
    parser.add_argument('--modo',choices=['z','hombro','codo','muneca'],default='z')
    args=parser.parse_args()
    report=json.loads((HERE/'ejes_y_componentes.json').read_text(encoding='utf-8'))
    model=mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_articulado.xml'))
    data=mujoco.MjData(model)
    verify(model,data,report)
    if not args.solo_verificar:view(model,data,['z','hombro','codo','muneca'].index(args.modo))


if __name__=='__main__':main()
