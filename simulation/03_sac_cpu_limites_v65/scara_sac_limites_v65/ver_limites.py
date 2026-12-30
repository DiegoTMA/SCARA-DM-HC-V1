"""Vista geometrica de limites: no integra fisica, no carga SAC ni controla hardware."""
import argparse,time
from pathlib import Path
import numpy as np
import mujoco
from scara_env import ReachConfig
HERE=Path(__file__).resolve().parent
NAMES=['joint_1','joint_2','joint_z']
AXES=['hombro','codo','z']
ACTUATORS=['hombro_objetivo_rad','codo_objetivo_rad','z_objetivo_m']

def limits(model,kind):
    if kind=='sac':
        c=ReachConfig();scale=np.array([np.pi/180,np.pi/180,1.])
        return np.column_stack((np.array(c.command_low)*scale,np.array(c.command_high)*scale))
    if kind=='actuador':return np.array([model.actuator_ctrlrange[model.actuator(n).id] for n in ACTUATORS])
    return np.array([model.jnt_range[model.joint(n).id] for n in NAMES])

def sample_path(model,axis,bounds):
    data=mujoco.MjData(model);qids=[model.jnt_qposadr[model.joint(n).id] for n in NAMES]
    points=[]
    for q in np.linspace(*bounds,61):
        mujoco.mj_resetData(model,data)
        data.qpos[qids]=[0.,0.,.0885];data.qpos[qids[axis]]=q
        mujoco.mj_forward(model,data)
        points.append(data.site_xpos[model.site('tcp_propuesto').id].copy())
    return np.array(points)

def overlay(scene,points):
    scene.ngeom=0
    for a,b in zip(points[:-1],points[1:]):
        g=scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_CAPSULE,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array([1.,.8,.1,1.]))
        mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_CAPSULE,.0015,a,b);scene.ngeom+=1
    for point,color,label in [(points[0],[1.,.1,.1,1.],'MIN'),(points[-1],[.1,1.,.1,1.],'MAX')]:
        g=scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_SPHERE,np.array([.008,0,0]),point,np.eye(3).ravel(),np.array(color))
        g.label=label;scene.ngeom+=1

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--rango',choices=['sac','actuador','modelo'],default='sac')
    p.add_argument('--eje',choices=['todos']+AXES,default='todos')
    p.add_argument('--comprobar',action='store_true',help='Comprueba rangos y dibujo sin abrir ventana')
    args=p.parse_args()
    model=mujoco.MjModel.from_xml_path(str(HERE/'scara_sac.xml'))
    data=mujoco.MjData(model);qids=[model.jnt_qposadr[model.joint(n).id] for n in NAMES]
    print('LIMITES CONFIGURADOS, no limites mecanicos calibrados del robot.')
    for kind in ['sac','actuador','modelo']:
        v=limits(model,kind)*np.array([[180/np.pi],[180/np.pi],[1000.]])
        print(f'{kind}: hombro {v[0]} grados; codo {v[1]} grados; Z {v[2]} mm.')
    print('Angulos relativos al cero nominal del modelo. Z es desplazamiento, no altura sobre la mesa.')
    print('Vista geometrica: qpos + mj_forward, sin mj_step. Puede atravesar piezas: no valida colisiones.')
    if args.comprobar:
        scene=mujoco.MjvScene(model,maxgeom=100)
        for kind in ['sac','actuador','modelo']:
            for axis,bounds in enumerate(limits(model,kind)):
                points=sample_path(model,axis,bounds)
                assert np.isfinite(points).all()
                overlay(scene,points)
                assert scene.ngeom==62
        print('OK: 9 recorridos geometricos y marcadores comprobados; no se abrio visor.');return
    from mujoco import viewer
    chosen=range(3) if args.eje=='todos' else [AXES.index(args.eje)]
    paths={axis:sample_path(model,axis,limits(model,args.rango)[axis]) for axis in chosen}
    print('Rojo=MIN, verde=MAX, amarillo=recorrido del TCP con los otros ejes fijos.')
    print('Cada eje tarda 10 s en ir al maximo y volver. Cierra la ventana para salir.')
    started=time.perf_counter();last_axis=None
    with viewer.launch_passive(model,data) as v:
        with v.lock():
            v.cam.lookat[:]=model.stat.center;v.cam.distance=1.1;v.cam.azimuth=110;v.cam.elevation=-30
            v.opt.sitegroup[5]=0
        while v.is_running():
            elapsed=time.perf_counter()-started;sequence=list(chosen)
            axis=sequence[int(elapsed//10)%len(sequence)];phase=elapsed%10/10
            lo,hi=limits(model,args.rango)[axis];q=lo+(hi-lo)*(.5-.5*np.cos(2*np.pi*phase))
            with v.lock():
                data.qpos[qids]=[0.,0.,.0885];data.qpos[qids[axis]]=q
                mujoco.mj_forward(model,data)
                overlay(v.user_scn,paths[axis])
            if axis!=last_axis:
                factor=1000 if axis==2 else 180/np.pi;unit='mm' if axis==2 else 'grados'
                print(f'{args.rango} / {AXES[axis]}: {lo*factor:.1f} a {hi*factor:.1f} {unit}',flush=True);last_axis=axis
            v.sync();time.sleep(.02)
if __name__=='__main__':main()
