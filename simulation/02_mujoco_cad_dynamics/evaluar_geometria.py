"""Compara el TCP de MuJoCo con geometria independiente; no entrena ni mueve hardware."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import platform

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent


def rotate_z(vector, angle):
    x, y, z = vector
    c, s = math.cos(angle), math.sin(angle)
    return np.array([c*x-s*y, s*x+c*y, z])


def command_offset(config, axis, value):
    item = config['axes'][axis]
    low, high = item['command_limits']
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{axis}: comando fuera del intervalo [{low}, {high}]')
    mapping = item['cad_mapping']
    return mapping['scene_sign'] * math.radians(value - mapping['command_at_cad_pose'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--semilla', type=int, default=20261020)
    parser.add_argument('--muestras', type=int, default=1000)
    parser.add_argument('--salida', type=Path, default=HERE/'evaluacion_geometrica')
    args = parser.parse_args()
    if args.muestras < 1 or args.semilla < 0:
        parser.error('Usa al menos una muestra y una semilla no negativa.')
    config = json.loads((HERE/'ceros_y_limites_v1.json').read_text(encoding='utf-8'))
    report = json.loads((HERE/'ejes_y_componentes.json').read_text(encoding='utf-8'))
    tcp = json.loads((HERE/'tcp_propuesto.json').read_text(encoding='utf-8'))
    model = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_referencia_giros.xml'))
    data = mujoco.MjData(model)
    if model.nu != 0:
        raise RuntimeError('Esta evaluacion espera un modelo sin actuadores.')
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, 'tcp_propuesto')
    if site < 0:
        raise RuntimeError('Falta el punto TCP.')
    shoulder = np.array(report['axes']['joint_1']['point_world_m'])
    elbow = np.array(report['axes']['joint_2']['point_world_m'])
    point = np.array(tcp['point_world_m_at_cad_pose'])
    joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)
                 for n in ['joint_1', 'joint_2']]
    if min(joint_ids) < 0:
        raise RuntimeError('Faltan las articulaciones de hombro o codo.')
    rng = np.random.default_rng(args.semilla)
    fixed = [(s,e) for s in [-90,0,90] for e in [-180,0,180]]
    cases = fixed + list(zip(rng.uniform(-90,90,args.muestras),
                            rng.uniform(-180,180,args.muestras)))
    rows = []
    for index, (s,e) in enumerate(cases):
        qs, qe = command_offset(config,'S',s), command_offset(config,'E',e)
        data.qpos[:] = 0  # Z y muneca en postura CAD: no representa un comando Z=0 o W=0.
        data.qvel[:] = 0
        for joint, q in zip(joint_ids, [qs,qe]):
            lo,hi = model.jnt_range[joint]
            if not model.jnt_limited[joint] or not lo-1e-10 <= q <= hi+1e-10:
                raise RuntimeError('Inconsistencia entre limites de comando y XML.')
            data.qpos[model.jnt_qposadr[joint]] = q
        mujoco.mj_forward(model,data)
        # Vectores medidos del CAD; no usa transformaciones calculadas por MuJoCo.
        expected = shoulder + rotate_z(elbow-shoulder,qs) + rotate_z(point-elbow,qs+qe)
        actual = data.site_xpos[site].copy()
        error = float(np.linalg.norm(actual-expected))
        rows.append([index,'limite_o_cero' if index < len(fixed) else 'aleatorio',
                     float(s),float(e),*actual.tolist(),*expected.tolist(),error])
    errors = np.array([row[-1] for row in rows])
    maximum = float(errors.max())
    tolerance = 1e-9
    paths = [HERE/n for n in ['evaluar_geometria.py','scara_v1_referencia_giros.xml',
                             'ceros_y_limites_v1.json','ejes_y_componentes.json','tcp_propuesto.json']]
    paths += sorted((HERE/'meshes').glob('*.stl'))
    hashes = {str(p.relative_to(HERE)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest()
              for p in paths}
    result = dict(status='passed' if maximum <= tolerance else 'failed',
                  seed=args.semilla,random_cases=args.muestras,fixed_cases=len(fixed),
                  total_cases=len(rows),error_max_m=maximum,
                  error_rms_m=float(np.sqrt(np.mean(errors**2))),tolerance_m=tolerance,
                  versions=dict(python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__),
                  input_sha256=hashes,robot_version='v1',simulation_steps=0,
                  Z='Fixed CAD offset; physical zero unknown',
                  wrist='Fixed CAD offset; servo command unknown',
                  collisions_checked=False,dynamics_validated=False,hardware_accuracy_measured=False,
                  note='Numerical agreement between two geometric calculations, not real robot accuracy or collision-free reachability.')
    args.salida.mkdir(parents=True,exist_ok=True)
    with (args.salida/'poses_tcp.csv').open('w',encoding='utf-8',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['case','type','S_deg','E_deg','mujoco_x_m','mujoco_y_m','mujoco_z_m',
                         'reference_x_m','reference_y_m','reference_z_m','difference_m'])
        writer.writerows(rows)
    (args.salida/'resultado.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print(f'{len(rows)} posiciones; diferencia maxima entre calculos: {maximum:.3e} m.')
    print('Es coherencia geometrica, no precision del robot real ni prueba de colisiones.')
    print(f'Resultados: {args.salida.resolve()}')
    if maximum > tolerance:
        raise SystemExit('Fallo: diferencia superior a la tolerancia.')


if __name__ == '__main__':
    main()
