"""Compara el controlador base con compensacion de velocidad, sin cambiar el modelo."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from probar_trayectoria import run, view_trial

HERE = Path(__file__).resolve().parent
DEST = HERE/'comparacion_controladores'


def model_signature(model):
    digest = hashlib.sha256()
    for name in ['body_mass','body_inertia','body_ipos','dof_damping','dof_armature',
                 'jnt_axis','jnt_range','actuator_gainprm','actuator_biasprm',
                 'actuator_ctrlrange','actuator_forcerange']:
        digest.update(np.asarray(getattr(model,name)).tobytes())
    digest.update(model.opt.gravity.tobytes())
    digest.update(str(model.opt.timestep).encode())
    return digest.hexdigest()


def analyse_base(path):
    with path.open(encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    result = {}
    for axis,unit in [('S','deg'),('E','deg'),('Z','mm')]:
        velocity = np.array([float(r[f'desired_{axis}_velocity_{unit}_s']) for r in rows])
        error = np.array([float(r[f'target_{axis}_{unit}'])-float(r[f'{axis}_{unit}']) for r in rows])
        moving = np.abs(velocity)>max(np.max(np.abs(velocity))*.05,1e-9)
        result[axis] = dict(peak_error=float(np.max(np.abs(error))),error_unit=unit,
                            error_velocity_correlation=float(np.corrcoef(error[moving],velocity[moving])[0,1]))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sin-visor',action='store_true')
    args = parser.parse_args()
    results = {}
    signatures = []
    for controller in ['base','velocidad']:
        print(f'\nEvaluando: {controller}',flush=True)
        model = mujoco.MjModel.from_xml_path(str(HERE/'scara_v1_trayectoria.xml'))
        data = mujoco.MjData(model)
        before = model_signature(model)
        results[controller] = run(model,data,controller=controller,output_dir=DEST/controller)
        if model_signature(model)!=before:
            raise RuntimeError('Se modificaron los parametros del modelo durante la evaluacion.')
        signatures.append(before)
    if len(set(signatures))!=1:
        raise RuntimeError('Las condiciones del modelo no coinciden entre controladores.')
    base,trial = results['base'],results['velocidad']
    if any(r['status']!='endpoint_checks_passed' for r in [base,trial]):
        raise RuntimeError('Al menos un ensayo no completo sus criterios finales.')
    maximum_reduction = 100*(1-trial['TCP_tracking_max_mm']/base['TCP_tracking_max_mm'])
    rms_reduction = 100*(1-trial['TCP_tracking_rms_mm']/base['TCP_tracking_rms_mm'])
    improved = maximum_reduction>0 and rms_reduction>0
    report = dict(status='improved_on_this_trajectory' if improved else 'not_improved_on_this_trajectory',
                  model_signature=signatures[0],same_model_and_trajectory=True,
                  change='Servo input = desired position + (kv/kp)*desired velocity; geometric reference stays unchanged',
                  mass_gain_force_limit_timestep_or_duration_changes=False,
                  compensation_ratios_s=trial['velocity_feedforward_ratios_s'],
                  max_error_reduction_percent=maximum_reduction,rms_error_reduction_percent=rms_reduction,
                  base_analysis=analyse_base(DEST/'base/respuesta.csv'),results=results,
                  comparison_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  scope='Same provisional model and fixed test trajectory only; no hardware validation or SAC',
                  reference='https://mujoco.readthedocs.io/en/3.2.6/XMLreference.html#actuator-position')
    DEST.mkdir(exist_ok=True)
    (DEST/'comparacion.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    print('\nCOMPARACION DEL BANCO PROVISIONAL',flush=True)
    print(f"Maximo TCP: {base['TCP_tracking_max_mm']:.2f} -> {trial['TCP_tracking_max_mm']:.2f} mm ({maximum_reduction:.1f}% menos).",flush=True)
    print(f"RMS TCP: {base['TCP_tracking_rms_mm']:.2f} -> {trial['TCP_tracking_rms_mm']:.2f} mm ({rms_reduction:.1f}% menos).",flush=True)
    print('Mismas masas, inercias, ganancias, limites y duracion. Sin SAC ni validacion fisica.',flush=True)
    if not improved:
        raise SystemExit('La compensacion no mejoro ambas metricas en este ensayo.')
    if not args.sin_visor:
        print('Se abrira la secuencia con compensacion de velocidad. 6 pausa/reanuda.',flush=True)
        view_trial('velocidad',DEST/'reproduccion_visual')


if __name__ == '__main__':
    main()
