"""Postura nominal S/E del v1. Z y muneca conservan la postura CAD, sin hardware."""
import argparse
import json
import math
from pathlib import Path
import time

import mujoco

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hombro', type=float, default=0)
    parser.add_argument('--codo', type=float, default=0)
    parser.add_argument('--solo-verificar', action='store_true')
    args = parser.parse_args()
    config = json.loads((HERE / 'ceros_y_limites_v1.json').read_text(encoding='utf-8'))
    model = mujoco.MjModel.from_xml_path(str(HERE / 'scara_v1_referencia_giros.xml'))
    data = mujoco.MjData(model)
    for key, value in [('S', args.hombro), ('E', args.codo)]:
        item = config['axes'][key]
        lo, hi = item['command_limits']
        if not math.isfinite(value) or not lo <= value <= hi:
            parser.error(f'{key}: valor fuera del intervalo [{lo}, {hi}] grados')
        mapping = item['cad_mapping']
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, item['joint'])
        data.qpos[model.jnt_qposadr[joint]] = mapping['scene_sign'] * math.radians(value - mapping['command_at_cad_pose'])
    mujoco.mj_forward(model, data)
    print(f'Referencia nominal: hombro {args.hombro:g} grados; codo {args.codo:g} grados.')
    print('Z y muneca en postura CAD: esta NO es la postura completa de homing.')
    print('Sin dinamica ni colisiones; limites de comando, pendientes de validacion mecanica.')
    if args.solo_verificar:
        return
    from mujoco import viewer
    with viewer.launch_passive(model, data) as window:
        with window.lock():
            window.opt.geomgroup[:] = 1
            window.opt.sitegroup[:] = 1
            window.cam.lookat[:] = model.stat.center
            window.cam.distance = 1.35 * model.stat.extent
            window.cam.azimuth = 110
            window.cam.elevation = -20
        while window.is_running():
            window.sync()
            time.sleep(1 / 60)


if __name__ == '__main__':
    main()
