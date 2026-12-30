"""Extiende el banco del hombro a dos ejes; todos los parametros son provisionales."""
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent.parent


def main():
    tree = ET.parse(HERE/'scara_v1_hombro_dinamico.xml')
    root = tree.getroot()
    root.set('model','SCARA_v1_HOMBRO_CODO_DINAMICOS_PROVISIONALES')
    body = root.find('.//body[@name="brazo_2"]')
    # El cero nominal ya esta incorporado en la orientacion de este cuerpo.
    body.insert(0,ET.Element('joint',name='joint_2',type='hinge',axis='0 0 1',
                             limited='true',range=f'{-math.pi:.17g} {math.pi:.17g}',
                             damping='.03',armature='.002'))
    ET.SubElement(root.find('actuator'),'position',name='codo_objetivo_rad',joint='joint_2',
                  kp='2',kv='.3',ctrllimited='true',
                  ctrlrange=f'{-math.pi/3:.17g} {math.pi/3:.17g}',
                  forcelimited='true',forcerange='-.8 .8')
    ET.indent(tree,space='  ')
    tree.write(HERE/'scara_v1_codo_dinamico.xml',encoding='utf-8',xml_declaration=True)
    shoulder = json.loads((HERE/'parametros_hombro_provisionales.json').read_text(encoding='utf-8'))
    config = dict(robot_version='v1',status='demonstration_parameters_not_identified_on_hardware',
                  free_joints=['joint_1','joint_2'],
                  shoulder=dict(positive_direction='clockwise viewed from above',joint_range_deg=[-90,90],
                                demo_control_range_deg=[-45,45],position_kp_Nm_per_rad=4,
                                velocity_kv_Nm_s_per_rad=.8,joint_damping_Nm_s_per_rad=.05,
                                armature_kg_m2=.005,torque_limit_Nm=1.5),
                  elbow=dict(positive_direction='counterclockwise viewed from above',joint_range_deg=[-180,180],
                             demo_control_range_deg=[-60,60],position_kp_Nm_per_rad=2,
                             velocity_kv_Nm_s_per_rad=.3,joint_damping_Nm_s_per_rad=.03,
                             armature_kg_m2=.002,torque_limit_Nm=.8),
                  mass_proxies=shoulder['mass_proxies'],timestep_s=.002,integrator='implicitfast',
                  gravity_m_s2=[0,0,-9.81],contacts=False,
                  fixed_axes={k:v for k,v in shoulder['fixed_axes'].items() if k!='E'},
                  control_model='Two ideal position servos with damping and limited joint torque; no identified motor/driver/gearbox model',
                  purpose='Check coupled shoulder/elbow control and logging before identifying real dynamics',
                  source_sha256={n:hashlib.sha256((HERE/n).read_bytes()).hexdigest() for n in
                                 ['scara_v1_hombro_dinamico.xml','parametros_hombro_provisionales.json']})
    (HERE/'parametros_codo_provisionales.json').write_text(json.dumps(config,indent=2)+'\n',encoding='utf-8')


if __name__ == '__main__':
    main()
