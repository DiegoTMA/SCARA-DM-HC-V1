"""Genera un banco provisional de un eje; conserva el modelo geometrico original."""
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent.parent


def quat_z(angle):
    return f'{math.cos(angle/2):.17g} 0 0 {math.sin(angle/2):.17g}'


def main():
    config = json.loads((HERE/'ceros_y_limites_v1.json').read_text(encoding='utf-8'))
    tree = ET.parse(HERE/'scara_v1_referencia_giros.xml')
    root = tree.getroot()
    root.set('model','SCARA_v1_HOMBRO_DINAMICO_PROVISIONAL')
    option = root.find('option')
    option.set('gravity','0 0 -9.81')
    option.set('integrator','implicitfast')
    # Solo el hombro queda libre; los otros ejes se fijan geometricamente.
    for body in root.findall('.//body'):
        for joint in list(body.findall('joint')):
            if joint.get('name') != 'joint_1':
                body.remove(joint)
        for inertia in list(body.findall('inertial')):
            body.remove(inertia)
    for axis,name in [('S','brazo_1'),('E','brazo_2')]:
        mapping = config['axes'][axis]['cad_mapping']
        zero_offset = mapping['scene_sign'] * math.radians(-mapping['command_at_cad_pose'])
        root.find(f'.//body[@name="{name}"]').set('quat',quat_z(zero_offset))
    shoulder = root.find('.//joint[@name="joint_1"]')
    shoulder.set('axis','0 0 -1')
    shoulder.set('range',f'{-math.pi/2:.17g} {math.pi/2:.17g}')
    shoulder.set('damping','.05')
    shoulder.set('armature','.005')
    # Masas, COM e inercias de demostracion, NO derivados de materiales del STEP.
    elbow_pos = [float(v) for v in root.find('.//body[@name="brazo_2"]').get('pos').split()]
    wrist_pos = [float(v) for v in root.find('.//body[@name="muneca"]').get('pos').split()]
    tcp_pos = [float(v) for v in root.find('.//site[@name="tcp_propuesto"]').get('pos').split()]
    proxies = [('brazo_1',.5,[v/2 for v in elbow_pos],.002),
               ('brazo_2',.4,[v/2 for v in wrist_pos],.001),
               ('muneca',.2,[v/2 for v in tcp_pos],.0005)]
    mass_records = []
    for name,mass,center,inertia in proxies:
        body = root.find(f'.//body[@name="{name}"]')
        ET.SubElement(body,'inertial',pos=' '.join(f'{v:.17g}' for v in center),
                      mass=str(mass),diaginertia=f'{inertia} {inertia} {inertia}')
        mass_records.append(dict(body=name,mass_kg=mass,com_body_m=center,
                                 inertia_com_kg_m2=[inertia]*3))
    actuator = ET.SubElement(root,'actuator')
    ET.SubElement(actuator,'position',name='hombro_objetivo_rad',joint='joint_1',
                  kp='4',kv='.8',ctrllimited='true',
                  ctrlrange=f'{-math.pi/4:.17g} {math.pi/4:.17g}',
                  forcelimited='true',forcerange='-1.5 1.5')
    ET.indent(tree,space='  ')
    tree.write(HERE/'scara_v1_hombro_dinamico.xml',encoding='utf-8',xml_declaration=True)
    parameters = dict(robot_version='v1',status='demonstration_parameters_not_identified_on_hardware',
                      one_free_joint='joint_1',positive_direction='clockwise viewed from above',
                      joint_range_deg=[-90,90],demo_control_range_deg=[-45,45],
                      position_kp_Nm_per_rad=4,velocity_kv_Nm_s_per_rad=.8,
                      joint_damping_Nm_s_per_rad=.05,armature_kg_m2=.005,
                      torque_limit_Nm=1.5,timestep_s=.002,integrator='implicitfast',
                      mass_proxies=mass_records,gravity_m_s2=[0,0,-9.81],contacts=False,
                      fixed_axes=dict(Z='CAD height, hardware zero unknown',E='nominal zero, extended',
                                      W='CAD orientation, servo command unknown',C='CAD opening'),
                      control_model='Ideal position servo with damping and limited joint torque; not a stepper-driver or gearbox model',
                      purpose='Exercise actuator/ctrl/mj_step and logging before identifying real dynamics',
                      source_sha256={n:hashlib.sha256((HERE/n).read_bytes()).hexdigest() for n in
                                     ['scara_v1_referencia_giros.xml','ceros_y_limites_v1.json']})
    (HERE/'parametros_hombro_provisionales.json').write_text(json.dumps(parameters,indent=2)+'\n',encoding='utf-8')


if __name__ == '__main__':
    main()
