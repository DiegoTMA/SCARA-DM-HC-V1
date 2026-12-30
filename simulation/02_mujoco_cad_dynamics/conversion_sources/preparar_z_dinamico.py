"""Banco provisional de tres ejes; cero Z elegido para la simulacion, no medido."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent.parent


def main():
    prior = json.loads((HERE/'parametros_codo_provisionales.json').read_text(encoding='utf-8'))
    refs = json.loads((HERE/'ceros_y_limites_v1.json').read_text(encoding='utf-8'))
    travel = refs['axes']['Z']['user_reported_travel_mm']/1000
    carriage_mass = 1.2
    moving_mass = carriage_mass + sum(v['mass_kg'] for v in prior['mass_proxies'])
    gravity_force = moving_mass*9.81
    tree = ET.parse(HERE/'scara_v1_codo_dinamico.xml')
    root = tree.getroot()
    root.set('model','SCARA_v1_Z_HOMBRO_CODO_PROVISIONALES')
    body = root.find('.//body[@name="carro_z"]')
    body.insert(0,ET.Element('joint',name='joint_z',type='slide',axis='0 0 1',
                             limited='true',range=f'0 {travel:.17g}',damping='5',armature='.1'))
    ET.SubElement(body,'inertial',pos='0 0 0',mass=str(carriage_mass),diaginertia='.005 .005 .005')
    # Servo de posicion con amortiguamiento y compensacion explicita del peso
    # de las masas SUPUESTAS. Su fuerza total queda limitada, incluida esta compensacion.
    ET.SubElement(root.find('actuator'),'general',name='z_objetivo_m',joint='joint_z',
                  gaintype='fixed',gainprm='800',biastype='affine',
                  biasprm=f'{gravity_force:.17g} -800 -90',
                  ctrllimited='true',ctrlrange=f'0 {travel:.17g}',
                  forcelimited='true',forcerange='-80 80')
    ET.indent(tree,space='  ')
    tree.write(HERE/'scara_v1_z_dinamico.xml',encoding='utf-8',xml_declaration=True)
    config = dict(robot_version='v1',status='demonstration_parameters_not_identified_on_hardware',
                  free_joints=['joint_z','joint_1','joint_2'],
                  shoulder=prior['shoulder'],elbow=prior['elbow'],mass_proxies=prior['mass_proxies'],
                  Z=dict(travel_m=travel,travel_source='177 mm reported by user, separate from firmware 180 mm',
                         zero='Simulation convention: imported CAD height is assigned provisional Z=0; physical lower-endstop height unknown',
                         positive_direction='upwards; lifts carriage, both arms and gripper',
                         initial_position_m=.05,position_kp_N_per_m=800,
                         velocity_kv_N_s_per_m=90,joint_damping_N_s_per_m=5,
                         armature_equivalent_kg=.1,force_limit_N=80,
                         carriage_mass_kg=carriage_mass,carriage_com_body_m=[0,0,0],
                         carriage_inertia_com_kg_m2=[.005]*3,total_moving_mass_kg=moving_mass,
                         gravity_feedforward_N=gravity_force,
                         force_equation='clip(800*(target_m - q_m) - 90*qvel_m_s + assumed_moving_mass*9.81, -80, 80)',
                         force_model='Ideal linear actuator at carriage; no screw, stepper, driver, gearing or power model'),
                  timestep_s=.002,integrator='implicitfast',gravity_m_s2=[0,0,-9.81],contacts=False,
                  fixed_axes={k:v for k,v in prior['fixed_axes'].items() if k!='Z'},
                  source_sha256={n:hashlib.sha256((HERE/n).read_bytes()).hexdigest() for n in
                                 ['scara_v1_codo_dinamico.xml','parametros_codo_provisionales.json','ceros_y_limites_v1.json']})
    (HERE/'parametros_z_provisionales.json').write_text(json.dumps(config,indent=2)+'\n',encoding='utf-8')


if __name__ == '__main__':
    main()
