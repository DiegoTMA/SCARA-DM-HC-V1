"""Build a geometrical articulation review from measured CAD axes, not dynamics."""
from pathlib import Path
import json, math, shutil, csv
import numpy as np
from xml.etree.ElementTree import Element,SubElement,ElementTree,indent

root=Path('outputs/scara_v1_cad_articulado');(root/'meshes').mkdir(parents=True,exist_ok=True)
source=Path('outputs/scara_v1_cad_grupos')
parts=json.loads((source/'grupos_propuestos.json').read_text(encoding='utf-8'))
surfaces=json.loads(Path('work/ejes_superficies_v1.json').read_text(encoding='utf-8'))
bearings=[r for r in surfaces if r['name']=='bearing_6817']
proximal=max(bearings,key=lambda r:r['cylinder_axes'][0]['line_point_perp_mm'][0])
distal=min(bearings,key=lambda r:r['cylinder_axes'][0]['line_point_perp_mm'][0])
wrist_servo=next(r for r in surfaces if r['name']=='MG995' and r['bounds_mm'][1]>170)
grip_servo=next(r for r in surfaces if r['name']=='MG995' and r['bounds_mm'][1]<170)
leadscrew=next(r for r in surfaces if r['name']=='T8x 500mmLeadScrew')

def chosen_point(record):
    p=np.array(record['cylinder_axes'][0]['line_point_perp_mm'],float)
    p[1]=(record['bounds_mm'][1]+record['bounds_mm'][4])/2
    return p

def scene(p):return np.array([p[0],-p[2],p[1]])*.001

cad_points={'joint_z':chosen_point(leadscrew),'joint_1':chosen_point(proximal),
            'joint_2':chosen_point(distal),'joint_muneca':chosen_point(wrist_servo)}
points={k:scene(v) for k,v in cad_points.items()}
lengths=[np.linalg.norm((points[b]-points[a])[:2]) for a,b in [('joint_1','joint_2'),('joint_2','joint_muneca')]]
report={'robot_version':'v1','source_step_sha256':parts['source_sha256'],
        'method':'Analytic cylindrical surfaces from OCCT BRepAdaptor_Surface; no axis fitted from screenshots',
        'frame':'CAD coordinates mm, converted to world meters by (x,-z,y)*0.001',
        'axes':{},'axis_distances_m':{'shoulder_to_elbow':float(lengths[0]),'elbow_to_wrist':float(lengths[1])},
        'legacy_lengths_m':[0.18,0.19],
        'length_discrepancy_note':'The second value measures elbow-to-wrist, not an established TCP. Do not overwrite legacy parameters before tool-frame reconciliation.',
        'cad_pose_is_hardware_zero':False,'hardware_axis_signs_confirmed':False,
        'joint_limits_confirmed':False,'inertias_calibrated':False,
        'opening_mechanism':{'confirmed_present':True,'implemented':False,
            'servo_instance':grip_servo['instance'],
            'candidate_shaft_direction_cad':grip_servo['cylinder_axes'][0]['direction_cad'],
            'note':'Opening servo shaft is not itself a complete jaw-linkage model; fingers remain fixed in CAD pose.'}}
support={
 'joint_z':[leadscrew['instance'],'0:1:1:3:1','0:1:1:1:205'],
 'joint_1':[proximal['instance'],'0:1:1:1:207','0:1:1:1:214','0:1:1:64:1'],
 'joint_2':[distal['instance'],'0:1:1:1:207','0:1:1:1:213','0:1:1:47:1'],
 'joint_muneca':[wrist_servo['instance'],'0:1:1:1:213','0:1:1:1:215','0:1:1:1:197']}
for name,p in cad_points.items():
    report['axes'][name]={'type':'slide' if name=='joint_z' else 'hinge',
      'point_cad_mm':p.tolist(),'direction_cad':[0,1,0],
      'point_world_m':points[name].tolist(),'direction_world':[0,0,1],
      'supporting_instances':support[name],
      'origin_note':'Axial height chosen on the infinite axis for visualization; does not establish a unique mechanical datum.'}

# Confirm coaxiality independently in multiple CAD components.
checks=[]
for joint in ['joint_1','joint_2','joint_muneca']:
    target=cad_points[joint][[0,2]]
    for component in support[joint]:
        r=next((r for r in surfaces if r['instance']==component),None)
        if r is None:continue
        candidates=[a for a in r['cylinder_axes'] if abs(a['direction_cad'][1])>.999999]
        if not candidates:continue
        best=min(candidates,key=lambda a:np.linalg.norm(np.array(a['line_point_perp_mm'])[[0,2]]-target))
        distance=float(np.linalg.norm(np.array(best['line_point_perp_mm'])[[0,2]]-target))
        checks.append({'joint':joint,'component':component,'name':r['name'],'axis_line_distance_mm':distance})
        if distance>1e-5:raise RuntimeError(f'Coaxial evidence mismatch: {joint}, {component}, {distance}')
report['coaxiality_checks']=checks

colors={0:[.65,.68,.72,1],1:[.65,.25,.85,1],2:[1,.48,.06,1],3:[.08,.45,1,1],4:[.15,.8,.3,1]}
model=Element('mujoco',model='SCARA_v1_CAD_ARTICULACIONES_GEOMETRICAS')
SubElement(model,'compiler',angle='radian',inertiafromgeom='false',fusestatic='false')
opt=SubElement(model,'option',gravity='0 0 0',timestep='0.002')
SubElement(opt,'flag',contact='disable')
SubElement(model,'statistic',center='-0.11 0.049 0.28',extent='0.82')
assets=SubElement(model,'asset');world=SubElement(model,'worldbody')
SubElement(world,'light',pos='0 -0.5 1.5',dir='0 0 -1',ambient='.4 .4 .4',diffuse='.8 .8 .8')
SubElement(world,'geom',name='suelo_visual',type='plane',pos='0 0 -0.020',size='1 1 .01',rgba='.18 .21 .24 1',contype='0',conaffinity='0',group='0')
fmt=lambda p:' '.join(f'{float(x):.15g}' for x in p)
bodies={0:world};origins={0:np.zeros(3)}
for group,joint,parent in [(1,'joint_z',0),(2,'joint_1',1),(3,'joint_2',2),(4,'joint_muneca',3)]:
    origin=points[joint];origins[group]=origin
    body=SubElement(bodies[parent],'body',name=['','carro_z','brazo_1','brazo_2','muneca'][group],pos=fmt(origin-origins[parent]))
    # Compiler placeholders only: no force-based simulation in this scene.
    SubElement(body,'inertial',pos='0 0 0',mass='1',diaginertia='.001 .001 .001')
    SubElement(body,'joint',name=joint,type='slide' if group==1 else 'hinge',axis='0 0 1',limited='false')
    SubElement(body,'site',name=f'eje_{joint}',type='capsule',fromto='0 0 -.055 0 0 .055',size='.0025',rgba=fmt(colors[group]),group='5')
    SubElement(body,'site',name=f'centro_{joint}',type='sphere',pos='0 0 0',size='.006',rgba='1 1 0 1',group='5')
    bodies[group]=body

included=[];excluded=[]
for r in parts['instances']:
    group=r['group_id'];reason=r['assignment_reason']
    if group==5:
        excluded.append({'instance':r['instance'],'name':r['name'],'reason':'Ownership across joints not confirmed; omitted from moving preview, not frozen in world.'})
        continue
    # The upper servo stator and support plate stay attached to arm 2.
    # The lower gripper assembly rotates on its output shaft.
    if r['name']=='Extremo Efector' or r['instance']==wrist_servo['instance']:
        group=3;reason='Candidate fixed wrist support/stator on arm 2; analytic axis corroborated, rigid-body ownership still requires review.'
    meshes=[]
    for mesh in r['mesh_files']:
        filename=Path(mesh['file']).name
        shutil.copy2(source/mesh['file'],root/'meshes'/filename)
        name=Path(filename).stem
        SubElement(assets,'mesh',name=name,file=f'meshes/{filename}',scale='.001 .001 .001',inertia='shell')
        SubElement(bodies[group],'geom',name=name,type='mesh',mesh=name,pos=fmt(-origins[group]),quat='.7071067811865476 .7071067811865476 0 0',rgba=fmt(colors[group]),contype='0',conaffinity='0',group=str(group))
        meshes.append(name)
    included.append({'instance':r['instance'],'name':r['name'],'body_group':group,'geom_names':meshes,'reason':reason,'rigid_ownership_confirmed':False})
indent(model);ElementTree(model).write(root/'scara_v1_articulado.xml',encoding='utf-8',xml_declaration=True)
report['included_components']=included;report['excluded_components']=excluded
report['known_limitations']=['Nine untriangulated BRep faces from the prior conversion remain.',
    'Unknown fasteners, bearings and transmission internals are omitted from this moving preview.',
    'Rigid ownership of wrist support and individual internals is provisional.',
    'No hardware connection, actuators, calibrated masses, collision validation or SAC training.',
    'Joint values are offsets from CAD pose, not the old policy coordinates.']
(root/'ejes_y_componentes.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
with (root/'ejes_identificados.csv').open('w',newline='',encoding='utf-8-sig') as f:
    writer=csv.writer(f);writer.writerow(['articulacion','tipo','x_CAD_mm','y_CAD_mm','z_CAD_mm','direccion_CAD','limites_confirmados'])
    for name,a in report['axes'].items():writer.writerow([name,a['type'],*a['point_cad_mm'],'0 1 0','no'])
shutil.copy2('work/ejes_superficies_v1.json',root/'superficies_cilindricas_cad.json')
print('Articulaciones preparadas:',len(included),'componentes incluidos,',len(excluded),'pendientes omitidos.')
print('Distancias entre ejes en metros:',lengths)
