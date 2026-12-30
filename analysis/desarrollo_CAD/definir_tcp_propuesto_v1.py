"""Define a reproducible proposed TCP from two finger-tip CAD cross-sections."""
from pathlib import Path
import json, math, hashlib
import numpy as np
from xml.etree.ElementTree import parse, SubElement, indent

r=Path('outputs/scara_v1_cad_articulado')
sections=json.loads(Path('work/tcp_sections.json').read_text(encoding='utf-8'))
centers=np.array([x['section_perimeter_centroid_mm'] for x in sections])
tcp_cad=centers.mean(axis=0)
scene=lambda p:np.array([p[0],-p[2],p[1]])*.001
tcp_world=scene(tcp_cad)
report=json.loads((r/'ejes_y_componentes.json').read_text(encoding='utf-8'))
wrist=np.array(report['axes']['joint_muneca']['point_world_m'])
elbow=np.array(report['axes']['joint_2']['point_world_m'])
local=tcp_world-wrist
offset=float(np.linalg.norm(local[:2]))
effective=float(np.linalg.norm((tcp_world-elbow)[:2]))
meta={
 'robot_version':'v1','status':'proposed_not_physically_calibrated','user_approved':False,
 'source_step_sha256':report['source_step_sha256'],
 'method':'Midpoint between perimeter centroids of cross-sections through the two distal finger solids, 2 mm above their lowest CAD extent',
 'finger_solid_indices_in_grbk':[x['solid_index'] for x in sections],
 'cross_sections':sections,'section_offset_above_lowest_tip_mm':2.0,
 'point_cad_mm':tcp_cad.tolist(),'point_world_m_at_cad_pose':tcp_world.tolist(),
 'point_in_wrist_body_m':local.tolist(),'wrist_axis_planar_offset_m':offset,
 'elbow_to_proposed_tcp_planar_distance_m_at_cad_pose':effective,
 'legacy_second_length_m':0.19,
 'legacy_difference_m_at_cad_pose':effective-.19,
 'note':'This is a selected tool convention, not a unique TCP identified by the CAD. Actual contact point depends on object, finger pads and opening.',
 'opening_is_fixed_to_cad_pose':True,
 'hardware_zero_or_limits_changed':False,
 'old_firmware':{'name':'Scara_DM-HC_V1.ino','status':'old_copy_confirmed_by_user','used_for_current_parameters':False}
}
(r/'tcp_propuesto.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
tree=parse(r/'scara_v1_articulado.xml');root=tree.getroot()
body=root.find(".//body[@name='muneca']")
assert body is not None
for name in ['tcp_propuesto','proyeccion_eje_muneca_tcp','radio_eje_tcp']:
 for site in body.findall(f"site[@name='{name}']"):body.remove(site)
fmt=lambda p:' '.join(f'{float(x):.15g}' for x in p)
SubElement(body,'site',name='tcp_propuesto',type='sphere',pos=fmt(local),size='.004',rgba='1 .05 .65 1',group='4')
projection=np.array([0,0,local[2]])
SubElement(body,'site',name='proyeccion_eje_muneca_tcp',type='sphere',pos=fmt(projection),size='.002',rgba='1 1 1 1',group='4')
SubElement(body,'site',name='radio_eje_tcp',type='capsule',fromto=fmt(np.r_[projection,local]),size='.0008',rgba='1 1 1 1',group='4')
indent(root);tree.write(r/'scara_v1_articulado.xml',encoding='utf-8',xml_declaration=True)
report['proposed_tcp']=meta
report['firmware_provenance']={'Scara_DM-HC_V1.ino':'Old copy confirmed by user; do not apply its limits to current v1'}
(r/'ejes_y_componentes.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print('Proposed TCP world m:',tcp_world)
print('Wrist planar offset mm:',offset*1000,'elbow-to-TCP projection mm:',effective*1000)
