"""Prepare a proposed mechanical-group review, not an articulated robot."""
from pathlib import Path
import runpy,sys,json,struct,hashlib,csv
from xml.etree.ElementTree import Element,SubElement,ElementTree,indent
sys.path.insert(0,str(Path('work/cad_runtime').resolve()))
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer

ctx=runpy.run_path('work/inspeccionar_step_ocp.py')
groups=[
 {'id':0,'name':'base_fija','label':'Base y columna fijas','rgba':[0.65,0.68,0.72,1]},
 {'id':1,'name':'carro_z','label':'Carro que sube con Z','rgba':[0.65,0.25,0.85,1]},
 {'id':2,'name':'brazo_1','label':'Primer brazo','rgba':[1,0.48,0.06,1]},
 {'id':3,'name':'brazo_2','label':'Segundo brazo','rgba':[0.08,0.45,1,1]},
 {'id':4,'name':'pinza','label':'Conjunto de pinza','rgba':[0.15,0.8,0.3,1]},
 {'id':5,'name':'por_asignar','label':'Tornilleria, rodamientos o transmision por revisar','rgba':[1,0.12,0.35,1]}
]

def propose(r):
 name=r['name']; path='/'.join(r['path']); b=r['bounds_mm']
 if name.startswith('DIN') or 'bearing' in name.lower() or name=='6002':
  return 5,'Elementos en interfaces; no se asignan por cercania'
 if 'PLanetary' in path:
  return 5,'Transmision interna: falta distinguir piezas fijas y giratorias'
 if name in ['Base-new','Top lid','Bottom Lid','Power suply','RepRap','907','Steel rod 12mm_MIR','Flexible_coupling_for_3d_print','T8x 500mmLeadScrew','2040 Aluminim profile'] or name.startswith('Fused switch'):
  return 0,'Propuesta de pieza fija en traslacion; tornillo/acople conservan giro interno pendiente'
 if name in ['Shoulder','V Wheel'] or 'Nut Lead Screw' in path:
  return 1,'Propuesta de soporte del carro o elementos montados en el carro'
 if name in ['Brazo','Cover Arm1']:
  return 2,'Carcasa principal del primer brazo'
 if name in ['Brazo1_CPY','CoverArm2']:
  return 3,'Carcasa principal del segundo brazo'
 if name in ['grbk','MG995','Extremo Efector']:
  return 4,'Propuesta del conjunto distal; limites con brazo 2 y giro de muneca pendientes'
 if name=='Stepper Motor Nema 17_':
  cx=(b[0]+b[3])/2;cy=(b[1]+b[4])/2
  if cy<180:return 0,'Motor inferior, candidato a accionamiento Z fijo'
  if cx<-100:return 2,'Motor montado sobre primer brazo, propuesta por posicion CAD'
  return 1,'Motor sobre carro, propuesta por posicion CAD'
 return 5,'Sin asignacion mecanica confirmada'

out=Path('outputs/scara_v1_cad_grupos')
(out/'meshes').mkdir(parents=True,exist_ok=True)
root=Element('mujoco',model='SCARA_v1_GRUPOS_PROPUESTOS_ESTATICO')
SubElement(root,'compiler',angle='radian')
SubElement(root,'option',gravity='0 0 0')
SubElement(root,'statistic',center='-0.11 0.049 0.2475',extent='0.775')
assets=SubElement(root,'asset');world=SubElement(root,'worldbody')
SubElement(world,'light',pos='0 -0.5 1.5',dir='0 0 -1',diffuse='0.8 0.8 0.8',ambient='0.4 0.4 0.4')
SubElement(world,'geom',name='suelo_visual',type='plane',pos='0 0 -0.020',size='1 1 0.01',rgba='0.18 0.21 0.24 1',contype='0',conaffinity='0',group='0')
writer=StlAPI_Writer();writer.ASCIIMode=False
records=[];total=0;skipped=[]
for i,(r,shape) in enumerate(ctx['placed_instances']):
 group,reason=propose(r)
 mesh=BRepMesh_IncrementalMesh(shape,0.8,False,0.4,True)
 temp=Path(f'work/part_cad_{i:03}.stl')
 if not writer.Write(shape,str(temp)):
  skipped.append({'instance':r['instance'],'name':r['name'],'reason':'STL writer failed'})
  continue
 with temp.open('rb') as f:
  header=f.read(80);count=struct.unpack('<I',f.read(4))[0]
  files=[]
  for j,start in enumerate(range(0,count,120000)):
   n=min(120000,count-start);blob=f.read(50*n)
   if len(blob)!=50*n:raise RuntimeError('Truncated STL')
   filename=f'pieza_{i:03}_{j:02}.stl'
   dest=out/'meshes'/filename
   dest.write_bytes(header+struct.pack('<I',n)+blob)
   mesh_name=f'pieza_{i:03}_{j:02}'
   SubElement(assets,'mesh',name=mesh_name,file=f'meshes/{filename}',scale='0.001 0.001 0.001',inertia='shell')
   SubElement(world,'geom',name=mesh_name,type='mesh',mesh=mesh_name,quat='0.7071067811865476 0.7071067811865476 0 0',rgba=' '.join(map(str,groups[group]['rgba'])),contype='0',conaffinity='0',group=str(group))
   files.append({'file':f'meshes/{filename}','triangles':n})
  if count==0:skipped.append({'instance':r['instance'],'name':r['name'],'reason':'No triangles'})
 record=dict(r,group_id=group,group_name=groups[group]['name'],assignment_reason=reason,confirmed=False,mesh_files=files,triangles=count)
 records.append(record);total+=count
 if (i+1)%40==0:print('Converted instances:',i+1,flush=True)
indent(root);ElementTree(root).write(out/'scara_v1_grupos.xml',encoding='utf-8',xml_declaration=True)
manifest={'robot_version':'v1','status':'proposed_static_grouping_requires_review','source_sha256':hashlib.sha256(ctx['source'].read_bytes()).hexdigest(),'length_unit_after_import':'mm','mesh_scale_to_m':0.001,'grouping_confirmed':False,'groups':groups,'instances':records,'skipped_instances':skipped,'triangles':total,'cad_import_has_known_missing_faces':True,'note':'Groups describe proposed rigid-body ownership, not all internal motor/gear motion. No dynamics or articulation is implemented.'}
(out/'grupos_propuestos.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
with (out/'componentes_por_grupo.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f);w.writerow(['instancia','pieza','grupo_propuesto','motivo','confirmado'])
 for r in records:w.writerow([r['instance'],r['name'],r['group_name'],r['assignment_reason'],'no'])
print('Done:',len(records),'records,',total,'triangles; skipped:',len(skipped),flush=True)
