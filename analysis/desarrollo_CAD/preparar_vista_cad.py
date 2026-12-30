from pathlib import Path
import json,struct,math
from xml.etree.ElementTree import Element,SubElement,indent,ElementTree

r=Path('outputs/scara_v1_cad_estatico')
source=r/'meshes/scara_v1_ensamblaje.stl'
manifest=json.loads((r/'manifest_cad.json').read_text(encoding='utf-8'))
chunks=[]
with source.open('rb') as f:
    header=f.read(80)
    count=struct.unpack('<I',f.read(4))[0]
    for i,start in enumerate(range(0,count,120000)):
        size=min(120000,count-start)
        target=r/f'meshes/scara_cad_{i:02}.stl'
        with target.open('wb') as out:
            out.write(header)
            out.write(struct.pack('<I',size))
            data=f.read(50*size)
            if len(data)!=50*size:
                raise RuntimeError('STL incompleto')
            out.write(data)
        chunks.append({'file':f'meshes/{target.name}','triangles':size})
if sum(c['triangles'] for c in chunks)!=count:
    raise RuntimeError('Error repartiendo triangulos')
b=manifest['bounds_mm']
center=[(b[0]+b[3])*0.0005,-(b[2]+b[5])*0.0005,(b[1]+b[4])*0.0005]
extent=max(b[i+3]-b[i] for i in range(3))*.001
root=Element('mujoco',model='SCARA_v1_CAD_ESTATICO')
SubElement(root,'compiler',angle='radian')
SubElement(root,'option',gravity='0 0 0')
SubElement(root,'statistic',center=' '.join(str(x) for x in center),extent=str(extent))
asset=SubElement(root,'asset')
world=SubElement(root,'worldbody')
SubElement(world,'light',pos='0 -0.5 1.5',dir='0 0 -1',diffuse='0.8 0.8 0.8',ambient='0.4 0.4 0.4')
for i,c in enumerate(chunks):
    name=f'cad_v1_{i:02}'
    SubElement(asset,'mesh',name=name,file=c['file'],scale='0.001 0.001 0.001',inertia='shell')
    SubElement(world,'geom',name=f'vista_{i:02}',type='mesh',mesh=name,
               quat='0.7071067811865476 0.7071067811865476 0 0',
               rgba='0.8 0.83 0.87 1',contype='0',conaffinity='0',group='1')
SubElement(world,'geom',name='suelo_visual',type='plane',pos=f'0 0 {b[1]*.001-.005}',size='1 1 0.01',rgba='0.22 0.25 0.28 1',contype='0',conaffinity='0')
indent(root)
ElementTree(root).write(r/'scara_v1_cad.xml',encoding='utf-8',xml_declaration=True)
manifest['preview_meshes']=chunks
manifest['preview_display_transform']='mm to m, then +90 degrees around X to display CAD Y upward as MuJoCo Z upward'
manifest['chunking_note']='Triangle blocks for static visualization; these blocks are NOT robot links or collision shapes'
(r/'manifest_cad.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
print('Preparados',len(chunks),'bloques STL,',count,'triangulos en total.')
