from pathlib import Path
import sys,runpy,json,collections,math
sys.path.insert(0,str(Path('work/cad_runtime').resolve()))
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepTools import BRepTools

ctx=runpy.run_path('work/inspeccionar_step_ocp.py')
selected={'bearing_6817','Ring 45t','SOLID','Ring 45t_CPY','MG995','Extremo Efector','Brazo','Brazo1_CPY','Shoulder','T8x 500mmLeadScrew','grbk','Stepper Motor Nema 17_'}
results=[]
cache=Path('work/cad_brep_cache');cache.mkdir(exist_ok=True)
for i,(r,shape) in enumerate(ctx['placed_instances']):
 if r['name'] not in selected:continue
 filename=cache/f'instancia_{i:03}.brep'
 BRepTools.Write_s(shape,str(filename))
 axes={}
 faces=TopExp_Explorer(shape,TopAbs_FACE)
 while faces.More():
  face=TopoDS.Face_s(faces.Current());s=BRepAdaptor_Surface(face,True)
  if s.GetType()==GeomAbs_Cylinder:
   c=s.Cylinder();a=c.Axis();p=list(a.Location().Coord());v=list(a.Direction().Coord())
   if next((x for x in v if abs(x)>1e-6),1)<0:v=[-x for x in v]
   dot=sum(x*y for x,y in zip(p,v));perp=[x-dot*y for x,y in zip(p,v)]
   key=tuple(round(x,3) for x in v+perp)
   props=GProp_GProps();BRepGProp.SurfaceProperties_s(face,props)
   d=axes.setdefault(key,{'direction_cad':v,'line_point_perp_mm':perp,'radii_mm':[],'area_mm2':0,'faces':0})
   d['area_mm2']+=props.Mass();d['faces']+=1;d['radii_mm'].append(c.Radius())
  faces.Next()
 record=dict(r,cache_brep=str(filename),cylinder_axes=sorted(axes.values(),key=lambda a:-a['area_mm2']))
 results.append(record)
 print('\n',r['instance'],r['name'],flush=True)
 for a in record['cylinder_axes'][:6]:
  print(' area',round(a['area_mm2'],1),'r',sorted(set(round(x,3) for x in a['radii_mm'])),'dir',[round(x,5) for x in a['direction_cad']],'p_perp',[round(x,4) for x in a['line_point_perp_mm']],flush=True)
Path('work/ejes_superficies_v1.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
print('Axes extracted for',len(results),'components',flush=True)
