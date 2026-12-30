from pathlib import Path
import runpy, sys, json, hashlib, struct, time

sys.path.insert(0, str(Path('work/cad_runtime').resolve()))
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TDF import TDF_Label
from OCP.TCollection import TCollection_AsciiString
from OCP.TDF import TDF_Tool
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

ctx = runpy.run_path('work/inspeccionar_step_ocp.py')
tool, roots = ctx['tool'], ctx['roots']
if roots.Length() != 1:
    raise RuntimeError(f'Expected one assembly root, got {roots.Length()}')
out = Path('outputs/scara_v1_cad_estatico')
(out/'meshes').mkdir(parents=True, exist_ok=True)
shape = tool.GetShape_s(roots.Value(1))
box = Bnd_Box(); BRepBndLib.AddOptimal_s(shape,box,False,False)
bounds = box.Get()
print('Assembly bounds mm:',bounds,flush=True)
mesh = BRepMesh_IncrementalMesh(shape,0.8,False,0.4,True)
if not mesh.IsDone():
    raise RuntimeError('Tessellation failed')
faces = TopExp_Explorer(shape, TopAbs_FACE)
face_count = 0; skipped = []
while faces.More():
    face = TopoDS.Face_s(faces.Current())
    tri = BRep_Tool.Triangulation_s(face, TopLoc_Location())
    if tri is None or tri.NbTriangles() == 0:
        properties = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face,properties)
        skipped.append({'face_index':face_count,'area_mm2':properties.Mass()})
    face_count += 1
    faces.Next()
print('Triangulation audit:',face_count,'faces;',len(skipped),'unmeshed;',sum(x['area_mm2'] for x in skipped),'mm2 missing',flush=True)
writer = StlAPI_Writer(); writer.ASCIIMode = False
path = out/'meshes/scara_v1_ensamblaje.stl'
if not writer.Write(shape,str(path)):
    raise RuntimeError('STL export failed')
with path.open('rb') as f:
    f.seek(80); triangles = struct.unpack('<I',f.read(4))[0]
if path.stat().st_size != 84 + 50*triangles:
    raise RuntimeError('STL size mismatch')
manifest = {
 'source_step':str(ctx['source']),
 'source_sha256':hashlib.sha256(ctx['source'].read_bytes()).hexdigest(),
 'robot_version':'v1', 'stage':'static_CAD_preview_no_actuators_or_dynamics',
 'cad_reader':'cadquery-ocp-novtk==7.9.3.0', 'import_output_unit':'mm',
 'mesh_to_meters_scale':0.001, 'meshing_deflection_mm':0.8,'meshing_angle_rad':0.4,
 'bounds_mm':bounds,'triangles':triangles,'mesh_bytes':path.stat().st_size,
 'face_count':face_count,'unmeshed_faces':skipped,
 'instances':ctx['records'],
 'warning':'This is a rigid visual assembly; no physical properties or joint grouping are validated.'
}
(out/'manifest_cad.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
print('STL exported:',triangles,'triangles;',path.stat().st_size,'bytes',flush=True)
