from pathlib import Path
import sys, json, time
sys.path.insert(0, str(Path('work/cad_runtime').resolve()))
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label, TDF_Tool
from OCP.TCollection import TCollection_AsciiString
from OCP.TDataStd import TDataStd_Name
from OCP.IFSelect import IFSelect_RetDone
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

source = Path(r'C:\Users\hanso\Desktop\archivos scara entrenamiento\Scara DM-HC.stp')
start = time.monotonic()
reader = STEPCAFControl_Reader()
reader.SetNameMode(True)
reader.SetColorMode(True)
reader.SetMatMode(True)
if reader.ReadFile(str(source)) != IFSelect_RetDone:
    raise RuntimeError('STEP read failed')
reader.ChangeReader().SetSystemLengthUnit(1.0)  # output CAD coordinates in mm
doc = TDocStd_Document(TCollection_ExtendedString('ScaraV1'))
if not reader.Transfer(doc):
    raise RuntimeError('STEP transfer failed')
print('STEP geometry loaded in',round(time.monotonic()-start,1),'s',flush=True)
tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

def name(label):
    attr = TDataStd_Name()
    return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else ''

def entry(label):
    value = TCollection_AsciiString()
    TDF_Tool.Entry_s(label, value)
    return value.ToCString()

records = []
placed_instances = []
def visit(label, parent_location, path):
    local = tool.GetLocation_s(label)
    location = parent_location.Multiplied(local)
    target = TDF_Label()
    if not tool.GetReferredShape_s(label, target):
        target = label
    n = name(target)
    children = TDF_LabelSequence()
    if tool.GetComponents_s(target, children, False):
        for i in range(1, children.Length()+1):
            visit(children.Value(i), location, path+[n])
    else:
        shape = tool.GetShape_s(target)
        if shape.IsNull():
            return
        # Definition shape may itself carry a local placement.
        placed = shape.Moved(location)
        box = Bnd_Box(); BRepBndLib.AddOptimal_s(placed, box, False, False)
        if box.IsVoid():
            return
        transform = location.Transformation()
        records.append({'name':n,'definition':entry(target),'path':path,
                        'instance':entry(label),'bounds_mm':box.Get(),
                        'placement_3x4':[[transform.Value(i,j) for j in range(1,5)] for i in range(1,4)]})
        placed_instances.append((records[-1], placed))

roots = TDF_LabelSequence(); tool.GetFreeShapes(roots)
for i in range(1, roots.Length()+1):
    visit(roots.Value(i), TopLoc_Location(), [])
out = Path('work/step_ocp_inspeccion.json')
out.write_text(json.dumps({'units':'mm','records':records},indent=2),encoding='utf-8')
print('Imported in',round(time.monotonic()-start,1),'s; instances:',len(records),flush=True)
for r in records:
    if any(x.lower() in r['name'].lower() for x in ['brazo','shoulder','base-new','gearbox','nema','lead','profile','extremo']):
        print(r['name'],r['definition'],[round(x,2) for x in r['bounds_mm']],flush=True)
