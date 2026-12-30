"""
Ensambla el paquete limpio SAC V2 (15_sac_v2_colab) copiando las mallas de V1
y generando scara_sac_v2.xml con colisiones primitivas en group="3".
"""
import pathlib
import shutil
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(
    r"c:\Users\diego\OneDrive - INACAP\Documents\Universidad\8th Semester"
    r"\Proyecto de Ingeniería en Sistemas Electrónicos"
)
SRC_DIR = ROOT / "GitHub_SCARA_DM-HC" / "software" / "sac_mujoco_v1" / "scara_sac_limites_v65"
OUT_DIR = ROOT / "Auditoria_Informe_Final_DM-HC" / "15_sac_v2_colab" / "scara_sac_v2"

OUT_DIR.mkdir(parents=True, exist_ok=True)
if not (OUT_DIR / "meshes").exists():
    shutil.copytree(SRC_DIR / "meshes", OUT_DIR / "meshes")

# Parse original XML and upgrade to V2 with contacts enabled + primitive collision hulls in group="3"
tree = ET.parse(SRC_DIR / "scara_sac.xml")
root = tree.getroot()
root.set("model", "SCARA_v1_SAC_V2_COLISIONES")

# 1. Enable contacts by removing <flag contact="disable" />
opt = root.find("option")
if opt is not None:
    for fl in list(opt.findall("flag")):
        if fl.get("contact") == "disable":
            opt.remove(fl)

# 2. Standardize visual mesh geoms to group="2", contype="0", conaffinity="0"
for g in root.iter("geom"):
    if g.get("type") == "mesh":
        g.set("group", "2")
        g.set("contype", "0")
        g.set("conaffinity", "0")

worldbody = root.find("worldbody")

# 3. Add primitive collision geoms in group="3" (contype="1" conaffinity="1")
# Floor collision plane
col_suelo = ET.Element("geom", {
    "name": "col_suelo",
    "type": "plane",
    "pos": "0 0 -0.020",
    "size": "1 1 0.01",
    "rgba": "0.3 0.3 0.3 0.35",
    "contype": "1",
    "conaffinity": "1",
    "group": "3",
})
worldbody.insert(1, col_suelo)

# Central pillar cylinder matching real base column AABB (x=-0.052..+0.052, y=0.0492)
col_pilar = ET.Element("geom", {
    "name": "col_pilar",
    "type": "cylinder",
    "pos": "0.000 0.0492 0.245",
    "size": "0.052 0.250",
    "rgba": "0.85 0.15 0.15 0.45",
    "contype": "1",
    "conaffinity": "1",
    "group": "3",
})
worldbody.insert(2, col_pilar)

# Add collision capsules to brazo_2 and muneca
for b in root.iter("body"):
    bname = b.get("name")
    if bname == "brazo_2":
        b.append(ET.Element("geom", {
            "name": "col_brazo_2",
            "type": "capsule",
            "fromto": "-0.025 0 -0.025 -0.175 0 -0.025",
            "size": "0.020",
            "rgba": "0.1 0.5 0.9 0.45",
            "contype": "1",
            "conaffinity": "1",
            "group": "3",
        }))
    elif bname == "muneca":
        b.append(ET.Element("geom", {
            "name": "col_muneca",
            "type": "capsule",
            "fromto": "0 0 -0.010 0 0 -0.140",
            "size": "0.016",
            "rgba": "0.1 0.8 0.3 0.45",
            "contype": "1",
            "conaffinity": "1",
            "group": "3",
        }))

# 4. Exclude adjacent body contacts (brazo_2 <-> muneca) so only pillar/floor collisions trigger
contact_el = ET.SubElement(root, "contact")
ET.SubElement(contact_el, "exclude", {"body1": "brazo_2", "body2": "muneca"})

ET.indent(tree, space="  ")
out_xml = OUT_DIR / "scara_sac_v2.xml"
tree.write(out_xml, encoding="utf-8", xml_declaration=True)
print("XML_V2_WRITTEN:", out_xml)
