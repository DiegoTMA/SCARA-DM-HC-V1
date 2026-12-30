"""Audit adjusted Inventor reports as nested weighing groups, in SI units."""
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "documentacion" / "datos"
RESULTS = ROOT / "resultados"
LB = 0.45359237
INCH = 0.0254
R = np.array([[1.,0.,0.],[0.,0.,-1.],[0.,1.,0.]])
ITEMS = [
    ("A", "pinza_y_soporte", "inventor_pinza_180g_ajustada.json"),
    ("B", "segundo_brazo_sin_pinza", "inventor_codo_508g_ajustado.json"),
    ("C", "primer_brazo_y_planetario_codo", "inventor_brazo_sin_carro_tras_tuerca_polea.json"),
    ("D", "carro_y_planetario_hombro", "inventor_conjunto_Z_2374g_ajustado.json"),
]
MEASURED = [.180, .328, .884, .982]

def shift(mass, center):
    return mass * ((center @ center)*np.eye(3) - np.outer(center,center))

def read_item(filename):
    obj = json.loads((OUT/filename).read_text(encoding="utf-8-sig"))
    if "masa_CAD_kg" in obj:
        mass = obj["masa_CAD_kg"]
        center = np.array(obj["COG_mm_marco_informe"])/1000
        tensor = np.array(obj["tensor_COG_kg_mm2"])*1e-6
        global_reported = np.array(obj["tensor_global_kg_mm2"])*1e-6
    else:
        mass = obj.get("masa_reportada_lbmass",obj.get("masa_lbmass"))*LB
        center = np.array(obj["COG_in_marco_ocurrencia"])*INCH
        tensor = np.array(obj["tensor_COG_lbmass_in2"])*LB*INCH**2
        global_reported = np.array(obj["tensor_global_lbmass_in2"])*LB*INCH**2
    origin_tensor = tensor+shift(mass,center)
    # Rebuild origin tensor from rounded mass and COM for internal consistency.
    return mass,center,tensor,origin_tensor,global_reported

previous = None
groups = []
cumulative = []
for idx,(label,name,filename) in enumerate(ITEMS):
    mass,center,tensor,origin,global_reported = read_item(filename)
    if previous is None:
        group_mass,group_center,group_inertia = mass,center,tensor
    else:
        p_mass,p_center,p_origin = previous
        group_mass = mass-p_mass
        if group_mass <= 0:
            raise ValueError("Nested masses must increase")
        group_center = (mass*center-p_mass*p_center)/group_mass
        group_inertia = origin-p_origin-shift(group_mass,group_center)
    eigen = np.linalg.eigvalsh(group_inertia)
    triangles = eigen[0]+eigen[1]-eigen[2]
    if eigen.min() <= 0 or triangles < -1e-10:
        raise ValueError(f"Unphysical group inertia: {name}, eigen={eigen}")
    measured = MEASURED[idx]
    estimated = group_inertia*(measured/group_mass)
    groups.append({
        "group":name,
        "cad_difference_mass_kg":group_mass,
        "measured_or_derived_mass_kg":measured,
        "estimated_com_cad_m":group_center.tolist(),
        "estimated_com_world_m_at_cad_pose":(R@group_center).tolist(),
        "estimated_inertia_COG_cad_kg_m2":estimated.tolist(),
        "estimated_inertia_COG_world_kg_m2":(R@estimated@R.T).tolist(),
        "principal_inertias_kg_m2":np.linalg.eigvalsh(estimated).tolist(),
        "cad_tensor_positive_definite":True,
        "cad_triangle_margin_kg_m2":float(triangles),
    })
    cumulative.append({
        "label":label,
        "file":filename,
        "reported_mass_converted_kg":mass,
        "com_cad_m":center.tolist(),
        "COG_inertia_cad_kg_m2":tensor.tolist(),
        "global_inertia_report_rounding_difference_max_kg_m2":float(np.abs(origin-global_reported).max()),
    })
    previous = mass,center,origin

total = sum(g["measured_or_derived_mass_kg"] for g in groups)
assert abs(total-2.374)<1e-12
recomposed_com = sum(g["measured_or_derived_mass_kg"]*np.array(g["estimated_com_cad_m"]) for g in groups)/total
recomposed_tensor = sum(np.array(g["estimated_inertia_COG_cad_kg_m2"])+shift(g["measured_or_derived_mass_kg"],np.array(g["estimated_com_cad_m"])-recomposed_com) for g in groups)
result = {
    "status":"audited_estimates_for_weighing_groups_not_yet_MJCF",
    "sources":cumulative,
    "method":"Subtract nested first moments and origin inertias, then move each difference to its own COM. Use CAD masses for geometric separation; scale each group tensor uniformly to its measured/derived mass.",
    "assumptions":["All reports use the same CAD pose and common assembly coordinate frame, supported by preserved Copy placement; native file transforms not independently inspected.",
                   "Printed parts and mixed wheels/fasteners use documented equivalent materials.",
                   "Masses for A, B, C, D are nested physical weighings; individual groups B-A, C-B, D-C are derived.",
                   "Negative integral convention matches the inertia tensor.",
                   "Rotor dynamics, friction, transmission efficiency, backlash and true internal component distribution are not identified."],
    "groups":groups,
    "recomposed_mass_kg":total,
    "recomposed_estimated_com_cad_m":recomposed_com.tolist(),
    "recomposed_estimated_inertia_COG_cad_kg_m2":recomposed_tensor.tolist(),
    "checks":{"positive_definite_each_group":True,"triangle_inequalities_each_group":True,"total_mass_matches_2374g":True},
    "remaining_before_MJCF":["Map each part to the correct rigid body, especially stationary wrist servo/support versus rotating gripper, planetary fixed housings versus outputs.",
                             "Transform each group inertia and COM from the common CAD frame to the intended local MJCF frame at a verified pose.",
                             "Validate in MuJoCo and document that these are fitted estimates rather than experimentally identified inertias."],
}
RESULTS.mkdir(parents=True, exist_ok=True)
(RESULTS/"propiedades_grupos_v1_estimadas_SI.json").write_text(json.dumps(result,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
for g in groups:
    print(g["group"],"mass_kg=",g["measured_or_derived_mass_kg"],"COM_CAD_mm=",np.round(np.array(g["estimated_com_cad_m"])*1000,3).tolist())
print("PASS: positive inertia tensors, triangle inequalities and total 2.374 kg")
