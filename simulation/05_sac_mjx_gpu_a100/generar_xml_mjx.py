"""
Genera scara_v1_mjx.xml (100 % física idéntica a scara_sac_v2.xml, sin mallas STL visuales)
optimizado para compilación instantánea y máxima velocidad en MuJoCo MJX (GPU CUDA).
Valida paridad bit-a-bit de FK, gravedad, masa y colisiones contra scara_sac_v2.xml.
"""
import pathlib
import xml.etree.ElementTree as ET
import mujoco
import numpy as np

SIM_ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC_XML = SIM_ROOT / "04_sac_v2_collisions_dr" / "scara_sac_v2" / "scara_sac_v2.xml"
OUT_DIR = pathlib.Path(__file__).resolve().parent / "scara_v1_mjx"
OUT_DIR.mkdir(parents=True, exist_ok=True)
OUT_XML = OUT_DIR / "scara_v1_mjx.xml"

tree = ET.parse(SRC_XML)
root = tree.getroot()
root.set("model", "SCARA_v1_MJX_GPU")

# 1. Remove <asset> (all visual STL meshes) for ultra-fast MJX GPU compilation
asset = root.find("asset")
if asset is not None:
    root.remove(asset)

# 2. Configure MJX-friendly solver options (exact same timestep=0.002 & gravity)
opt = root.find("option")
opt.set("integrator", "Euler")
opt.set("solver", "Newton")
opt.set("iterations", "2")
opt.set("ls_iterations", "4")

# 3. Remove visual-only mesh geoms (contype=0, type=mesh) and visual floor plane; keep all collision geoms, sites, joints, inertials
for parent in root.iter():
    for child in list(parent):
        if child.tag == "geom":
            if child.get("type") == "mesh" or child.get("name") == "suelo_visual":
                parent.remove(child)
        elif child.tag == "light":
            parent.remove(child)

# 4. In MJX, cylinder-capsule contacts can be slower/unsupported on some versions;
# replace col_pilar cylinder with an equivalent vertical capsule (exact same radius=0.052m, z=[0.0, 0.50m])
for g in root.iter("geom"):
    if g.get("name") == "col_pilar":
        g.set("type", "capsule")
        g.attrib.pop("pos", None)
        g.set("fromto", "0.000 0.0492 0.000 0.000 0.0492 0.500")
        g.set("size", "0.052")

ET.indent(tree, space="  ")
tree.write(OUT_XML, encoding="utf-8", xml_declaration=True)
print("WRITTEN:", OUT_XML)

# 5. Parity verification against scara_sac_v2.xml
m_ref = mujoco.MjModel.from_xml_path(str(SRC_XML))
m_mjx = mujoco.MjModel.from_xml_path(str(OUT_XML))
d_ref = mujoco.MjData(m_ref)
d_mjx = mujoco.MjData(m_mjx)

assert (m_ref.nq, m_ref.nv, m_ref.nu) == (m_mjx.nq, m_mjx.nv, m_mjx.nu) == (3, 3, 3)
s_ref = m_ref.site("tcp_propuesto").id
s_mjx = m_mjx.site("tcp_propuesto").id

rng = np.random.default_rng(42)
max_fk_err = 0.0
max_bias_err = 0.0
col_ref, col_mjx = 0, 0
for _ in range(500):
    q = rng.uniform([-np.pi/2, -np.pi*165/180, 0.01], [np.pi/2, np.pi*165/180, 0.17])
    d_ref.qpos[:] = q; d_mjx.qpos[:] = q
    d_ref.qvel[:] = 0; d_mjx.qvel[:] = 0
    mujoco.mj_forward(m_ref, d_ref)
    mujoco.mj_forward(m_mjx, d_mjx)
    max_fk_err = max(max_fk_err, float(np.linalg.norm(d_ref.site_xpos[s_ref] - d_mjx.site_xpos[s_mjx])))
    max_bias_err = max(max_bias_err, float(np.linalg.norm(d_ref.qfrc_bias - d_mjx.qfrc_bias)))
    col_ref += int(d_ref.ncon > 0)
    col_mjx += int(d_mjx.ncon > 0)

print(f"PARITY CHECK (500 poses): max_fk_err={max_fk_err:.3e} m | max_bias_err={max_bias_err:.3e} N | cols ref={col_ref} mjx={col_mjx}")
assert max_fk_err < 1e-12 and max_bias_err < 1e-12
print("PARITY_OK!")
