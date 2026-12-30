"""
Fase A - Calculo 01: SCARA DM-HC V1 Completo (Cinematica D-H PRRR, Jacobiano, Masas Reales y MuJoCo).
"""
import json
import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = pathlib.Path(__file__).resolve().parent
DATA_DIR = HERE / "data"
BASE = HERE.parent
OUT = HERE
OUT.mkdir(parents=True, exist_ok=True)

L1 = 0.180        # m (hombro -> codo)
L2_ARM = 0.180    # m (codo -> muneca)
OFFSET = 0.015    # m (offset pinza)
L2_EFF = L2_ARM + OFFSET  # 0.195 m efectivo en firmware
Z_MIN, Z_MAX = 0.0, 0.177 # m carrera fisica

def fk_v1(th1, th2, dz, th4=0.0):
    x = L1 * np.cos(th1) + L2_EFF * np.cos(th1 + th2)
    y = L1 * np.sin(th1) + L2_EFF * np.sin(th1 + th2)
    z = dz
    phi = th1 + th2 + th4
    return np.array([x, y, z, phi], dtype=float)

def ik_v1(x, y, z, phi=0.0, elbow_up=True):
    r2 = x**2 + y**2
    r = np.sqrt(r2)
    if r > (L1 + L2_EFF) + 1e-9 or r < abs(L1 - L2_EFF) - 1e-9:
        raise ValueError("Fuera de alcance V1")
    D = np.clip((r2 - L1**2 - L2_EFF**2) / (2.0 * L1 * L2_EFF), -1.0, 1.0)
    s2 = np.sqrt(1.0 - D**2)
    th2 = np.arctan2(s2 if elbow_up else -s2, D)
    th1 = np.arctan2(y, x) - np.arctan2(L2_EFF * np.sin(th2), L1 + L2_EFF * np.cos(th2))
    dz = z
    th4 = phi - (th1 + th2)
    e_fisico_deg = 180.0 - np.degrees(th2)
    return th1, th2, dz, th4, e_fisico_deg

def jacobian_v1(th1, th2):
    s1, c1 = np.sin(th1), np.cos(th1)
    s12, c12 = np.sin(th1 + th2), np.cos(th1 + th2)
    return np.array([
        [-L1 * s1 - L2_EFF * s12, -L2_EFF * s12, 0.0, 0.0],
        [ L1 * c1 + L2_EFF * c12,  L2_EFF * c12, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [1.0, 1.0, 0.0, 1.0],
    ], dtype=float)

rng = np.random.default_rng(42)
max_fk_ik_err = 0.0
for _ in range(1000):
    th1 = rng.uniform(-np.pi/2, np.pi/2)
    th2 = rng.uniform(-np.radians(170), np.radians(170))
    dz = rng.uniform(Z_MIN, Z_MAX)
    th4 = rng.uniform(-np.pi/2, np.pi/2)
    pose = fk_v1(th1, th2, dz, th4)
    # elegir rama segun signo de th2
    r_th1, r_th2, r_dz, r_th4, _ = ik_v1(pose[0], pose[1], pose[2], pose[3], elbow_up=(th2 >= 0))
    pose_back = fk_v1(r_th1, r_th2, r_dz, r_th4)
    err = float(np.linalg.norm(pose[:3] - pose_back[:3]))
    max_fk_ik_err = max(max_fk_ik_err, err)

# Leer datos reales de V1
masas = json.loads((DATA_DIR / "V1_mediciones_masas.json").read_text(encoding="utf-8"))
comp = json.loads((DATA_DIR / "comparacion.json").read_text(encoding="utf-8"))

# Grafica 1: Workspace y manipulabilidad V1
fig, ax = plt.subplots(figsize=(6.4, 5.6), dpi=300)
th1_g = np.linspace(-np.pi/2, np.pi/2, 180)
th2_g = np.linspace(-np.pi*0.95, np.pi*0.95, 180)
T1, T2 = np.meshgrid(th1_g, th2_g)
X = (L1 * np.cos(T1) + L2_EFF * np.cos(T1 + T2)) * 1000.0
Y = (L1 * np.sin(T1) + L2_EFF * np.sin(T1 + T2)) * 1000.0
MANIP = L1 * L2_EFF * np.abs(np.sin(T2)) * 1e4  # cm^2
sc = ax.contourf(X, Y, MANIP, levels=24, cmap="RdYlBu_r")
cb = plt.colorbar(sc, ax=ax)
cb.set_label("Índice manipulabilidad $|\\det(J_{xy})|$ [$\\mathrm{cm}^2$]", fontsize=9)
ax.set_aspect("equal")
ax.set_xlabel("X [mm]", fontsize=10)
ax.set_ylabel("Y [mm]", fontsize=10)
ax.set_title("SCARA DM-HC V1: Espacio de Trabajo y Manipulabilidad\n(L1=180 mm, L2_ef=195 mm, S∈[−90°,90°], E∈[−171°,171°])", fontsize=10.5, fontweight="bold")
ax.grid(True, linestyle="--", alpha=0.35)
fig.tight_layout()
fig.savefig(OUT / "fig_v1_workspace_manipulabilidad.png", dpi=300)
plt.close(fig)

# Grafica 2: Resumen validacion MuJoCo y masas reales V1
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.2, 4.3), dpi=300)
labels = ["Error TCP Máximo", "Error TCP RMS"]
base_vals = [comp["results"]["base"]["TCP_tracking_max_mm"], comp["results"]["base"]["TCP_tracking_rms_mm"]]
ff_vals = [comp["results"]["velocidad"]["TCP_tracking_max_mm"], comp["results"]["velocidad"]["TCP_tracking_rms_mm"]]
x_pos = np.arange(len(labels))
w = 0.34
b1 = ax1.bar(x_pos - w/2, base_vals, w, label="Control Base (PD)", color="#4B5563")
b2 = ax1.bar(x_pos + w/2, ff_vals, w, label="Con Feedforward Velocidad", color="#B71C1C")
for bar in b1 + b2:
    h = bar.get_height()
    ax1.text(bar.get_x() + bar.get_width()/2, h + 1.2, f"{h:.2f}", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
ax1.set_xticks(x_pos)
ax1.set_xticklabels(labels, fontsize=9)
ax1.set_ylabel("Error TCP [mm]", fontsize=9.5)
ax1.set_ylim(0, max(base_vals) * 1.18)
ax1.set_title("Simulación MuJoCo 3.16.0 V1 (20 s)\nReducción −85,7 % máx. / −86,1 % RMS [SIMULADO]", fontsize=9.8, fontweight="bold")
ax1.legend(fontsize=8)
ax1.grid(axis="y", linestyle="--", alpha=0.35)

grp = masas["derived_disjoint_mass_groups_g"]
g_labels = ["Pinza + Soporte\n(Grupo A)", "2.° Brazo\n(B − A)", "1.er Brazo + Codo\n(C − B)", "Carro Z + Hombro\n(D − C)"]
g_vals = [grp["gripper_and_support_A"], grp["second_arm_B_minus_A"], grp["first_arm_and_elbow_planetary_C_minus_B"], grp["moving_carriage_and_shoulder_planetary_D_minus_C"]]
colors = ["#9CA3AF", "#4B5563", "#1E40AF", "#B71C1C"]
bars = ax2.barh(g_labels, g_vals, color=colors)
for bar in bars:
    val = bar.get_width()
    ax2.text(val + 18, bar.get_y() + bar.get_height()/2, f"{val} g ({val/2374*100:.1f}%)", va="center", fontsize=8.5)
ax2.set_xlim(0, 1280)
ax2.set_xlabel("Masa medida [g]", fontsize=9.5)
ax2.set_title("Pesaje Físico V1 por Subconjuntos\nMasa móvil total: 2.374 g [VALIDADO FÍSICAMENTE]", fontsize=9.8, fontweight="bold")
ax2.grid(axis="x", linestyle="--", alpha=0.35)
fig.tight_layout()
fig.savefig(OUT / "fig_v1_validacion_mujoco_resumen.png", dpi=300)
plt.close(fig)

res = {
    "version": "V1",
    "L1_m": L1,
    "L2_arm_m": L2_ARM,
    "offset_m": OFFSET,
    "L2_eff_m": L2_EFF,
    "R_min_m": abs(L1 - L2_EFF),
    "R_max_m": L1 + L2_EFF,
    "Z_fisico_m": Z_MAX,
    "poses_verificadas_fk_ik": 1000,
    "error_max_fk_ik_m": max_fk_ik_err,
    "masa_movil_total_kg": 2.374,
    "fuerza_gravedad_Z_N": round(2.374 * 9.81, 3),
    "mujoco_base_max_mm": round(base_vals[0], 3),
    "mujoco_base_rms_mm": round(base_vals[1], 3),
    "mujoco_ff_max_mm": round(ff_vals[0], 3),
    "mujoco_ff_rms_mm": round(ff_vals[1], 3),
    "reduccion_rms_pct": round(comp["rms_error_reduction_percent"], 2),
}
(OUT / "res_01_v1_completo.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
print("CALC01 OK | FK-IK err:", f"{max_fk_ik_err:.2e} m")
