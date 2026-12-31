"""
Calculo 02 — Auditoria Mecanica Completa SCARA DM-HC V1 desde CAD 3D (Scara_DM-HC_V1.step):
  1. Geometria exacta de poleas GT2 (16T -> 112T, 7:1), distancia entre centros (C_S, C_E),
     longitud de correas (400 mm hombro / 340 mm codo), angulo de abrazo y dientes en engrane.
  2. Geometria y eficiencia de etapa planetaria 3D (Ring 45T, 4x Planet 17T, Sun 11T, m=1.5 mm,
     i_plan = 56/11 = 5.0909:1; total i = 35.6364:1 ~= 35.637:1 en firmware).
  3. Curva torque-velocidad del NEMA 17 (17HS15-1504S-X1 bajo 12 V / A4988), torque de salida
     efectivo con perdidas reales (seco vs lubricado) vs demanda dinamica Euler-Lagrange (0..0.8 kg).
  4. Eje Z: husillo T8 (avance 1 mm/rev vs 2 mm/rev), eficiencia, autobloqueo y margen de elevacion.
  5. Estabilidad estatica / momento de vuelco de la base sin anclar (explicacion del limite ~500 g).

Etiqueta epistemica: [SOLO CAD / CALCULADO] apoyado en masas reales [VALIDADO FISICAMENTE] (2.374 kg).
"""
import json
import math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
OUT_IMG_DIR = REPO / "media" / "diagramas"
OUT_IMG_DIR.mkdir(parents=True, exist_ok=True)

# ---------------------------------------------------------------------------
# 1. PARAMETROS EXACTOS EXTRAIDOS DE Scara_DM-HC_V1.step (OpenCASCADE mm)
# ---------------------------------------------------------------------------
# Correa GT2 (paso p = 2.0 mm, ancho 6 mm)
GT2_PITCH = 2.0
Z_PINION = 16
Z_DRIVEN = 112  # Part16 OD_groove = 70.794 mm -> Dp = 70.794 + 0.508 = 71.302 mm -> 112.00T
DP_PINION = Z_PINION * GT2_PITCH / math.pi      # 10.1859 mm
DP_DRIVEN = Z_DRIVEN * GT2_PITCH / math.pi      # 71.3014 mm
OD_PINION_FLANGE = 13.8
H_PINION = 15.0
OD_DRIVEN_FLANGE = 74.334
OD_DRIVEN_GROOVE = 70.794
H_PART16 = 39.0
I_BELT = Z_DRIVEN / Z_PINION                    # 7.0000

# Distancias entre centros medidas en Scara_DM-HC_V1.step:
# Hombro: GT2 16T [198] (31.4, -49.1) <-> Part16 [230] (-88.2, -49.1)
C_SHOULDER = math.hypot(31.4 - (-88.2), -49.1 - (-49.1))   # 119.60 mm
# Codo: GT2 16T [197] (-172.6, -44.3) <-> Part16_CPY [215] (-267.9, -38.7)
C_ELBOW = math.hypot(-172.6 - (-267.9), -44.3 - (-38.7))   # 95.46 mm

def belt_metrics(C_mm: float, L_commercial_mm: float):
    L_open = 2.0 * C_mm + 0.5 * math.pi * (DP_DRIVEN + DP_PINION) + ((DP_DRIVEN - DP_PINION) ** 2) / (4.0 * C_mm)
    sin_half = (DP_DRIVEN - DP_PINION) / (2.0 * C_mm)
    beta_rad = math.asin(min(1.0, max(-1.0, sin_half)))
    wrap_small_deg = 180.0 - 2.0 * math.degrees(beta_rad)
    wrap_large_deg = 180.0 + 2.0 * math.degrees(beta_rad)
    teeth_engaged = Z_PINION * (wrap_small_deg / 360.0)
    idler_slack_mm = L_commercial_mm - L_open
    return {
        "center_distance_mm": round(C_mm, 2),
        "theoretical_open_belt_mm": round(L_open, 2),
        "commercial_belt_mm": L_commercial_mm,
        "commercial_belt_teeth": int(L_commercial_mm / GT2_PITCH),
        "idler_tensioner_extra_path_mm": round(idler_slack_mm, 2),
        "wrap_angle_16T_deg": round(wrap_small_deg, 1),
        "wrap_angle_112T_deg": round(wrap_large_deg, 1),
        "teeth_in_mesh_16T": round(teeth_engaged, 2),
    }

belt_shoulder = belt_metrics(C_SHOULDER, 400.0)
belt_elbow = belt_metrics(C_ELBOW, 340.0)

# ---------------------------------------------------------------------------
# 2. GEOMETRIA Y EFICIENCIA DEL PLANETARIO 3D (Ring 45T / 4x Planet 17T / Sun 11T)
# ---------------------------------------------------------------------------
Z_RING = 45
Z_PLANET = 17
Z_SUN = Z_RING - 2 * Z_PLANET  # 11
MOD_M = 1.5                    # mm (Planet Da = 28.61 mm ~= 19*1.5 = 28.5 mm; orb = 21.0 mm)
I_PLAN = 1.0 + Z_RING / Z_SUN  # 56/11 = 5.090909...
I_TOTAL = I_BELT * I_PLAN      # 35.636363... (~35.637 in RobotConfig.h)

# Eficiencia analitica de engranaje recto (Merritt / Dudley):
# Perdida en engrane externo (Sun-Planet): delta_ext = pi * mu * (1/Z_S + 1/Z_P)
# Perdida en engrane interno (Planet-Ring): delta_int = pi * mu * (1/Z_P - 1/Z_R)
# En tren epicicloidal con corona fija (entrada solar, salida carrier):
# Potencia relativa de engrane = (Z_R / (Z_R + Z_S)) = 45/56 = 80.36% de la potencia transmitida
# eta_plan = 1 - (Z_R / (Z_R + Z_S)) * (delta_ext + delta_int)   (aprox. primer orden)
# Forma exacta de equilibrio de pares con perdida en cada malla:
# eta_sun_planet = 1 - pi * mu * (1/Z_S + 1/Z_P) * eps_factor (eps_factor ~ 0.65 para factor de carga medio)
# eta_planet_ring = 1 - pi * mu * (1/Z_P - 1/Z_R) * eps_factor
def planetary_efficiency(mu: float) -> float:
    """
    Eficiencia analitica de etapa planetaria 3D impresa (corona fija 45T, 4 satelites 17T sobre pines lisos, solar 11T):
      - Perdida de engrane externo Solar-Satelite (Merritt/Dudley): delta_sp = pi * mu * (1/Z_S + 1/Z_P)
      - Perdida de engrane interno Satelite-Corona:                 delta_pr = pi * mu * (1/Z_P - 1/Z_R)
      - Friccion en pasadores lisos de satelites (sin rodamientos internos en el STEP, r_pin/r_p ~= 0.157):
        delta_pin = 2 * mu * (r_pin / r_p) ~= 0.314 * mu
      - Perdida adicional de rodamiento 6817 impreso en PLA y rozamiento axial de carrier: (0.03 + 0.10 * mu)
    """
    loss_sp = math.pi * mu * (1.0 / Z_SUN + 1.0 / Z_PLANET)
    loss_pr = math.pi * mu * (1.0 / Z_PLANET - 1.0 / Z_RING)
    loss_pin = 0.314 * mu
    eta_mesh = (1.0 - loss_sp) * (1.0 - loss_pr) * (1.0 - loss_pin)
    # En tren epicicloidal con corona fija (entrada solar, salida carrier):
    # potencia relativa de engrane = Z_R / (Z_R + Z_S) = 45/56 = 80.36%
    eta_epi = (1.0 + (Z_RING / Z_SUN) * eta_mesh) / (1.0 + Z_RING / Z_SUN)
    eta_6817_axial = 1.0 - (0.03 + 0.10 * mu)
    return max(0.30, eta_epi * eta_6817_axial)

def planetary_steel_ref_efficiency(mu: float = 0.06) -> float:
    """Referencia teorica de planetario equivalente en acero mecanizado con rodamientos de agujas."""
    loss_sp = math.pi * mu * (1.0 / Z_SUN + 1.0 / Z_PLANET)
    loss_pr = math.pi * mu * (1.0 / Z_PLANET - 1.0 / Z_RING)
    eta_mesh = (1.0 - loss_sp) * (1.0 - loss_pr)
    eta_epi = (1.0 + (Z_RING / Z_SUN) * eta_mesh) / (1.0 + Z_RING / Z_SUN)
    return eta_epi * 0.99

ETA_GT2_NOM = 0.90     # Correa GT2 6 mm con polea 3D 112T + poleas tensoras (rango 0.88 - 0.94)
ETA_GT2_LOW = 0.88
ETA_GT2_HIGH = 0.94

eta_plan_greased = planetary_efficiency(mu=0.14)    # PLA/PLA-CF lubricado (grasa silicona/PTFE)
eta_plan_dry = planetary_efficiency(mu=0.26)        # PLA/PLA-CF seco (desgaste/rugosidad FDM)
eta_plan_steel_ref = planetary_steel_ref_efficiency(mu=0.06)  # Referencia acero mecanizado

eta_tot_greased = ETA_GT2_NOM * eta_plan_greased
eta_tot_dry = ETA_GT2_NOM * eta_plan_dry            # Misma eta_GT2 nominal para coherencia exacta con curva
eta_tot_dry_worst = ETA_GT2_LOW * eta_plan_dry      # Peor caso absoluto (correa sobre-tensada 88% + PLA seco)
eta_tot_optimistic = ETA_GT2_HIGH * planetary_efficiency(mu=0.10)

# ---------------------------------------------------------------------------
# 3. CURVA TORQUE-VELOCIDAD NEMA 17 (17HS15-1504S-X1 bajo 12 V / A4988)
# ---------------------------------------------------------------------------
# Ficha 17HS15-1504S-X1: T_hold = 0.45 N.m, I_rated = 1.5 A/fase, R = 2.3 Ohm, L = 4.4 mH, 200 pasos/rev
T_HOLD = 0.45          # N.m (a 1.5 A/fase)
I_RATED = 1.5          # A
R_PHASE = 2.3          # Ohm
L_PHASE = 4.4e-3       # H
V_BUS = 12.0           # V (fuente V1 reportada 12 V 300 W)
# En A4988 con disipador pasivo es comun operar a ~1.0-1.2 A (70-80% de 1.5 A) para no entrar en corte termico.
# Modelamos dos curvas: (a) Corriente nominal 1.5 A (techo de ficha), (b) Corriente tipica A4988 1.1 A.
def stepper_pullout_torque_nm(rpm: np.ndarray, i_set: float = 1.5, v_bus: float = 12.0) -> np.ndarray:
    """Modelo electromecanico de primer orden de torque dinamico pull-out de stepper bipolar con chopper."""
    # Frecuencia electrica de fase: f_e = (rpm / 60) * (200 / 4) = rpm * 50 / 60 Hz
    f_e = rpm * (200.0 / 4.0) / 60.0
    omega_e = 2.0 * np.pi * f_e
    # Tension efectiva disponible tras caida en MOSFETs A4988 (~1.2 V) y FEM contraelectromotriz estimada
    v_eff = max(1.0, v_bus - 1.2)
    # Corriente pico limitada por impedancia inductiva: I_avail = min(i_set, v_eff / sqrt(R^2 + (w_e*L)^2))
    z_phase = np.sqrt(R_PHASE ** 2 + (omega_e * L_PHASE) ** 2)
    # Factor de forma chopper/back-EMF (caida adicional a altas RPM en 12 V)
    k_bemf = 1.0 / (1.0 + (rpm / 520.0) ** 1.6)
    i_eff = np.minimum(i_set, v_eff / z_phase) * k_bemf
    # Torque pull-out tipico a baja velocidad ~ 0.72 * T_hold * (I / I_rated) (margen dinamico 2 fases / microstep 1/2)
    t_low_speed_factor = 0.72
    return T_HOLD * (i_eff / I_RATED) * t_low_speed_factor

# Velocidades operativas SR-Code-V6.5:
# Default max = 4000 pasos/s, MICROSTEP = 2 -> 400 microsteps/rev -> 10 rev/s = 600 RPM motor -> 101.02 deg/s eje
# F0.25 -> 150 RPM (25.25 deg/s), F0.50 -> 300 RPM (50.51 deg/s), F1.00 -> 600 RPM (101.02 deg/s)
rpm_grid = np.linspace(0.0, 750.0, 300)
deg_s_grid = (rpm_grid / 60.0) * 360.0 / I_TOTAL

t_mot_15A = stepper_pullout_torque_nm(rpm_grid, i_set=1.5, v_bus=V_BUS)
t_mot_11A = stepper_pullout_torque_nm(rpm_grid, i_set=1.1, v_bus=V_BUS)

t_out_ideal_15A = t_mot_15A * I_TOTAL
t_out_greased_15A = t_mot_15A * I_TOTAL * eta_tot_greased
t_out_dry_15A = t_mot_15A * I_TOTAL * eta_tot_dry
t_out_greased_11A = t_mot_11A * I_TOTAL * eta_tot_greased

# Torque estatico de mantenimiento (holding) en el eje de salida:
T_HOLD_IDEAL_OUT = T_HOLD * I_TOTAL                       # 16.036 N.m
T_HOLD_GREASED_OUT = T_HOLD * I_TOTAL * eta_tot_greased   # ~12.2 N.m
T_HOLD_DRY_OUT = T_HOLD * I_TOTAL * eta_tot_dry           # ~10.2 N.m

# ---------------------------------------------------------------------------
# 4. DEMANDA DINAMICA EULER-LAGRANGE (MASAS REALES 2.374 kg, L1=0.18, L2=0.18+0.015)
# ---------------------------------------------------------------------------
L1 = 0.180
L2_EFF = 0.195
m1 = 0.884   # Primer brazo + planetario codo (C - B)
m2 = 0.328   # Segundo brazo (B - A)
m_g = 0.180  # Pinza + soporte + 2 servos (A)
# Inercias respecto a eje vertical (eje Z mundo) desde propiedades_grupos_v1_estimadas_SI.json:
Izz_1 = 0.004509  # primer brazo + codo alrededor de su COM
Izz_2 = 0.002063  # segundo brazo alrededor de su COM
Izz_g = 0.000123  # pinza alrededor de su COM
# Radios a COM respecto a hombro (en postura extendida, desde propiedades_grupos_v1_estimadas_SI.json):
# Hombro CAD X = -88.2 mm; COM1 X = -199.3 mm -> r1 = 0.1111 m
# Codo CAD X = -267.9 mm; COM2 X = -316.7 mm -> r2_from_elbow = 0.0488 m; COM_g X = -452.2 mm -> r_g_from_elbow = 0.1843 m
r1 = 0.1111
r2_e = 0.0488
rg_e = 0.1843

# Inercia maxima (brazo totalmente extendido, q2 = 0):
def calc_demands(payload_kg: float, acc_deg_s2: float = 101.02, vel_deg_s: float = 101.02):
    alpha = math.radians(acc_deg_s2)
    omega = math.radians(vel_deg_s)
    # Eje Codo (J2):
    J2_tot = (Izz_2 + m2 * r2_e**2) + (Izz_g + m_g * rg_e**2) + payload_kg * (L2_EFF**2)
    # Eje Hombro (J1, brazo extendido):
    J1_tot = (Izz_1 + m1 * r1**2) + (Izz_2 + m2 * (L1 + r2_e)**2) + (Izz_g + m_g * (L1 + rg_e)**2) + payload_kg * ((L1 + L2_EFF)**2)
    # Torque inercial + friccion estimada en articulacion (rodamiento 6817 impreso + 6809 + friccion interna)
    tau_fric_J1 = 0.25  # N.m conservador
    tau_fric_J2 = 0.18  # N.m conservador
    # Acoplamiento Coriolis/centrifugo maximo aproximado en codo cuando q2 = 90 deg:
    tau_coriolis_max = (m2 * L1 * r2_e + (m_g + payload_kg) * L1 * L2_EFF) * (omega**2)
    tau_J1_req = J1_tot * alpha + 0.5 * tau_coriolis_max + tau_fric_J1
    tau_J2_req = J2_tot * alpha + 0.5 * tau_coriolis_max + tau_fric_J2
    return {
        "payload_kg": payload_kg,
        "J1_max_kg_m2": round(J1_tot, 5),
        "J2_max_kg_m2": round(J2_tot, 5),
        "tau_J1_inertial_Nm": round(J1_tot * alpha, 4),
        "tau_J2_inertial_Nm": round(J2_tot * alpha, 4),
        "tau_J1_total_est_Nm": round(tau_J1_req, 3),
        "tau_J2_total_est_Nm": round(tau_J2_req, 3),
    }

demands = [calc_demands(p) for p in (0.0, 0.5, 0.8)]

# ---------------------------------------------------------------------------
# 5. EJE Z — HUSILLO T8 + TUERCA BRONCE (ACOPLE DIRECTO 1:1)
# ---------------------------------------------------------------------------
M_Z_MOVING = 2.374  # kg [VALIDADO FISICAMENTE]
G = 9.81
D_MEAN_T8 = 0.007   # m (diametro medio aproximado husillo T8)
MU_BRONZE_STEEL = 0.15  # Acero-bronce lubricado (rango 0.12 - 0.20)

def z_leadscrew_analysis(lead_mm: float, payload_kg: float = 0.8):
    lead_m = lead_mm / 1000.0
    lam = math.atan(lead_m / (math.pi * D_MEAN_T8))
    rho_fric = math.atan(MU_BRONZE_STEEL / math.cos(math.radians(15.0)))  # rosca trapezoidal 30 deg -> alpha/2 = 15 deg
    eta_z = math.tan(lam) / math.tan(lam + rho_fric)
    self_locking = lam < rho_fric
    f_load = (M_Z_MOVING + payload_kg) * (G + 0.015)  # + aceleracion 15 mm/s^2 + friccion ruedas (~4 N)
    f_total = f_load + 4.0
    t_raise = (f_total * lead_m) / (2.0 * math.pi * eta_z)
    # Velocidad motor Z a 20 mm/s:
    rpm_z = (20.0 / lead_mm) * 60.0
    t_avail_15A = float(stepper_pullout_torque_nm(np.array([rpm_z]), i_set=1.5)[0])
    t_avail_11A = float(stepper_pullout_torque_nm(np.array([rpm_z]), i_set=1.1)[0])
    return {
        "lead_mm_per_rev": lead_mm,
        "helix_angle_deg": round(math.degrees(lam), 2),
        "efficiency_pct": round(eta_z * 100.0, 1),
        "self_locking": self_locking,
        "load_force_N_at_0p8kg": round(f_total, 2),
        "required_motor_torque_Nm": round(t_raise, 4),
        "motor_rpm_at_20mm_s": round(rpm_z, 1),
        "avail_torque_1p5A_Nm": round(t_avail_15A, 3),
        "avail_torque_1p1A_Nm": round(t_avail_11A, 3),
        "safety_factor_1p1A": round(t_avail_11A / t_raise, 2),
    }

z_1mm = z_leadscrew_analysis(1.0)
z_2mm = z_leadscrew_analysis(2.0)

# ---------------------------------------------------------------------------
# 6. ESTABILIDAD DE VUELCO (BASE SIN ANCLAR — EXPLICACION DEL LIMITE ~500 g)
# ---------------------------------------------------------------------------
# En STEP (eje X apunta hacia atras/base positiva, brazo se extiende hacia X negativo):
# Bottom Lid [206]: X en [-57.95, +269.15] mm -> borde frontal de vuelco en X_tip = -58.0 mm (resp. eje Z en X=-1.9 mm -> 56 mm delante de Z!)
# COM del conjunto movil D (2.374 kg) en postura extendida CAD: X_D = -160.5 mm (102.5 mm DELANTE del borde frontal X_tip = -58.0 mm!)
# Brazo de palanca del peso movil respecto al borde de vuelco = 102.5 mm -> Momento volcador del propio brazo = 2.374 * 9.81 * 0.1025 = 2.39 N.m!
# Carga util en TCP (X_tcp ~ -458 mm -> 400 mm delante del borde de vuelco): cada 0.50 kg agrega 0.50 * 9.81 * 0.400 = 1.96 N.m!
# Base fija (Base-new + 2x perfiles 2040 + PSU 12V 300W en X=+148.6 mm + motor Z + RAMPS): COM aprox en X_base = +105 mm (163 mm DETRAS del borde X_tip = -58 mm).
# Para que la base empiece a volcar con ~500 g en extension: M_estabilizador ~= 2.39 + 1.96 = 4.35 N.m -> M_base_fija ~= 4.35 / (9.81 * 0.163) ~= 2.72 kg!
X_TIP = -0.058       # m (borde frontal de Bottom Lid en CAD)
ARM_D_LEVER = abs(-0.1605 - X_TIP)     # 0.1025 m
TCP_LEVER = abs(-0.458 - X_TIP)        # 0.4000 m
BASE_LEVER = abs(0.105 - X_TIP)        # 0.1630 m (PSU + columna + base hacia atras)
M_TIP_ARM_ONLY = M_Z_MOVING * G * ARM_D_LEVER  # 2.387 N.m

# ---------------------------------------------------------------------------
# 7. GENERAR GRAFICA 1: TORQUE-VELOCIDAD Y EFICIENCIA POR ETAPAS
# ---------------------------------------------------------------------------
plt.rcParams.update({"font.size": 9.5, "axes.edgecolor": "#CBD5E1"})
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.9), dpi=300)

# Panel A: Curva Torque de Salida vs Velocidad Articular (Hombro/Codo)
ax1.plot(deg_s_grid, t_out_ideal_15A, "--", color="#94A3B8", lw=1.4, label="Ideal sin pérdidas (1,5 A, η=100%)")
ax1.plot(deg_s_grid, t_out_greased_15A, "-", color="#1D4ED8", lw=2.3, label=f"Salida 1,5 A lubricado (η={eta_tot_greased*100:.1f}%)")
ax1.plot(deg_s_grid, t_out_greased_11A, "-", color="#0F766E", lw=2.1, label=f"Salida 1,1 A típico A4988 (η={eta_tot_greased*100:.1f}%)")
ax1.plot(deg_s_grid, t_out_dry_15A, ":", color="#DC2626", lw=1.9, label=f"Salida 1,5 A seco/desgaste (η={eta_tot_dry*100:.1f}%)")
ax1.fill_between(deg_s_grid, t_out_dry_15A, t_out_greased_15A, color="#DBEAFE", alpha=0.35)

# Marcar puntos F0.25, F0.50, F1.00 y demandas J1 (sin solapar con leyenda)
for fac, lbl, y_txt in [(0.25, "F0.25\n(150 RPM)", 11.4), (0.50, "F0.50\n(300 RPM)", 11.4), (1.00, "F1.00\n(600 RPM)", 6.2)]:
    vx = 101.02 * fac
    ax1.axvline(vx, color="#64748B", ls=":", lw=0.95, alpha=0.75)
    ax1.text(vx + 1.4, y_txt, lbl, fontsize=7.5, color="#1E293B", va="top",
             bbox=dict(boxstyle="round,pad=0.18", facecolor="white", edgecolor="none", alpha=0.82))

# Demanda dinamica hombro J1 a 101 deg/s2
ax1.axhline(demands[1]["tau_J1_total_est_Nm"], color="#EA580C", ls="-.", lw=1.5,
            label=f"Demanda J1 (0,5 kg, 101°/s²): {demands[1]['tau_J1_total_est_Nm']:.2f} N·m")
ax1.axhline(demands[2]["tau_J1_total_est_Nm"], color="#991B1B", ls="--", lw=1.5,
            label=f"Demanda J1 (0,8 kg, 101°/s²): {demands[2]['tau_J1_total_est_Nm']:.2f} N·m")

ax1.set_xlim(0, 125)
ax1.set_ylim(0, 12.2)
ax1.set_xlabel("Velocidad articular Hombro / Codo [°/s]  (i = 35,637 : 1)")
ax1.set_ylabel("Torque dinámico de salida disponible [N·m]")
ax1.set_title("Curva Torque–Velocidad Estimada en Eje S/E (12 V + A4988)\n[CALCULADO / ANALÍTICO · NEMA 17 17HS15-1504S-X1]", fontweight="bold", fontsize=10)
ax1.legend(loc="upper right", fontsize=7.4, framealpha=0.92)
ax1.grid(True, ls="--", alpha=0.35)

# Panel B: Sensibilidad de Eficiencia del Planetario 3D + GT2 vs Friccion
mu_vals = np.linspace(0.05, 0.30, 120)
eta_p_curve = np.array([planetary_efficiency(m) * 100.0 for m in mu_vals])
eta_tot_curve = eta_p_curve * ETA_GT2_NOM
eta_tot_hi = eta_p_curve * ETA_GT2_HIGH
eta_tot_lo = eta_p_curve * ETA_GT2_LOW

ax2.plot(mu_vals, eta_p_curve, "-", color="#2563EB", lw=2.2, label="Solo Planetario 3D (5,091:1, 45T/17T/11T + pines lisos)")
ax2.fill_between(mu_vals, eta_tot_lo, eta_tot_hi, color="#FECACA", alpha=0.35, label="Banda tren completo según tensión GT2 (88–94%)")
ax2.plot(mu_vals, eta_tot_curve, "-", color="#B91C1C", lw=2.4, label="Tren Completo GT2 nominal (90%) × Planetario 3D")
ax2.axvspan(0.11, 0.17, color="#DCFCE7", alpha=0.60, label=f"PLA-CF lubricado (μ≈0,14 → η_tot={eta_tot_greased*100:.1f}%)")
ax2.axvspan(0.22, 0.28, color="#FEE2E2", alpha=0.55, label=f"PLA seco / FDM rugoso (μ≈0,26 → η_tot={eta_tot_dry*100:.1f}%)")
ax2.scatter([0.14, 0.26], [eta_tot_greased * 100.0, eta_tot_dry * 100.0], color=["#15803D", "#B91C1C"], s=52, zorder=6, edgecolors="white", linewidths=0.8)
ax2.annotate(f"{eta_tot_greased*100:.1f}%\n({T_HOLD_GREASED_OUT:.1f} N·m hold)", (0.14, eta_tot_greased * 100.0),
             xytext=(0.155, eta_tot_greased * 100.0 - 10.5), fontsize=8.0, fontweight="bold", color="#166534",
             bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="#86EFAC", alpha=0.9),
             arrowprops=dict(arrowstyle="->", color="#166534", lw=1.1))
ax2.annotate(f"{eta_tot_dry*100:.1f}%\n({T_HOLD_DRY_OUT:.1f} N·m hold)", (0.26, eta_tot_dry * 100.0),
             xytext=(0.205, eta_tot_dry * 100.0 - 12.0), fontsize=8.0, fontweight="bold", color="#991B1B",
             bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="#FCA5A5", alpha=0.9),
             arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.1))
ax2.set_xlim(0.05, 0.30)
ax2.set_ylim(45, 98)
ax2.set_xlabel("Coeficiente de fricción entre dientes y pasadores μ (PLA/PLA-CF)")
ax2.set_ylabel("Eficiencia mecánica estimada [%]")
ax2.set_title("Eficiencia Combinada Correa GT2 (7:1) + Planetario 3D (5,091:1)\n[CALCULADO / ANALÍTICO · Sensibilidad a lubricación]", fontweight="bold", fontsize=10)
ax2.legend(loc="lower left", fontsize=7.2, framealpha=0.94)
ax2.grid(True, ls="--", alpha=0.35)

fig.tight_layout()
fig.savefig(OUT_IMG_DIR / "v1_torque_velocidad_eficiencia.png", dpi=300)
plt.close(fig)

# ---------------------------------------------------------------------------
# 8. GENERAR GRAFICA 2: GEOMETRIA DE POLEAS GT2 A ESCALA + VUELCO BASE SIN ANCLAR
# ---------------------------------------------------------------------------
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.9), dpi=300)

# Panel A: Esquema a escala exacta de las dos etapas de correa GT2 (Hombro vs Codo)
def draw_belt_stage(ax, y0, C, label, color, b_info):
    r1 = DP_PINION / 2.0
    r2 = DP_DRIVEN / 2.0
    # Polea conducida (Part16 112T) en x=0, motor (16T) en x=C
    ax.add_patch(Circle((0, y0), r2, facecolor="#E2E8F0", edgecolor=color, lw=2.0))
    ax.add_patch(Circle((0, y0), OD_DRIVEN_FLANGE / 2.0, facecolor="none", edgecolor=color, lw=0.8, ls="--"))
    ax.add_patch(Circle((C, y0), r1, facecolor="#CBD5E1", edgecolor="#1E293B", lw=1.8))
    # Tangentes de correa
    sin_b = (r2 - r1) / C
    cos_b = math.sqrt(max(0.0, 1.0 - sin_b**2))
    for sgn in (1, -1):
        xA, yA = r2 * sin_b, y0 + sgn * r2 * cos_b
        xB, yB = C + r1 * sin_b, y0 + sgn * r1 * cos_b
        ax.plot([xA, xB], [yA, yB], color="#0F172A", lw=2.2)
    # Cota distancia entre centros (dos lineas centradas, sin tocar el eje Y)
    ax.annotate("", xy=(0, y0 - r2 - 8), xytext=(C, y0 - r2 - 8),
                arrowprops=dict(arrowstyle="<->", color=color, lw=1.4))
    ax.text(C / 2.0 + 6.0, y0 - r2 - 12,
            f"C = {C:.1f} mm  |  L_abierta = {b_info['theoretical_open_belt_mm']:.1f} mm\n→ Correa comercial GT2 {int(b_info['commercial_belt_mm'])} mm ({b_info['commercial_belt_teeth']}T)",
            ha="center", va="top", fontsize=7.6, fontweight="bold", color=color)
    ax.text(0, y0, f"Part16\n112T\nØ{DP_DRIVEN:.1f}", ha="center", va="center", fontsize=7.4, fontweight="bold", color="#0F172A")
    ax.text(C + 9, y0, f"16T\nØ{DP_PINION:.1f}\n({b_info['wrap_angle_16T_deg']}°)", ha="left", va="center", fontsize=7.4, color="#1E293B")
    ax.text(-42, y0 + r2 + 5, label, ha="left", va="bottom", fontsize=8.3, fontweight="bold", color=color)

draw_belt_stage(ax1, 64, C_SHOULDER, "Etapa Hombro (S) — Relación 7,00 : 1 (GT2 400 mm + tensor)", "#1D4ED8", belt_shoulder)
draw_belt_stage(ax1, -54, C_ELBOW, "Etapa Codo (E) — Relación 7,00 : 1 (GT2 340 mm + tensor simple)", "#0F766E", belt_elbow)
ax1.set_xlim(-50, 168)
ax1.set_ylim(-124, 120)
ax1.set_aspect("equal")
ax1.set_xlabel("Posición axial relativa entre centros [mm]")
ax1.set_ylabel("Escala geométrica [mm]")
ax1.set_title("Geometría Exacta de Poleas y Correas GT2 (desde STEP V1)\n[SOLO CAD / CALCULADO · Paso 2 mm, ancho 6 mm]", fontweight="bold", fontsize=10)
ax1.grid(True, ls=":", alpha=0.35)

# Panel B: Estabilidad estatica / vuelco de base sin anclar vs carga util
payload_g = np.linspace(0.0, 1.0, 100)
m_overturn = M_TIP_ARM_ONLY + payload_g * G * TCP_LEVER
ax2.plot(payload_g * 1000.0, m_overturn, "-", color="#B91C1C", lw=2.5, label="Momento volcador total (brazo extendido + carga)")
ax2.axhline(M_TIP_ARM_ONLY, color="#64748B", ls=":", lw=1.2, label=f"Solo peso brazo móvil (2,374 kg): {M_TIP_ARM_ONLY:.2f} N·m")
for m_base, col, ls in [(2.2, "#F59E0B", "--"), (2.7, "#15803D", "-."), (3.2, "#1D4ED8", ":")]:
    m_stab = m_base * G * BASE_LEVER
    ax2.axhline(m_stab, color=col, ls=ls, lw=1.5, label=f"Momento estabilizador si base fija = {m_base:.1f} kg ({m_stab:.2f} N·m)")
ax2.axvline(500.0, color="#DC2626", ls="--", lw=1.5, alpha=0.8)
ax2.text(512, 1.3, "Observación física\n~500 g sin anclar\n(límite de estabilidad)", fontsize=8.0, fontweight="bold", color="#991B1B")
ax2.set_xlim(0, 1000)
ax2.set_ylim(0, 6.8)
ax2.set_xlabel("Carga útil en TCP extendido a 375 mm [g]")
ax2.set_ylabel("Momento respecto al borde frontal de base [N·m]")
ax2.set_title("Análisis de Vuelco Estático sin Anclar (Huella STEP 327 × 177 mm)\n[CALCULADO / ANALÍTICO · Base sin pesar aún]", fontweight="bold", fontsize=10)
ax2.legend(loc="upper left", fontsize=7.4, framealpha=0.92)
ax2.grid(True, ls="--", alpha=0.35)

fig.tight_layout()
fig.savefig(OUT_IMG_DIR / "v1_geometria_poleas_y_vuelco.png", dpi=300)
plt.close(fig)

# ---------------------------------------------------------------------------
# 9. GUARDAR JSON DE RESULTADOS AUDITABLES
# ---------------------------------------------------------------------------
results = {
    "epistemic_tag": "SOLO CAD / CALCULADO (apoyado en masas reales medidas 2.374 kg)",
    "source_cad": "cad/step/Scara_DM-HC_V1.step",
    "pulleys_and_belts": {
        "gt2_pitch_mm": GT2_PITCH,
        "motor_pulley_16T": {
            "teeth": Z_PINION,
            "pitch_diameter_mm": round(DP_PINION, 3),
            "flange_od_mm": OD_PINION_FLANGE,
            "axial_length_mm": H_PINION,
            "bore_mm": 5.0,
        },
        "driven_pulley_Part16_112T": {
            "teeth_inferred_from_cad": Z_DRIVEN,
            "groove_od_cad_mm": OD_DRIVEN_GROOVE,
            "pitch_diameter_mm": round(DP_DRIVEN, 3),
            "flange_od_cad_mm": OD_DRIVEN_FLANGE,
            "total_part_height_cad_mm": H_PART16,
            "shaft_bearing_bore_mm": 15.0,
        },
        "belt_ratio": I_BELT,
        "shoulder_stage": belt_shoulder,
        "elbow_stage": belt_elbow,
    },
    "planetary_gearbox_3D": {
        "ring_teeth": Z_RING,
        "planet_teeth": Z_PLANET,
        "num_planets": 4,
        "sun_teeth": Z_SUN,
        "module_mm": MOD_M,
        "planet_orbit_radius_mm": 21.0,
        "ring_od_mm": 90.0,
        "ring_height_mm": 31.0,
        "shoulder_planet_face_width_mm": 13.0,
        "elbow_planet_face_width_mm": 11.0,
        "planetary_ratio": round(I_PLAN, 4),
        "combined_ratio_exact": round(I_TOTAL, 4),
        "firmware_GEAR_RATIO": 35.637,
    },
    "efficiency_analysis": {
        "gt2_belt_efficiency_range": [ETA_GT2_LOW, ETA_GT2_HIGH],
        "gt2_belt_nominal": ETA_GT2_NOM,
        "planetary_3D_greased_mu0p14": round(eta_plan_greased, 4),
        "planetary_3D_dry_mu0p26": round(eta_plan_dry, 4),
        "planetary_steel_ref_mu0p06": round(eta_plan_steel_ref, 4),
        "combined_total_greased": round(eta_tot_greased, 4),
        "combined_total_dry": round(eta_tot_dry, 4),
        "combined_total_dry_worst_belt88": round(eta_tot_dry_worst, 4),
        "combined_total_optimistic": round(eta_tot_optimistic, 4),
    },
    "torque_analysis_SE_axis": {
        "motor_model_observed": "17HS15-1504S-X1",
        "motor_holding_torque_Nm": T_HOLD,
        "output_holding_ideal_Nm": round(T_HOLD_IDEAL_OUT, 2),
        "output_holding_greased_Nm": round(T_HOLD_GREASED_OUT, 2),
        "output_holding_dry_Nm": round(T_HOLD_DRY_OUT, 2),
        "dynamic_output_1p5A_greased_Nm": {
            "F0p25_150rpm_25deg_s": round(float(stepper_pullout_torque_nm(np.array([150.0]), 1.5)[0] * I_TOTAL * eta_tot_greased), 2),
            "F0p50_300rpm_50deg_s": round(float(stepper_pullout_torque_nm(np.array([300.0]), 1.5)[0] * I_TOTAL * eta_tot_greased), 2),
            "F1p00_600rpm_101deg_s": round(float(stepper_pullout_torque_nm(np.array([600.0]), 1.5)[0] * I_TOTAL * eta_tot_greased), 2),
        },
        "dynamic_output_1p1A_greased_Nm": {
            "F0p25_150rpm_25deg_s": round(float(stepper_pullout_torque_nm(np.array([150.0]), 1.1)[0] * I_TOTAL * eta_tot_greased), 2),
            "F0p50_300rpm_50deg_s": round(float(stepper_pullout_torque_nm(np.array([300.0]), 1.1)[0] * I_TOTAL * eta_tot_greased), 2),
            "F1p00_600rpm_101deg_s": round(float(stepper_pullout_torque_nm(np.array([600.0]), 1.1)[0] * I_TOTAL * eta_tot_greased), 2),
        },
        "euler_lagrange_demands_at_101deg_s_101deg_s2": demands,
    },
    "z_axis_leadscrew": {
        "moving_mass_kg": M_Z_MOVING,
        "case_1mm_lead": z_1mm,
        "case_2mm_lead": z_2mm,
    },
    "base_overturning_unanchored": {
        "cad_footprint_mm": [327.1, 176.8],
        "column_height_mm": 510.0,
        "arm_only_overturning_moment_Nm": round(M_TIP_ARM_ONLY, 2),
        "extra_moment_per_500g_at_375mm_Nm": round(0.5 * G * TCP_LEVER, 2),
        "implied_fixed_base_mass_for_500g_tipping_kg": round((M_TIP_ARM_ONLY + 0.5 * G * TCP_LEVER) / (G * BASE_LEVER), 2),
    },
}

out_json = HERE / "res_02_v1_torque_eficiencia_poleas.json"
out_json.write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
print("CALC02 OK!")
print(json.dumps(results, indent=2, ensure_ascii=False))
