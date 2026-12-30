"""
Genera dos animaciones de alta calidad (GIF + paneles técnicos sincronizados) usando
renderizado 3D real en MuJoCo (mujoco.Renderer con todas las mallas STL de SCARA V1):
  1. anim_01_evolucion_entrenamiento_a100.gif:
     - Izquierda: evolución en tiempo real (0 -> 200M pasos) de Tasa de Éxito (%) y Error medio (mm)
       comparando A100 Nominal Ultra (100% / 1.24 mm) vs A100 RMA-Stack4 DR (99.8% DR / 1.81 mm)
       y la línea base V1 Original (70% / 3.83 mm).
     - Derecha: render 3D real en MuJoCo ejecutando 3 alcances consecutivos con la política final A100.
  2. anim_02_circulo_scara_v1_a100.gif:
     - Izquierda: render 3D real en MuJoCo del SCARA V1 trazando un círculo continuo en vivo.
     - Derecha: gráfica XY en tiempo real mostrando círculo objetivo vs trayectoria real del TCP
       y el error instantáneo en milímetros.
"""
import io
import json
import math
import pathlib
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from PIL import Image

BASE_16 = pathlib.Path(__file__).resolve().parent.parent
V2_DIR = BASE_16.parent / "04_sac_v2_collisions_dr" / "scara_sac_v2"
MJX_DIR = BASE_16 / "scara_v1_mjx"
OUT_DIR = BASE_16 / "demos"
OUT_DIR.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(V2_DIR))
sys.path.insert(0, str(MJX_DIR))
from scara_env_v2 import ScaraReachEnvV2, ReachConfigV2
from inferencia_sac_v1_mjx import PoliticaSacMjxNumpy


def setup_camera():
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [-0.20, 0.05, 0.16]
    cam.distance = 0.78
    cam.azimuth = 128
    cam.elevation = -28
    return cam


def setup_scene_option():
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    opt.geomgroup[3] = 0  # Ocultar colisionadores para vista limpia
    opt.sitegroup[:] = 1
    opt.sitegroup[5] = 0  # Ocultar ejes de debug
    return opt


def fig_to_pil(fig):
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=110)
    buf.seek(0)
    img = Image.open(buf).convert("RGB")
    return img


def render_anim_01_evolucion():
    print("=== Generando anim_01_evolucion_entrenamiento_a100.gif ===", flush=True)
    m_nom = [json.loads(ln) for ln in (BASE_16 / "resultados_a100_200M_ultra" / "metricas_mjx.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    m_rma = [json.loads(ln) for ln in (BASE_16 / "resultados_a100_200M_RMA_stack4" / "metricas_rma.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]

    st_nom = np.array([r["steps"] / 1e6 for r in m_nom])
    sr_nom = np.array([r["success_rate"] * 100.0 for r in m_nom])
    d_nom = np.array([r["mean_final_distance_mm"] for r in m_nom])

    st_rma = np.array([r["steps"] / 1e6 for r in m_rma])
    sr_rma = np.array([r["dr_sr_3mm"] * 100.0 for r in m_rma])
    d_rma = np.array([r["dr_dist_mm"] for r in m_rma])

    # Simular 3 alcances consecutivos en MuJoCo 3D con la política ganadora A100 Nominal (100% / 1.36 mm)
    env = ScaraReachEnvV2(ReachConfigV2(tolerance_m=0.003, domain_randomization=False))
    pol = PoliticaSacMjxNumpy(str(BASE_16 / "resultados_a100_200M_ultra" / "politica_sac_v1_mjx.npz"))
    renderer = mujoco.Renderer(env.model, height=440, width=520)
    cam = setup_camera()
    opt = setup_scene_option()

    # 3 metas 100% alcanzables dentro de goal_low..goal_high con saltos moderados en Z
    waypoints = [
        np.array([-0.34,  0.16, 0.12]),
        np.array([-0.24, -0.11, 0.08]),
        np.array([-0.36,  0.05, 0.13]),
    ]
    env.reset(seed=42, options={"start_q": [0.0, 0.0, 0.08], "goal_xyz": waypoints[0]})
    mj_frames = []
    mj_dists = []
    mj_wp_idx = []
    for wi, wp in enumerate(waypoints):
        env.goal = wp
        env.data.mocap_pos[env.marker] = wp
        env.done = False
        env.steps = 0
        env.held = 0
        for step_i in range(130):
            env.done = False
            obs = env._obs()
            act, _ = pol.predict(obs, deterministic=True)
            obs, _, term, _, info = env.step(act)
            if step_i % 3 == 0:
                renderer.update_scene(env.data, camera=cam, scene_option=opt)
                mj_frames.append(renderer.render().copy())
                mj_dists.append(info["distance_m"] * 1000.0)
                mj_wp_idx.append(wi + 1)
            if info["is_success"] and step_i > 25:
                # 5 frames de pausa en meta alcanzada
                for _ in range(5):
                    renderer.update_scene(env.data, camera=cam, scene_option=opt)
                    mj_frames.append(renderer.render().copy())
                    mj_dists.append(info["distance_m"] * 1000.0)
                    mj_wp_idx.append(wi + 1)
                break
    renderer.close()
    env.close()

    n_frames = len(mj_frames)
    frames_out = []
    fig = plt.figure(figsize=(10.5, 4.6), facecolor="white")
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1.0], wspace=0.12, hspace=0.35, left=0.07, right=0.98, top=0.88, bottom=0.11)
    ax_sr = fig.add_subplot(gs[0, 0])
    ax_d = fig.add_subplot(gs[1, 0])
    ax_3d = fig.add_subplot(gs[:, 1])

    for fi in range(n_frames):
        # Progreso sincronizado de la curva (0 -> 100%)
        k = max(1, int((fi + 1) / n_frames * len(st_nom)))
        ax_sr.clear(); ax_d.clear(); ax_3d.clear()

        ax_sr.plot(st_nom[:k], sr_nom[:k], color="#C8102E", lw=2.0, label="A100 Nominal (100% @3mm)")
        ax_sr.plot(st_rma[:k], sr_rma[:k], color="#1F2933", lw=1.8, label="A100 RMA-Stack4 DR (99.8% @3mm)")
        ax_sr.axhline(70.0, color="#64748B", ls="--", lw=1.0, label="V1 Original 4M (70% @5mm)")
        ax_sr.set_xlim(0, 205); ax_sr.set_ylim(-2, 105)
        ax_sr.set_ylabel("Éxito (%)", fontsize=8.5, fontweight="bold")
        ax_sr.grid(True, alpha=0.3); ax_sr.legend(loc="lower right", fontsize=7.2, frameon=True)
        ax_sr.set_title(f"Evolución A100-80GB ({st_nom[k-1]:.0f}M / 200M pasos)", fontsize=9.5, fontweight="bold")

        ax_d.plot(st_nom[:k], d_nom[:k], color="#C8102E", lw=2.0)
        ax_d.plot(st_rma[:k], d_rma[:k], color="#1F2933", lw=1.8)
        ax_d.axhline(3.0, color="#0F766E", ls="--", lw=1.0, label="Tolerancia 3 mm")
        ax_d.set_xlim(0, 205); ax_d.set_ylim(0, 26)
        ax_d.set_xlabel("Millones de pasos (A100 MJX GPU)", fontsize=8.5)
        ax_d.set_ylabel("Error medio (mm)", fontsize=8.5, fontweight="bold")
        ax_d.grid(True, alpha=0.3); ax_d.legend(loc="upper right", fontsize=7.2)

        ax_3d.imshow(mj_frames[fi])
        ax_3d.axis("off")
        d_cur = mj_dists[fi]
        badge = "EN META" if d_cur <= 3.0 else "SIGUIENDO"
        ax_3d.set_title(f"MuJoCo 3D · Meta #{mj_wp_idx[fi]} · Error: {d_cur:.2f} mm ({badge})", fontsize=9.2, fontweight="bold", color="#111111")

        fig.suptitle("SCARA DM-HC V1 — Evolución del Entrenamiento SAC 100 % GPU (A100-80GB)", fontsize=11, fontweight="bold", y=0.97)
        frames_out.append(fig_to_pil(fig))

    plt.close(fig)
    out_gif = OUT_DIR / "anim_01_evolucion_entrenamiento_a100.gif"
    frames_out[0].save(out_gif, save_all=True, append_images=frames_out[1:], duration=85, loop=0, optimize=True)
    print(f"SAVED: {out_gif} ({len(frames_out)} frames, {out_gif.stat().st_size/1024:.0f} KB)", flush=True)


def render_anim_02_circulo():
    print("=== Generando anim_02_circulo_scara_v1_a100.gif ===", flush=True)
    env = ScaraReachEnvV2(ReachConfigV2(tolerance_m=0.003, domain_randomization=False))
    pol = PoliticaSacMjxNumpy(str(BASE_16 / "resultados_a100_200M_ultra" / "politica_sac_v1_mjx.npz"))
    renderer = mujoco.Renderer(env.model, height=440, width=520)
    cam = setup_camera()
    opt = setup_scene_option()

    cx, cy, r_circ, z_ref = -0.30, 0.05, 0.075, 0.12
    start_goal = np.array([cx + r_circ, cy, z_ref])
    env.reset(seed=42, options={"start_q": [0.0, 0.3, 0.08], "goal_xyz": start_goal})

    # Pre-posicionar el brazo en el inicio del círculo (60 pasos)
    for _ in range(60):
        env.goal = start_goal
        env.data.mocap_pos[env.marker] = start_goal
        env.done = False; env.steps = 0
        act, _ = pol.predict(env._obs(), deterministic=True)
        env.step(act)

    # Ejecutar 1 vuelta completa suave (270 pasos = 10.8 s a 25 Hz -> menor lag dinámico)
    n_steps = 270
    mj_frames, g_hist, t_hist, err_hist = [], [], [], []
    for k in range(n_steps + 1):
        ang = 2.0 * math.pi * (k / n_steps)
        g = np.array([cx + r_circ * math.cos(ang), cy + r_circ * math.sin(ang), z_ref])
        env.goal = g
        env.data.mocap_pos[env.marker] = g
        env.done = False; env.steps = 0
        act, _ = pol.predict(env._obs(), deterministic=True)
        _, _, _, _, info = env.step(act)
        tcp = env.data.site_xpos[env.site].copy()
        if k % 3 == 0:
            renderer.update_scene(env.data, camera=cam, scene_option=opt)
            mj_frames.append(renderer.render().copy())
            g_hist.append(g[:2] * 1000.0)
            t_hist.append(tcp[:2] * 1000.0)
            err_hist.append(info["distance_m"] * 1000.0)

    renderer.close()
    env.close()

    g_arr = np.array(g_hist)
    t_arr = np.array(t_hist)
    e_arr = np.array(err_hist)
    theta_full = np.linspace(0, 2 * math.pi, 200)
    cx_mm, cy_mm, r_mm = cx * 1000.0, cy * 1000.0, r_circ * 1000.0

    frames_out = []
    fig = plt.figure(figsize=(10.2, 4.6), facecolor="white")
    gs = fig.add_gridspec(1, 2, width_ratios=[1.15, 1.0], wspace=0.14, left=0.04, right=0.97, top=0.87, bottom=0.12)
    ax_3d = fig.add_subplot(gs[0, 0])
    ax_xy = fig.add_subplot(gs[0, 1])

    for i in range(len(mj_frames)):
        ax_3d.clear(); ax_xy.clear()
        ax_3d.imshow(mj_frames[i])
        ax_3d.axis("off")
        ax_3d.set_title(f"MuJoCo 3D · Política A100 SAC · Paso {i*3}/{n_steps}", fontsize=9.5, fontweight="bold")

        ax_xy.plot(cx_mm + r_mm * np.cos(theta_full), cy_mm + r_mm * np.sin(theta_full), "--", color="#94A3B8", lw=1.4, label="Círculo referencia (R=75 mm)")
        ax_xy.plot(t_arr[:i+1, 0], t_arr[:i+1, 1], "-", color="#C8102E", lw=2.2, label="Trayectoria real TCP (SAC)")
        ax_xy.scatter([g_arr[i, 0]], [g_arr[i, 1]], color="#06B6D4", s=55, zorder=5, label="Objetivo instantáneo")
        ax_xy.scatter([t_arr[i, 0]], [t_arr[i, 1]], color="#111111", s=30, zorder=6, label="TCP actual")
        ax_xy.set_aspect("equal", "box")
        ax_xy.set_xlim(cx_mm - r_mm - 25, cx_mm + r_mm + 25)
        ax_xy.set_ylim(cy_mm - r_mm - 25, cy_mm + r_mm + 25)
        ax_xy.set_xlabel("X [mm]", fontsize=8.5); ax_xy.set_ylabel("Y [mm]", fontsize=8.5)
        ax_xy.grid(True, alpha=0.3); ax_xy.legend(loc="lower left", fontsize=7.2)
        ax_xy.set_title(f"Seguimiento XY · Error instantáneo: {e_arr[i]:.2f} mm (prom: {np.mean(e_arr[:i+1]):.2f} mm)", fontsize=8.8, fontweight="bold")

        fig.suptitle("SCARA DM-HC V1 — Seguimiento de Trayectoria Circular (SAC A100-80GB · 25 Hz)", fontsize=11, fontweight="bold", y=0.96)
        frames_out.append(fig_to_pil(fig))

    plt.close(fig)
    out_gif = OUT_DIR / "anim_02_circulo_scara_v1_a100.gif"
    frames_out[0].save(out_gif, save_all=True, append_images=frames_out[1:], duration=70, loop=0, optimize=True)
    print(f"SAVED: {out_gif} ({len(frames_out)} frames, {out_gif.stat().st_size/1024:.0f} KB) | mean_err={np.mean(e_arr):.2f}mm", flush=True)


class SoloPDController:
    """Controlador baseline Solo PD: resuelve IK cinemática nominal y comanda q_cmd -> q_ik sin compensación SAC."""
    def __init__(self, env: ScaraReachEnvV2):
        self.env = env
        self._last_goal = None
        self._q_ik = np.zeros(3)
        self._jac = np.zeros((3, env.model.nv))

    def _solve_ik(self, goal_xyz: np.ndarray, q_seed: np.ndarray) -> np.ndarray:
        d = self.env.sample_data
        m = self.env.model
        q = np.clip(q_seed.copy(), self.env.low, self.env.high)
        for _ in range(30):
            mujoco.mj_resetData(m, d)
            d.qpos[self.env.qids] = q
            mujoco.mj_forward(m, d)
            err = goal_xyz - d.site_xpos[self.env.site]
            if np.linalg.norm(err) < 1e-5:
                break
            mujoco.mj_jacSite(m, d, self._jac, None, self.env.site)
            J = self._jac[:, self.env.vids]
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(3), err)
            q = np.clip(q + dq, self.env.low, self.env.high)
        return q

    def predict(self, obs, deterministic=True):
        g = self.env.goal
        if self._last_goal is None or np.linalg.norm(g - self._last_goal) > 1e-5:
            self._q_ik = self._solve_ik(g, self.env.command)
            self._last_goal = g.copy()
        err_q = self._q_ik - self.env.command
        v_brake = np.sqrt(2.0 * 0.90 * self.env.max_accel * np.abs(err_q))
        v_mag = np.minimum(np.abs(err_q) / self.env.dt, v_brake)
        desired_vel = np.clip(np.sign(err_q) * v_mag, -self.env.rate, self.env.rate)
        act = np.clip(desired_vel / self.env.rate, -1.0, 1.0).astype(np.float32)
        return act, None


def render_anim_03_comparativa_pd_vs_pdsac():
    print("=== Generando anim_03_comparativa_pd_vs_pdsac.gif ===", flush=True)
    payload_kg = 0.80  # Carga útil nominal SCARA V1 (800 g) sin re-calibrar gravedad en Z
    waypoints = [
        np.array([-0.33,  0.15, 0.11]),
        np.array([-0.25, -0.10, 0.08]),
        np.array([-0.35,  0.04, 0.12]),
    ]
    steps_per_wp = 105

    env_pd = ScaraReachEnvV2(ReachConfigV2(tolerance_m=0.003, domain_randomization=False))
    env_sac = ScaraReachEnvV2(ReachConfigV2(tolerance_m=0.003, domain_randomization=False))

    ctrl_pd = SoloPDController(env_pd)
    ctrl_sac = PoliticaSacMjxNumpy(str(BASE_16 / "resultados_a100_200M_RMA_stack4" / "politica_sac_v1_rma_stack4.npz"))
    ctrl_sac.reset_history()

    env_pd.reset(seed=42, options={"start_q": [0.0, 0.0, 0.08], "goal_xyz": waypoints[0]})
    env_sac.reset(seed=42, options={"start_q": [0.0, 0.0, 0.08], "goal_xyz": waypoints[0]})

    # Aplicar la perturbación de carga útil DESPUÉS de reset() para que no sea sobreescrita
    for e in (env_pd, env_sac):
        e.model.body_mass[e.muneca_bid] = e.nom_muneca_mass + payload_kg
        mujoco.mj_setConst(e.model, e.data)
        mujoco.mj_forward(e.model, e.data)

    rend_pd = mujoco.Renderer(env_pd.model, height=340, width=440)
    rend_sac = mujoco.Renderer(env_sac.model, height=340, width=440)
    cam = setup_camera()
    opt = setup_scene_option()

    frames_pd, frames_sac = [], []
    err_pd_all, err_sac_all, t_all = [], [], []
    wp_labels = []
    wp_final_pd, wp_final_sac = [], []

    total_step = 0
    for wi, wp in enumerate(waypoints):
        for e in (env_pd, env_sac):
            e.goal = wp.copy()
            e.data.mocap_pos[e.marker] = wp.copy()
            e.done = False
            e.steps = 0
            e.held = 0
        for s in range(steps_per_wp):
            env_pd.done = False
            env_sac.done = False
            act_pd, _ = ctrl_pd.predict(env_pd._obs(), deterministic=True)
            _, _, _, _, info_pd = env_pd.step(act_pd)

            act_sac, _ = ctrl_sac.predict(env_sac._obs(), deterministic=True)
            _, _, _, _, info_sac = env_sac.step(act_sac)

            epd = info_pd["distance_m"] * 1000.0
            esac = info_sac["distance_m"] * 1000.0
            t_s = total_step * env_pd.dt
            err_pd_all.append(epd)
            err_sac_all.append(esac)
            t_all.append(t_s)

            if s % 3 == 0:
                rend_pd.update_scene(env_pd.data, camera=cam, scene_option=opt)
                frames_pd.append(rend_pd.render().copy())
                rend_sac.update_scene(env_sac.data, camera=cam, scene_option=opt)
                frames_sac.append(rend_sac.render().copy())
                wp_labels.append((wi + 1, len(t_all) - 1))
            total_step += 1
        wp_final_pd.append(err_pd_all[-1])
        wp_final_sac.append(err_sac_all[-1])

    rend_pd.close(); rend_sac.close()
    env_pd.close(); env_sac.close()

    t_arr = np.array(t_all)
    epd_arr = np.array(err_pd_all)
    esac_arr = np.array(err_sac_all)

    frames_out = []
    fig = plt.figure(figsize=(10.5, 5.4), facecolor="white")
    gs = fig.add_gridspec(2, 2, height_ratios=[1.35, 0.85], wspace=0.08, hspace=0.28, left=0.07, right=0.97, top=0.89, bottom=0.10)
    ax_pd = fig.add_subplot(gs[0, 0])
    ax_sac = fig.add_subplot(gs[0, 1])
    ax_err = fig.add_subplot(gs[1, :])

    for fi in range(len(frames_pd)):
        wi, idx = wp_labels[fi]
        ax_pd.clear(); ax_sac.clear(); ax_err.clear()

        ep = epd_arr[idx]
        es = esac_arr[idx]

        ax_pd.imshow(frames_pd[fi]); ax_pd.axis("off")
        ax_pd.set_title(f"Solo PD (sin SAC) · Meta #{wi} · Error: {ep:.2f} mm", fontsize=9.5, fontweight="bold", color="#475569")

        ax_sac.imshow(frames_sac[fi]); ax_sac.axis("off")
        ax_sac.set_title(f"PD + SAC (RMA-Stack4) · Meta #{wi} · Error: {es:.2f} mm", fontsize=9.5, fontweight="bold", color="#C8102E")

        ax_err.plot(t_arr[:idx+1], epd_arr[:idx+1], color="#64748B", lw=1.9, label=f"Solo PD (final prom: {np.mean(wp_final_pd):.2f} mm)")
        ax_err.plot(t_arr[:idx+1], esac_arr[:idx+1], color="#C8102E", lw=2.1, label=f"PD + SAC RMA-Stack4 (final prom: {np.mean(wp_final_sac):.2f} mm)")
        ax_err.axhline(3.0, color="#0F766E", ls="--", lw=1.1, label="Tolerancia 3,0 mm")
        for b in range(1, len(waypoints)):
            ax_err.axvline(b * steps_per_wp * 0.04, color="#CBD5E1", ls=":", lw=1.0)
        ax_err.set_xlim(0, t_arr[-1] + 0.1)
        ax_err.set_ylim(0, 45.0)
        ax_err.set_xlabel("Tiempo simulado [s] (3 metas consecutivas · carga útil 0,80 kg)", fontsize=8.5)
        ax_err.set_ylabel("Error 3D [mm]", fontsize=8.5, fontweight="bold")
        ax_err.grid(True, alpha=0.3)
        ax_err.legend(loc="upper right", fontsize=7.6, ncol=3, frameon=True)

        fig.suptitle("SCARA DM-HC V1 — Comparativa Directa: Solo PD vs. PD + SAC (Carga útil 0,80 kg)", fontsize=11, fontweight="bold", y=0.97)
        frames_out.append(fig_to_pil(fig))

    plt.close(fig)
    out_gif = OUT_DIR / "anim_03_comparativa_pd_vs_pdsac.gif"
    frames_out[0].save(out_gif, save_all=True, append_images=frames_out[1:], duration=85, loop=0, optimize=True)
    print(
        f"SAVED: {out_gif} ({len(frames_out)} frames, {out_gif.stat().st_size/1024:.0f} KB) | "
        f"final_PD={np.round(wp_final_pd, 2)} (mean {np.mean(wp_final_pd):.2f}mm) | "
        f"final_SAC={np.round(wp_final_sac, 2)} (mean {np.mean(wp_final_sac):.2f}mm)",
        flush=True,
    )


if __name__ == "__main__":
    only = set(sys.argv[1:])
    if not only or "1" in only:
        render_anim_01_evolucion()
    if not only or "2" in only:
        render_anim_02_circulo()
    if not only or "3" in only:
        render_anim_03_comparativa_pd_vs_pdsac()
