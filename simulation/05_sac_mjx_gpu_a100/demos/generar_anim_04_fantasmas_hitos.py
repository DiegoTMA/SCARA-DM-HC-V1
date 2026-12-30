"""
Animación 4 — Superposición Multi-Fantasma (Ghost Overlay) en MuJoCo 3D Real.
Muestra simultáneamente los 4 hitos principales de evolución del control del SCARA DM-HC V1
ejecutando exactamente las mismas 3 metas con carga útil nominal de 0,80 kg:
  1. Solo PD (sin SAC · IK directa)           -> Fantasma gris translúcido
  2. SAC A100 Nominal Ultra (200M, sin DR)    -> Fantasma ámbar translúcido
  3. SAC A100 DR Adaptativo (200M, 1 frame)   -> Fantasma azul translúcido
  4. SAC A100 RMA Stack-4 (200M, 4 frames)    -> Robot sólido (hito final)

Renderizado nativo en una única escena OpenGL MuJoCo mediante mjv_addGeoms(mjCAT_DYNAMIC).
"""
import io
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


class SoloPDController:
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


def fig_to_pil(fig):
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=110)
    buf.seek(0)
    return Image.open(buf).convert("RGB")


def render_ghost_evolution():
    print("=== Generando anim_04_evolucion_fantasmas_hitos.gif ===", flush=True)
    payload_kg = 0.80  # Carga útil nominal V1 (800 g) sin re-calibrar gravedad
    waypoints = [
        np.array([-0.33,  0.15, 0.11]),
        np.array([-0.25, -0.10, 0.08]),
        np.array([-0.35,  0.04, 0.12]),
    ]
    steps_per_wp = 105

    # Definición de los 4 hitos (los 3 primeros como fantasmas translúcidos, el 4.º sólido)
    milestones = [
        {
            "name": "H1: Solo PD (sin SAC)",
            "short": "Solo PD",
            "path": None,
            "ghost_rgba": np.array([0.62, 0.68, 0.78, 0.28], dtype=np.float32),
            "plot_color": "#64748B",
            "ls": "--",
            "lw": 1.6,
            "is_hero": False,
        },
        {
            "name": "H2: SAC A100 Nominal (sin DR)",
            "short": "A100 Nominal",
            "path": BASE_16 / "resultados_a100_200M_ultra" / "politica_sac_v1_mjx.npz",
            "ghost_rgba": np.array([0.96, 0.62, 0.12, 0.34], dtype=np.float32),
            "plot_color": "#D97706",
            "ls": "-.",
            "lw": 1.7,
            "is_hero": False,
        },
        {
            "name": "H3: SAC A100 DR (1 frame)",
            "short": "A100 DR 1-f",
            "path": BASE_16 / "resultados_a100_200M_DR_adaptativo" / "politica_sac_v1_dr_adaptativa.npz",
            "ghost_rgba": np.array([0.16, 0.62, 0.96, 0.42], dtype=np.float32),
            "plot_color": "#0284C7",
            "ls": "-",
            "lw": 1.8,
            "is_hero": False,
        },
        {
            "name": "H4: SAC A100 RMA Stack-4 (Final)",
            "short": "A100 RMA-4",
            "path": BASE_16 / "resultados_a100_200M_RMA_stack4" / "politica_sac_v1_rma_stack4.npz",
            "ghost_rgba": None,  # Sólido en colores originales
            "plot_color": "#C8102E",
            "ls": "-",
            "lw": 2.4,
            "is_hero": True,
        },
    ]

    envs = []
    ctrls = []
    for m in milestones:
        e = ScaraReachEnvV2(ReachConfigV2(tolerance_m=0.003, domain_randomization=False))
        e.reset(seed=42, options={"start_q": [0.0, 0.0, 0.08], "goal_xyz": waypoints[0]})
        # Aplicar carga útil real de 0.80 kg después del reset()
        e.model.body_mass[e.muneca_bid] = e.nom_muneca_mass + payload_kg
        mujoco.mj_setConst(e.model, e.data)
        mujoco.mj_forward(e.model, e.data)
        envs.append(e)
        if m["path"] is None:
            ctrls.append(SoloPDController(e))
        else:
            p = PoliticaSacMjxNumpy(str(m["path"]))
            p.reset_history()
            ctrls.append(p)

    hero_idx = 3
    hero_env = envs[hero_idx]
    # Identificar geoms del marcador mocap objetivo para no duplicarlo al agregar fantasmas
    marker_bid = hero_env.model.body("objetivo_trayectoria").id
    marker_gids = set(
        gid for gid in range(hero_env.model.ngeom) if hero_env.model.geom_bodyid[gid] == marker_bid
    )

    renderer = mujoco.Renderer(hero_env.model, height=480, width=620)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [-0.21, 0.05, 0.15]
    cam.distance = 0.76
    cam.azimuth = 128
    cam.elevation = -26

    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    opt.geomgroup[3] = 0  # Sin colisionadores
    opt.sitegroup[:] = 1
    opt.sitegroup[5] = 0
    pert = mujoco.MjvPerturb()

    mj_frames = []
    frame_meta = []  # (wp_idx, step_global_idx)
    err_hist = [[] for _ in milestones]
    wp_finals = [[] for _ in milestones]
    t_hist = []

    step_global = 0
    for wi, wp in enumerate(waypoints):
        for e in envs:
            e.goal = wp.copy()
            e.data.mocap_pos[e.marker] = wp.copy()
            e.done = False
            e.steps = 0
            e.held = 0

        for s in range(steps_per_wp):
            for mi, (e, c) in enumerate(zip(envs, ctrls)):
                e.done = False
                act, _ = c.predict(e._obs(), deterministic=True)
                _, _, _, _, info = e.step(act)
                err_hist[mi].append(info["distance_m"] * 1000.0)
            t_hist.append(step_global * hero_env.dt)

            if s % 3 == 0:
                # 1) Escena base con el hito ganador sólido (H4: RMA Stack-4) + piso + pilar + meta
                renderer.update_scene(hero_env.data, camera=cam, scene_option=opt)

                # 2) Agregar los 3 fantasmas (H1, H2, H3) como geoms dinámicos semitransparentes
                for mi in range(3):
                    g_env = envs[mi]
                    rgba = milestones[mi]["ghost_rgba"]
                    n_before = renderer.scene.ngeom
                    mujoco.mjv_addGeoms(
                        g_env.model,
                        g_env.data,
                        opt,
                        pert,
                        int(mujoco.mjtCatBit.mjCAT_DYNAMIC),
                        renderer.scene,
                    )
                    n_after = renderer.scene.ngeom
                    for gi in range(n_before, n_after):
                        geom = renderer.scene.geoms[gi]
                        if geom.objtype == mujoco.mjtObj.mjOBJ_GEOM and geom.objid in marker_gids:
                            geom.rgba[3] = 0.0  # Ocultar marcador duplicado
                        else:
                            geom.rgba[:] = rgba

                mj_frames.append(renderer.render().copy())
                frame_meta.append((wi + 1, len(t_hist) - 1))
            step_global += 1

        for mi in range(len(milestones)):
            wp_finals[mi].append(err_hist[mi][-1])

    renderer.close()
    for e in envs:
        e.close()

    t_arr = np.array(t_hist)
    e_arrs = [np.array(h) for h in err_hist]

    # Imprimir resumen numérico real
    for mi, m in enumerate(milestones):
        print(
            f"  {m['name']:34s} -> finales={np.round(wp_finals[mi], 2)} mm | prom={np.mean(wp_finals[mi]):.2f} mm",
            flush=True,
        )

    # Componer GIF final (3D multi-fantasma a la izquierda + curvas y marcador a la derecha)
    frames_out = []
    fig = plt.figure(figsize=(11.2, 5.1), facecolor="white")
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1.0], height_ratios=[1.55, 0.75], wspace=0.12, hspace=0.28, left=0.03, right=0.97, top=0.88, bottom=0.10)
    ax_3d = fig.add_subplot(gs[:, 0])
    ax_err = fig.add_subplot(gs[0, 1])
    ax_bar = fig.add_subplot(gs[1, 1])

    for fi in range(len(mj_frames)):
        wi, idx = frame_meta[fi]
        ax_3d.clear(); ax_err.clear(); ax_bar.clear()

        ax_3d.imshow(mj_frames[fi])
        ax_3d.axis("off")
        ax_3d.set_title(
            f"MuJoCo 3D Multi-Fantasma · Meta #{wi}/3 · Carga útil: 0,80 kg · t = {t_arr[idx]:.1f} s",
            fontsize=9.5, fontweight="bold", color="#111111",
        )

        # Panel superior derecho: curvas de error 3D en vivo
        for mi, m in enumerate(milestones):
            ax_err.plot(
                t_arr[:idx+1], e_arrs[mi][:idx+1],
                color=m["plot_color"], ls=m["ls"], lw=m["lw"],
                label=f"{m['short']} ({np.mean(wp_finals[mi]):.1f} mm)",
            )
        ax_err.axhline(3.0, color="#0F766E", ls=":", lw=1.2, label="Tol. 3,0 mm")
        for b in range(1, len(waypoints)):
            ax_err.axvline(b * steps_per_wp * 0.04, color="#CBD5E1", ls=":", lw=0.9)
        ax_err.set_xlim(0, t_arr[-1] + 0.15)
        ax_err.set_ylim(0, 45.0)
        ax_err.set_ylabel("Error 3D [mm]", fontsize=8.5, fontweight="bold")
        ax_err.set_xlabel("Tiempo [s]", fontsize=8.0)
        ax_err.grid(True, alpha=0.3)
        ax_err.legend(loc="upper right", fontsize=7.0, frameon=True, ncol=2)
        ax_err.set_title("Error 3D Simultáneo (4 Hitos · Carga 0,80 kg)", fontsize=9.0, fontweight="bold")

        # Panel inferior derecho: barras horizontales del error instantáneo en este frame
        cur_vals = [float(e_arrs[mi][idx]) for mi in range(len(milestones))]
        labels = [m["short"] for m in milestones]
        colors = [m["plot_color"] for m in milestones]
        y_pos = np.arange(len(milestones))
        bars = ax_bar.barh(y_pos, [min(v, 45.0) for v in cur_vals], color=colors, height=0.62, alpha=0.9)
        ax_bar.axvline(3.0, color="#0F766E", ls="--", lw=1.1)
        ax_bar.set_yticks(y_pos)
        ax_bar.set_yticklabels(labels, fontsize=7.6, fontweight="bold")
        ax_bar.invert_yaxis()
        ax_bar.set_xlim(0, 48.0)
        ax_bar.set_xlabel("Error actual [mm]", fontsize=8.0)
        ax_bar.grid(True, axis="x", alpha=0.25)
        for bi, val in enumerate(cur_vals):
            x_txt = min(val, 44.5) + 0.8
            ax_bar.text(min(x_txt, 41.0), bi, f"{val:.2f} mm", va="center", fontsize=7.4, fontweight="bold", color="#111111")

        fig.suptitle(
            "SCARA DM-HC V1 — Evolución Multi-Fantasma: Solo PD → Nominal → DR 1-f → RMA Stack-4 (Sólido)",
            fontsize=10.8, fontweight="bold", y=0.965,
        )
        frames_out.append(fig_to_pil(fig))

    plt.close(fig)
    out_gif = OUT_DIR / "anim_04_evolucion_fantasmas_hitos.gif"
    frames_out[0].save(out_gif, save_all=True, append_images=frames_out[1:], duration=85, loop=0, optimize=True)
    print(f"SAVED: {out_gif} ({len(frames_out)} frames, {out_gif.stat().st_size/1024:.0f} KB)", flush=True)


if __name__ == "__main__":
    render_ghost_evolution()
