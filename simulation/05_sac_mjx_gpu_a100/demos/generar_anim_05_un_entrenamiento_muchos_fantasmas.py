"""
Animación 5 — 1 Solo Entrenamiento (A100 RMA Stack-4) con 11 Fantasmas Simultáneos (0M -> 200M pasos).
Muestra en una única escena 3D de MuJoCo cómo evoluciona el MISMO entrenamiento paso a paso:
  - 0M pasos   : pesos iniciales sin entrenar (Glorot/Xavier, arquitectura 88-512-512-256-3)
  - 20M .. 180M: 9 checkpoints reales guardados durante el entrenamiento A100-80GB
  - 200M pasos : política final ganadora renderizada SÓLIDA (opaca) en colores reales

Todos corren exactamente las mismas 3 metas con carga útil nominal de 0,80 kg en la muñeca.
"""
import io
import pathlib
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.cm import ScalarMappable
from matplotlib.colors import Normalize
import mujoco
import numpy as np
from PIL import Image

BASE_16 = pathlib.Path(__file__).resolve().parent.parent
V2_DIR = BASE_16.parent / "04_sac_v2_collisions_dr" / "scara_sac_v2"
MJX_DIR = BASE_16 / "scara_v1_mjx"
CKPT_DIR = BASE_16 / "resultados_a100_200M_RMA_stack4" / "checkpoints"
OUT_DIR = BASE_16 / "demos"
OUT_DIR.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(V2_DIR))
sys.path.insert(0, str(MJX_DIR))
from scara_env_v2 import ScaraReachEnvV2, ReachConfigV2
from inferencia_sac_v1_mjx import PoliticaSacMjxNumpy


class UntrainedInitPolicy:
    """Política en paso 0M: misma arquitectura MLP (88->512->512->256->3) con pesos iniciales Glorot sin entrenar."""
    def __init__(self, seed: int = 42):
        rng = np.random.default_rng(seed)
        dims = [88, 512, 512, 256, 3]
        self.ws = []
        self.bs = []
        for din, dout in zip(dims[:-1], dims[1:]):
            lim = np.sqrt(6.0 / (din + dout))
            self.ws.append(rng.uniform(-lim, lim, size=(din, dout)).astype(np.float32))
            self.bs.append(np.zeros(dout, dtype=np.float32))
        self._hist = None

    def reset_history(self):
        self._hist = None

    def predict(self, obs, deterministic=True):
        x = np.asarray(obs, dtype=np.float32).reshape(-1)
        if self._hist is None:
            self._hist = np.tile(x, (4, 1))
        else:
            self._hist = np.concatenate([self._hist[1:], x[None, :]], axis=0)
        h = self._hist.reshape(-1)
        for i in range(len(self.ws) - 1):
            h = np.maximum(0.0, h @ self.ws[i] + self.bs[i])
        out = np.tanh(h @ self.ws[-1] + self.bs[-1])
        return out.astype(np.float32), None


def fig_to_pil(fig):
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=110)
    buf.seek(0)
    return Image.open(buf).convert("RGB")


def render_single_run_many_ghosts():
    print("=== Generando anim_05_un_entrenamiento_11_fantasmas.gif ===", flush=True)
    payload_kg = 0.80  # Carga útil nominal V1 (800 g)
    waypoints = [
        np.array([-0.33,  0.15, 0.11]),
        np.array([-0.25, -0.10, 0.08]),
        np.array([-0.35,  0.04, 0.12]),
    ]
    steps_per_wp = 100

    # 11 snapshots reales del MISMO entrenamiento (A100 RMA Stack-4: 0M -> 200M)
    ckpt_files = sorted(CKPT_DIR.glob("actor_rma_*.npz"))
    if len(ckpt_files) < 9:
        raise RuntimeError(f"Se esperaban >=9 checkpoints en {CKPT_DIR}, encontrados: {len(ckpt_files)}")

    # Usar 0M + 20M, 40M, 60M, 80M, 100M, 120M, 140M, 160M, 180M + 200M (sólido ganador)
    snapshots = [{"label": "0M", "steps_m": 0, "path": None, "is_hero": False}]
    for p in ckpt_files:
        steps_val = int(p.stem.split("_")[-1])
        m_val = round(steps_val / 1e6)
        if m_val < 200:
            snapshots.append({"label": f"{m_val}M", "steps_m": m_val, "path": p, "is_hero": False})
    snapshots.append({
        "label": "200M",
        "steps_m": 200,
        "path": BASE_16 / "resultados_a100_200M_RMA_stack4" / "politica_sac_v1_rma_stack4.npz",
        "is_hero": True,
    })

    n_snap = len(snapshots)
    cmap = plt.get_cmap("plasma")
    norm = Normalize(vmin=0, vmax=200)

    for i, sn in enumerate(snapshots):
        frac = i / max(1, n_snap - 2)  # 0.0 -> 1.0 para los 10 fantasmas
        rgb = cmap(sn["steps_m"] / 200.0)[:3]
        if sn["is_hero"]:
            sn["ghost_rgba"] = None
            sn["plot_color"] = "#C8102E"  # Rojo INACAP sólido para el ganador 200M
        else:
            # Opacidad sutil (0.14 -> 0.28) para que los 10 fantasmas se distingan sin empastarse
            alpha = 0.14 + 0.14 * frac
            sn["ghost_rgba"] = np.array([rgb[0], rgb[1], rgb[2], alpha], dtype=np.float32)
            sn["plot_color"] = rgb

    envs = []
    ctrls = []
    for sn in snapshots:
        e = ScaraReachEnvV2(ReachConfigV2(tolerance_m=0.003, domain_randomization=False))
        e.reset(seed=42, options={"start_q": [0.0, 0.0, 0.08], "goal_xyz": waypoints[0]})
        e.model.body_mass[e.muneca_bid] = e.nom_muneca_mass + payload_kg
        mujoco.mj_setConst(e.model, e.data)
        mujoco.mj_forward(e.model, e.data)
        envs.append(e)
        if sn["path"] is None:
            c = UntrainedInitPolicy(seed=42)
        else:
            c = PoliticaSacMjxNumpy(str(sn["path"]))
        c.reset_history()
        ctrls.append(c)

    hero_env = envs[-1]
    marker_bid = hero_env.model.body("objetivo_trayectoria").id
    marker_gids = set(
        gid for gid in range(hero_env.model.ngeom) if hero_env.model.geom_bodyid[gid] == marker_bid
    )

    # Aumentar maxgeom del renderer si hiciera falta (11 robots * ~35 geoms ~= 385 << 10000 default)
    renderer = mujoco.Renderer(hero_env.model, height=480, width=620)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [-0.21, 0.05, 0.15]
    cam.distance = 0.78
    cam.azimuth = 128
    cam.elevation = -26

    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    opt.geomgroup[3] = 0
    opt.sitegroup[:] = 1
    opt.sitegroup[5] = 0
    pert = mujoco.MjvPerturb()

    mj_frames = []
    frame_meta = []
    err_hist = [[] for _ in snapshots]
    wp_finals = [[] for _ in snapshots]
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
            for si, (e, c) in enumerate(zip(envs, ctrls)):
                e.done = False
                act, _ = c.predict(e._obs(), deterministic=True)
                _, _, _, _, info = e.step(act)
                err_hist[si].append(info["distance_m"] * 1000.0)
            t_hist.append(step_global * hero_env.dt)

            if s % 3 == 0:
                # 1) Escena base con el ganador 200M sólido + entorno + objetivo
                renderer.update_scene(hero_env.data, camera=cam, scene_option=opt)

                # 2) Agregar los 10 fantasmas (0M, 20M, 40M, ..., 180M)
                for si in range(n_snap - 1):
                    g_env = envs[si]
                    rgba = snapshots[si]["ghost_rgba"]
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
                            geom.rgba[3] = 0.0
                        else:
                            geom.rgba[:] = rgba

                mj_frames.append(renderer.render().copy())
                frame_meta.append((wi + 1, len(t_hist) - 1))
            step_global += 1

        for si in range(n_snap):
            wp_finals[si].append(err_hist[si][-1])

    renderer.close()
    for e in envs:
        e.close()

    t_arr = np.array(t_hist)
    e_arrs = [np.array(h) for h in err_hist]

    for si, sn in enumerate(snapshots):
        print(
            f"  {sn['label']:>4s} pasos -> finales={np.round(wp_finals[si], 2)} mm | prom={np.mean(wp_finals[si]):.2f} mm",
            flush=True,
        )

    # Componer GIF final
    frames_out = []
    fig = plt.figure(figsize=(11.4, 5.2), facecolor="white")
    gs = fig.add_gridspec(1, 3, width_ratios=[1.42, 1.0, 0.06], wspace=0.14, left=0.025, right=0.94, top=0.87, bottom=0.12)
    ax_3d = fig.add_subplot(gs[0, 0])
    ax_err = fig.add_subplot(gs[0, 1])
    ax_cb = fig.add_subplot(gs[0, 2])

    sm = ScalarMappable(cmap=cmap, norm=norm)
    sm.set_array([])
    cbar = fig.colorbar(sm, cax=ax_cb)
    cbar.set_label("Progreso del entrenamiento [M pasos]", fontsize=8.2, fontweight="bold")
    cbar.set_ticks([0, 40, 80, 120, 160, 200])
    cbar.set_ticklabels(["0M", "40M", "80M", "120M", "160M", "200M"])

    for fi in range(len(mj_frames)):
        wi, idx = frame_meta[fi]
        ax_3d.clear(); ax_err.clear()

        ax_3d.imshow(mj_frames[fi])
        ax_3d.axis("off")
        ax_3d.set_title(
            f"MuJoCo 3D · 11 Clones Simultáneos (0M → 200M) · Meta #{wi}/3 · t = {t_arr[idx]:.1f} s",
            fontsize=9.3, fontweight="bold", color="#111111",
        )

        for si, sn in enumerate(snapshots):
            if sn["is_hero"]:
                ax_err.plot(
                    t_arr[:idx+1], e_arrs[si][:idx+1],
                    color="#C8102E", lw=2.5, zorder=10,
                    label=f"200M Sólido (prom {np.mean(wp_finals[si]):.2f} mm)",
                )
            else:
                lbl = f"0M sin entrenar (prom {np.mean(wp_finals[si]):.0f} mm)" if si == 0 else (
                    f"20M–180M fantasmas (9 checkpoints)" if si == 1 else None
                )
                ax_err.plot(
                    t_arr[:idx+1], e_arrs[si][:idx+1],
                    color=sn["plot_color"], lw=1.15 if si > 0 else 1.4,
                    alpha=0.72 if si > 0 else 0.85,
                    ls="--" if si == 0 else "-",
                    label=lbl,
                )

        ax_err.axhline(3.0, color="#0F766E", ls=":", lw=1.3, label="Tolerancia 3,0 mm")
        for b in range(1, len(waypoints)):
            ax_err.axvline(b * steps_per_wp * 0.04, color="#CBD5E1", ls=":", lw=0.9)
        ax_err.set_xlim(0, t_arr[-1] + 0.15)
        ax_err.set_ylim(0, 50.0)
        ax_err.set_xlabel("Tiempo simulado [s] (carga útil 0,80 kg)", fontsize=8.5)
        ax_err.set_ylabel("Error 3D [mm]", fontsize=8.5, fontweight="bold")
        ax_err.grid(True, alpha=0.3)
        ax_err.legend(loc="upper right", fontsize=7.3, frameon=True)
        ax_err.set_title(
            f"Convergencia del Mismo Entrenamiento · 200M actual: {e_arrs[-1][idx]:.2f} mm",
            fontsize=8.8, fontweight="bold",
        )

        fig.suptitle(
            "SCARA DM-HC V1 — 1 Solo Entrenamiento (A100 RMA Stack-4) · 11 Fantasmas (0M → 200M pasos)",
            fontsize=10.8, fontweight="bold", y=0.96,
        )
        frames_out.append(fig_to_pil(fig))

    plt.close(fig)
    out_gif = OUT_DIR / "anim_05_un_entrenamiento_11_fantasmas.gif"
    frames_out[0].save(out_gif, save_all=True, append_images=frames_out[1:], duration=85, loop=0, optimize=True)
    print(f"SAVED: {out_gif} ({len(frames_out)} frames, {out_gif.stat().st_size/1024:.0f} KB)", flush=True)


if __name__ == "__main__":
    render_single_run_many_ghosts()
