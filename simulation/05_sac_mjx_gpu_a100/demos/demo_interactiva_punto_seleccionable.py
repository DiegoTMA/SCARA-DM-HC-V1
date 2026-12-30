"""
Demo Interactiva SCARA DM-HC V1 — Políticas SAC A100-80GB en MuJoCo 3D.
Permite:
  - Hacer clic directamente en el mapa XY del espacio de trabajo para elegir cualquier meta (x, y)
  - Ajustar la altura Z objetivo (mm) con slider
  - Cambiar en vivo entre los 3 modelos A100:
      1) A100 Nominal Ultra (100% SR, 1.36 mm)
      2) A100 DR Adaptativo (99% nom / 96% DR)
      3) A100 RMA Stack-4 (98% DR extremo hasta 1.2 kg, 2.08 mm)
  - Variar la carga útil en la muñeca (0.0 a 1.2 kg) en tiempo real
  - Botón "Trazar Círculo" para seguir una trayectoria circular continua

Ejecución rápida:
  uv run --with mujoco --with gymnasium --with numpy python demo_interactiva_punto_seleccionable.py
"""
import math
import pathlib
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk
import mujoco
from mujoco import viewer
import numpy as np

BASE_16 = pathlib.Path(__file__).resolve().parent.parent
V2_DIR = BASE_16.parent / "04_sac_v2_collisions_dr" / "scara_sac_v2"
MJX_DIR = BASE_16 / "scara_v1_mjx"
sys.path.insert(0, str(V2_DIR))
sys.path.insert(0, str(MJX_DIR))

from scara_env_v2 import ScaraReachEnvV2, ReachConfigV2
from inferencia_sac_v1_mjx import PoliticaSacMjxNumpy

MODELS = {
    "A100 RMA Stack-4 (PD+SAC · 98% DR 1.2kg)": BASE_16 / "resultados_a100_200M_RMA_stack4" / "politica_sac_v1_rma_stack4.npz",
    "A100 Nominal Ultra (PD+SAC · 100% · 1.36mm)": BASE_16 / "resultados_a100_200M_ultra" / "politica_sac_v1_mjx.npz",
    "A100 DR Adaptativo (PD+SAC · 99% nom / 96% DR)": BASE_16 / "resultados_a100_200M_DR_adaptativo" / "politica_sac_v1_dr_adaptativa.npz",
    "Solo PD (sin SAC — IK directa, sin compensación)": None,
}


class SoloPDController:
    """Controlador baseline Solo PD: resuelve IK cinemática nominal y comanda q_cmd -> q_ik sin compensación SAC."""
    def __init__(self, env: ScaraReachEnvV2):
        self.env = env
        self._last_goal = None
        self._q_ik = np.zeros(3)
        self._jac = np.zeros((3, env.model.nv))

    def reset_history(self):
        self._last_goal = None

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
        # Perfil trapezoidal con frenado exacto (cero sobrepaso artificial en el baseline PD)
        v_brake = np.sqrt(2.0 * 0.90 * self.env.max_accel * np.abs(err_q))
        v_mag = np.minimum(np.abs(err_q) / self.env.dt, v_brake)
        desired_vel = np.clip(np.sign(err_q) * v_mag, -self.env.rate, self.env.rate)
        act = np.clip(desired_vel / self.env.rate, -1.0, 1.0).astype(np.float32)
        return act, None


class SharedState:
    def __init__(self):
        self.lock = threading.Lock()
        self.running = True
        # Punto inicial alcanzable seguro en el espacio de trabajo de V1
        self.goal_xyz = np.array([-0.32, 0.14, 0.12], dtype=np.float64)
        self.payload_kg = 0.0
        self.circle_mode = False
        self.circle_t = 0.0
        self.model_key = list(MODELS.keys())[0]
        self.model_dirty = False
        self.tcp_xyz = np.array([-0.46, 0.05, 0.05], dtype=np.float64)
        self.dist_mm = 0.0
        self.collision = False


def sim_loop(state: SharedState):
    env = ScaraReachEnvV2(ReachConfigV2(tolerance_m=0.003, domain_randomization=False))
    obs, _ = env.reset(seed=42, options={"start_q": [0.0, 0.0, 0.08], "goal_xyz": state.goal_xyz})
    def make_controller(key):
        path = MODELS[key]
        if path is None:
            return SoloPDController(env)
        p = PoliticaSacMjxNumpy(str(path))
        p.reset_history()
        return p

    pol = make_controller(state.model_key)
    cur_payload = 0.0

    with viewer.launch_passive(env.model, env.data) as v:
        v.cam.lookat[:] = [-0.18, 0.05, 0.18]
        v.cam.distance = 0.85
        v.cam.azimuth = 125
        v.cam.elevation = -28
        v.opt.geomgroup[3] = 0  # Ocultar cápsulas de colisión (presionar '3' en visor para verlas)

        while v.is_running() and state.running:
            t0 = time.perf_counter()
            with state.lock:
                if state.model_dirty:
                    pol = make_controller(state.model_key)
                    state.model_dirty = False
                if abs(state.payload_kg - cur_payload) > 1e-4:
                    cur_payload = state.payload_kg
                    env.model.body_mass[env.muneca_bid] = env.nom_muneca_mass + cur_payload
                    mujoco.mj_setConst(env.model, env.data)
                if state.circle_mode:
                    state.circle_t += env.dt
                    ang = state.circle_t * 0.75
                    cx, cy, r = -0.28, 0.05, 0.09
                    state.goal_xyz[0] = cx + r * math.cos(ang)
                    state.goal_xyz[1] = cy + r * math.sin(ang)
                goal = state.goal_xyz.copy()

            # Actualizar meta en vivo sin reiniciar el episodio
            env.goal = goal
            env.data.mocap_pos[env.marker] = goal
            env.done = False
            env.steps = 0
            obs = env._obs()

            act, _ = pol.predict(obs, deterministic=True)
            obs, _, _, _, info = env.step(act)
            tcp = env.data.site_xpos[env.site].copy()

            with state.lock:
                state.tcp_xyz = tcp
                state.dist_mm = info["distance_m"] * 1000.0
                state.collision = bool(info["self_collision"])

            v.sync()
            sleep_s = env.dt - (time.perf_counter() - t0)
            if sleep_s > 0:
                time.sleep(sleep_s)

    state.running = False
    env.close()


def launch_ui(state: SharedState):
    root = tk.Tk()
    root.title("SCARA DM-HC V1 — Demo Interactiva SAC A100")
    root.geometry("460x620")
    root.resizable(False, False)

    # Selector de modelo
    tk.Label(root, text="Política SAC (A100-80GB):", font=("Segoe UI", 9, "bold")).pack(anchor="w", padx=12, pady=(10, 2))
    model_var = tk.StringVar(value=state.model_key)
    cb = ttk.Combobox(root, textvariable=model_var, values=list(MODELS.keys()), state="readonly", width=54)
    cb.pack(padx=12, pady=(0, 8))

    def on_model_change(_evt=None):
        with state.lock:
            state.model_key = model_var.get()
            state.model_dirty = True

    cb.bind("<<ComboboxSelected>>", on_model_change)

    # Canvas XY interactivo (centro J1 = (-0.0882, 0.0492), radio máx ~0.36m)
    tk.Label(root, text="Haz clic o arrastra en el plano XY para mover el objetivo:", font=("Segoe UI", 9, "bold")).pack(anchor="w", padx=12)
    W, H = 420, 340
    canvas = tk.Canvas(root, width=W, height=H, bg="#F8FAFC", highlightthickness=1, highlightbackground="#CBD5E1")
    canvas.pack(padx=12, pady=4)

    # Mapeo mundo (m) <-> canvas (px): X in [-0.52, 0.25], Y in [-0.32, 0.42]
    XMIN, XMAX = -0.50, 0.16
    YMIN, YMAX = -0.32, 0.42

    def w2c(x, y):
        px = (x - XMIN) / (XMAX - XMIN) * W
        py = H - (y - YMIN) / (YMAX - YMIN) * H
        return px, py

    def c2w(px, py):
        x = XMIN + (px / W) * (XMAX - XMIN)
        y = YMIN + ((H - py) / H) * (YMAX - YMIN)
        return x, y

    # Dibujar envolvente y pilar central
    j1x, j1y = -0.0882, 0.0492
    for r_m, dash, col in [(0.36, (4, 3), "#94A3B8"), (0.10, (3, 3), "#CBD5E1")]:
        x0, y0 = w2c(j1x - r_m, j1y + r_m)
        x1, y1 = w2c(j1x + r_m, j1y - r_m)
        canvas.create_oval(x0, y0, x1, y1, outline=col, dash=dash, width=1.5)
    # Pilar central (col_pilar: x=0.000, y=0.0492, r=0.052)
    px0, py0 = w2c(0.0 - 0.052, 0.0492 + 0.052)
    px1, py1 = w2c(0.0 + 0.052, 0.0492 - 0.052)
    canvas.create_oval(px0, py0, px1, py1, fill="#FCA5A5", outline="#B91C1C", width=1.5)
    canvas.create_text(*w2c(0.0, 0.0492), text="Pilar", font=("Segoe UI", 7, "bold"), fill="#7F1D1D")
    # Eje J1
    jx, jy = w2c(j1x, j1y)
    canvas.create_oval(jx - 4, jy - 4, jx + 4, jy + 4, fill="#1E293B")

    goal_dot = canvas.create_oval(0, 0, 0, 0, fill="#06B6D4", outline="#0E7490", width=2)
    tcp_dot = canvas.create_oval(0, 0, 0, 0, fill="#DC2626", outline="#7F1D1D", width=1.5)

    def set_xy_from_event(evt):
        x, y = c2w(evt.x, evt.y)
        # Limitar al disco alcanzable alrededor de J1
        dx, dy = x - j1x, y - j1y
        rad = math.hypot(dx, dy)
        if rad > 0.355:
            x, y = j1x + dx / rad * 0.355, j1y + dy / rad * 0.355
        elif rad < 0.095:
            x, y = j1x + dx / max(rad, 1e-6) * 0.095, j1y + dy / max(rad, 1e-6) * 0.095
        with state.lock:
            state.circle_mode = False
            state.goal_xyz[0] = x
            state.goal_xyz[1] = y

    canvas.bind("<Button-1>", set_xy_from_event)
    canvas.bind("<B1-Motion>", set_xy_from_event)

    # Sliders Z y Carga útil
    frm = tk.Frame(root)
    frm.pack(fill="x", padx=12, pady=4)

    tk.Label(frm, text="Altura Z objetivo (mm):").grid(row=0, column=0, sticky="w")
    z_var = tk.DoubleVar(value=120.0)
    z_lbl = tk.Label(frm, text="120 mm", width=8, anchor="e")
    z_lbl.grid(row=0, column=2)

    def on_z(_val):
        zv = z_var.get()
        z_lbl.config(text=f"{zv:.0f} mm")
        with state.lock:
            state.goal_xyz[2] = zv / 1000.0

    ttk.Scale(frm, from_=55.0, to=225.0, variable=z_var, command=on_z, length=220).grid(row=0, column=1, padx=6)

    tk.Label(frm, text="Carga útil muñeca (kg):").grid(row=1, column=0, sticky="w", pady=(6, 0))
    p_var = tk.DoubleVar(value=0.0)
    p_lbl = tk.Label(frm, text="0.00 kg", width=8, anchor="e")
    p_lbl.grid(row=1, column=2, pady=(6, 0))

    def on_pay(_val):
        pv = p_var.get()
        p_lbl.config(text=f"{pv:.2f} kg")
        with state.lock:
            state.payload_kg = pv

    ttk.Scale(frm, from_=0.0, to=1.2, variable=p_var, command=on_pay, length=220).grid(row=1, column=1, padx=6, pady=(6, 0))

    # Botones de modos rápidos
    btn_frm = tk.Frame(root)
    btn_frm.pack(fill="x", padx=12, pady=6)

    def toggle_circle():
        with state.lock:
            state.circle_mode = not state.circle_mode
            btn_circ.config(text="Detener Círculo" if state.circle_mode else "Trazar Círculo")

    def random_goal():
        ang = np.random.uniform(-2.2, 2.2)
        rad = np.random.uniform(0.14, 0.34)
        with state.lock:
            state.circle_mode = False
            btn_circ.config(text="Trazar Círculo")
            state.goal_xyz[0] = j1x + rad * math.cos(ang)
            state.goal_xyz[1] = j1y + rad * math.sin(ang)
            z_mm = float(np.random.uniform(70.0, 210.0))
            z_var.set(z_mm); z_lbl.config(text=f"{z_mm:.0f} mm")
            state.goal_xyz[2] = z_mm / 1000.0

    btn_circ = ttk.Button(btn_frm, text="Trazar Círculo", command=toggle_circle)
    btn_circ.pack(side="left", expand=True, fill="x", padx=(0, 6))
    ttk.Button(btn_frm, text="Punto Aleatorio", command=random_goal).pack(side="left", expand=True, fill="x")

    # Telemetría en vivo
    tele = tk.Label(root, text="Iniciando...", font=("Consolas", 9), justify="left", bg="#F1F5F9", relief="solid", bd=1, padx=8, pady=6)
    tele.pack(fill="x", padx=12, pady=6)

    def refresh():
        if not state.running:
            root.destroy()
            return
        with state.lock:
            g = state.goal_xyz.copy()
            t = state.tcp_xyz.copy()
            d = state.dist_mm
            col = state.collision
            pay = state.payload_kg
        gx, gy = w2c(g[0], g[1])
        tx, ty = w2c(t[0], t[1])
        canvas.coords(goal_dot, gx - 6, gy - 6, gx + 6, gy + 6)
        canvas.coords(tcp_dot, tx - 4, ty - 4, tx + 4, ty + 4)
        status = "COLISION!" if col else ("EN META (<3mm)" if d <= 3.0 else "MOVIENDO...")
        tele.config(
            text=(
                f"Meta XYZ : ({g[0]*1000:+6.1f}, {g[1]*1000:+6.1f}, {g[2]*1000:+5.1f}) mm\n"
                f"TCP  XYZ : ({t[0]*1000:+6.1f}, {t[1]*1000:+6.1f}, {t[2]*1000:+5.1f}) mm\n"
                f"Error    : {d:6.2f} mm   | Carga: {pay:.2f} kg   | {status}"
            )
        )
        root.after(40, refresh)

    def on_close():
        state.running = False
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.after(100, refresh)
    root.mainloop()


if __name__ == "__main__":
    st = SharedState()
    th = threading.Thread(target=sim_loop, args=(st,), daemon=True)
    th.start()
    launch_ui(st)
