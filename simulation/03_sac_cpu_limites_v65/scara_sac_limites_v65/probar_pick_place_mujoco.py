"""Continuous Pick and Place simulation in MuJoCo for models trained with this folder's scara_env.py."""
import argparse
import time
from pathlib import Path
import numpy as np
import mujoco
from stable_baselines3 import SAC
from scara_env import ScaraReachEnv
from evaluar_sac import check_compatibility


def run_pick_and_place(model_path: Path, cycles: int = 3, steps_per_waypoint: int = 150, render: bool = True):
    model_path = model_path.resolve()
    check_compatibility(model_path.parent)
    env = ScaraReachEnv(render_mode="human" if render else None)
    policy = SAC.load(str(model_path), device="cpu")

    # Waypoints aligned with SR-Code-V6.5 working range (S, E in deg; Z in m)
    waypoint_specs = [
        ("1. Home (Arriba Centro)",       [0.0,   0.0, 0.120]),
        ("2. Pre-Pick (Arriba Izq)",      [45.0,  40.0, 0.120]),
        ("3. Pick (Bajar Eje Z)",         [45.0,  40.0, 0.030]),
        ("4. Post-Pick (Subir Eje Z)",    [45.0,  40.0, 0.120]),
        ("5. Pre-Place (Arriba Der)",     [-45.0, -40.0, 0.120]),
        ("6. Place (Bajar Eje Z)",        [-45.0, -40.0, 0.030]),
        ("7. Post-Place (Subir Eje Z)",   [-45.0, -40.0, 0.120]),
        ("8. Home (Fin de Ciclo)",        [0.0,   0.0, 0.120]),
    ]

    start_q = np.array([0.0, 0.0, 0.120]) * env.scale
    home_xyz = env.tcp_at_q(start_q)
    obs, _ = env.reset(seed=100000, options={"start_q": start_q, "goal_xyz": home_xyz})

    try:
        for c in range(1, cycles + 1):
            print(f"\n=== CICLO PICK & PLACE {c}/{cycles} ===", flush=True)
            for name, q_deg_m in waypoint_specs:
                target_xyz = env.tcp_at_q(np.array(q_deg_m, dtype=float) * env.scale)
                env.goal = target_xyz.copy()
                env.data.mocap_pos[env.marker] = env.goal
                env.held = 0
                env.steps = 0
                env.done = False
                mujoco.mj_forward(env.model, env.data)
                obs = env._obs()

                closest_mm = np.linalg.norm(env.goal - env.data.site_xpos[env.site]) * 1000.0
                for _ in range(steps_per_waypoint):
                    if render and env.viewer is not None and not env.viewer.is_running():
                        print("Visor cerrado por el usuario.", flush=True)
                        return
                    t0 = time.perf_counter()
                    action, _ = policy.predict(obs, deterministic=True)
                    obs, _, _, _, info = env.step(action)
                    closest_mm = min(closest_mm, info["distance_m"] * 1000.0)
                    env.done = False
                    if render:
                        time.sleep(max(0.0, env.dt - (time.perf_counter() - t0)))

                final_mm = info["distance_m"] * 1000.0
                speed_mm_s = info["tcp_speed_m_s"] * 1000.0
                print(
                    f"  {name:<28} | Dist final={final_mm:5.2f} mm (min={closest_mm:5.2f} mm) | Vel={speed_mm_s:5.1f} mm/s",
                    flush=True,
                )
    finally:
        env.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("modelo", type=Path, help="Ruta a mejor.zip o final.zip")
    p.add_argument("--ciclos", type=int, default=3)
    p.add_argument("--pasos-por-punto", type=int, default=150, help="150 pasos = 6.0 segundos por waypoint")
    p.add_argument("--sin-visor", action="store_true")
    args = p.parse_args()
    run_pick_and_place(args.modelo, args.ciclos, args.pasos_por_punto, render=not args.sin_visor)
