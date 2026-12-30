"""
Entrenamiento SAC V2 optimizado para GPU en Google Colab (red grande [512, 512, 256],
SubprocVecEnv paralelo, cosine LR schedule, 30 episodios de evaluación y guardado en Drive).
"""
import argparse
import json
import math
import os
import time
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import SubprocVecEnv, DummyVecEnv, VecMonitor
from scara_env_v2 import ScaraReachEnvV2, ReachConfigV2, env_manifest_v2


def cosine_lr_schedule(lr_start: float = 3e-4, lr_end: float = 5e-5):
    def _schedule(progress_remaining: float) -> float:
        # progress_remaining goes from 1.0 -> 0.0
        cos_val = 0.5 * (1.0 + math.cos(math.pi * (1.0 - progress_remaining)))
        return lr_end + (lr_start - lr_end) * cos_val
    return _schedule


def make_env(rank: int, seed: int, dr: bool):
    def _init():
        cfg = ReachConfigV2(domain_randomization=dr)
        env = ScaraReachEnvV2(config=cfg)
        env.reset(seed=seed + rank)
        return env
    return _init


def evaluate_policy_v2(model, episodes: int = 30, seed_start: int = 100000):
    env = ScaraReachEnvV2(config=ReachConfigV2(domain_randomization=False))
    results = []
    for i in range(episodes):
        obs, info = env.reset(seed=seed_start + i)
        init_d = info["distance_m"] * 1000.0
        closest = init_d
        ep_ret = 0.0
        steps = 0
        collided = False
        violated = False
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, rew, term, trunc, info = env.step(action)
            ep_ret += rew
            steps += 1
            d_mm = info["distance_m"] * 1000.0
            if d_mm < closest:
                closest = d_mm
            collided = collided or bool(info.get("self_collision", False))
            violated = violated or bool(info.get("joint_limit_violation", False))
            if term or trunc:
                results.append({
                    "seed": seed_start + i,
                    "initial_distance_mm": init_d,
                    "final_distance_mm": d_mm,
                    "closest_distance_mm": closest,
                    "success": bool(info["is_success"]),
                    "steps": steps,
                    "return": ep_ret,
                    "collision": collided,
                    "violation": violated,
                })
                break
    env.close()
    n = len(results)
    sr = sum(r["success"] for r in results) / n
    mean_d = sum(r["final_distance_mm"] for r in results) / n
    mean_steps = sum(r["steps"] for r in results) / n
    mean_ret = sum(r["return"] for r in results) / n
    cols = sum(r["collision"] for r in results)
    viols = sum(r["violation"] for r in results)
    hack = sum(1 for r in results if r["closest_distance_mm"] <= 5.0 and not r["success"])
    return {
        "episodes": n,
        "success_rate": sr,
        "mean_final_distance_mm": mean_d,
        "mean_steps": mean_steps,
        "mean_return": mean_ret,
        "collisions": cols,
        "violations": viols,
        "reached_5mm_no_success": hack,
        "results": results,
    }


class EvalAndCheckpointV2(BaseCallback):
    def __init__(self, out_dir: Path, eval_every: int, save_every: int, eval_episodes: int, total_steps: int):
        super().__init__()
        self.out_dir = out_dir
        self.eval_every = eval_every
        self.save_every = save_every
        self.eval_episodes = eval_episodes
        self.total_steps = total_steps
        self.next_eval = eval_every
        self.next_save = save_every
        self.best = (-1.0, -float("inf"))
        self.t0 = None

    def _on_training_start(self):
        self.t0 = time.perf_counter()

    def _on_step(self) -> bool:
        ts = self.num_timesteps
        if ts >= self.next_eval:
            self.next_eval += self.eval_every
            r = evaluate_policy_v2(self.model, episodes=self.eval_episodes)
            r["training_steps"] = ts
            dt = time.perf_counter() - self.t0
            fps = ts / max(dt, 1e-6)
            eta_min = (self.total_steps - ts) / max(fps, 1e-6) / 60.0
            with (self.out_dir / "evaluaciones.jsonl").open("a", encoding="utf-8") as f:
                f.write(json.dumps(r) + "\n")
            rank = (r["success_rate"], -r["mean_final_distance_mm"])
            if rank > self.best:
                self.best = rank
                self.model.save(self.out_dir / "mejor.zip")
                (self.out_dir / "mejor_evaluacion.json").write_text(json.dumps(r, indent=2), encoding="utf-8")
            print(
                f"[{ts:>8,}/{self.total_steps:,}] {fps:6.1f} steps/s | ETA {eta_min:5.1f}m | "
                f"SR={r['success_rate']*100:5.1f}% | dist={r['mean_final_distance_mm']:5.2f}mm | "
                f"steps={r['mean_steps']:5.1f} | ret={r['mean_return']:6.1f} | "
                f"col={r['collisions']} | hack={r['reached_5mm_no_success']}",
                flush=True,
            )
        if ts >= self.next_save:
            self.next_save += self.save_every
            ckpt = self.out_dir / "checkpoints"
            ckpt.mkdir(exist_ok=True)
            self.model.save(ckpt / f"sac_v2_{ts:08d}.zip")
            print(f"  [CKPT] guardado sac_v2_{ts:08d}.zip", flush=True)
        return True


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--pasos-totales", type=int, default=1_500_000)
    p.add_argument("--n-envs", type=int, default=max(2, min(8, os.cpu_count() or 2)))
    p.add_argument("--device", choices=["auto", "cuda", "cpu"], default="auto")
    p.add_argument("--batch-size", type=int, default=256)
    p.add_argument("--net-arch", type=str, default="256,256")
    p.add_argument("--gradient-steps", type=int, default=1)
    p.add_argument("--gamma", type=float, default=0.98)
    p.add_argument("--learning-starts", type=int, default=5000)
    p.add_argument("--dr", action="store_true", help="Activar Domain Randomization")
    p.add_argument("--evaluar-cada", type=int, default=25_000)
    p.add_argument("--guardar-cada", type=int, default=200_000)
    p.add_argument("--episodios-eval", type=int, default=30)
    p.add_argument("--semilla", type=int, default=42)
    p.add_argument("--salida", type=Path, required=True)
    args = p.parse_args()

    out_dir = args.salida.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    net_arch = [int(x.strip()) for x in args.net_arch.split(",") if x.strip()]

    dev = ("cuda" if torch.cuda.is_available() else "cpu") if args.device == "auto" else args.device
    print(f"Device: {dev} | CUDA={torch.cuda.is_available()} | n_envs={args.n_envs} | net={net_arch} | batch={args.batch_size} | gamma={args.gamma} | DR={args.dr}", flush=True)

    # DummyVecEnv evita overhead de IPC/fork en Colab 2-vCPU; SubprocVecEnv se activa con >=4 envs
    vec_cls = SubprocVecEnv if args.n_envs >= 4 else DummyVecEnv
    env = VecMonitor(vec_cls([make_env(i, args.semilla, args.dr) for i in range(args.n_envs)]), str(out_dir / "monitor.csv"))

    model = SAC(
        "MlpPolicy",
        env,
        learning_rate=cosine_lr_schedule(3e-4, 5e-5),
        buffer_size=1_000_000,
        learning_starts=args.learning_starts,
        batch_size=args.batch_size,
        tau=0.005,
        gamma=args.gamma,
        train_freq=1,
        gradient_steps=args.gradient_steps,
        ent_coef="auto",
        policy_kwargs={"net_arch": net_arch},
        device=dev,
        tensorboard_log=str(out_dir / "tensorboard"),
        verbose=0,
        seed=args.semilla,
    )

    cfg = {
        "algorithm": "SAC_V2",
        "device": str(model.device),
        "n_envs": args.n_envs,
        "net_arch": net_arch,
        "batch_size": args.batch_size,
        "gradient_steps": args.gradient_steps,
        "total_steps": args.pasos_totales,
        "environment": env_manifest_v2(),
    }
    (out_dir / "configuracion_v2.json").write_text(json.dumps(cfg, indent=2), encoding="utf-8")

    cb = EvalAndCheckpointV2(out_dir, args.evaluar_cada, args.guardar_cada, args.episodios_eval, args.pasos_totales)
    t0 = time.perf_counter()
    try:
        model.learn(total_timesteps=args.pasos_totales, callback=cb, progress_bar=False)
    finally:
        model.save(out_dir / "final.zip")
        env.close()

    final = evaluate_policy_v2(model, episodes=args.episodios_eval)
    (out_dir / "evaluacion_final.json").write_text(json.dumps(final, indent=2), encoding="utf-8")
    print(f"\n=== FIN ({(time.perf_counter()-t0)/60:.1f} min) | SR={final['success_rate']*100:.1f}% | dist={final['mean_final_distance_mm']:.2f}mm | hack={final['reached_5mm_no_success']} ===", flush=True)


if __name__ == "__main__":
    main()
