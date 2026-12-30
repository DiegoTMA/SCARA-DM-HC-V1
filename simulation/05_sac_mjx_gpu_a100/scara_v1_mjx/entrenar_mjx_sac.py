"""
Entrenamiento SAC 100 % en GPU usando MuJoCo MJX + Brax SAC (1.024 entornos paralelos).
Satura los CUDA cores de NVIDIA L4 / A100 / T4 y exporta al finalizar:
  - politica_sac_v1_mjx.npz (pesos puros NumPy para ROS 2 / Windows sin JAX)
  - metricas_mjx.jsonl (curva completa de entrenamiento)
  - resumen_mjx.json (tiempos, velocidad pasos/s y métricas finales)
"""
import argparse
import functools
import json
import os
import time
from pathlib import Path
os.environ.setdefault("XLA_PYTHON_CLIENT_PREALLOCATE", "false")
import jax
if not hasattr(jax.core, "get_opaque_trace_state") and hasattr(jax, "extend"):
    jax.core.get_opaque_trace_state = jax.extend.core.get_opaque_trace_state
import numpy as np
from brax.training.agents.sac import train as sac_train
from brax.training.agents.sac import networks as sac_networks
from scara_mjx_env import ScaraV1MjxEnv


def _extract_dense_layers(params_tree):
    """Recorre recursivamente el PyTree de Flax/Brax del actor y extrae pares (kernel, bias) ordenados."""
    layers = []

    def _walk(node, prefix=""):
        if isinstance(node, dict):
            if "kernel" in node and "bias" in node:
                layers.append((prefix, np.asarray(node["kernel"]), np.asarray(node["bias"])))
            else:
                for k in sorted(node.keys()):
                    _walk(node[k], f"{prefix}/{k}" if prefix else str(k))

    _walk(params_tree)
    # Ordenar por nombre de capa (hidden_0, hidden_1, ..., hidden_N)
    layers.sort(key=lambda item: item[0])
    return layers


def export_actor_to_npz(params, out_path: Path):
    normalizer_params, policy_params = params
    arrays = {}
    # Normalizer (RunningStatisticsState tiene .mean y .std)
    if hasattr(normalizer_params, "mean") and hasattr(normalizer_params, "std"):
        arrays["use_norm"] = np.array(True)
        arrays["obs_mean"] = np.asarray(normalizer_params.mean, dtype=np.float32)
        arrays["obs_std"] = np.asarray(normalizer_params.std, dtype=np.float32)
    else:
        arrays["use_norm"] = np.array(False)

    layers = _extract_dense_layers(policy_params)
    assert len(layers) >= 2, f"No se pudieron extraer capas del actor: keys={list(policy_params.keys())}"
    for idx, (name, W, b) in enumerate(layers):
        arrays[f"W_{idx}"] = W.astype(np.float32)
        arrays[f"b_{idx}"] = b.astype(np.float32)
        print(f"  Exported layer {idx} ({name}): W{W.shape}, b{b.shape}", flush=True)
    np.savez(str(out_path), **arrays)
    print(f"ACTOR_EXPORTED: {out_path} ({out_path.stat().st_size/1024:.1f} KB)", flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--pasos-totales", type=int, default=20_000_000)
    p.add_argument("--num-envs", type=int, default=4096)
    p.add_argument("--batch-size", type=int, default=2048)
    p.add_argument("--grad-updates", type=int, default=32)
    p.add_argument("--hidden-size", type=int, default=512)
    p.add_argument("--num-evals", type=int, default=25)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--salida", type=Path, required=True)
    args = p.parse_args()

    out_dir = args.salida.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    print("JAX backend:", jax.default_backend(), "| devices:", jax.devices(), flush=True)
    env = ScaraV1MjxEnv()
    eval_env = ScaraV1MjxEnv()

    network_factory = functools.partial(
        sac_networks.make_sac_networks,
        hidden_layer_sizes=(args.hidden_size, args.hidden_size),
        q_network_layer_norm=True,
    )

    t0 = time.perf_counter()
    history = []

    def progress_fn(num_steps, metrics):
        dt = time.perf_counter() - t0
        sps = num_steps / max(dt, 1e-6)
        rec = {"steps": int(num_steps), "wall_s": round(dt, 1), "steps_per_s": round(sps, 1)}
        for k, v in metrics.items():
            try:
                rec[k] = float(v)
            except Exception:
                pass
        history.append(rec)
        with (out_dir / "metricas_mjx.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps(rec) + "\n")
        rew = rec.get("eval/episode_reward", float("nan"))
        dist = rec.get("eval/episode_distance_mm", float("nan"))
        sr = rec.get("eval/episode_is_success", float("nan")) * 100.0
        col = rec.get("eval/episode_collision", float("nan"))
        print(
            f"[{num_steps:>9,}/{args.pasos_totales:,}] {sps:8.0f} steps/s | {dt:5.1f}s | "
            f"rew={rew:7.1f} | SR={sr:5.1f}% | dist={dist:6.2f}mm | col={col:.3f}",
            flush=True,
        )

    print(
        f"Iniciando Brax SAC 100% GPU: steps={args.pasos_totales:,} | num_envs={args.num_envs} | "
        f"batch={args.batch_size} | grad_updates={args.grad_updates} (compilación XLA inicial ~30-60s)...",
        flush=True,
    )

    make_inference_fn, params, final_metrics = sac_train.train(
        environment=env,
        eval_env=eval_env,
        num_timesteps=args.pasos_totales,
        num_evals=args.num_evals,
        reward_scaling=1.0,
        episode_length=400,
        normalize_observations=True,
        action_repeat=1,
        discounting=0.98,
        learning_rate=3e-4,
        num_envs=args.num_envs,
        batch_size=args.batch_size,
        grad_updates_per_step=args.grad_updates,
        max_replay_size=1_000_000,
        min_replay_size=8_192,
        seed=args.seed,
        network_factory=network_factory,
        progress_fn=progress_fn,
    )

    total_s = time.perf_counter() - t0
    export_actor_to_npz(params, out_dir / "politica_sac_v1_mjx.npz")

    summary = {
        "backend": str(jax.default_backend()),
        "devices": [str(d) for d in jax.devices()],
        "total_steps": args.pasos_totales,
        "num_envs": args.num_envs,
        "wall_s": round(total_s, 1),
        "avg_steps_per_s": round(args.pasos_totales / max(total_s, 1e-6), 1),
        "final_metrics": {k: float(v) for k, v in final_metrics.items() if np.ndim(v) == 0},
    }
    (out_dir / "resumen_mjx.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\n=== ENTRENAMIENTO MJX GPU COMPLETADO ===", flush=True)
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
