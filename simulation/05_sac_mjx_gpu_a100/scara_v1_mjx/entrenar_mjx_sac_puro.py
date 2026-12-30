"""
Entrenador SAC 100 % GPU en JAX puro + Optax + MuJoCo MJX (Edición A100-80GB ULTRA).
Mejoras sobre 20M baseline:
  - Cosine Learning Rate Decay (3e-4 -> 1e-5) para convergencia fina sin oscilación
  - Replay Buffer de 5.000.000 transiciones residente en VRAM (A100-80GB)
  - Embudo de recompensa triple-escala (exp(-5d), exp(-40d), exp(-120d)) + tolerancia 3 mm
  - Red profunda [512, 512, 256] + batch 2048 × 48 grad_updates en Tensor Cores
  - Ruido suave de observación en entrenamiento (robustez sim-to-real)
  - Evaluación paralela de 512 episodios en GPU (<1s) con SR@3mm, SR@5mm, dist media y P95
  - Checkpoints periódicos + mejor política exportada continuamente a Google Drive (.npz NumPy puro)
"""
import argparse
import json
import os
import time
from pathlib import Path
from typing import NamedTuple

os.environ.setdefault("XLA_PYTHON_CLIENT_PREALLOCATE", "false")
import jax
import jax.numpy as jnp
import optax
import mujoco
from mujoco import mjx
import numpy as np

HERE = Path(__file__).resolve().parent


class EnvState(NamedTuple):
    mjx_data: mjx.Data
    command: jax.Array
    command_vel: jax.Array
    goal: jax.Array
    prev_action: jax.Array
    prev_tcp: jax.Array
    held: jax.Array
    step_count: jax.Array
    closest_dist: jax.Array
    obs: jax.Array


class ScaraV1MjxPure:
    def __init__(self, xml_path: Path | None = None, control_substeps: int = 20, max_steps: int = 400, tolerance_m: float = 0.003):
        xml_file = xml_path if xml_path is not None else (HERE / "scara_v1_mjx.xml")
        self.mj_model = mujoco.MjModel.from_xml_path(str(xml_file))
        self.mjx_model = mjx.put_model(self.mj_model)
        self.control_substeps = int(control_substeps)
        self.max_steps = int(max_steps)
        self.tolerance_m = float(tolerance_m)
        self.dt = float(self.mj_model.opt.timestep) * self.control_substeps
        self.required_hold = max(1, round(0.20 / self.dt))
        self.max_success_speed = 0.02

        jnames = ("joint_1", "joint_2", "joint_z")
        anames = ("hombro_objetivo_rad", "codo_objetivo_rad", "z_objetivo_m")
        self.qids = jnp.array([self.mj_model.jnt_qposadr[self.mj_model.joint(n).id] for n in jnames])
        self.vids = jnp.array([self.mj_model.jnt_dofadr[self.mj_model.joint(n).id] for n in jnames])
        self.jids = jnp.array([self.mj_model.joint(n).id for n in jnames])
        self.aids = jnp.array([self.mj_model.actuator(n).id for n in anames])
        self.site_id = int(self.mj_model.site("tcp_propuesto").id)

        deg2rad = jnp.pi / 180.0
        scale = jnp.array([deg2rad, deg2rad, 1.0], dtype=jnp.float32)
        self.low = jnp.array([-90.0, -170.0, 0.0], dtype=jnp.float32) * scale
        self.high = jnp.array([90.0, 170.0, 0.177], dtype=jnp.float32) * scale
        self.sample_low = jnp.array([-90.0, -165.0, 0.010], dtype=jnp.float32) * scale
        self.sample_high = jnp.array([90.0, 165.0, 0.170], dtype=jnp.float32) * scale
        self.rate = jnp.array([100.0, 100.0, 0.020], dtype=jnp.float32) * scale
        self.max_accel = jnp.array([100.0, 100.0, 0.015], dtype=jnp.float32) * scale
        self.mid = 0.5 * (self.low + self.high)
        self.span = 0.5 * (self.high - self.low)

        bias2 = jnp.array(self.mj_model.actuator_biasprm[:, 2], dtype=jnp.float32)[self.aids]
        gain0 = jnp.array(self.mj_model.actuator_gainprm[:, 0], dtype=jnp.float32)[self.aids]
        self.ratios = -bias2 / gain0
        self.ctrl_low = jnp.array(self.mj_model.actuator_ctrlrange[:, 0], dtype=jnp.float32)[self.aids]
        self.ctrl_high = jnp.array(self.mj_model.actuator_ctrlrange[:, 1], dtype=jnp.float32)[self.aids]
        self.jnt_low = jnp.array(self.mj_model.jnt_range[:, 0], dtype=jnp.float32)[self.jids]
        self.jnt_high = jnp.array(self.mj_model.jnt_range[:, 1], dtype=jnp.float32)[self.jids]

        self.base_data = mjx.make_data(self.mjx_model)
        self.fracs = jnp.arange(1, self.control_substeps + 1, dtype=jnp.float32) / float(self.control_substeps)

    def _has_col(self, d: mjx.Data):
        contact = d._impl.contact if hasattr(d, "_impl") and hasattr(d._impl, "contact") else d.contact
        if contact.dist.size == 0:
            return jnp.array(False)
        return jnp.any(contact.dist < -1e-4)

    def _fk_free(self, q_ord: jax.Array):
        d = self.base_data.replace(qpos=self.base_data.qpos.at[self.qids].set(q_ord))
        d = mjx.forward(self.mjx_model, d)
        return d.site_xpos[self.site_id], ~self._has_col(d)

    def _sample_free(self, rng: jax.Array):
        qs = jax.random.uniform(rng, shape=(6, 3), minval=self.sample_low, maxval=self.sample_high)
        tcps, frees = jax.vmap(self._fk_free)(qs)
        any_free = jnp.any(frees)
        idx = jnp.argmax(frees.astype(jnp.int32))
        q_safe = jnp.array([0.0, 0.0, 0.08], dtype=jnp.float32)
        tcp_safe, _ = self._fk_free(q_safe)
        return jnp.where(any_free, qs[idx], q_safe), jnp.where(any_free, tcps[idx], tcp_safe)

    def _make_obs(self, d: mjx.Data, command, goal, prev_action):
        q = d.qpos[self.qids]
        qd = d.qvel[self.vids]
        tcp = d.site_xpos[self.site_id]
        in_rad = (jnp.linalg.norm(goal - tcp) <= self.tolerance_m).astype(jnp.float32)
        return jnp.concatenate([
            (q - self.mid) / self.span,
            qd / self.rate,
            (command - self.mid) / self.span,
            tcp / 0.4,
            goal / 0.4,
            (goal - tcp) / 0.1,
            prev_action,
            jnp.array([in_rad], dtype=jnp.float32),
        ]).astype(jnp.float32)

    def reset_one(self, rng: jax.Array) -> EnvState:
        r1, r2 = jax.random.split(rng)
        q_start, _ = self._sample_free(r1)
        _, goal_xyz = self._sample_free(r2)
        d = self.base_data.replace(
            qpos=self.base_data.qpos.at[self.qids].set(q_start),
            ctrl=self.base_data.ctrl.at[self.aids].set(q_start),
        )
        d = mjx.forward(self.mjx_model, d)
        tcp = d.site_xpos[self.site_id]
        init_dist = jnp.linalg.norm(goal_xyz - tcp)
        prev_a = jnp.zeros(3, dtype=jnp.float32)
        obs = self._make_obs(d, q_start, goal_xyz, prev_a)
        return EnvState(
            mjx_data=d,
            command=q_start,
            command_vel=jnp.zeros(3, dtype=jnp.float32),
            goal=goal_xyz,
            prev_action=prev_a,
            prev_tcp=tcp,
            held=jnp.array(0, dtype=jnp.int32),
            step_count=jnp.array(0, dtype=jnp.int32),
            closest_dist=init_dist,
            obs=obs,
        )

    def step_one(self, st: EnvState, action: jax.Array, reset_rng: jax.Array):
        action = jnp.clip(action, -1.0, 1.0)
        desired_vel = action * self.rate
        max_dv = self.max_accel * self.dt
        lim_vel = jnp.clip(desired_vel, st.command_vel - max_dv, st.command_vel + max_dv)
        new_cmd = jnp.clip(st.command + lim_vel * self.dt, self.low, self.high)
        vel = (new_cmd - st.command) / self.dt

        def sub_fn(carry, frac):
            d, col_any = carry
            ref = st.command + frac * (new_cmd - st.command)
            u = jnp.clip(ref + self.ratios * vel, self.ctrl_low, self.ctrl_high)
            d = mjx.step(self.mjx_model, d.replace(ctrl=d.ctrl.at[self.aids].set(u)))
            return (d, col_any | self._has_col(d)), None

        (d_next, col), _ = jax.lax.scan(sub_fn, (st.mjx_data, jnp.array(False)), self.fracs)

        tcp = d_next.site_xpos[self.site_id]
        dist = jnp.linalg.norm(st.goal - tcp)
        tcp_speed = jnp.linalg.norm(tcp - st.prev_tcp) / self.dt
        in_goal = (dist <= self.tolerance_m) & (tcp_speed <= self.max_success_speed) & (~col)
        held = jnp.where(in_goal, st.held + 1, jnp.array(0, dtype=jnp.int32))
        sc = st.step_count + 1
        closest = jnp.minimum(st.closest_dist, dist)

        q = d_next.qpos[self.qids]
        viol = jnp.any(q < self.jnt_low - 1e-4) | jnp.any(q > self.jnt_high + 1e-4)
        success = (held >= self.required_hold) & (~viol) & (~col)

        # Embudo triple-escala: largo (5) + medio (40) + sub-milimétrico (120)
        suavidad = jnp.mean((action - st.prev_action) ** 2)
        r_dist = (
            0.55 * jnp.exp(-5.0 * dist)
            + 0.30 * jnp.exp(-40.0 * dist)
            + 0.15 * jnp.exp(-120.0 * dist)
        )
        reward = r_dist - 0.10 * suavidad + jnp.where(success, 100.0, 0.0) - jnp.where(viol | col, 25.0, 0.0)

        terminated = success | viol | col
        truncated = (sc >= self.max_steps) & (~terminated)
        done = terminated | truncated

        next_obs_raw = self._make_obs(d_next, new_cmd, st.goal, action)
        next_st_raw = EnvState(d_next, new_cmd, vel, st.goal, action, tcp, held, sc, closest, next_obs_raw)
        reset_st = self.reset_one(reset_rng)
        next_st = jax.tree_util.tree_map(lambda a, b: jnp.where(done, a, b), reset_st, next_st_raw)
        info = (dist, closest, success, col, viol, truncated, sc)
        return next_st, next_obs_raw, reward, terminated.astype(jnp.float32), done, info


def init_mlp(rng, dims):
    params = []
    for i in range(len(dims) - 1):
        rng, k = jax.random.split(rng)
        fan_in, fan_out = dims[i], dims[i + 1]
        scale = jnp.sqrt(2.0 / fan_in) if i < len(dims) - 2 else 0.01
        W = jax.random.normal(k, (fan_in, fan_out), dtype=jnp.float32) * scale
        b = jnp.zeros((fan_out,), dtype=jnp.float32)
        params.append((W, b))
    return params


def apply_mlp(params, x):
    for W, b in params[:-1]:
        x = jax.nn.relu(x @ W + b)
    W, b = params[-1]
    return x @ W + b


def sample_action(actor_params, obs, rng, deterministic=False):
    out = apply_mlp(actor_params, obs)
    mean, log_std = jnp.split(out, 2, axis=-1)
    log_std = jnp.clip(log_std, -5.0, 2.0)
    if deterministic:
        return jnp.tanh(mean), jnp.zeros(obs.shape[:-1], dtype=jnp.float32)
    std = jnp.exp(log_std)
    eps = jax.random.normal(rng, mean.shape, dtype=jnp.float32)
    u = mean + std * eps
    a = jnp.tanh(u)
    log_prob = -0.5 * (((u - mean) / (std + 1e-8)) ** 2 + 2.0 * log_std + jnp.log(2.0 * jnp.pi))
    log_prob = log_prob - jnp.log(jnp.maximum(1.0 - a * a, 1e-6))
    return a, jnp.sum(log_prob, axis=-1)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--pasos-totales", type=int, default=200_000_000)
    p.add_argument("--num-envs", type=int, default=4096)
    p.add_argument("--batch-size", type=int, default=2048)
    p.add_argument("--grad-updates", type=int, default=48)
    p.add_argument("--hidden-dims", type=str, default="512,512,256")
    p.add_argument("--buffer-size", type=int, default=5_000_000)
    p.add_argument("--tol-mm", type=float, default=3.0)
    p.add_argument("--obs-noise", type=float, default=0.002)
    p.add_argument("--gamma", type=float, default=0.98)
    p.add_argument("--lr", type=float, default=3e-4)
    p.add_argument("--lr-end", type=float, default=1e-5)
    p.add_argument("--eval-every", type=int, default=2_000_000)
    p.add_argument("--save-every", type=int, default=20_000_000)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--salida", type=Path, required=True)
    args = p.parse_args()

    out_dir = args.salida.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "checkpoints").mkdir(exist_ok=True)
    h_dims = [int(x.strip()) for x in args.hidden_dims.split(",") if x.strip()]

    total_iters = max(1, args.pasos_totales // args.num_envs)
    total_grad_steps = total_iters * args.grad_updates

    print(
        f"JAX={jax.__version__} | Backend={jax.default_backend()} | Devices={jax.devices()}\n"
        f"Config A100-ULTRA: steps={args.pasos_totales:,} | envs={args.num_envs} | MLP={h_dims} | "
        f"batch={args.batch_size} | grad_updates={args.grad_updates} | buf={args.buffer_size:,} | "
        f"tol={args.tol_mm}mm | LR={args.lr}->{args.lr_end} (cosine) | obs_noise={args.obs_noise}",
        flush=True,
    )

    env = ScaraV1MjxPure(tolerance_m=args.tol_mm / 1000.0)
    obs_dim, act_dim = 22, 3
    rng = jax.random.PRNGKey(args.seed)
    rng, k_act, k_q1, k_q2, k_env = jax.random.split(rng, 5)

    actor_params = init_mlp(k_act, [obs_dim, *h_dims, act_dim * 2])
    q1_params = init_mlp(k_q1, [obs_dim + act_dim, *h_dims, 1])
    q2_params = init_mlp(k_q2, [obs_dim + act_dim, *h_dims, 1])
    q1_target = jax.tree_util.tree_map(jnp.copy, q1_params)
    q2_target = jax.tree_util.tree_map(jnp.copy, q2_params)
    log_alpha = jnp.array(jnp.log(0.2), dtype=jnp.float32)
    target_entropy = -float(act_dim)

    lr_sched = optax.cosine_decay_schedule(
        init_value=args.lr,
        decay_steps=total_grad_steps,
        alpha=args.lr_end / max(args.lr, 1e-12),
    )
    actor_opt = optax.chain(optax.clip_by_global_norm(5.0), optax.adam(lr_sched))
    q_opt = optax.chain(optax.clip_by_global_norm(5.0), optax.adam(lr_sched))
    alpha_opt = optax.adam(args.lr)
    actor_opt_st = actor_opt.init(actor_params)
    q1_opt_st = q_opt.init(q1_params)
    q2_opt_st = q_opt.init(q2_params)
    alpha_opt_st = alpha_opt.init(log_alpha)

    B = args.buffer_size
    buf_obs = jnp.zeros((B, obs_dim), dtype=jnp.float32)
    buf_act = jnp.zeros((B, act_dim), dtype=jnp.float32)
    buf_rew = jnp.zeros((B,), dtype=jnp.float32)
    buf_nobs = jnp.zeros((B, obs_dim), dtype=jnp.float32)
    buf_term = jnp.zeros((B,), dtype=jnp.float32)
    buf_ptr = jnp.array(0, dtype=jnp.int32)
    buf_size = jnp.array(0, dtype=jnp.int32)

    vmap_reset = jax.jit(jax.vmap(env.reset_one))
    vmap_step = jax.vmap(env.step_one)
    noise_std = float(args.obs_noise)

    @jax.jit
    def collect_step(env_st, actor_p, rng_key, b_obs, b_act, b_rew, b_nobs, b_term, ptr, size, random_act):
        r_act, r_rst, r_noi = jax.random.split(rng_key, 3)
        obs_in = env_st.obs + jax.random.normal(r_noi, env_st.obs.shape, dtype=jnp.float32) * noise_std
        a_pi, _ = sample_action(actor_p, obs_in, r_act, deterministic=False)
        a_rand = jax.random.uniform(r_act, (args.num_envs, act_dim), minval=-1.0, maxval=1.0)
        act = jnp.where(random_act, a_rand, a_pi)
        rst_keys = jax.random.split(r_rst, args.num_envs)
        next_st, next_obs_raw, rew, term, _done, _info = vmap_step(env_st, act, rst_keys)

        idxs = (ptr + jnp.arange(args.num_envs, dtype=jnp.int32)) % B
        b_obs = b_obs.at[idxs].set(env_st.obs)
        b_act = b_act.at[idxs].set(act)
        b_rew = b_rew.at[idxs].set(rew)
        b_nobs = b_nobs.at[idxs].set(next_obs_raw)
        b_term = b_term.at[idxs].set(term)
        ptr = (ptr + args.num_envs) % B
        size = jnp.minimum(size + args.num_envs, B)
        return next_st, b_obs, b_act, b_rew, b_nobs, b_term, ptr, size

    gamma = float(args.gamma)
    tau = 0.005

    @jax.jit
    def sac_updates(actor_p, q1_p, q2_p, q1_t, q2_t, l_alpha, a_ost, q1_ost, q2_ost, al_ost,
                    b_obs, b_act, b_rew, b_nobs, b_term, size, rng_key):
        def one_update(carry, k):
            ap, q1p, q2p, q1t, q2t, la, aos, q1os, q2os, alos = carry
            k_idx, k_na, k_pa = jax.random.split(k, 3)
            idxs = jax.random.randint(k_idx, (args.batch_size,), 0, size)
            o, a, r, no, tm = b_obs[idxs], b_act[idxs], b_rew[idxs], b_nobs[idxs], b_term[idxs]
            alpha = jnp.exp(la)

            na, nlogp = sample_action(ap, no, k_na, deterministic=False)
            no_na = jnp.concatenate([no, na], axis=-1)
            tq = jnp.minimum(apply_mlp(q1t, no_na).squeeze(-1), apply_mlp(q2t, no_na).squeeze(-1)) - alpha * nlogp
            y = jax.lax.stop_gradient(r + gamma * (1.0 - tm) * tq)

            oa = jnp.concatenate([o, a], axis=-1)
            def q_loss_fn(qp):
                pred = apply_mlp(qp, oa).squeeze(-1)
                return jnp.mean((pred - y) ** 2)

            q1_g = jax.grad(q_loss_fn)(q1p)
            q2_g = jax.grad(q_loss_fn)(q2p)
            u1, q1os = q_opt.update(q1_g, q1os)
            u2, q2os = q_opt.update(q2_g, q2os)
            q1p = optax.apply_updates(q1p, u1)
            q2p = optax.apply_updates(q2p, u2)

            def actor_loss_fn(act_p):
                pa, logp = sample_action(act_p, o, k_pa, deterministic=False)
                o_pa = jnp.concatenate([o, pa], axis=-1)
                q_min = jnp.minimum(apply_mlp(q1p, o_pa).squeeze(-1), apply_mlp(q2p, o_pa).squeeze(-1))
                return jnp.mean(alpha * logp - q_min), logp

            (_, logp_val), ag = jax.value_and_grad(actor_loss_fn, has_aux=True)(ap)
            ua, aos = actor_opt.update(ag, aos)
            ap = optax.apply_updates(ap, ua)

            def alpha_loss_fn(la_in):
                return -jnp.mean(la_in * jax.lax.stop_gradient(logp_val + target_entropy))

            alg = jax.grad(alpha_loss_fn)(la)
            ual, alos = alpha_opt.update(alg, alos)
            la = optax.apply_updates(la, ual)

            q1t = jax.tree_util.tree_map(lambda t, p_: (1.0 - tau) * t + tau * p_, q1t, q1p)
            q2t = jax.tree_util.tree_map(lambda t, p_: (1.0 - tau) * t + tau * p_, q2t, q2p)
            return (ap, q1p, q2p, q1t, q2t, la, aos, q1os, q2os, alos), None

        keys = jax.random.split(rng_key, args.grad_updates)
        init_carry = (actor_p, q1_p, q2_p, q1_t, q2_t, l_alpha, a_ost, q1_ost, q2_ost, al_ost)
        final_carry, _ = jax.lax.scan(one_update, init_carry, keys)
        return final_carry

    # Evaluación determinista paralela de 512 episodios en GPU (<1s)
    N_EVAL = 512
    eval_keys = jax.random.split(jax.random.PRNGKey(200000), N_EVAL)

    @jax.jit
    def eval_gpu(actor_p):
        st0 = jax.vmap(env.reset_one)(eval_keys)
        dummy_r = jax.random.split(jax.random.PRNGKey(999), N_EVAL)

        def eval_step(carry, _):
            st, active, ep_ret, ep_succ, ep_col, ep_dist, ep_close, ep_steps = carry
            a, _ = sample_action(actor_p, st.obs, eval_keys[0], deterministic=True)
            nst, _, rew, _, done, info = vmap_step(st, a, dummy_r)
            dist, closest, succ, col, _viol, _trunc, _sc = info
            ep_ret = ep_ret + jnp.where(active, rew, 0.0)
            ep_succ = ep_succ | (active & succ)
            ep_col = ep_col | (active & col)
            ep_dist = jnp.where(active, dist, ep_dist)
            ep_close = jnp.where(active, closest, ep_close)
            ep_steps = ep_steps + active.astype(jnp.int32)
            active = active & (~done)
            return (nst, active, ep_ret, ep_succ, ep_col, ep_dist, ep_close, ep_steps), None

        init_c = (
            st0,
            jnp.ones(N_EVAL, dtype=jnp.bool_),
            jnp.zeros(N_EVAL, dtype=jnp.float32),
            jnp.zeros(N_EVAL, dtype=jnp.bool_),
            jnp.zeros(N_EVAL, dtype=jnp.bool_),
            jnp.ones(N_EVAL, dtype=jnp.float32),
            jnp.ones(N_EVAL, dtype=jnp.float32),
            jnp.zeros(N_EVAL, dtype=jnp.int32),
        )
        (_, _, ep_ret, ep_succ, ep_col, ep_dist, ep_close, ep_steps), _ = jax.lax.scan(eval_step, init_c, None, length=400)
        sr_tol = jnp.mean(ep_succ.astype(jnp.float32))
        sr_5mm = jnp.mean((ep_dist <= 0.005) & (~ep_col))
        p95_mm = jnp.percentile(ep_dist * 1000.0, 95.0)
        hack = jnp.sum((ep_close <= env.tolerance_m) & (~ep_succ))
        return (
            sr_tol,
            sr_5mm,
            jnp.mean(ep_dist) * 1000.0,
            p95_mm,
            jnp.mean(ep_steps.astype(jnp.float32)),
            jnp.mean(ep_ret),
            jnp.sum(ep_col.astype(jnp.int32)),
            hack,
        )

    def save_actor_npz(ap, path: Path):
        arrays = {"use_norm": np.array(False)}
        for idx, (W, b) in enumerate(ap):
            arrays[f"W_{idx}"] = np.asarray(W, dtype=np.float32)
            arrays[f"b_{idx}"] = np.asarray(b, dtype=np.float32)
        np.savez(str(path), **arrays)

    t_start = time.perf_counter()
    env_state = vmap_reset(jax.random.split(k_env, args.num_envs))
    jax.block_until_ready(env_state.obs)
    print(f"Entornos inicializados ({args.num_envs} envs) en {time.perf_counter()-t_start:.1f}s. Compilando XLA...", flush=True)

    total_steps = 0
    grad_count = 0
    next_eval = args.eval_every
    next_save = args.save_every
    best_rank = (-1.0, -float("inf"))
    t_train = time.perf_counter()
    warmup_steps = max(32768, args.num_envs * 8)

    while total_steps < args.pasos_totales:
        rng, k_col, k_upd = jax.random.split(rng, 3)
        is_rand = jnp.array(total_steps < warmup_steps)
        env_state, buf_obs, buf_act, buf_rew, buf_nobs, buf_term, buf_ptr, buf_size = collect_step(
            env_state, actor_params, k_col, buf_obs, buf_act, buf_rew, buf_nobs, buf_term, buf_ptr, buf_size, is_rand
        )
        total_steps += args.num_envs

        if total_steps >= warmup_steps:
            (actor_params, q1_params, q2_params, q1_target, q2_target, log_alpha,
             actor_opt_st, q1_opt_st, q2_opt_st, alpha_opt_st) = sac_updates(
                actor_params, q1_params, q2_params, q1_target, q2_target, log_alpha,
                actor_opt_st, q1_opt_st, q2_opt_st, alpha_opt_st,
                buf_obs, buf_act, buf_rew, buf_nobs, buf_term, buf_size, k_upd,
            )
            grad_count += args.grad_updates

        if total_steps >= next_eval or total_steps >= args.pasos_totales:
            next_eval += args.eval_every
            sr_tol, sr_5, d_mm, p95_mm, st_m, ret_m, cols, hacks = [float(x) for x in eval_gpu(actor_params)]
            dt = time.perf_counter() - t_train
            sps = total_steps / max(dt, 1e-6)
            eta_m = (args.pasos_totales - total_steps) / max(sps, 1e-6) / 60.0
            cur_lr = float(lr_sched(grad_count))
            rec = {
                "steps": int(total_steps),
                "wall_s": round(dt, 1),
                "steps_per_s": round(sps, 1),
                "eval_episodes": N_EVAL,
                "tol_mm": args.tol_mm,
                "success_rate": sr_tol,
                "success_rate_5mm": sr_5,
                "mean_final_distance_mm": d_mm,
                "p95_distance_mm": p95_mm,
                "mean_steps": st_m,
                "mean_return": ret_m,
                "collisions": int(cols),
                "reached_tol_no_success": int(hacks),
                "lr": cur_lr,
                "alpha": float(jnp.exp(log_alpha)),
            }
            with (out_dir / "metricas_mjx.jsonl").open("a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")
            rank = (sr_tol, -d_mm)
            if rank > best_rank:
                best_rank = rank
                save_actor_npz(actor_params, out_dir / "politica_sac_v1_mjx.npz")
                (out_dir / "mejor_evaluacion.json").write_text(json.dumps(rec, indent=2), encoding="utf-8")
            print(
                f"[{total_steps:>11,}/{args.pasos_totales:,}] {sps:7.0f} sps | ETA {eta_m:5.1f}m | "
                f"SR@{args.tol_mm:.0f}mm={sr_tol*100:5.1f}% | SR@5mm={sr_5*100:5.1f}% | "
                f"dist={d_mm:5.2f}mm (P95={p95_mm:5.2f}) | st={st_m:5.1f} | col={int(cols):2d}/512 | hack={int(hacks):2d} | lr={cur_lr:.1e}",
                flush=True,
            )

        if total_steps >= next_save:
            next_save += args.save_every
            save_actor_npz(actor_params, out_dir / "checkpoints" / f"actor_{total_steps:010d}.npz")

    save_actor_npz(actor_params, out_dir / "politica_final_mjx.npz")
    dt_tot = time.perf_counter() - t_train
    summary = {
        "total_steps": total_steps,
        "wall_s": round(dt_tot, 1),
        "avg_steps_per_s": round(total_steps / max(dt_tot, 1e-6), 1),
        "best_success_rate_tol": best_rank[0],
        "best_distance_mm": -best_rank[1],
        "tol_mm": args.tol_mm,
    }
    (out_dir / "resumen_mjx.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\n=== COMPLETADO A100-80GB ULTRA 200M ===", json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
