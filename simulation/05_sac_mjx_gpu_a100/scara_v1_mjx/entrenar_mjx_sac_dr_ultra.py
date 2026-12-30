"""
Entrenador SAC 100 % GPU Adaptativo con Domain Randomization Completo (A100-80GB).
Aleatoriza simultáneamente 4.096 variantes físicas distintas del SCARA V1 en VRAM
+ velocidades/aceleraciones nuevas en cada episodio:
  - Masas estructurales: ±20 % (fluctuaciones de impresión 3D / materiales)
  - Carga útil en muñeca: 0,0 a 1,2 kg (vacío hasta +50 % sobre nominal V1)
  - Longitudes de eslabones L1 y L2: ±8 % (±14 mm) + offset TCP ±5 mm
  - Aceleraciones máximas: ±35 % | Velocidades máximas: ±25 % (re-muestreadas en cada reset)
  - Amortiguación/fricción: ±40 % | Ganancias PD y compensación Z: ±15 %
  - Ruido de observación: 0,004 (robustez sim-to-real)
Evalúa en paralelo (512 episodios GPU) tanto en planta NOMINAL como en planta DR ALEATORIZADA.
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


class EnvStateDR(NamedTuple):
    mjx_data: mjx.Data
    command: jax.Array
    command_vel: jax.Array
    goal: jax.Array
    prev_action: jax.Array
    prev_tcp: jax.Array
    held: jax.Array
    step_count: jax.Array
    closest_dist: jax.Array
    ep_rate: jax.Array
    ep_accel: jax.Array
    obs: jax.Array


class ScaraV1MjxDR:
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
        self.bid_carro = int(self.mj_model.body("carro_z").id)
        self.bid_b1 = int(self.mj_model.body("brazo_1").id)
        self.bid_b2 = int(self.mj_model.body("brazo_2").id)
        self.bid_muneca = int(self.mj_model.body("muneca").id)

        deg2rad = jnp.pi / 180.0
        scale = jnp.array([deg2rad, deg2rad, 1.0], dtype=jnp.float32)
        self.low = jnp.array([-90.0, -170.0, 0.0], dtype=jnp.float32) * scale
        self.high = jnp.array([90.0, 170.0, 0.177], dtype=jnp.float32) * scale
        self.sample_low = jnp.array([-90.0, -165.0, 0.010], dtype=jnp.float32) * scale
        self.sample_high = jnp.array([90.0, 165.0, 0.170], dtype=jnp.float32) * scale
        self.nom_rate = jnp.array([100.0, 100.0, 0.020], dtype=jnp.float32) * scale
        self.nom_accel = jnp.array([100.0, 100.0, 0.015], dtype=jnp.float32) * scale
        self.mid = 0.5 * (self.low + self.high)
        self.span = 0.5 * (self.high - self.low)

        self.ctrl_low = jnp.array(self.mj_model.actuator_ctrlrange[:, 0], dtype=jnp.float32)[self.aids]
        self.ctrl_high = jnp.array(self.mj_model.actuator_ctrlrange[:, 1], dtype=jnp.float32)[self.aids]
        self.jnt_low = jnp.array(self.mj_model.jnt_range[:, 0], dtype=jnp.float32)[self.jids]
        self.jnt_high = jnp.array(self.mj_model.jnt_range[:, 1], dtype=jnp.float32)[self.jids]

        self.base_data = mjx.make_data(self.mjx_model)
        self.fracs = jnp.arange(1, self.control_substeps + 1, dtype=jnp.float32) / float(self.control_substeps)

    def make_randomized_models(self, rng: jax.Array, n_models: int):
        """Genera N variantes físicas distintas de mjx_model (masas, carga 0-1.2kg, longitudes ±8%, damping ±40%, PD ±15%)."""
        k_m, k_pay, k_l1, k_l2, k_tcp, k_dmp, k_pd, k_zb = jax.random.split(rng, 8)
        m0 = self.mjx_model

        # 1. Masas estructurales ±20% + carga útil en muñeca [0.0, 1.2 kg]
        mass_scale = jax.random.uniform(k_m, (n_models, m0.body_mass.shape[0]), minval=0.80, maxval=1.20)
        body_mass = m0.body_mass[None, :] * mass_scale
        payload = jax.random.uniform(k_pay, (n_models,), minval=0.0, maxval=1.20)
        body_mass = body_mass.at[:, self.bid_muneca].set(m0.body_mass[self.bid_muneca] + payload)
        # Escalar inercias proporcionalmente a la masa estructural + pequeña inercia de carga en muñeca
        body_inertia = m0.body_inertia[None, :, :] * mass_scale[:, :, None]
        body_inertia = body_inertia.at[:, self.bid_muneca, :].set(
            m0.body_inertia[self.bid_muneca][None, :] + payload[:, None] * jnp.array([[0.0008, 0.0008, 0.0005]])
        )

        # 2. Longitudes de eslabones L1 (pos x de brazo_2) y L2 (pos x de muneca) ±8% + offset TCP ±5 mm
        l1_s = jax.random.uniform(k_l1, (n_models,), minval=0.92, maxval=1.08)
        l2_s = jax.random.uniform(k_l2, (n_models,), minval=0.92, maxval=1.08)
        body_pos = jnp.broadcast_to(m0.body_pos[None, :, :], (n_models,) + m0.body_pos.shape).copy()
        body_pos = body_pos.at[:, self.bid_b2, 0].set(m0.body_pos[self.bid_b2, 0] * l1_s)
        body_pos = body_pos.at[:, self.bid_muneca, 0].set(m0.body_pos[self.bid_muneca, 0] * l2_s)

        site_pos = jnp.broadcast_to(m0.site_pos[None, :, :], (n_models,) + m0.site_pos.shape).copy()
        tcp_jit = jax.random.uniform(k_tcp, (n_models, 3), minval=-0.005, maxval=0.005)
        site_pos = site_pos.at[:, self.site_id, :].set(m0.site_pos[self.site_id][None, :] + tcp_jit)

        # 3. Amortiguación/fricción ±40%
        dmp_s = jax.random.uniform(k_dmp, (n_models, m0.dof_damping.shape[0]), minval=0.60, maxval=1.40)
        dof_damping = m0.dof_damping[None, :] * dmp_s

        # 4. Ganancias PD ±15% + deriva en compensación gravitacional Z (sin compensar completamente la carga extra!)
        pd_s = jax.random.uniform(k_pd, (n_models, m0.actuator_gainprm.shape[0]), minval=0.85, maxval=1.15)
        gainprm = jnp.broadcast_to(m0.actuator_gainprm[None, :, :], (n_models,) + m0.actuator_gainprm.shape).copy()
        gainprm = gainprm.at[:, :, 0].set(m0.actuator_gainprm[None, :, 0] * pd_s)
        biasprm = jnp.broadcast_to(m0.actuator_biasprm[None, :, :], (n_models,) + m0.actuator_biasprm.shape).copy()
        biasprm = biasprm.at[:, :, 1].set(m0.actuator_biasprm[None, :, 1] * pd_s)
        biasprm = biasprm.at[:, :, 2].set(m0.actuator_biasprm[None, :, 2] * pd_s)
        zb_s = jax.random.uniform(k_zb, (n_models,), minval=0.90, maxval=1.10)
        # Compensación Z con deriva ±10% (el agente debe compensar la carga extra de 0-1.2 kg!)
        biasprm = biasprm.at[:, self.aids[2], 0].set(m0.actuator_biasprm[self.aids[2], 0] * zb_s)

        batched_model = m0.replace(
            body_mass=body_mass,
            body_inertia=body_inertia,
            body_pos=body_pos,
            site_pos=site_pos,
            dof_damping=dof_damping,
            actuator_gainprm=gainprm,
            actuator_biasprm=biasprm,
        )
        # in_axes: 0 solo en los campos aleatorizados, None en el resto
        in_axes = jax.tree_util.tree_map(lambda _: None, m0)
        in_axes = in_axes.replace(
            body_mass=0,
            body_inertia=0,
            body_pos=0,
            site_pos=0,
            dof_damping=0,
            actuator_gainprm=0,
            actuator_biasprm=0,
        )
        return batched_model, in_axes

    def _has_col(self, d: mjx.Data):
        contact = d._impl.contact if hasattr(d, "_impl") and hasattr(d._impl, "contact") else d.contact
        if contact.dist.size == 0:
            return jnp.array(False)
        return jnp.any(contact.dist < -1e-4)

    def _fk_free(self, m: mjx.Model, q_ord: jax.Array):
        d = self.base_data.replace(qpos=self.base_data.qpos.at[self.qids].set(q_ord))
        d = mjx.forward(m, d)
        return d.site_xpos[self.site_id], ~self._has_col(d)

    def _sample_free(self, m: mjx.Model, rng: jax.Array):
        qs = jax.random.uniform(rng, shape=(6, 3), minval=self.sample_low, maxval=self.sample_high)
        tcps, frees = jax.vmap(lambda q: self._fk_free(m, q))(qs)
        any_free = jnp.any(frees)
        idx = jnp.argmax(frees.astype(jnp.int32))
        q_safe = jnp.array([0.0, 0.0, 0.08], dtype=jnp.float32)
        tcp_safe, _ = self._fk_free(m, q_safe)
        return jnp.where(any_free, qs[idx], q_safe), jnp.where(any_free, tcps[idx], tcp_safe)

    def _make_obs(self, d: mjx.Data, command, goal, prev_action):
        q = d.qpos[self.qids]
        qd = d.qvel[self.vids]
        tcp = d.site_xpos[self.site_id]
        in_rad = (jnp.linalg.norm(goal - tcp) <= self.tolerance_m).astype(jnp.float32)
        return jnp.concatenate([
            (q - self.mid) / self.span,
            qd / self.nom_rate,
            (command - self.mid) / self.span,
            tcp / 0.4,
            goal / 0.4,
            (goal - tcp) / 0.1,
            prev_action,
            jnp.array([in_rad], dtype=jnp.float32),
        ]).astype(jnp.float32)

    def reset_one(self, m: mjx.Model, rng: jax.Array, randomize_kin: bool = True) -> EnvStateDR:
        r1, r2, r3, r4 = jax.random.split(rng, 4)
        q_start, _ = self._sample_free(m, r1)
        _, goal_xyz = self._sample_free(m, r2)
        d = self.base_data.replace(
            qpos=self.base_data.qpos.at[self.qids].set(q_start),
            ctrl=self.base_data.ctrl.at[self.aids].set(q_start),
        )
        d = mjx.forward(m, d)
        tcp = d.site_xpos[self.site_id]
        init_dist = jnp.linalg.norm(goal_xyz - tcp)
        prev_a = jnp.zeros(3, dtype=jnp.float32)
        if randomize_kin:
            ep_rate = self.nom_rate * jax.random.uniform(r3, (3,), minval=0.75, maxval=1.25)
            ep_accel = self.nom_accel * jax.random.uniform(r4, (3,), minval=0.65, maxval=1.35)
        else:
            ep_rate = self.nom_rate
            ep_accel = self.nom_accel
        obs = self._make_obs(d, q_start, goal_xyz, prev_a)
        return EnvStateDR(
            mjx_data=d,
            command=q_start,
            command_vel=jnp.zeros(3, dtype=jnp.float32),
            goal=goal_xyz,
            prev_action=prev_a,
            prev_tcp=tcp,
            held=jnp.array(0, dtype=jnp.int32),
            step_count=jnp.array(0, dtype=jnp.int32),
            closest_dist=init_dist,
            ep_rate=ep_rate,
            ep_accel=ep_accel,
            obs=obs,
        )

    def step_one(self, m: mjx.Model, st: EnvStateDR, action: jax.Array, reset_rng: jax.Array, randomize_kin: bool = True):
        action = jnp.clip(action, -1.0, 1.0)
        desired_vel = action * st.ep_rate
        max_dv = st.ep_accel * self.dt
        lim_vel = jnp.clip(desired_vel, st.command_vel - max_dv, st.command_vel + max_dv)
        new_cmd = jnp.clip(st.command + lim_vel * self.dt, self.low, self.high)
        vel = (new_cmd - st.command) / self.dt

        ratios = -m.actuator_biasprm[self.aids, 2] / m.actuator_gainprm[self.aids, 0]

        def sub_fn(carry, frac):
            d, col_any = carry
            ref = st.command + frac * (new_cmd - st.command)
            u = jnp.clip(ref + ratios * vel, self.ctrl_low, self.ctrl_high)
            d = mjx.step(m, d.replace(ctrl=d.ctrl.at[self.aids].set(u)))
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

        suavidad = jnp.mean((action - st.prev_action) ** 2)
        r_dist = 0.55 * jnp.exp(-5.0 * dist) + 0.30 * jnp.exp(-40.0 * dist) + 0.15 * jnp.exp(-120.0 * dist)
        reward = r_dist - 0.10 * suavidad + jnp.where(success, 100.0, 0.0) - jnp.where(viol | col, 25.0, 0.0)

        terminated = success | viol | col
        truncated = (sc >= self.max_steps) & (~terminated)
        done = terminated | truncated

        next_obs_raw = self._make_obs(d_next, new_cmd, st.goal, action)
        next_st_raw = EnvStateDR(d_next, new_cmd, vel, st.goal, action, tcp, held, sc, closest, st.ep_rate, st.ep_accel, next_obs_raw)
        reset_st = self.reset_one(m, reset_rng, randomize_kin=randomize_kin)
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
    p.add_argument("--obs-noise", type=float, default=0.004)
    p.add_argument("--gamma", type=float, default=0.98)
    p.add_argument("--lr", type=float, default=3e-4)
    p.add_argument("--lr-end", type=float, default=1e-5)
    p.add_argument("--eval-every", type=int, default=2_000_000)
    p.add_argument("--save-every", type=int, default=20_000_000)
    p.add_argument("--seed", type=int, default=77)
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
        f"Config A100-DR-ADAPTATIVO: steps={args.pasos_totales:,} | envs={args.num_envs} variantes fisicas | "
        f"MLP={h_dims} | batch={args.batch_size} | grad_updates={args.grad_updates} | buf={args.buffer_size:,} | "
        f"tol={args.tol_mm}mm | DR: masa ±20%, carga 0-1.2kg, L1/L2 ±8%, accel ±35%, vel ±25%, damp ±40%, PD ±15%",
        flush=True,
    )

    env = ScaraV1MjxDR(tolerance_m=args.tol_mm / 1000.0)
    obs_dim, act_dim = 22, 3
    rng = jax.random.PRNGKey(args.seed)
    rng, k_act, k_q1, k_q2, k_env, k_drm, k_evdr = jax.random.split(rng, 7)

    # 4.096 modelos físicos distintos en VRAM + 512 modelos de evaluación DR inéditos
    train_models, model_in_axes = env.make_randomized_models(k_drm, args.num_envs)
    eval_dr_models, eval_in_axes = env.make_randomized_models(k_evdr, 512)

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

    vmap_reset_dr = jax.jit(jax.vmap(lambda m, r: env.reset_one(m, r, True), in_axes=(model_in_axes, 0)))
    vmap_step_dr = jax.vmap(lambda m, s, a, r: env.step_one(m, s, a, r, True), in_axes=(model_in_axes, 0, 0, 0))
    noise_std = float(args.obs_noise)

    @jax.jit
    def collect_step(models, env_st, actor_p, rng_key, b_obs, b_act, b_rew, b_nobs, b_term, ptr, size, random_act):
        r_act, r_rst, r_noi = jax.random.split(rng_key, 3)
        obs_in = env_st.obs + jax.random.normal(r_noi, env_st.obs.shape, dtype=jnp.float32) * noise_std
        a_pi, _ = sample_action(actor_p, obs_in, r_act, deterministic=False)
        a_rand = jax.random.uniform(r_act, (args.num_envs, act_dim), minval=-1.0, maxval=1.0)
        act = jnp.where(random_act, a_rand, a_pi)
        rst_keys = jax.random.split(r_rst, args.num_envs)
        next_st, next_obs_raw, rew, term, _done, _info = vmap_step_dr(models, env_st, act, rst_keys)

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

    # Evaluación dual en GPU: 512 episodios en planta NOMINAL + 512 episodios en 512 robots DR INÉDITOS
    N_EVAL = 512
    eval_keys_nom = jax.random.split(jax.random.PRNGKey(300000), N_EVAL)
    eval_keys_dr = jax.random.split(jax.random.PRNGKey(400000), N_EVAL)
    vmap_step_nom = jax.vmap(lambda s, a, r: env.step_one(env.mjx_model, s, a, r, False))
    vmap_step_evdr = jax.vmap(lambda m, s, a, r: env.step_one(m, s, a, r, True), in_axes=(eval_in_axes, 0, 0, 0))

    @jax.jit
    def eval_nom_gpu(actor_p):
        st0 = jax.vmap(lambda r: env.reset_one(env.mjx_model, r, False))(eval_keys_nom)
        dummy_r = jax.random.split(jax.random.PRNGKey(999), N_EVAL)

        def step_f(carry, _):
            st, active, ep_succ, ep_col, ep_dist = carry
            a, _ = sample_action(actor_p, st.obs, eval_keys_nom[0], deterministic=True)
            nst, _, _, _, done, info = vmap_step_nom(st, a, dummy_r)
            dist, _, succ, col, _, _, _ = info
            ep_succ = ep_succ | (active & succ)
            ep_col = ep_col | (active & col)
            ep_dist = jnp.where(active, dist, ep_dist)
            return (nst, active & (~done), ep_succ, ep_col, ep_dist), None

        (_, _, ep_succ, ep_col, ep_dist), _ = jax.lax.scan(
            step_f,
            (st0, jnp.ones(N_EVAL, bool), jnp.zeros(N_EVAL, bool), jnp.zeros(N_EVAL, bool), jnp.ones(N_EVAL, jnp.float32)),
            None, length=400,
        )
        return jnp.mean(ep_succ.astype(jnp.float32)), jnp.mean(ep_dist) * 1000.0, jnp.sum(ep_col.astype(jnp.int32))

    @jax.jit
    def eval_dr_gpu(actor_p, ev_models):
        st0 = jax.vmap(lambda m, r: env.reset_one(m, r, True), in_axes=(eval_in_axes, 0))(ev_models, eval_keys_dr)
        dummy_r = jax.random.split(jax.random.PRNGKey(888), N_EVAL)

        def step_f(carry, _):
            st, active, ep_succ, ep_col, ep_dist, ep_steps = carry
            a, _ = sample_action(actor_p, st.obs, eval_keys_dr[0], deterministic=True)
            nst, _, _, _, done, info = vmap_step_evdr(ev_models, st, a, dummy_r)
            dist, _, succ, col, _, _, _ = info
            ep_succ = ep_succ | (active & succ)
            ep_col = ep_col | (active & col)
            ep_dist = jnp.where(active, dist, ep_dist)
            ep_steps = ep_steps + active.astype(jnp.int32)
            return (nst, active & (~done), ep_succ, ep_col, ep_dist, ep_steps), None

        (_, _, ep_succ, ep_col, ep_dist, ep_steps), _ = jax.lax.scan(
            step_f,
            (st0, jnp.ones(N_EVAL, bool), jnp.zeros(N_EVAL, bool), jnp.zeros(N_EVAL, bool), jnp.ones(N_EVAL, jnp.float32), jnp.zeros(N_EVAL, jnp.int32)),
            None, length=400,
        )
        sr_3 = jnp.mean(ep_succ.astype(jnp.float32))
        sr_5 = jnp.mean((ep_dist <= 0.005) & (~ep_col))
        p95 = jnp.percentile(ep_dist * 1000.0, 95.0)
        return sr_3, sr_5, jnp.mean(ep_dist) * 1000.0, p95, jnp.mean(ep_steps.astype(jnp.float32)), jnp.sum(ep_col.astype(jnp.int32))

    def save_actor_npz(ap, path: Path):
        arrays = {"use_norm": np.array(False)}
        for idx, (W, b) in enumerate(ap):
            arrays[f"W_{idx}"] = np.asarray(W, dtype=np.float32)
            arrays[f"b_{idx}"] = np.asarray(b, dtype=np.float32)
        np.savez(str(path), **arrays)

    t_start = time.perf_counter()
    env_state = vmap_reset_dr(train_models, jax.random.split(k_env, args.num_envs))
    jax.block_until_ready(env_state.obs)
    print(f"4.096 variantes fisicas DR inicializadas en {time.perf_counter()-t_start:.1f}s. Compilando XLA...", flush=True)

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
            train_models, env_state, actor_params, k_col, buf_obs, buf_act, buf_rew, buf_nobs, buf_term, buf_ptr, buf_size, is_rand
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
            nom_sr, nom_d, nom_c = [float(x) for x in eval_nom_gpu(actor_params)]
            dr_sr3, dr_sr5, dr_d, dr_p95, dr_st, dr_c = [float(x) for x in eval_dr_gpu(actor_params, eval_dr_models)]
            dt = time.perf_counter() - t_train
            sps = total_steps / max(dt, 1e-6)
            eta_m = (args.pasos_totales - total_steps) / max(sps, 1e-6) / 60.0
            cur_lr = float(lr_sched(grad_count))
            rec = {
                "steps": int(total_steps),
                "wall_s": round(dt, 1),
                "steps_per_s": round(sps, 1),
                "nom_sr_3mm": nom_sr,
                "nom_dist_mm": nom_d,
                "nom_col": int(nom_c),
                "dr_sr_3mm": dr_sr3,
                "dr_sr_5mm": dr_sr5,
                "dr_dist_mm": dr_d,
                "dr_p95_mm": dr_p95,
                "dr_steps": dr_st,
                "dr_col": int(dr_c),
                "lr": cur_lr,
                "alpha": float(jnp.exp(log_alpha)),
            }
            with (out_dir / "metricas_dr.jsonl").open("a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")
            rank = (dr_sr3, -dr_d)
            if rank > best_rank:
                best_rank = rank
                save_actor_npz(actor_params, out_dir / "politica_sac_v1_dr_adaptativa.npz")
                (out_dir / "mejor_evaluacion_dr.json").write_text(json.dumps(rec, indent=2), encoding="utf-8")
            print(
                f"[{total_steps:>11,}/{args.pasos_totales:,}] {sps:7.0f} sps | ETA {eta_m:5.1f}m | "
                f"DR@3mm={dr_sr3*100:5.1f}% DR@5mm={dr_sr5*100:5.1f}% d={dr_d:5.2f}mm(P95={dr_p95:5.2f}) col={int(dr_c):2d} | "
                f"NOM@3mm={nom_sr*100:5.1f}% d={nom_d:5.2f}mm | lr={cur_lr:.1e}",
                flush=True,
            )

        if total_steps >= next_save:
            next_save += args.save_every
            save_actor_npz(actor_params, out_dir / "checkpoints" / f"actor_dr_{total_steps:010d}.npz")

    save_actor_npz(actor_params, out_dir / "politica_final_dr.npz")
    dt_tot = time.perf_counter() - t_train
    summary = {
        "total_steps": total_steps,
        "wall_s": round(dt_tot, 1),
        "avg_steps_per_s": round(total_steps / max(dt_tot, 1e-6), 1),
        "best_dr_sr_3mm": best_rank[0],
        "best_dr_dist_mm": -best_rank[1],
    }
    (out_dir / "resumen_dr.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\n=== COMPLETADO A100 DR ADAPTATIVO 200M ===", json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
