"""
Entorno SCARA DM-HC V1 100 % GPU usando MuJoCo MJX + JAX (interfaz Brax Env).
Diseñado para correr 1.024–2.048 entornos en paralelo dentro de GPU (L4 / A100 / T4)
sin transferencias CPU<->GPU por paso.

Paridad exacta con scara_env_v2.py (V2.1):
  - Observación 22-dim idéntica (orden [joint_1, joint_2, joint_z])
  - Límites de velocidad/aceleración SR-Code-V6.5 + interpolación PD feedforward en 20 substeps
  - Colisiones reales contra pilar central y suelo (dist < 0 en MJX)
  - Recompensa V2.1 anti-suicidio y anti-reward-hacking:
      0.7*exp(-5*d) + 0.3*exp(-40*d) - 0.1*smooth + 100*success - 25*(viol | col)
"""
from pathlib import Path
import jax
import jax.numpy as jnp
import mujoco
from mujoco import mjx
from brax.envs.base import Env, State

HERE = Path(__file__).resolve().parent


class ScaraV1MjxEnv(Env):
    def __init__(
        self,
        xml_path: str | Path | None = None,
        control_substeps: int = 20,
        max_steps: int = 400,
        tolerance_m: float = 0.005,
        hold_seconds: float = 0.20,
        max_success_tcp_speed_m_s: float = 0.02,
    ):
        xml_file = Path(xml_path) if xml_path is not None else (HERE / "scara_v1_mjx.xml")
        self.mj_model = mujoco.MjModel.from_xml_path(str(xml_file))
        self.mjx_model = mjx.put_model(self.mj_model)

        self.control_substeps = int(control_substeps)
        self.max_steps = int(max_steps)
        self.tolerance_m = float(tolerance_m)
        self.dt = float(self.mj_model.opt.timestep) * self.control_substeps
        self.required_hold = max(1, round(hold_seconds / self.dt))
        self.max_success_speed = float(max_success_tcp_speed_m_s)

        # Índices exactos en orden [joint_1, joint_2, joint_z]
        jnames = ("joint_1", "joint_2", "joint_z")
        anames = ("hombro_objetivo_rad", "codo_objetivo_rad", "z_objetivo_m")
        self.qids = jnp.array([self.mj_model.jnt_qposadr[self.mj_model.joint(n).id] for n in jnames])
        self.vids = jnp.array([self.mj_model.jnt_dofadr[self.mj_model.joint(n).id] for n in jnames])
        self.jids = jnp.array([self.mj_model.joint(n).id for n in jnames])
        self.aids = jnp.array([self.mj_model.actuator(n).id for n in anames])
        self.site_id = int(self.mj_model.site("tcp_propuesto").id)

        # Límites físicos y cinemáticos SR-Code-V6.5
        deg2rad = jnp.pi / 180.0
        scale = jnp.array([deg2rad, deg2rad, 1.0])
        self.low = jnp.array([-90.0, -170.0, 0.0]) * scale
        self.high = jnp.array([90.0, 170.0, 0.177]) * scale
        self.sample_low = jnp.array([-90.0, -165.0, 0.010]) * scale
        self.sample_high = jnp.array([90.0, 165.0, 0.170]) * scale
        self.rate = jnp.array([100.0, 100.0, 0.020]) * scale
        self.max_accel = jnp.array([100.0, 100.0, 0.015]) * scale
        self.mid = 0.5 * (self.low + self.high)
        self.span = 0.5 * (self.high - self.low)

        bias2 = jnp.array(self.mj_model.actuator_biasprm[:, 2])[self.aids]
        gain0 = jnp.array(self.mj_model.actuator_gainprm[:, 0])[self.aids]
        self.ratios = -bias2 / gain0
        self.ctrl_low = jnp.array(self.mj_model.actuator_ctrlrange[:, 0])[self.aids]
        self.ctrl_high = jnp.array(self.mj_model.actuator_ctrlrange[:, 1])[self.aids]
        self.jnt_low = jnp.array(self.mj_model.jnt_range[:, 0])[self.jids]
        self.jnt_high = jnp.array(self.mj_model.jnt_range[:, 1])[self.jids]

        # Constantes de recompensa V2.1
        self.smoothness_weight = 0.10
        self.success_bonus = 100.0
        self.violation_penalty = 25.0

    @property
    def observation_size(self) -> int:
        return 22

    @property
    def action_size(self) -> int:
        return 3

    @property
    def backend(self) -> str:
        return "mjx"

    def _has_collision(self, data: mjx.Data) -> jax.Array:
        if data.contact.dist.size == 0:
            return jnp.array(False)
        return jnp.any(data.contact.dist < -1e-4)

    def _fk_and_free(self, q_ordered: jax.Array):
        d = mjx.make_data(self.mjx_model)
        qpos = d.qpos.at[self.qids].set(q_ordered)
        d = d.replace(qpos=qpos)
        d = mjx.forward(self.mjx_model, d)
        tcp = d.site_xpos[self.site_id]
        free = ~self._has_collision(d)
        return d, tcp, free

    def _sample_free_pose(self, rng: jax.Array):
        # Muestrea 8 candidatos en paralelo y elige el primero libre de colisión (o fallback seguro)
        qs = jax.random.uniform(rng, shape=(8, 3), minval=self.sample_low, maxval=self.sample_high)
        _, tcps, frees = jax.vmap(self._fk_and_free)(qs)
        any_free = jnp.any(frees)
        best_idx = jnp.argmax(frees.astype(jnp.int32))
        q_safe = jnp.array([0.0, 0.0, 0.08])
        _, tcp_safe, _ = self._fk_and_free(q_safe)
        q_sel = jnp.where(any_free, qs[best_idx], q_safe)
        tcp_sel = jnp.where(any_free, tcps[best_idx], tcp_safe)
        return q_sel, tcp_sel

    def _obs(self, data: mjx.Data, command: jax.Array, goal: jax.Array, prev_action: jax.Array) -> jax.Array:
        q = data.qpos[self.qids]
        qd = data.qvel[self.vids]
        tcp = data.site_xpos[self.site_id]
        in_radius = (jnp.linalg.norm(goal - tcp) <= self.tolerance_m).astype(jnp.float32)
        return jnp.concatenate([
            (q - self.mid) / self.span,
            qd / self.rate,
            (command - self.mid) / self.span,
            tcp / 0.4,
            goal / 0.4,
            (goal - tcp) / 0.1,
            prev_action,
            jnp.array([in_radius]),
        ]).astype(jnp.float32)

    def reset(self, rng: jax.Array) -> State:
        rng1, rng2 = jax.random.split(rng)
        q_start, _ = self._sample_free_pose(rng1)
        _, goal_xyz = self._sample_free_pose(rng2)

        d = mjx.make_data(self.mjx_model)
        qpos = d.qpos.at[self.qids].set(q_start)
        ctrl = d.ctrl.at[self.aids].set(q_start)
        d = d.replace(qpos=qpos, ctrl=ctrl)
        d = mjx.forward(self.mjx_model, d)

        command = q_start
        command_vel = jnp.zeros(3)
        prev_action = jnp.zeros(3)
        tcp = d.site_xpos[self.site_id]
        init_dist = jnp.linalg.norm(goal_xyz - tcp)

        obs = self._obs(d, command, goal_xyz, prev_action)
        info = {
            "command": command,
            "command_vel": command_vel,
            "goal": goal_xyz,
            "prev_action": prev_action,
            "prev_tcp": tcp,
            "held": jnp.array(0, dtype=jnp.int32),
            "step_count": jnp.array(0, dtype=jnp.int32),
            "closest_dist": init_dist,
        }
        metrics = {
            "distance_mm": init_dist * 1000.0,
            "closest_mm": init_dist * 1000.0,
            "is_success": jnp.array(0.0),
            "collision": jnp.array(0.0),
            "violation": jnp.array(0.0),
            "reached_5mm_no_success": jnp.array(0.0),
        }
        return State(
            pipeline_state=d,
            obs=obs,
            reward=jnp.array(0.0),
            done=jnp.array(0.0),
            metrics=metrics,
            info=info,
        )

    def step(self, state: State, action: jax.Array) -> State:
        action = jnp.clip(action, -1.0, 1.0)
        old_command = state.info["command"]
        old_vel = state.info["command_vel"]
        goal = state.info["goal"]
        prev_action = state.info["prev_action"]
        prev_tcp = state.info["prev_tcp"]

        desired_vel = action * self.rate
        max_dv = self.max_accel * self.dt
        limited_vel = jnp.clip(desired_vel, old_vel - max_dv, old_vel + max_dv)
        raw_cmd = old_command + limited_vel * self.dt
        new_command = jnp.clip(raw_cmd, self.low, self.high)
        velocity = (new_command - old_command) / self.dt

        # 20 substeps físicos compilados con jax.lax.scan (100% en GPU)
        fracs = jnp.arange(1, self.control_substeps + 1, dtype=jnp.float32) / float(self.control_substeps)

        def substep_fn(carry, frac):
            d, col_any = carry
            ref = old_command + frac * (new_command - old_command)
            u = jnp.clip(ref + self.ratios * velocity, self.ctrl_low, self.ctrl_high)
            ctrl = d.ctrl.at[self.aids].set(u)
            d = mjx.step(self.mjx_model, d.replace(ctrl=ctrl))
            col_any = col_any | self._has_collision(d)
            return (d, col_any), None

        (d_next, collision), _ = jax.lax.scan(substep_fn, (state.pipeline_state, jnp.array(False)), fracs)

        tcp = d_next.site_xpos[self.site_id]
        distance = jnp.linalg.norm(goal - tcp)
        tcp_speed = jnp.linalg.norm(tcp - prev_tcp) / self.dt

        in_goal = (distance <= self.tolerance_m) & (tcp_speed <= self.max_success_speed) & (~collision)
        held = jnp.where(in_goal, state.info["held"] + 1, jnp.array(0, dtype=jnp.int32))
        step_count = state.info["step_count"] + 1
        closest_dist = jnp.minimum(state.info["closest_dist"], distance)

        q = d_next.qpos[self.qids]
        violation = jnp.any(q < self.jnt_low - 1e-4) | jnp.any(q > self.jnt_high + 1e-4)
        success = (held >= self.required_hold) & (~violation) & (~collision)

        suavidad = jnp.mean((action - prev_action) ** 2)
        r_dist = 0.7 * jnp.exp(-5.0 * distance) + 0.3 * jnp.exp(-40.0 * distance)
        reward = r_dist - self.smoothness_weight * suavidad
        reward = reward + jnp.where(success, self.success_bonus, 0.0)
        reward = reward - jnp.where(violation | collision, self.violation_penalty, 0.0)

        terminated = success | violation | collision
        truncated = (step_count >= self.max_steps) & (~terminated)
        done = (terminated | truncated).astype(jnp.float32)

        obs = self._obs(d_next, new_command, goal, action)
        new_info = dict(state.info)
        new_info.update({
            "command": new_command,
            "command_vel": velocity,
            "prev_action": action,
            "prev_tcp": tcp,
            "held": held,
            "step_count": step_count,
            "closest_dist": closest_dist,
        })
        new_metrics = {
            "distance_mm": distance * 1000.0,
            "closest_mm": closest_dist * 1000.0,
            "is_success": success.astype(jnp.float32),
            "collision": collision.astype(jnp.float32),
            "violation": violation.astype(jnp.float32),
            "reached_5mm_no_success": ((closest_dist <= self.tolerance_m) & (~success) & truncated).astype(jnp.float32),
        }
        return state.replace(
            pipeline_state=d_next,
            obs=obs,
            reward=reward,
            done=done,
            metrics=new_metrics,
            info=new_info,
        )
