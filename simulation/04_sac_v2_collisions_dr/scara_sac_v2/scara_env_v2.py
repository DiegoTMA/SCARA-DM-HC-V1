"""
SCARA V1 MuJoCo Reach Environment (V2 — Zero Reward Hacking + Collisions + Domain Randomization).
Correcciones sobre V1:
  - P0: Elimina bono repetitivo (+1.0/step) y obs held/required_hold; usa bono terminal (+50.0) + -0.02/step.
  - P1: Activa colisiones reales contra pilar central y suelo (scara_sac_v2.xml) y filtra poses con colisión.
  - P2: Domain Randomization opcional (carga útil 0–0.5 kg, amortiguación ±20 %, deriva de gravedad ±5 %).
"""
from dataclasses import dataclass, asdict
from pathlib import Path
import hashlib
import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent


@dataclass(frozen=True)
class ReachConfigV2:
    control_substeps: int = 20
    max_steps: int = 400
    tolerance_m: float = 0.005
    hold_seconds: float = 0.20
    max_success_tcp_speed_m_s: float = 0.02
    # Límites articulares (deg, deg, m)
    command_low: tuple = (-90.0, -170.0, 0.0)
    command_high: tuple = (90.0, 170.0, 0.177)
    # Velocidades y aceleraciones SR-Code-V6.5
    action_rate: tuple = (100.0, 100.0, 0.020)
    action_accel: tuple = (100.0, 100.0, 0.015)
    goal_low: tuple = (-90.0, -165.0, 0.010)
    goal_high: tuple = (90.0, 165.0, 0.170)
    start_low: tuple = (-90.0, -165.0, 0.010)
    start_high: tuple = (90.0, 165.0, 0.170)
    # Recompensa V2.1: exponencial dual positiva (cero suicidio) + bono terminal > 1/(1-gamma) (cero hacking)
    smoothness_weight: float = 0.10
    success_bonus: float = 100.0
    violation_penalty: float = 25.0
    # Domain Randomization (desactivado en Fase 1 para convergencia rápida)
    domain_randomization: bool = False
    payload_max_kg: float = 0.50
    damping_rand_pct: float = 0.20
    z_bias_rand_pct: float = 0.05


class ScaraReachEnvV2(gym.Env):
    metadata = {"render_modes": ["human"], "render_fps": 25}

    def __init__(self, config: ReachConfigV2 | None = None, render_mode=None):
        super().__init__()
        self.config = ReachConfigV2() if config is None else config
        if render_mode not in (None, "human"):
            raise ValueError("render_mode must be None or human")
        self.render_mode = render_mode
        self.model = mujoco.MjModel.from_xml_path(str(HERE / "scara_sac_v2.xml"))
        self.data = mujoco.MjData(self.model)
        self.sample_data = mujoco.MjData(self.model)

        self.qids = np.array([self.model.jnt_qposadr[self.model.joint(n).id] for n in ("joint_1", "joint_2", "joint_z")])
        self.vids = np.array([self.model.jnt_dofadr[self.model.joint(n).id] for n in ("joint_1", "joint_2", "joint_z")])
        self.jids = np.array([self.model.joint(n).id for n in ("joint_1", "joint_2", "joint_z")])
        self.aids = np.array([self.model.actuator(n).id for n in ("hombro_objetivo_rad", "codo_objetivo_rad", "z_objetivo_m")])
        self.muneca_bid = self.model.body("muneca").id
        self.site = self.model.site("tcp_propuesto").id
        self.marker = self.model.body_mocapid[self.model.body("objetivo_trayectoria").id]

        # Guardar parámetros nominales para Domain Randomization
        self.nom_damping = self.model.dof_damping[self.vids].copy()
        self.nom_z_bias0 = float(self.model.actuator_biasprm[self.aids[2], 0])
        self.nom_muneca_mass = float(self.model.body_mass[self.muneca_bid])

        self.dt = self.model.opt.timestep * self.config.control_substeps
        self.required_hold = max(1, round(self.config.hold_seconds / self.dt))
        self.scale = np.array([np.pi / 180.0, np.pi / 180.0, 1.0])
        self.low = np.array(self.config.command_low) * self.scale
        self.high = np.array(self.config.command_high) * self.scale
        self.rate = np.array(self.config.action_rate) * self.scale
        self.max_accel = np.array(self.config.action_accel) * self.scale
        self.ratios = -self.model.actuator_biasprm[self.aids, 2] / self.model.actuator_gainprm[self.aids, 0]

        self.action_space = spaces.Box(-1.0, 1.0, shape=(3,), dtype=np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(22,), dtype=np.float32)

        self.viewer = None
        self.steps = 0
        self.held = 0
        self.done = True
        self.command = np.zeros(3)
        self.command_velocity = np.zeros(3)
        self.goal = np.zeros(3)
        self.previous_action = np.zeros(3)
        self.jac = np.zeros((3, self.model.nv))

    def _apply_domain_randomization(self):
        if not self.config.domain_randomization:
            self.model.dof_damping[self.vids] = self.nom_damping
            self.model.body_mass[self.muneca_bid] = self.nom_muneca_mass
            self.model.actuator_biasprm[self.aids[2], 0] = self.nom_z_bias0
            return
        dr = self.config.damping_rand_pct
        self.model.dof_damping[self.vids] = self.nom_damping * self.np_random.uniform(1.0 - dr, 1.0 + dr, size=3)
        payload = float(self.np_random.uniform(0.0, self.config.payload_max_kg))
        self.model.body_mass[self.muneca_bid] = self.nom_muneca_mass + payload
        zb = self.config.z_bias_rand_pct
        self.model.actuator_biasprm[self.aids[2], 0] = (self.nom_z_bias0 + payload * 9.81) * float(self.np_random.uniform(1.0 - zb, 1.0 + zb))

    def sample_collision_free_q(self, low, high, max_tries=120):
        lo = np.array(low) * self.scale
        hi = np.array(high) * self.scale
        for _ in range(max_tries):
            q = self.np_random.uniform(lo, hi)
            mujoco.mj_resetData(self.model, self.sample_data)
            self.sample_data.qpos[self.qids] = q
            mujoco.mj_forward(self.model, self.sample_data)
            if self.sample_data.ncon == 0:
                return q, self.sample_data.site_xpos[self.site].copy()
        # Fallback seguro extendido al frente
        q = np.array([0.0, 0.0, 0.08])
        mujoco.mj_resetData(self.model, self.sample_data)
        self.sample_data.qpos[self.qids] = q
        mujoco.mj_forward(self.model, self.sample_data)
        return q, self.sample_data.site_xpos[self.site].copy()

    def tcp_velocity(self):
        mujoco.mj_jacSite(self.model, self.data, self.jac, None, self.site)
        return self.jac @ self.data.qvel

    def _obs(self):
        q = self.data.qpos[self.qids]
        qd = self.data.qvel[self.vids]
        mid = (self.low + self.high) / 2.0
        span = (self.high - self.low) / 2.0
        tcp = self.data.site_xpos[self.site]
        in_radius = float(np.linalg.norm(self.goal - tcp) <= self.config.tolerance_m)
        return np.concatenate([
            (q - mid) / span,
            qd / self.rate,
            (self.command - mid) / span,
            tcp / 0.4,
            self.goal / 0.4,
            (self.goal - tcp) / 0.1,
            self.previous_action,
            [in_radius],  # Reemplaza held/required_hold (elimina exploit 4/5)
        ]).astype(np.float32)

    def _info(self, collision=False):
        return {
            "distance_m": float(np.linalg.norm(self.goal - self.data.site_xpos[self.site])),
            "is_success": bool(self.held >= self.required_hold),
            "hold_steps": int(self.held),
            "tcp_speed_m_s": float(np.linalg.norm(self.tcp_velocity())),
            "self_collision": bool(collision),
        }

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        options = {} if options is None else options
        self._apply_domain_randomization()
        mujoco.mj_resetData(self.model, self.data)

        if "start_q" in options:
            q = np.asarray(options["start_q"], dtype=float)
        else:
            q, _ = self.sample_collision_free_q(self.config.start_low, self.config.start_high)

        self.data.qpos[self.qids] = q
        self.command = q.copy()
        self.command_velocity = np.zeros(3)
        self.previous_action = np.zeros(3)
        self.steps = 0
        self.held = 0
        self.done = False
        self.data.ctrl[self.aids] = q
        mujoco.mj_forward(self.model, self.data)

        if "goal_xyz" in options:
            self.goal = np.asarray(options["goal_xyz"], dtype=float).copy()
        else:
            start_tcp = self.data.site_xpos[self.site].copy()
            candidate = start_tcp
            for _ in range(100):
                _, candidate = self.sample_collision_free_q(self.config.goal_low, self.config.goal_high)
                if np.linalg.norm(candidate - start_tcp) > 0.04:
                    break
            self.goal = candidate

        self.data.mocap_pos[self.marker] = self.goal
        mujoco.mj_forward(self.model, self.data)
        return self._obs(), self._info(collision=False)

    def step(self, action):
        if self.done:
            raise RuntimeError("Call reset before stepping after episode completion")
        action = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
        old_command = self.command.copy()
        desired_velocity = action * self.rate
        max_dv = self.max_accel * self.dt
        limited_velocity = np.clip(desired_velocity, self.command_velocity - max_dv, self.command_velocity + max_dv)
        raw = self.command + limited_velocity * self.dt
        self.command = np.clip(raw, self.low, self.high)
        velocity = (self.command - old_command) / self.dt
        self.command_velocity = velocity.copy()

        collision = False
        for k in range(self.config.control_substeps):
            ref = old_command + (k + 1) / self.config.control_substeps * (self.command - old_command)
            u = ref + self.ratios * velocity
            actual_u = np.clip(u, self.model.actuator_ctrlrange[self.aids, 0], self.model.actuator_ctrlrange[self.aids, 1])
            self.data.ctrl[self.aids] = actual_u
            mujoco.mj_step(self.model, self.data)
            if self.data.ncon > 0:
                collision = True
        mujoco.mj_forward(self.model, self.data)

        self.steps += 1
        distance = float(np.linalg.norm(self.goal - self.data.site_xpos[self.site]))
        speed = float(np.linalg.norm(self.tcp_velocity()))
        in_goal = (distance <= self.config.tolerance_m) and (speed <= self.config.max_success_tcp_speed_m_s) and (not collision)
        self.held = self.held + 1 if in_goal else 0

        limits = self.model.jnt_range[self.jids]
        q = self.data.qpos[self.qids]
        violation = bool(np.any(q < limits[:, 0] - 1e-4) or np.any(q > limits[:, 1] + 1e-4))
        success = bool(self.held >= self.required_hold and not violation and not collision)

        suavidad = float(np.mean((action - self.previous_action) ** 2))
        # Recompensa densa positiva dual: gradiente largo (5.0) + embudo fino <50 mm (40.0)
        r_dist = 0.7 * float(np.exp(-5.0 * distance)) + 0.3 * float(np.exp(-40.0 * distance))
        reward = r_dist - self.config.smoothness_weight * suavidad
        if success:
            reward += self.config.success_bonus
        if violation or collision:
            reward -= self.config.violation_penalty

        self.previous_action = action.copy()
        terminated = bool(success or violation or collision)
        truncated = bool(self.steps >= self.config.max_steps and not terminated)
        self.done = terminated or truncated

        info = self._info(collision=collision)
        info.update(is_success=success, joint_limit_violation=violation)
        return self._obs(), float(reward), terminated, truncated, info


def env_manifest_v2(config: ReachConfigV2 | None = None):
    c = ReachConfigV2() if config is None else config
    return {
        "version": "SAC_V2_1_exp_dual_no_suicide_no_hacking",
        "reward_formula": "0.7*exp(-5*d) + 0.3*exp(-40*d) - 0.1*smooth + 100.0*success - 25.0*(violation|collision)",
        "config": asdict(c),
        "source_hashes": {
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (HERE / "scara_env_v2.py", HERE / "scara_sac_v2.xml")
            if p.exists()
        },
    }
