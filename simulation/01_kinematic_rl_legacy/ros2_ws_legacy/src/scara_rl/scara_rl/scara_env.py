import gymnasium as gym
from gymnasium import spaces
import numpy as np
from scara_rl.scara_kinematics import ScaraKinematics

class ScaraEnv(gym.Env):
    metadata = {'render_modes': ['human']}

    def __init__(self):
        super(ScaraEnv, self).__init__()
        self.kin = ScaraKinematics()

        # Acción continua: incrementos articulares [d_theta1, d_theta2, d_z]
        self.action_space = spaces.Box(
            low=np.array([-0.05, -0.05, -0.01], dtype=np.float32),
            high=np.array([0.05, 0.05, 0.01], dtype=np.float32),
            dtype=np.float32
        )

        # Observación: [theta1, theta2, z, err_x, err_y, err_z]
        obs_low = np.array([-2.6, -2.6, 0.0, -1.0, -1.0, -1.0], dtype=np.float32)
        obs_high = np.array([2.6, 2.6, 0.10, 1.0, 1.0, 1.0], dtype=np.float32)
        self.observation_space = spaces.Box(low=obs_low, high=obs_high, dtype=np.float32)

        self.current_state = np.zeros(3, dtype=np.float32)
        self.target = np.array([0.25, 0.10, 0.08], dtype=np.float32)
        self.step_count = 0
        self.max_steps = 200

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.step_count = 0
        self.current_state = np.random.uniform(
            low=[-1.0, -1.0, 0.0],
            high=[1.0, 1.0, 0.05]
        ).astype(np.float32)

        angle = np.random.uniform(-np.pi * 0.75, np.pi * 0.75)
        radius = np.random.uniform(0.12, 0.32)
        target_z = np.random.uniform(0.04, 0.12)
        self.target = np.array([radius * np.cos(angle), radius * np.sin(angle), target_z], dtype=np.float32)

        return self._get_obs(), {}

    def _get_obs(self):
        ee_pos = self.kin.forward_kinematics(*self.current_state)
        error = self.target - ee_pos
        return np.concatenate([self.current_state, error]).astype(np.float32)

    def step(self, action):
        self.step_count += 1
        self.current_state += action

        self.current_state[0] = np.clip(self.current_state[0], -2.6, 2.6)
        self.current_state[1] = np.clip(self.current_state[1], -2.6, 2.6)
        self.current_state[2] = np.clip(self.current_state[2], 0.0, 0.10)

        ee_pos = self.kin.forward_kinematics(*self.current_state)
        dist = np.linalg.norm(self.target - ee_pos)

        reward = -dist - 0.01 * np.sum(np.square(action))
        
        terminated = False
        if dist < 0.01:
            reward += 10.0
            terminated = True

        truncated = self.step_count >= self.max_steps
        return self._get_obs(), float(reward), terminated, truncated, {}
