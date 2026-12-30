import gymnasium as gym
from gymnasium import spaces
import numpy as np
import os
from stable_baselines3 import SAC
from scara_kinematics import ScaraKinematics

class ScaraRealNormalizedEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self):
        super().__init__()
        self.kin = ScaraKinematics()

        # Limites articulares segun diseno:
        # q1: Base 180 deg total -> [-pi/2, pi/2] rad (-90 a +90 deg)
        # q2: Codo 358 deg total -> [-179 deg, +179 deg] rad
        # qz: Carrera util Z 17.7 cm -> [0.00, 0.177] m
        self.min_joints = np.array([-1.5708, -3.1241, 0.000], dtype=np.float32)
        self.max_joints = np.array([ 1.5708,  3.1241, 0.177], dtype=np.float32)

        # Accion: deltas articulares continuos
        self.max_action_val = 0.04
        self.action_space = spaces.Box(
            low=-self.max_action_val, 
            high=self.max_action_val, 
            shape=(3,), 
            dtype=np.float32
        )

        # Vector de Observacion: [q1, q2, qz, e_x, e_y, e_z] (dim 6)
        obs_high = np.array([1.6, 3.2, 0.18, 0.8, 0.8, 0.25], dtype=np.float32)
        self.observation_space = spaces.Box(low=-obs_high, high=obs_high, dtype=np.float32)

        self.current_state = np.zeros(3, dtype=np.float32)
        self.target = np.zeros(3, dtype=np.float32)
        self.step_count = 0
        self.max_steps = 150

        # Normalizadores
        # Alcance maximo horizontal: L1 + L2 = 0.18 + 0.19 = 0.37 m (diametro util ~0.65 m)
        self.max_dist_ref = 0.65
        self.precision_sigma = 0.02
        self.max_action_sq_sum = 3.0 * (self.max_action_val ** 2)

        # Pesos de los costos normalizados (suman 1.0)
        self.w_dist = 0.40  # Distancia euclidiana cartesiana
        self.w_prec = 0.35  # Imprecision milimetrica exponencial
        self.w_act  = 0.15  # Suavidad / esfuerzo de los motores
        self.w_time = 0.10  # Costo temporal por ciclo

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        
        # 1. Reset articular aleatorio para que aprenda a salir de cualquier configuracion
        self.current_state = np.random.uniform(
            low=[-1.4, -2.8, 0.01],
            high=[ 1.4,  2.8, 0.16]
        ).astype(np.float32)

        # 2. Generar objetivo alcanzable dentro del workspace real
        radius = np.random.uniform(0.12, 0.34)
        angle = np.random.uniform(-1.4, 1.4)
        target_x = radius * np.cos(angle)
        target_y = radius * np.sin(angle)
        target_z = np.random.uniform(0.015, 0.165)
        self.target = np.array([target_x, target_y, target_z], dtype=np.float32)

        self.step_count = 0

        # Calculo de observacion inicial
        ee_pos = self.kin.forward_kinematics(*self.current_state)
        error = self.target - ee_pos
        obs = np.concatenate([self.current_state, error]).astype(np.float32)
        return obs, {}

    def step(self, action):
        self.step_count += 1

        # Integracion de la accion con limites articulares
        self.current_state = np.clip(
            self.current_state + action,
            self.min_joints,
            self.max_joints
        )

        # Posicion actual y calculo del error cartesiano
        ee_pos = self.kin.forward_kinematics(*self.current_state)
        error = self.target - ee_pos  # [e_x, e_y, e_z]

        # e_pos (dist): norma euclidiana sqrt(e_x^2 + e_y^2 + e_z^2)
        dist = float(np.linalg.norm(error))

        # --- COSTOS NORMALIZADOS [0.0, 1.0] ---
        # 1. Costo por distancia (0 en meta, 1 a distancia maxima)
        c_dist = np.clip(dist / self.max_dist_ref, 0.0, 1.0)

        # 2. Costo por imprecision fina (0 al error cero, sube suavemente)
        c_prec = 1.0 - np.exp(-dist / self.precision_sigma)

        # 3. Costo por esfuerzo articular (0 estatico, 1 saturacion en los 3 ejes)
        c_act = np.sum(np.square(action)) / self.max_action_sq_sum
        c_act = np.clip(c_act, 0.0, 1.0)

        # 4. Costo por paso temporal
        c_time = 1.0

        # Funcion de costo negativa y normalizada: rw = -(w1*c1 + w2*c2 + ...)
        cost_total = (
            self.w_dist * c_dist +
            self.w_prec * c_prec +
            self.w_act  * c_act  +
            self.w_time * c_time
        )
        reward = -float(cost_total)

        # Condicion de parada: precision milimetrica (< 3 mm)
        terminated = False
        if dist < 0.003:
            terminated = True

        truncated = self.step_count >= self.max_steps

        obs = np.concatenate([self.current_state, error]).astype(np.float32)
        return obs, reward, terminated, truncated, {}

def main():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    print("Iniciando entorno SCARA con medidas reales y costo negativo normalizado...")
    env = ScaraRealNormalizedEnv()

    model = SAC(
        policy="MlpPolicy",
        env=env,
        learning_rate=3e-4,
        buffer_size=150000,
        batch_size=256,
        ent_coef="auto",
        gamma=0.99,
        tau=0.005,
        verbose=1,
        device="auto"
    )

    total_steps = 100_000
    print(f"\n=======================================================")
    print(f" Entrenando SAC por {total_steps:,} timesteps")
    print(f"=======================================================\n")

    model.learn(total_timesteps=total_steps)

    model_path = os.path.join(current_dir, "sac_scara_model_100k.zip")
    model.save(model_path)
    print(f"\n[EXITO] Entrenamiento completado.")
    print(f"Modelo guardado en: {model_path}")

if __name__ == "__main__":
    main()
