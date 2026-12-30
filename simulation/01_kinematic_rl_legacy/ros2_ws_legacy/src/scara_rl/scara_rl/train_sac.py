import os
from stable_baselines3 import SAC
from scara_rl.scara_env import ScaraEnv

def main():
    print("Iniciando entorno SCARA...")
    env = ScaraEnv()

    model = SAC(
        "MlpPolicy",
        env,
        verbose=1,
        learning_rate=0.001,
        buffer_size=50000,
        batch_size=256,
        gamma=0.99,
        tau=0.005,
        device="cpu"
    )

    print("Entrenando agente SAC por 50,000 pasos...")
    model.learn(total_timesteps=50000, log_interval=10)

    save_path = os.path.expanduser("~/ros2_ws/src/scara_rl/scara_rl/sac_scara_model")
    model.save(save_path)
    print(f"Modelo guardado exitosamente en: {save_path}.zip")

if __name__ == '__main__':
    main()
