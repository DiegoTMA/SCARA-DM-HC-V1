"""Check the reward scale and goal bonus on real MuJoCo steps."""
import numpy as np

from scara_env import ScaraReachEnv, env_manifest


def main():
    env = ScaraReachEnv()
    try:
        start = np.array([0.1, -0.2, 0.08])
        tcp = env.tcp_at_q(start)
        zero = np.zeros(3)
        env.reset(seed=5, options={'start_q': start, 'goal_xyz': tcp + [0.05, 0, 0]})
        _, reward, terminated, truncated, info = env.step(zero)
        assert np.isclose(info['distance_m'], 0.05, atol=1e-6)
        assert np.isclose(reward, -0.04, atol=1e-6), reward
        assert not terminated and not truncated

        goal = tcp + [0.05, 0, 0]
        action = np.full(3, 0.5)
        env.reset(seed=5, options={'start_q': start, 'goal_xyz': goal})
        _, first_reward, _, _, _ = env.step(action)
        env.reset(seed=5, options={'start_q': start, 'goal_xyz': goal})
        env.previous_action = action.copy()
        _, steady_reward, _, _, _ = env.step(action)
        assert np.isclose(steady_reward - first_reward, 0.05, atol=1e-10)

        env.reset(seed=5, options={'start_q': start, 'goal_xyz': tcp})
        for _ in range(env.required_hold):
            _, reward, terminated, truncated, info = env.step(zero)
            assert np.isclose(reward, 1.0, atol=1e-6), reward
        assert terminated and not truncated and info['is_success']
        assert env_manifest()['reward']['position_cost'] == 'distance_m'
    finally:
        env.close()
    print('OK: 5 cm restan 0.04, el cambio de accion resta 0.05 en el caso de prueba y se aplica el bono de llegada.')


if __name__ == '__main__':
    main()
