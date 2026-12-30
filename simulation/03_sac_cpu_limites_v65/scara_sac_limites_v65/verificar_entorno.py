"""Check Gymnasium API, actual dynamics and basic task correctness before SAC."""
import json,importlib.metadata,shutil
from pathlib import Path
from dataclasses import replace
import numpy as np
import mujoco
from gymnasium.utils.env_checker import check_env
from scara_env import ScaraReachEnv,ReachConfig,env_manifest
HERE=Path(__file__).resolve().parent

def main():
    checks={}
    env=ScaraReachEnv()
    try:
        check_env(env,skip_render_check=True)
        checks['gymnasium_API']=True
        o1,i1=env.reset(seed=10);g1=env.goal.copy()
        a=np.array([.2,-.3,.1],dtype=np.float32)
        before_time=float(env.data.time)
        x1=env.step(a)
        assert abs(env.data.time-before_time-.04)<1e-12
        checks['20_MuJoCo_substeps_per_SAC_action']=True
        o2,i2=env.reset(seed=10);g2=env.goal.copy();x2=env.step(a)
        assert np.array_equal(o1,o2) and np.array_equal(g1,g2) and np.array_equal(x1[0],x2[0]) and x1[1:4]==x2[1:4]
        checks['seed_determinism']=True
        assert o1.shape==(22,) and env.action_space.shape==(3,)
        q0=env.data.qpos.copy();env.step(np.ones(3,dtype=np.float32))
        assert np.linalg.norm(env.data.qpos-q0)>0
        checks['nonzero_action_changes_physical_state']=True
        for seed in range(5):
            obs,info=env.reset(seed=seed)
            rng=np.random.default_rng(seed)
            for k in range(200):
                obs,r,t,tr,info=env.step(rng.uniform(-1,1,3).astype(np.float32))
                assert env.observation_space.contains(obs)
                assert not info['joint_limit_violation']
                if t or tr:break
        checks['random_rollouts_finite_and_bounded']=True
        obs,info=env.reset(seed=30)
        # Correct gravity support is part of physics, not a hidden policy action.
        assert abs(env.model.body_mass.sum()-2.374)<1e-12
        assert abs(env.data.qfrc_bias[env.vids[2]]-2.374*9.81)<1e-9
        env.model.opt.disableflags|=int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)
        z=float(env.data.qpos[env.qids[2]])
        mujoco.mj_step(env.model,env.data,nstep=10)
        assert env.data.qpos[env.qids[2]]<z
        checks['real_MuJoCo_gravity']=True
    finally:env.close()
    short=ScaraReachEnv(replace(ReachConfig(),max_steps=3))
    short.reset(seed=0)
    for _ in range(3):last=short.step(np.zeros(3,dtype=np.float32))
    assert not last[2] and last[3]
    checks['timeout_is_truncation']=True;short.close()
    stable=ScaraReachEnv()
    q=np.array([.1,-.2,.08]);goal=stable.tcp_at_q(q)
    stable.reset(seed=0,options={'start_q':q,'goal_xyz':goal})
    for k in range(stable.required_hold):last=stable.step(np.zeros(3,dtype=np.float32))
    assert k+1==stable.required_hold and last[2] and last[4]['is_success']
    checks['success_requires_dwell_and_speed']=True;stable.close()
    # Oracle verifies solvability only. It is NOT used by the SAC trainer.
    oracle=ScaraReachEnv();tasks=[([-15,20,.06],[20,-30,.12]),([20,-25,.11],[-20,30,.06])]
    oracle_results=[]
    for start,target in tasks:
        start=np.array(start)*oracle.scale;target=np.array(target)*oracle.scale
        goal=oracle.tcp_at_q(target)
        oracle.reset(seed=1,options={'start_q':start,'goal_xyz':goal})
        for k in range(oracle.config.max_steps):
            action=np.clip((target-oracle.command)/(oracle.rate*oracle.dt),-1,1).astype(np.float32)
            _,_,t,tr,info=oracle.step(action)
            if t or tr:break
        assert info['is_success'],info
        oracle_results.append({'steps':k+1,'distance_mm':info['distance_m']*1000})
    oracle.close();checks['task_solvable_by_test_oracle']=True
    sb3_checked=False;sb3_error=None
    try:
        from stable_baselines3.common.env_checker import check_env as sb3check
        env=ScaraReachEnv();sb3check(env,warn=True,skip_render_check=True);env.close();sb3_checked=True
    except ImportError as error:sb3_error=str(error)
    report={'checks':checks,'oracle_tests':oracle_results,'SB3_env_checker':sb3_checked,
            'SB3_unavailable_reason':sb3_error,'environment':env_manifest(),
            'SAC_training_executed_by_this_script':False,
            'free_disk_GiB':shutil.disk_usage(HERE).free/1024**3}
    (HERE/'verificacion_entorno.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    for n in checks:print('OK:',n)
    print('Comprobador SB3:', 'OK' if sb3_checked else 'NO EJECUTADO: '+str(sb3_error))
    print('Entorno: 22 observaciones, 3 acciones; fisica MuJoCo a 500 Hz, control a 25 Hz.')
    print('Tarea inicial: 5 mm y baja velocidad durante 0.2 s; maximo 20 s por episodio.')
    print('Espacio libre del sistema de archivos:',round(report['free_disk_GiB'],2),'GiB')
    if not sb3_checked:raise SystemExit('Falta PyTorch/SB3 en este Python. Instalar/verificar antes de entrenar.')
    print('Listo para la prueba corta de entrenamiento SAC. Esto aun no entrena.')
if __name__=='__main__':main()
