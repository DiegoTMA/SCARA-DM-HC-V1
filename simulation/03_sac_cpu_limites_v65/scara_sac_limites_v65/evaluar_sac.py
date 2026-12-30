"""Deterministic evaluation on seeds separate from training."""
import argparse,json,time
from pathlib import Path
import numpy as np
from scara_env import ScaraReachEnv,env_manifest

def evaluate_policy(policy,episodes=10,seed_start=100000,render=False):
    env=ScaraReachEnv(render_mode='human' if render else None)
    rows=[]
    try:
        for i in range(episodes):
            obs,info=env.reset(seed=seed_start+i)
            initial=info['distance_m'];closest=initial;total=0.;violations=0;command_clipped=0;ctrl_clipped=0
            done=False
            while not done:
                started=time.perf_counter()
                action=np.zeros(3,dtype=np.float32) if policy is None else policy.predict(obs,deterministic=True)[0]
                obs,reward,term,trunc,info=env.step(action)
                closest=min(closest,info['distance_m']);total+=reward
                violations+=int(info['joint_limit_violation']);command_clipped+=int(info['command_clipped']);ctrl_clipped+=info['control_clipped_substeps']
                done=term or trunc
                if render:time.sleep(max(0,env.dt-(time.perf_counter()-started)))
            rows.append({'seed':seed_start+i,'initial_distance_mm':initial*1000,
                         'final_distance_mm':info['distance_m']*1000,'closest_distance_mm':closest*1000,
                         'success':info['is_success'],'steps':env.steps,'return':total,
                         'joint_limit_violations':violations,'command_clipped_steps':command_clipped,'control_clipped_substeps':ctrl_clipped})
    finally:env.close()
    return {'episodes':episodes,'seed_start':seed_start,'success_rate':float(np.mean([r['success'] for r in rows])),
            'mean_initial_distance_mm':float(np.mean([r['initial_distance_mm'] for r in rows])),
            'mean_final_distance_mm':float(np.mean([r['final_distance_mm'] for r in rows])),
            'mean_return':float(np.mean([r['return'] for r in rows])),
            'scope':'Estimated MuJoCo plant only, not hardware accuracy. Success requires distance and speed dwell.',
            'results':rows}

def check_compatibility(run_dir):
    saved=json.loads((run_dir/'configuracion.json').read_text(encoding='utf-8'))
    now=env_manifest()
    if saved['environment']['source_hashes']!=now['source_hashes']:
        raise ValueError('Model/environment changed since training; use the matching folder snapshot')
    return saved

def main():
    from stable_baselines3 import SAC
    p=argparse.ArgumentParser()
    p.add_argument('modelo',type=Path)
    p.add_argument('--episodios',type=int,default=20)
    p.add_argument('--semilla',type=int,default=200000)
    p.add_argument('--ver',action='store_true')
    args=p.parse_args()
    if args.episodios<1:p.error('episodios must be positive')
    model_path=args.modelo.resolve();run_dir=model_path.parent
    check_compatibility(run_dir)
    policy=SAC.load(str(model_path),device='cpu')
    result=evaluate_policy(policy,args.episodios,args.semilla,args.ver)
    path=run_dir/f'evaluacion_{args.semilla}_{args.episodios}.json'
    path.write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(f"Exito: {100*result['success_rate']:.1f}%; distancia final media: {result['mean_final_distance_mm']:.2f} mm")
    print('Resultado:',path)
if __name__=='__main__':main()
