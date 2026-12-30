"""Train SAC MlpPolicy on physical MuJoCo transitions, CPU by default."""
import argparse,importlib.metadata,json,platform,time,datetime,shutil
from pathlib import Path
from collections import deque
import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.callbacks import BaseCallback
from scara_env import ScaraReachEnv,env_manifest
from evaluar_sac import evaluate_policy,check_compatibility
HERE=Path(__file__).resolve().parent

def log_evaluation(model,result,step):
    model.logger.record('eval/success_rate',result['success_rate'])
    model.logger.record('eval/mean_final_distance_mm',result['mean_final_distance_mm'])
    model.logger.record('eval/mean_return',result['mean_return'])
    model.logger.dump(step=step)

class SaveAndEvaluate(BaseCallback):
    def __init__(self,folder,every=10000,episodes=10,tensorboard=False):
        super().__init__();self.folder=folder;self.every=every;self.episodes=episodes
        self.best=(-1.,-float('inf'));self.clock=time.perf_counter();self.start_steps=0
        self.last_save=0
        self.tensorboard=tensorboard;self.distances=deque(maxlen=200)
    def _on_training_start(self):self.start_steps=self.num_timesteps
    def _on_step(self):
        if self.tensorboard:
            for info in self.locals.get('infos',[]):
                if 'distance_m' in info:self.distances.append(info['distance_m']*1000)
            if self.n_calls%200==0:
                if self.distances:self.logger.record('sim/mean_distance_last200_mm',float(np.mean(self.distances)))
                self.logger.record('time/gradient_updates',self.model._n_updates)
                self.logger.dump(step=self.num_timesteps)
        if self.n_calls%1000==0:
            elapsed=time.perf_counter()-self.clock
            print(f'SAC: {self.num_timesteps} pasos; {elapsed:.1f} s transcurridos',flush=True)
        if self.n_calls%self.every==0:
            self.model.save(self.folder/'ultimo.zip')
            self.model.save_replay_buffer(self.folder/'replay_ultimo.pkl')
            r=evaluate_policy(self.model,self.episodes,100000)
            r['training_steps']=self.num_timesteps
            if self.tensorboard:log_evaluation(self.model,r,self.num_timesteps)
            with (self.folder/'evaluaciones.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(r)+'\n')
            rank=(r['success_rate'],-r['mean_final_distance_mm'])
            if rank>self.best:
                self.best=rank;self.model.save(self.folder/'mejor.zip')
            print(f"Evaluacion: {100*r['success_rate']:.1f}% exito; distancia final {r['mean_final_distance_mm']:.2f} mm",flush=True)
        return True

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--pasos',type=int,default=50000)
    p.add_argument('--semilla',type=int,default=42)
    p.add_argument('--evaluar-cada',type=int,default=10000)
    p.add_argument('--episodios-eval',type=int,default=10)
    p.add_argument('--reanudar',type=Path)
    p.add_argument('--salida',type=Path)
    p.add_argument('--tensorboard',action='store_true',help='Write TensorBoard curves without changing training physics')
    args=p.parse_args()
    if args.pasos<1 or args.evaluar_cada<1 or args.episodios_eval<1:p.error('Use positive step/evaluation counts')
    if args.tensorboard:
        try:import tensorboard
        except ImportError:raise SystemExit('Instala el panel en este entorno: python -m pip install tensorboard==2.20.0')
    torch.set_num_threads(1)
    folder=(args.salida if args.salida else HERE/'entrenamientos'/datetime.datetime.now().strftime('sac_%Y%m%d_%H%M%S_%f')).resolve()
    if folder.exists() and any(folder.iterdir()):p.error('Output folder must be new/empty to preserve previous runs')
    folder.mkdir(parents=True,exist_ok=True)
    disks=[(str(folder),shutil.disk_usage(folder).free)]
    if Path('/mnt/c').is_dir():disks.append(('Windows C: (/mnt/c)',shutil.disk_usage('/mnt/c').free))
    for name,free in disks:
        if free<1024**3:
            raise SystemExit(f'Espacio insuficiente en {name}: {free/1024**3:.2f} GiB libres. Deja al menos 1 GiB libre antes de entrenar y guardar checkpoints.')
    env=Monitor(ScaraReachEnv(),str(folder/'monitor.csv'),info_keywords=('is_success','distance_m'))
    kwargs=dict(policy='MlpPolicy',learning_rate=3e-4,buffer_size=100000,learning_starts=512,
                batch_size=128,tau=.005,gamma=.99,train_freq=1,gradient_steps=1,
                ent_coef='auto',policy_kwargs={'net_arch':[128,128]},device='cpu',verbose=0,seed=args.semilla)
    if args.reanudar:
        resume=args.reanudar.resolve()
        check_compatibility(resume.parent)
        replay=resume.parent/('replay_ultimo.pkl' if resume.name=='ultimo.zip' else 'replay.pkl')
        if not replay.exists():raise FileNotFoundError('Resume requires replay.pkl from the same last/final checkpoint')
        if resume.name not in ('final.zip','ultimo.zip'):raise ValueError('Resume final.zip or ultimo.zip with its matching replay.pkl')
        model=SAC.load(str(resume),env=env,device='cpu')
        model.load_replay_buffer(str(replay))
        model.set_random_seed(args.semilla)
    else:model=SAC(env=env,**kwargs)
    if args.tensorboard:
        from stable_baselines3.common.logger import configure
        model.set_logger(configure(str(folder/'tensorboard'),['tensorboard']))
    config={'algorithm':'SAC','tensorboard_enabled':args.tensorboard,'environment':env_manifest(),
            'requested_additional_steps':args.pasos,'seed':args.semilla,'hyperparameters':{k:v for k,v in kwargs.items() if k!='policy_kwargs'},
            'policy_kwargs':kwargs['policy_kwargs'],'resume_from':str(args.reanudar) if args.reanudar else None,
            'versions':{n:importlib.metadata.version(n) for n in ['mujoco','gymnasium','stable-baselines3','torch','numpy']},
            'python':platform.python_version(),'purpose':'Initial reach task, no camera/grasp, no proven physical accuracy.'}
    if args.tensorboard:config['versions']['tensorboard']=importlib.metadata.version('tensorboard')
    (folder/'configuracion.json').write_text(json.dumps(config,indent=2),encoding='utf-8')
    import subprocess,sys
    freeze=subprocess.run([sys.executable,'-m','pip','freeze'],capture_output=True,text=True)
    (folder/'versiones_instaladas.txt').write_text(freeze.stdout if freeze.returncode==0 else json.dumps(config['versions'],indent=2),encoding='utf-8')
    print('Carpeta de entrenamiento:',folder,flush=True)
    initial=evaluate_policy(model,args.episodios_eval,100000)
    if args.tensorboard:log_evaluation(model,initial,model.num_timesteps)
    (folder/'evaluacion_inicial.json').write_text(json.dumps(initial,indent=2),encoding='utf-8')
    baseline=evaluate_policy(None,args.episodios_eval,100000)
    (folder/'referencia_sin_movimiento.json').write_text(json.dumps(baseline,indent=2),encoding='utf-8')
    callback=SaveAndEvaluate(folder,args.evaluar_cada,args.episodios_eval,args.tensorboard)
    callback.best=(initial['success_rate'],-initial['mean_final_distance_mm'])
    model.save(folder/'mejor.zip')
    interrupted=False
    try:
        model.learn(total_timesteps=args.pasos,callback=callback,reset_num_timesteps=not bool(args.reanudar))
    except KeyboardInterrupt:
        interrupted=True;print('Interrupcion recibida; guardando progreso...',flush=True)
    finally:
        model.save(folder/'final.zip');model.save_replay_buffer(folder/'replay.pkl')
        env.close()
    final=evaluate_policy(model,args.episodios_eval,100000)
    if args.tensorboard:log_evaluation(model,final,model.num_timesteps)
    (folder/'evaluacion_final.json').write_text(json.dumps(final,indent=2),encoding='utf-8')
    rank=(final['success_rate'],-final['mean_final_distance_mm'])
    if rank>=callback.best:model.save(folder/'mejor.zip')
    summary={'steps_total':model.num_timesteps,'gradient_updates_total':model._n_updates,'interrupted':interrupted,
             'initial_success_rate':initial['success_rate'],'final_success_rate':final['success_rate'],
             'initial_final_distance_mm':initial['mean_final_distance_mm'],
             'final_final_distance_mm':final['mean_final_distance_mm'],
             'model':str(folder/'final.zip'),'replay':str(folder/'replay.pkl')}
    (folder/'resumen.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
    print(json.dumps(summary,indent=2),flush=True)
    print('Evaluacion con metas nuevas: python evaluar_sac.py "'+str(folder/'final.zip')+'" --episodios 20')
    print('Para ver la politica: agrega --ver al comando anterior.')
    if args.tensorboard:
        model.logger.close()
        print('Panel de graficas: python ver_tensorboard.py')
if __name__=='__main__':main()
