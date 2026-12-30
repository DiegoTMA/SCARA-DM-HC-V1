"""Long SAC runs with explicit total steps, CPU/CUDA and immutable checkpoint pairs."""
import argparse,datetime,hashlib,importlib.metadata,json,os,platform,shutil,time,uuid
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.monitor import Monitor
from scara_env import ScaraReachEnv,env_manifest
from evaluar_sac import evaluate_policy,check_compatibility
from entrenar_sac import log_evaluation
HERE=Path(__file__).resolve().parent

def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()

def atomic_json(path,value):
    tmp=path.with_name('.tmp_'+uuid.uuid4().hex[:12])
    tmp.write_text(json.dumps(value,indent=2),encoding='utf-8')
    os.replace(tmp,path)

def check_pair(path):
    index=path.parent/'integridad_checkpoint.json'
    if index.exists():
        data=json.loads(index.read_text(encoding='utf-8'))
        for name,expected in data['sha256'].items():
            if Path(name).name!=name or digest(path.parent/name)!=expected:
                raise ValueError('Checkpoint incompleto o alterado: '+str(path.parent))
    return index.exists()

def save_pair(model,folder,kind):
    if shutil.disk_usage(folder).free<1024**3:
        raise OSError('Menos de1GiB libre; conservar checkpoints previos y liberar espacio.')
    root=folder/'checkpoints';root.mkdir(exist_ok=True)
    name=f'paso_{model.num_timesteps:09d}_{kind}'
    target=root/name
    if target.exists():raise FileExistsError(target)
    stage=root/('.parcial_'+uuid.uuid4().hex[:12])
    stage.mkdir()
    model.save(stage/'final.zip');model.save_replay_buffer(stage/'replay.pkl')
    shutil.copyfile(folder/'configuracion.json',stage/'configuracion.json')
    names=['final.zip','replay.pkl','configuracion.json']
    atomic_json(stage/'integridad_checkpoint.json',{
        'steps':model.num_timesteps,'gradient_updates':model._n_updates,
        'sha256':{n:digest(stage/n) for n in names},
        'scope':'Matched model, optimizer and replay. Resume restarts episode/RNG, not bit-exact.'})
    stage.rename(target)
    atomic_json(folder/'ultimo_checkpoint.json',{'steps':model.num_timesteps,'model':(target/'final.zip').relative_to(folder).as_posix()})
    print('Checkpoint completo:',target,flush=True)
    return target/'final.zip'

class Progress(BaseCallback):
    def __init__(self,folder,save_every,eval_every,episodes,tensorboard,target):
        super().__init__();self.folder=folder;self.save_every=save_every;self.eval_every=eval_every
        self.episodes=episodes;self.tensorboard=tensorboard;self.target=target
        self.best=(-1.,-float('inf'));self.distance=[]
    def _on_training_start(self):self.start_step=self.num_timesteps;self.clock=time.perf_counter()
    def _on_step(self):
        if self.tensorboard and self.n_calls%200==0:
            self.logger.record('time/gradient_updates',self.model._n_updates)
            self.logger.dump(step=self.num_timesteps)
        if self.n_calls%1000==0:
            seconds=time.perf_counter()-self.clock
            rate=(self.num_timesteps-self.start_step)/max(seconds,1e-9)
            eta=(self.target-self.num_timesteps)/max(rate,1e-9)/3600
            print(f'SAC: {self.num_timesteps}/{self.target} pasos; {seconds:.1f}s; {rate:.1f} pasos/s; restante aproximado {eta:.2f}h',flush=True)
        return True
    def _on_rollout_end(self):
        # SB3 has stored this rollout in replay before publishing the pair.
        if self.n_calls%self.save_every==0:save_pair(self.model,self.folder,'periodico')
        if self.n_calls%self.eval_every==0:
            r=evaluate_policy(self.model,self.episodes,100000)
            r['training_steps']=self.num_timesteps
            if self.tensorboard:log_evaluation(self.model,r,self.num_timesteps)
            with (self.folder/'evaluaciones.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(r)+'\n')
            rank=(r['success_rate'],-r['mean_final_distance_mm'])
            if rank>self.best:
                self.best=rank;self.model.save(self.folder/'mejor.zip')
                atomic_json(self.folder/'mejor_evaluacion.json',r)
            print(f"Evaluacion: {r['success_rate']*100:.1f}% exito; {r['mean_final_distance_mm']:.2f}mm",flush=True)
        return True

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pasos-totales',type=int,required=True,help='Target accumulated actions, not additional actions')
    p.add_argument('--reanudar',type=Path)
    p.add_argument('--device',choices=['cpu','cuda'],default='cpu')
    p.add_argument('--hilos',type=int,default=1)
    p.add_argument('--semilla',type=int,default=42)
    p.add_argument('--guardar-cada',type=int,default=200000)
    p.add_argument('--evaluar-cada',type=int,default=50000)
    p.add_argument('--episodios-eval',type=int,default=20)
    p.add_argument('--tensorboard',action='store_true')
    p.add_argument('--salida',type=Path)
    args=p.parse_args()
    if min(args.pasos_totales,args.hilos,args.guardar_cada,args.evaluar_cada,args.episodios_eval)<1:p.error('Los contadores deben ser positivos')
    if args.device=='cuda':
        if not torch.cuda.is_available():p.error('CUDA no disponible. Revisar PyTorch/controlador o usar --device cpu.')
        # Test a real operation. Detection alone does not prove the GPU kernel is supported.
        try:
            x=torch.ones((32,32),device='cuda');(x@x).sum().item();torch.cuda.synchronize()
        except Exception as error:p.error('CUDA detectada pero falla al ejecutar: '+str(error))
    torch.set_num_threads(args.hilos)
    if args.tensorboard:
        try:import tensorboard
        except ImportError:p.error('Instalar requirements-tensorboard.txt')
    folder=(args.salida or HERE/'entrenamientos'/datetime.datetime.now().strftime('largo_%Y%m%d_%H%M%S_%f')).resolve()
    if folder.exists() and any(folder.iterdir()):p.error('La carpeta de salida debe ser nueva o vacia.')
    folder.mkdir(parents=True,exist_ok=True)
    if shutil.disk_usage(folder).free<1024**3:p.error('Hace falta al menos1GiB libre para guardar; reservar mucho mas para millones de pasos.')
    env=Monitor(ScaraReachEnv(),str(folder/'monitor.csv'),info_keywords=('is_success','distance_m'))
    if args.reanudar:
        resume=args.reanudar.resolve();check_compatibility(resume.parent);check_pair(resume)
        if resume.name not in ('final.zip','ultimo.zip'):p.error('Reanudar final.zip o ultimo.zip con su replay y configuracion.')
        replay=resume.parent/('replay_ultimo.pkl' if resume.name=='ultimo.zip' else 'replay.pkl')
        if not replay.exists():p.error('Falta la memoria de experiencias correspondiente: '+str(replay))
        model=SAC.load(str(resume),env=env,device=args.device)
        model.load_replay_buffer(str(replay));model.set_random_seed(args.semilla)
    else:
        model=SAC('MlpPolicy',env,learning_rate=3e-4,buffer_size=1000000,learning_starts=512,
                  batch_size=128,tau=.005,gamma=.99,train_freq=1,gradient_steps=1,ent_coef='auto',
                  policy_kwargs={'net_arch':[128,128]},device=args.device,verbose=0,seed=args.semilla)
    initial_step=model.num_timesteps;additional=args.pasos_totales-initial_step
    if additional<=0:env.close();p.error(f'El modelo ya tiene {initial_step} pasos; el total debe ser mayor.')
    if args.tensorboard:
        from stable_baselines3.common.logger import configure
        model.set_logger(configure(str(folder/'tensorboard'),['tensorboard']))
    config={'algorithm':'SAC','environment':env_manifest(),'resume_from':str(args.reanudar) if args.reanudar else None,
            'initial_steps':initial_step,'target_total_steps':args.pasos_totales,'requested_additional_steps':additional,
            'device':str(model.device),'torch_threads':torch.get_num_threads(),'seed':args.semilla,
            'save_every_new_steps':args.guardar_cada,'evaluate_every_new_steps':args.evaluar_cada,'eval_episodes':args.episodios_eval,
            'versions':{n:importlib.metadata.version(n) for n in ['mujoco','gymnasium','stable-baselines3','torch','numpy']},
            'python':platform.python_version(),'platform':platform.platform(),
            'hyperparameters':{'learning_rate':str(model.learning_rate),'buffer_size':model.buffer_size,'batch_size':model.batch_size,
                               'gamma':model.gamma,'tau':model.tau,'train_freq':str(model.train_freq),'gradient_steps':model.gradient_steps,
                               'net_arch':model.policy.net_arch},
            'limitations':'Reach only; no grasp, contacts, camera or physical robot validation.'}
    atomic_json(folder/'configuracion.json',config)
    import subprocess,sys
    freeze=subprocess.run([sys.executable,'-m','pip','freeze'],capture_output=True,text=True)
    (folder/'versiones_instaladas.txt').write_text(freeze.stdout,encoding='utf-8')
    print('Carpeta:',folder,flush=True)
    print(f'Inicio:{initial_step}; nuevos:{additional}; total objetivo:{args.pasos_totales}; dispositivo:{model.device}.',flush=True)
    print('Primero se evalua la politica; puede tardar sin imprimir avances.',flush=True)
    initial=evaluate_policy(model,args.episodios_eval,100000)
    atomic_json(folder/'evaluacion_inicial.json',initial)
    if args.tensorboard:log_evaluation(model,initial,initial_step)
    callback=Progress(folder,args.guardar_cada,args.evaluar_cada,args.episodios_eval,args.tensorboard,args.pasos_totales)
    callback.best=(initial['success_rate'],-initial['mean_final_distance_mm'])
    model.save(folder/'mejor.zip');atomic_json(folder/'mejor_evaluacion.json',initial)
    interrupted=False;started=time.perf_counter()
    try:model.learn(total_timesteps=additional,callback=callback,reset_num_timesteps=not bool(args.reanudar))
    except KeyboardInterrupt:interrupted=True;print('Interrupcion recibida; guardando. Esperar...',flush=True)
    finally:
        checkpoint=save_pair(model,folder,'interrumpido' if interrupted else 'final')
        env.close()
    seconds=time.perf_counter()-started
    final=evaluate_policy(model,args.episodios_eval,100000)
    atomic_json(folder/'evaluacion_final.json',final)
    if args.tensorboard:log_evaluation(model,final,model.num_timesteps)
    if (final['success_rate'],-final['mean_final_distance_mm'])>=callback.best:
        model.save(folder/'mejor.zip');atomic_json(folder/'mejor_evaluacion.json',final)
    summary={'initial_steps':initial_step,'steps_total':model.num_timesteps,'new_steps':model.num_timesteps-initial_step,
             'gradient_updates_total':model._n_updates,'interrupted':interrupted,'training_and_periodic_eval_wall_s':seconds,
             'effective_new_steps_per_s':(model.num_timesteps-initial_step)/seconds,
             'final_success_rate':final['success_rate'],'final_distance_mm':final['mean_final_distance_mm'],
             'resume_model':str(checkpoint),'replay':str(checkpoint.parent/'replay.pkl')}
    atomic_json(folder/'resumen.json',summary)
    print(json.dumps(summary,indent=2),flush=True)
    print('Reanudar desde:',checkpoint,flush=True)
    if args.tensorboard:model.logger.close()
if __name__=='__main__':main()
