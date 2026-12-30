"""Start a fresh CUDA-only SAC experiment; never load an older policy or replay."""
import argparse,runpy,shlex,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent

def training_args(test=False):
    return ['--pasos-totales',str(10000 if test else 20000000),'--device','cuda',
            '--hilos','1','--guardar-cada',str(5000 if test else 50000),
            '--evaluar-cada',str(5000 if test else 50000),
            '--episodios-eval',str(5 if test else 20),'--tensorboard']

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--prueba',action='store_true',help='Fresh CUDA timing run of 10000 actions')
    p.add_argument('--mostrar-comando',action='store_true',help='Print configuration without training')
    args=p.parse_args()
    argv=[str(HERE/'entrenar_largo.py')]+training_args(args.prueba)
    print('SAC desde CERO; sin cargar pesos ni replay anteriores.',flush=True)
    print('CUDA obligatoria: el entrenador se detiene si no puede ejecutar en GPU.',flush=True)
    print('Nueva carpeta de entrenamiento; las corridas anteriores se conservan.',flush=True)
    print(shlex.join([sys.executable]+argv),flush=True)
    if args.mostrar_comando:return
    sys.argv=argv
    runpy.run_path(str(HERE/'entrenar_largo.py'),run_name='__main__')
if __name__=='__main__':main()
