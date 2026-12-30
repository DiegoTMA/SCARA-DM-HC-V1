"""Open TensorBoard's local server for this project's runs (no training)."""
import argparse,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--puerto',type=int,default=6007)
    p.add_argument('--logs',type=Path,default=HERE/'entrenamientos')
    args=p.parse_args()
    if not 1024<=args.puerto<=65535:p.error('Use a port from 1024 to 65535')
    try:from tensorboard import main as tb_main
    except ImportError:raise SystemExit('Instala primero: python -m pip install tensorboard==2.20.0')
    args.logs.mkdir(parents=True,exist_ok=True)
    print('Panel local: http://localhost:'+str(args.puerto),flush=True)
    print('Deja esta terminal abierta. Ctrl+C cierra el panel, no borra las graficas.',flush=True)
    print('Si aun no hay graficas: ejecuta prueba_corta.py --tensorboard en otra terminal.',flush=True)
    sys.argv=['tensorboard','--logdir',str(args.logs.resolve()),'--host','127.0.0.1','--port',str(args.puerto),'--load_fast','false']
    tb_main.run_main()
if __name__=='__main__':main()
