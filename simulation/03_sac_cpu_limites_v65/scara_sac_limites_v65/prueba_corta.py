"""Short CPU-only SAC + MuJoCo test, with verification and saved timing."""
import argparse,datetime,json,runpy,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tensorboard',action='store_true',help='Record curves for the browser dashboard')
    parser.add_argument('--salida',type=Path,help='Optional new/empty result directory')
    args=parser.parse_args()
    folder=(args.salida if args.salida else HERE/'entrenamientos'/datetime.datetime.now().strftime('prueba_corta_%Y%m%d_%H%M%S_%f')).resolve()
    print('PRUEBA CORTA: SAC + FISICA MUJOCO',flush=True)
    print('CPU, un hilo de PyTorch, sin visor. 2000 acciones y 2 episodios por evaluacion.',flush=True)
    print('Incluye 512 pasos iniciales de exploracion y luego actualizaciones SAC.',flush=True)
    started=time.perf_counter()
    print('\n1/2: comprobando entorno...',flush=True)
    runpy.run_path(str(HERE/'verificar_entorno.py'),run_name='__main__')
    print('\n2/2: entrenando SAC durante 2000 pasos...',flush=True)
    original_argv=sys.argv[:]
    try:
        sys.argv=[str(HERE/'entrenar_sac.py'),'--pasos','2000','--evaluar-cada','10000',
                  '--episodios-eval','2','--salida',str(folder)]
        if args.tensorboard:
            sys.argv+=['--tensorboard']
            sys.argv[sys.argv.index('--evaluar-cada')+1]='1000'
        runpy.run_path(str(HERE/'entrenar_sac.py'),run_name='__main__')
    finally:sys.argv=original_argv
    summary=json.loads((folder/'resumen.json').read_text())
    if not summary['interrupted']:
        if summary['steps_total']!=2000 or summary['gradient_updates_total']!=1488:
            raise RuntimeError('Unexpected counts; inspect the saved summary before increasing training length')
    report={'duration_wall_seconds_including_checks_and_evaluation':time.perf_counter()-started,
            'summary':summary,'physics':'MuJoCo, 20 substeps of 0.002s per SAC action',
            'device':'cpu','purpose':'Integration/timing test, not a trained solution.'}
    (folder/'prueba_corta.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print('\nRESUMEN DE LA PRUEBA CORTA',flush=True)
    print(f"Tiempo total: {report['duration_wall_seconds_including_checks_and_evaluation']:.1f} s (incluye comprobaciones y evaluaciones).")
    print('Pasos SAC:',summary['steps_total'])
    print('Actualizaciones de redes:',summary['gradient_updates_total'])
    print('Exito final:',str(round(summary['final_success_rate']*100,1))+'%')
    print('Politica guardada:',folder/'final.zip')
    print('Memoria para continuar:',folder/'replay.pkl')
    print('Esta prueba verifica integracion y guardado; 2000 pasos no garantizan resolver la tarea.')
    print('Comparte este resumen antes de ampliar el entrenamiento.')
if __name__=='__main__':main()
