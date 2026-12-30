"""Verifica la entrega sin modificarla; --pruebas usa una copia temporal."""
import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pruebas',action='store_true')
    parser.add_argument('--informe',type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    manifest = json.loads((root/'MANIFEST.json').read_text(encoding='utf-8'))
    errors = []
    for item in manifest['files']:
        path = (root/item['path']).resolve()
        if not path.is_relative_to(root):
            errors.append('Ruta fuera de la entrega: '+item['path'])
            continue
        if not path.is_file():
            errors.append('Falta: '+item['path'])
        elif path.stat().st_size!=item['bytes'] or hashlib.sha256(path.read_bytes()).hexdigest()!=item['sha256']:
            errors.append('Hash/tamano distinto: '+item['path'])
    syntax = 0
    for path in root.rglob('*.py'):
        if any(p in ['.venv','__pycache__'] for p in path.relative_to(root).parts):
            continue
        try:
            ast.parse(path.read_text(encoding='utf-8-sig'),filename=str(path))
            syntax += 1
        except (SyntaxError,UnicodeError) as exc:
            errors.append(f'Sintaxis {path.relative_to(root)}: {exc}')
    resources = 0
    for path in (root/'simulacion').glob('*.xml'):
        try:
            tree = ET.parse(path)
            compiler = tree.getroot().find('compiler')
            meshdir = compiler.get('meshdir','') if compiler is not None else ''
            texturedir = compiler.get('texturedir','') if compiler is not None else ''
            for tag,directory in [('mesh',meshdir),('texture',texturedir)]:
                for element in tree.findall('.//'+tag):
                    name = element.get('file')
                    if name:
                        resources += 1
                        if not (path.parent/directory/name).is_file():
                            errors.append(f'Recurso ausente en {path.name}: {name}')
        except ET.ParseError as exc:
            errors.append(f'XML invalido {path.name}: {exc}')
    report = dict(status='passed_static_checks' if not errors else 'failed',
                  manifest_files=len(manifest['files']),python_files_parsed=syntax,
                  XML_file_references_checked=resources,errors=errors,
                  runtime_tests=dict(status='not_requested'))
    code = 1 if errors else 0
    if args.pruebas and not errors:
        try:
            import mujoco
            import numpy
            if not hasattr(mujoco,'MjModel'):
                raise ImportError('El modulo mujoco no contiene MjModel; instalacion incompleta o inaccesible.')
        except (ImportError,OSError) as exc:
            report['status']='static_checks_passed_runtime_unavailable'
            report['runtime_tests']=dict(status='not_run',reason=str(exc))
            code = 2
        else:
            temp = Path(tempfile.mkdtemp(prefix='scara_entrega_pruebas_'))
            copy = temp/'simulacion'
            shutil.copytree(root/'simulacion',copy,ignore=shutil.ignore_patterns('__pycache__'))
            env = os.environ.copy()
            env['PYTHONIOENCODING']='utf-8'
            tests = [('ver_articulaciones.py','--solo-verificar'),('ver_ceros.py','--solo-verificar'),
                     ('evaluar_geometria.py',),('simular_hombro.py','--solo-verificar'),
                     ('simular_codo.py','--solo-verificar'),('simular_z.py','--solo-verificar'),
                     ('comparar_controladores.py','--sin-visor')]
            results = []
            for test in tests:
                print('Prueba: '+' '.join(test),flush=True)
                try:
                    result = subprocess.run([sys.executable,*test],cwd=copy,env=env,
                                            capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=180)
                    results.append(dict(command=list(test),exit_code=result.returncode,
                                        stdout=result.stdout,stderr=result.stderr))
                except subprocess.TimeoutExpired:
                    results.append(dict(command=list(test),exit_code=None,error='Tiempo limite de 180 s excedido'))
            ok = all(r['exit_code']==0 for r in results)
            report['status']='passed' if ok else 'runtime_tests_failed'
            report['runtime_tests']=dict(status='passed' if ok else 'failed',results=results,
                                         temporary_copy=str(temp),mujoco=mujoco.__version__,numpy=numpy.__version__)
            code = 0 if ok else 1
    output = json.dumps(report,indent=2,ensure_ascii=False)+'\n'
    print(output)
    if args.informe:
        args.informe.parent.mkdir(parents=True,exist_ok=True)
        args.informe.write_text(output,encoding='utf-8')
    return code


if __name__=='__main__':
    raise SystemExit(main())
