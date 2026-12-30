"""Read-only report of Linux, Python, disk, NVIDIA and PyTorch CUDA availability."""
import json,platform,shutil,subprocess,sys
from pathlib import Path
r={'platform':platform.platform(),'python':sys.version,'executable':sys.executable,
   'free_disk_GiB':round(shutil.disk_usage(Path(__file__).resolve().parent).free/1024**3,2)}
if Path('/etc/os-release').exists():r['linux_release']=Path('/etc/os-release').read_text()
if shutil.which('nvidia-smi'):
    q=subprocess.run(['nvidia-smi'],capture_output=True,text=True,timeout=30)
    r['nvidia_smi']=q.stdout or q.stderr;r['nvidia_smi_returncode']=q.returncode
else:r['nvidia_smi']='Command not found; no driver changes were made.'
try:
    import torch
    r.update(torch_version=torch.__version__,torch_cuda_build=torch.version.cuda,cuda_available=torch.cuda.is_available())
    if torch.cuda.is_available():
        r['gpu']=torch.cuda.get_device_name(0);r['compute_capability']=torch.cuda.get_device_capability(0)
        r['compiled_cuda_arches']=torch.cuda.get_arch_list()
        try:
            x=torch.ones((32,32),device='cuda');r['cuda_kernel_result']=(x@x).sum().item();torch.cuda.synchronize()
            r['cuda_kernel_test_passed']=True
        except Exception as e:r['cuda_kernel_test_passed']=False;r['cuda_kernel_error']=str(e)
except ImportError:r['torch']='Not installed in this Python yet.'
print(json.dumps(r,indent=2,ensure_ascii=False))
