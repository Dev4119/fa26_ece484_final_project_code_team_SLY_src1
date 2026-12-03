"""Process-scoped library selection for the known GEM07 PyTorch wheel."""
from importlib import metadata, util
import os
from pathlib import Path


def inference_environment(local_cuda):
    if not local_cuda:
        return None
    spec = util.find_spec('torch')
    if not spec or not spec.origin or metadata.version('torch') != '1.13.1+cu117':
        raise RuntimeError('cuda-local requires the installed torch 1.13.1+cu117 wheel; use cuda for other versions.')
    lib = Path(spec.origin).resolve().parent / 'lib'
    for pattern in ('libcudnn*.so.8*', 'libcublasLt*.so.11*'):
        if not any(p.is_file() for p in lib.glob(pattern)):
            raise RuntimeError(f'Bundled {pattern} missing in {lib}; cuda-local cannot repair this installation.')
    # Retain ROS and driver library paths behind this wheel's private libraries.
    paths = [str(lib), *(p for p in os.getenv('LD_LIBRARY_PATH', '').split(os.pathsep)
                         if p and p != str(lib))]
    print(f'CUDA library preference for inference: {lib}', flush=True)
    return dict(os.environ, LD_LIBRARY_PATH=os.pathsep.join(paths))


def private_runtime():
    """Resolve only the wheel DSOs installed for this inference interpreter."""
    default=Path(os.getenv('XDG_DATA_HOME') or Path.home()/'.local/share')/'sly-gem07/cu128-py310'
    prefix=Path(os.environ.get('SLY_GPU_ENV',default))
    site=prefix/'lib/python3.10/site-packages'
    python=prefix/'bin/python'
    cublas=site/'nvidia/cublas/lib/libcublasLt.so.12'
    if not ((prefix/'.sly-cu128').is_file() and (prefix/'.installed').is_file()
            and python.is_file() and cublas.is_file()):
        raise RuntimeError(f'Incomplete GEM07 CUDA environment at {prefix}. Run bash scripts/e4.sh repair-gpu.')
    libs=[site/'torch/lib', *sorted(p for p in site.glob('nvidia/*/lib') if p.is_dir())]
    def prepend(paths, variable):
        return os.pathsep.join([*(str(p) for p in paths), *filter(None, os.getenv(variable,'').split(os.pathsep))])
    env=dict(os.environ,PYTHONNOUSERSITE='1',SLY_PRIVATE_GPU_PREFIX=str(prefix),
             PYTHONPATH=prepend([site],'PYTHONPATH'),
             LD_LIBRARY_PATH=prepend(libs,'LD_LIBRARY_PATH'))
    return str(python),env
