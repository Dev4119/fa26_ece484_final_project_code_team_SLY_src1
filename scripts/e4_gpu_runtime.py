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
