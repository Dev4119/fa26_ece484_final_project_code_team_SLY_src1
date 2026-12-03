"""Record the source files imported by this driving process, then run its normal entry point."""
import hashlib
import importlib
import json
import sys
from pathlib import Path


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    role, output, *ros_args = sys.argv[1:]
    name = {'lane': 'node', 'objects': 'm4_objects', 'adapter': 'm4_adapter'}[role]
    sys.argv = [name, *ros_args]
    module = importlib.import_module('sly_lane_following.' + name)
    sources = {}
    for key, loaded in sorted(sys.modules.items()):
        if key.startswith('sly_lane_following.') and getattr(loaded, '__file__', None):
            path = Path(loaded.__file__).resolve()
            sources[key] = dict(path=str(path), sha256=digest(path))
    report = dict(python=sys.executable, module=name, sources=sources, ros_args=ros_args)
    (Path(output) / (role + '_imports.json')).write_text(json.dumps(report, indent=2))
    module.main()


if __name__ == '__main__':
    main()
