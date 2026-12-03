#!/usr/bin/env python3
"""Cache the pinned, textured OSRF Gazebo people for the M4 experiment."""
import argparse
import concurrent.futures
import hashlib
import json
from pathlib import Path
import urllib.request
import xml.etree.ElementTree as ET


UPSTREAM = 'https://raw.githubusercontent.com/osrf/gazebo_models/8163eb4b5e7e21985c6591d1c0bfb56468c0093f'


def fetch(work):
    root, name = work
    dest = root / name
    dest.parent.mkdir(parents=True,exist_ok=True)
    if not dest.is_file():
        data = urllib.request.urlopen(f'{UPSTREAM}/{name}',timeout=50).read()
        tmp = dest.with_suffix(dest.suffix + '.part')
        tmp.write_bytes(data)
        tmp.replace(dest)
    return name, hashlib.sha256(dest.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory', type=Path)
    root = p.parse_args().directory
    names = ['LICENSE'] + [f'person_{pose}/{name}' for pose in ('standing','walking')
             for name in ('model.config', 'model.sdf', f'meshes/{pose}.dae')]
    def pool(names):
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as e:
            return dict(e.map(fetch, [(root,n) for n in sorted(set(names))]))
    hashes = pool(names)
    textures=[]
    for pose in ('standing','walking'):
        path = root/f'person_{pose}/meshes/{pose}.dae'
        for im in ET.parse(path).findall('.//{*}library_images/{*}image/{*}init_from'):
            textures.append(f'person_{pose}/materials/textures/{Path(im.text).name}')
    hashes.update(pool(textures))
    (root/'source.json').write_text(json.dumps(dict(upstream=UPSTREAM,sha256=hashes),indent=2)+'\n')
    print('Cached',len(hashes),'files in',root,flush=True)


if __name__ == '__main__':
    main()

