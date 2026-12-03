"""Recover exact original RGB pixels from the e4 SQLite recordings for lossless comparisons."""
import argparse
import json
from hashlib import sha256
from pathlib import Path
import cv2
from m4_detect_bag import images

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('dataset',type=Path);p.add_argument('bags',type=Path);p.add_argument('out', type=Path);p.add_argument('--training-only',action='store_true');a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=True)
    records=[r for r in json.loads((a.dataset/'manifest.json').read_text()) if (r['split']=='train' if a.training_only else r['split'] in ('test','val','extra'))]
    audit=[]
    for source,bag,uid_prefix in [('oak_front_image',a.bags/'oak_front_image','real0_'),
            ('run_20261118_200350',a.bags/'results1118/e4/run_20261118_200350','real1_'),
            ('run_20261118_200841',a.bags/'results1118/e4/run_20261118_200841','real2_'),
            ('e4_day',a.bags/'oak_front_image','extra_day_'),
            ('e4_night1',a.bags/'results1118/e4/run_20261118_200350','extra_night1_')]:
        group={int(r['uid'].removeprefix(uid_prefix)):r for r in records if r['source']==source}
        for frame,ts,_,im in images(bag,set(group),{} if 'run_' in bag.name else None):
            r=group[frame];f=(a.out/f"{r['uid']}.png").resolve();cv2.imwrite(str(f),im)
            if not (cv2.imread(str(f))==im).all(): raise ValueError('RGB changed in PNG round trip')
            r['source_image']=str(f);audit.append(dict(uid=r['uid'],stamp_ns=ts,decoded_bgr_sha256=sha256(im.tobytes()).hexdigest()))
    (a.out/'manifest.json').write_text(json.dumps(records,indent=1)+'\n')
    (a.out/'pixel_audit.json').write_text(json.dumps(audit,indent=1)+'\n')
if __name__=='__main__':main()
