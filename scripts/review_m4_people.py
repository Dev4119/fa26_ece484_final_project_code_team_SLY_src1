"""Review additional native frames from a development-only e4 capture by coordinate grids."""
import argparse, json
from pathlib import Path
import cv2
import numpy as np
from m4_detect_bag import images
IDX=[2801,2841,2878,2912,2974,3036,3079,3110,3202,3243,3295,3340,3410,3490,3580,3660,3720,3770,3850,3880,3934,3978,4034,4068]
def main():
    p=argparse.ArgumentParser();p.add_argument('bag',type=Path);p.add_argument('out',type=Path);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    tiles=[]
    for idx,t,_,img in images(a.bag,set(IDX),{}):
        cv2.imwrite(str(a.out/f'{idx}.png'),img)
        lut=np.uint8(np.rint(255*(np.arange(256)/255)**.34))
        vis=cv2.LUT(img,lut);ox=180 if idx<3980 else 64;oy=198
        vis=vis[oy:,ox:ox+360].copy()
        for yy in range(220,480,20):
            cv2.line(vis,(0,yy-oy),(359,yy-oy),(75,75,75),1)
            cv2.putText(vis,str(yy),(1,yy-oy-1),0,.30,(255,255,255),1,cv2.LINE_AA)
        for xx in range(ox+20,ox+360,20):
            cv2.line(vis,(xx-ox,0),(xx-ox,282),(65,65,65),1)
            cv2.putText(vis,str(xx),(xx-ox-7,22),0,.29,(255,255,255),1,cv2.LINE_AA)
        cv2.putText(vis,str(idx),(5,13),0,.45,(60,255,95),1,cv2.LINE_AA)
        tiles.append(vis)
    for i in range(0,len(tiles),6):
        chunk=tiles[i:i+6];panel=np.vstack([np.hstack(chunk[:3]),np.hstack(chunk[3:])]);cv2.imwrite(str(a.out/f'review_{i//6}.jpg'),panel)
if __name__=='__main__':main()
