"""Expand road-user training using manually reviewed e4 and training-only object cutouts."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import random
import shutil
import zipfile
import cv2
import numpy as np
from PIL import Image
import io
import yaml
from sly_lane_following.stop_yolo import road_user_image

def make_box(cls,points,w,h):
    x,y,X,Y=map(float,points)
    if not (0<=x<X<=w and 0<=y<Y<=h):
        raise ValueError(points)
    return dict(cls=cls,xyxy=[x,y,X,Y],difficulty='small' if Y-y<24 else ('clipped' if min(x,y)<=1 or X>=w-1 or Y>=h-1 else 'clear'))

def yolo(g,w,h):
    x,y,X,Y=g['xyxy']
    return f"{g['cls']} {(x+X)/(2*w):.6f} {(y+Y)/(2*h):.6f} {(X-x)/w:.6f} {(Y-y)/h:.6f}"

def illumination(im,rng):
    h,w=im.shape[:2]; yy,xx=np.mgrid[0:h,0:w]/np.array([h,w])[:,None,None]
    illumination=np.full((h,w),rng.uniform(.035,.17),np.float32)
    for x in (rng.uniform(.22,.45),rng.uniform(.55,.78)):
        illumination+=rng.uniform(.25,.55)*np.exp(-.5*((xx-x)/rng.uniform(.16,.30))**2-.5*((yy-rng.uniform(.72,.9))/.16)**2)
    return np.rint(255*np.clip((im/255.)**rng.uniform(1.1,1.6)*illumination[...,None],0,1)).astype('uint8')

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);a=p.parse_args()
    root=a.root.resolve();u=root/'road_users';v=u/'v2';dataset=v/'dataset'
    dataset.mkdir(exist_ok=False);rng=random.Random(484)
    for split in ('train','val','test','extra'):
        for kind in ('images','labels'):(dataset/kind/split).mkdir(parents=True)
    rows=[];train=[]
    def write(uid,split,source,group,im,boxes,provenance,source_file=None):
        h,w=im.shape[:2];path=dataset/'images'/split/(uid+'.png')
        if not cv2.imwrite(str(path),road_user_image(im)):raise IOError(path)
        (dataset/'labels'/split/(uid+'.txt')).write_text(''.join(yolo(g,w,h)+'\n' for g in boxes))
        rows.append(dict(uid=uid,split=split,source=source,group=group,path=str(path),
                         source_image=str(source_file.resolve()) if source_file else str(path),boxes=boxes,
                         sha256=sha256(path.read_bytes()).hexdigest(),width=w,height=h,provenance=provenance))
        if split=='train':train.append(str(path))
    original=json.loads((u/'isolated_dataset/manifest.json').read_text())
    for r in original:
        f=Path(r['source_image'])
        write(r['uid'],r['split'],r['source'],r['group'],cv2.imread(str(f)),r['boxes'],'Original reviewed split',f)
        if r['split']=='train' and r['source']!='gazebo':train.append(rows[-1]['path'])
    def annotate(group,ii,boxarrays,cls,split='train'):
        for idx,boxes in zip(ii,boxarrays,strict=True):
            f=v/'extra'/group/f'{idx:04}_raw.jpg';im=cv2.imread(str(f));h,w=im.shape[:2]
            label=[make_box(cls,[min(w if k%2==0 else h,max(0,round(c*1.6))) for k,c in enumerate(b)],w,h) for b in boxes]
            write('extra_'+group+'_'+str(idx),split,'e4_'+group,group+'_extension' if split=='train' else group+'_unseen_clip',im,label,'Reviewed RGB and shadow-lifted full-frame overlay; coordinates authored on 480x300 grid',f)
    night={395:(0,158,19,300),410:(0,147,73,300),420:(0,147,83,300),440:(49,145,116,300),460:(95,142,163,288),478:(132,143,194,267),542:(199,147,264,245),600:(210,147,276,245),770:(208,143,275,242),950:(221,145,258,231),1130:(218,145,273,234),1350:(221,144,272,238),1650:(221,148,276,242),1850:(215,148,276,254),2010:(216,148,276,252)}
    nh={2110:(216,149,275,242),2210:(216,149,275,243),2310:(218,149,275,243),2410:(219,149,275,243),2510:(218,149,275,243),2610:(216,149,274,243),2710:(216,149,274,243)}
    annotate('night1',night,[[b] for b in night.values()],0)
    annotate('night1',nh,[[b] for b in nh.values()],0,'extra')
    day={18:(112,151,129,180),70:(108,157,127,180),130:(102,162,122,184),171:(73,163,97,191)}
    annotate('day',day,[[b] for b in day.values()],0)
    cones={
        386:[(128,163,135,174),(150,164,157,176),(179,166,186,177),(216,166,222,179),(245,166,253,178)],
        461:[(133,163,140,177),(158,165,166,181),(189,167,199,182),(237,167,245,183),(276,169,285,184)],
        578:[(171,170,181,186),(203,172,214,191),(252,177,265,200),(332,183,350,210),(413,188,428,214)],
        628:[(179,174,190,193),(217,178,230,201),(283,184,297,218),(399,199,421,235)],
        712:[(292,188,308,217),(365,202,385,245)],
        1380:[(52,171,59,186),(85,172,93,187),(127,173,136,190),(180,172,188,187),(223,171,231,186)],
        1460:[(168,169,177,186),(200,169,209,190),(249,176,259,196),(323,182,340,204),(396,184,407,207)],
        1495:[(162,173,171,193),(199,177,210,200),(258,183,272,211),(357,190,377,223),(456,194,473,228)],
        1534:[(210,181,222,203),(255,186,271,218),(346,201,369,245)],
        1572:[(340,191,355,224),(429,208,455,260)]}
    annotate('day',cones,cones.values(),1)
    source_bgs=[r for r in rows if r['split']=='train' and r['source'] in ('oak_front_image','e4_day') and not r['boxes']]
    cutouts=[]
    ext=v/'street_work'
    for item in json.loads((ext/'manifest.json').read_text()):
        if item['split']!='train':continue
        im=cv2.imread(str(ext/item['file']));h,w=im.shape[:2]
        for c,x,y,bw,bh in item['boxes_yolo']:
            if c!=1 or min(bw*w,bh*h)<15:continue
            X,Y=int(min(w,(x+bw/2)*w)),int(min(h,(y+bh/2)*h));x,y=int(max(0,(x-bw/2)*w)),int(max(0,(y-bh/2)*h))
            crop=im[y:Y,x:X].copy();ch,cw=crop.shape[:2]
            if min(ch,cw)<5 or cw>ch*1.5:continue
            # Conservative silhouette; surrounding workers are not labelled as negative.
            mask=np.zeros((ch,cw),np.uint8)
            cv2.fillConvexPoly(mask,np.int32(np.array([[.4,.01],[.60,.01],[.83,.77],[1,.86],[.98,.98],[.03,.98],[0,.84],[.2,.76]])*[cw-1,ch-1]),255)
            cutouts.append((crop,mask,'Roboflow100:'+item['source_id'],1))
    penn=zipfile.ZipFile(v/'PennFudanPed.zip')
    imgs=sorted(k for k in penn.namelist() if k.startswith('PennFudanPed/PNGImages/') and k.endswith('.png'))
    for i,f in enumerate(imgs):
        uid=Path(f).stem;im=cv2.imdecode(np.frombuffer(penn.read(f),np.uint8),cv2.IMREAD_COLOR)
        mask=np.array(Image.open(io.BytesIO(penn.read('PennFudanPed/PedMasks/'+uid+'_mask.png'))))
        h,w=mask.shape;boxes=[]
        for idx in np.unique(mask):
            if idx==0:continue
            yy,xx=np.where(mask==idx);x,y,X,Y=int(min(xx)),int(min(yy)),int(max(xx)+1),int(max(yy)+1)
            boxes.append(make_box(0,[x,y,X,Y],w,h))
            if uid.startswith('Penn') and i%2==0:
                cutouts.append((im[y:Y,x:X].copy(),np.uint8(mask[y:Y,x:X]==idx)*255,'Penn-Fudan:'+uid,0))
        if uid.startswith('Penn') and i%3==0:
            write(uid,'train','Penn-Fudan','Penn-campus',im,boxes,'Penn-Fudan hand-labelled instance mask, Penn location')
        if uid.startswith('Fudan') and i%4==0:
            write(uid,'extra','Penn-Fudan','Fudan-campus',im,boxes,'Fudan location withheld from all training')
    people=[it for it in cutouts if it[3]==0];cones=[it for it in cutouts if it[3]==1]
    for i in range(120):
        bg=rng.choice(source_bgs);im=cv2.imread(bg['source_image']);h,w=im.shape[:2];boxes=[];origins=[]
        for b,(crop,mask,origin,cls) in enumerate([rng.choice(people),rng.choice(cones),rng.choice(cones)]):
            H=rng.randint(32,142) if cls==0 else rng.randint(16,85);W=max(4,round(H*crop.shape[1]/crop.shape[0]))
            x=rng.randint(int(.02*w+b*.32*w),int((.28+b*.32)*w)-min(W,72));x=min(x,w-W)
            y=int(h*.53+(H*.30 if cls==0 else H*.8))+rng.randint(-9,19)
            y=min(h-H,max(5,y));patch=cv2.resize(crop,(W,H));alpha=cv2.resize(mask,(W,H)).astype(np.float32)[...,None]/255.
            patch=np.clip(patch*rng.uniform(.45,.88),0,255)
            im[y:y+H,x:x+W]=np.rint(im[y:y+H,x:x+W]*(1-alpha)+patch*alpha).astype(np.uint8)
            boxes.append(make_box(cls,[x,y,x+W,y+H],w,h));origins.append(origin)
        if i%2:im=illumination(im,rng)
        write(f'campus_composite_{i:03}','train','composite','training_sources_only',im,boxes,[bg['uid'],*origins])
    for r in original:
        if r['split']=='train' and r['source']=='oak_front_image' and r['boxes']:
            f=Path(r['source_image'])
            for variant in range(2):
                write(f"dark_{r['uid']}_{variant}",'train','e4_dark','training_sources_only',
                      illumination(cv2.imread(str(f)),rng),r['boxes'],[r['uid'],'synthetic headlights'])
    (dataset/'manifest.json').write_text(json.dumps(rows,indent=1)+'\n')
    (dataset/'train.txt').write_text('\n'.join(train)+'\n')
    (dataset/'data.yaml').write_text(yaml.safe_dump(dict(path=str(dataset),train='train.txt',val='images/val',test='images/test',names={0:'person',1:'traffic_cone'}),sort_keys=False))
    print(Counter((r['split'],r['source']) for r in rows))

if __name__=='__main__':main()
