"""Highbay complete marked lap and collision control; evaluation metadata stays offline."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from m4_highbay_world import box, sign_face


ROOT = Path(__file__).resolve().parents[1]
BASE = Path('/workspace/gem_simulator/gem_gazebo/worlds/highbay_testbed.world')
PEOPLE = ROOT/'results/milestone4_stop_sign/assets/osrf_people'


def add_label(model, label):
    plugin = ET.SubElement(model, 'plugin', filename='gz-sim-label-system', name='gz::sim::systems::Label')
    ET.SubElement(plugin, 'label').text = str(label)


def person(world, name, style, x, y, yaw, z=.22):
    directory = PEOPLE/f'person_{style}'
    model = ET.parse(directory/'model.sdf').getroot().find('model')
    model.set('name',name)
    # The two OSRF models are distinct textured static poses. No crossing is scripted.
    ET.SubElement(model,'static').text='true'
    ET.SubElement(model,'pose').text=f'{x} {y} {z} 0 0 {yaw}'
    for mesh in model.iter('uri'):
        if mesh.text.startswith('model://'):
            mesh.text=(directory/'meshes'/f'{style}.dae').as_uri()
    add_label(model, 10)
    world.append(model)
    return dict(name=name,cls='person',style=style,pose=[x,y,z,0,0,yaw],label=10,
                mesh=f'osrf/gazebo_models/person_{style}',movement='stationary')


def make_cone(world,name,x,y,z=.14,yaw=0.):
    include=ET.SubElement(world,'include')
    ET.SubElement(include,'uri').text='model://construction_cone'
    ET.SubElement(include,'name').text=name
    ET.SubElement(include,'pose').text=f'{x} {y} {z} 0 0 {yaw}'
    add_label(include,20)
    return dict(name=name,cls='traffic_cone',pose=[x,y,z,0,0,yaw],label=20,
                mesh='Highbay construction_cone')


def add_stop(world,out,x,y,yaw=0.):
    link=box(world,'portable_stop_sign',(x,y,.97),(.045,.045,1.5),'.45 .45 .45 1',True)
    model=world.findall('model')[-1]
    model.find('pose').text=f'{x} {y} .97 0 0 {yaw}'
    visual=ET.SubElement(link,'visual',name='sign_face')
    ET.SubElement(visual,'pose').text='-.031 0 .67 0 0 0'
    ET.SubElement(ET.SubElement(ET.SubElement(visual,'geometry'),'mesh'),'uri').text=sign_face(out)
    collision=ET.SubElement(link,'collision',name='plate')
    ET.SubElement(collision,'pose').text='0 0 .67 0 0 0'
    ET.SubElement(ET.SubElement(ET.SubElement(collision,'geometry'),'box'),'size').text='.05 .61 .61'
    add_label(model,30)
    return dict(name='portable_stop_sign',cls='stop sign',pose=[x,y,1.64,0,0,yaw],label=30,
                dimensions_m=[.05,.62,.62],pose_reference='painted octagon center')


def camera(world, name, topic, pose, kind='camera', width=960, height=540, fov=1.25, fps=12):
    model=ET.SubElement(world,'model',name=name)
    ET.SubElement(model,'static').text='true'
    ET.SubElement(model,'pose').text=' '.join(map(str,pose))
    link=ET.SubElement(model,'link',name='observer')
    sensor=ET.SubElement(link,'sensor',name=name,type=kind)
    ET.SubElement(sensor,'always_on').text='true'
    ET.SubElement(sensor,'update_rate').text=str(fps)
    ET.SubElement(sensor,'topic').text=topic
    spec=ET.SubElement(sensor,'camera')
    ET.SubElement(spec,'horizontal_fov').text=str(fov)
    if kind=='boundingbox_camera':
        ET.SubElement(spec,'box_type').text='visible_2d'
    image=ET.SubElement(spec,'image')
    for k,v in [('width',width),('height',height),('format','R8G8B8')]:
        ET.SubElement(image,k).text=str(v)
    clip=ET.SubElement(spec,'clip')
    ET.SubElement(clip,'near').text='.1'
    ET.SubElement(clip,'far').text='160'
    return model


def get_world(base):
    tree=ET.parse(base)
    world=tree.getroot().find('world')
    world.find('physics/real_time_factor').text='0.6'
    cones=[]
    for include in world.findall('include'):
        if include.findtext('uri')=='model://construction_cone':
            coords=list(map(float,include.findtext('pose').split()))
            add_label(include,20)
            cones.append(dict(name=include.findtext('name'),cls='traffic_cone',pose=coords,label=20,
                              mesh='Highbay construction_cone',original_highbay=True))
    if len(cones)!=6:
        raise ValueError('Expected six original Highbay cones')
    return tree,world,cones


def build_world(out, case='lap', base=None):
    out=Path(out).resolve()
    out.mkdir(exist_ok=True,parents=True)
    tree,world,objects=get_world(Path(base or BASE))
    objects.extend([person(world,'observer_near_turn','standing',5.5,2.0,math.pi/2),
                    person(world,'observer_outer_curve','walking',11.2,-7.5,-2.1)])
    objects.append(add_stop(world,out,-17,-2))
    box(world,'stop_line',(-17,0,.225),(.15,2.8,.007),'.93 .93 .93 1')
    if case=='intrusion':
        objects.append(make_cone(world,'intruding_cone',-31.8,0.,.22))
    elif case!='lap':
        raise ValueError(f'Unknown scenario {case}')
    # Translate the textured walking-pose mesh on the sidewalk in simulation time.
    walking=world.find("model[@name='observer_outer_curve']")
    plugin=ROOT/'results/milestone4_stop_sign/assets/actor_build/libsly_roadside_walk.so'
    if not plugin.is_file():
        raise RuntimeError('Build sim/milestone4/roadside_actor before generating the lap world')
    ET.SubElement(walking,'plugin',filename=str(plugin),name='sly::RoadsideWalk')
    for item in objects:
        if item['name']=='observer_outer_curve':
            item['movement']='world y = initial_y + 0.8*sin(2*pi*t_sim/12), fixed walking pose'

    dest=out/'highbay_m4_lap.sdf'
    tree.write(dest,encoding='utf-8',xml_declaration=True)
    meta=out/'lap_scoring_geometry.json'
    meta.write_text(json.dumps(dict(case=case,real_time_factor=0.6,lap_start=[-8,0,0],intrusion_start=[-38,0,0],
                stop_line_x=-17,bumper_forward_m=1.442002,objects=objects, 
                qualification='observer/scorer only; model poses are spawning anchors, not visible per-frame bounding boxes',
                chase_camera=dict(name='sly_chase_camera',topic='/sly/record/chase',hfov_rad=1.25,
                                  width=960,height=540,offset_body_xy=[-5.5,0],base_link_z=3.8,pitch=.48)),indent=2)+'\n')
    return dest,meta


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation',choices=['build'])
    p.add_argument('out',type=Path)
    p.add_argument('--case',choices=['lap','intrusion'],default='lap')
    p.add_argument('--base',type=Path,default=BASE)
    a=p.parse_args()
    print(*build_world(a.out,a.case,a.base),sep='\n')

