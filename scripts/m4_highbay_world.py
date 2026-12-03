"""Generate an isolated Milestone 4 fixture from the installed Highbay world."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def box(world, name, xyz, size, color, collision=False):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = ' '.join(map(str, [*xyz, 0, 0, 0]))
    link = ET.SubElement(model, 'link', name='body')
    for tag in (['visual', 'collision'] if collision else ['visual']):
        item = ET.SubElement(link, tag, name=tag)
        geom = ET.SubElement(ET.SubElement(item, 'geometry'), 'box')
        ET.SubElement(geom, 'size').text = ' '.join(map(str, size))
        if tag == 'visual':
            mat = ET.SubElement(item, 'material')
            for key in ('ambient', 'diffuse'):
                ET.SubElement(mat, key).text = color
    return link


def sign_face(directory):
    """Real-sized plate with UVs on the front octagon of the OSRF texture atlas."""
    from math import cos, sin, pi
    vertices, uv = [], []
    for i in range(8):
        theta = (2*i+1)*pi/8
        u, v = cos(theta)/cos(pi/8), sin(theta)/cos(pi/8)
        vertices.extend([0, -.31*u, .31*v])
        uv.extend([(153 + 78*u)/260, 1 - (81 - 78*v)/260])
    indices = ' '.join(str(j) for i in range(1,7) for j in (0,0,0,i,i,i,i+1,i+1,i+1))
    def source(name, values, axes):
        return (f'<source id="{name}"><float_array id="{name}-a" count="{len(values)}">'
                + ' '.join(map(str, values)) + '</float_array><technique_common>'
                + f'<accessor source="#{name}-a" count="8" stride="{len(axes)}">'
                + ''.join(f'<param name="{axis}" type="float"/>' for axis in axes)
                + '</accessor></technique_common></source>')
    path = directory/'portable_face.dae'
    import shutil
    shutil.copyfile(Path(__file__).resolve().parents[1]/'sim/milestone4/StopSign_Diffuse.png',
                    directory/'StopSign_Diffuse.png')
    path.write_text('<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
                    '<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>'
                    '<library_images><image id="atlas"><init_from>StopSign_Diffuse.png</init_from></image></library_images>'
                    '<library_effects><effect id="paint"><profile_COMMON>'
                    '<newparam sid="surface"><surface type="2D"><init_from>atlas</init_from></surface></newparam>'
                    '<newparam sid="sampler"><sampler2D><source>surface</source></sampler2D></newparam>'
                    '<technique sid="standard"><lambert><diffuse><texture texture="sampler" texcoord="UVMap"/>'
                    '</diffuse></lambert></technique></profile_COMMON></effect></library_effects>'
                    '<library_materials><material id="material"><instance_effect url="#paint"/></material></library_materials>'
                    '<library_geometries><geometry id="face"><mesh>'
                    + source('pos', vertices, 'XYZ') + source('uv', uv, 'ST') + source('norm', [-1,0,0]*8, 'XYZ')
                    + '<vertices id="vertices"><input semantic="POSITION" source="#pos"/></vertices>'
                    + '<triangles count="6" material="signMat"><input semantic="VERTEX" source="#vertices" offset="0"/>'
                    + '<input semantic="NORMAL" source="#norm" offset="1"/><input semantic="TEXCOORD" source="#uv" offset="2" set="0"/>'
                    + f'<p>{indices}</p></triangles></mesh></geometry></library_geometries>'
                    + '<library_visual_scenes><visual_scene id="Scene"><node id="plate">'
                    + '<instance_geometry url="#face"><bind_material><technique_common><instance_material symbol="signMat" target="#material"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>'
                    + '<scene><instance_visual_scene url="#Scene"/></scene></COLLADA>')
    return path.as_uri()


def build(directory, case, base):
    directory = directory.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(base)
    world = tree.getroot().find('world')
    world.find('physics/real_time_factor').text = '0.6'
    start, line_x = -38., -17.
    end_mask = -7. if case in ('blank', 'blocked', 'feedback') else -26.
    box(world, 'unpainted_approach', ((-48+end_mask)/2, 0, .221),
        (end_mask+48, 11, .006), '.105 .123 .161 1')
    if case in ('stop', 'adjacent'):
        sign_y = -2. if case == 'stop' else -6.0
        box(world, 'stop_line', (line_x, 0, .225), (.15, 2.8, .007), '.93 .93 .93 1')
        link = box(world, 'portable_stop_sign', (line_x, sign_y, .97),
                   (.045, .045, 1.5), '.45 .45 .45 1', True)
        sign = ET.SubElement(link, 'visual', name='sign_face')
        ET.SubElement(sign, 'pose').text = '-.031 0 .67 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(sign, 'geometry'), 'mesh'), 'uri').text = sign_face(directory)
        face = ET.SubElement(link, 'collision', name='plate')
        ET.SubElement(face, 'pose').text = '0 0 .67 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(face, 'geometry'), 'box'), 'size').text = '.05 .61 .61'
    if case == 'blocked':
        box(world, 'debug_obstacle', (start+5.2, 0, .95), (.65, .85, 1.5), '.9 .3 .03 1', True)
    # Fixed observer, covers the approach and departure. Never used for driving.
    observer = ET.SubElement(world, 'model', name='m4_observer')
    ET.SubElement(observer, 'static').text = 'true'
    ET.SubElement(observer, 'pose').text = '-28 -13 9 0 0.52 1.570796'
    link = ET.SubElement(observer, 'link', name='observer')
    sensor = ET.SubElement(link, 'sensor', name='overview', type='camera')
    for k,v in [('always_on','true'),('update_rate','8'),('topic','/sly/m4/overview')]:
        ET.SubElement(sensor,k).text=v
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'horizontal_fov').text='1.6'
    image = ET.SubElement(camera,'image')
    for k,v in [('width','848'),('height','480'),('format','R8G8B8')]:
        ET.SubElement(image,k).text=v
    world_file = directory/'highbay_m4.sdf'
    tree.write(world_file, encoding='utf-8', xml_declaration=True)
    (directory/'scoring_geometry.json').write_text(json.dumps(
        dict(case=case, start_x=start, stop_line_x=line_x, lane_center_y=0.,
             qualification='scoring only', bumper_forward_m=1.442002), indent=2))
    print(world_file)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('directory',type=Path)
    p.add_argument('case',choices=['stop','blank','blocked','feedback','adjacent','no_sign'])
    p.add_argument('--base',type=Path,default=Path('/workspace/gem_simulator/gem_gazebo/worlds/highbay_testbed.world'))
    args = p.parse_args()
    build(args.directory, args.case, args.base)

