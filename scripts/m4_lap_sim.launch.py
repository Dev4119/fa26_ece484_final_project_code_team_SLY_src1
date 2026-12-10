"""Experimental Highbay launcher with observation-only sensors attached to the stock robot."""
import copy
import importlib.util
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def spawn_instrumented(context):
    root=Path(__file__).resolve().parents[1]
    gem=Path(get_package_share_directory('gem_description'))
    world=Path(LaunchConfiguration('world').perform(context))
    robot=ET.fromstring(subprocess.check_output(['xacro',str(gem/'urdf/gem.urdf.xacro')]))
    original=robot.find("gazebo[@reference='stereo_camera_link']/sensor[@name='front_camera']")
    if original is None:
        raise ValueError('Front RGB camera missing in the installed description')
    truth=copy.deepcopy(original)
    truth.set('name','m4_front_truth')
    truth.set('type','boundingbox_camera')
    truth.find('topic').text='/sly/m4/front_truth'
    truth.find('update_rate').text='10'
    camera=truth.find('camera')
    for key in ('camera_info_topic','noise'):
        e=camera.find(key)
        if e is not None:camera.remove(e)
    ET.SubElement(camera,'box_type').text='visible_2d'
    ET.SubElement(robot,'gazebo',reference='stereo_camera_link').append(truth)
    chase=copy.deepcopy(original)
    chase.set('name','m4_chase')
    chase.find('topic').text='/sly/record/chase'
    chase.find('update_rate').text='10'
    chase.find('gz_frame_id').text='sly_chase_camera'
    ET.SubElement(chase,'pose').text='-5.5 0 3.8 0 .48 0'
    c=chase.find('camera')
    c.find('camera_info_topic').text='/sly/record/chase_info'
    c.find('horizontal_fov').text='1.25'
    c.find('image/width').text='960'
    c.find('image/height').text='540'
    if c.find('noise') is not None:c.remove(c.find('noise'))
    ET.SubElement(robot,'gazebo',reference='base_link').append(chase)
    path=world.parent/'instrumented_gem.urdf'
    ET.ElementTree(robot).write(path,encoding='utf-8',xml_declaration=True)
    return [Node(package='ros_gz_sim',executable='create',arguments=[
        '-file',str(path),'-name','gem','-allow_renaming','false','-x',LaunchConfiguration('x'),
        '-y',LaunchConfiguration('y'),'-z','0.3','-Y',LaunchConfiguration('yaw')],
        parameters=[{'use_sim_time':True}])]


def generate_launch_description():
    stock=Path(__file__).resolve().parents[1]/'src/sly_lane_following/launch/sim.launch.py'
    spec=importlib.util.spec_from_file_location('sly_stock_sim',stock)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    actions=[]
    replaced=0
    for action in module.generate_launch_description(wait_for_controllers=True).entities:
        if isinstance(action,Node) and action.node_package=='ros_gz_sim':
            actions.append(OpaqueFunction(function=spawn_instrumented))
            replaced+=1
        else:
            actions.append(action)
    if replaced!=1:raise RuntimeError('Could not uniquely identify stock spawn action')
    return LaunchDescription(actions)
