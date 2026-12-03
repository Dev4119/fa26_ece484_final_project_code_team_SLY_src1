"""Regression tests for the sign/scan geometry, especially sparse simulation returns."""
from types import SimpleNamespace as Obj
import numpy as np
import pytest
from sly_lane_following.stop_range import project_cloud, select_face


def sensors(platform, depth, time_ns=0):
    # Camera rays +/- one fifth of a plate width. Construct the cloud from the
    # geometry independently: e4 os_lidar looks backwards, sim Velodyne forwards.
    if platform=='sim':
        base_origin=np.array([-.12172,0,1.5421])
        cloud_xyz=np.array([[.394+depth,y,1.19] for y in [0.,-.09,.09]])-base_origin
        lidar_frame,camera_frame='velodyne_link','stereo_camera_link'
    else:
        base_origin=np.array([-.15,0.,2.11618])
        cloud_xyz=(np.array([[.535+depth,y,1.683] for y in [0.,-.09,.09]])-base_origin)*[-1,-1,1]
        lidar_frame,camera_frame='os_lidar','oak_rgb_camera_optical_frame'
    fields=[Obj(name=n,datatype=7,offset=4*i) for i,n in enumerate(['x','y','z'])]
    dtype=[('x','<f4'),('y','<f4'),('z','<f4')]
    if platform=='e4':
        fields.extend([Obj(name='reflectivity',datatype=4,offset=12),Obj(name='t',datatype=6,offset=14)])
        dtype.extend([('reflectivity','<u2'),('t','<u4')])
    points=np.zeros(3,dtype=dtype)
    for i,n in enumerate(['x','y','z']):points[n]=cloud_xyz[:,i]
    if platform=='e4':
        points['reflectivity']=205
        points['t']=time_ns
    msg=Obj(header=Obj(frame_id=lidar_frame,stamp=Obj(sec=10,nanosec=0)),
            width=3,height=1,is_bigendian=False,point_step=points.dtype.itemsize,
            row_step=points.nbytes,data=points.tobytes(),fields=fields)
    camera=Obj(header=Obj(frame_id=camera_frame),width=768,height=480,
               k=[450,0,384,0,450,240,0,0,1], d=[],distortion_model='plumb_bob')
    return project_cloud(msg,camera,platform)


@pytest.mark.parametrize('platform',['sim','e4'])
@pytest.mark.parametrize('depth',[3.,8.,15.])
def test_single_ring_face(platform,depth):
    cloud=sensors(platform,depth,30_000_000)
    np.testing.assert_allclose(cloud.uv[0],[384,240],atol=.005)
    bgr=np.zeros((480,768,3),np.uint8)
    bgr[:,:,2]=100
    radius=450*.3/depth
    bbox=[384-radius,240-radius,384+radius,240+radius]
    stamp=10_030_000_000
    result,indices=select_face(cloud,bbox,stamp,bgr=bgr)
    assert result['valid'] and len(indices)==3
    assert result['optical_depth_m']==pytest.approx(depth,abs=.001)
    assert result['point_age_ms']==pytest.approx(0 if platform=='e4' else -30)
    assert result['reflectivity_median']==(205 if platform=='e4' else None)
    assert not select_face(cloud,bbox,stamp+150_000_000,bgr=bgr)[0]['valid']
    assert select_face(cloud,bbox,stamp)[0]['reason']=='FACE_IMAGE_MISSING'
    bgr[:]=50
    assert select_face(cloud,bbox,stamp,bgr=bgr)[0]['reason']=='FACE_COLOR_UNCONFIRMED'

