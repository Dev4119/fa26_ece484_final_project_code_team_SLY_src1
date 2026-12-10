# GEM Object Perception

Standalone camera perception nodes for RViz visualization. These nodes do not publish PACMod
commands and are independent of `gem_lane_control`.

## Bringup

```bash
cd gem_ws
colcon build --symlink-install --packages-select gem_object_perception
source install/setup.bash
ros2 launch gem_object_perception object_perception.launch.py
```

The default camera topic is `/zed/zed_node/rgb_raw/image_raw_color`. Override it in
`config/object_perception.yaml` or at launch time if another camera stream is used:

```bash
ros2 launch gem_object_perception object_perception.launch.py camera_topic:=/oak/rgb/image_raw
```

## Traffic Signs

The traffic sign node wraps an Ultralytics YOLO model. The package includes
`model/traffic_sign_detector.pt` from `bhaskrr/traffic-sign-detection-using-yolov11`, so the node
uses that model by default after installation. Install `ultralytics` in the ROS Python environment.

You can override the bundled model at launch time:

```bash
ros2 launch gem_object_perception object_perception.launch.py traffic_sign_model_path:=/path/to/best.pt
```

No license file was visible in the upstream repository when this model was added.

Output topic:

```text
/gem_object_perception/traffic_signs/annotated_image
```

## Pedestrians

The pedestrian node uses OpenCV HOG person detection with non-max suppression, inspired by
`vikasnataraja/Pedestrian-Detection-and-Tracking-for-Autonomous-Vehicles`. There is no separate
pedestrian model artifact to vendor because OpenCV provides the HOG people detector.

Output topic:

```text
/gem_object_perception/pedestrians/annotated_image
```

## RViz

The E2 and E4 RViz configs include Image displays for both annotated topics.
