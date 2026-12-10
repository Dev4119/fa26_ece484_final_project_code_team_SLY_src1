#! /usr/bin/env python3

# Python Headers
import os
import cv2 
import csv
import math
import numpy as np
from numpy import linalg as la

# ROS Headers
import rclpy                                     
from rclpy.node import Node    
from cv_bridge import CvBridge, CvBridgeError       
from ament_index_python.packages import get_package_share_directory           

from std_msgs.msg import String, Float64, Int32
from sensor_msgs.msg import Imu, NavSatFix, Image, CameraInfo           
from sensor_msgs.msg import NavSatFix
from septentrio_gnss_driver.msg import INSNavGeod

image_path = os.path.join(get_package_share_directory('gem_gnss_image'), 'images', 'gnss_map.png')


class GNSSImage(Node):

    global image_path
    
    def __init__(self, name):

        super().__init__(name)                               
        self.declare_parameter('waypoint_file', '/home/gem/molten-core-ws/track_e2.csv')
        self.declare_parameter('target_index_topic', '/gem_lane_control/target_waypoint_idx')
        self.declare_parameter('draw_waypoints', True)

        # Read image in BGR format
        self.map_image = cv2.imread(image_path)
        if self.map_image is None:
            self.get_logger().error(f'Failed to load GNSS map image: {image_path}')

        # Create the cv_bridge object
        self.bridge  = CvBridge()
        self.map_image_pub = self.create_publisher(Image, "motion_image", 1)   
        self.timer = self.create_timer(0.05, self.timer_callback)  

        # Subscribe information from sensors
        self.lat     = 0
        self.lon     = 0
        self.heading = 0
        self.target_idx = None
        self.draw_waypoints = bool(self.get_parameter('draw_waypoints').value)
        self.gps_sub= self.create_subscription(NavSatFix, '/navsatfix', self.gps_callback, 1)
        self.ins_sub= self.create_subscription(INSNavGeod, '/insnavgeod', self.ins_callback, 1)
        self.target_sub = self.create_subscription(
            Int32,
            str(self.get_parameter('target_index_topic').value),
            self.target_callback,
            1,
        )

        self.lat_start_bt = 40.092722  # 40.09269  
        self.lon_start_l  = -88.236365 # -88.23628
        self.lat_scale    = 0.00057    # 0.00062  
        self.lon_scale    = 0.00136    # 0.00136   

        self.arrow        = 40 
        self.img_width    = 2107
        self.img_height   = 1313
        self.waypoints = self.load_waypoints(str(self.get_parameter('waypoint_file').value))
        self.waypoint_pixels = self.compute_waypoint_pixels(self.waypoints)

    def gps_callback(self, msg):
        self.lat = msg.latitude
        self.lon = msg.longitude

    def ins_callback(self, msg):
        self.heading = round(msg.heading, 1) 

    def target_callback(self, msg):
        self.target_idx = msg.data

    def load_waypoints(self, waypoint_file):
        waypoints = []
        if not waypoint_file:
            return waypoints

        try:
            with open(waypoint_file, newline='') as f:
                for row in csv.reader(f):
                    if len(row) >= 2:
                        waypoints.append((float(row[0]), float(row[1])))
            self.get_logger().info(f'Loaded {len(waypoints)} GNSS image waypoints from {waypoint_file}')
        except Exception as exc:
            self.get_logger().warn(f'Unable to load GNSS image waypoints: {exc}')
        return waypoints

    def compute_waypoint_pixels(self, waypoints):
        pixels = []
        for lon, lat in waypoints:
            x, y = self.gps_to_image_xy(lon, lat)
            if self.point_in_image(x, y):
                pixels.append((x, y))
        self.get_logger().info(
            f'{len(pixels)}/{len(waypoints)} GNSS image waypoints are inside the map image'
        )
        return pixels

    def gps_to_image_xy(self, lon, lat):
        lon_x = int(self.img_width * (lon - self.lon_start_l) / self.lon_scale)
        lat_y = int(self.img_height - self.img_height * (lat - self.lat_start_bt) / self.lat_scale)
        return lon_x, lat_y

    def point_in_image(self, x, y):
        return 0 <= x <= self.img_width and 0 <= y <= self.img_height

    def image_heading(self, lon_x, lat_y, heading):
        
        if(heading >=0 and heading < 90):
            angle  = np.radians(90-heading)
            lon_xd = lon_x + int(self.arrow * np.cos(angle))
            lat_yd = lat_y - int(self.arrow * np.sin(angle))

        elif(heading >= 90 and heading < 180):
            angle  = np.radians(heading-90)
            lon_xd = lon_x + int(self.arrow * np.cos(angle))
            lat_yd = lat_y + int(self.arrow * np.sin(angle))  

        elif(heading >= 180 and heading < 270):
            angle = np.radians(270-heading)
            lon_xd = lon_x - int(self.arrow * np.cos(angle))
            lat_yd = lat_y + int(self.arrow * np.sin(angle))

        else:
            angle = np.radians(heading-270)
            lon_xd = lon_x - int(self.arrow * np.cos(angle))
            lat_yd = lat_y - int(self.arrow * np.sin(angle)) 

        return lon_xd, lat_yd  

    def timer_callback(self):    

        if self.map_image is None:
            return

        lon_x, lat_y = self.gps_to_image_xy(self.lon, self.lat)
        lon_xd, lat_yd = self.image_heading(lon_x, lat_y, self.heading)

        pub_image = np.copy(self.map_image)     

        if self.draw_waypoints and self.waypoint_pixels:
            pts = np.array(self.waypoint_pixels, dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(pub_image, [pts], isClosed=False, color=(255, 180, 40), thickness=3)
            for i, point in enumerate(self.waypoint_pixels):
                radius = 5 if i % 10 == 0 else 3
                cv2.circle(pub_image, point, radius, (255, 180, 40), -1)
        
        if(lon_x >= 0 and lon_x <= self.img_width and lon_xd >= 0 and lon_xd <= self.img_width and 
           lat_y >= 0 and lat_y <= self.img_height and lat_yd >= 0 and lat_yd <= self.img_height):
            cv2.arrowedLine(pub_image, (lon_x, lat_y), (lon_xd, lat_yd), (0, 0, 255), 2)
            cv2.circle(pub_image, (lon_x, lat_y), 12, (0,0,255), 2)

        if self.target_idx is not None and 0 <= self.target_idx < len(self.waypoints):
            target_lon, target_lat = self.waypoints[self.target_idx]
            target_x, target_y = self.gps_to_image_xy(target_lon, target_lat)
            if self.point_in_image(target_x, target_y):
                cv2.circle(pub_image, (target_x, target_y), 14, (0, 165, 255), -1)
                cv2.circle(pub_image, (target_x, target_y), 20, (255, 255, 255), 3)
                cv2.putText(
                    pub_image,
                    f'WP {self.target_idx}',
                    (target_x + 24, target_y - 16),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.9,
                    (0, 165, 255),
                    3,
                    cv2.LINE_AA,
                )
                if self.point_in_image(lon_x, lat_y):
                    cv2.line(pub_image, (lon_x, lat_y), (target_x, target_y), (0, 165, 255), 2)

        try:
            # Convert OpenCV image to ROS image and publish
            self.map_image_pub.publish(self.bridge.cv2_to_imgmsg(pub_image, "bgr8"))
        except CvBridgeError as e:
            self.get_logger().info("CvBridge Error: {0}".format(e))                         
                                                            


def main(args=None):                                 
    rclpy.init(args=args)                           
    node = GNSSImage("gem_gnss_image_node")     
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.destroy_node()
        rclpy.shutdown()                        


if __name__ == '__main__':
    main()
