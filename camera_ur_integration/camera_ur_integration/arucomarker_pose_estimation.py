#!/usr/bin/env python3
"""
we are going to do the pose estimation using cv2 aruco marker:
the pixel coordinate converted to the metric system using the rgbd camera with aligned depth

the depth of d435i does not return any value if it is close to object roughly 190 mm
here the intrinsic parameters of camera have been used. 
the metric value is in the camera_optical_frame coordinate. 


"""


import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from realsense2_camera_msgs.msg import RGBD
from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge
import numpy as np
import cv2

from tf2_ros import TransformBroadcaster

import tf_transformations
from geometry_msgs.msg import TransformStamped
