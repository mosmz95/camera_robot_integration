from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'camera_ur_integration'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'configs'), glob('configs/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mostafa',
    maintainer_email='mostafazarei1995mz@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "aruco_detector = camera_ur_integration.aruco_marker_detector:main",
            "pixel_coordinate_to_metric_coordinate = camera_ur_integration.pixel_coordinate_to_metric_coordinate:main",
            "optical_frame_pose_obj_to_robot_origin_frame_pose = camera_ur_integration.optical_frame_pose_obj_to_robot_origin_frame_pose:main",
            "calibration_tf_publisher = camera_ur_integration.calibration_tf_publisher:main",
            "arucomarker_pose_estimation = camera_ur_integration.arucomarker_pose_estimation:main",
        ],
    },
)
