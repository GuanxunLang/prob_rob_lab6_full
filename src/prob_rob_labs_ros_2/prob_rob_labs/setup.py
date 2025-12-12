from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'prob_rob_labs'

launch_files = glob('launch/*_launch.py') + \
    glob('launch/*_launch.xml') + \
    glob('launch/*.yaml') + \
    glob('launch/*.yml')

data_files=[
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    ('share/' + package_name + '/maps', ['maps/landmarks.yaml']),
    (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    (os.path.join('share', package_name, 'launch'), launch_files),
]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='src', exclude=['test']),
    package_dir={'': 'src'},
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ilija Hadzic',
    maintainer_email='ih2435@columbia.edu',
    description='Prob Rob Labs',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mcl_node = mcl_node.mcl_node:main',
            'ekf_filter = ekf_filter.ekf_filter:main',
            'ekf_measurement = ekf_measurement.ekf_measurement:main',
            'ekf_localization = ekf_localization.ekf_localization:main',
            'error_characterization_dist_bear = error_characterization_dist_bear.error_characterization_dist_bear:main',
            'distance_bearing_node = distance_bearing_node.distance_bearing_node:main',
            'estimate_object_properties = estimate_object_properties.estimate_object_properties:main',
            'ekf_odometry_metrics = ekf_odometry_metrics.ekf_odometry_metrics:main',
            'ekf_odometry = ekf_odometry.ekf_odometry:main',
            'turtlebot3_ground_truth = turtlebot3_ground_truth.turtlebot3_ground_truth:main',
            'estimate_prob_door_open = estimate_prob_door_open.estimate_prob_door_open:main',
            'lab3_estimate_probabilities = lab3_estimate_probabilities.lab3_estimate_probabilities:main',
            'lab3_open_door_move_robot = lab3_open_door_move_robot.lab3_open_door_move_robot:main',
            'open_door_move_robot = open_door_move_robot.open_door_move_robot:main',
            'image_mean_feature_x = image_mean_feature_x.image_mean_feature_x:main',
            'flaky_door_opener = flaky_door_opener.flaky_door_opener:main',
        ],
    }
)
