from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ares_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        #models directory
        (os.path.join('share', package_name, 'models'), glob('ares_vision/models/*.pt')),
        #launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ares',
    maintainer_email='ares@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
	    'camera_front_node = ares_vision.nodes.camera_front_node:main',
            'camera_rear_node = ares_vision.nodes.camera_rear_node:main',
            'camera_side_node = ares_vision.nodes.camera_side_node:main',
            'vision_processor_node = ares_vision.nodes.vision_processor_node:main',
            'behavior_coordinator_node = ares_vision.behavior_coordinator_node:main',
	    'stopped_vehicle_detector = ares_vision.nodes.stopped_vehicle_detector:main',
            'obstruction_detector_node = ares_vision.nodes.obstruction_detector_node:main',
        ],
    },
    #package_data={
        #package_name:[
        #'models/*.pt',
        #],
    #},
    #include_package_data=True,
)
