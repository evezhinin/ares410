from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'external'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
	(os.path.join('share', package_name, 'launch'), glob('launch/*.py')),   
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
		'gas_node = external.gas_sensor:main', 
		'scd41  = external.scd41:main',
		'gas_web = external.gas_web:main',
		'sound_node = external.sound_sensor:main',
		'sensor_uploader = external.sensor_uploader:main',
		'adc_manager = external.adc_manager:main',
		'gas_sensor_node = external.gas_sensor_node:main',
		'sound_detector = external.sound_sensor_node:main',
        ],
    },
)
