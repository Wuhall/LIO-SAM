from setuptools import setup
import os
from glob import glob

package_name = 'lio_sam'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch/include/config'), glob('launch/include/config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tixiao Shan',
    maintainer_email='shant@mit.edu',
    description='Lidar Odometry',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
