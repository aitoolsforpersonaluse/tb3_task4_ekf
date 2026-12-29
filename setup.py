import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'tb3_task4_ekf'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*launch.[pxy][yma]*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User',
    maintainer_email='user@example.com',
    description='Task 4: EKF sensor fusion of wheel odometry and IMU using robot_localization.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ekf_comparator = tb3_task4_ekf.ekf_comparator:main',
        ],
    },
)
