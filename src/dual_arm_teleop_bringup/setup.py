from setuptools import setup
import os
from glob import glob

package_name = 'dual_arm_teleop_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yaelle Gaillard',
    maintainer_email='yaelgail@users.noreply.github.com',
    description='Launch files for the dual-arm webcam teleoperation system.',
    license='MIT',
    entry_points={},
)
