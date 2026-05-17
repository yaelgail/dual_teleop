from setuptools import find_packages, setup

package_name = 'dual_arm_webcam_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yaelle Gaillard',
    maintainer_email='yaelgail@users.noreply.github.com',
    description='Real-time dual-arm teleoperation using webcam hand tracking and MoveIt Servo.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'teleop_node = dual_arm_webcam_teleop.teleop_node:main',
        ],
    },
)
