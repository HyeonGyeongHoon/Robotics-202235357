from glob import glob
from setuptools import find_packages, setup

package_name = 'final_project'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        # worlds/ 는 제출 규칙에 따라 설치하지 않는다 (보관용)
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='edu51',
    maintainer_email='hgh040700@daum.net',
    description='Final project: ROS2 autonomous navigation with ESP32 micro-ROS robot',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'odom_dynamic_tf = final_project.odom_dynamic_tf:main',
        ],
    },
)
