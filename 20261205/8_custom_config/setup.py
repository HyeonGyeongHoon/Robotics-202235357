from setuptools import find_packages, setup
from glob import glob

package_name = '8_custom_config'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',            # 수정
            glob('launch/*.launch.py')),                             # 수정
        ('share/' + package_name + '/config',            # 수정
            glob('config/*.yaml')), 
        ('share/' + package_name + '/models/turtlebot3_burger',            # 수정
            glob('models/turtlebot3_burger/*')), 
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='edu51',
    maintainer_email='hgh040700@daum.net',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
