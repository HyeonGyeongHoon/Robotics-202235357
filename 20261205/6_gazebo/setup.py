from setuptools import find_packages, setup

package_name = '6_gazebo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',            # 수정
            ['launch/my_world.launch.py']),                             # 수정
        ('share/' + package_name + '/worlds',            # 수정
            ['worlds/custom_world.world']),                             # 수정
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
