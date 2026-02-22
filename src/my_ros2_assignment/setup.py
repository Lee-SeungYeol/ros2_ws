import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'my_ros2_assignment'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # ament 인덱스에 패키지 등록
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        # package.xml 배포
        ('share/' + package_name, ['package.xml']),
        # launch 파일 배포
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=[
        'setuptools',
        'PyQt5',
    ],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Doosan E0509 로봇암 시뮬레이션 컨트롤러',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # ros2 run my_ros2_assignment my_node
            'my_node = my_ros2_assignment.my_node:main',
        ],
    },
)
