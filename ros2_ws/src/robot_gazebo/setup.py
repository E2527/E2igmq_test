from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_gazebo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='E2527',
    maintainer_email='e2527@matsue-ct.ac.jp',
    description='Gazebo(Harmonic)でシミュレーションする(./sim.sh gz)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gz_link = robot_gazebo.gz_link:main',
            'make_world = robot_gazebo.sdf:main',
        ],
    },
)
