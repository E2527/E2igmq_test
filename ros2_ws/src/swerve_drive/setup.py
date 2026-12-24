from glob import glob

from setuptools import find_packages, setup

package_name = 'swerve_drive'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='E2527',
    maintainer_email='e2527@matsue-ct.ac.jp',
    description='独立ステアリング(スワーブ)の足回り',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'swerve_node = swerve_drive.swerve_node:main',
            'stick_drive = swerve_drive.stick_drive:main',
            'fake_modules = swerve_drive.fake_modules:main',
            'firmware_modules = swerve_drive.firmware_modules:main',
            'robot_console = swerve_drive.robot_console:main',
            'simulator = swerve_drive.sim_console:main',
            'cmd_vel_mux = swerve_drive.cmd_vel_mux:main',
            'battery_monitor = swerve_drive.battery_monitor:main',
            'config_store = swerve_drive.config_store:main',
            'log_recorder = swerve_drive.log_recorder:main',
            'bag_recorder = swerve_drive.bag_recorder:main',
            'bag_replay = swerve_drive.bag_replay:main',
            'drive_setup = swerve_drive.drive_setup:main',
            'ascii_player = swerve_drive.ascii_player:main',
        ],
    },
)
