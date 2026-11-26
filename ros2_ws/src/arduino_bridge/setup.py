from setuptools import setup

package_name = 'arduino_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fahri Furkan Sagir',
    maintainer_email='151861238+fahrifurkansagir@users.noreply.github.com',
    description='ROS 2 Humble UART serial bridge between Jetson Orin Nano and Arduino Mega Pro for differential-drive commands, encoder odometry, IMU, and O2 telemetry.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = arduino_bridge.serial_bridge:main',
        ],
    },
)
