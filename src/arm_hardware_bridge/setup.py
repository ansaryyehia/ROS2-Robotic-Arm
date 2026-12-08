from setuptools import setup

package_name = 'arm_hardware_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='m7md',
    maintainer_email='m7md@todo.todo',
    description='ROS 2 serial hardware bridge node for Arduino servo control',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = arm_hardware_bridge.serial_bridge:main',
        ],
    },
)
