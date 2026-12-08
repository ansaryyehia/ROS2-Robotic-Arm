from setuptools import setup

package_name = 'arm_controller'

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
    description='ROS 2 controller, trajectory publisher, and GUI for robotic arm',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pick_and_place_server = arm_controller.pick_and_place_server:main',
            'trajectory_to_gz = arm_controller.trajectory_to_gz:main',
            'trajectory_publisher = arm_controller.trajectory_publisher:main',
            'arm_gui = arm_controller.arm_gui:main',
        ],
    },
)
