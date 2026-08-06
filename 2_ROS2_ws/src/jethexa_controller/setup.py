from setuptools import setup

package_name = 'jethexa_controller'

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
    maintainer='hiwonder',
    maintainer_email='hiwonder@todo.todo',
    description='JetHexa hexapod robot controller node (ROS 2)',
    license='TODO',
    entry_points={
        'console_scripts': [
            'jethexa_controller = jethexa_controller.controller_node:main',
            'sim_stand_up = jethexa_controller.sim_stand_up:main',
        ],
    },
)
