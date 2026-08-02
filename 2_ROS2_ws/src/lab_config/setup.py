from setuptools import setup

package_name = 'lab_config'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/lab_config.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hiwonder',
    maintainer_email='hiwonder@todo.todo',
    description='Lab color calibration manager node (ROS 2)',
    license='TODO',
    entry_points={
        'console_scripts': [
            'lab_config_manager = lab_config.lab_config_manager:main',
        ],
    },
)
