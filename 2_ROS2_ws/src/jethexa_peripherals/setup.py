from setuptools import setup

package_name = 'jethexa_peripherals'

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
    description='JetHexa peripheral nodes: joystick, OLED display, RGB ring, battery alarm',
    license='TODO',
    entry_points={
        'console_scripts': [
            'joystick_control = jethexa_peripherals.joystick_control:main',
            'oled_display = jethexa_peripherals.oled_display:main',
            'rgb_ring = jethexa_peripherals.rgb_ring:main',
            'battery_low_alarm = jethexa_peripherals.battery_low_alarm:main',
        ],
    },
)
