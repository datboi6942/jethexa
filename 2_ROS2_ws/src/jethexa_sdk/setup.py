from setuptools import setup

package_name = 'jethexa_sdk'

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
    description='JetHexa low-level SDK: serial servo protocol, PID, sensor fusion',
    license='TODO',
    entry_points={
        'console_scripts': [],
    },
)
