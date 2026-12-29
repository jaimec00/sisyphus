from setuptools import find_packages, setup

package_name = 'robot_hardware_sts3215'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jaime',
    maintainer_email='hejaca00@gmail.com',
    description='Pure STS3215 protocol, mapping, multi-turn and watchdog core.',
    license='MIT',
    extras_require={'test': ['pytest']},
)
