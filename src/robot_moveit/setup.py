from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_moveit'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        # Issue #155 R4: the `remote` pick fixture is a robot_moveit artifact.
        # It is shipped as data (not a seed edit -- robot_world is frozen by
        # #152) and passed to the launch as the live `world_state_path`; the
        # test copies it to a writable temp path first, because the world
        # service writes its state back to the file it was given.
        (os.path.join('share', package_name, 'world'), glob('world/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jaime',
    maintainer_email='hejaca00@gmail.com',
    description=(
        'MoveIt runtime glue: a planning-scene bridge that feeds world objects'
        ' from robot_world into the MoveIt planning scene, a Cartesian-goal'
        ' service that plans and executes an arm goal through moveit_py, and the'
        ' pick-and-place action composed from them.'),
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'planning_scene_bridge = robot_moveit.planning_scene_bridge:main',
            'cartesian_goal = robot_moveit.cartesian_goal:main',
            'grasp_sequence = robot_moveit.grasp_sequence:main',
            'pick_and_place = robot_moveit.pick_and_place:main',
        ],
    },
)
