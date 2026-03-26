from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'visual_inspect'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml')) +
            glob(os.path.join('config', '*.rviz'))),
        (os.path.join('share', package_name, 'resource'),
            glob(os.path.join('resource', '*.stl')) +
            glob(os.path.join('resource', '*.json'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jetson',
    maintainer_email='jetson@todo.todo',
    description='Visual inspection viewpoint planning and execution for dofbot_pro',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'model_visualizer = visual_inspect.model_visualizer:main',
            'interactive_model_pose = visual_inspect.interactive_model_pose:main',
            'inspection_planner = visual_inspect.inspection_planner:main',
            'inspection_dashboard = visual_inspect.inspection_dashboard:main',
        ],
    },
)
