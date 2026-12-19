from setuptools import setup
import os
from glob import glob

package_name = 'rakuda_description'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],

    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),

        # Meshes: separo visual e collision
        (os.path.join('share', package_name, 'meshes', 'visual'),
            glob('meshes/visual/*')),
        (os.path.join('share', package_name, 'meshes', 'collision'),
            glob('meshes/collision/*')),

        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz'))
    ],

    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Andrea Gavazzi',
    maintainer_email='andrea.gavazzi@me.com',
    description='URDF/Xacro description, meshes and ros2_control configuration '
                'of the Rakuda humanoid robot.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
