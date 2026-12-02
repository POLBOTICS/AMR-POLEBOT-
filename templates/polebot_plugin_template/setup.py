from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'polebot_plugin_template'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='POLMAN Bandung Robotics Researcher',
    maintainer_email='robotics@polman-bandung.ac.id',
    description='Starter modular plugin template for AMR-POLEBOT',
    license='MIT',
    entry_points={
        'console_scripts': [
            'template_controller_node = polebot_plugin_template.template_controller_node:main',
        ],
    },
)
