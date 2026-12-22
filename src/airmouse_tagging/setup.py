"""Setup for airmouse_tagging.

survivor_tagging and survivor_tagging_ros are links to the tagging team's library in
external/NIDAR-Tagging (an unmodified copy), installed together with our node.
"""

from setuptools import find_packages, setup

package_name = 'airmouse_tagging'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Survivor tagging ROS 2 node.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'survivor_tagger_node = airmouse_tagging.survivor_tagger_node:main',
        ],
    },
)
