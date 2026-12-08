import os
from glob import glob

from setuptools import setup

package_name = 'uav_dashboard'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.web'],
    package_data={package_name + '.web': ['*.html']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='ignacio',
    maintainer_email='ibanezignacio2005@gmail.com',
    description='Panel de control por HTTP: mapa 2D con las paredes, estado de la misión y órdenes.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'dashboard_node = uav_dashboard.dashboard_node:main',
        ],
    },
)
