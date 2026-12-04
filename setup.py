import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'fossbot_click'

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
    maintainer='Michal Dlugosz',
    maintainer_email='michal.d.dlugosz@gmail.com',
    description='Click based interface for controlling the FOSSBot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'main = fossbot_click.main:main',
            'czujniki = fossbot_click.czujniki:main',
        ],
    },
)
