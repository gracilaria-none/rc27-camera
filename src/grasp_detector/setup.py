from glob import glob
from setuptools import setup

name = 'grasp_detector'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', glob('config/*.yaml')),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Grasp detector maintainers',
    maintainer_email='maintainer@example.invalid',
    description='Wrist RGB-D grasp verification with an offline camera simulator.',
    license='UNLICENSED',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'detector = grasp_detector.detector:main',
        'sim_camera = grasp_detector.sim_camera:main',
    ]},
)
