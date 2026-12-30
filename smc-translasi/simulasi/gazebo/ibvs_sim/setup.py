import os
from glob import glob
from setuptools import setup

pkg = 'ibvs_sim'
data = [
    ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
    ('share/' + pkg, ['package.xml']),
    (os.path.join('share', pkg, 'launch'), glob('launch/*.py')),
    (os.path.join('share', pkg, 'worlds'), glob('worlds/*')),
    (os.path.join('share', pkg, 'models', 'apriltag_dinding'), glob('models/apriltag_dinding/*')),
]
setup(
    name=pkg, version='0.1.0', packages=[pkg], data_files=data,
    install_requires=['setuptools'], zip_safe=True,
    maintainer='DEEP-UNDER ROV', maintainer_email='dev@example.com',
    description='Simulasi IBVS di Gazebo', license='MIT',
    entry_points={'console_scripts': [
        'kamera_virtual = ibvs_sim.kamera_virtual:main',
        'imu_kamera = ibvs_sim.imu_kamera:main',
        'uji_ibvs = ibvs_sim.uji_ibvs:main',
    ]},
)
