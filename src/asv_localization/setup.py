from glob import glob
import os

from setuptools import setup

package_name = 'asv_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.mvc')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Arya Fadhilah',
    maintainer_email='arya@example.com',
    description='Lokalisasi Option A untuk ASV (dual-EKF IMU + GPS).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gps_covariance = asv_localization.gps_covariance:main',
            'model_velocity = asv_localization.model_velocity:main',
            'localization_check = asv_localization.localization_check:main',
        ],
    },
)
