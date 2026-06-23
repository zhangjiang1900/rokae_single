#!/usr/bin/env python3
from setuptools import find_packages, setup
import os

package_name = 'hand_eye_calibrate'

data_files = [
    ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
    (f'share/{package_name}', ['package.xml']),
]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    # install_requires=['setuptools','motion',],
    zip_safe=True,
    maintainer='zj',
    maintainer_email='zhujun@openloong.net',
    description='Hand-eye calibration package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Rokae AR5 单臂 · 眼在手上(D405)
            'rokae_eye_on_hand_calibrator = hand_eye_calibrate.rokae_eye_on_hand_calibrator:main',
            # JAKA 原版(参考, Rokae 上不要用)
            'jaka_eye_on_hand_calibrator_left = hand_eye_calibrate.jaka_eye_on_hand_calibrator_left:main',
            'jaka_eye_on_hand_calibrator_right = hand_eye_calibrate.jaka_eye_on_hand_calibrator_right:main',
            'jaka_eye_to_hand_calibrator = hand_eye_calibrate.jaka_eye_to_hand_calibrator:main',
        ],
    },
)