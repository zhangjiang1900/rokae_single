from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    # data_files=[
    #     ('share/ament_index/resource_index/packages',
    #         ['resource/' + package_name]),
    #     ('share/' + package_name, ['package.xml']),
    #     (os.path.join('share', package_name, 'config'), glob('config/*.json')),
    # ],
    install_requires=['setuptools', 'flask', 'numpy'],
    zip_safe=True,
    maintainer='majc',
    maintainer_email='majiachen@openloong.net',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bridge_node = bridge.bridge_node:main',
        ],
    },
)
