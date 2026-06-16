from setuptools import find_packages, setup

package_name = 'wheel_utils_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'rclpy',
        'PyYAML'
    ],
    zip_safe=True,
    maintainer='min.wu',
    maintainer_email='wumin@openloong.net',
    description='python version of wheel utils',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
