from setuptools import find_packages, setup

package_name = "sampler_py"

setup(
    name=package_name,
    version="0.0.0",
    # packages=["app", "app.core", "examples"],
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        # ("share/" + package_name, ["config.toml", "package.xml"]),
        ("share/" + package_name + "/config", ["config/meta_info.json"]),
        (
            "share/" + package_name + "/launch",
            [
                "launch/launch_realsense.py",
                "launch/launch_sampler.py",
                "launch/launch_mock_topic.py",
            ],
        ),
        (
            "share/" + package_name + "/tools",
            [
                "tools/read_bag.py",
                "tools/sampler_postprocess.py",
                "tools/postprocess_bag.py",
            ],
        ),
    ],
    install_requires=[
        "setuptools",
        "h5py",
        "fastapi>=0.115.14",
        "pyyaml>=6.0.2",
        "uvicorn>=0.35.0",
        "websockets>=15.0.1",
        "pydantic-settings>=2.10.1",
        "coloredlogs>=15.0.1",
        "toml>=0.10.2",
    ],
    zip_safe=True,
    maintainer="wx",
    maintainer_email="wangxu@openloong.net",
    description="TODO: Package description",
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sampler = app.main:main",
            "mock_driverpvt = examples.mock_driverpvt:main",
            "mock_driverstate = examples.mock_driverstate:main",
            "mock_endpos = examples.mock_endpos:main",
            "sampler_driver_state = app.core.sampler_driver_state:main",
            "rs_camera_node = app.camera_publisher:main",
        ],
    },
)
