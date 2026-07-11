from glob import glob
from setuptools import find_packages, setup


package_name = "surround_view"

setup(
    name=package_name,
    version="0.3.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "flir_intrinsic_calibration.txt"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy", "PyYAML"],
    zip_safe=True,
    maintainer="Choihyunseok1",
    maintainer_email="choihyunseok1@users.noreply.github.com",
    description="Lightweight multi-camera ROS2 parking surround-view MVP",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "surround-calibrate = surround_view.cli:calibrate_main",
            "surround-refine = surround_view.cli:refine_main",
            "surround-offline = surround_view.cli:offline_main",
            "surround-capture = surround_view.capture:capture_main",
            "surround-doctor = surround_view.doctor:doctor_main",
            "surround-benchmark = surround_view.benchmark:benchmark_main",
            "surround-bev-tune = surround_view.bev_tuner:tune_main",
            "surround-ui = surround_view.simple_ui:simple_ui_main",
            "surround-advanced-ui = surround_view.ui:ui_main",
            "surround-ros = surround_view.ros_node:main",
            "surround-generate-sample = surround_view.synthetic:main",
        ],
    },
)
