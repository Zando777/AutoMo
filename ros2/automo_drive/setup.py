from setuptools import setup

setup(
    name="automo_drive",
    version="0.1.0",
    packages=["automo_drive"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/automo_drive"]),
        ("share/automo_drive", ["package.xml"]),
    ],
    entry_points={
        "console_scripts": [
            "drive = automo_drive.node:main",
            "jog = automo_drive.keyboard:main",
            "ld06 = automo_drive.sensor_nodes:lidar",
            "bmi160 = automo_drive.sensor_nodes:bosch_imu",
            "mpu6050 = automo_drive.sensor_nodes:imu",
        ]
    },
)
