# 필요 경로: /home/misys/forza_ws/race_stack, /home/misys/EV2_run.sh, /home/misys/EV2_sim_eval.py, /home/misys/EV1_posecmp.py, /tmp/codex_mppi_launch.xml, /tmp/mppi_extra_empty.yaml, /tmp/codex_speed_scaler, /tmp/pkg_h4_stuck 또는 /tmp/pkg_h4_combo. 선택 진단은 INSTALL.md 참조.
from setuptools import setup

package_name = 'speed_scaler'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='misys',
    maintainer_email='team@example.invalid',
    description='Scales the velocity of the global waypoints by a single global factor',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'speed_scaler = speed_scaler.speed_scaler:main',
        ],
    },
)
