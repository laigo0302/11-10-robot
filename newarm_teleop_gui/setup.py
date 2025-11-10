from setuptools import setup

package_name = 'newarm_teleop_gui'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Tkinter GUI publisher for JointTrajectory',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'teleop_gui = newarm_teleop_gui.trajectory_gui:main',
            'auto_target_gui = newarm_teleop_gui.auto_target_gui:main',
        ],
    },
)
