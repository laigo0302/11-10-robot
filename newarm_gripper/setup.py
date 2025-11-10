from setuptools import setup

package_name = 'newarm_gripper'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/gripper.launch.py']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Smart gripper node wrapping serial protocol from jiazhua.py',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'gripper_node = newarm_gripper.gripper_node:main',
        ],
    },
)


