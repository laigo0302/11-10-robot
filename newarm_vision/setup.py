from setuptools import setup

package_name = 'newarm_vision'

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
    author='user',
    author_email='user@example.com',
    description='YOLOv8 TensorRT detection + depth projection + MoveIt go-to-target',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'detector_trt = newarm_vision.detector_trt:main',
            'detector_trt_pose = newarm_vision.detector_trt_pose:main',
            'depth_projector = newarm_vision.depth_projector:main',
            'go_to_target = newarm_vision.go_to_target:main',
            'viz_overlay = newarm_vision.viz_overlay:main',
        ],
    },
)




