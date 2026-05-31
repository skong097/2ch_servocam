from glob import glob
from setuptools import find_packages, setup

package_name = 'scout_reactor'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/models', glob('models/*.tflite')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gjkong',
    maintainer_email='skong097@gmail.com',
    description='Scout-cam pan-tilt perception + CALL_RESPONSE for omx_reactor (fork-side).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            f'scout_servo_node = {package_name}.scout_servo_node:main',
            f'call_detector_node = {package_name}.call_detector_node:main',
            f'call_motion_dispatcher = {package_name}.call_motion_dispatcher:main',
            f'palm_gesture_node = {package_name}.palm_gesture_node:main',
        ],
    },
)
